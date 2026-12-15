// SPDX-License-Identifier: MPL-2.0
#include "copc/build/copc_clip.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <memory>

#include "copc/build/laz_writer.h"
#include "copc/build/node_encoder.h"
#include "copc/copc/node_decoder.h"
#include "copc/laz/chunk_decoder.h"
#include "core/exec/parallel_for.h"
#include "core/exec/task_group.h"
#include "core/io/utf8_path.h"

namespace ddbt::copc::build {

namespace {

// The points of the chunks the writer makes from the points that are kept (the default of LAZ
// writers): the points of the nodes that a box crosses are gathered, in the order of the nodes, up
// to this many (or up to a node whose chunk is copied) before they are compressed, so that a node
// that keeps a few points does not always make a chunk of its own.
constexpr uint32_t kChunkPoints = 50000;

constexpr const char* kNothingMatches = "No point of the cloud matches the clip volumes.";
constexpr const char* kEverythingMatches = "Every point of the cloud matches the clip volumes: nothing is left to export.";

// What is kept of the points of a node.
enum class Kept : uint8_t { kNone, kSome, kAll };

Kept KeptOf(ClipOverlap overlap, bool keepInside) {
    switch (overlap) {
        case ClipOverlap::kNone: return keepInside ? Kept::kNone : Kept::kAll;
        case ClipOverlap::kAll: return keepInside ? Kept::kAll : Kept::kNone;
        case ClipOverlap::kPartial: break;
    }
    return Kept::kSome;
}

struct NodeClass {
    Kept kept = Kept::kNone;
    uint64_t partial = 0;  // the boxes a point is tested against
};

// What a node gives the writer.
struct NodeResult {
    enum class Kind : uint8_t { kNothing, kChunk, kRecords };
    Status status;
    Kind kind = Kind::kNothing;
    uint32_t count = 0;
    std::vector<uint8_t> data;  // the chunk, or the records that are kept
    PointExtent extent;         // of the points that are kept
};

// What every node task reads.
struct Context {
    const CopcFile* file = nullptr;
    const ClipVolumes* volumes = nullptr;
    bool keepInside = true;
    bool copyChunks = false;  // the chunks of the COPC can be written as they are
    std::vector<const HierarchyNode*> nodes;
    std::vector<NodeClass> classes;
    double margin = 0;      // how far the classification lets a point leave the cube of its node
    uint64_t allBoxes = 0;  // every box: what a point outside the cube of its node is tested against
    int format = 6;
    int extraBytes = 0;
    size_t recordSize = 0;
    std::array<double, 3> scale{}, offset{};
};

// A thread keeps the buffers it decodes into from node to node, unless a node was very large.
template <typename T>
void ReleaseIfLarge(std::vector<T>& v) {
    if (v.capacity() > kKeptDecodePoints * 64) std::vector<T>().swap(v);
}

Status DecodeNode(const Context& c, const HierarchyNode& node, uint32_t layers, std::span<uint8_t> out) {
    thread_local std::vector<uint8_t> scratch;
    DDBT_ASSIGN_OR_RETURN(std::span<const uint8_t> chunk, NodeChunk(*c.file, node, scratch));
    DDBT_ASSIGN_OR_RETURN(laz::ChunkDecoder * decoder, laz::ThreadDecoder(c.format, c.extraBytes, layers));
    const Status s = decoder->DecodeRecords(chunk, static_cast<uint32_t>(node.pointCount), out);
    ReleaseIfLarge(scratch);
    if (!s.ok()) return s.WithContext("node " + std::to_string(node.key.d) + "-" + std::to_string(node.key.x) + "-" +
                                      std::to_string(node.key.y) + "-" + std::to_string(node.key.z));
    return Status();
}

// Whether the bounds [lo, hi] lie in `cube` grown by `margin` on every side.
bool InGrownCube(const Box3& cube, double margin, const std::array<double, 3>& lo, const std::array<double, 3>& hi) {
    return lo[0] >= cube.minX - margin && lo[1] >= cube.minY - margin && lo[2] >= cube.minZ - margin &&
           hi[0] <= cube.maxX + margin && hi[1] <= cube.maxY + margin && hi[2] <= cube.maxZ + margin;
}

// Whether the points of `extent` lie where the classification of their node assumed them: in its
// cube, grown by the margin. A COPC of another writer may put points outside the cube of their
// node; such a node is tested point by point against every box.
bool InItsCube(const Context& c, const HierarchyNode& node, const PointExtent& extent) {
    if (extent.minI[0] > extent.maxI[0]) return true;  // no point
    std::array<double, 3> lo{}, hi{};
    extent.Bounds(c.scale, c.offset, lo, hi);
    return InGrownCube(c.file->hierarchy().NodeBounds(node.key), c.margin, lo, hi);
}

PointExtent ExtentOf(const Context& c, const uint8_t* records, size_t n) {
    PointExtent e;
    for (size_t i = 0; i < n; ++i) e.AddRecord(records + i * c.recordSize);
    return e;
}

Status ClipNode(const Context& c, const HierarchyNode& node, const NodeClass& cls, NodeResult& r);

// The chunk of a node whose points are all kept goes to the output as it is; its coordinates and
// returns are decoded for the header, the layers that hold the others are not.
Status CopyNode(const Context& c, const HierarchyNode& node, NodeResult& r) {
    thread_local std::vector<uint8_t> records;
    const size_t n = static_cast<size_t>(node.pointCount);
    records.resize(n * c.recordSize);
    DDBT_TRY(DecodeNode(c, node, laz::kLayersXyz, records));
    const PointExtent extent = ExtentOf(c, records.data(), n);
    ReleaseIfLarge(records);
    if (!InItsCube(c, node, extent)) return ClipNode(c, node, {Kept::kSome, c.allBoxes}, r);
    r.extent = extent;
    thread_local std::vector<uint8_t> scratch;
    DDBT_ASSIGN_OR_RETURN(std::span<const uint8_t> chunk, NodeChunk(*c.file, node, scratch));
    r.data.assign(chunk.begin(), chunk.end());
    ReleaseIfLarge(scratch);
    r.kind = NodeResult::Kind::kChunk;
    r.count = static_cast<uint32_t>(n);
    return Status();
}

// The points of a node that are kept: all of them, or those that match the volumes (or not).
// The points of a node that is kept whole are decoded where they stay; the others are decoded
// aside and only those kept are copied to the result.
Status ClipNode(const Context& c, const HierarchyNode& node, const NodeClass& cls, NodeResult& r) {
    const size_t n = static_cast<size_t>(node.pointCount);
    const size_t rs = c.recordSize;
    thread_local std::vector<uint8_t> records, matches;
    std::vector<uint8_t>& decoded = cls.kept == Kept::kAll ? r.data : records;
    decoded.resize(n * rs);
    DDBT_TRY(DecodeNode(c, node, laz::kLayersAll, decoded));
    const PointExtent extent = ExtentOf(c, decoded.data(), n);
    const bool inCube = InItsCube(c, node, extent);
    if (cls.kept == Kept::kAll && inCube) {
        r.extent = extent;
        r.kind = NodeResult::Kind::kRecords;
        r.count = static_cast<uint32_t>(n);
        return Status();
    }
    matches.resize(n);
    c.volumes->Match(decoded.data(), n, rs, c.scale, c.offset, inCube ? cls.partial : c.allBoxes, matches.data());
    const uint8_t keep = c.keepInside ? 1 : 0;
    const size_t kept = static_cast<size_t>(std::count(matches.begin(), matches.end(), keep));
    if (&decoded != &r.data) r.data.resize(kept * rs);
    // In order; when the records are decoded in the result, a record only moves towards its start.
    size_t at = 0;
    for (size_t i = 0; i < n; ++i) {
        if (matches[i] != keep) continue;
        const uint8_t* record = decoded.data() + i * rs;
        if (at != i || &decoded != &r.data) std::copy(record, record + rs, r.data.data() + at * rs);
        r.extent.AddRecord(r.data.data() + at * rs);
        ++at;
    }
    if (kept > 0) {
        r.data.resize(kept * rs);
        r.kind = NodeResult::Kind::kRecords;
        r.count = static_cast<uint32_t>(kept);
    } else {
        std::vector<uint8_t>().swap(r.data);
    }
    ReleaseIfLarge(records);
    ReleaseIfLarge(matches);
    return Status();
}

void ProcessNode(const Context& c, size_t i, NodeResult& r) {
    const HierarchyNode& node = *c.nodes[i];
    const NodeClass& cls = c.classes[i];
    if (cls.kept == Kept::kNone) return;
    r.status = (cls.kept == Kept::kAll && c.copyChunks) ? CopyNode(c, node, r) : ClipNode(c, node, cls, r);
}

// A chunk on its way to the writer: compressed by a task, or ready.
struct Pending {
    uint32_t count = 0;
    std::vector<uint8_t> records;  // until compressed
    std::vector<uint8_t> chunk;
    Status status;
    std::atomic<bool> done{false};
};

}  // namespace

Status ClipCopc(const std::string& input, const std::string& output, const ClipOptions& options, ClipResult* result,
                ClipStats* stats) {
    if (io::SameFile(input, output)) return InvalidArgument("the output is the input");
    DDBT_ASSIGN_OR_RETURN(const ClipVolumes volumes, ClipVolumes::Create(options.boxes, options.match));
    DDBT_ASSIGN_OR_RETURN(const std::shared_ptr<const CopcFile> file, CopcFile::Open(input));
    DDBT_ASSIGN_OR_RETURN(Selection selection, file->hierarchy().All(NodeOrder::kFileOrder));

    Context c;
    c.file = file.get();
    c.volumes = &volumes;
    c.keepInside = options.keepInside;
    c.copyChunks = ChunksFitLazWriter(*file);
    c.nodes = std::move(selection.nodes);
    c.format = file->pointFormat();
    c.extraBytes = file->extraBytes();
    c.recordSize = las::BaseRecordSize(c.format) + static_cast<size_t>(c.extraBytes);
    c.scale = file->header().scale;
    c.offset = file->header().offset;
    const size_t nodeCount = c.nodes.size();
    uint64_t sourcePoints = 0;
    for (const HierarchyNode* node : c.nodes) sourcePoints += static_cast<uint64_t>(node->pointCount);

    // The pool of the pass: the shared one, or one of the threads asked for, the caller one of them.
    const std::unique_ptr<exec::ThreadPool> ownPool = exec::MakeCappedPool(options.threads, "ddbt-clip");
    exec::ThreadPool& pool = ownPool ? *ownPool : exec::DefaultPool();
    const size_t threads = pool.Size() + 1;

    // What each node holds for the output, before any of them is read. The margin covers the
    // points that the quantisation of the coordinates puts outside the cube of their node.
    double finest = 0;
    for (size_t a = 0; a < 3; ++a) finest = std::max(finest, std::fabs(c.scale[a]));
    c.margin = 4 * finest;
    c.allBoxes = volumes.size() == kMaxClipBoxes ? ~uint64_t{0} : (uint64_t{1} << volumes.size()) - 1;
    // A node that is decoded is checked against its cube (InItsCube); one that is not read is
    // never seen. A file whose header says that its points leave the cube of the root has nodes
    // whose points are not where their cube says: none of its nodes is left unread.
    const bool cubesHold = InGrownCube(file->hierarchy().NodeBounds(NodeKey{0, 0, 0, 0}), c.margin,
                                       file->header().min, file->header().max);
    c.classes.resize(nodeCount);
    exec::ParallelFor(pool, 0, nodeCount, 256, [&](size_t lo, size_t hi) {
        for (size_t i = lo; i < hi; ++i) {
            uint64_t partial = 0;
            const ClipOverlap overlap =
                volumes.Classify(file->hierarchy().NodeBounds(c.nodes[i]->key), c.margin, &partial);
            const Kept kept = KeptOf(overlap, options.keepInside);
            c.classes[i] =
                kept == Kept::kNone && !cubesHold ? NodeClass{Kept::kSome, c.allBoxes} : NodeClass{kept, partial};
        }
    });
    ClipStats counted;
    counted.nodes = nodeCount;
    bool anyKept = false, everyNodeKept = true;
    for (const NodeClass& k : c.classes) {
        anyKept = anyKept || k.kept != Kept::kNone;
        everyNodeKept = everyNodeKept && k.kept == Kept::kAll;
        if (k.kept == Kept::kNone) ++counted.skipped;
        else if (k.kept == Kept::kAll && c.copyChunks) ++counted.copied;
        else ++counted.clipped;
    }
    auto report = [&] {
        if (stats != nullptr) *stats = counted;
    };
    if (!anyKept) {
        report();
        return Refused(options.keepInside ? kNothingMatches : kEverythingMatches);
    }
    if (!options.keepInside && everyNodeKept && cubesHold) {
        report();
        return Refused(kNothingMatches);
    }
    if (options.keepGoing && !options.keepGoing(0.0)) return Cancelled("Canceled");

    DDBT_ASSIGN_OR_RETURN(LazFileFields fields, LazFieldsOfCopc(*file));
    DDBT_ASSIGN_OR_RETURN(const std::unique_ptr<LazWriter> writer, LazWriter::Create(output, std::move(fields), options.maxBytes));

    // A window of nodes ahead of the one that is committed; the output is written in node order.
    std::vector<NodeResult> results(nodeCount);
    std::deque<std::unique_ptr<Pending>> queue;
    exec::TaskGroup encodes(pool);  // after `queue`: waited for first
    std::vector<std::unique_ptr<exec::TaskGroup>> groups(nodeCount);
    const size_t window = std::max<size_t>(4, 4 * threads);
    size_t launched = 0;
    auto launch = [&](size_t upTo) {
        while (launched < upTo && launched < nodeCount) {
            const size_t i = launched++;
            groups[i] = std::make_unique<exec::TaskGroup>(pool);
            groups[i]->Spawn([&c, &results, i] { ProcessNode(c, i, results[i]); });
        }
    };

    PointExtent extent;
    std::vector<uint8_t> gathered;  // records waiting for a chunk
    uint32_t gatheredCount = 0;
    uint64_t kept = 0;
    auto flush = [&](bool all) -> Status {
        if (all || queue.size() > 4 * threads) encodes.Wait();
        while (!queue.empty() && queue.front()->done.load(std::memory_order_acquire)) {
            Pending& p = *queue.front();
            DDBT_TRY(p.status);
            DDBT_TRY(writer->AddChunk(p.count, p.chunk));
            queue.pop_front();
        }
        return Status();
    };
    auto compress = [&] {
        auto p = std::make_unique<Pending>();
        p->count = gatheredCount;
        p->records = std::move(gathered);
        gathered.clear();
        gatheredCount = 0;
        Pending* raw = p.get();
        queue.push_back(std::move(p));
        encodes.Spawn([raw, &c] {
            raw->status = EncodeNode(c.format, c.format, c.extraBytes, raw->records.data(), raw->count, raw->chunk);
            std::vector<uint8_t>().swap(raw->records);
            raw->done.store(true, std::memory_order_release);
        });
    };

    uint64_t read = 0;
    for (size_t i = 0; i < nodeCount; ++i) {
        launch(i + window);
        groups[i]->Wait();
        groups[i].reset();
        NodeResult& r = results[i];
        DDBT_TRY(r.status);
        read += static_cast<uint64_t>(c.nodes[i]->pointCount);
        if (c.classes[i].kept == Kept::kAll && c.copyChunks && r.kind != NodeResult::Kind::kChunk) {
            --counted.copied;  // a point outside the cube of the node: tested point by point
            ++counted.clipped;
        }
        if (r.kind != NodeResult::Kind::kNothing) {
            extent.Merge(r.extent);
            kept += r.count;
            if (r.kind == NodeResult::Kind::kChunk) {
                if (gatheredCount > 0) compress();  // the points stay in the order of the nodes
                auto p = std::make_unique<Pending>();
                p->count = r.count;
                p->chunk = std::move(r.data);
                p->done.store(true, std::memory_order_release);
                queue.push_back(std::move(p));
            } else {
                gathered.insert(gathered.end(), r.data.begin(), r.data.end());
                gatheredCount += r.count;
                if (gatheredCount >= kChunkPoints) compress();
            }
            std::vector<uint8_t>().swap(r.data);
        }
        DDBT_TRY(flush(false));
        if (options.keepGoing && !options.keepGoing(static_cast<double>(read) / static_cast<double>(sourcePoints)))
            return Cancelled("Canceled");
    }
    if (gatheredCount > 0) compress();
    DDBT_TRY(flush(true));
    report();

    if (kept == 0) return Refused(options.keepInside ? kNothingMatches : kEverythingMatches);
    if (!options.keepInside && kept == sourcePoints) return Refused(kNothingMatches);
    uint64_t size = 0;
    DDBT_TRY(writer->Finish(extent, &size));
    if (result != nullptr) {
        result->points = kept;
        result->sourcePoints = sourcePoints;
        result->bytes = size;
    }
    return Status();
}

}  // namespace ddbt::copc::build
