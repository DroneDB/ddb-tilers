// SPDX-License-Identifier: MPL-2.0
#include "copc/build/copc_writer.h"

#include <algorithm>
#include <functional>
#include <unordered_map>

#include "copc/build/las_bytes.h"
#include "copc/build/morton.h"
#include "copc/las/las_header.h"
#include "core/io/out_file.h"

namespace ddbt::copc::build {

namespace {

constexpr size_t kHeader14 = las::kHeaderSize14;
constexpr size_t kEvlrHeader = las::kEvlrHeaderSize;

struct NodeRec {
    int depth;
    uint64_t prefix;
    uint64_t offset;
    int32_t bytes;
    int32_t count;
};

uint64_t MapKey(int depth, uint64_t prefix) { return (static_cast<uint64_t>(depth) << 58) | prefix; }

}  // namespace

std::vector<uint8_t> CopcVlrBytes(const CopcHeaderFields& f, const Cube& cube, double spacing, uint64_t rootHierOffset,
                                  uint64_t rootHierSize, double gpsMin, double gpsMax, uint32_t* vlrCount) {
    ByteWriter b;
    uint32_t n = 0;
    AppendVlrHeader(b, "copc", 1, 160, "COPC info VLR");
    b.Put<double>(cube.center[0]);
    b.Put<double>(cube.center[1]);
    b.Put<double>(cube.center[2]);
    b.Put<double>(cube.halfSize);
    b.Put<double>(spacing);
    b.Put<uint64_t>(rootHierOffset);
    b.Put<uint64_t>(rootHierSize);
    b.Put<double>(gpsMin);
    b.Put<double>(gpsMax);
    for (int i = 0; i < 11; ++i) b.Put<uint64_t>(0);
    ++n;
    AppendLazVlr(b, f.format, f.extraBytes);
    ++n;
    // Sizes beyond a VLR are refused by CheckHeaderFields.
    if (!f.wkt.empty() && f.wkt.size() + 1 <= kMaxVlrPayload) {
        AppendVlrHeader(b, "LASF_Projection", 2112, static_cast<uint16_t>(f.wkt.size() + 1), "");
        b.PutRaw(f.wkt.data(), f.wkt.size());
        b.Put<uint8_t>(0);
        ++n;
    }
    if (!f.extraBytesVlr.empty() && f.extraBytesVlr.size() <= kMaxVlrPayload) {
        AppendVlrHeader(b, "LASF_Spec", 4, static_cast<uint16_t>(f.extraBytesVlr.size()), "");
        b.PutRaw(f.extraBytesVlr.data(), f.extraBytesVlr.size());
        ++n;
    }
    if (vlrCount) *vlrCount = n;
    return std::move(b.v);
}

struct CopcWriter::State {
    CopcHeaderFields f;
    io::OutFile out;
    uint32_t vlrCount = 0;
    uint64_t pointDataOffset = 0;
    std::vector<NodeRec> nodes;
    LazPointData data;
    uint64_t points = 0;
};

CopcWriter::CopcWriter() : s_(std::make_unique<State>()) {}
CopcWriter::~CopcWriter() = default;

Status CheckHeaderFields(const CopcHeaderFields& fields) {
    if (fields.format < 6 || fields.format > 8) return InvalidArgument("COPC point format must be 6, 7 or 8");
    if (fields.wkt.size() + 1 > kMaxVlrPayload)
        return InvalidArgument("the WKT of the coordinate system has " + std::to_string(fields.wkt.size()) +
                               " characters, more than its LAS record holds (" + std::to_string(kMaxVlrPayload - 1) + ")");
    if (fields.extraBytesVlr.size() > kMaxVlrPayload)
        return InvalidArgument("the extra-bytes descriptors take " + std::to_string(fields.extraBytesVlr.size()) +
                               " bytes, more than their LAS record holds (" + std::to_string(kMaxVlrPayload) + ")");
    // The COPC readers of the browsers (copc.js) refuse a whole file whose extra-bytes record has
    // a deprecated array type; the builder writes such an array as scalars (las::ScalarExtraBytes).
    if (las::HasNonScalarExtraBytes(fields.extraBytesVlr))
        return InvalidArgument("an extra-bytes descriptor has an array type (11-30) or an unknown type; a COPC holds scalars only");
    return Status();
}

Expected<std::unique_ptr<CopcWriter>> CopcWriter::Create(const std::string& path, const CopcHeaderFields& fields,
                                                         uint64_t preallocate) {
    DDBT_TRY(CheckHeaderFields(fields));
    std::unique_ptr<CopcWriter> w(new CopcWriter());
    State& s = *w->s_;
    s.f = fields;
    io::OutFileOptions o;
    o.preallocate = preallocate;
    DDBT_ASSIGN_OR_RETURN(s.out, io::OutFile::Create(path, o));
    const std::vector<uint8_t> vlrs = CopcVlrBytes(fields, Cube{}, 0, 0, 0, 0, 0, &s.vlrCount);
    s.pointDataOffset = kHeader14 + vlrs.size();
    DDBT_TRY(s.data.Begin(s.out, s.pointDataOffset));
    return w;
}

Status CopcWriter::AddNode(int depth, uint64_t prefix, uint32_t count, std::span<const uint8_t> chunk) {
    State& s = *s_;
    if (count == 0) {
        s.nodes.push_back({depth, prefix, 0, 0, 0});
        return Status();
    }
    if (chunk.size() > static_cast<size_t>(INT32_MAX)) return OverflowError("COPC node chunk larger than 2 GiB");
    const uint64_t off = s.out.Tell();
    DDBT_TRY(s.data.Append(s.out, count, chunk));
    s.nodes.push_back({depth, prefix, off, static_cast<int32_t>(chunk.size()), static_cast<int32_t>(count)});
    s.points += count;
    return Status();
}

Status CopcWriter::Finish(const CopcFinalInfo& info, CopcWriteStats* stats) {
    State& s = *s_;
    const CopcHeaderFields& f = s.f;
    // Chunk table.
    DDBT_ASSIGN_OR_RETURN(const std::vector<uint8_t> table, s.data.TableBytes());
    DDBT_TRY(s.data.Finish(s.out, table));
    // Hierarchy.
    std::unordered_map<uint64_t, size_t> index;
    index.reserve(s.nodes.size() * 2);
    for (size_t i = 0; i < s.nodes.size(); ++i) index.emplace(MapKey(s.nodes[i].depth, s.nodes[i].prefix), i);
    if (index.find(MapKey(0, 0)) == index.end()) {
        // An empty cloud: a root without points.
        s.nodes.push_back({0, 0, 0, 0, 0});
        index.emplace(MapKey(0, 0), s.nodes.size() - 1);
    }
    // Subtree node counts (deepest first).
    std::vector<size_t> order(s.nodes.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return s.nodes[a].depth > s.nodes[b].depth; });
    std::vector<uint64_t> subtree(s.nodes.size(), 1);
    int maxDepth = 0;
    for (size_t i : order) {
        const NodeRec& n = s.nodes[i];
        maxDepth = std::max(maxDepth, n.depth);
        if (n.depth == 0) continue;
        auto it = index.find(MapKey(n.depth - 1, n.prefix >> 3));
        if (it == index.end()) return InternalError("COPC hierarchy: a node without its parent");
        subtree[it->second] += subtree[i];
    }

    const uint64_t evlrOffset = s.out.Tell();
    DDBT_TRY(s.out.Append(std::vector<uint8_t>(kEvlrHeader, 0)));
    const uint64_t hierStart = s.out.Tell();
    uint64_t pages = 0;
    constexpr int kLevelBreak = 4;
    constexpr uint64_t kMinHierarchySize = 50;
    struct PageRef {
        uint64_t offset;
        int32_t bytes;
    };
    auto entryBytes = [&](ByteWriter& b, const NodeRec& n, uint64_t off, int32_t bytes, int32_t count) {
        uint32_t x, y, z;
        MortonDecode(n.prefix, x, y, z);
        b.Put<int32_t>(n.depth);
        b.Put<int32_t>(static_cast<int32_t>(x));
        b.Put<int32_t>(static_cast<int32_t>(y));
        b.Put<int32_t>(static_cast<int32_t>(z));
        b.Put<uint64_t>(off);
        b.Put<int32_t>(bytes);
        b.Put<int32_t>(count);
    };
    Status err;
    std::function<PageRef(size_t)> emitPage = [&](size_t rootIdx) -> PageRef {
        ByteWriter page;
        const NodeRec& root = s.nodes[rootIdx];
        entryBytes(page, root, root.offset, root.bytes, root.count);
        const int stop = root.depth + kLevelBreak;
        std::function<void(size_t)> children = [&](size_t pi) {
            const NodeRec& p = s.nodes[pi];
            for (size_t c = 0; c < 8; ++c) {
                auto it = index.find(MapKey(p.depth + 1, p.prefix * 8 + static_cast<uint64_t>(c)));
                if (it == index.end()) continue;
                const NodeRec& ch = s.nodes[it->second];
                if (ch.depth != stop || subtree[it->second] <= kMinHierarchySize) {
                    entryBytes(page, ch, ch.offset, ch.bytes, ch.count);
                    children(it->second);
                } else {
                    const PageRef ref = emitPage(it->second);
                    entryBytes(page, ch, ref.offset, ref.bytes, -1);
                }
            }
        };
        children(rootIdx);
        PageRef ref{s.out.Tell(), static_cast<int32_t>(page.v.size())};
        if (err.ok()) err = s.out.Append(page.v);
        ++pages;
        return ref;
    };
    const PageRef rootPage = emitPage(index.at(MapKey(0, 0)));
    DDBT_TRY(err);
    const uint64_t hierEnd = s.out.Tell();
    {
        ByteWriter e;
        AppendEvlrHeader(e, "copc", 1000, hierEnd - hierStart, "EPT Hierarchy");
        DDBT_TRY(s.out.WriteAt(evlrOffset, e.v));
    }
    // VLRs with the root page, header, chunk table offset.
    uint32_t vlrCount = 0;
    const std::vector<uint8_t> vlrs = CopcVlrBytes(f, info.cube, info.spacing, rootPage.offset,
                                                   static_cast<uint64_t>(rootPage.bytes), info.gpsTimeMin, info.gpsTimeMax,
                                                   &vlrCount);
    if (kHeader14 + vlrs.size() != s.pointDataOffset) return InternalError("COPC VLR area changed size");
    Las14Header h;
    h.fileSourceId = f.fileSourceId;
    h.globalEncoding = static_cast<uint16_t>(f.globalEncoding | las::kGlobalEncodingWkt);
    h.projectId = f.projectId;
    h.systemId = f.systemId;
    h.software = f.software;
    h.creationDoy = f.creationDoy;
    h.creationYear = f.creationYear;
    h.pointDataOffset = static_cast<uint32_t>(s.pointDataOffset);
    h.vlrCount = vlrCount;
    h.format = f.format;
    h.extraBytes = f.extraBytes;
    h.scale = f.scale;
    h.offset = f.offset;
    h.min = info.min;
    h.max = info.max;
    h.evlrOffset = evlrOffset;
    h.evlrCount = 1;
    h.points = s.points;
    h.pointsByReturn = info.pointsByReturn;
    DDBT_TRY(s.out.WriteAt(0, Las14HeaderBytes(h)));
    DDBT_TRY(s.out.WriteAt(kHeader14, vlrs));
    const uint64_t size = s.out.Size();
    DDBT_TRY(s.out.Finish());
    if (stats) {
        stats->points = s.points;
        stats->nodes = s.nodes.size();
        stats->chunks = s.data.chunks();
        stats->pages = pages;
        stats->fileSize = size;
        stats->maxDepth = maxDepth;
        stats->levels.assign(static_cast<size_t>(maxDepth) + 1, OctreeLevel{});
        for (size_t d = 0; d < stats->levels.size(); ++d) stats->levels[d].depth = static_cast<int>(d);
        stats->maxNodePoints = 0;
        for (const NodeRec& n : s.nodes) {
            OctreeLevel& l = stats->levels[static_cast<size_t>(n.depth)];
            const auto count = static_cast<uint64_t>(n.count);
            ++l.nodes;
            l.points += count;
            stats->maxNodePoints = std::max(stats->maxNodePoints, count);
        }
    }
    return Status();
}

}  // namespace ddbt::copc::build
