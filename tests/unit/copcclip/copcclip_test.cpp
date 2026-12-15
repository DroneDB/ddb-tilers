// SPDX-License-Identifier: MPL-2.0
//
// The clip of a COPC (ClipCopc): the points written are those a check of every point of the
// COPC against the box rule gives, field for field, with a header that describes them and the
// records of the COPC; the bytes do not depend on the threads; a clip that writes nothing, goes
// over its limit or is stopped leaves no file; nodes that cannot hold a point to keep are not read.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numbers>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "copc/build/copc_builder.h"
#include "copc/build/copc_clip.h"
#include "copc/build/laz_writer.h"
#include "copc/copc/copc_file.h"
#include "copc/readers/las_reader.h"
#include "../copcbuild/synth_las.h"  // before copc_test_util.h: both name a MultisetHash
#include "../copc/copc_test_util.h"
#include "../test_env.h"

namespace ddbt::copc::build {
namespace {

namespace fs = std::filesystem;
namespace syn = copc::testing;

constexpr const char* kNothingMatches = "No point of the cloud matches the clip volumes.";
constexpr const char* kEverythingMatches = "Every point of the cloud matches the clip volumes: nothing is left to export.";

const char* kWkt =
    "PROJCS[\"WGS 84 / UTM zone 15N\",GEOGCS[\"WGS 84\",DATUM[\"WGS_1984\",SPHEROID[\"WGS 84\",6378137,298.257223563]],"
    "PRIMEM[\"Greenwich\",0],UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],"
    "PARAMETER[\"latitude_of_origin\",0],PARAMETER[\"central_meridian\",-93],PARAMETER[\"scale_factor\",0.9996],"
    "PARAMETER[\"false_easting\",500000],PARAMETER[\"false_northing\",0],UNIT[\"metre\",1],AUTHORITY[\"EPSG\",\"32615\"]]";

// A fresh folder for a test.
struct Scratch {
    explicit Scratch(const std::string& name) : dir(fs::temp_directory_path() / ("ddbt-copcclip-" + name + "-" + ddbt::test::ProcessIdString())) {
        fs::remove_all(dir);
        fs::create_directories(dir);
    }
    ~Scratch() {
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
    std::string In(const std::string& name) const { return (dir / name).string(); }
    // The files of the folder, sorted: a failed clip must leave none of its own.
    std::vector<std::string> Files() const {
        std::vector<std::string> names;
        for (const auto& e : fs::directory_iterator(dir)) names.push_back(e.path().filename().string());
        std::sort(names.begin(), names.end());
        return names;
    }
    fs::path dir;
};

// Every record of a LAS / LAZ file, in file order, and its header.
struct Points {
    las::LasMetadata meta;
    size_t recordSize = 0;
    std::vector<uint8_t> records;
    size_t count() const { return recordSize == 0 ? 0 : records.size() / recordSize; }
    const uint8_t* at(size_t i) const { return records.data() + i * recordSize; }
};

Points ReadPoints(const std::string& path) {
    Points p;
    auto reader = readers::LasReader::Open(path);
    EXPECT_TRUE(reader.ok()) << reader.status().ToString();
    if (!reader.ok()) return p;
    p.meta = (*reader)->metadata();
    p.recordSize = p.meta.header.pointRecordLength;
    for (size_t t = 0; t < (*reader)->TaskCount(); ++t) {
        std::vector<uint8_t> part;
        const Status s = (*reader)->ReadRawRecords(t, static_cast<uint32_t>((*reader)->TaskPoints(t)), part);
        EXPECT_TRUE(s.ok()) << s.ToString();
        p.records.insert(p.records.end(), part.begin(), part.end());
    }
    return p;
}

// A COPC of a synthetic cloud of `format` and `extraBytes` extra bytes, built by the builder, and
// every record in it.
struct Cloud {
    std::string path;
    Points source;
};

Cloud MakeCloud(const Scratch& dir, int format, uint16_t extraBytes, uint64_t points = 40000, uint32_t seed = 3) {
    syn::SynthLas s;
    s.format = format;
    s.minor = 4;
    s.laz = true;
    s.extraBytes = extraBytes;
    s.wkt = kWkt;
    if (extraBytes == 5) {
        for (const auto& [type, name] : {std::pair<uint8_t, const char*>{3, "a"}, {1, "b"}, {1, "c"}, {1, "d"}}) {
            syn::SynthExtraBytes e;
            e.dataType = type;
            e.name = name;
            syn::AppendExtraBytesDescriptor(s.extraBytesVlr, e);
        }
    }
    syn::FillRandom(s, points, seed);
    const std::string in = dir.In("in.laz"), out = dir.In("cloud.copc.laz");
    EXPECT_TRUE(syn::WriteBytes(in, syn::BuildLasBytes(s)));
    CopcBuildOptions o;
    o.lod.leafMax = 1000;
    o.lod.hoistMin = 30;
    o.metadata = false;
    o.threads = 4;
    const Status st = BuildCopc(in, out, o, nullptr);
    EXPECT_TRUE(st.ok()) << st.ToString();
    fs::remove(in);
    Cloud c;
    c.path = out;
    c.source = ReadPoints(out);
    EXPECT_EQ(c.source.count(), points);
    return c;
}

// ---- boxes ---------------------------------------------------------------------------------

ClipBox Axis(std::array<double, 3> center, std::array<double, 3> size) {
    ClipBox b;
    b.center = center;
    for (size_t i = 0; i < 3; ++i) b.axes[i][i] = size[i];
    return b;
}

// A box turned by `about` degrees around z, then by `tilt` degrees around x.
ClipBox Turned(std::array<double, 3> center, double about, double tilt, std::array<double, 3> size) {
    const double ca = std::cos(about * std::numbers::pi / 180), sa = std::sin(about * std::numbers::pi / 180);
    const double cb = std::cos(tilt * std::numbers::pi / 180), sb = std::sin(tilt * std::numbers::pi / 180);
    const std::array<std::array<double, 3>, 3> columns = {{{ca, sa, 0}, {-sa * cb, ca * cb, sb}, {sa * sb, -ca * sb, cb}}};
    ClipBox b;
    b.center = center;
    for (size_t i = 0; i < 3; ++i)
        for (size_t k = 0; k < 3; ++k) b.axes[i][k] = columns[i][k] * size[i];
    return b;
}

// The cloud spans 4000 m in each direction around (500000, 4000000, 0).
const ClipBox kTurned = Turned({500300, 3999500, 20}, 30, 20, {1400, 1000, 900});
const ClipBox kStraight = Axis({499100, 4000700, -50}, {800, 800, 1200});
// Meets the turned box: a point can be inside both.
const ClipBox kAcross = Axis({500100, 3999900, -100}, {1500, 1500, 1500});

// The rule, written out again for the check of every point.
bool InsideBox(const ClipBox& b, const std::array<double, 3>& p) {
    for (size_t i = 0; i < 3; ++i) {
        double t = 0, length2 = 0;
        for (size_t k = 0; k < 3; ++k) {
            t += (p[k] - b.center[k]) * b.axes[i][k];
            length2 += b.axes[i][k] * b.axes[i][k];
        }
        if (std::fabs(t) > length2 / 2) return false;
    }
    return true;
}

bool Matches(const ClipOptions& o, const Points& cloud, size_t i) {
    const las::LasHeader& h = cloud.meta.header;
    std::array<double, 3> p;
    for (size_t a = 0; a < 3; ++a) p[a] = LoadLE<int32_t>(cloud.at(i) + 4 * a) * h.scale[a] + h.offset[a];
    bool any = false, all = true;
    for (const ClipBox& b : o.boxes) {
        const bool in = InsideBox(b, p);
        any = any || in;
        all = all && in;
    }
    return o.match == ClipMatch::kAny ? any : all;
}

// The records of the cloud that the options keep, by the check of every point.
std::vector<uint8_t> BruteForce(const Cloud& cloud, const ClipOptions& o) {
    std::vector<uint8_t> kept;
    for (size_t i = 0; i < cloud.source.count(); ++i) {
        if (Matches(o, cloud.source, i) != o.keepInside) continue;
        kept.insert(kept.end(), cloud.source.at(i), cloud.source.at(i) + cloud.source.recordSize);
    }
    return kept;
}

// What the header of a file with these records has to say of them.
void ExpectHeaderDescribes(const Points& clip, const Points& source, const std::vector<uint8_t>& expected) {
    const las::LasHeader& h = clip.meta.header;
    const las::LasHeader& s = source.meta.header;
    const size_t rs = source.recordSize, n = expected.size() / rs;
    EXPECT_EQ(h.pointCount, n);
    EXPECT_EQ(h.legacyPointCount, 0u);
    std::array<uint64_t, 15> byReturn{};
    std::array<double, 3> min{1e300, 1e300, 1e300}, max{-1e300, -1e300, -1e300};
    for (size_t i = 0; i < n; ++i) {
        const uint8_t* r = expected.data() + i * rs;
        if ((r[14] & 15) >= 1) ++byReturn[static_cast<size_t>((r[14] & 15) - 1)];
        for (size_t a = 0; a < 3; ++a) {
            const double v = LoadLE<int32_t>(r + 4 * a) * s.scale[a] + s.offset[a];
            min[a] = std::min(min[a], v);
            max[a] = std::max(max[a], v);
        }
    }
    EXPECT_EQ(h.pointsByReturn, byReturn);
    for (size_t a = 0; a < 3; ++a) {
        EXPECT_NEAR(h.min[a], min[a], 1e-9) << a;
        EXPECT_NEAR(h.max[a], max[a], 1e-9) << a;
    }
    // LAS 1.4 compressed, the point format, scale, offset and identity of the COPC.
    EXPECT_EQ(h.versionMajor, 1);
    EXPECT_EQ(h.versionMinor, 4);
    EXPECT_TRUE(h.compressed);
    EXPECT_EQ(h.pointFormat, s.pointFormat);
    EXPECT_EQ(h.pointRecordLength, s.pointRecordLength);
    EXPECT_EQ(h.scale, s.scale);
    EXPECT_EQ(h.offset, s.offset);
    EXPECT_EQ(h.globalEncoding, s.globalEncoding);
    EXPECT_EQ(h.systemIdentifier, s.systemIdentifier);
    EXPECT_EQ(h.generatingSoftware, s.generatingSoftware);
    EXPECT_EQ(h.creationDayOfYear, s.creationDayOfYear);
    EXPECT_EQ(h.creationYear, s.creationYear);
    EXPECT_EQ(h.fileSourceId, s.fileSourceId);
    EXPECT_EQ(h.projectId, s.projectId);
    // Not a COPC.
    EXPECT_FALSE(clip.meta.copcInfo.has_value());
    EXPECT_FALSE(clip.meta.copcHierarchy.has_value());
    for (const las::VlrRecord& r : clip.meta.vlrs) EXPECT_NE(r.userId, "copc");
    for (const las::VlrRecord& r : clip.meta.evlrs) EXPECT_NE(r.userId, "copc");
    // The CRS and the extra-bytes descriptors of the COPC.
    EXPECT_EQ(clip.meta.wkt, source.meta.wkt);
    ASSERT_EQ(clip.meta.extraBytes.size(), source.meta.extraBytes.size());
    const las::VlrRecord *a = clip.meta.FindVlr("LASF_Spec", 4), *b = source.meta.FindVlr("LASF_Spec", 4);
    EXPECT_EQ(a == nullptr, b == nullptr);
    if (a != nullptr && b != nullptr) {
        EXPECT_EQ(a->payload, b->payload);
    }
}

struct ClipRun {
    Status status;
    ClipResult result;
    ClipStats stats;
};

ClipRun Clip(const Cloud& cloud, const std::string& out, const ClipOptions& o) {
    ClipRun r;
    r.status = ClipCopc(cloud.path, out, o, &r.result, &r.stats);
    return r;
}

ClipOptions Options(bool inside, ClipMatch match, std::vector<ClipBox> boxes) {
    ClipOptions o;
    o.keepInside = inside;
    o.match = match;
    o.boxes = std::move(boxes);
    return o;
}

// ---- tests ---------------------------------------------------------------------------------

// Every record written is a record of the COPC that the rule keeps, and every such record is written:
// the points inside, the points outside, with a box turned in all three directions and one that is not, any or all.
TEST(CopcClip, PointsWrittenAreTheBruteForceSetOfEveryFormat) {
    struct Row {
        int format;
        uint16_t extraBytes;
    };
    for (const Row row : {Row{6, 0}, Row{7, 5}, Row{8, 5}}) {
        SCOPED_TRACE("format " + std::to_string(row.format) + ", " + std::to_string(row.extraBytes) + " extra bytes");
        const Scratch dir("brute-" + std::to_string(row.format));
        const Cloud cloud = MakeCloud(dir, row.format, row.extraBytes);
        for (const ClipMatch match : {ClipMatch::kAny, ClipMatch::kAll}) {
            uint64_t both = 0;
            for (const bool inside : {true, false}) {
                SCOPED_TRACE(std::string(inside ? "inside" : "outside") + (match == ClipMatch::kAny ? ", any" : ", all"));
                const ClipOptions o = Options(inside, match, match == ClipMatch::kAny ? std::vector<ClipBox>{kTurned, kStraight} : std::vector<ClipBox>{kTurned, kAcross});
                const std::vector<uint8_t> expected = BruteForce(cloud, o);
                ASSERT_GT(expected.size(), 0u);
                ASSERT_LT(expected.size(), cloud.source.records.size());
                const std::string out = dir.In("clip.laz");
                const ClipRun run = Clip(cloud, out, o);
                ASSERT_TRUE(run.status.ok()) << run.status.ToString();
                const Points clip = ReadPoints(out);
                EXPECT_EQ(run.result.points, expected.size() / cloud.source.recordSize);
                EXPECT_EQ(run.result.sourcePoints, cloud.source.count());
                EXPECT_EQ(run.result.bytes, fs::file_size(out));
                EXPECT_TRUE(clip.records == expected) << "every field of every record, in the order of the COPC";
                ExpectHeaderDescribes(clip, cloud.source, expected);
                both += run.result.points;
                fs::remove(out);
            }
            EXPECT_EQ(both, cloud.source.count()) << "inside and outside hold each point once";
        }
    }
}

// The same clip with 1, 2, 7 and 30 threads, and on the shared pool, gives the same bytes.
TEST(CopcClip, BytesDoNotDependOnTheThreads) {
    const Scratch dir("threads");
    const Cloud cloud = MakeCloud(dir, 7, 5, 60000);
    for (const bool inside : {true, false}) {
        SCOPED_TRACE(inside ? "inside" : "outside");
        std::vector<std::vector<uint8_t>> outputs;
        for (const size_t threads : {size_t{1}, size_t{2}, size_t{7}, size_t{30}, size_t{0}}) {
            ClipOptions o = Options(inside, ClipMatch::kAny, {kTurned, kStraight});
            o.threads = threads;
            const std::string out = dir.In("t" + std::to_string(threads) + ".laz");
            const ClipRun run = Clip(cloud, out, o);
            ASSERT_TRUE(run.status.ok()) << run.status.ToString();
            outputs.push_back(syn::ReadBytes(out));
            fs::remove(out);
        }
        for (size_t i = 1; i < outputs.size(); ++i) EXPECT_TRUE(outputs[i] == outputs[0]) << "variant " << i;
    }
}

// A clip that writes nothing says why and leaves no file, not even a temporary one.
TEST(CopcClip, ARunThatWritesNothingIsRefusedAndLeavesNoFile) {
    const Scratch dir("refused");
    const Cloud cloud = MakeCloud(dir, 6, 0);
    const std::vector<std::string> before = dir.Files();
    struct Row {
        const char* name;
        bool inside;
        ClipBox box;
        const char* message;
    };
    // A box in the extent of the cloud that no point is in: the points are on a grid of 0.01 and it is 0.001 wide.
    const ClipBox gap = Axis({500000.005, 4000000.005, 0.005}, {0.001, 0.001, 0.001});
    const ClipBox far = Axis({0, 0, 0}, {10, 10, 10});
    const ClipBox everything = Axis({500000, 4000000, 0}, {20000, 20000, 20000});
    for (const Row& row : {Row{"inside, box far from the cloud", true, far, kNothingMatches},
                           Row{"inside, box between the points", true, gap, kNothingMatches},
                           Row{"outside, box far from the cloud (everything would be written)", false, far, kNothingMatches},
                           Row{"outside, box between the points (everything would be written)", false, gap, kNothingMatches},
                           Row{"outside, box that holds the cloud", false, everything, kEverythingMatches}}) {
        SCOPED_TRACE(row.name);
        const ClipRun run = Clip(cloud, dir.In("clip.laz"), Options(row.inside, ClipMatch::kAny, {row.box}));
        EXPECT_EQ(run.status.code(), StatusCode::kRefused);
        EXPECT_EQ(std::string(run.status.message()), row.message);
        EXPECT_EQ(dir.Files(), before);
    }
    // The cloud as a whole inside a box is a copy of the cloud, which is allowed.
    const ClipRun all = Clip(cloud, dir.In("all.laz"), Options(true, ClipMatch::kAny, {everything}));
    ASSERT_TRUE(all.status.ok()) << all.status.ToString();
    EXPECT_EQ(all.result.points, cloud.source.count());
    EXPECT_TRUE(ReadPoints(dir.In("all.laz")).records == cloud.source.records);
}

// More bytes than maxBytes: stopped, no file; the limit is checked on the chunks and on the whole file.
TEST(CopcClip, AFileOverTheLimitIsRefusedAndLeavesNoFile) {
    const Scratch dir("limit");
    const Cloud cloud = MakeCloud(dir, 7, 5);
    ClipOptions o = Options(false, ClipMatch::kAny, {kTurned});
    const std::string out = dir.In("clip.laz");
    const ClipRun free = Clip(cloud, out, o);
    ASSERT_TRUE(free.status.ok()) << free.status.ToString();
    const uint64_t size = fs::file_size(out);
    const std::vector<uint8_t> bytes = syn::ReadBytes(out);
    fs::remove(out);
    const std::vector<std::string> before = dir.Files();

    // 1000: the first chunk goes over it. size - 1: the chunks fit, the whole file with its table does not.
    for (const uint64_t limit : {uint64_t{1000}, size / 2, size - 1}) {
        SCOPED_TRACE("limit " + std::to_string(limit));
        o.maxBytes = limit;
        const ClipRun run = Clip(cloud, out, o);
        EXPECT_EQ(run.status.code(), StatusCode::kTooLarge) << run.status.ToString();
        EXPECT_EQ(dir.Files(), before);
    }
    o.maxBytes = size;
    const ClipRun exact = Clip(cloud, out, o);
    ASSERT_TRUE(exact.status.ok()) << exact.status.ToString();
    EXPECT_TRUE(syn::ReadBytes(out) == bytes);
}

// A run stopped by the caller leaves no file; the caller is told the fraction read, on its own thread.
TEST(CopcClip, ARunStoppedByTheCallerLeavesNoFile) {
    const Scratch dir("cancel");
    const Cloud cloud = MakeCloud(dir, 7, 5);
    const std::vector<std::string> before = dir.Files();
    for (const size_t stopAt : {size_t{1}, size_t{2}, size_t{40}}) {
        SCOPED_TRACE("stopped at the call " + std::to_string(stopAt));
        ClipOptions o = Options(true, ClipMatch::kAny, {kTurned, kStraight});
        o.threads = 4;
        std::vector<double> fractions;
        std::vector<std::thread::id> threads;
        o.keepGoing = [&](double fraction) {
            fractions.push_back(fraction);
            threads.push_back(std::this_thread::get_id());
            return fractions.size() < stopAt;
        };
        const ClipRun run = Clip(cloud, dir.In("clip.laz"), o);
        EXPECT_EQ(run.status.code(), StatusCode::kCancelled);
        EXPECT_EQ(fractions.size(), stopAt) << "nothing is read after the stop";
        for (const std::thread::id id : threads) EXPECT_EQ(id, std::this_thread::get_id());
        EXPECT_EQ(dir.Files(), before);
    }
    // Run to the end: from 0 to 1, never back.
    ClipOptions o = Options(true, ClipMatch::kAny, {kTurned, kStraight});
    std::vector<double> fractions;
    o.keepGoing = [&](double fraction) {
        fractions.push_back(fraction);
        return true;
    };
    ASSERT_TRUE(Clip(cloud, dir.In("clip.laz"), o).status.ok());
    ASSERT_GT(fractions.size(), 2u);
    EXPECT_EQ(fractions.front(), 0.0);
    EXPECT_DOUBLE_EQ(fractions.back(), 1.0);
    for (size_t i = 1; i < fractions.size(); ++i) EXPECT_GE(fractions[i], fractions[i - 1]);
}

// Options that are not valid are refused before anything is read.
TEST(CopcClip, OptionsThatAreNotValidAreRefused) {
    const Scratch dir("options");
    const Cloud cloud = MakeCloud(dir, 6, 0, 2000);
    const double inf = std::numeric_limits<double>::infinity();
    ClipBox noLength = kStraight, notFinite = kStraight, notFiniteCentre = kStraight;
    noLength.axes[1] = {0, 0, 0};
    notFinite.axes[2][0] = inf;
    notFiniteCentre.center[1] = std::nan("");
    std::vector<ClipBox> sixtyFive(65, kStraight);
    for (const auto& [name, boxes] : std::vector<std::pair<const char*, std::vector<ClipBox>>>{
             {"no box", {}}, {"65 boxes", sixtyFive}, {"an edge without length", {noLength}},
             {"an edge that is not finite", {notFinite}}, {"a centre that is not finite", {notFiniteCentre}}}) {
        SCOPED_TRACE(name);
        const ClipRun run = Clip(cloud, dir.In("clip.laz"), Options(true, ClipMatch::kAny, boxes));
        EXPECT_EQ(run.status.code(), StatusCode::kInvalidArgument);
    }
    // Sixty-four boxes are many but fine; the input is not the output, under any of its names.
    EXPECT_TRUE(Clip(cloud, dir.In("clip.laz"), Options(true, ClipMatch::kAny, std::vector<ClipBox>(64, kStraight))).status.ok());
    fs::create_directory_symlink(dir.dir, dir.dir / "link");
    for (const fs::path& same : {fs::path(cloud.path), dir.dir / "." / "cloud.copc.laz", dir.dir / "link" / "cloud.copc.laz"}) {
        SCOPED_TRACE(same.string());
        EXPECT_EQ(ClipCopc(cloud.path, same.string(), Options(true, ClipMatch::kAny, {kStraight})).code(), StatusCode::kInvalidArgument);
    }
    EXPECT_EQ(ClipCopc(dir.In("missing.copc.laz"), dir.In("clip.laz"), Options(true, ClipMatch::kAny, {kStraight})).code(),
              StatusCode::kNotFound);
}

// Nodes that cannot hold a point to keep are not decoded; nodes whose points are all kept are copied.
// The boxes are straight so that "the cube meets the box" is exact here, and the cubes are the ones of the hierarchy.
TEST(CopcClip, NodesThatCannotHoldAPointToKeepAreNotRead) {
    const Scratch dir("pruning");
    const Cloud cloud = MakeCloud(dir, 7, 0, 60000);
    auto file = CopcFile::Open(cloud.path);
    ASSERT_TRUE(file.ok());
    auto selection = (*file)->hierarchy().All();
    ASSERT_TRUE(selection.ok());
    ASSERT_GT(selection->nodes.size(), 20u);

    const ClipBox a = Axis({500000, 4000000, 0}, {900, 700, 6000}), b = Axis({500400, 4000300, 0}, {900, 900, 6000});
    struct Row {
        const char* name;
        bool inside;
        ClipMatch match;
    };
    for (const Row row : {Row{"inside, any", true, ClipMatch::kAny}, Row{"inside, all", true, ClipMatch::kAll},
                          Row{"outside, any", false, ClipMatch::kAny}, Row{"outside, all", false, ClipMatch::kAll}}) {
        SCOPED_TRACE(row.name);
        // Per node: the cube meets none, some or every box, and holds all of its points (inside the boxes' rule) or not.
        uint64_t none = 0, crossing = 0, held = 0;
        for (const HierarchyNode* n : selection->nodes) {
            const Box3 cube = (*file)->hierarchy().NodeBounds(n->key);
            int meets = 0, within = 0;
            for (const ClipBox& box : {a, b}) {
                const double lo[3] = {box.center[0] - box.axes[0][0] / 2, box.center[1] - box.axes[1][1] / 2,
                                      box.center[2] - box.axes[2][2] / 2};
                const double hi[3] = {box.center[0] + box.axes[0][0] / 2, box.center[1] + box.axes[1][1] / 2,
                                      box.center[2] + box.axes[2][2] / 2};
                const bool overlaps = cube.minX <= hi[0] && cube.maxX >= lo[0] && cube.minY <= hi[1] && cube.maxY >= lo[1] &&
                                      cube.minZ <= hi[2] && cube.maxZ >= lo[2];
                const bool contained = cube.minX >= lo[0] && cube.maxX <= hi[0] && cube.minY >= lo[1] && cube.maxY <= hi[1] &&
                                       cube.minZ >= lo[2] && cube.maxZ <= hi[2];
                meets += overlaps;
                within += contained;
            }
            const bool any = row.match == ClipMatch::kAny;
            const bool noPoint = any ? meets == 0 : meets < 2;     // no point of the node matches
            const bool everyPoint = any ? within > 0 : within == 2;  // every point of the node matches
            if (noPoint) ++none;
            else if (everyPoint) ++held;
            else ++crossing;
        }
        ASSERT_GT(none, 0u);
        ASSERT_GT(held + crossing, 0u);
        const ClipOptions o = Options(row.inside, row.match, {a, b});
        const ClipRun run = Clip(cloud, dir.In("clip.laz"), o);
        ASSERT_TRUE(run.status.ok()) << run.status.ToString();
        EXPECT_EQ(run.stats.nodes, selection->nodes.size());
        // What is not read: the nodes with no point to keep (inside: those no box meets; outside: those that boxes hold).
        const uint64_t skipped = row.inside ? none : held;
        const uint64_t copied = row.inside ? held : none;
        EXPECT_EQ(run.stats.skipped, skipped);
        EXPECT_EQ(run.stats.copied, copied);
        EXPECT_EQ(run.stats.clipped, crossing);
        fs::remove(dir.In("clip.laz"));
    }
}

// A COPC of another writer: its VLRs and EVLRs (GeoTIFF keys, a WKT, an extra-bytes descriptor of an array type,
// an EVLR beyond 64 KiB) are copied as they are but for the COPC records and the LAZ VLR, which is written again;
// a source whose LAZ VLR is not the one written has its nodes compressed again, and the points are the same.
// A source whose nodes hold points outside their cube (and whose header bounds leave the cube of the root) is
// clipped to the same points: the node a box holds is not copied whole, the nodes no box meets are read.
TEST(CopcClip, RecordsOfAnotherWriterAreCopiedAndItsChunksCompressedAgainWhenTheyDoNotFit) {
    struct Node {
        NodeKey key;
        int32_t spread;
        size_t count;
        std::array<int32_t, 3> at;  // where its points are, in the integers of the file
    };
    struct Row {
        uint32_t lazOptions;
        bool stray;       // points outside the cube of their node
        uint64_t copied;  // nodes copied as they are, inside
    };
    for (const Row row : {Row{0, false, 1}, Row{1, false, 0}, Row{0, true, 0}}) {
        SCOPED_TRACE("LAZ options " + std::to_string(row.lazOptions) + (row.stray ? ", points outside their cube" : ""));
        const Scratch dir("another");
        syn::SynthCopc s;
        s.format = 7;
        s.extraBytes = 3;
        s.wkt = kWkt;
        s.lazOptions = row.lazOptions;
        s.boundsOfPoints = row.stray;
        syn::SynthExtraBytes normals;
        normals.dataType = 22;  // 3 x char: an array type that the builder would write as scalars
        normals.name = "normals";
        std::vector<uint8_t> descriptor;
        syn::AppendExtraBytesDescriptor(descriptor, normals);
        std::vector<uint8_t> geoKeys(32), geoDoubles(16), big(100000);
        for (size_t i = 0; i < geoKeys.size(); ++i) geoKeys[i] = static_cast<uint8_t>(i * 7 + 1);
        for (size_t i = 0; i < geoDoubles.size(); ++i) geoDoubles[i] = static_cast<uint8_t>(i + 100);
        for (size_t i = 0; i < big.size(); ++i) big[i] = static_cast<uint8_t>(i * 13 + 5);
        s.vlrs = {{"LASF_Projection", 34735, geoKeys}, {"LASF_Projection", 34736, geoDoubles}, {"LASF_Spec", 4, descriptor},
                  {"vendor", 42, {1, 2, 3}}};
        s.evlrs = {{"vendor", 77, big}};
        // The root and three of its children, each with its points inside its cube (the cloud is 100 m wide); or the
        // first child with points from 35 to 65 m (its cube is 0 to 50 m) and the second with points up to 110 m.
        std::vector<uint8_t> all;
        const std::vector<Node> nodes = {{{0, 0, 0, 0}, 1000, 300, {5000, 5000, 5000}},
                                         {{1, 0, 0, 0}, 1500, 200, row.stray ? std::array{5000, 5000, 4500} : std::array{2500, 2500, 2500}},
                                         {{1, 1, 1, 1}, 1500, 200, row.stray ? std::array{9500, 9500, 9500} : std::array{7500, 7500, 7500}},
                                         {{1, 1, 0, 0}, 1500, 150, {7500, 2500, 2500}}};
        uint32_t seed = 1;
        for (const Node& n : nodes) {
            syn::SynthOptions so;
            so.format = 7;
            so.extraBytes = 3;
            so.seed = seed++;
            for (size_t a = 0; a < 3; ++a) so.base[a] = n.at[a];
            so.spread = n.spread;
            syn::SynthNode node;
            node.key = n.key;
            node.count = static_cast<uint32_t>(n.count);
            node.records = syn::SynthRecords(n.count, so);
            all.insert(all.end(), node.records.begin(), node.records.end());
            s.nodes.push_back(std::move(node));
        }
        const std::string source = dir.In("another.copc.laz"), out = dir.In("clip.laz");
        ASSERT_TRUE(syn::WriteBytes(source, syn::BuildCopcBytes(s)));

        Cloud cloud;
        cloud.path = source;
        cloud.source.recordSize = 36 + 3;
        cloud.source.records = all;
        auto file = CopcFile::Open(source);
        ASSERT_TRUE(file.ok()) << file.status().ToString();
        cloud.source.meta = (*file)->metadata();
        for (const bool inside : {true, false}) {
            SCOPED_TRACE(inside ? "inside" : "outside");
            // A box that holds the first child's cube (0 to 50 m) whole and the lower corner of the others' cubes.
            const ClipOptions o = Options(inside, ClipMatch::kAny, {Axis({25, 25, 25}, {60, 60, 60})});
            const std::vector<uint8_t> expected = BruteForce(cloud, o);
            ASSERT_GT(expected.size(), 0u);
            ASSERT_LT(expected.size(), all.size());
            const ClipRun run = Clip(cloud, out, o);
            ASSERT_TRUE(run.status.ok()) << run.status.ToString();
            EXPECT_EQ(run.stats.copied, inside ? row.copied : 0u)
                << "the chunk of a node is copied only when its LAZ VLR is ours and its points are in its cube";
            EXPECT_GE(run.stats.clipped, 1u);

            const Points clip = ReadPoints(out);
            EXPECT_TRUE(clip.records == expected);
            ExpectHeaderDescribes(clip, cloud.source, expected);
            // The records of the source in order, the COPC ones left out and the LAZ VLR written again.
            const std::vector<uint8_t> bytes = syn::ReadBytes(out);
            auto payloadOf = [&](const las::VlrRecord& r) {
                return std::vector<uint8_t>(bytes.begin() + static_cast<std::ptrdiff_t>(r.dataOffset),
                                            bytes.begin() + static_cast<std::ptrdiff_t>(r.dataOffset + r.dataSize));
            };
            std::vector<std::tuple<std::string, uint16_t, std::vector<uint8_t>>> got, want;
            for (const las::VlrRecord& r : clip.meta.vlrs) got.emplace_back(r.userId, r.recordId, payloadOf(r));
            want.emplace_back("laszip encoded", 22204, LazVlrPayload(7, 3));
            const std::string wkt = std::string(kWkt) + '\0';
            want.emplace_back("LASF_Projection", 2112, std::vector<uint8_t>(wkt.begin(), wkt.end()));
            want.emplace_back("LASF_Projection", 34735, geoKeys);
            want.emplace_back("LASF_Projection", 34736, geoDoubles);
            want.emplace_back("LASF_Spec", 4, descriptor);
            want.emplace_back("vendor", 42, std::vector<uint8_t>{1, 2, 3});
            EXPECT_EQ(got, want);
            ASSERT_EQ(clip.meta.evlrs.size(), 1u);
            EXPECT_EQ(clip.meta.evlrs[0].userId, "vendor");
            EXPECT_EQ(clip.meta.evlrs[0].recordId, 77);
            EXPECT_TRUE(payloadOf(clip.meta.evlrs[0]) == big);
            EXPECT_EQ(clip.meta.header.evlrCount, 1u);
        }
    }
}

}  // namespace
}  // namespace ddbt::copc::build
