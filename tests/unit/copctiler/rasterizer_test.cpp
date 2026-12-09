// SPDX-License-Identifier: MPL-2.0
// The compat rasterizer against DroneDB 2.4.1's PointRasterizer golden test
// (tests/integration/pointcloud_render_test.cpp, PointRasterizer.goldenImage: same random points,
// same reference loop), and the splat rasterizer of the hybrid and modern modes (both discs)
// against a brute-force definition; its stamp against PointRasterizer's.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include "copc/tiler/rasterizer.h"

namespace {

using ddbt::copc::tiler::CompatMapping;
using ddbt::copc::tiler::CompatRasterizer;
using ddbt::copc::tiler::SplatKey;
using ddbt::copc::tiler::SplatRasterizer;

struct Batch {
    std::vector<double> x, y, z;
    std::vector<uint16_t> red, green, blue;
    size_t size() const { return x.size(); }
};

// The point drawing the tiler used to do, kept as the reference (DroneDB's test).
void ReferenceDrawCircle(uint8_t* buffer, uint8_t* alpha, int px, int py, int radius, uint8_t r, uint8_t g, uint8_t b,
                         int tileSize, int wSize) {
    const int r2 = radius * radius;
    const int area = r2 << 2;
    const int rr = radius << 1;
    for (int i = 0; i < area; i++) {
        const int tx = (i % rr) - radius;
        const int ty = (i / rr) - radius;
        if (tx * tx + ty * ty <= r2) {
            const int dx = px + tx;
            const int dy = py + ty;
            if (dx >= 0 && dx < tileSize && dy >= 0 && dy < tileSize) {
                buffer[dy * tileSize + dx + wSize * 0] = r;
                buffer[dy * tileSize + dx + wSize * 1] = g;
                buffer[dy * tileSize + dx + wSize * 2] = b;
                alpha[dy * tileSize + dx] = 255;
            }
        }
    }
}

// DroneDB's randomPoints (libstdc++'s distributions, as the baseline's build).
Batch RandomPoints(size_t n, double minX, double minY, double size, bool sixteenBit, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> pos(-0.05, 1.05);
    std::uniform_real_distribution<double> z(0, 100);
    std::uniform_int_distribution<int> color(0, sixteenBit ? 65535 : 255);
    Batch b;
    for (size_t i = 0; i < n; i++) {
        b.x.push_back(minX + pos(rng) * size);
        b.y.push_back(minY + pos(rng) * size);
        b.z.push_back(z(rng));
        b.red.push_back(static_cast<uint16_t>(color(rng)));
        b.green.push_back(static_cast<uint16_t>(color(rng)));
        b.blue.push_back(static_cast<uint16_t>(color(rng)));
    }
    return b;
}

TEST(CopcTilerRasterizer, CompatMatchesThePointRasterizerGolden) {
    const int tileSize = 256;
    const double minX = 1000, minY = 2000, tileMeters = 150;
    const double resolution = tileMeters / tileSize;

    for (const bool sixteenBit : {false, true}) {
        const auto points = RandomPoints(20000, minX, minY, tileMeters, sixteenBit, 42);

        // Reference: the loop the tiler used to run
        const int wSize = tileSize * tileSize;
        const int pointRadius = 2;
        const double pointRadiusMeters = pointRadius * resolution;
        const int paddedTileSize = tileSize + pointRadius * 2;
        std::vector<uint8_t> buffer(static_cast<size_t>(wSize) * 3, 0), alpha(static_cast<size_t>(wSize), 0);
        std::vector<float> zBuffer(static_cast<size_t>(paddedTileSize) * paddedTileSize, -99999.0f);
        const double maxX = minX + tileMeters, maxY = minY + tileMeters;
        const double paddedTileScaleW = paddedTileSize / (maxX - minX + pointRadiusMeters * 2.0);
        const double paddedTileScaleH = paddedTileSize / (maxY - minY + pointRadiusMeters * 2.0);
        for (size_t i = 0; i < points.size(); i++) {
            const double x = points.x[i], y = points.y[i], z = points.z[i];
            const int px = static_cast<int>(std::round((x - minX - pointRadiusMeters) * paddedTileScaleW));
            const int py =
                paddedTileSize - 1 - static_cast<int>(std::round((y - minY + pointRadiusMeters) * paddedTileScaleH));
            if (px >= 0 && px < paddedTileSize && py >= 0 && py < paddedTileSize &&
                static_cast<double>(zBuffer[static_cast<size_t>(py * paddedTileSize + px)]) < z) {
                zBuffer[static_cast<size_t>(py * paddedTileSize + px)] = static_cast<float>(z);
                const auto c = [&](uint16_t v) { return sixteenBit ? uint8_t(v >> 8) : uint8_t(v); };
                ReferenceDrawCircle(buffer.data(), alpha.data(), px - pointRadius, py - pointRadius, pointRadius,
                                    c(points.red[i]), c(points.green[i]), c(points.blue[i]), tileSize, wSize);
            }
        }

        CompatMapping m;
        m.originX = minX;
        m.shiftX = -pointRadiusMeters;
        m.scaleX = paddedTileScaleW;
        m.originY = minY;
        m.shiftY = pointRadiusMeters;
        m.scaleY = paddedTileScaleH;
        m.width = m.height = paddedTileSize;

        // Two batches: the result must not depend on how points are chunked
        CompatRasterizer rasterizer;
        rasterizer.Reset(tileSize, m, pointRadius, pointRadius);
        const size_t split = points.size() / 3;
        rasterizer.Add(points.x.data(), points.y.data(), points.z.data(), points.red.data(), points.green.data(),
                       points.blue.data(), split);
        rasterizer.Add(points.x.data() + split, points.y.data() + split, points.z.data() + split,
                       points.red.data() + split, points.green.data() + split, points.blue.data() + split,
                       points.size() - split);
        std::vector<uint8_t> color, a;
        rasterizer.ToPlanes(color, a);
        EXPECT_EQ(color, buffer) << "16-bit: " << sixteenBit;
        EXPECT_EQ(a, alpha) << "16-bit: " << sixteenBit;
        EXPECT_EQ(rasterizer.sixteenBit(), sixteenBit);
        EXPECT_GT(rasterizer.drawn(), 1000u);

        // The interleaved form carries the same pixels.
        std::vector<uint8_t> rgba(static_cast<size_t>(wSize) * 4);
        const size_t opaque = rasterizer.ToRgba(rgba.data());
        size_t expectOpaque = 0;
        bool same = true;
        for (int i = 0; i < wSize; ++i) {
            const size_t u = static_cast<size_t>(i);
            expectOpaque += alpha[u] != 0;
            same = same && rgba[u * 4] == buffer[u] && rgba[u * 4 + 1] == buffer[u + static_cast<size_t>(wSize)] &&
                   rgba[u * 4 + 2] == buffer[u + 2 * static_cast<size_t>(wSize)] && rgba[u * 4 + 3] == alpha[u];
        }
        EXPECT_TRUE(same);
        EXPECT_EQ(opaque, expectOpaque);

        // Reset reuses the buffers and starts clean.
        rasterizer.Reset(tileSize, m, pointRadius, pointRadius);
        EXPECT_EQ(rasterizer.drawn(), 0u);
        EXPECT_FALSE(rasterizer.sixteenBit());
        rasterizer.ToPlanes(color, a);
        EXPECT_TRUE(std::all_of(a.begin(), a.end(), [](uint8_t v) { return v == 0; }));
    }
}

TEST(CopcTilerRasterizer, CompatSkipsNonFiniteAndHugeCoordinates) {
    CompatMapping m;
    m.scaleX = m.scaleY = 1;
    m.width = m.height = 20;
    CompatRasterizer r;
    r.Reset(16, m, 2, 2);
    const double xs[] = {HUGE_VAL, 5, 1e300, 5, NAN};
    const double ys[] = {5, HUGE_VAL, 5, -1e300, 5};
    const double zs[] = {1, 1, 1, 1, 1};
    const uint16_t c[] = {300, 1, 1, 1, 1};
    r.Add(xs, ys, zs, c, c, c, 5);
    EXPECT_EQ(r.drawn(), 0u);
    EXPECT_TRUE(r.sixteenBit());  // checked before the finiteness test, as in the baseline
}

using Disc = SplatRasterizer::Disc;

// The disc offsets written out: the 13-pixel disc dx^2 + dy^2 <= 4, and PointRasterizer's
// drawCircle loop for radius 2 (i over 4 x 4 cells: tx = i % 4 - 2, ty = i / 4 - 2, within r^2).
std::vector<std::array<int, 2>> DiscOffsets(Disc disc) {
    std::vector<std::array<int, 2>> out;
    if (disc == Disc::kStamp11) {
        for (int i = 0; i < 16; ++i) {
            const int tx = (i % 4) - 2, ty = (i / 4) - 2;
            if (tx * tx + ty * ty <= 4) out.push_back({tx, ty});
        }
    } else {
        for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
                if (dx * dx + dy * dy <= 4) out.push_back({dx, dy});
    }
    return out;
}

// Brute force: every tile pixel takes the largest key of the points whose disc covers it.
std::vector<uint32_t> BruteSplat(int T, Disc disc, const std::vector<int>& cx, const std::vector<int>& cy,
                                 const std::vector<uint64_t>& keys) {
    const auto offsets = DiscOffsets(disc);
    std::vector<uint64_t> best(static_cast<size_t>(T) * static_cast<size_t>(T), 0);
    for (size_t i = 0; i < keys.size(); ++i)
        for (const auto& [dx, dy] : offsets) {
            const int x = cx[i] - SplatRasterizer::kRadius + dx, y = cy[i] - SplatRasterizer::kRadius + dy;
            if (x < 0 || y < 0 || x >= T || y >= T) continue;
            uint64_t& b = best[static_cast<size_t>(y) * static_cast<size_t>(T) + static_cast<size_t>(x)];
            b = std::max(b, keys[i]);
        }
    std::vector<uint32_t> out(best.size());
    for (size_t i = 0; i < best.size(); ++i) out[i] = static_cast<uint32_t>(best[i]);
    return out;
}

TEST(CopcTilerRasterizer, DiscsHaveTheirShapes) {
    EXPECT_EQ(DiscOffsets(Disc::kDisc13).size(), 13u);
    EXPECT_EQ(DiscOffsets(Disc::kStamp11).size(), 11u);
    for (const Disc disc : {Disc::kDisc13, Disc::kStamp11}) {
        size_t n = 0;
        for (int dy = -3; dy <= 3; ++dy)
            for (int dx = -3; dx <= 3; ++dx) n += SplatRasterizer::Covers(disc, dx, dy);
        EXPECT_EQ(n, DiscOffsets(disc).size());
        for (const auto& [dx, dy] : DiscOffsets(disc)) EXPECT_TRUE(SplatRasterizer::Covers(disc, dx, dy));
    }
}

TEST(CopcTilerRasterizer, StampIsPointRasterizersDisc) {
    // One point: PointRasterizer draws its disc at (px - 2, py - 2) of the image; the splat
    // rasterizer's stamp anchored on the same image pixel covers the same pixels.
    constexpr int T = 16;
    for (const int at : {0, 1, 7, 14, 15}) {
        CompatRasterizer c;
        CompatMapping m;
        m.width = m.height = T + 4;
        c.Reset(T, m, 2, 2);
        // py = height - 1 - round(y): image row at = py - 2.
        const double x = at + 2, y = (T + 4 - 1) - (at + 2), z = 1;
        const uint16_t r = 10, g = 20, b = 30;
        c.Add(&x, &y, &z, &r, &g, &b, 1);
        std::vector<uint8_t> want(static_cast<size_t>(T) * T * 4);
        c.ToRgba(want.data());

        SplatRasterizer s;
        s.Reset(T, Disc::kStamp11);
        s.Add(at + SplatRasterizer::kRadius, at + SplatRasterizer::kRadius, SplatKey(1.0f, 0xFF1E140Au));
        std::vector<uint8_t> got(want.size());
        s.Resolve(got.data());
        EXPECT_EQ(got, want) << "anchor " << at;
    }
}

TEST(CopcTilerRasterizer, SplatEqualsTheMaximumKeyOverTheDiscAndIgnoresOrder) {
    std::mt19937 rng(7);
    for (const Disc disc : {Disc::kDisc13, Disc::kStamp11}) {
        for (const int T : {16, 256, 512}) {
            for (const size_t n : {size_t{0}, size_t{1}, size_t{50}, size_t{20000}}) {
                const int P = T + 2 * SplatRasterizer::kRadius;
                std::vector<int> cx(n), cy(n);
                std::vector<uint64_t> keys(n);
                std::uniform_int_distribution<int> pos(0, P - 1);
                std::uniform_real_distribution<float> z(-50.f, 50.f);
                for (size_t i = 0; i < n; ++i) {
                    cx[i] = pos(rng);
                    cy[i] = pos(rng);
                    // A few equal heights to exercise the colour tie-break.
                    const float zi = (i % 7 == 0) ? 3.0f : z(rng);
                    keys[i] = SplatKey(zi, static_cast<uint32_t>(rng()) | 0xFF000000u);
                }
                const auto expect = BruteSplat(T, disc, cx, cy, keys);

                SplatRasterizer s;
                std::vector<uint8_t> rgba(static_cast<size_t>(T) * static_cast<size_t>(T) * 4);
                for (int round = 0; round < 3; ++round) {
                    // Same points in another order each round (and the buffers reused; the disc
                    // switched between rounds).
                    std::vector<size_t> perm(n);
                    for (size_t i = 0; i < n; ++i) perm[i] = i;
                    std::shuffle(perm.begin(), perm.end(), rng);
                    if (round == 1) {
                        s.Reset(T, disc == Disc::kStamp11 ? Disc::kDisc13 : Disc::kStamp11);
                        s.Add(P / 2, P / 2, SplatKey(1.0f, 0xFF000001u));
                        s.Resolve(rgba.data());
                    }
                    s.Reset(T, disc);
                    for (const size_t i : perm) s.Add(cx[i], cy[i], keys[i]);
                    const size_t opaque = s.Resolve(rgba.data());
                    std::vector<uint32_t> got(static_cast<size_t>(T) * static_cast<size_t>(T));
                    std::memcpy(got.data(), rgba.data(), rgba.size());
                    ASSERT_EQ(got, expect) << "disc " << static_cast<int>(disc) << " T " << T << " n " << n
                                           << " round " << round;
                    EXPECT_EQ(opaque, static_cast<size_t>(std::count_if(expect.begin(), expect.end(),
                                                                          [](uint32_t v) { return v != 0; })));
                }
            }
        }
    }
}

// Brute force of ResolveAdaptive: the anchors are the buffer pixels holding a point (with their
// largest key); each draws the disc dx^2 + dy^2 <= r^2 of r = AdaptiveRadius(the squared distance to
// its kNeighbours-th nearest other anchor within AdaptiveSearch(maxRadius) along each axis), except
// the strays. The anchors with a larger disc (measured: those within the zone of the rasterizer,
// max(maxRadius, pad - search) around the tile) form groups, two linked when each is within the
// distance of the other. A candidate (distance above OutlierLimitSquared(spacing)) whose group is small (fewer than kStrayGroup, or
// a group of fewer than kStrayGroup, or one spanning no more than twice its widest distance with no
// anchor of another group on one of the four sides of the search box around it, draws the 13-pixel
// disc. A candidate's limit is that of a dense cloud where at least half the anchors around draw the
// 13-pixel disc.
std::vector<uint32_t> BruteAdaptive(int T, int pad, int maxRadius, const std::vector<int>& cx,
                                    const std::vector<int>& cy, const std::vector<uint64_t>& keys,
                                    double spacing = 0) {
    const int P = T + 2 * pad;
    std::vector<uint64_t> anchor(static_cast<size_t>(P) * static_cast<size_t>(P), 0);
    for (size_t i = 0; i < keys.size(); ++i) {
        uint64_t& a = anchor[static_cast<size_t>(cy[i]) * static_cast<size_t>(P) + static_cast<size_t>(cx[i])];
        a = std::max(a, keys[i]);
    }
    std::vector<std::array<int, 2>> at;
    for (int y = 0; y < P; ++y)
        for (int x = 0; x < P; ++x)
            if (anchor[static_cast<size_t>(y) * static_cast<size_t>(P) + static_cast<size_t>(x)] != 0) at.push_back({x, y});
    const int search = SplatRasterizer::AdaptiveSearch(maxRadius);
    const int k = SplatRasterizer::kNeighbours;
    // The squared distance to the kNeighbours-th nearest anchor of every anchor (0: fewer found).
    std::vector<int> kth(at.size());
    for (size_t i = 0; i < at.size(); ++i) {
        const auto [x, y] = at[i];
        std::vector<int> d2;
        for (const auto& [ox, oy] : at)
            if ((ox != x || oy != y) && std::abs(ox - x) <= search && std::abs(oy - y) <= search)
                d2.push_back((ox - x) * (ox - x) + (oy - y) * (oy - y));
        std::sort(d2.begin(), d2.end());
        kth[i] = d2.size() >= static_cast<size_t>(k) ? d2[static_cast<size_t>(k) - 1] : 0;
    }
    const int zone = std::max(maxRadius, pad - search);
    const auto measured = [&](const std::array<int, 2>& a) {
        return a[0] - pad >= -zone && a[1] - pad >= -zone && a[0] - pad < T + zone && a[1] - pad < T + zone;
    };
    std::vector<int> radius(at.size());
    for (size_t i = 0; i < at.size(); ++i)
        radius[i] = measured(at[i]) ? SplatRasterizer::AdaptiveRadius(kth[i], maxRadius) : SplatRasterizer::kRadius;
    // A place is dense when at least half the anchors within search - kRadius draw the 13-pixel disc
    // (more than kNeighbours others in their 5 x 5 box); its limit is then that of a dense cloud
    const auto count = [&](int x0, int y0, int x1, int y1, bool denseOnly) {
        int n = 0;
        for (const auto& [x, y] : at) {
            if (x < x0 || x > x1 || y < y0 || y > y1) continue;
            if (!denseOnly) { ++n; continue; }
            int box = 0;
            for (const auto& [ox, oy] : at) box += std::abs(ox - x) <= 2 && std::abs(oy - y) <= 2;
            n += box - 1 > k;
        }
        return n;
    };
    const int around = search - SplatRasterizer::kRadius;
    std::vector<char> isCandidate(at.size(), 0);
    for (size_t i = 0; i < at.size(); ++i) {
        if (radius[i] <= SplatRasterizer::kRadius || kth[i] <= SplatRasterizer::OutlierLimitSquared(0)) continue;
        const int x0 = at[i][0] - around, y0 = at[i][1] - around, x1 = at[i][0] + around, y1 = at[i][1] + around;
        const bool dense = 2 * count(x0, y0, x1, y1, true) >= count(x0, y0, x1, y1, false);
        isCandidate[i] = kth[i] > SplatRasterizer::OutlierLimitSquared(dense ? 0 : spacing);
    }
    const auto wide = [&](size_t i) { return radius[i] > SplatRasterizer::kRadius; };
    const auto candidate = [&](size_t i) { return isCandidate[i] != 0; };
    // The groups (a flood over the links)
    std::vector<int> group(at.size(), -1);
    struct Group {
        size_t size = 0;
        int minX = INT_MAX, minY = INT_MAX, maxX = INT_MIN, maxY = INT_MIN, widest = 0;
    };
    std::vector<Group> groups;
    for (size_t i = 0; i < at.size(); ++i) {
        if (!wide(i) || group[i] >= 0) continue;
        const int g = static_cast<int>(groups.size());
        Group G;
        std::vector<size_t> todo{i};
        group[i] = g;
        while (!todo.empty()) {
            const size_t a = todo.back();
            todo.pop_back();
            ++G.size;
            G.minX = std::min(G.minX, at[a][0]);
            G.minY = std::min(G.minY, at[a][1]);
            G.maxX = std::max(G.maxX, at[a][0]);
            G.maxY = std::max(G.maxY, at[a][1]);
            G.widest = std::max(G.widest, kth[a]);
            for (size_t b = 0; b < at.size(); ++b) {
                if (group[b] >= 0 || !wide(b)) continue;
                const int dx = at[b][0] - at[a][0], dy = at[b][1] - at[a][1];
                if (dx * dx + dy * dy <= std::min(kth[a], kth[b])) {
                    group[b] = g;
                    todo.push_back(b);
                }
            }
        }
        groups.push_back(G);
    }
    const auto enclosed = [&](size_t i) {
        const int x = at[i][0], y = at[i][1], r = search;
        const int box[4][4] = {{x + 1, y - r, x + r, y}, {x - r, y - r, x, y - 1}, {x - r, y, x - 1, y + r}, {x, y + 1, x + r, y + r}};
        for (const auto& q : box) {
            bool found = false;
            for (size_t j = 0; j < at.size() && !found; ++j)
                found = wide(j) && group[j] != group[i] && at[j][0] >= q[0] && at[j][0] <= q[2] && at[j][1] >= q[1] &&
                        at[j][1] <= q[3];
            if (!found) return false;
        }
        return true;
    };
    std::vector<uint64_t> best(static_cast<size_t>(T) * static_cast<size_t>(T), 0);
    for (size_t i = 0; i < at.size(); ++i) {
        const auto [x, y] = at[i];
        int r = radius[i];
        if (candidate(i)) {
            const Group& G = groups[static_cast<size_t>(group[i])];
            const double span = static_cast<double>(G.maxX - G.minX) * (G.maxX - G.minX) +
                                static_cast<double>(G.maxY - G.minY) * (G.maxY - G.minY);
            if (G.size < static_cast<size_t>(SplatRasterizer::kStrayGroup) || (span <= 4.0 * G.widest && !enclosed(i)))
                r = SplatRasterizer::kRadius;
        }
        const uint64_t key = anchor[static_cast<size_t>(y) * static_cast<size_t>(P) + static_cast<size_t>(x)];
        for (int dy = -r; dy <= r; ++dy)
            for (int dx = -r; dx <= r; ++dx) {
                const int px = x - pad + dx, py = y - pad + dy;
                if (dx * dx + dy * dy > r * r || px < 0 || py < 0 || px >= T || py >= T) continue;
                uint64_t& b = best[static_cast<size_t>(py) * static_cast<size_t>(T) + static_cast<size_t>(px)];
                b = std::max(b, key);
            }
    }
    std::vector<uint32_t> out(best.size());
    for (size_t i = 0; i < best.size(); ++i) out[i] = static_cast<uint32_t>(best[i]);
    return out;
}

std::vector<uint32_t> Pixels(const std::vector<uint8_t>& rgba) {
    std::vector<uint32_t> out(rgba.size() / 4);
    std::memcpy(out.data(), rgba.data(), rgba.size());
    return out;
}

TEST(CopcTilerRasterizer, AdaptiveRadiusFollowsTheSpacingOfTheNeighbours) {
    constexpr int r = SplatRasterizer::kRadius;
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(0, 32), r);     // fewer neighbours than counted: isolated
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(1, 32), r);
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(8, 32), r);     // 2.83 px: the 13-pixel discs meet
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(9, 32), 3);     // ceil(0.8 x 3)
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(100, 32), 8);   // 10 px
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(1600, 32), 32); // 40 px: 32
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(1681, 32), 32); // beyond: capped
    EXPECT_EQ(SplatRasterizer::AdaptiveRadius(100, r), r);    // no growth allowed
    EXPECT_EQ(SplatRasterizer::AdaptiveSearch(32), 40);
    EXPECT_EQ(SplatRasterizer::AdaptivePad(32), 72);
}

TEST(CopcTilerRasterizer, AWiderAnchorPadDrawsTheSameDiscs) {
    std::mt19937 rng(11);
    for (const Disc disc : {Disc::kDisc13, Disc::kStamp11}) {
        constexpr int T = 64, extra = 7;
        std::uniform_int_distribution<int> pos(0, T + 2 * SplatRasterizer::kRadius - 1);
        SplatRasterizer narrow, wide;
        narrow.Reset(T, disc);
        wide.Reset(T, disc, SplatRasterizer::kRadius + extra);
        EXPECT_EQ(wide.PaddedSize(), T + 2 * (SplatRasterizer::kRadius + extra));
        for (int i = 0; i < 500; ++i) {
            const int x = pos(rng), y = pos(rng);
            const uint64_t key = SplatKey(static_cast<float>(i % 13), static_cast<uint32_t>(rng()) | 0xFF000000u);
            narrow.Add(x, y, key);
            wide.Add(x + extra, y + extra, key);
        }
        // Anchors of the wide buffer that no disc brings onto the tile
        wide.Add(0, 0, SplatKey(99.0f, 0xFFFFFFFFu));
        wide.Add(wide.PaddedSize() - 1, 3, SplatKey(99.0f, 0xFFFFFFFFu));
        std::vector<uint8_t> a(static_cast<size_t>(T) * T * 4), b(a.size());
        narrow.Resolve(a.data());
        wide.Resolve(b.data());
        EXPECT_EQ(a, b) << "disc " << static_cast<int>(disc);
    }
}

TEST(CopcTilerRasterizer, AdaptiveDiscsAreTheMaximumKeyOverDiscsSizedByTheirNeighbours) {
    std::mt19937 rng(5);
    SplatRasterizer s;  // reused across sizes, pads and orders
    for (const int maxRadius : {2, 6, 12}) {
        const int pad = SplatRasterizer::AdaptivePad(maxRadius);
        for (const int T : {16, 64, 128}) {
            const int P = T + 2 * pad;
            // From empty to every pixel taken: isolated points, clusters, sparse and dense spacings.
            for (const size_t n : {size_t{0}, size_t{1}, size_t{5}, size_t{60}, size_t{600}, size_t{6000}, size_t{40000}}) {
                std::vector<int> cx(n), cy(n);
                std::vector<uint64_t> keys(n);
                std::uniform_int_distribution<int> pos(0, P - 1);
                std::uniform_real_distribution<float> z(-50.f, 50.f);
                for (size_t i = 0; i < n; ++i) {
                    cx[i] = pos(rng);
                    cy[i] = pos(rng);
                    keys[i] = SplatKey((i % 5 == 0) ? 1.0f : z(rng), static_cast<uint32_t>(rng()) | 0xFF000000u);
                }
                const auto expect = BruteAdaptive(T, pad, maxRadius, cx, cy, keys);
                std::vector<uint8_t> rgba(static_cast<size_t>(T) * static_cast<size_t>(T) * 4);
                for (int round = 0; round < 2; ++round) {
                    std::vector<size_t> perm(n);
                    for (size_t i = 0; i < n; ++i) perm[i] = i;
                    std::shuffle(perm.begin(), perm.end(), rng);
                    s.Reset(T, Disc::kDisc13, pad);
                    for (const size_t i : perm) s.Add(cx[i], cy[i], keys[i]);
                    const size_t opaque = s.ResolveAdaptive(rgba.data(), maxRadius);
                    ASSERT_EQ(Pixels(rgba), expect) << "maxRadius " << maxRadius << " T " << T << " n " << n << " round " << round;
                    EXPECT_EQ(opaque, static_cast<size_t>(std::count_if(expect.begin(), expect.end(),
                                                                          [](uint32_t v) { return v != 0; })));
                }
            }
        }
    }
}

TEST(CopcTilerRasterizer, AdaptiveDiscsJoinASquareGridOfAnyPitchUpToTheLargestDisc) {
    constexpr int T = 128, maxRadius = 32;
    const int pad = SplatRasterizer::AdaptivePad(maxRadius);
    const int P = T + 2 * pad;
    SplatRasterizer s, plain;
    std::vector<uint8_t> rgba(static_cast<size_t>(T) * T * 4), disc13(rgba.size());
    for (int pitch = 1; pitch <= 40; ++pitch) {
        const int shift = pitch / 3;  // grid not aligned on the tile
        s.Reset(T, Disc::kDisc13, pad);
        plain.Reset(T, Disc::kDisc13, pad);
        uint32_t colour = 0;
        for (int y = shift; y < P; y += pitch)
            for (int x = shift; x < P; x += pitch) {
                const uint64_t key = SplatKey(static_cast<float>((x * 7 + y * 3) % 11), 0xFF000000u | ++colour);
                s.Add(x, y, key);
                plain.Add(x, y, key);
            }
        const size_t opaque = s.ResolveAdaptive(rgba.data(), maxRadius);
        EXPECT_EQ(opaque, static_cast<size_t>(T) * T) << "pitch " << pitch << ": holes between the discs";
        plain.Resolve(disc13.data());
        // Points at most 2 sqrt(2) px apart: the 13-pixel disc, as Resolve draws it.
        if (pitch <= 2) {
            EXPECT_EQ(rgba, disc13) << "pitch " << pitch;
        } else {
            EXPECT_NE(rgba, disc13) << "pitch " << pitch;
        }
    }
}

// The anchors of a scene, in buffer pixels, with their keys: a block of every pixel (dense), a grid of
// a pitch, single points.
struct Scene {
    std::vector<int> cx, cy;
    std::vector<uint64_t> keys;
    uint32_t colour = 0;
    void Add(int x, int y, float z = 1.0f) {
        cx.push_back(x);
        cy.push_back(y);
        keys.push_back(SplatKey(z, 0xFF000000u | ++colour));
    }
    void Block(int x0, int y0, int x1, int y1, int pitch = 1) {
        for (int y = y0; y < y1; y += pitch)
            for (int x = x0; x < x1; x += pitch) Add(x, y);
    }
    void Feed(SplatRasterizer& s, size_t from = 0, size_t to = SIZE_MAX) const {
        for (size_t i = from; i < std::min(to, keys.size()); ++i) s.Add(cx[i], cy[i], keys[i]);
    }
};

// The number of pixels of the tile holding `key`.
size_t Covered(const std::vector<uint8_t>& rgba, uint64_t key) {
    size_t n = 0;
    for (const uint32_t p : Pixels(rgba)) n += p == static_cast<uint32_t>(key);
    return n;
}

constexpr int kMaxRadius = 32;
constexpr int kTile = 128;

TEST(CopcTilerRasterizer, OutlierLimitIsTheRatioOfTheCloudSpacingWithTheGaplessSpacingAsFloor) {
    constexpr double ratio = SplatRasterizer::kOutlierSpacingRatio;
    const double floor = SplatRasterizer::kGaplessSpacing * SplatRasterizer::kGaplessSpacing;
    EXPECT_DOUBLE_EQ(SplatRasterizer::OutlierLimitSquared(0), ratio * ratio * floor);
    EXPECT_DOUBLE_EQ(SplatRasterizer::OutlierLimitSquared(1.5), ratio * ratio * floor);  // a dense cloud
    EXPECT_DOUBLE_EQ(SplatRasterizer::OutlierLimitSquared(20), ratio * ratio * 400);     // 20 px
    EXPECT_EQ(SplatRasterizer::kStrayGroup, SplatRasterizer::kNeighbours + 2);
}

// A cross of points 12 px apart (a centre and its 4 neighbours, a 6th on a diagonal when `six`), away
// from a dense patch: each one's 4th neighbour is 12 to 24 px away, beyond the limit of a dense cloud
// (11.3 px), so each is a candidate, and the cross is one group
Scene CrossBesideAPatch(int pad, bool six) {
    Scene scene;
    scene.Block(pad + 10, pad + 10, pad + 40, pad + 40);
    const int cx = pad + 90, cy = pad + 80;
    for (const auto [dx, dy] : {std::pair{0, 0}, std::pair{12, 0}, std::pair{-12, 0}, std::pair{0, 12}, std::pair{0, -12}})
        scene.Add(cx + dx, cy + dy, 100.0f);
    if (six) scene.Add(cx + 12, cy + 12, 100.0f);
    return scene;
}

TEST(CopcTilerRasterizer, AnIsolatedPointAndAGroupOfFiveStraysKeepTheBaseDisc) {
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    // One point 22 px from a dense patch, above everything near: its 4th neighbour is in the patch
    Scene scene;
    scene.Block(pad + 20, pad + 50, pad + 40, pad + 70);
    scene.Add(pad + 62, pad + 60, 100.0f);
    SplatRasterizer s;
    s.Reset(kTile, Disc::kDisc13, pad);
    scene.Feed(s);
    s.ResolveAdaptive(rgba.data(), kMaxRadius);
    EXPECT_EQ(Covered(rgba, scene.keys.back()), 13u) << "the stray is drawn at the base disc";
    // Five strays together: a group of fewer than kStrayGroup, each at the base disc (0.16.1 gave a
    // point with two others within its distance its large disc: the blots over the trees of a cloud)
    const Scene five = CrossBesideAPatch(pad, false);
    s.Reset(kTile, Disc::kDisc13, pad);
    five.Feed(s);
    s.ResolveAdaptive(rgba.data(), kMaxRadius);
    for (size_t i = five.keys.size() - 5; i < five.keys.size(); ++i) EXPECT_EQ(Covered(rgba, five.keys[i]), 13u) << i;
    EXPECT_EQ(Pixels(rgba), BruteAdaptive(kTile, pad, kMaxRadius, five.cx, five.cy, five.keys));
}

TEST(CopcTilerRasterizer, AGroupOfSixOrMoreSparsePointsSpreadBeyondTheirDiscsKeepsThem) {
    // A patch of 5 x 4 points 12 px apart beside a dense one: every point a candidate, one group of
    // 20 that spans 58 px, more than twice the widest distance of its points (about 17 px): a
    // sparse part of the cloud, whose discs join
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    Scene scene;
    scene.Block(pad + 10, pad + 10, pad + 40, pad + 40);
    const size_t first = scene.keys.size();
    scene.Block(pad + 60, pad + 60, pad + 120, pad + 108, 12);
    ASSERT_EQ(scene.keys.size() - first, 20u);
    SplatRasterizer s;
    s.Reset(kTile, Disc::kDisc13, pad);
    scene.Feed(s);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    s.ResolveAdaptive(rgba.data(), kMaxRadius);
    size_t covered = 0;
    for (size_t i = first; i < scene.keys.size(); ++i) covered += Covered(rgba, scene.keys[i]);
    EXPECT_GT(covered, 20u * 13u * 4u) << "a sparse part keeps its discs";
    // No gap between the points of the patch
    const auto px = Pixels(rgba);
    for (int y = 60; y < 96; ++y)
        for (int x = 60; x < 108; ++x) EXPECT_NE(px[static_cast<size_t>(y) * kTile + x], 0u) << x << "," << y;
    EXPECT_EQ(Pixels(rgba), BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys));
}

// A lone point keeps the base disc wherever it is: in a gap of a canopy (dense parts on every side), in a
// gap of a sparse part of the cloud, beside the cloud. A disc as wide as the gap does not fill it: the gap
// stays empty around a uniform blot
TEST(CopcTilerRasterizer, ALonePointKeepsTheBaseDiscInACanopyGapInASparsePartAndBesideTheCloud) {
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    for (const int where : {0, 1, 2}) {
        SCOPED_TRACE(where);
        Scene scene;
        const auto inGap = [&](int x, int y) { return std::abs(x - (pad + 64)) <= 26 && std::abs(y - (pad + 64)) <= 26; };
        for (int y = pad - 40; y < pad + kTile + 40; ++y)
            for (int x = pad - 40; x < pad + kTile + 40; ++x) {
                if (inGap(x, y)) continue;
                if (where == 0) scene.Add(x, y);                                   // a canopy all around
                if (where == 1 && x % 10 == 0 && y % 10 == 0) scene.Add(x, y);     // a sparse part all around
                if (where == 2 && x <= pad + 30) scene.Add(x, y);                  // the cloud on the left only
            }
        scene.Add(pad + 64, pad + 64, 100.0f);
        const uint64_t point = scene.keys.back();
        SplatRasterizer s;
        s.Reset(kTile, Disc::kDisc13, pad);
        scene.Feed(s);
        s.ResolveAdaptive(rgba.data(), kMaxRadius);
        EXPECT_EQ(Covered(rgba, point), 13u);
        if (where != 0) EXPECT_EQ(Pixels(rgba), BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys));
    }
}

// A sparse part of many points (36, 12 px apart) with dense parts all around it: its place counts as dense,
// so its points are candidates, but they are one group spread beyond their discs, a surface: it keeps its
// discs and has no hole
TEST(CopcTilerRasterizer, ASparsePartOfManyPointsInsideDenseOnesKeepsItsDiscsAndHasNoHoles) {
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    Scene scene;
    const auto inPatch = [&](int x, int y) { return x >= pad + 30 && x < pad + 100 && y >= pad + 30 && y < pad + 100; };
    for (int y = pad - 40; y < pad + kTile + 40; ++y)
        for (int x = pad - 40; x < pad + kTile + 40; ++x)
            if (!inPatch(x, y)) scene.Add(x, y);
    const size_t first = scene.keys.size();
    for (int y = pad + 34; y < pad + 100; y += 12)
        for (int x = pad + 34; x < pad + 100; x += 12) scene.Add(x, y);
    ASSERT_EQ(scene.keys.size() - first, 36u);
    SplatRasterizer s;
    s.Reset(kTile, Disc::kDisc13, pad);
    scene.Feed(s);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    s.ResolveAdaptive(rgba.data(), kMaxRadius);
    const auto px = Pixels(rgba);
    // Among its inner points (the outer ones, a few pixels from the dense parts, have small discs)
    size_t holes = 0;
    for (int y = 46; y <= 82; ++y)
        for (int x = 46; x <= 82; ++x) holes += px[static_cast<size_t>(y) * kTile + x] == 0;
    EXPECT_EQ(holes, 0u);
    size_t covered = 0;
    for (size_t i = first; i < scene.keys.size(); ++i) covered += Covered(rgba, scene.keys[i]);
    EXPECT_GT(covered, 36u * 13u * 2u);
}

TEST(CopcTilerRasterizer, ASparseTileKeepsItsLargeDiscsAndHasNoGaps) {
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    SplatRasterizer s;
    for (const int pitch : {6, 12, 20, 30}) {
        Scene scene;
        scene.Block(pad - 40, pad - 40, pad + kTile + 40, pad + kTile + 40, pitch);
        s.Reset(kTile, Disc::kDisc13, pad);
        scene.Feed(s);
        const size_t opaque = s.ResolveAdaptive(rgba.data(), kMaxRadius);
        EXPECT_EQ(opaque, static_cast<size_t>(kTile) * kTile) << "pitch " << pitch << ": holes";
        // None of it is an outlier: the discs are those of the radius of the pitch.
        const auto got = Pixels(rgba);
        const auto expect = BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys);
        EXPECT_EQ(got, expect) << "pitch " << pitch;
    }
}

TEST(CopcTilerRasterizer, ASparsePartBesideADensePartKeepsItsDiscsAndHasNoHoles) {
    // The cloud's spacing is that of the dense part: the sparse part is far above its limit, every
    // anchor of it a candidate, and it is one large group, a surface the discs of which join.
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    Scene scene;
    scene.Block(pad, pad, pad + 70, pad + kTile);                            // dense, left
    scene.Block(pad + 70, pad - 30, pad + kTile + 40, pad + kTile + 40, 12);  // sparse, right
    SplatRasterizer s;
    s.Reset(kTile, Disc::kDisc13, pad);
    scene.Feed(s);
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    s.ResolveAdaptive(rgba.data(), kMaxRadius);
    // Away from the seam between the two parts (a base disc against the discs of the sparse part
    // leaves two columns of pixels, with or without outliers) the sparse part has no gap.
    const auto px = Pixels(rgba);
    size_t holes = 0;
    for (size_t y = 0; y < kTile; ++y)
        for (size_t x = 80; x < kTile; ++x) holes += px[y * kTile + x] == 0;
    EXPECT_EQ(holes, 0u);
    EXPECT_EQ(Pixels(rgba), BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys));
}

TEST(CopcTilerRasterizer, TheLimitIsThatOfTheCloudSpacingGivenNotOfTheTile) {
    // A grid 6 px apart over the tile and around it, with a gap holding one point 22 px from the
    // nearest: the limit does not come from the anchors (a tile next to this one would have others)
    // but from the spacing given, the cloud's where the point is (the place is not dense: a grid
    // point draws more than the 13-pixel disc)
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    Scene scene;
    const int P = kTile + 2 * pad;
    for (int y = 0; y < P; y += 6)
        for (int x = 0; x < P; x += 6)
            if (std::abs(x - (pad + 64)) > 21 || std::abs(y - (pad + 64)) > 21) scene.Add(x, y);
    scene.Add(pad + 64, pad + 64, 100.0f);
    const uint64_t stray = scene.keys.back();
    ASSERT_GT(scene.keys.size(), size_t{1000});
    std::vector<uint8_t> rgba(static_cast<size_t>(kTile) * kTile * 4);
    for (const double spacing : {0.0, 2.0, 8.0}) {
        SplatRasterizer s;
        s.Reset(kTile, Disc::kDisc13, pad);
        scene.Feed(s);
        s.ResolveAdaptive(rgba.data(), kMaxRadius, spacing);
        // Below the floor the limit is 11.3 px and the point, alone, is a stray; with a spacing of 8 px
        // the limit is 32 px and it keeps the disc of its distance
        if (spacing < 8) EXPECT_EQ(Covered(rgba, stray), 13u) << spacing;
        else EXPECT_GT(Covered(rgba, stray), 13u) << spacing;
        EXPECT_EQ(Pixels(rgba), BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys, spacing)) << spacing;
    }
}

TEST(CopcTilerRasterizer, OutliersAreDrawnTheSameWhateverTheOrderAndTheReuseOfTheRasterizer) {
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    std::mt19937 rng(23);
    Scene scene;
    scene.Block(pad + 10, pad + 10, pad + 60, pad + 60);
    scene.Block(pad + 80, pad + 70, pad + 150, pad + 140, 9);
    std::uniform_int_distribution<int> pos(0, kTile + 2 * pad - 1);
    for (int i = 0; i < 40; ++i) scene.Add(pos(rng), pos(rng), static_cast<float>(i % 7));
    SplatRasterizer reused;
    std::vector<uint8_t> first, rgba(static_cast<size_t>(kTile) * kTile * 4);
    for (int round = 0; round < 4; ++round) {
        std::vector<size_t> perm(scene.keys.size());
        for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        std::shuffle(perm.begin(), perm.end(), rng);
        // A tile of another size in between: the buffers are kept and sized again.
        if (round == 2) {
            reused.Reset(32, Disc::kDisc13, pad);
            reused.Add(pad + 3, pad + 3, SplatKey(1.0f, 0xFF000001u));
            reused.ResolveAdaptive(rgba.data(), kMaxRadius);
        }
        reused.Reset(kTile, Disc::kDisc13, pad);
        for (const size_t i : perm) reused.Add(scene.cx[i], scene.cy[i], scene.keys[i]);
        reused.ResolveAdaptive(rgba.data(), kMaxRadius);
        if (round == 0) first = rgba;
        ASSERT_EQ(rgba, first) << "round " << round;
    }
    EXPECT_EQ(Pixels(first), BruteAdaptive(kTile, pad, kMaxRadius, scene.cx, scene.cy, scene.keys));
}

TEST(CopcTilerRasterizer, TwoAdjacentTilesDrawTheDiscsOfTheTileThatCoversBothAlongTheirEdge) {
    // One scene over two tiles side by side and the tile that covers both: a dense ground with a
    // clearing across the edge holding strays, and a sparse part across it. The three tiles take
    // the strays against the same spacing, the cloud's at the zoom, so they go in all three and the
    // two tiles draw the pixels of the tile that covers both, for the spacing of a dense cloud and
    // for one past its density.
    constexpr int T = 128;
    const int pad = SplatRasterizer::AdaptivePad(kMaxRadius);
    const int W = 2 * T + 2 * pad;  // global buffer, in the pixels of the wide tile
    Scene global;  // global pixel (gx, gy): tile pixel gx - pad of the wide tile
    for (int y = 0; y < W; ++y)
        for (int x = 0; x < W; ++x) {
            const int tx = x - pad, ty = y - pad;
            const bool clearing = tx > T - 25 && tx < T + 25 && ty > 10 && ty < T - 10;
            const bool sparsePart = ty >= T - 10 && ty < T + 40 && tx > T - 50 && tx < T + 50;
            if (!clearing && !sparsePart) global.Add(x, y, static_cast<float>((x * 7 + y * 3) % 11));
            else if (sparsePart && (tx % 12 == 0) && (ty % 12 == 0)) global.Add(x, y);
        }
    const size_t denseEnd = global.keys.size();
    global.Add(pad + T - 3, pad + 30, 100.0f);  // strays in the clearing, apart from each other
    global.Add(pad + T + 2, pad + 95, 100.0f);
    // Only the anchors in each tile's own buffer: tile (ox, oy) of the wide tile reads global pixels
    // ox .. ox + T + 2 pad of the rows 0 .. T + 2 pad.
    for (const double spacing : {0.0, 5.0}) {
        SCOPED_TRACE(spacing);
        const auto render = [&](int size, int ox, int oy) {
            SplatRasterizer r;
            r.Reset(size, Disc::kDisc13, pad);
            for (size_t i = 0; i < global.keys.size(); ++i) {
                const int x = global.cx[i] - ox, y = global.cy[i] - oy;
                if (x >= 0 && y >= 0 && x < size + 2 * pad && y < size + 2 * pad) r.Add(x, y, global.keys[i]);
            }
            std::vector<uint8_t> rgba(static_cast<size_t>(size) * static_cast<size_t>(size) * 4);
            r.ResolveAdaptive(rgba.data(), kMaxRadius, spacing);
            return Pixels(rgba);
        };
        const auto left = render(T, 0, 0), right = render(T, T, 0);
        const auto wide = render(2 * T, 0, 0);
        size_t differ = 0, stray = 0;
        constexpr size_t N = T;  // the wide tile has 2 N pixels a row
        for (size_t y = 0; y < N; ++y)
            for (size_t x = 0; x < N; ++x) {
                differ += left[y * N + x] != wide[y * 2 * N + x];
                differ += right[y * N + x] != wide[y * 2 * N + N + x];
            }
        EXPECT_EQ(differ, 0u) << "the two tiles draw what the tile over both draws";
        for (size_t i = denseEnd; i < global.keys.size(); ++i)
            for (const uint32_t p : wide) stray += p == static_cast<uint32_t>(global.keys[i]);
        EXPECT_EQ(stray, 2u * 13u) << "the strays are base discs";
    }
}

TEST(CopcTilerRasterizer, OrderableZKeepsTheOrderOfFloats) {
    const float v[] = {-INFINITY, -1e30f, -2.5f, -1e-30f, -0.0f, 0.0f, 1e-30f, 1.0f, 2.5f, 1e30f, INFINITY};
    for (size_t i = 0; i + 1 < std::size(v); ++i)
        EXPECT_LT(ddbt::copc::tiler::OrderableZ(v[i]), ddbt::copc::tiler::OrderableZ(v[i + 1])) << v[i];
    EXPECT_NE(SplatKey(-INFINITY, 0xFF000000u), 0u);
}

}  // namespace
