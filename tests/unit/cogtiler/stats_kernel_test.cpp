// SPDX-License-Identifier: MPL-2.0
// The statistics kernels shared by the tiler and the COG builder (cog/tiler/stats_kernel.h):
// Welford as DroneDB computes it, exact sums independent of chunking and merge order for
// integer samples, the correctly rounded mean, the same bits on every CPU target.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <type_traits>
#include <vector>

#include "../test_env.h"
#include "cog/tiler/stats_kernel.h"
#include "ddbt/ddbt.h"
#include "core/simd/simd.h"

namespace stats = ddbt::cog::stats;
using ddbt::cog::tiff::SampleType;

namespace {

template <typename T>
std::vector<uint8_t> Bytes(const std::vector<T>& v) {
    std::vector<uint8_t> b(v.size() * sizeof(T));
    std::memcpy(b.data(), v.data(), b.size());
    return b;
}

// Runs of `count` samples (one band, step = sizeof(T)) split at `cuts`, each a chunk; merged in
// `order` (indexes of the chunks).
template <typename T>
stats::ExactSums ExactChunks(const std::vector<T>& v, const std::vector<uint8_t>& mask, const stats::SampleFilter& f,
                             std::vector<uint32_t> cuts, bool reverse) {
    const auto bytes = Bytes(v);
    cuts.insert(cuts.begin(), 0);
    cuts.push_back(static_cast<uint32_t>(v.size()));
    std::vector<stats::ExactSums> chunks;
    for (size_t k = 0; k + 1 < cuts.size(); ++k) {
        stats::ExactSums c;
        // Each chunk itself in two runs.
        const uint32_t a = cuts[k], b = cuts[k + 1], mid = a + (b - a) / 3;
        stats::AddRun(c, f, bytes.data() + a * sizeof(T), sizeof(T), mid - a, mask.empty() ? nullptr : mask.data() + a,
                      nullptr);
        stats::AddRun(c, f, bytes.data() + mid * sizeof(T), sizeof(T), b - mid,
                      mask.empty() ? nullptr : mask.data() + mid, nullptr);
        chunks.push_back(c);
    }
    if (reverse) std::reverse(chunks.begin(), chunks.end());
    stats::ExactSums total;
    for (const auto& c : chunks) stats::Merge(total, c);
    return total;
}

template <typename T>
void CheckIntegerExact(SampleType type, T lo, T hi, uint64_t seed) {
    std::mt19937_64 rng(seed);
    const size_t n = 200003;
    std::vector<T> v(n);
    std::vector<uint8_t> mask(n);
    for (size_t i = 0; i < n; ++i) {
        const uint64_t range = static_cast<uint64_t>(static_cast<int64_t>(hi) - static_cast<int64_t>(lo)) + 1;
        v[i] = static_cast<T>(static_cast<int64_t>(lo) + static_cast<int64_t>(rng() % range));
        mask[i] = rng() % 7 == 0 ? 0 : 255;
    }
    const T nd = v[5];
    const stats::SampleFilter f{type, true, static_cast<double>(nd)};
    // Reference: exact integer sums (the sum below 2^53, so sum / n in doubles is the correctly
    // rounded mean).
    long double sumL = 0;
    int64_t sum = 0;
    uint64_t count = 0;
    double mn = 1e300, mx = -1e300;
    std::vector<double> kept;
    for (size_t i = 0; i < n; ++i) {
        if (mask[i] == 0 || v[i] == nd) continue;
        sum += static_cast<int64_t>(v[i]);
        sumL += static_cast<long double>(v[i]);
        ++count;
        mn = std::min(mn, static_cast<double>(v[i]));
        mx = std::max(mx, static_cast<double>(v[i]));
        kept.push_back(static_cast<double>(v[i]));
    }
    ASSERT_LT(std::abs(sumL), 9.0e15L);
    const double mean = static_cast<double>(sum) / static_cast<double>(count);
    double ss = 0;  // two-pass variance around the exact mean, for the std (not bit-compared)
    for (const double x : kept) ss += (x - mean) * (x - mean);
    const double sd = std::sqrt(ss / static_cast<double>(count));

    const auto a = stats::Finish(ExactChunks(v, mask, f, {}, false));
    const auto b = stats::Finish(ExactChunks(v, mask, f, {1, 999, 50000, 50001, 123457}, false));
    const auto c = stats::Finish(ExactChunks(v, mask, f, {1, 999, 50000, 50001, 123457}, true));
    ASSERT_TRUE(a && b && c);
    for (const auto* r : {&*a, &*b, &*c}) {
        EXPECT_EQ(r->valid, count);
        EXPECT_EQ(r->min, mn);
        EXPECT_EQ(r->max, mx);
        EXPECT_EQ(r->mean, mean) << "type " << static_cast<int>(type);
        EXPECT_NEAR(r->stdDev, sd, 1e-12 * sd);
    }
    // Chunking and merge order do not change a bit.
    EXPECT_EQ(a->mean, c->mean);
    EXPECT_EQ(a->stdDev, b->stdDev);
    EXPECT_EQ(a->stdDev, c->stdDev);
}

}  // namespace

TEST(StatsKernel, IntegerSumsAreExactAndOrderFree) {
    CheckIntegerExact<uint8_t>(SampleType::kU8, 0, 255, 1);
    CheckIntegerExact<int8_t>(SampleType::kI8, -128, 127, 2);
    CheckIntegerExact<uint16_t>(SampleType::kU16, 0, 65535, 3);
    CheckIntegerExact<int16_t>(SampleType::kI16, -32768, 32767, 4);
    CheckIntegerExact<uint32_t>(SampleType::kU32, 0, 4000000000u, 5);
    CheckIntegerExact<int32_t>(SampleType::kI32, -2000000000, 2000000000, 6);
}

TEST(StatsKernel, IntegerMeanIsCorrectlyRoundedWhereWelfordIsNot) {
    // 10^7 bytes: Welford's running mean drifts by its rounding errors, the exact sums give
    // sum / n correctly rounded.
    std::mt19937_64 rng(11);
    std::vector<uint8_t> v(10000000);
    int64_t sum = 0;
    for (auto& x : v) {
        x = static_cast<uint8_t>(rng() % 256);
        sum += x;
    }
    const stats::SampleFilter f{SampleType::kU8, false, 0};
    stats::ExactSums e;
    stats::Welford w;
    stats::AddRun(e, f, v.data(), 1, static_cast<uint32_t>(v.size()), nullptr, nullptr);
    stats::AddRun(w, f, v.data(), 1, static_cast<uint32_t>(v.size()), nullptr, nullptr);
    const double exact = static_cast<double>(sum) / static_cast<double>(v.size());
    EXPECT_EQ(stats::Finish(e)->mean, exact);
    EXPECT_NEAR(stats::Finish(w)->mean, exact, 1e-9);  // close, not the same bits in general
}

TEST(StatsKernel, FloatSumsOfRepresentableValuesAreExact) {
    // Multiples of 2^-10 below 2^20: every double-double sum is exact, so the result is the
    // correctly rounded mean and independent of chunking.
    std::mt19937_64 rng(7);
    const size_t n = 100001;
    std::vector<float> v(n);
    std::vector<uint8_t> mask;
    int64_t k = 0;
    size_t count = 0;
    for (size_t i = 0; i < n; ++i) {
        const int64_t q = static_cast<int64_t>(rng() % (uint64_t{1} << 30)) - (int64_t{1} << 29);
        v[i] = static_cast<float>(static_cast<double>(q) / 1024.0);
        if (i % 1000 == 3) v[i] = std::numeric_limits<float>::quiet_NaN();
        if (i % 1000 == 5) v[i] = -std::numeric_limits<float>::infinity();
        if (i % 1000 == 7) v[i] = -32767.0f;
        if (!std::isfinite(v[i]) || v[i] == -32767.0f) continue;
        k += static_cast<int64_t>(static_cast<double>(v[i]) * 1024.0);
        ++count;
    }
    const stats::SampleFilter f{SampleType::kF32, true, -32767.0};
    const auto a = stats::Finish(ExactChunks(v, mask, f, {}, false));
    const auto b = stats::Finish(ExactChunks(v, mask, f, {10, 20000, 77777}, true));
    ASSERT_TRUE(a && b);
    EXPECT_EQ(a->valid, count);
    EXPECT_EQ(a->mean, static_cast<double>(k) / (1024.0 * static_cast<double>(count)));
    EXPECT_EQ(a->mean, b->mean);
    EXPECT_EQ(a->stdDev, b->stdDev);
}

TEST(StatsKernel, WelfordIsDroneDbsLoop) {
    std::mt19937_64 rng(3);
    const uint32_t n = 50000;
    std::vector<float> v(n);
    std::vector<uint8_t> mask(n);
    for (uint32_t i = 0; i < n; ++i) {
        v[i] = static_cast<float>(rng() % 100000) / 7.0f;
        mask[i] = rng() % 9 == 0 ? 0 : 255;
    }
    v[17] = 0.1f;
    const auto bytes = Bytes(v);
    // NoData 0.1 compared as float (the double 0.1 is not the float 0.1).
    const stats::SampleFilter f{SampleType::kF32, true, 0.1};
    stats::Welford w;
    stats::AddRun(w, f, bytes.data(), 4, 1000, mask.data(), nullptr);
    stats::AddRun(w, f, bytes.data() + 4000, 4, n - 1000, mask.data() + 1000, nullptr);
    double mean = 0, m2 = 0, lo = std::numeric_limits<double>::infinity(), hi = -lo;
    uint64_t c = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const double x = v[i];
        if (mask[i] == 0 || static_cast<float>(x) == 0.1f) continue;
        ++c;
        lo = std::min(lo, x);
        hi = std::max(hi, x);
        const double d = x - mean;
        mean += d / static_cast<double>(c);
        m2 += d * (x - mean);
    }
    const auto r = stats::Finish(w);
    ASSERT_TRUE(r);
    EXPECT_EQ(r->valid, c);
    EXPECT_EQ(r->mean, mean);
    EXPECT_EQ(r->stdDev, std::sqrt(m2 / static_cast<double>(c)));
    EXPECT_EQ(r->min, lo);
    EXPECT_EQ(r->max, hi);
}

// The opaque value of an alpha band is the all-ones value that holds its largest sample
TEST(StatsKernel, TheOpaqueValueOfAnAlphaBand) {
    EXPECT_EQ(ddbtAlphaOpaqueValue(255), 255);
    EXPECT_EQ(ddbtAlphaOpaqueValue(254.5), 255) << "a Float32 alpha just below 255";
    EXPECT_EQ(ddbtAlphaOpaqueValue(128), 255);
    EXPECT_EQ(ddbtAlphaOpaqueValue(256), 511) << "an alpha above 255 is not of 0 .. 255";
    EXPECT_EQ(ddbtAlphaOpaqueValue(65535), 65535);
    EXPECT_EQ(ddbtAlphaOpaqueValue(1), 1) << "a floating-point alpha of 0 .. 1";
    EXPECT_EQ(ddbtAlphaOpaqueValue(0.5), 1);
    EXPECT_EQ(ddbtAlphaOpaqueValue(4294967295.0), 4294967295.0);
    EXPECT_TRUE(std::isnan(ddbtAlphaOpaqueValue(0))) << "no pixel is opaque";
    EXPECT_TRUE(std::isnan(ddbtAlphaOpaqueValue(-25)));
    EXPECT_TRUE(std::isnan(ddbtAlphaOpaqueValue(std::numeric_limits<double>::quiet_NaN())));
}

// An alpha band of any type hides every pixel it does not show fully opaque: transparent, partly
// transparent, the ringing of a cubic kernel below 0 or above the opaque value, NaN. A mask byte below
// 255 hides its pixel too.
TEST(StatsKernel, OnlyTheFullyOpaquePixelsHaveAValue) {
    // (value, alpha) pairs: an ODM 16-bit alpha of 0 / 255, which GDAL's rule (alpha / 257) took as
    // transparent everywhere
    const std::vector<uint16_t> u16 = {10, 255, 20, 0, 30, 128, 40, 255};
    const stats::SampleFilter f16{SampleType::kU16, false, 0};
    // A Float32 alpha with the edge of a cubic overview: -25, 128.5, 279 is not 255
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::vector<float> f32 = {0.5f, 255, 0.0f, 0, 0.7f, -25, 0.3f, 128.5f, 0.9f, 255, 0.1f, nan, 0.2f, 254.9f};
    const stats::SampleFilter fF{SampleType::kF32, false, 0};
    const auto b16 = Bytes(u16), bF = Bytes(f32);
    stats::Welford w16, wF;
    stats::ExactSums e16, eF;
    stats::AddRun(w16, f16, b16.data(), 4, 4, nullptr, b16.data() + 2);
    stats::AddRun(e16, f16, b16.data(), 4, 4, nullptr, b16.data() + 2);
    stats::AddRun(wF, fF, bF.data(), 8, 7, nullptr, bF.data() + 4);
    stats::AddRun(eF, fF, bF.data(), 8, 7, nullptr, bF.data() + 4);
    for (const auto& r : {stats::Finish(w16), stats::Finish(e16)}) {
        ASSERT_TRUE(r);
        EXPECT_EQ(r->valid, 2u);
        EXPECT_EQ(r->mean, 25.0);
        EXPECT_EQ(r->min, 10.0);
        EXPECT_EQ(r->max, 40.0);
    }
    for (const auto& r : {stats::Finish(wF), stats::Finish(eF)}) {
        ASSERT_TRUE(r);
        EXPECT_EQ(r->valid, 2u);
        EXPECT_EQ(r->min, static_cast<double>(0.5f));
        EXPECT_EQ(r->max, static_cast<double>(0.9f));
    }
    // A mask of 8 bits: only 255 is fully opaque
    const std::vector<uint8_t> values = {1, 2, 3, 4};
    const std::vector<uint8_t> mask = {255, 128, 0, 255};
    stats::ExactSums m;
    stats::AddRun(m, stats::SampleFilter{SampleType::kU8, false, 0}, values.data(), 1, 4, mask.data(), nullptr);
    EXPECT_EQ(stats::Finish(m)->valid, 2u);
    EXPECT_EQ(stats::Finish(m)->mean, 2.5);
    EXPECT_FALSE(stats::Finish(stats::ExactSums{}));
    EXPECT_FALSE(stats::Finish(stats::Welford{}));
}

// The opaque value is that of the largest alpha of the whole raster, whatever the order of the runs and
// chunks: a run whose alpha is larger starts the accumulation again, a chunk of a larger opaque value
// replaces the others, and a raster whose largest alpha is not an opaque value has no pixel with a value.
TEST(StatsKernel, TheOpaqueValueIsThatOfTheWholeRaster) {
    // A run of an alpha of 0 .. 1 (as if the raster were a Float32 alpha of 0 .. 1), then a run of 0 .. 255
    const std::vector<float> low = {1, 1, 2, 1, 3, 0};
    const std::vector<float> high = {4, 255, 5, 1, 6, 255};
    const stats::SampleFilter f{SampleType::kF32, false, 0};
    const auto bl = Bytes(low), bh = Bytes(high);
    for (const bool lowFirst : {true, false}) {
        stats::Welford w;
        stats::ExactSums e, a, b;
        const auto& first = lowFirst ? bl : bh;
        const auto& second = lowFirst ? bh : bl;
        for (const auto* run : {&first, &second}) {
            stats::AddRun(w, f, run->data(), 8, 3, nullptr, run->data() + 4);
            stats::AddRun(e, f, run->data(), 8, 3, nullptr, run->data() + 4);
        }
        stats::AddRun(a, f, first.data(), 8, 3, nullptr, first.data() + 4);
        stats::AddRun(b, f, second.data(), 8, 3, nullptr, second.data() + 4);
        stats::Merge(a, b);
        for (const auto& r : {stats::Finish(w), stats::Finish(e), stats::Finish(a)}) {
            ASSERT_TRUE(r) << lowFirst;
            EXPECT_EQ(r->valid, 2u) << lowFirst;
            EXPECT_EQ(r->min, 4.0) << lowFirst;
            EXPECT_EQ(r->max, 6.0) << lowFirst;
        }
    }
    // Ringing above 255 at full resolution: the opaque value is 511, which no pixel has
    const std::vector<float> rung = {1, 255, 2, 279};
    const auto br = Bytes(rung);
    stats::ExactSums r;
    stats::AddRun(r, f, br.data(), 8, 2, nullptr, br.data() + 4);
    EXPECT_FALSE(stats::Finish(r));
}

namespace {
// Sets (or unsets, value == nullptr) DDBT_STATS_MODE for the scope and restores it.
struct ScopedStatsMode : ddbt::test::ScopedEnv {
    explicit ScopedStatsMode(const char* value) : ScopedEnv("DDBT_STATS_MODE", value) {}
};
}  // namespace

TEST(StatsKernel, ExactIsTheDefaultMode) {
    {
        ScopedStatsMode m(nullptr);
        EXPECT_EQ(stats::StatsModeFromEnv(), stats::StatsMode::kExact);
    }
    {
        ScopedStatsMode m("");
        EXPECT_EQ(stats::StatsModeFromEnv(), stats::StatsMode::kExact);
    }
    {
        ScopedStatsMode m("exact");
        EXPECT_EQ(stats::StatsModeFromEnv(), stats::StatsMode::kExact);
    }
    {
        ScopedStatsMode m("something-else");
        EXPECT_EQ(stats::StatsModeFromEnv(), stats::StatsMode::kExact);
    }
}

TEST(StatsKernel, CompatIsOptIn) {
    ScopedStatsMode m("compat");
    EXPECT_EQ(stats::StatsModeFromEnv(), stats::StatsMode::kCompat);
}

namespace {

// Samples of type T with NaN / infinities (floating point), the NoData value, masked pixels and an
// alpha sample per pixel (2 samples per pixel: value, alpha).
template <typename T>
void CheckEveryTargetGivesTheSameBits(SampleType type, uint64_t seed) {
    std::mt19937_64 rng(seed);
    const size_t n = 4099;
    std::vector<T> px(2 * n);
    std::vector<uint8_t> mask(n);
    const T nd = static_cast<T>(7);
    for (size_t i = 0; i < n; ++i) {
        if constexpr (std::is_floating_point_v<T>) {
            const uint64_t r = rng() % 61;
            px[2 * i] = r == 0   ? std::numeric_limits<T>::quiet_NaN()
                        : r == 1 ? std::numeric_limits<T>::infinity()
                        : r == 2 ? nd
                                 : static_cast<T>(std::ldexp(static_cast<double>(rng() % 2000001) - 1e6, static_cast<int>(rng() % 40) - 30));
        } else {
            px[2 * i] = rng() % 53 == 0 ? nd : static_cast<T>(rng());
        }
        px[2 * i + 1] = static_cast<T>(rng() % 17 == 0 ? 0 : 255);
        mask[i] = rng() % 13 == 0 ? 0 : 255;
    }
    const auto bytes = Bytes(px);
    struct Guard {
        ~Guard() { ddbt::simd::ForceTargetForTest(0); }
    } guard;
    bool first = true;
    stats::ExactSums wantExact[4];
    stats::Welford wantWelford[4];
    for (const int64_t bit : ddbt::simd::SupportedTargetBits()) {
        ddbt::simd::ForceTargetForTest(bit);
        const std::string target = ddbt::simd::TargetNameOf(bit);
        for (int k = 0; k < 4; ++k) {
            stats::SampleFilter f;
            f.type = type;
            f.hasNodata = (k & 1) != 0;
            f.nodata = static_cast<double>(nd);
            const uint8_t* m = (k & 2) != 0 ? mask.data() : nullptr;
            const uint8_t* alpha = (k & 2) != 0 ? bytes.data() + sizeof(T) : nullptr;
            stats::ExactSums e;
            stats::Welford w;
            stats::AddRun(e, f, bytes.data(), 2 * sizeof(T), static_cast<uint32_t>(n), m, alpha);
            stats::AddRun(w, f, bytes.data(), 2 * sizeof(T), static_cast<uint32_t>(n), m, alpha);
            if (first) {
                wantExact[k] = e;
                wantWelford[k] = w;
                continue;
            }
            const auto& we = wantExact[k];
            const auto& ww = wantWelford[k];
            EXPECT_EQ(e.n, we.n) << target << " " << k;
            EXPECT_EQ(std::memcmp(&e.lo, &we.lo, sizeof(double)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&e.hi, &we.hi, sizeof(double)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&e.sum, &we.sum, sizeof(e.sum)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&e.sumSq, &we.sumSq, sizeof(e.sumSq)), 0) << target << " " << k;
            EXPECT_EQ(w.n, ww.n) << target << " " << k;
            EXPECT_EQ(std::memcmp(&w.mean, &ww.mean, sizeof(double)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&w.m2, &ww.m2, sizeof(double)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&w.lo, &ww.lo, sizeof(double)), 0) << target << " " << k;
            EXPECT_EQ(std::memcmp(&w.hi, &ww.hi, sizeof(double)), 0) << target << " " << k;
        }
        first = false;
    }
}

}  // namespace

// The accumulation loops are compiled per CPU target: every target gives the bits of the others.
TEST(StatsKernel, EveryTargetGivesTheSameBits) {
    CheckEveryTargetGivesTheSameBits<uint8_t>(SampleType::kU8, 1);
    CheckEveryTargetGivesTheSameBits<int8_t>(SampleType::kI8, 2);
    CheckEveryTargetGivesTheSameBits<uint16_t>(SampleType::kU16, 3);
    CheckEveryTargetGivesTheSameBits<int16_t>(SampleType::kI16, 4);
    CheckEveryTargetGivesTheSameBits<uint32_t>(SampleType::kU32, 5);
    CheckEveryTargetGivesTheSameBits<int32_t>(SampleType::kI32, 6);
    CheckEveryTargetGivesTheSameBits<float>(SampleType::kF32, 7);
    CheckEveryTargetGivesTheSameBits<double>(SampleType::kF64, 8);
}
