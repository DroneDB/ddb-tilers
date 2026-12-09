// SPDX-License-Identifier: MPL-2.0
//
// Writes of host rasters (ddbtWriteRaster) running at the same time on the shared pool, each fill
// waiting on the pool as a read of the host does (ddbtRasterRead waiting for a block another thread
// decodes): no write may wait forever for another one or for itself.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "../exec/test_watchdog.h"
#include "../test_env.h"
#include "core/exec/thread_pool.h"
#include "ddbt/ddbt.h"

namespace ddbt::cog {
namespace {

using namespace std::chrono_literals;

constexpr int kWidth = 1024;
constexpr int kHeight = 512;
constexpr int kBlock = 64;  // 16 strips across, 8 rows of strips
constexpr int kWrites = 8;
constexpr int kRounds = 20;
// Rounds of looking for a queued task while the fill waits
constexpr int kPolls = 32;

uint8_t Sample(int band, int x, int y) { return static_cast<uint8_t>((x * 3 + y * 5 + band * 40) % 256); }

// Writes the window's RGB, then waits on the pool as a read of the host waits for a block that another
// thread decodes (the single flight of the block cache): the thread helps with queued tasks meanwhile
int FillThenWaitOnThePool(void*, int x, int y, int w, int h, uint8_t* out, size_t stride) {
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            for (int b = 0; b < 3; ++b)
                out[static_cast<size_t>(r) * stride + static_cast<size_t>(c) * 3 + static_cast<size_t>(b)] =
                    Sample(b, x + c, y + r);
    int polls = 0;
    exec::DefaultPool().HelpUntil([&polls] { return ++polls > kPolls; },
                                  [](exec::detail::Parker&) { return true; });
    return 0;
}

// A fill that waits on the pool helps with nothing but its own work: before, it ran a queued strip of
// its own write (whose Produce waited for the mutex the fill held: a thread waiting for itself) or of
// another write whose fill did the same with this one, and 5 exports of one raster at once hung
TEST(HostWrite, ConcurrentWritesWhoseFillsWaitOnThePoolFinish) {
    test::Watchdog dog(60s, "ConcurrentWritesWhoseFillsWaitOnThePoolFinish");
    test::TempDir dir("ddbt-host-write");
    const std::string options = R"({"width": )" + std::to_string(kWidth) + R"(, "height": )" +
                                std::to_string(kHeight) + R"(, "colorInterp": ["Red", "Green", "Blue"], "blockSize": )" +
                                std::to_string(kBlock) + R"(, "overviewFactors": [2, 4, 8]})";
    for (int round = 0; round < kRounds; ++round) {
        std::vector<ddbtErr> results(kWrites, DDBT_ERR_EXCEPTION);
        std::vector<std::thread> writers;
        for (int i = 0; i < kWrites; ++i)
            writers.emplace_back([&, i] {
                const std::string out = dir.File("w" + std::to_string(i) + ".tif");
                results[static_cast<size_t>(i)] =
                    ddbtWriteRaster(out.c_str(), options.c_str(), FillThenWaitOnThePool, nullptr, nullptr, nullptr);
            });
        for (auto& t : writers) t.join();
        for (int i = 0; i < kWrites; ++i) ASSERT_EQ(results[static_cast<size_t>(i)], DDBT_ERR_NONE) << round << " " << i;
    }

    // The pixels the fills wrote
    for (int i = 0; i < kWrites; ++i) {
        ddbtRaster* raster = nullptr;
        ASSERT_EQ(ddbtRasterOpen(dir.File("w" + std::to_string(i) + ".tif").c_str(), &raster), DDBT_ERR_NONE)
            << ddbtLastError();
        const int bands[3] = {1, 2, 3};
        std::vector<uint8_t> got(static_cast<size_t>(kWidth) * kHeight * 3);
        ASSERT_EQ(ddbtRasterRead(raster, 0, 0, kWidth, kHeight, kWidth, kHeight, bands, 3, DDBT_SAMPLE_NATIVE,
                                 got.data(), nullptr),
                  DDBT_ERR_NONE)
            << ddbtLastError();
        ddbtRasterClose(raster);
        for (int b = 0; b < 3; ++b)
            for (int y = 0; y < kHeight; ++y)
                for (int x = 0; x < kWidth; ++x)
                    ASSERT_EQ(got[(static_cast<size_t>(b) * kHeight + static_cast<size_t>(y)) * kWidth +
                                  static_cast<size_t>(x)],
                              Sample(b, x, y))
                        << i << " " << b << " " << x << "," << y;
    }
}

}  // namespace
}  // namespace ddbt::cog
