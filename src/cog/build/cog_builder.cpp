// SPDX-License-Identifier: MPL-2.0
#include "cog/build/cog_builder.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <stdexcept>

#include "cog/build/derived_source.h"
#include "cog/build/pipeline.h"
#include "cog/build/source.h"
#include "cog/build/source_stats.h"
#include "cog/build/stats.h"
#include "cog/codecs/jpeg.h"
#include "cog/pyramid/average.h"
#include "cog/pyramid/overview.h"
#include "cog/tiff/gdal_metadata.h"
#include "cog/tiler/cog_source.h"
#include "cog/tiler/raster_io.h"
#include "cog/warp/bilinear.h"
#include "cog/warp/warp_producer.h"
#include "core/exec/parallel_for.h"
#include "core/exec/task_group.h"
#include "core/exec/thread_pool.h"

namespace ddbt::cog::build {

const char* OverviewResamplingName(OverviewResampling r) noexcept {
    switch (r) {
        case OverviewResampling::kNearest:
            return "NEAREST";
        case OverviewResampling::kAverage:
            return "AVERAGE";
        default:
            return "CUBIC";
    }
}

const char* TransparencyName(Transparency t) noexcept {
    switch (t) {
        case Transparency::kNone: return "none";
        case Transparency::kMask: return "mask";
        case Transparency::kAlpha: return "alpha";
        case Transparency::kNoData: return "nodata";
    }
    return "none";
}

bool IsFloatType(tiff::SampleType t) {
    return t == tiff::SampleType::kF16 || t == tiff::SampleType::kF32 || t == tiff::SampleType::kF64;
}

// Photometric and ExtraSamples GDAL's GTiff CreateCopy writes for bands with these colour
// interpretations (RGB when the first three are red, green, blue; alpha extra samples as
// unassociated alpha).
void SetPhotometric(Plan& p, const std::vector<std::string>& interps) {
    const int n = p.bands;
    int colour = 1;
    if (n >= 3 && interps.size() >= 3 && interps[0] == "Red" && interps[1] == "Green" && interps[2] == "Blue") {
        p.photometric = tiff::photometric::kRgb;
        colour = 3;
    } else {
        p.photometric = tiff::photometric::kMinIsBlack;
    }
    p.extraSamples.clear();
    for (int b = colour; b < n; ++b)
        p.extraSamples.push_back(static_cast<size_t>(b) < interps.size() && interps[static_cast<size_t>(b)] == "Alpha"
                                     ? tiff::extrasample::kUnassociatedAlpha
                                     : tiff::extrasample::kUnspecified);
}

void SetPalette(Plan& p, const std::vector<std::array<uint8_t, 3>>& table) {
    p.photometric = tiff::photometric::kPalette;
    p.extraSamples.clear();
    if (p.bands == 2) {
        // GTiff's CreateCopy of a palette of 2 bands writes the second one as unassociated alpha, which then masks
        // band 1 (GDAL's alpha mask rule) unless a nodata value or a mask decides the transparency
        p.extraSamples.push_back(tiff::extrasample::kUnassociatedAlpha);
        if (p.transparency == Transparency::kNone) {
            p.transparency = Transparency::kAlpha;
            p.alphaBand = 1;
            p.alphaIsGdalMask = AlphaMaskRule(p.bands, p.alphaBand, p.type);
        }
    }
    // CreateTIFFColorTable: 256 entries for 8-bit samples, 65536 for 16-bit
    const size_t n = tiff::SampleTypeSize(p.type) == 1 ? 256 : 65536;
    p.colorMap.assign(3 * n, 0);
    for (size_t i = 0; i < std::min(n, table.size()); ++i)
        for (size_t c = 0; c < 3; ++c) p.colorMap[c * n + i] = static_cast<uint16_t>(table[i][c] * 257u);
    p.resampling = OverviewResampling::kNearest;
}

void SetComplex(Plan& p, const std::vector<std::string>& interps) {
    const int values = p.bands;
    p.bands = values / 2;
    SetPhotometric(p, interps);
    p.bands = values;
    p.complex = true;
    p.resampling = OverviewResampling::kNearest;
    p.predictor = IsFloatType(p.type) ? 1 : 2;
}

std::string OutputMetadata(const std::string& src, const Plan& plan, bool dropStatistics) {
    // The colour interpretations GTiff stores in GDAL_METADATA are those the photometric does not
    // give: a YCbCr JPEG is RGB, a palette image is a palette
    const bool interpsGiven = plan.photometric == tiff::photometric::kYCbCr || plan.photometric == tiff::photometric::kPalette;
    std::string items;
    if (!src.empty()) {
        const size_t open = src.find("<GDALMetadata>");
        const size_t close = src.rfind("</GDALMetadata>");
        if (open != std::string::npos && close != std::string::npos && close > open) {
            std::string body = src.substr(open + 14, close - open - 14);
            size_t pos = 0;
            while (pos < body.size()) {
                size_t nl = body.find('\n', pos);
                if (nl == std::string::npos) nl = body.size();
                const std::string line = body.substr(pos, nl - pos);
                // gdalwarp does not copy band statistics (STATISTICS_*): the warp changes them.
                const bool stats = dropStatistics && line.find("name=\"STATISTICS_") != std::string::npos;
                const bool interp = interpsGiven && line.find("role=\"colorinterp\"") != std::string::npos;
                if (line.find("<Item") != std::string::npos && line.find("domain=\"IMAGE_STRUCTURE\"") == std::string::npos &&
                    !stats && !interp)
                    items += line + "\n";
                pos = nl + 1;
            }
        }
    }
    if (!plan.overviews.empty())
        items += std::string("  <Item name=\"OVERVIEW_RESAMPLING\" domain=\"IMAGE_STRUCTURE\">") +
                 OverviewResamplingName(plan.resampling) + "</Item>\n";
    return items.empty() ? std::string() : "<GDALMetadata>\n" + items + "</GDALMetadata>\n";
}

// GDAL's GetMaskBand alpha rule: the last band of a 2 / 4 band 8 / 16-bit raster.
bool AlphaMaskRule(int bands, int alphaBand, tiff::SampleType t) {
    return (bands == 2 || bands == 4) && alphaBand == bands - 1 &&
           (t == tiff::SampleType::kU8 || t == tiff::SampleType::kU16);
}

namespace {

using encode::ByteBuffer;
using encode::Codec;

// ---------------------------------------------------------------------------------------------
// Plan helpers

int ConfiguredJpegQuality() {
    const char* e = std::getenv("DDB_COG_JPEG_QUALITY");
    if (e == nullptr) return 75;
    return std::clamp(std::atoi(e), 1, 100);
}


void SetLossless(Plan& p, const BuildOptions& o) {
    p.codec = o.losslessCodec == Codec::kJpeg || o.losslessCodec == Codec::kNone ? Codec::kLzw : o.losslessCodec;
    p.predictor = p.complex ? (IsFloatType(p.type) ? 1 : 2) : (IsFloatType(p.type) ? 3 : 2);
    p.level = o.level;
}


Expected<Plan> OwnGridPlan(const RasterSource& src, const BuildOptions& o) {
    Plan p;
    p.ownGrid = true;
    p.width = src.Width();
    p.height = src.Height();
    p.blockSize = src.BlockWidth();
    p.geoTransform = *src.Georef().geoTransform;
    p.overviews = pyramid::OverviewSizes(p.width, p.height, p.blockSize, false);
    p.bands = src.Bands();
    p.type = src.Type();
    std::vector<std::string> interps;
    for (int b = 0; b < p.bands; ++b) interps.push_back(src.ColorInterp(b));
    SetPhotometric(p, interps);
    if (src.NoData()) {
        // A mask (the source's, else of the pixels where not every band is at nodata) beside the nodata
        // of several bands
        const bool mask = src.AlphaBand() < 0 && !src.Complex() && NodataNeedsMask(p.bands);
        p.transparency = mask ? Transparency::kMask : Transparency::kNoData;
        p.nodata = src.NoData();
        p.nodataText = src.NoDataText();
    } else if (src.HasMask()) {
        p.transparency = Transparency::kMask;
    } else if (src.AlphaBand() >= 0) {
        p.transparency = Transparency::kAlpha;
        p.alphaBand = src.AlphaBand();
        p.alphaIsGdalMask = AlphaMaskRule(p.bands, p.alphaBand, p.type);
    }
    // GTiff's CreateCopy writes the colour table of band 1 for an image of 1 or 2 bands
    if (const auto table = src.ColorTable(); table && p.bands <= 2) SetPalette(p, *table);
    if (src.Complex()) {
        std::vector<std::string> complexInterps;
        for (int b = 0; b < p.bands / 2; ++b) complexInterps.push_back(src.ColorInterp(b));
        SetComplex(p, complexInterps);
    }
    // cogOwnGridCreationOptions: JPEG at the source's quality for a 3-band 8-bit JPEG source
    // without nodata, LZW + predictor otherwise.
    const std::optional<int> q = src.IsJpeg() ? std::optional<int>(src.JpegQuality().value_or(ConfiguredJpegQuality()))
                                              : std::nullopt;
    const bool jpeg = !o.noJpeg && q && p.bands == 3 && p.type == tiff::SampleType::kU8 && !src.NoData();
    if (jpeg) {
        p.codec = Codec::kJpeg;
        p.jpegQuality = std::min(*q, 100);
        p.photometric = tiff::photometric::kYCbCr;
    } else {
        SetLossless(p, o);
    }
    p.gdalMetadata = OutputMetadata(src.GdalMetadata(), p, false);
    return p;
}

// ---------------------------------------------------------------------------------------------
// Own grid: tile (col, row) of the output is block (col, row) of the source.

class OwnGridProducer final : public TileProducer {
public:
    OwnGridProducer(const RasterSource& src, const Plan& plan) : src_(src), plan_(plan) {
        for (int b = 0; b < plan.bands; ++b) bandOffsets_.push_back(static_cast<size_t>(b) * plan.SampleSize());
        // The source's mask copied into a 1-bit one: is it more than transparent and opaque (an 8-bit mask)?
        detectGraded_ = plan.MaskOut() && !plan.gradedMask && src.HasMask();
    }

    void Produce(uint32_t col, Strip& s) override {
        thread_local std::vector<uint8_t> block, mask;
        block.resize(src_.BlockBytes());
        auto rows = src_.ReadBlock(col, s.row, block.data());
        if (!rows.ok()) throw std::runtime_error(std::string(rows.status().message()));
        const uint32_t bw = src_.BlockWidth();
        const uint32_t x0 = col * bw;
        const uint32_t vw = std::min(bw, s.width - x0);
        const size_t pb = s.pixelBytes;
        for (uint32_t y = 0; y < s.rows; ++y)
            std::memcpy(s.Pixel(x0, y), block.data() + static_cast<size_t>(y) * bw * pb, static_cast<size_t>(vw) * pb);
        if (plan_.MaskOut()) {
            mask.resize(static_cast<size_t>(bw) * src_.BlockHeight());
            if (src_.HasMask()) {
                const Status st = src_.ReadMaskBlock(col, s.row, mask.data());
                if (!st.ok()) throw std::runtime_error(std::string(st.message()));
            } else {
                // The nodata of several bands (NodataNeedsMask)
                warp::UnifiedValidity(src_.Type(), block.data(), pb, mask.size(), bandOffsets_, *plan_.nodata, 255,
                                      mask.data());
            }
            for (uint32_t y = 0; y < s.rows; ++y)
                std::memcpy(s.MaskAt(x0, y), mask.data() + static_cast<size_t>(y) * bw, vw);
            if (detectGraded_ && !graded_.load(std::memory_order_relaxed) &&
                tiff::SummarizeMaskBytes(mask.data(), bw, vw, s.rows).anyBetween)
                graded_.store(true, std::memory_order_relaxed);
        }
        decoded_.fetch_add(1, std::memory_order_relaxed);
    }
    uint64_t BlocksDecoded() const override { return decoded_.load(); }
    bool SawGradedTransparency() const override { return graded_.load(std::memory_order_relaxed); }

private:
    const RasterSource& src_;
    const Plan& plan_;
    std::vector<size_t> bandOffsets_;  // the byte offsets of the bands in a pixel
    std::atomic<uint64_t> decoded_{0};
    bool detectGraded_ = false;
    std::atomic<bool> graded_{false};
};

// ---------------------------------------------------------------------------------------------
// A raster a host computes: tile (col, row) is the window the host fills.

// GTiffFormatGDALNoDataTagValue
std::string GdalNoDataText(double nodata) {
    if (std::isnan(nodata)) return "nan";
    char text[64];
    std::snprintf(text, sizeof text, "%.17g", nodata);
    return text;
}

// The colour interpretation the photometric and ExtraSamples of a GTiff give band b (0-based): red,
// green, blue for RGB, grey for the first band of min-is-black, alpha for an alpha extra sample,
// undefined for any other
std::string ImpliedColorInterp(const Plan& p, size_t b) {
    const size_t colour = p.photometric == tiff::photometric::kRgb ? 3 : 1;
    if (b < colour) {
        static const char* const rgb[3] = {"Red", "Green", "Blue"};
        return colour == 3 ? rgb[b] : p.photometric == tiff::photometric::kPalette ? "Palette" : "Gray";
    }
    const size_t extra = b - colour;
    if (extra < p.extraSamples.size() && (p.extraSamples[extra] == 1 || p.extraSamples[extra] == 2)) return "Alpha";
    return "Undefined";
}

// The metadata of a host raster as GTiff writes it (WriteMetadata): the TIFF tags of the dataset items
// GTiff knows and the XMP packet, and GDAL_METADATA: the other dataset items, then for each band its
// items, its OFFSET and SCALE (role "offset", "scale"; %.17g, unless 0 and 1), its UNITTYPE, its
// DESCRIPTION and the colour interpretation the photometric does not give (role "colorinterp"), so
// GDAL reads every band back as the host gave it
struct HostTiffMetadata {
    std::vector<writer::RawTag> tags;
    std::string gdalMetadata;  // "" when there is none
};

// The colour interpretations GTiff writes for the bands of a host raster: the host's, but the second band of
// a palette, which CreateCopy writes as alpha
std::vector<std::string> HostInterps(const HostRaster& r) {
    std::vector<std::string> interps = r.colorInterp;
    if (!r.colorTable.empty() && interps.size() == 2) interps[1] = "Alpha";
    return interps;
}

HostTiffMetadata HostMetadata(const Plan& p, const HostRaster& r) {
    HostTiffMetadata out;
    std::string items = GtiffMetadataItems(r.metadata, out.tags);
    if (!r.xmp.empty()) {
        // libtiff's TIFFTAG_XMLPACKET: bytes, without a terminating NUL
        writer::RawTag xmp{700, 1, r.xmp.size(), std::vector<uint8_t>(r.xmp.begin(), r.xmp.end())};
        out.tags.push_back(std::move(xmp));
    }
    char number[64];
    const std::vector<std::string> interps = HostInterps(r);
    for (size_t b = 0; b < interps.size(); ++b) {
        const int sample = static_cast<int>(b);
        if (b < r.bandMetadata.size())
            for (const auto& [name, value] : r.bandMetadata[b]) items += GdalMetadataItem(name, value, sample);
        const double offset = b < r.offsets.size() ? r.offsets[b] : 0.0;
        const double scale = b < r.scales.size() ? r.scales[b] : 1.0;
        if (offset != 0.0 || scale != 1.0) {
            std::snprintf(number, sizeof(number), "%.17g", offset);
            items += GdalMetadataItem("OFFSET", number, sample, "offset");
            std::snprintf(number, sizeof(number), "%.17g", scale);
            items += GdalMetadataItem("SCALE", number, sample, "scale");
        }
        if (b < r.units.size() && !r.units[b].empty()) items += GdalMetadataItem("UNITTYPE", r.units[b], sample, "unittype");
        if (b < r.descriptions.size() && !r.descriptions[b].empty())
            items += GdalMetadataItem("DESCRIPTION", r.descriptions[b], sample, "description");
        if (interps[b] != ImpliedColorInterp(p, b))
            items += GdalMetadataItem("COLORINTERP", interps[b], sample, "colorinterp");
    }
    out.gdalMetadata = GdalMetadataDocument(items);
    return out;
}

class HostProducer final : public TileProducer {
public:
    explicit HostProducer(const HostRaster& raster) : raster_(raster) {}

    void Produce(uint32_t col, Strip& s) override {
        const uint32_t x0 = col * raster_.blockSize;
        const uint32_t vw = std::min(raster_.blockSize, s.width - x0);
        // The host fills one window at a time. The fill runs isolated: a wait inside it (a read of
        // the host that waits for a block another thread decodes) helps only with the tasks the fill
        // spawned, never with a queued strip of this write or of another one, whose Produce would
        // wait for this mutex (held by this very thread) or for that of a thread whose own fill
        // waits for this one
        std::lock_guard<std::mutex> lock(mutex_);
        const exec::IsolationScope isolated(this);
        if (!raster_.mask) {
            raster_.fill(x0, s.y0, vw, s.rows, s.Pixel(x0, 0), s.Stride());
        } else {
            // The bands and the mask of each pixel, split into the strip's pixels and its mask
            const size_t pb = s.pixelBytes;
            window_.resize(static_cast<size_t>(vw) * s.rows * (pb + 1));
            raster_.fill(x0, s.y0, vw, s.rows, window_.data(), static_cast<size_t>(vw) * (pb + 1));
            for (uint32_t y = 0; y < s.rows; ++y) {
                const uint8_t* in = window_.data() + static_cast<size_t>(y) * vw * (pb + 1);
                uint8_t* px = s.Pixel(x0, y);
                uint8_t* mk = s.MaskAt(x0, y);
                for (uint32_t x = 0; x < vw; ++x, in += pb + 1) {
                    std::memcpy(px + static_cast<size_t>(x) * pb, in, pb);
                    mk[x] = in[pb];
                }
            }
        }
        filled_.fetch_add(1, std::memory_order_relaxed);
    }
    uint64_t BlocksDecoded() const override { return filled_.load(); }

private:
    const HostRaster& raster_;
    std::mutex mutex_;
    std::vector<uint8_t> window_;
    std::atomic<uint64_t> filled_{0};
};

Expected<Plan> HostPlan(const HostRaster& r) {
    const int bands = static_cast<int>(r.colorInterp.size());
    if (r.width == 0 || r.height == 0 || bands == 0)
        return Status(StatusCode::kInvalidArgument, "A raster needs a size and bands");
    if (r.blockSize < 16 || r.blockSize % 16 != 0)
        return Status(StatusCode::kInvalidArgument, "The block size must be a multiple of 16");
    if (r.codec == Codec::kJpeg) return Status(StatusCode::kInvalidArgument, "A host raster is written losslessly");
    if (!r.fill) return Status(StatusCode::kInvalidArgument, "A host raster needs a fill function");
    const bool floating = IsFloatType(r.type);
    if (tiff::SampleTypeSize(r.type) == 0) return Status(StatusCode::kInvalidArgument, "Unsupported sample type");
    if (r.type != tiff::SampleType::kU8 && !r.overviewFactors.empty())
        return Status(StatusCode::kInvalidArgument, "Overviews are written for 8-bit bands only");
    if (r.predictor < 1 || r.predictor > 3 || (r.predictor == 3 && !floating))
        return Status(StatusCode::kInvalidArgument, "Predictor 3 is for floating-point samples");
    const auto perBand = [bands](size_t n) { return n == 0 || n == static_cast<size_t>(bands); };
    if (!perBand(r.descriptions.size()) || !perBand(r.bandMetadata.size()) || !perBand(r.scales.size()) ||
        !perBand(r.offsets.size()) || !perBand(r.units.size()))
        return Status(StatusCode::kInvalidArgument,
                      "The descriptions, band metadata, scales, offsets and units name every band or none");
    Plan p;
    p.ownGrid = true;
    p.width = r.width;
    p.height = r.height;
    p.blockSize = r.blockSize;
    p.geoTransform = r.geoTransform;
    uint32_t previous = 1;
    for (const uint32_t f : r.overviewFactors) {
        if (f <= previous) return Status(StatusCode::kInvalidArgument, "The overview factors must grow from 2");
        previous = f;
        // GDALBuildOverviews of a GTiff: DIV_ROUND_UP of the full size
        p.overviews.emplace_back((r.width + f - 1) / f, (r.height + f - 1) / f);
    }
    p.bands = bands;
    p.type = r.type;
    const std::vector<std::string> interps = HostInterps(r);
    SetPhotometric(p, interps);
    const auto alpha = std::find(interps.begin(), interps.end(), "Alpha");
    if (r.nodata) {
        p.nodata = *r.nodata;
        p.nodataText = GdalNoDataText(*r.nodata);
    }
    const bool byteNoData = r.nodata && *r.nodata >= 0 && *r.nodata <= 255 && *r.nodata == std::floor(*r.nodata);
    if (alpha != interps.end()) p.alphaBand = static_cast<int>(alpha - interps.begin());
    if (r.mask) {
        // The mask decides which pixels the overviews average (a nodata value is still replaced where an
        // average computes it), as GTiff keeps both; an alpha band is averaged with itself as its mask
        p.transparency = Transparency::kMask;
    } else if (byteNoData) {
        p.transparency = Transparency::kNoData;
    } else if (alpha != interps.end()) {
        p.transparency = Transparency::kAlpha;
        p.alphaIsGdalMask = AlphaMaskRule(p.bands, p.alphaBand, p.type);
    }
    if (!r.colorTable.empty()) {
        // GTiff's colour table: band 1 of 1 or 2 samples (the second one alpha), 8 or 16 bits; the
        // ColorMap holds no alpha
        if (bands > 2 || tiff::SampleTypeSize(r.type) > 2 || IsFloatType(r.type))
            return Status(StatusCode::kInvalidArgument, "A colour table is for 1 or 2 bands of 8 or 16-bit integers");
        std::vector<std::array<uint8_t, 3>> rgb;
        for (const auto& c : r.colorTable) rgb.push_back({c[0], c[1], c[2]});
        SetPalette(p, rgb);
        if (!r.overviewFactors.empty()) {
            // GDALBuildOverviews AVERAGE averages a palette band in colour unless its colour table, as
            // GTiff reads it back from the file (the ColorMap padded to 256 entries, opaque but the
            // entry of the nodata value), is the identity (GTiffDataset::IBuildOverviews,
            // GDALRegenerateOverviewsEx)
            tiff::IfdInfo written;
            written.bitsPerSample = 8;
            written.colorMap = p.colorMap;
            written.noData = r.nodata;
            std::vector<pyramid::ColorEntry> table = tiff::GdalColorTable(written).value();
            if (!pyramid::IsIdentityTable(table)) {
                // GTiff then regenerates band by band (GDALRegenerateOverviewsEx): band 1 cascades from level
                // to level only when its mask is its nodata value or all valid; with an internal mask or an
                // alpha band (GMF_PER_DATASET) every level is computed from the full resolution. A second band
                // (alpha) cascades on its own, with itself as its mask.
                p.averagePalette = pyramid::AveragePalette(std::move(table), r.nodata);
                p.paletteFromFullResolution = r.mask || (!r.nodata && alpha != interps.end());
            }
        }
    }
    p.codec = r.codec;
    p.predictor = r.predictor;
    p.level = r.level;
    p.resampling = OverviewResampling::kAverage;
    p.keepMaskedTiles = true;
    return p;
}

// ---------------------------------------------------------------------------------------------
// The pipeline

// GTIFFGetOverviewBlockSize: the overviews of a GTiff are tiled as its band 1 when its blocks are
// square, a power of 2 from 64 to 4096; else in blocks of 128
uint32_t GtiffOverviewBlockSize(uint32_t blockSize) {
    const bool kept = blockSize >= 64 && blockSize <= 4096 && (blockSize & (blockSize - 1)) == 0;
    return kept ? blockSize : 128;
}

class Pipeline {
public:
    Pipeline(const Plan& plan, TileProducer& producer, writer::CogWriter& w, const BuildOptions& o)
        : plan_(plan),
          producer_(producer),
          writer_(w),
          options_(o),
          alphaPixelType_(tiler::PixelTypeOf(plan.type).value_or(tiler::PixelType::kU8)) {
        const uint32_t B = plan.blockSize;
        levels_.push_back(MakeLevel(plan.width, plan.height, B));
        for (const auto& [w2, h2] : plan.overviews)
            levels_.push_back(MakeLevel(w2, h2, B));
        if (plan.resampling == OverviewResampling::kAverage) {
            // GDALRegenerateOverviewsEx reads each level in chunks of rows, from the block size of the level
            // (the full resolution's, then the overviews' GTiff writes): a palette band's, and a mask's or the
            // alpha band's beside a palette (which GDAL may read by blocks instead)
            for (size_t k = 0; k + 1 < levels_.size(); ++k) {
                Level& P = levels_[k];
                const Level& C = levels_[k + 1];
                const int block = static_cast<int>(k == 0 ? B : GtiffOverviewBlockSize(B));
                const int pw = static_cast<int>(P.width), ph = static_cast<int>(P.height);
                const int cw = static_cast<int>(C.width), ch = static_cast<int>(C.height);
                if (plan.averagePalette) P.averageChunkRows = pyramid::RegenerateChunkRows(pw, ph, cw, ch, block);
                if (OwnMaskChannels()) P.maskChunkRows = pyramid::RegenerateChunkRowsOrBlocks(pw, ph, cw, ch, block, block);
            }
            if (plan.paletteFromFullResolution && levels_.size() > 1) {
                // Every level at once, in the chunks of the largest factor
                int factor = 1;
                for (size_t k = 1; k < levels_.size(); ++k)
                    factor = std::max(factor, pyramid::OverviewFactor(static_cast<int>(plan.width), static_cast<int>(plan.height),
                                                                      static_cast<int>(levels_[k].width),
                                                                      static_cast<int>(levels_[k].height)));
                fullResolutionChunkRows_ =
                    pyramid::RegenerateChunkRowsOfFactor(static_cast<int>(plan.width), factor, static_cast<int>(B));
            }
        }
        if (options_.statistics) {
            // The output's alpha band (of any type) hides the pixels of the other bands that are not fully
            // opaque, else its internal mask (stats::MaskOfBand)
            std::vector<StatsAccumulator::MaskKind> masks(static_cast<size_t>(plan.bands), StatsAccumulator::MaskKind::kNone);
            const bool hasAlpha = plan.transparency == Transparency::kAlpha && plan.alphaBand >= 0;
            for (int b = 0; b < plan.bands; ++b)
                masks[static_cast<size_t>(b)] = stats::MaskOfBand(b == plan.alphaBand, hasAlpha, plan.MaskOut());
            const int alpha = hasAlpha ? plan.alphaBand : -1;
            if (plan.complex) {
                // GDAL's statistics of a complex band are those of its magnitude (sqrt(re^2 + im^2)):
                // the strips' magnitudes, one Float64 band per complex band
                masks.resize(static_cast<size_t>(plan.bands / 2));
                stats_ = std::make_unique<StatsAccumulator>(plan.bands / 2, tiff::SampleType::kF64, std::move(masks), -1,
                                                            std::nullopt);
            } else {
                stats_ = std::make_unique<StatsAccumulator>(plan.bands, plan.type, std::move(masks), alpha, plan.nodata);
            }
        }
        jpegStats_ = options_.statistics && plan.codec == Codec::kJpeg;
        // Fill value of a sparse block: what a reader gets for it.
        fill_.resize(plan.PixelBytes());
        tiff::FillSamples({fill_.data(), fill_.size()}, plan.type, plan.nodata);
    }

    Status Run() {
        try {
            RunImpl();
        } catch (const std::exception& e) {
            return Status(StatusCode::kInternal, e.what());
        }
        return Status::Ok();
    }

    uint64_t PeakStripBytes() const noexcept { return peakBytes_; }
    /// Run() stopped at a graded transparency (TileProducer::SawGradedTransparency) that the plan's
    /// 1-bit mask would flatten: the output is incomplete, to be built again with Plan::gradedMask.
    bool StoppedForGradedMask() const noexcept { return stoppedForGradedMask_; }

private:
    struct Level {
        uint32_t width = 0, height = 0, blocksDown = 0, blocksAcross = 0;
        // The rows of this level the next level still reads: the latest strip and a tail of
        // the rows before it (a few rows: the taps' reach).
        std::shared_ptr<Strip> cur;
        std::vector<uint8_t> tail, tailMask;
        uint32_t tailY0 = 0, tailRows = 0;
        // The strip of the next level being filled, and its next pixel row to compute.
        std::shared_ptr<Strip> child;
        uint32_t childNextY = 0;
        // The rows of the chunks the next level's palette average reads this one in (0: one chunk), and
        // its mask's and alpha band's (0: by blocks, without chunks)
        int averageChunkRows = 0;
        int maskChunkRows = 0;
        // The cascade from this level stopped at a row whose palette (from the full resolution) is not
        // computed yet
        bool waitsForPalette = false;
        // paletteFromFullResolution: the rows [paletteY0, paletteNextY) of this level's palette band
        // computed from the full resolution and not yet in its strips
        std::vector<uint8_t> palette;
        uint32_t paletteY0 = 0, paletteNextY = 0;
    };

    // The source rows of the rows [d0, d1) of a level of AVERAGE, for each way it computes them: its bands
    // (GDALRegenerateOverviewsMultiBand's windows), its palette band (in chunks) and its mask and the alpha
    // band beside a palette (in chunks or blocks)
    struct AverageRows {
        std::optional<pyramid::AverageTaps> bands, palette, own;
        int SrcBegin() const {
            int b = std::numeric_limits<int>::max();
            for (const auto* t : {&bands, &palette, &own})
                if (*t) b = std::min(b, (*t)->SrcBegin());
            return b;
        }
        int SrcEnd() const {
            int e = std::numeric_limits<int>::min();
            for (const auto* t : {&bands, &palette, &own})
                if (*t) e = std::max(e, (*t)->SrcEnd());
            return e;
        }
    };

    // Channels regenerated on their own with themselves as their mask: the internal mask, and the alpha band
    // beside a palette band
    bool OwnMaskChannels() const noexcept {
        return plan_.MaskOut() || (plan_.averagePalette && plan_.bands == 2);
    }

    AverageRows AverageRowsOf(const Level& P, const Level& C, int d0, int d1) const {
        AverageRows r;
        const int src = static_cast<int>(P.height), dst = static_cast<int>(C.height);
        if (!plan_.averagePalette)
            r.bands = pyramid::AverageAxis(src, dst, d0, d1);
        else if (!plan_.paletteFromFullResolution)
            r.palette = pyramid::AverageAxis(src, dst, d0, d1, P.averageChunkRows);
        if (OwnMaskChannels()) r.own = pyramid::AverageAxis(src, dst, d0, d1, P.maskChunkRows);
        return r;
    }

    // A row of level 0 in flight: its compression tasks, and the strip of decoded pixels for
    // the statistics (JPEG: the decoded tiles; otherwise the strip itself).
    struct RowJob {
        uint32_t row = 0;
        std::shared_ptr<Strip> strip;
        std::shared_ptr<Strip> decoded;
        std::unique_ptr<exec::TaskGroup> group;
    };

    // A strip whose memory is counted while it lives (the peak is reported).
    std::shared_ptr<Strip> Track(std::unique_ptr<Strip> s) {
        const int64_t bytes = static_cast<int64_t>(s->Bytes());
        Account(bytes);
        return std::shared_ptr<Strip>(s.release(), [this, bytes](Strip* p) {
            Account(-bytes);
            delete p;
        });
    }

    std::shared_ptr<Strip> NewStrip(uint32_t level, uint32_t row) {
        const Level& L = levels_[level];
        auto s = std::make_unique<Strip>();
        s->level = level;
        s->row = row;
        s->y0 = row * plan_.blockSize;
        s->rows = std::min(plan_.blockSize, L.height - s->y0);
        s->width = L.width;
        s->pixelBytes = plan_.PixelBytes();
        s->pixels = LargeBytes(static_cast<size_t>(s->rows) * s->width * s->pixelBytes);
        if (plan_.StripMask()) s->mask = LargeBytes(static_cast<size_t>(s->rows) * s->width);
        return Track(std::move(s));
    }

    void Account(int64_t delta) {
        const uint64_t now = live_.fetch_add(static_cast<uint64_t>(delta)) + static_cast<uint64_t>(delta);
        uint64_t peak = peakBytes_.load();
        while (now > peak && !peakBytes_.compare_exchange_weak(peak, now)) {
        }
    }

    // The alpha band as the strip's mask (kAlpha): GDAL's mask band of an alpha band under its alpha
    // mask rule (8-bit as is, 16-bit / 257), else the alpha a tile draws (tiler::SampleToByte: rounded
    // and clamped, so a Float32 alpha of 0 .. 255 is its byte and a negative or NaN one is transparent).
    void AlphaToMask(Strip& s, uint32_t x0, uint32_t x1) const {
        const size_t ss = plan_.SampleSize();
        for (uint32_t y = 0; y < s.rows; ++y) {
            for (uint32_t x = x0; x < x1; ++x) {
                const uint8_t* a = s.Pixel(x, y) + static_cast<size_t>(plan_.alphaBand) * ss;
                uint8_t m;
                if (!plan_.alphaIsGdalMask) {
                    m = tiler::SampleToByte(alphaPixelType_, a);
                } else if (ss == 1) {
                    m = *a;
                } else {
                    uint16_t v;
                    std::memcpy(&v, a, 2);
                    m = static_cast<uint8_t>(v / 257);
                }
                *s.MaskAt(x, y) = m;
            }
        }
    }

    // Copies tile (col) of the strip into a full block (zero padded) and reports whether every
    // valid pixel equals the sparse fill.
    bool CopyTile(const Strip& s, uint32_t col, uint8_t* block, uint8_t* mask, bool& maskAllZero) const {
        const uint32_t B = plan_.blockSize;
        const uint32_t x0 = col * B;
        const uint32_t vw = std::min(B, s.width - x0);
        const size_t pb = s.pixelBytes;
        std::memset(block, 0, static_cast<size_t>(B) * B * pb);
        bool allFill = true;
        for (uint32_t y = 0; y < s.rows; ++y) {
            const uint8_t* src = s.Pixel(x0, y);
            uint8_t* dst = block + static_cast<size_t>(y) * B * pb;
            std::memcpy(dst, src, static_cast<size_t>(vw) * pb);
            if (allFill) {
                for (uint32_t x = 0; x < vw && allFill; ++x)
                    allFill = std::memcmp(src + static_cast<size_t>(x) * pb, fill_.data(), pb) == 0;
            }
        }
        maskAllZero = false;
        if (mask != nullptr) {
            std::memset(mask, 0, static_cast<size_t>(B) * B);
            maskAllZero = true;
            for (uint32_t y = 0; y < s.rows; ++y) {
                const uint8_t* m = s.MaskAt(x0, y);
                std::memcpy(mask + static_cast<size_t>(y) * B, m, vw);
                for (uint32_t x = 0; x < vw && maskAllZero; ++x) maskAllZero = m[x] == 0;
            }
        }
        return allFill;
    }

    // Encodes block `col` of a strip and hands it to the writer; for JPEG statistics, decodes
    // the encoded tile into `decoded`.
    void CompressTile(const Strip& s, uint32_t col, Strip* decoded) {
        const uint32_t B = plan_.blockSize;
        thread_local std::vector<uint8_t> block, mask;
        block.resize(static_cast<size_t>(B) * B * s.pixelBytes);
        const bool maskOut = plan_.MaskOut();
        if (maskOut) mask.resize(static_cast<size_t>(B) * B);
        bool maskAllZero = false;
        const bool allFill = CopyTile(s, col, block.data(), maskOut ? mask.data() : nullptr, maskAllZero);
        const uint32_t x0 = col * B;
        const uint32_t vw = std::min(B, s.width - x0);
        ByteBuffer image, maskBytes;
        const bool sparse = maskOut ? maskAllZero && !plan_.keepMaskedTiles : allFill;
        if (!sparse) {
            encode::BlockFormat f;
            f.width = f.height = B;
            f.samples = static_cast<uint32_t>(plan_.bands);
            f.components = plan_.complex ? 2 : 1;
            f.type = plan_.type;
            f.codec = plan_.codec;
            f.predictor = plan_.predictor;
            f.level = plan_.level;
            f.jpegQuality = plan_.jpegQuality;
            if (plan_.codec == Codec::kJpeg) encode::SpreadJpegEdges(block.data(), B, B, f.samples, vw, s.rows);
            encode::EncodeBlock(f, block.data(), image);
            if (maskOut) encode::EncodeMaskBlock(mask.data(), B, B, maskBytes, plan_.MaskBits());
        }
        if (decoded != nullptr) {
            // The pixels a reader decodes from this tile (sparse: zeros, masked out anyway).
            if (sparse) {
                for (uint32_t y = 0; y < s.rows; ++y) std::memset(decoded->Pixel(x0, y), 0, static_cast<size_t>(vw) * s.pixelBytes);
            } else {
                thread_local std::vector<uint8_t> rgb;
                rgb.resize(static_cast<size_t>(B) * B * 3);
                codecs::JpegDecodeOptions jo;
                jo.tables = jpegTables_;
                jo.ycbcrToRgb = true;
                const Status st = codecs::DecodeJpeg({image.data(), image.size()}, jo, 3, 0, 0, B, B, rgb.data(),
                                                     static_cast<size_t>(B) * 3);
                if (!st.ok()) throw std::runtime_error("JPEG decode of a written tile: " + std::string(st.message()));
                for (uint32_t y = 0; y < s.rows; ++y)
                    std::memcpy(decoded->Pixel(x0, y), rgb.data() + static_cast<size_t>(y) * B * 3, static_cast<size_t>(vw) * 3);
            }
        }
        Status st = writer_.Put(s.level, col, s.row, false, std::move(image));
        if (st.ok() && maskOut) st = writer_.Put(s.level, col, s.row, true, std::move(maskBytes));
        if (!st.ok()) throw std::runtime_error(std::string(st.message()));
    }

    void SpawnCompression(exec::TaskGroup& g, const std::shared_ptr<Strip>& s, const std::shared_ptr<Strip>& decoded) {
        const uint32_t across = levels_[s->level].blocksAcross;
        for (uint32_t c = 0; c < across; ++c) {
            g.Spawn([this, s, decoded, c] { CompressTile(*s, c, decoded.get()); });
        }
    }

    static Level MakeLevel(uint32_t w, uint32_t h, uint32_t B) {
        Level l;
        l.width = w;
        l.height = h;
        l.blocksDown = (h + B - 1) / B;
        l.blocksAcross = (w + B - 1) / B;
        return l;
    }

    // GDALResampleChunk_Near: destination pixel d takes source pixel int(0.5 + d * src / dst)
    static int NearestSource(uint32_t srcSize, uint32_t dstSize, int d) {
        return static_cast<int>(0.5 + d * (static_cast<double>(srcSize) / dstSize));
    }

    // Source rows [first, end) destination rows [d0, d1) of level k + 1 read from level k (the cubic
    // taps, the average's windows, or the nearest row).
    std::pair<int, int> TapRange(const Level& P, const Level& C, int d0, int d1) const {
        const uint32_t srcSize = P.height, dstSize = C.height;
        if (plan_.resampling == OverviewResampling::kNearest)
            return {NearestSource(srcSize, dstSize, d0), NearestSource(srcSize, dstSize, d1 - 1) + 1};
        if (plan_.resampling == OverviewResampling::kAverage) {
            const AverageRows r = AverageRowsOf(P, C, d0, d1);
            // A level whose every channel comes from elsewhere (the full resolution) reads no row of this one
            if (!r.bands && !r.palette && !r.own) return {d0, d0};
            return {r.SrcBegin(), r.SrcEnd()};
        }
        const pyramid::Taps t = pyramid::CubicTaps(static_cast<int>(srcSize), static_cast<int>(dstSize), d0, d1);
        return {t.SrcBegin(), t.SrcEnd()};
    }

    // Level k got a new strip (or, resumed, the palette rows of level k + 1 it waited for): computes every row
    // of level k + 1 whose taps are now available, emits the strips of level k + 1 it completes (recursively),
    // keeps the tail rows the next ones read.
    void Cascade(uint32_t k, exec::TaskGroup& g) {
        Level& P = levels_[k];
        Level& C = levels_[k + 1];
        const uint32_t B = plan_.blockSize;
        const int availEnd = static_cast<int>(P.cur ? P.cur->y0 + P.cur->rows : P.tailY0 + P.tailRows);
        // Last child row computable: its taps end within the rows received, and its palette (from the full
        // resolution) is computed.
        const uint32_t limit = plan_.paletteFromFullResolution ? C.paletteNextY : C.height;
        uint32_t yEnd = P.childNextY;
        while (yEnd < limit) {
            const auto [b0, e0] = TapRange(P, C, static_cast<int>(yEnd), static_cast<int>(yEnd) + 1);
            (void)b0;
            if (e0 > availEnd) break;
            ++yEnd;
        }
        P.waitsForPalette = yEnd == limit && limit < C.height;
        while (P.childNextY < yEnd) {
            const uint32_t childRow = P.childNextY / B;
            if (!P.child) {
                P.child = NewStrip(k + 1, childRow);
            }
            Strip& child = *P.child;
            const uint32_t chunkEnd = std::min(yEnd, child.y0 + child.rows);
            const int d0 = static_cast<int>(P.childNextY), d1 = static_cast<int>(chunkEnd);
            if (plan_.resampling == OverviewResampling::kNearest) {
                exec::ParallelFor(0, C.blocksAcross, 1,
                                  [&](size_t c) { NearestTile(P, child, static_cast<uint32_t>(c), d0, d1); });
            } else if (plan_.resampling == OverviewResampling::kAverage) {
                const AverageRows rows = AverageRowsOf(P, C, d0, d1);
                exec::ParallelFor(0, C.blocksAcross, 1,
                                  [&](size_t c) { AverageTile(P, child, static_cast<uint32_t>(c), rows, d0, d1); });
                if (plan_.paletteFromFullResolution) TakePaletteRows(C, child, d0, d1);
            } else {
                const pyramid::Taps rowTaps =
                    pyramid::CubicTaps(static_cast<int>(P.height), static_cast<int>(C.height), d0, d1);
                exec::ParallelFor(0, C.blocksAcross, 1,
                                  [&](size_t c) { DownsampleTile(P, child, static_cast<uint32_t>(c), rowTaps, d0, d1); });
            }
            P.childNextY = chunkEnd;
            if (chunkEnd == child.y0 + child.rows) {
                if (plan_.transparency == Transparency::kAlpha) AlphaToMask(child, 0, child.width);
                std::shared_ptr<Strip> done = std::move(P.child);
                P.child.reset();
                AddStrip(k + 1, done, g);
            }
        }
        // Keep the rows the next child rows read, and (the full resolution) the rows the palette rows of every
        // level still to compute read.
        std::optional<int> keepFrom;
        if (P.childNextY < C.height)
            keepFrom = TapRange(P, C, static_cast<int>(P.childNextY), static_cast<int>(P.childNextY) + 1).first;
        if (k == 0 && plan_.paletteFromFullResolution)
            if (const std::optional<int> palette = FullResolutionRowsNeeded())
                keepFrom = std::min(keepFrom.value_or(*palette), *palette);
        KeepTail(P, keepFrom, availEnd);
        P.cur.reset();
    }

    // Keeps rows [from, availEnd) of level P as its tail (none without `from`).
    void KeepTail(Level& P, std::optional<int> from, int availEnd) {
        const size_t rowBytes = static_cast<size_t>(P.width) * plan_.PixelBytes();
        const bool hasMask = plan_.StripMask();
        if (!from) {
            Account(-static_cast<int64_t>(P.tail.size() + P.tailMask.size()));
            P.tail.clear();
            P.tailMask.clear();
            P.tailRows = 0;
            return;
        }
        const uint32_t first = static_cast<uint32_t>(std::max(*from, 0));
        const uint32_t n = static_cast<uint32_t>(availEnd) > first ? static_cast<uint32_t>(availEnd) - first : 0;
        std::vector<uint8_t> tail(static_cast<size_t>(n) * rowBytes), tailMask;
        if (hasMask) tailMask.resize(static_cast<size_t>(n) * P.width);
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t y = first + i;
            std::memcpy(tail.data() + static_cast<size_t>(i) * rowBytes, RowOf(P, y), rowBytes);
            if (hasMask) std::memcpy(tailMask.data() + static_cast<size_t>(i) * P.width, MaskRowOf(P, y), P.width);
        }
        Account(static_cast<int64_t>(tail.size() + tailMask.size()) - static_cast<int64_t>(P.tail.size() + P.tailMask.size()));
        P.tail = std::move(tail);
        P.tailMask = std::move(tailMask);
        P.tailY0 = first;
        P.tailRows = n;
    }

    // ---- The palette band of every level from the full resolution (paletteFromFullResolution)

    // The source rows of the rows [d0, d1) of level C's palette band at full resolution
    pyramid::AverageTaps FullResolutionRows(const Level& C, int d0, int d1) const {
        return pyramid::AverageAxis(static_cast<int>(plan_.height), static_cast<int>(C.height), d0, d1,
                                    fullResolutionChunkRows_);
    }

    // The first row of the full resolution a palette row still to compute reads, if any
    std::optional<int> FullResolutionRowsNeeded() const {
        std::optional<int> first;
        for (size_t j = 1; j < levels_.size(); ++j) {
            const Level& C = levels_[j];
            if (C.paletteNextY >= C.height) continue;
            const int b = FullResolutionRows(C, static_cast<int>(C.paletteNextY), static_cast<int>(C.paletteNextY) + 1).SrcBegin();
            first = std::min(first.value_or(b), b);
        }
        return first;
    }

    // The full resolution got rows: computes the palette rows of every level they complete, as
    // GDALRegenerateOverviewsEx computes them from its chunks, into the level's palette rows.
    void PaletteFromFullResolution() {
        const Level& L0 = levels_[0];
        const int availEnd = static_cast<int>(L0.cur->y0 + L0.cur->rows);
        for (size_t j = 1; j < levels_.size(); ++j) {
            Level& C = levels_[j];
            const int d0 = static_cast<int>(C.paletteNextY);
            int d1 = d0;
            while (d1 < static_cast<int>(C.height) && FullResolutionRows(C, d1, d1 + 1).SrcEnd() <= availEnd) ++d1;
            if (d1 == d0) continue;
            const pyramid::AverageTaps rowTaps = FullResolutionRows(C, d0, d1);
            const size_t before = C.palette.size();
            C.palette.resize(before + static_cast<size_t>(d1 - d0) * C.width);
            Account(static_cast<int64_t>(C.palette.size() - before));
            uint8_t* rows = C.palette.data() + before;
            const uint32_t B = plan_.blockSize;
            exec::ParallelFor(0, C.blocksAcross, 1, [&](size_t c) {
                const int x0 = static_cast<int>(c * B), x1 = static_cast<int>(std::min<size_t>((c + 1) * B, C.width));
                const pyramid::AverageTaps colTaps =
                    pyramid::AverageAxis(static_cast<int>(plan_.width), static_cast<int>(C.width), x0, x1);
                thread_local std::vector<uint8_t> plane;
                BandWindow(L0, 0, colTaps.SrcBegin(), colTaps.SrcEnd(), rowTaps.SrcBegin(), rowTaps.SrcEnd(), plane);
                pyramid::PaletteAverage(*plan_.averagePalette, plane.data(),
                                        static_cast<size_t>(colTaps.SrcEnd() - colTaps.SrcBegin()), colTaps.SrcBegin(),
                                        rowTaps.SrcBegin(), colTaps, rowTaps, x1 - x0, d1 - d0, rows + x0, C.width);
            });
            C.paletteNextY = static_cast<uint32_t>(d1);
        }
    }

    // Rows [d0, d1) of level C's palette band into its strip `child`, then dropped from its palette rows
    void TakePaletteRows(Level& C, Strip& child, int d0, int d1) {
        const size_t pb = plan_.PixelBytes();
        for (int y = d0; y < d1; ++y) {
            const uint8_t* src = C.palette.data() + static_cast<size_t>(y - static_cast<int>(C.paletteY0)) * C.width;
            uint8_t* dst = child.Pixel(0, static_cast<uint32_t>(y) - child.y0);
            for (uint32_t x = 0; x < C.width; ++x) dst[static_cast<size_t>(x) * pb] = src[x];
        }
        const size_t taken = static_cast<size_t>(d1 - static_cast<int>(C.paletteY0)) * C.width;
        C.palette.erase(C.palette.begin(), C.palette.begin() + static_cast<std::ptrdiff_t>(taken));
        Account(-static_cast<int64_t>(taken));
        C.paletteY0 = static_cast<uint32_t>(d1);
    }

    // Cascades that waited for palette rows now computed go on, from the level nearest the full resolution
    void ResumeCascades(exec::TaskGroup& g) {
        for (size_t k = 1; k + 1 < levels_.size(); ++k)
            if (levels_[k].waitsForPalette) Cascade(static_cast<uint32_t>(k), g);
    }

    // Row y of level k from its window (tail rows, then the current strip).
    const uint8_t* RowOf(const Level& P, uint32_t y) const {
        if (P.cur && y >= P.cur->y0) return P.cur->Pixel(0, y - P.cur->y0);
        return P.tail.data() + static_cast<size_t>(y - P.tailY0) * P.width * plan_.PixelBytes();
    }
    const uint8_t* MaskRowOf(const Level& P, uint32_t y) const {
        if (P.cur && y >= P.cur->y0) return P.cur->MaskAt(0, y - P.cur->y0);
        return P.tailMask.data() + static_cast<size_t>(y - P.tailY0) * P.width;
    }

    void AddStrip(uint32_t k, const std::shared_ptr<Strip>& s, exec::TaskGroup& g) {
        if (k > 0) SpawnCompression(g, s, nullptr);
        if (k + 1 >= levels_.size()) return;
        Level& L = levels_[k];
        L.cur = s;
        if (k == 0 && plan_.paletteFromFullResolution) {
            PaletteFromFullResolution();
            ResumeCascades(g);
        }
        Cascade(k, g);
    }

    // Rows [d0, d1) of tile `col` of level k + 1 by nearest neighbour: every band and the mask
    // copied from the source pixel GDAL picks (GDALResampleChunk_Near, the mask as its own band).
    void NearestTile(const Level& P, Strip& child, uint32_t col, int d0, int d1) {
        const uint32_t B = plan_.blockSize;
        const uint32_t x0 = col * B, x1 = std::min((col + 1) * B, child.width);
        const size_t pb = plan_.PixelBytes();
        const bool hasMask = plan_.StripMask();
        for (int y = d0; y < d1; ++y) {
            const uint32_t sy = static_cast<uint32_t>(NearestSource(P.height, levels_[child.level].height, y));
            const uint8_t* src = RowOf(P, sy);
            const uint8_t* srcMask = hasMask ? MaskRowOf(P, sy) : nullptr;
            uint8_t* dst = child.Pixel(0, static_cast<uint32_t>(y) - child.y0);
            uint8_t* dstMask = hasMask ? child.MaskAt(0, static_cast<uint32_t>(y) - child.y0) : nullptr;
            for (uint32_t x = x0; x < x1; ++x) {
                const size_t sx = static_cast<size_t>(NearestSource(P.width, child.width, static_cast<int>(x)));
                std::memcpy(dst + x * pb, src + sx * pb, pb);
                if (hasMask) dstMask[x] = srcMask[sx];
            }
        }
    }

    // The window [cb, ce) x [rb, re) of level k (its pixels, and its mask when the strips have one)
    void CopyWindow(const Level& P, int cb, int ce, int rb, int re, std::vector<uint8_t>& win,
                    std::vector<uint8_t>& wmask) const {
        const size_t sww = static_cast<size_t>(ce - cb), swh = static_cast<size_t>(re - rb);
        const size_t pb = plan_.PixelBytes();
        const bool hasMask = plan_.StripMask();
        win.resize(sww * swh * pb);
        if (hasMask) wmask.resize(sww * swh);
        for (int y = rb; y < re; ++y) {
            std::memcpy(win.data() + static_cast<size_t>(y - rb) * sww * pb,
                        RowOf(P, static_cast<uint32_t>(y)) + static_cast<size_t>(cb) * pb, sww * pb);
            if (hasMask)
                std::memcpy(wmask.data() + static_cast<size_t>(y - rb) * sww, MaskRowOf(P, static_cast<uint32_t>(y)) + cb,
                            sww);
        }
    }

    // The samples of band `band` (8-bit) in the window [cb, ce) x [rb, re) of level k, one after the other
    void BandWindow(const Level& P, int band, int cb, int ce, int rb, int re, std::vector<uint8_t>& plane) const {
        const size_t pb = plan_.PixelBytes();
        const size_t sww = static_cast<size_t>(ce - cb);
        plane.resize(sww * static_cast<size_t>(re - rb));
        for (int y = rb; y < re; ++y) {
            const uint8_t* row = RowOf(P, static_cast<uint32_t>(y)) + static_cast<size_t>(cb) * pb + static_cast<size_t>(band);
            uint8_t* out = plane.data() + static_cast<size_t>(y - rb) * sww;
            for (size_t x = 0; x < sww; ++x) out[x] = row[x * pb];
        }
    }

    // Rows [d0, d1) of tile `col` of level k + 1 by GDAL's AVERAGE (8-bit) of a GTiff, each channel as GTiff
    // regenerates it (rows: their source rows for each):
    // - the bands of an image without a palette (GDALRegenerateOverviewsMultiBand, windows): with the alpha as
    //   their mask (the alpha band too: the mask band of a GTiff alpha band is the alpha band itself, so its
    //   overview is 255 wherever a pixel it covers is not 0), with the internal mask (an alpha band beside it with
    //   itself), with their nodata, or unmasked;
    // - a palette band in colour, in chunks (from the full resolution: TakePaletteRows);
    // - on their own, in chunks or by blocks, with themselves as their mask: the alpha band beside a palette, and
    //   the internal mask (GTiff regenerates the mask's overviews before the bands').
    void AverageTile(const Level& P, Strip& child, uint32_t col, const AverageRows& rows, int d0, int d1) {
        const uint32_t B = plan_.blockSize;
        const int x0 = static_cast<int>(col * B);
        const int x1 = static_cast<int>(std::min((col + 1) * B, child.width));
        const pyramid::AverageTaps colTaps =
            pyramid::AverageAxis(static_cast<int>(P.width), static_cast<int>(child.width), x0, x1);
        const int cb = colTaps.SrcBegin(), ce = colTaps.SrcEnd();
        const int rb = rows.SrcBegin(), re = rows.SrcEnd();
        thread_local std::vector<uint8_t> win, wmask;
        CopyWindow(P, cb, ce, rb, re, win, wmask);
        const size_t pb = plan_.PixelBytes();
        const int dw = x1 - x0, dh = d1 - d0, ww = ce - cb, wh = re - rb;
        uint8_t* dst = child.Pixel(static_cast<uint32_t>(x0), static_cast<uint32_t>(d0) - child.y0);
        pyramid::DownsampleSpec spec;
        spec.type = plan_.type;
        spec.bands = plan_.bands;
        spec.hasNoData = plan_.nodata.has_value();
        spec.noData = plan_.nodata.value_or(0);
        const size_t srcStride = static_cast<size_t>(ww) * pb;
        // Band `band` of the window averaged with itself as its mask, into the band of the child
        const auto averageOwnBand = [&](int band, const pyramid::AverageTaps& rowTaps) {
            thread_local std::vector<uint8_t> plane, out;
            plane.resize(static_cast<size_t>(ww) * static_cast<size_t>(wh));
            for (size_t i = 0; i < plane.size(); ++i) plane[i] = win[i * pb + static_cast<size_t>(band)];
            pyramid::DownsampleSpec one = spec;
            one.bands = 1;
            one.mask = pyramid::MaskMode::kExternal;
            out.resize(static_cast<size_t>(dw) * static_cast<size_t>(dh));
            pyramid::Average(one, plane.data(), static_cast<size_t>(ww), cb, rb, ww, wh, plane.data(), colTaps, rowTaps, dw,
                             dh, out.data(), static_cast<size_t>(dw));
            for (int y = 0; y < dh; ++y)
                for (int x = 0; x < dw; ++x)
                    dst[static_cast<size_t>(y) * child.Stride() + static_cast<size_t>(x) * pb + static_cast<size_t>(band)] =
                        out[static_cast<size_t>(y) * static_cast<size_t>(dw) + static_cast<size_t>(x)];
        };
        if (rows.bands) {
            const pyramid::AverageTaps& rowTaps = *rows.bands;
            if (plan_.transparency == Transparency::kNoData) {
                spec.mask = pyramid::MaskMode::kNoData;
                pyramid::Average(spec, win.data(), srcStride, cb, rb, ww, wh, nullptr, colTaps, rowTaps, dw, dh, dst,
                                 child.Stride());
            } else if (plan_.MaskOut() || (plan_.transparency == Transparency::kAlpha && plan_.StripMask())) {
                // A per-dataset mask: the internal mask, or the alpha band as GDAL's mask band
                spec.mask = pyramid::MaskMode::kExternal;
                pyramid::Average(spec, win.data(), srcStride, cb, rb, ww, wh, wmask.data(), colTaps, rowTaps, dw, dh, dst,
                                 child.Stride());
                if (plan_.MaskOut() && plan_.alphaBand >= 0) averageOwnBand(plan_.alphaBand, rowTaps);
            } else {
                spec.mask = pyramid::MaskMode::kNone;
                pyramid::Average(spec, win.data(), srcStride, cb, rb, ww, wh, nullptr, colTaps, rowTaps, dw, dh, dst,
                                 child.Stride());
            }
        }
        if (rows.palette) {
            if (pb == 1) {
                pyramid::PaletteAverage(*plan_.averagePalette, win.data(), srcStride, cb, rb, colTaps, *rows.palette, dw,
                                        dh, dst, child.Stride());
            } else {
                thread_local std::vector<uint8_t> plane, out;
                BandWindow(P, 0, cb, ce, rb, re, plane);
                out.resize(static_cast<size_t>(dw) * static_cast<size_t>(dh));
                pyramid::PaletteAverage(*plan_.averagePalette, plane.data(), static_cast<size_t>(ww), cb, rb, colTaps,
                                        *rows.palette, dw, dh, out.data(), static_cast<size_t>(dw));
                for (int y = 0; y < dh; ++y)
                    for (int x = 0; x < dw; ++x)
                        dst[static_cast<size_t>(y) * child.Stride() + static_cast<size_t>(x) * pb] =
                            out[static_cast<size_t>(y) * static_cast<size_t>(dw) + static_cast<size_t>(x)];
            }
        }
        if (rows.own) {
            if (plan_.averagePalette && plan_.bands == 2) averageOwnBand(1, *rows.own);
            if (plan_.MaskOut()) {
                pyramid::DownsampleSpec maskSpec = spec;
                maskSpec.bands = 1;
                maskSpec.hasNoData = false;
                maskSpec.mask = pyramid::MaskMode::kExternal;
                pyramid::Average(maskSpec, wmask.data(), static_cast<size_t>(ww), cb, rb, ww, wh, wmask.data(), colTaps,
                                 *rows.own, dw, dh,
                                 child.MaskAt(static_cast<uint32_t>(x0), static_cast<uint32_t>(d0) - child.y0), child.width);
            }
        }
    }

    // Rows [d0, d1) of tile `col` of level k + 1 from the window of level k.
    void DownsampleTile(const Level& P, Strip& child, uint32_t col, const pyramid::Taps& rowTaps, int d0, int d1) {
        const uint32_t B = plan_.blockSize;
        const int tx0 = static_cast<int>(col * B);
        const int tx1 = static_cast<int>(std::min((col + 1) * B, child.width));
        // The horizontal pass holds (source rows x destination columns x bands) doubles: wide
        // pixels (many bands) are done in column chunks to keep it near 4 MiB per thread.
        const size_t perColumn = static_cast<size_t>(rowTaps.SrcEnd() - rowTaps.SrcBegin()) * 8 *
                                 static_cast<size_t>(plan_.bands);
        const int chunk = static_cast<int>(std::clamp<size_t>((size_t{4} << 20) / std::max<size_t>(perColumn, 1), 16, B));
        for (int cx = tx0; cx < tx1; cx += chunk) DownsampleColumns(P, child, cx, std::min(tx1, cx + chunk), rowTaps, d0, d1);
    }

    void DownsampleColumns(const Level& P, Strip& child, int x0, int x1, const pyramid::Taps& rowTaps, int d0, int d1) {
        const pyramid::Taps colTaps = pyramid::CubicTaps(static_cast<int>(P.width), static_cast<int>(child.width), x0, x1);
        const int cb = colTaps.SrcBegin(), ce = colTaps.SrcEnd();
        const int rb = rowTaps.SrcBegin(), re = rowTaps.SrcEnd();
        const int ww = ce - cb, wh = re - rb;
        const size_t sww = static_cast<size_t>(ww), swh = static_cast<size_t>(wh);
        const size_t pb = plan_.PixelBytes();
        thread_local std::vector<uint8_t> win, wmask, ones;
        const bool hasMask = plan_.StripMask();
        CopyWindow(P, cb, ce, rb, re, win, wmask);
        const int dw = x1 - x0, dh = d1 - d0;
        uint8_t* dst = child.Pixel(static_cast<uint32_t>(x0), static_cast<uint32_t>(d0) - child.y0);
        uint8_t* dstMask = hasMask ? child.MaskAt(static_cast<uint32_t>(x0), static_cast<uint32_t>(d0) - child.y0) : nullptr;
        const size_t dstStride = child.Stride();
        pyramid::DownsampleSpec spec;
        spec.type = plan_.type;
        spec.bands = plan_.bands;
        spec.hasNoData = plan_.nodata.has_value();
        spec.noData = plan_.nodata.value_or(0);
        if (plan_.transparency == Transparency::kNoData) {
            spec.mask = pyramid::MaskMode::kNoData;
            pyramid::Downsample(spec, win.data(), sww * pb, cb, rb, ww, wh, nullptr, colTaps, rowTaps, dw, dh, dst, dstStride);
        } else if (hasMask && plan_.transparency == Transparency::kAlpha) {
            // Colour bands with the alpha as their mask, one band at a time; the alpha band with an
            // all-valid one under GDAL's alpha mask rule (its own mask band in GDAL), else with itself as
            // its mask, as the next level of a mask is computed (DownsampleMask): a transparent and
            // opaque alpha stays transparent and opaque, transparent where the other bands have no value.
            spec.mask = pyramid::MaskMode::kExternal;
            if (plan_.alphaIsGdalMask) ones.assign(sww * swh, 255);
            pyramid::DownsampleSpec one = spec;
            one.bands = 1;
            const size_t ss = plan_.SampleSize();
            thread_local std::vector<uint8_t> bandWin, bandDst;
            for (int b = 0; b < plan_.bands; ++b) {
                bandWin.resize(sww * swh * ss);
                for (size_t i = 0; i < sww * swh; ++i)
                    std::memcpy(bandWin.data() + i * ss, win.data() + i * pb + static_cast<size_t>(b) * ss, ss);
                bandDst.resize(static_cast<size_t>(dw) * static_cast<size_t>(dh) * ss);
                const bool unmasked = b == plan_.alphaBand && plan_.alphaIsGdalMask;
                pyramid::Downsample(one, bandWin.data(), sww * ss, cb, rb, ww, wh,
                                    unmasked ? ones.data() : wmask.data(), colTaps, rowTaps, dw, dh,
                                    bandDst.data(), static_cast<size_t>(dw) * ss);
                for (int y = 0; y < dh; ++y)
                    for (int x = 0; x < dw; ++x)
                        std::memcpy(dst + static_cast<size_t>(y) * dstStride + static_cast<size_t>(x) * pb +
                                        static_cast<size_t>(b) * ss,
                                    bandDst.data() + (static_cast<size_t>(y) * static_cast<size_t>(dw) + static_cast<size_t>(x)) * ss,
                                    ss);
            }
        } else if (hasMask) {
            spec.mask = pyramid::MaskMode::kExternal;
            pyramid::Downsample(spec, win.data(), sww * pb, cb, rb, ww, wh, wmask.data(), colTaps, rowTaps, dw, dh, dst,
                                dstStride);
            pyramid::DownsampleMask(wmask.data(), cb, rb, ww, wh, colTaps, rowTaps, dw, dh, dstMask, child.width);
        } else {
            spec.mask = pyramid::MaskMode::kNone;
            pyramid::Downsample(spec, win.data(), sww * pb, cb, rb, ww, wh, nullptr, colTaps, rowTaps, dw, dh, dst, dstStride);
        }
    }

    void RunStats(exec::TaskGroup& g, const std::shared_ptr<Strip>& s) {
        // The internal mask as a reader of the output sees it: a 1-bit mask makes every value above 0
        // opaque (EncodeMaskBlock), so a warped edge of the strip's mask (between 0 and 255) counts
        std::shared_ptr<std::vector<uint8_t>> written;
        const uint8_t* mask = s->mask.get();
        if (mask != nullptr && plan_.MaskOut() && plan_.MaskBits() == 1) {
            written = std::make_shared<std::vector<uint8_t>>(static_cast<size_t>(s->rows) * s->width);
            std::transform(mask, mask + written->size(), written->begin(),
                           [](uint8_t m) { return static_cast<uint8_t>(m != 0 ? 255 : 0); });
            mask = written->data();
        }
        if (plan_.complex) {
            // The magnitudes of the strip, then each complex band's statistics over them
            const int nb = plan_.bands / 2;
            auto magnitudes = std::make_shared<std::vector<double>>(Magnitudes(*s));
            const size_t stride = static_cast<size_t>(s->width) * static_cast<size_t>(nb) * sizeof(double);
            for (int b = 0; b < nb; ++b) {
                g.Spawn([this, s, b, magnitudes, stride, written, mask] {
                    stats_->AccumulateRows(b, reinterpret_cast<const uint8_t*>(magnitudes->data()), stride, s->width,
                                           s->rows, mask);
                });
            }
            return;
        }
        for (int b = 0; b < plan_.bands; ++b) {
            g.Spawn([this, s, b, written, mask] {
                stats_->AccumulateRows(b, s->pixels.get(), s->Stride(), s->width, s->rows, mask);
            });
        }
    }

    // sqrt(re^2 + im^2) of every complex sample of a strip, as GDAL computes it (in double)
    std::vector<double> Magnitudes(const Strip& s) const {
        const size_t n = static_cast<size_t>(s.width) * s.rows * static_cast<size_t>(plan_.bands / 2);
        std::vector<double> out(n);
        const uint8_t* p = s.pixels.get();
        auto run = [&](auto tag) {
            using T = decltype(tag);
            const T* v = reinterpret_cast<const T*>(p);
            for (size_t i = 0; i < n; ++i) {
                const double re = static_cast<double>(v[2 * i]), im = static_cast<double>(v[2 * i + 1]);
                out[i] = std::sqrt(re * re + im * im);
            }
        };
        switch (plan_.type) {
            case tiff::SampleType::kI16: run(int16_t{}); break;
            case tiff::SampleType::kI32: run(int32_t{}); break;
            case tiff::SampleType::kF32: run(float{}); break;
            case tiff::SampleType::kF64: run(double{}); break;
            default: throw std::runtime_error("complex statistics: unsupported component type");
        }
        return out;
    }

    void Report(double f) {
        if (!options_.progress) return;
        // DroneDB's phase names (cogPhaseOfFraction) of the fraction reported, so that a host that
        // names the phase from the fraction alone names the same one; without a warp there is no
        // "warping" phase.
        const double x = f * 0.95;
        const char* phase;
        if (!plan_.ownGrid && x < 0.5 * 3.0 / 8.0) phase = "warping";
        else if (x < (plan_.ownGrid ? 0.1 : 0.25)) phase = "overviews";
        else if (x < 0.5) phase = "compressing";
        else phase = "statistics";
        options_.progress(x, phase);
    }

    void RunImpl() {
        if (jpegStats_) jpegTables_ = encode::JpegTables(plan_.jpegQuality);
        Level& L0 = levels_[0];
        std::deque<RowJob> jobs;
        std::unique_ptr<exec::TaskGroup> statsGroup;
        std::shared_ptr<Strip> statsStrip;  // keeps the strip alive while its statistics run
        auto finishJob = [&](RowJob& j) {
            j.group->Wait();
            if (stats_) {
                if (statsGroup) statsGroup->Wait();
                statsGroup = std::make_unique<exec::TaskGroup>();
                statsStrip = j.decoded ? j.decoded : j.strip;
                RunStats(*statsGroup, statsStrip);
            }
        };
        for (uint32_t r = 0; r < L0.blocksDown; ++r) {
            producer_.BeginRow(r);
            auto strip = NewStrip(0, r);
            exec::ParallelFor(0, L0.blocksAcross, 1, [&](size_t c) { producer_.Produce(static_cast<uint32_t>(c), *strip); });
            producer_.EndRow(r);
            // A graded transparency that the 1-bit mask would flatten: the pass stops (the build runs
            // again with an 8-bit mask)
            if (plan_.MaskOut() && !plan_.gradedMask && producer_.SawGradedTransparency()) {
                stoppedForGradedMask_ = true;
                break;
            }
            if (plan_.transparency == Transparency::kAlpha) AlphaToMask(*strip, 0, strip->width);
            RowJob job;
            job.row = r;
            job.strip = strip;
            job.group = std::make_unique<exec::TaskGroup>();
            if (jpegStats_) {
                auto d = std::make_unique<Strip>();
                d->level = 0;
                d->row = r;
                d->y0 = strip->y0;
                d->rows = strip->rows;
                d->width = strip->width;
                d->pixelBytes = strip->pixelBytes;
                d->pixels = LargeBytes(static_cast<size_t>(strip->rows) * strip->width * strip->pixelBytes);
                // The mask the statistics see (the pyramid keeps reading the strip's own).
                if (strip->mask) {
                    d->mask = LargeBytes(static_cast<size_t>(strip->rows) * strip->width);
                    std::memcpy(d->mask.get(), strip->mask.get(), static_cast<size_t>(strip->rows) * strip->width);
                }
                job.decoded = Track(std::move(d));
            }
            SpawnCompression(*job.group, strip, job.decoded);
            // Overview rows that this row completes (their compression joins this row's group).
            AddStrip(0, strip, *job.group);
            jobs.push_back(std::move(job));
            // Two rows in flight (production overlaps compression) unless that would not fit
            // the memory budget.
            const size_t inFlight = 3 * strip->Bytes() > options_.memoryBudget ? 0 : 1;
            while (jobs.size() > inFlight) {
                finishJob(jobs.front());
                jobs.pop_front();
            }
            if (inFlight == 0 && statsGroup) {
                // Low on memory: the statistics release the strip before the next one exists.
                statsGroup->Wait();
                statsStrip.reset();
            }
            Report(static_cast<double>(r + 1) / L0.blocksDown);
        }
        while (!jobs.empty()) {
            finishJob(jobs.front());
            jobs.pop_front();
        }
        if (statsGroup) statsGroup->Wait();
        if (stoppedForGradedMask_) return;
        for (size_t k = 0; k + 1 < levels_.size(); ++k)
            if (levels_[k].childNextY < levels_[k + 1].height)
                throw std::runtime_error("The overviews were left incomplete at level " + std::to_string(k + 1));
        for (Level& L : levels_) {
            L.cur.reset();
            L.child.reset();
        }
    }

    const Plan& plan_;
    TileProducer& producer_;
    writer::CogWriter& writer_;
    const BuildOptions& options_;
    tiler::PixelType alphaPixelType_;  // the samples of the alpha band, as a tile reads them (AlphaToMask)
    std::vector<Level> levels_;
    std::unique_ptr<StatsAccumulator> stats_;
    bool jpegStats_ = false;
    std::vector<uint8_t> jpegTables_;
    std::vector<uint8_t> fill_;
    std::atomic<uint64_t> live_{0}, peakBytes_{0};
    // paletteFromFullResolution: the rows of the chunks of the full resolution every level is computed from
    int fullResolutionChunkRows_ = 0;
    bool stoppedForGradedMask_ = false;

public:
    StatsAccumulator* Stats() { return stats_.get(); }
};

}  // namespace

namespace {

// The photo as libddb's gdal_translate makes it: resampled to its -outsize, then georeferenced by
// the GCPs in their CRS (-gcp, -a_srs).
Expected<std::unique_ptr<RasterSource>> GeoreferencePhoto(std::unique_ptr<RasterSource> photo,
                                                          const PhotoGeoreference& g) {
    if (!(g.outScale > 0) || !std::isfinite(g.outScale))
        return Status(StatusCode::kInvalidArgument, "Invalid outScale: it must be a positive number");
    if (g.outScale != 1.0) {
        // GDALTranslate: int(scale * size), as -outsize N% gives it.
        const double w = g.outScale * photo->Width(), h = g.outScale * photo->Height();
        if (w < 1 || h < 1 || w > INT32_MAX || h > INT32_MAX)
            return Status(StatusCode::kInvalidArgument, "Invalid outScale: the photo would be " + std::to_string(w) +
                                                            " x " + std::to_string(h) + " pixels");
        auto scaled = ScaledNearest(std::move(photo), static_cast<uint32_t>(w), static_cast<uint32_t>(h));
        if (!scaled.ok()) return scaled.status();
        photo = std::move(*scaled);
    }
    crs::Crs gcpCrs;
    try {
        gcpCrs = crs::Crs::FromUserInput(g.srs);
    } catch (const std::exception& e) {
        return Status(StatusCode::kInvalidArgument, "Invalid gcpSrs " + g.srs + ": " + e.what());
    }
    return WithGcps(std::move(photo), g.gcps, std::move(gcpCrs), g.srs);
}

// gdalwarp's default warp memory (-wm), which libddb's geoprojection keeps.
constexpr double kGdalwarpDefaultMemory = 64.0 * 1024 * 1024;

// The layout of the image a plan writes (its georeferencing and metadata are the caller's)
writer::ImageSpec ImageSpecOf(const Plan& plan) {
    writer::ImageSpec spec;
    spec.width = plan.width;
    spec.height = plan.height;
    spec.blockSize = plan.blockSize;
    spec.samples = static_cast<uint16_t>(plan.complex ? plan.bands / 2 : plan.bands);
    spec.complex = plan.complex;
    spec.type = plan.type;
    spec.photometric = plan.photometric;
    spec.extraSamples = plan.extraSamples;
    spec.colorMap = plan.colorMap;
    spec.codec = plan.codec;
    spec.predictor = plan.predictor;
    if (plan.codec == Codec::kJpeg) spec.jpegTables = encode::JpegTables(plan.jpegQuality);
    spec.hasMask = plan.MaskOut();
    spec.maskBits = plan.MaskBits();
    spec.noDataText = plan.nodataText;
    spec.overviews = plan.overviews;
    return spec;
}

// The plan of a build of `source` and the producer of its full-resolution tiles, which reads the
// plan (a BuildPass stays where it is made)
struct BuildPass {
    Plan plan;
    std::unique_ptr<TileProducer> producer;
    writer::GeoKeys geoKeys = writer::WebMercatorGeoKeys();
};

}  // namespace

namespace {

// OpenBuildSource; with `counter`, the file's source is wrapped in a SourceStatistics (under the
// georeferencing and resampling of a photo: the pixels of the file), which *counter points to.
Expected<std::unique_ptr<RasterSource>> OpenSource(const std::string& input, const BuildOptions& options,
                                                   const SourceStatistics** counter) {
    auto src = OpenRasterSource(input, options.memoryBudget);
    if (!src.ok()) return src;
    if (!options.scratchBase.empty()) (*src)->SetScratchBase(options.scratchBase);
    std::unique_ptr<RasterSource> source = std::move(*src);
    if (counter != nullptr) {
        auto counted = std::make_unique<SourceStatistics>(std::shared_ptr<const RasterSource>(std::move(source)));
        *counter = counted.get();
        source = std::move(counted);
    }
    if (!options.photo) return source;
    return GeoreferencePhoto(std::move(source), *options.photo);
}

}  // namespace

Expected<std::unique_ptr<RasterSource>> OpenBuildSource(const std::string& input, const BuildOptions& options) {
    return OpenSource(input, options, nullptr);
}

warp::WarpSettings WarpSettingsOf(const BuildOptions& options, const RasterSource& source) {
    warp::WarpSettings ws;
    ws.losslessCodec = options.losslessCodec == Codec::kJpeg ? Codec::kLzw : options.losslessCodec;
    ws.level = options.level;
    ws.jpegQuality = options.jpegQuality > 0 ? options.jpegQuality : ConfiguredJpegQuality();
    ws.noJpeg = options.noJpeg;
    ws.evenTileOrigin = options.evenTileOrigin;
    if (options.photo) {
        ws.dstAlpha = true;
        if (options.photo->sourceCrs) {
            ws.target = warp::Target::kSourceCrs;
            ws.resampling = warp::Resampling::kNearest;
            ws.warpMemory = kGdalwarpDefaultMemory;
        } else {
            // The grid of libddb's COG of the photo (its geoprojection, then the COG of that).
            ws.target = warp::Target::kWebMercatorThroughSourceCrs;
        }
    } else if (source.ColorTable()) {
        // The values of a palette band are indices into its colour table, which no interpolation
        // keeps (gdalwarp -r bilinear averages them into other colours): the COG driver reprojects a
        // source with a colour table by nearest neighbour, and resamples its overviews so as well
        ws.resampling = warp::Resampling::kNearest;
    }
    return ws;
}

Status WriteHostRaster(const HostRaster& raster, const std::string& output, const BuildOptions& options) {
    auto p = HostPlan(raster);
    if (!p.ok()) return p.status();
    const Plan plan = std::move(*p);
    BuildOptions o = options;
    o.statistics = false;

    writer::ImageSpec spec = ImageSpecOf(plan);
    HostTiffMetadata metadata = HostMetadata(plan, raster);
    spec.gdalMetadata = std::move(metadata.gdalMetadata);
    spec.extraTags = std::move(metadata.tags);
    // GTiff writes the raster type the AREA_OR_POINT item of the dataset gives (PixelIsArea without one),
    // whatever the GeoKeys it is given say, and the origin of a PixelIsPoint raster at the centre of its
    // first pixel (GTIFF_POINT_GEO_IGNORE off), which a reader moves back to the corner
    const bool pixelIsPoint = std::any_of(raster.metadata.begin(), raster.metadata.end(), [](const auto& item) {
        return tiff::EqualNoCase(item.first, "AREA_OR_POINT") && tiff::EqualNoCase(item.second, "Point");
    });
    spec.geoTransform = plan.geoTransform;
    if (pixelIsPoint) {
        spec.geoTransform[0] += spec.geoTransform[1] * 0.5 + spec.geoTransform[2] * 0.5;
        spec.geoTransform[3] += spec.geoTransform[4] * 0.5 + spec.geoTransform[5] * 0.5;
    }
    spec.georeferenced = raster.georeferenced;
    spec.geoKeys = raster.georeferenced ? writer::WithRasterType(raster.geoKeys, pixelIsPoint) : raster.geoKeys;
    auto w = writer::CogWriter::Create(output, spec, o.writer);
    if (!w.ok()) return w.status();
    writer::CogWriter& cw = **w;

    HostProducer producer(raster);
    Pipeline pipe(plan, producer, cw, o);
    Status s = pipe.Run();
    if (!s.ok()) {
        cw.Abort();
        return s;
    }
    s = cw.Finish();
    if (!s.ok()) return s;
    if (o.progress) o.progress(1.0, "compressing");
    return Status::Ok();
}

namespace {

// `gradedMask`: the internal mask, if the plan has one, keeps 8 bits a pixel
Expected<std::unique_ptr<BuildPass>> PlanPass(const RasterSource& source, const BuildOptions& options,
                                              bool gradedMask) {
    auto pass = std::make_unique<BuildPass>();
    Plan& plan = pass->plan;
    if (source.IsOptimizedCog()) {
        auto p = OwnGridPlan(source, options);
        if (!p.ok()) return p.status();
        plan = std::move(*p);
        plan.gradedMask = gradedMask && plan.MaskOut();
        pass->producer = std::make_unique<OwnGridProducer>(source, plan);
        return pass;
    }
    const warp::WarpSettings ws = WarpSettingsOf(options, source);
    if (ws.target == warp::Target::kSourceCrs) {
        // The output is in the source's CRS.
        auto keys = writer::GeoKeysOf(*source.Georef().crs);
        if (!keys.ok()) return keys.status();
        pass->geoKeys = std::move(*keys);
    }
    auto p = warp::WarpPlan(source, ws);
    if (!p.ok()) return p.status();
    plan = std::move(*p);
    plan.gradedMask = gradedMask && plan.MaskOut();
    plan.gdalMetadata = OutputMetadata(source.GdalMetadata(), plan, true);
    auto prod = warp::MakeWarpProducer(source, plan, ws, options.memoryBudget);
    if (!prod.ok()) return prod.status();
    pass->producer = std::move(*prod);
    return pass;
}

}  // namespace

Status BuildCog(const std::string& input, const std::string& output, const BuildOptions& options, BuildReport* report) {
    const auto t0 = std::chrono::steady_clock::now();
    BuildOptions sourceOptions = options;
    if (sourceOptions.scratchBase.empty()) sourceOptions.scratchBase = output + ".image";
    const SourceStatistics* sourceStats = nullptr;
    auto src = OpenSource(input, sourceOptions, options.sourceStatistics.empty() ? nullptr : &sourceStats);
    if (!src.ok()) return src.status();
    const RasterSource& source = **src;
    if (!source.Georef().crs) return Status(StatusCode::kInvalidArgument, "Cannot build COG: input file has no coordinate reference system: " + input);
    // A raster without a geotransform is warped through its ground control points.
    if (!source.Georef().geoTransform && source.Georef().gcps.empty())
        return Status(StatusCode::kInvalidArgument, "Cannot build COG: input file has no geotransform: " + input);

    // The progress of a second pass is reported once it is past the first one's (never backwards)
    double reported = 0;
    BuildOptions passOptions = options;
    if (options.progress)
        passOptions.progress = [&](double f, const char* phase) {
            if (f < reported) return;
            reported = f;
            options.progress(f, phase);
        };

    // A pass with a 1-bit mask, unless it meets a graded transparency: then a pass with an 8-bit one
    std::unique_ptr<BuildPass> pass;
    std::unique_ptr<writer::CogWriter> cw;
    std::unique_ptr<Pipeline> pipe;
    int passes = 0;
    for (bool gradedMask : {false, true}) {
        // The pipeline reads the writer and the pass: released in that order, before the next pass
        // holds memory of its own
        pipe.reset();
        cw.reset();
        pass.reset();
        auto planned = PlanPass(source, options, gradedMask);
        if (!planned.ok()) return planned.status();
        pass = std::move(*planned);
        const Plan& plan = pass->plan;
        writer::ImageSpec spec = ImageSpecOf(plan);
        spec.gdalMetadata = plan.gdalMetadata;
        spec.extraTags = source.MetadataTags();
        spec.geoTransform = plan.geoTransform;
        spec.geoKeys = pass->geoKeys;
        auto w = writer::CogWriter::Create(output, spec, options.writer);
        if (!w.ok()) return w.status();
        cw = std::move(*w);
        pipe = std::make_unique<Pipeline>(plan, *pass->producer, *cw, passOptions);
        ++passes;
        const Status s = pipe->Run();
        if (!s.ok() || pipe->StoppedForGradedMask()) cw->Abort();
        if (!s.ok()) return s;
        if (!pipe->StoppedForGradedMask()) break;
    }
    const Plan& plan = pass->plan;
    // The blocks of the source the pass did not read are counted before the output appears
    std::optional<std::vector<std::optional<BandStats>>> inputStats;
    if (sourceStats != nullptr) {
        auto counted = sourceStats->Finish();
        if (!counted.ok()) {
            cw->Abort();
            return counted.status();
        }
        inputStats = std::move(*counted);
    }
    Status s = cw->Finish();
    if (!s.ok()) return s;
    if (options.statistics) {
        const auto stats = pipe->Stats()->Result(static_cast<uint64_t>(plan.width) * plan.height);
        s = WriteStatsSidecar(output, stats);
        if (!s.ok()) return s;
    }
    if (inputStats) {
        s = WriteStatsFile(options.sourceStatistics, *inputStats);
        if (!s.ok()) return s;
    }
    if (options.progress) options.progress(1.0, "statistics");
    if (report != nullptr) {
        report->ownGrid = plan.ownGrid;
        report->width = plan.width;
        report->height = plan.height;
        report->levels = static_cast<uint32_t>(plan.overviews.size() + 1);
        report->bands = plan.bands;
        report->codec = encode::CodecName(plan.codec);
        report->jpegQuality = plan.codec == Codec::kJpeg ? plan.jpegQuality : 0;
        report->transparency = TransparencyName(plan.transparency);
        report->maskBits = plan.MaskOut() ? plan.MaskBits() : 0;
        report->passes = passes;
        report->file = cw->Stats();
        report->peakStripBytes = pipe->PeakStripBytes();
        report->sourceBlocksDecoded = pass->producer->BlocksDecoded();
        report->peakSourceCacheBytes = pass->producer->PeakCacheBytes();
        if (sourceStats != nullptr) {
            report->sourceBlocksCounted = sourceStats->BlocksCountedByReads() + sourceStats->BlocksCountedAfter();
            report->sourceBlocksCountedAfter = sourceStats->BlocksCountedAfter();
        }
        report->secondsTotal = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    }
    return Status::Ok();
}

}  // namespace ddbt::cog::build
