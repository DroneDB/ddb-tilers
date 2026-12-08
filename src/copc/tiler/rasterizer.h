// SPDX-License-Identifier: MPL-2.0
//
// The two point rasterizers of the COPC tiler.
//
// CompatRasterizer is DroneDB 2.4.1's PointRasterizer (src/library/point_rasterizer.cpp), line
// for line: a float z-buffer of the padded tile initialised to -99999, a point wins when the
// buffer at its centre pixel is lower (strict <, the float promoted to double), and then draws
// the baseline's disc (offsets -r..r-1 within r: 11 px for r = 2, asymmetric) at
// (px - drawOffset, py - drawOffset) over whatever is there, so the result depends on the point
// order; colours are kept as 16-bit values and reduced to 8 bits at the end, with v >> 8 when
// any point added had a component above 255. The file is compiled without floating-point
// contraction, so the pixel of every point is the baseline's.
//
// SplatRasterizer serves the hybrid and modern modes: every point is a key (orderable z << 32 |
// RGBA) and every pixel of its disc takes the maximum key of the points covering it: a true
// per-pixel z-test, independent of the point order and of how the points are split
// (deterministic across threads and runs). Two discs:
//  - kStamp11 (hybrid): PointRasterizer's 11-pixel stamp (offsets dx, dy in -2..1 with
//    dx^2 + dy^2 <= 4) around the anchor pixel;
//  - kDisc13 (modern): the 13-pixel symmetric disc of radius 2 (dx^2 + dy^2 <= 4).
// Points are accumulated as the maximum key per anchor pixel; Resolve() then gives each pixel the
// maximum over the anchors whose disc covers it (the reflected disc around the pixel), only over
// the rows and columns touched. ResolveAdaptive() draws discs whose radius follows the spacing of
// the points around each anchor instead (modern tiles zoomed in past the density of the cloud).
// Buffers are kept between tiles (one rasterizer per thread): no allocation in steady state.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

namespace ddbt::copc::tiler {

/// PointRasterizer's PixelMapping: px = round(((x - originX) + shiftX) * scaleX + offsetX),
/// py = height - 1 - round(((y - originY) + shiftY) * scaleY + offsetY).
struct CompatMapping {
    double originX = 0, shiftX = 0, scaleX = 1, offsetX = 0;
    double originY = 0, shiftY = 0, scaleY = 1, offsetY = 0;
    int width = 0;
    int height = 0;
};

class CompatRasterizer {
public:
    /// Starts a tile (PointRasterizer's constructor). Throws std::invalid_argument for the sizes
    /// the baseline refuses.
    void Reset(int imageSize, const CompatMapping& mapping, int drawOffset, int radius);

    /// PointRasterizer::add for n points (x, y in the mapping's coordinates; non-finite x or y
    /// are skipped after the 16-bit check, as in the baseline).
    void Add(const double* x, const double* y, const double* z, const uint16_t* r, const uint16_t* g,
             const uint16_t* b, size_t n);

    size_t drawn() const noexcept { return drawn_; }
    size_t added() const noexcept { return added_; }
    bool sixteenBit() const noexcept { return sixteenBit_; }

    /// toImage(): 3 colour planes of imageSize^2 bytes and the alpha plane.
    void ToPlanes(std::vector<uint8_t>& color, std::vector<uint8_t>& alpha) const;
    /// The same image, interleaved RGBA (imageSize^2 * 4 bytes). Returns the number of opaque
    /// pixels.
    size_t ToRgba(uint8_t* rgba) const;

private:
    void DrawDisc(int px, int py, uint16_t r, uint16_t g, uint16_t b);

    int imageSize_ = 0;
    CompatMapping m_{};
    int drawOffset_ = 0;
    int radius_ = 0;
    std::vector<uint16_t> color_;  // 3 planes of imageSize^2
    std::vector<uint8_t> alpha_;
    std::vector<float> zBuffer_;
    bool sixteenBit_ = false;
    size_t drawn_ = 0;
    size_t added_ = 0;
};

/// z as a 32-bit key with the same order as the floats (total order, -0 below +0).
inline uint32_t OrderableZ(float z) noexcept {
    const uint32_t b = std::bit_cast<uint32_t>(z);
    return (b & 0x80000000u) != 0 ? ~b : (b | 0x80000000u);
}

/// The splat key of a point: z first, then the colour (ties are broken by the larger RGBA).
inline uint64_t SplatKey(float z, uint32_t rgba) noexcept {
    return (uint64_t{OrderableZ(z)} << 32) | rgba;
}

class SplatRasterizer {
public:
    /// Disc radius: both discs lie within offsets -kRadius..kRadius of their anchor pixel.
    static constexpr int kRadius = 2;
    /// The widest spacing, in pixels, of points that the 13-pixel disc draws without a gap
    /// between them: on a square grid of pitch p, the pixel farthest from every point is at the
    /// centre of a cell, p / sqrt(2) from its corners, so the discs meet when p <= kRadius x
    /// sqrt(2) (2.83 px).
    static constexpr double kGaplessSpacing = kRadius * std::numbers::sqrt2;

    enum class Disc : uint8_t {
        /// The 13-pixel disc dx^2 + dy^2 <= 4 (dx, dy in -2..2), symmetric around the anchor.
        kDisc13,
        /// PointRasterizer's stamp: dx, dy in -2..1 with dx^2 + dy^2 <= 4 (11 pixels; its 4 x 4
        /// box spans pixels anchor - 2 .. anchor + 1, centred on the anchor's top-left corner).
        kStamp11,
    };

    /// Whether offset (dx, dy) from the anchor pixel belongs to `disc` (dy grows downwards).
    static constexpr bool Covers(Disc disc, int dx, int dy) noexcept {
        if (dx * dx + dy * dy > kRadius * kRadius) return false;
        if (disc == Disc::kStamp11) return dx < kRadius && dy < kRadius;
        return true;
    }

    /// The points around an anchor whose spacing sets the radius of its adaptive disc: the
    /// distance to its kNeighbours-th nearest anchor. On a square grid of pitch p it is p (the
    /// pixel farthest from every point is p / sqrt(2) away); on an irregular cloud it is larger
    /// than the distance to the nearest point, which a cluster of two would make small.
    static constexpr int kNeighbours = 4;
    /// Adaptive disc radius = ceil(kSpacingToRadius x that distance): on a grid of pitch p,
    /// 0.8 p covers the p / sqrt(2) to the farthest pixel with 0.09 p to spare for the pixel the
    /// points are anchored in (floor); irregular clouds keep fewer pinholes than with 0.75.
    static constexpr double kSpacingToRadius = 0.8;

    /// The anchors around which ResolveAdaptive looks for neighbours (pixels, along each axis):
    /// a disc reaches maxRadius when its spacing reaches maxRadius / kSpacingToRadius.
    static constexpr int AdaptiveSearch(int maxRadius) noexcept {
        return static_cast<int>((maxRadius * 5 + 3) / 4);  // ceil(maxRadius / 0.8)
    }
    /// The anchor buffer around the tile that ResolveAdaptive needs for discs of at most
    /// maxRadius: an anchor up to maxRadius off the tile still covers tile pixels, and its
    /// radius comes from the anchors AdaptiveSearch(maxRadius) around it, so a tile draws the
    /// discs its neighbours draw along their common edge.
    static constexpr int AdaptivePad(int maxRadius) noexcept { return maxRadius + AdaptiveSearch(maxRadius); }

    /// The radius of the adaptive disc of an anchor whose kNeighbours-th nearest anchor is
    /// sqrt(kthSquared) pixels away (0: fewer than kNeighbours within the search): kRadius when
    /// the 13-pixel disc already meets its neighbours (at most kGaplessSpacing) or the anchor is
    /// isolated (nothing to join), else ceil(kSpacingToRadius x the distance), at most maxRadius.
    static int AdaptiveRadius(int kthSquared, int maxRadius) noexcept;

    /// An outlier is a stray point: an anchor whose kNeighbours-th nearest anchor is more than
    /// kOutlierSpacingRatio times the median of that distance over the anchors on the tile away
    /// (the median counts at least kGaplessSpacing, that of a dense tile), and that has fewer than
    /// kOutlierCompany anchors as isolated within its own distance (a sparse part of the cloud is
    /// made of many). It is drawn at kRadius, not at the large disc its distance would give: a
    /// blot over the cloud at the edge of a tree, in the middle of nothing.
    ///
    /// The ratio was measured on 36 to 40 tiles of 256 px each of five clouds, at the zoom the map
    /// opens on the cloud at (fitted in 1000 px) and the 4 above (and the one below it, for the
    /// lidar): odm/aukerman (odm_georeferenced_model.laz), the ODM clouds toledo and jwcate (sparse
    /// at the high zooms, with discs of 30 px), bush (the same, 35 m wide) and one IGN LiDAR HD
    /// tile (airborne, a lake of few returns), each drawn with the previous rule and with ratios 2,
    /// 2.5, 3 and 4. On toledo / jwcate, where the discs larger than 13 pixels (45443 / 58545 on
    /// those tiles) are the surface and none should go, a ratio takes down this share of them and
    /// leaves this many pixels of the previous tile in a hole of at most 7 pixels, per 100000
    /// opaque pixels:
    ///   ratio 2:   0.09 % / 0.06 %, 32 / 41 pixels
    ///   ratio 2.5: 0.02 % / 0.01 %,  8 / 16 pixels
    ///   ratio 3:   0.00 % / 0.01 %,  0.3 / 9.7 pixels
    ///   ratio 4:   0.01 % / 0.00 %,  0.8 / 0.2 pixels
    /// On aukerman it takes down 51, 31, 21 and 12 of 11423 discs: those that stand alone, among
    /// them 3 of the 26 discs of radius 6 or more at the zoom 20; the discs at the edge of a tree
    /// within a few pixels of the others have company and stay (at the zoom 18 where the map opens
    /// on it, none of the 312 discs of its 7 tiles is a stray: the limit of a dense tile is 11.3
    /// pixels). 4 is the lowest ratio that leaves the sparse clouds as they were (a 512 px tile,
    /// and the four 256 px tiles of the next zoom that cover the same pixels, also differ in at
    /// most 0.06 % of their pixels, 0.02 % before).
    static constexpr double kOutlierSpacingRatio = 4.0;
    /// The squared distance above which an anchor of a tile whose median squared distance is
    /// medianSquared is a candidate: kOutlierSpacingRatio^2 x the median, which is at least
    /// kGaplessSpacing^2 (the anchors of a dense tile all have the 13-pixel disc, and a point
    /// farther than that from its neighbours is the one that stands out of them).
    static double OutlierLimitSquared(int medianSquared) noexcept;
    /// How many other anchors beyond OutlierLimitSquared(0) a candidate needs within its own
    /// distance to be part of a sparse area and not a stray. A tile of a dense part and a sparse
    /// part has the median of the dense part, and the limit alone takes the whole sparse part for
    /// strays: 44 % of the pixels of a tile of bush at zoom 24 gone at ratio 4, and tiles that
    /// disagree (a 512 px tile against the four 256 px tiles of the next zoom: 4500 to 26000 pixels
    /// of the 4 million of toledo and bush, 51 and 5 before). With 2 the same tile loses 2 %, and
    /// the disagreement is that of the previous rule on toledo.
    static constexpr int kOutlierCompany = 2;

    /// Starts a tile of tileSize x tileSize pixels drawn with `disc`. The anchor buffer covers
    /// the tile plus `pad` pixels on each side (at least kRadius: points anchored there still
    /// cover tile pixels).
    void Reset(int tileSize, Disc disc = Disc::kDisc13, int pad = kRadius);

    /// Width (and height) of the anchor buffer: tileSize + 2 * Pad(). Anchor pixel (cx, cy)
    /// of the buffer is tile pixel (cx - Pad(), cy - Pad()).
    int PaddedSize() const noexcept { return padded_; }
    int Pad() const noexcept { return pad_; }

    /// A point anchored on buffer pixel (cx, cy), 0 <= cx, cy < PaddedSize(). key != 0.
    void Add(int cx, int cy, uint64_t key) noexcept {
        uint64_t& c = centre_[static_cast<size_t>(cy) * static_cast<size_t>(padded_) + static_cast<size_t>(cx)];
        if (key > c) c = key;
        if (cx < dirtyMinX_) dirtyMinX_ = cx;
        if (cx > dirtyMaxX_) dirtyMaxX_ = cx;
        if (cy < dirtyMinY_) dirtyMinY_ = cy;
        if (cy > dirtyMaxY_) dirtyMaxY_ = cy;
        ++points_;
    }

    size_t points() const noexcept { return points_; }

    /// Writes the tile as RGBA (tileSize^2 * 4 bytes; transparent black where no disc reaches)
    /// and clears the touched part of the buffer for the next tile. Returns the number of opaque
    /// pixels.
    size_t Resolve(uint8_t* rgba);

    /// Resolve() with a disc per anchor, of radius AdaptiveRadius(the squared distance to its
    /// kNeighbours-th nearest anchor within AdaptiveSearch(maxRadius), maxRadius) (dx^2 + dy^2 <=
    /// r^2 around the anchor; for r = kRadius the 13-pixel disc): every pixel takes the maximum
    /// key of the discs covering it, independent of the order of the points. Where the anchors
    /// are at most kGaplessSpacing apart it draws what Resolve() draws with kDisc13. The outliers
    /// of the tile (kOutlierSpacingRatio) keep the 13-pixel disc: the median is taken over the
    /// anchors on the tile (not those of the padding, which the neighbouring tile counts in its
    /// own), in pixels, so a tile and the tile next to it of the same density draw the same discs
    /// along their edge. Needs Pad() >= AdaptivePad(maxRadius) for tiles that join their
    /// neighbours.
    size_t ResolveAdaptive(uint8_t* rgba, int maxRadius);

private:
    // The squared distance from anchor (x, y) to its kNeighbours-th nearest anchor within
    // `search` pixels (Chebyshev), 0 when there are fewer.
    int KthNeighbourSquared(int x, int y, int search) const noexcept;
    // Every tile pixel reached by a disc of radius kRadius (the stamp, else the 13-pixel disc):
    // emit(pixel index, the maximum key of the anchors whose disc covers it).
    template <typename Emit>
    void GatherDiscs(bool stamp, Emit&& emit) const;
    // The summed-area table of the anchors of the touched rectangle (counts_), and the number of
    // anchors in the box x0..x1, y0..y1 of the buffer (inclusive, clipped to the rectangle).
    // CountSparse: the same table for the wide_ anchors whose squared distance exceeds minSquared.
    void CountAnchors();
    void CountSparse(double minSquared);
    void SumCounts();  // counts_ holds 0/1 per cell of the rectangle: turns it into the table
    // Gives the anchors of wide_ that are strays (kthSquared above limitSquared, few of their own
    // kind within their spacing) the radius kRadius.
    void DemoteOutliers(double limitSquared);
    int AnchorsIn(int x0, int y0, int x1, int y1) const noexcept;
    // Zeroes the touched part of the anchor buffer for the next tile.
    void ClearAnchors() noexcept;

    // An anchor of ResolveAdaptive whose disc is larger than the 13-pixel one (whether it reaches
    // the tile or not: it counts as company for the strays near it): its buffer pixel, the squared
    // distance to its kNeighbours-th nearest anchor and the radius that distance gives, kRadius
    // once it is found to be an outlier.
    struct WideDisc {
        int x, y, kthSquared, radius;
    };

    int tile_ = 0;
    int pad_ = kRadius;
    int padded_ = 0;
    Disc disc_ = Disc::kDisc13;
    std::vector<uint64_t> centre_;  // padded_^2, all zero between tiles
    std::vector<uint64_t> best_;    // tile_^2: the maximum key per pixel of ResolveAdaptive
    std::vector<uint32_t> counts_;  // (touched width + 1) x (touched height + 1): CountAnchors
    std::vector<WideDisc> wide_;    // ResolveAdaptive's anchors with a larger disc (kept between tiles)
    std::vector<int> spacings_;     // ResolveAdaptive's measured distances of the anchors on the tile
    int dirtyMinX_ = 0, dirtyMaxX_ = -1, dirtyMinY_ = 0, dirtyMaxY_ = -1;
    size_t points_ = 0;
};

}  // namespace ddbt::copc::tiler
