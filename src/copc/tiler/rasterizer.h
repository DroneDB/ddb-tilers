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

#include <array>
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

/// The spacing of the cloud at a zoom, in pixels, place by place (copc::tiler::Cloud::Spacings):
/// samples every `step` pixels of the zoom's global pixel grid, so that a tile and the tiles next to
/// it (and the 512 px tile of the zoom below over the same pixels) read the same sample at the same
/// place. An anchor takes the nearest sample; `uniform` everywhere when there is none (step 0).
struct SpacingField {
    double uniform = 0;
    int step = 0;
    int64_t originX = 0, originY = 0;  // the global pixel of buffer pixel (0, 0)
    int64_t firstX = 0, firstY = 0;    // the global sample (global pixel / step) of values[0]
    int nx = 0, ny = 0;
    std::vector<double> values;        // ny rows of nx samples

    double At(int x, int y) const noexcept;
};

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

    /// An outlier is a stray point, drawn at kRadius instead of the large disc its distance would
    /// give: a uniform blot beside a tree, in a gap of a canopy, beside the cloud. ResolveAdaptive
    /// (DemoteOutliers) takes as one:
    ///  - a candidate: an anchor whose kNeighbours-th nearest anchor is more than kOutlierSpacingRatio
    ///    times the spacing of its place away (OutlierLimitSquared). A place where at least half the
    ///    anchors around draw the 13-pixel disc is dense; elsewhere the spacing is the cloud's where the
    ///    point is (copc::tiler::Cloud::Spacings, sampled on the global pixel grid of the zoom);
    ///  - in a small group: the anchors with a larger disc are linked into groups, two when each is
    ///    within the other's distance; a group of fewer than kStrayGroup anchors is always strays (a
    ///    lone point or a few do not fill the gap they are in: it stays empty around a blot), and a
    ///    larger one is strays when it spans no more than twice its widest distance (one blot) and no
    ///    anchor with a larger disc of another group is on one of the four sides of the box its
    ///    anchors were measured in (AdaptiveSearch): a clump beside the cloud, not a sparse surface.
    /// Every threshold is the cloud's own: the spacing of the place, the distance of the point and of
    /// the points around it, and kNeighbours. Nothing is the tile's: every tile of a zoom reads the
    /// same spacing at the same place and the same anchors around a point, so tiles agree along their
    /// edges (the median of each tile, which ddb-tilers 0.16.1 took, did not).
    ///
    /// A point whose kNeighbours-th neighbour is kOutlierSpacingRatio spacings away has
    /// kOutlierSpacingRatio^2 (16) times fewer points around it than its place of the cloud: what the
    /// eye takes for a point apart from it. The group and the sides tell a stray from a sparse part,
    /// so the ratio only sets which anchors are asked. The rule was measured on 19 clouds (ODM and
    /// other photogrammetry, airborne lidar of four providers, a street scan, a DTM and a DSM, water)
    /// against the rule of 0.16.1: bench/outliers (README.md there).
    static constexpr double kOutlierSpacingRatio = 4.0;
    /// The squared distance above which an anchor is a candidate, for the spacing of the cloud where
    /// it is (pixels): kOutlierSpacingRatio^2 x that spacing^2, the spacing taken as at least
    /// kGaplessSpacing (where the points draw without gaps, its anchors all have the 13-pixel disc,
    /// and the limit is that of such a dense place).
    static double OutlierLimitSquared(double spacing) noexcept;
    /// The size from which a group is a sparse part of the cloud and not a clump of strays (unless it
    /// is a clump by its span). A candidate's own distance holds kNeighbours other anchors, so a group
    /// of kNeighbours + 1 can be the candidate and its neighbours and nothing beyond them (points over
    /// a tree); a surface, however sparse, goes on beyond the neighbours of any of its points and
    /// links into a larger group. Derived from kNeighbours, not measured.
    static constexpr int kStrayGroup = kNeighbours + 2;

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
    /// (kOutlierSpacingRatio, kStrayGroup) keep the 13-pixel disc; `spacing` is the spacing of the
    /// cloud at the zoom in pixels where each anchor is (0: a cloud whose points draw without
    /// gaps), the cloud's and not the tile's, so that tiles agree along their edges. Needs Pad() >=
    /// AdaptivePad(maxRadius) for tiles that join their neighbours.
    size_t ResolveAdaptive(uint8_t* rgba, int maxRadius, const SpacingField& spacing);
    /// ResolveAdaptive with the same spacing everywhere
    size_t ResolveAdaptive(uint8_t* rgba, int maxRadius, double spacing = 0);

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
    void CountAnchors();
    void SumCounts(std::vector<uint32_t>& counts) const;  // 0/1 per cell of the rectangle: turns it into the table
    // dense_: the same table for the anchors that draw the 13-pixel disc (more than kNeighbours others
    // in the 5 x 5 box around), and the count of a table in a box
    void CountDense();
    int CountIn(const std::vector<uint32_t>& counts, int x0, int y0, int x1, int y1) const noexcept;
    // Gives the anchors of wide_ that are strays (kthSquared above the limit of the spacing where
    // they are, in a group of fewer than kStrayGroup such anchors) the radius kRadius.
    void DemoteOutliers(const SpacingField& spacing);
    // Whether anchors other than those of its group (root groupRoot) are on every side of anchor i of
    // wide_, within the box of its distance: a point inside the cloud, not beside it
    template <typename Root>
    bool Enclosed(size_t i, size_t groupRoot, const Root& root) const;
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
    std::vector<uint32_t> dense_;   // the same size: CountDense
    std::vector<WideDisc> wide_;    // ResolveAdaptive's anchors with a larger disc (kept between tiles)
    std::vector<size_t> group_;     // DemoteOutliers: the union-find parent of each anchor of wide_
    std::vector<size_t> byX_;       // DemoteOutliers: the indices of wide_, by x
    std::vector<uint8_t> candidate_;  // DemoteOutliers: whether each anchor of wide_ is beyond the limit
    std::vector<int> groupSize_;    // DemoteOutliers: the size of each group, on its root
    int search_ = 0;                // ResolveAdaptive: AdaptiveSearch(maxRadius)
    std::vector<std::array<int, 5>> extent_;  // DemoteOutliers: min x, min y, max x, max y, widest distance squared
    int dirtyMinX_ = 0, dirtyMaxX_ = -1, dirtyMinY_ = 0, dirtyMaxY_ = -1;
    size_t points_ = 0;
};

}  // namespace ddbt::copc::tiler
