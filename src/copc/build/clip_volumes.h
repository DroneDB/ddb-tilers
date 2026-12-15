// SPDX-License-Identifier: MPL-2.0
//
// The volumes a point cloud is clipped with: boxes given by their centre and their three edge
// vectors, in the coordinates of the cloud (scaled, X * scale + offset).
//
// A point p is inside a box of centre c and edges a1, a2, a3 when |(p - c) . ai| <= |ai|^2 / 2 for
// each i, evaluated in double precision. With several boxes a point matches when it is inside at
// least one of them (kAny) or inside every one of them (kAll).
//
// Octree nodes are classified before their points are read: a node whose cube cannot hold a
// matching point (kNone) or whose every point matches (kAll) needs no per-point test, and the
// boxes that neither miss nor contain the cube are the only ones a point of the node is tested
// against. The classification is conservative: it never calls a cube kNone when one of its points
// matches, nor kAll when one of them does not (the cube is grown by a margin that covers the
// rounding of the arithmetic and the quantisation of the points).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "copc/copc/hierarchy.h"
#include "core/util/status.h"

namespace ddbt::copc::build {

/// The most boxes of a clip (one bit of a mask each).
inline constexpr size_t kMaxClipBoxes = 64;

struct ClipBox {
    std::array<double, 3> center{};
    std::array<std::array<double, 3>, 3> axes{};  // the three edges, full length
};

enum class ClipMatch : uint8_t {
    kAny,  // inside at least one box
    kAll,  // inside every box
};

/// How the points of a region meet the volumes.
enum class ClipOverlap : uint8_t {
    kNone,     // no point of the region matches
    kPartial,  // some may
    kAll,      // every point matches
};

class ClipVolumes {
public:
    /// InvalidArgument for no box, more than kMaxClipBoxes, a number that is not finite, or an
    /// edge that has no length (or whose square is not a finite number).
    static Expected<ClipVolumes> Create(const std::vector<ClipBox>& boxes, ClipMatch match);

    /// How the points inside `cube`, which may exceed it by `margin` on every side, meet the
    /// volumes. For kPartial, `partial` receives the boxes (bit i: box i) that a point has to be
    /// tested against: Match with it gives the answer for every point of the region.
    ClipOverlap Classify(const Box3& cube, double margin, uint64_t* partial) const;

    /// For `count` records of `recordSize` bytes (integer x, y, z first, little endian), scaled with
    /// `scale` and `offset`: matches[i] = 1 when the point matches the boxes of `partial` (with
    /// kAny, one of them; with kAll, every one).
    void Match(const uint8_t* records, size_t count, size_t recordSize, const std::array<double, 3>& scale,
               const std::array<double, 3>& offset, uint64_t partial, uint8_t* matches) const;

    size_t size() const noexcept { return boxes_.size(); }
    ClipMatch match() const noexcept { return match_; }

private:
    struct Prepared {
        std::array<double, 3> c{};
        std::array<std::array<double, 3>, 3> a{};
        std::array<double, 3> limit{};  // |ai|^2 / 2
        bool orthogonal = false;        // the edges are at right angles: the box is the parallelepiped they span
    };
    ClipVolumes() = default;
    static ClipOverlap Relate(const Prepared& b, const Box3& cube, double margin);

    std::vector<Prepared> boxes_;
    ClipMatch match_ = ClipMatch::kAny;
};

}  // namespace ddbt::copc::build
