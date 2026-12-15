// SPDX-License-Identifier: MPL-2.0
#include "copc/build/clip_volumes.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <string>

#include "core/util/endian.h"

namespace ddbt::copc::build {

namespace {

using Vec = std::array<double, 3>;

double Dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// The rule of the volumes for one point (relative to the centre of the box).
template <typename Box>
bool Inside(const Box& b, double x, double y, double z) {
    const double d[3] = {x - b.c[0], y - b.c[1], z - b.c[2]};
    for (size_t i = 0; i < 3; ++i) {
        const double t = d[0] * b.a[i][0] + d[1] * b.a[i][1] + d[2] * b.a[i][2];
        if (!(std::fabs(t) <= b.limit[i])) return false;
    }
    return true;
}

// The relative room kept on every separation test: the axes of a box are at right angles to
// within kRightAngle (of the product of their lengths), so the tests of a box that is not exactly
// a rectangular box stay on the safe side.
constexpr double kRightAngle = 1e-9;
constexpr double kSlack = 1e-8;
// A double carries 16 digits: a coordinate is known to this fraction of its magnitude, with room to spare.
constexpr double kRounding = 1e-12;

}  // namespace

Expected<ClipVolumes> ClipVolumes::Create(const std::vector<ClipBox>& boxes, ClipMatch match) {
    if (boxes.empty()) return InvalidArgument("boxes: at least one box is needed");
    if (boxes.size() > kMaxClipBoxes)
        return InvalidArgument("boxes: " + std::to_string(boxes.size()) + " boxes, at most " + std::to_string(kMaxClipBoxes));
    ClipVolumes v;
    v.match_ = match;
    for (size_t k = 0; k < boxes.size(); ++k) {
        const ClipBox& in = boxes[k];
        const std::string at = "boxes[" + std::to_string(k) + "]";
        Prepared p;
        p.c = in.center;
        p.a = in.axes;
        for (size_t i = 0; i < 3; ++i) {
            if (!std::isfinite(in.center[i])) return InvalidArgument(at + ".center: not a finite number");
            for (size_t j = 0; j < 3; ++j)
                if (!std::isfinite(in.axes[i][j])) return InvalidArgument(at + ".axes: not a finite number");
        }
        std::array<double, 3> length2{};
        for (size_t i = 0; i < 3; ++i) {
            length2[i] = Dot(in.axes[i], in.axes[i]);
            if (!std::isfinite(length2[i])) return InvalidArgument(at + ".axes: an edge is too long");
            if (!(length2[i] > 0)) return InvalidArgument(at + ".axes: an edge has no length");
            p.limit[i] = length2[i] / 2;
        }
        p.orthogonal = true;
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = i + 1; j < 3; ++j)
                if (std::fabs(Dot(in.axes[i], in.axes[j])) > kRightAngle * std::sqrt(length2[i] * length2[j]))
                    p.orthogonal = false;
        v.boxes_.push_back(p);
    }
    return v;
}

ClipOverlap ClipVolumes::Relate(const Prepared& b, const Box3& cube, double margin) {
    const Vec m = {(cube.minX + cube.maxX) / 2, (cube.minY + cube.maxY) / 2, (cube.minZ + cube.maxZ) / 2};
    // The cube is grown by the margin of the caller and by the rounding of the arithmetic, which
    // grows with the magnitude of the coordinates it subtracts.
    double magnitude = 0;
    for (size_t a = 0; a < 3; ++a) magnitude = std::max({magnitude, std::fabs(m[a]), std::fabs(b.c[a])});
    const double grow = margin + kRounding * magnitude;
    const Vec h = {(cube.maxX - cube.minX) / 2 + grow, (cube.maxY - cube.minY) / 2 + grow,
                   (cube.maxZ - cube.minZ) / 2 + grow};
    const Vec d = {m[0] - b.c[0], m[1] - b.c[1], m[2] - b.c[2]};
    auto separated = [&](double dist, double radius) { return std::fabs(dist) > radius * (1 + kSlack); };
    // The slab of each edge: the box is inside all three, whatever the angles between the edges.
    for (size_t i = 0; i < 3; ++i) {
        double radius = b.limit[i];
        for (size_t k = 0; k < 3; ++k) radius += h[k] * std::fabs(b.a[i][k]);
        if (separated(Dot(d, b.a[i]), radius)) return ClipOverlap::kNone;
    }
    if (b.orthogonal) {
        // The axes of the cube, then the axes at right angles to an edge of the cube and an edge of the box.
        for (size_t k = 0; k < 3; ++k) {
            double radius = h[k];
            for (size_t i = 0; i < 3; ++i) radius += std::fabs(b.a[i][k]) / 2;
            if (separated(d[k], radius)) return ClipOverlap::kNone;
        }
        for (size_t k = 0; k < 3; ++k) {
            for (size_t i = 0; i < 3; ++i) {
                const size_t u = (k + 1) % 3, w = (k + 2) % 3;
                Vec axis{};
                axis[u] = -b.a[i][w];
                axis[w] = b.a[i][u];  // the cross product of the cube axis k and the edge i, up to sign
                double radius = 0;
                for (size_t q = 0; q < 3; ++q) radius += h[q] * std::fabs(axis[q]) + std::fabs(Dot(b.a[q], axis)) / 2;
                if (separated(Dot(d, axis), radius)) return ClipOverlap::kNone;
            }
        }
    }
    // Every corner of the cube inside: the box is convex, so is every point of the cube.
    for (int corner = 0; corner < 8; ++corner) {
        const double x = m[0] + ((corner & 1) ? h[0] : -h[0]);
        const double y = m[1] + ((corner & 2) ? h[1] : -h[1]);
        const double z = m[2] + ((corner & 4) ? h[2] : -h[2]);
        if (!Inside(b, x, y, z)) return ClipOverlap::kPartial;
    }
    return ClipOverlap::kAll;
}

ClipOverlap ClipVolumes::Classify(const Box3& cube, double margin, uint64_t* partial) const {
    uint64_t mask = 0;
    size_t none = 0, all = 0;
    for (size_t k = 0; k < boxes_.size(); ++k) {
        switch (Relate(boxes_[k], cube, margin)) {
            case ClipOverlap::kNone: ++none; break;
            case ClipOverlap::kAll: ++all; break;
            case ClipOverlap::kPartial: mask |= uint64_t{1} << k; break;
        }
    }
    if (match_ == ClipMatch::kAny) {
        if (all > 0) return ClipOverlap::kAll;
        if (none == boxes_.size()) return ClipOverlap::kNone;
    } else {
        if (none > 0) return ClipOverlap::kNone;
        if (all == boxes_.size()) return ClipOverlap::kAll;
    }
    if (partial != nullptr) *partial = mask;
    return ClipOverlap::kPartial;
}

void ClipVolumes::Match(const uint8_t* records, size_t count, size_t recordSize, const std::array<double, 3>& scale,
                        const std::array<double, 3>& offset, uint64_t partial, uint8_t* matches) const {
    const bool any = match_ == ClipMatch::kAny;
    for (size_t n = 0; n < count; ++n) {
        const uint8_t* r = records + n * recordSize;
        const double x = MulAddUnfused(LoadLE<int32_t>(r), scale[0], offset[0]);
        const double y = MulAddUnfused(LoadLE<int32_t>(r + 4), scale[1], offset[1]);
        const double z = MulAddUnfused(LoadLE<int32_t>(r + 8), scale[2], offset[2]);
        bool result = !any;
        for (uint64_t rest = partial; rest != 0; rest &= rest - 1) {
            const size_t k = static_cast<size_t>(std::countr_zero(rest));
            if (Inside(boxes_[k], x, y, z) == any) {
                result = any;
                break;
            }
        }
        matches[n] = result ? 1 : 0;
    }
}

}  // namespace ddbt::copc::build
