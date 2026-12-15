// SPDX-License-Identifier: MPL-2.0
//
// Cuts a plain LAZ file out of a COPC: the points inside (or outside) a set of boxes, at full
// resolution (every node of the octree), with the point format, scale, offset, CRS and extra
// bytes of the COPC and a header that describes the points written.
//
// The nodes of the octree are classified against the boxes before they are read (ClipVolumes): a
// node that holds no point to keep is not decoded, a node whose points are all kept is copied as
// the chunk it is (only its coordinates and returns are decoded, for the header), and only a node
// that a box crosses is decoded, tested point by point and compressed again. A node that is
// decoded and holds a point outside its cube (a COPC of another writer may) is tested point by
// point against every box; when the header bounds leave the cube of the root, no node is left
// unread. Nodes are processed on several threads and their results are written in the order of
// the file, so the output is the same bytes whatever the number of threads.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "copc/build/clip_volumes.h"
#include "core/util/status.h"

namespace ddbt::copc::build {

struct ClipOptions {
    /// Keep the points inside the volumes (true) or the points that are not.
    bool keepInside = true;
    ClipMatch match = ClipMatch::kAny;
    std::vector<ClipBox> boxes;
    /// The file is refused (TooLarge, no file) when it would take more bytes than this.
    std::optional<uint64_t> maxBytes;
    /// Threads of the pass, the calling thread one of them; 0 = the shared pool.
    size_t threads = 0;
    /// Called on the calling thread before the pass and after each node, with the fraction of the
    /// points of the cloud read; false stops the clip (Cancelled, no file).
    std::function<bool(double fraction)> keepGoing;
};

struct ClipResult {
    uint64_t points = 0;        // written
    uint64_t sourcePoints = 0;  // in the COPC
    uint64_t bytes = 0;         // size of the file
};

/// What the pass did, node by node (tests).
struct ClipStats {
    uint64_t nodes = 0;    // data nodes of the COPC
    uint64_t skipped = 0;  // not decoded: no point of the node is kept
    uint64_t copied = 0;   // every point kept: the chunk copied, its coordinates and returns decoded
    uint64_t clipped = 0;  // decoded, tested point by point and compressed again (or, with chunks
                           // that the writer cannot copy, every node that has points to keep)
};

/// Writes `output` (a LAZ file, replaced whole or not at all). Errors: InvalidArgument for options
/// that are not valid; NotFound for an input that does not exist; Refused when no point would be
/// written ("No point of the cloud matches the clip volumes." for the points inside, "Every point of
/// the cloud matches the clip volumes: nothing is left to export." for the points outside) and when
/// the points outside would be every point of the cloud ("No point of the cloud matches the clip
/// volumes."); TooLarge past `maxBytes`; Cancelled; NoSpace when the disk is full.
Status ClipCopc(const std::string& input, const std::string& output, const ClipOptions& options,
                ClipResult* result = nullptr, ClipStats* stats = nullptr);

}  // namespace ddbt::copc::build
