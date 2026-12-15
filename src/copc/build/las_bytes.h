// SPDX-License-Identifier: MPL-2.0
//
// The bytes every writer of LAS 1.4 point data in LAZ (point formats 6-8, layered chunks of
// variable size) puts in its file, shared by the COPC writer and the plain LAZ writer:
//
//   [header 375][VLRs][chunk table offset 8][chunks ...][chunk table][EVLRs]
//
// The VLR and EVLR headers, the LAZ VLR, the public header block, the chunk table and the
// extent of the points that the header reports (minimum, maximum, points by return).
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "copc/laz/chunk_decoder.h"
#include "core/io/out_file.h"
#include "core/util/endian.h"
#include "core/util/status.h"

namespace ddbt::copc::build {

/// The largest payload of a VLR (its record length is 16 bits).
inline constexpr size_t kMaxVlrPayload = 65535;

/// Little-endian bytes appended in order.
class ByteWriter {
public:
    std::vector<uint8_t> v;
    template <typename T>
    void Put(T x) {
        const size_t n = v.size();
        v.resize(n + sizeof(T));
        StoreLE<T>(v.data() + n, x);
    }
    /// `s` cut or padded with NULs to `width` bytes.
    void PutStr(std::string_view s, size_t width) {
        const size_t n = v.size();
        v.resize(n + width, 0);
        std::memcpy(v.data() + n, s.data(), std::min(s.size(), width));
    }
    void PutRaw(const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        v.insert(v.end(), b, b + n);
    }
};

/// The 54 bytes that start a VLR whose payload has `length` bytes.
void AppendVlrHeader(ByteWriter& b, std::string_view user, uint16_t record, uint16_t length, std::string_view description);
/// The 60 bytes that start an EVLR whose payload has `length` bytes.
void AppendEvlrHeader(ByteWriter& b, std::string_view user, uint16_t record, uint64_t length, std::string_view description);

/// The payload of the LAZ VLR of point format `format` (6-8) with `extraBytes` per record: layered
/// chunks of variable size, the items of the point, the colour and the extra bytes.
std::vector<uint8_t> LazVlrPayload(int format, uint16_t extraBytes);
/// The LAZ VLR itself, header and payload.
void AppendLazVlr(ByteWriter& b, int format, uint16_t extraBytes);

/// The bounds and the returns of the points of a file, as its header reports them: the extent of
/// the integer coordinates, then the bounds of their scaled values.
struct PointExtent {
    std::array<int32_t, 3> minI{INT32_MAX, INT32_MAX, INT32_MAX};
    std::array<int32_t, 3> maxI{INT32_MIN, INT32_MIN, INT32_MIN};
    std::array<uint64_t, 15> byReturn{};

    /// Adds the point with these integer coordinates and this returns byte (the return number
    /// is its low 4 bits; a return number of 0 is counted nowhere).
    void Add(int32_t x, int32_t y, int32_t z, uint8_t returns) noexcept {
        const int32_t c[3] = {x, y, z};
        for (size_t a = 0; a < 3; ++a) {
            minI[a] = std::min(minI[a], c[a]);
            maxI[a] = std::max(maxI[a], c[a]);
        }
        const uint8_t rn = returns & 0x0F;
        if (rn >= 1) ++byReturn[rn - 1];
    }
    /// Adds a record of point format 6-10 (x, y, z at 0, 4, 8; the returns byte at 14).
    void AddRecord(const uint8_t* record) noexcept {
        Add(LoadLE<int32_t>(record), LoadLE<int32_t>(record + 4), LoadLE<int32_t>(record + 8), record[14]);
    }
    void Merge(const PointExtent& o) noexcept {
        for (size_t a = 0; a < 3; ++a) {
            minI[a] = std::min(minI[a], o.minI[a]);
            maxI[a] = std::max(maxI[a], o.maxI[a]);
        }
        for (size_t i = 0; i < 15; ++i) byReturn[i] += o.byReturn[i];
    }
    /// The bounds of the scaled coordinates (int * scale + offset, never fused), lowest first.
    void Bounds(const std::array<double, 3>& scale, const std::array<double, 3>& offset, std::array<double, 3>& min,
                std::array<double, 3>& max) const noexcept;
};

/// The fields of the LAS 1.4 public header block (375 bytes) of a file of point format 6-8.
struct Las14Header {
    uint16_t fileSourceId = 0;
    uint16_t globalEncoding = 0;
    std::array<uint8_t, 16> projectId{};
    std::string systemId;
    std::string software;
    uint16_t creationDoy = 0;
    uint16_t creationYear = 0;
    uint32_t pointDataOffset = 0;
    uint32_t vlrCount = 0;
    int format = 6;
    uint16_t extraBytes = 0;
    std::array<double, 3> scale{0.01, 0.01, 0.01};
    std::array<double, 3> offset{0, 0, 0};
    std::array<double, 3> min{}, max{};
    uint64_t evlrOffset = 0;
    uint32_t evlrCount = 0;
    uint64_t points = 0;
    std::array<uint64_t, 15> pointsByReturn{};
};

/// The header block: LAS 1.4, compressed point format, the legacy point counts 0.
std::vector<uint8_t> Las14HeaderBytes(const Las14Header& h);

/// The chunks a LAZ file holds, from the first byte after the VLRs: the table that follows them
/// and the offset to it stored before the first chunk.
class LazPointData {
public:
    /// Appends the zeros that hold the header and the VLRs (`headerAndVlrBytes`) and the chunk table offset.
    Status Begin(io::OutFile& out, uint64_t headerAndVlrBytes);
    /// Appends a chunk of `count` points.
    Status Append(io::OutFile& out, uint32_t count, std::span<const uint8_t> chunk);
    /// The chunk table: its version, the chunk count and the compressed entries.
    Expected<std::vector<uint8_t>> TableBytes() const;
    /// Appends `table` (TableBytes) and patches the offset to it.
    Status Finish(io::OutFile& out, std::span<const uint8_t> table);
    uint64_t chunks() const noexcept { return table_.size(); }

private:
    uint64_t pointDataOffset_ = 0;
    std::vector<laz::ChunkTableEntry> table_;
};

}  // namespace ddbt::copc::build
