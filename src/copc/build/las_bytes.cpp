// SPDX-License-Identifier: MPL-2.0
#include "copc/build/las_bytes.h"

#include <exception>

#include "copc/las/las_header.h"
#include "copc/las/point_format.h"
#include "copc/copc/hierarchy.h"

namespace ddbt::copc::build {

void AppendVlrHeader(ByteWriter& b, std::string_view user, uint16_t record, uint16_t length, std::string_view description) {
    b.Put<uint16_t>(0);
    b.PutStr(user, 16);
    b.Put<uint16_t>(record);
    b.Put<uint16_t>(length);
    b.PutStr(description, 32);
}

void AppendEvlrHeader(ByteWriter& b, std::string_view user, uint16_t record, uint64_t length, std::string_view description) {
    b.Put<uint16_t>(0);
    b.PutStr(user, 16);
    b.Put<uint16_t>(record);
    b.Put<uint64_t>(length);
    b.PutStr(description, 32);
}

std::vector<uint8_t> LazVlrPayload(int format, uint16_t extraBytes) {
    ByteWriter b;
    b.Put<uint16_t>(3);  // layered chunked
    b.Put<uint16_t>(0);  // arithmetic coder
    b.Put<uint8_t>(3);
    b.Put<uint8_t>(4);
    b.Put<uint16_t>(3);
    b.Put<uint32_t>(0);              // options
    b.Put<uint32_t>(0xFFFFFFFFu);    // variable-size chunks
    b.Put<int64_t>(-1);              // special EVLRs: none
    b.Put<int64_t>(-1);
    const uint16_t items = static_cast<uint16_t>(1 + (format >= 7 ? 1 : 0) + (extraBytes ? 1 : 0));
    b.Put<uint16_t>(items);
    b.Put<uint16_t>(10);  // POINT14
    b.Put<uint16_t>(30);
    b.Put<uint16_t>(3);
    if (format == 7) {
        b.Put<uint16_t>(11);  // RGB14
        b.Put<uint16_t>(6);
        b.Put<uint16_t>(3);
    } else if (format == 8) {
        b.Put<uint16_t>(12);  // RGBNIR14
        b.Put<uint16_t>(8);
        b.Put<uint16_t>(3);
    }
    if (extraBytes) {
        b.Put<uint16_t>(14);  // BYTE14
        b.Put<uint16_t>(extraBytes);
        b.Put<uint16_t>(3);
    }
    return std::move(b.v);
}

void AppendLazVlr(ByteWriter& b, int format, uint16_t extraBytes) {
    const std::vector<uint8_t> laz = LazVlrPayload(format, extraBytes);
    AppendVlrHeader(b, "laszip encoded", 22204, static_cast<uint16_t>(laz.size()), "lazperf variant");
    b.PutRaw(laz.data(), laz.size());
}

void PointExtent::Bounds(const std::array<double, 3>& scale, const std::array<double, 3>& offset,
                         std::array<double, 3>& min, std::array<double, 3>& max) const noexcept {
    for (size_t a = 0; a < 3; ++a) {
        const double lo = MulAddUnfused(minI[a], scale[a], offset[a]);
        const double hi = MulAddUnfused(maxI[a], scale[a], offset[a]);
        min[a] = std::min(lo, hi);
        max[a] = std::max(lo, hi);
    }
}

std::vector<uint8_t> Las14HeaderBytes(const Las14Header& f) {
    ByteWriter h;
    h.PutStr("LASF", 4);
    h.Put<uint16_t>(f.fileSourceId);
    h.Put<uint16_t>(f.globalEncoding);
    h.PutRaw(f.projectId.data(), 16);
    h.Put<uint8_t>(1);
    h.Put<uint8_t>(4);
    h.PutStr(f.systemId, 32);
    h.PutStr(f.software, 32);
    h.Put<uint16_t>(f.creationDoy);
    h.Put<uint16_t>(f.creationYear);
    h.Put<uint16_t>(static_cast<uint16_t>(las::kHeaderSize14));
    h.Put<uint32_t>(f.pointDataOffset);
    h.Put<uint32_t>(f.vlrCount);
    h.Put<uint8_t>(static_cast<uint8_t>(f.format | 0x80));
    h.Put<uint16_t>(static_cast<uint16_t>(las::BaseRecordSize(f.format) + f.extraBytes));
    h.Put<uint32_t>(0);  // legacy count: 0 for formats 6-10
    for (int i = 0; i < 5; ++i) h.Put<uint32_t>(0);
    for (size_t a = 0; a < 3; ++a) h.Put<double>(f.scale[a]);
    for (size_t a = 0; a < 3; ++a) h.Put<double>(f.offset[a]);
    for (size_t a = 0; a < 3; ++a) {
        h.Put<double>(f.max[a]);
        h.Put<double>(f.min[a]);
    }
    h.Put<uint64_t>(0);  // waveform data
    h.Put<uint64_t>(f.evlrOffset);
    h.Put<uint32_t>(f.evlrCount);
    h.Put<uint64_t>(f.points);
    for (size_t i = 0; i < 15; ++i) h.Put<uint64_t>(f.pointsByReturn[i]);
    return std::move(h.v);
}

Status LazPointData::Begin(io::OutFile& out, uint64_t headerAndVlrBytes) {
    pointDataOffset_ = headerAndVlrBytes;
    return out.Append(std::vector<uint8_t>(headerAndVlrBytes + 8, 0));
}

Status LazPointData::Append(io::OutFile& out, uint32_t count, std::span<const uint8_t> chunk) {
    DDBT_TRY(out.Append(chunk));
    table_.push_back({count, chunk.size()});
    return Status();
}

Expected<std::vector<uint8_t>> LazPointData::TableBytes() const {
    ByteWriter b;
    b.Put<uint32_t>(0);
    b.Put<uint32_t>(static_cast<uint32_t>(table_.size()));
    try {
        const std::vector<uint8_t> body = laz::CompressChunkTable(table_, true);
        b.PutRaw(body.data(), body.size());
    } catch (const std::exception& e) {
        return InternalError(std::string("LAZ chunk table: ") + e.what());
    }
    return std::move(b.v);
}

Status LazPointData::Finish(io::OutFile& out, std::span<const uint8_t> table) {
    const uint64_t tableOffset = out.Tell();
    DDBT_TRY(out.Append(table));
    uint8_t to[8];
    StoreLE<uint64_t>(to, tableOffset);
    return out.WriteAt(pointDataOffset_, to);
}

}  // namespace ddbt::copc::build
