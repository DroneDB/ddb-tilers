// SPDX-License-Identifier: MPL-2.0
#include "copc/build/laz_writer.h"

#include <algorithm>

#include "copc/las/las_header.h"

namespace ddbt::copc::build {

namespace {

constexpr size_t kCopyBlock = size_t{4} << 20;

// The COPC records that a plain LAZ file does not have, and the LAZ VLR, which it writes itself.
bool IsCopcRecord(const las::VlrRecord& r) { return r.Is("copc", 1) || r.Is("copc", 1000); }
bool IsLazRecord(const las::VlrRecord& r) { return r.Is("laszip encoded", 22204); }

Status TooLargeStatus(uint64_t limit) {
    return TooLarge("the file is larger than the limit of " + std::to_string(limit) + " bytes");
}

}  // namespace

Expected<LazFileFields> LazFieldsOfCopc(const CopcFile& copc) {
    const las::LasMetadata& meta = copc.metadata();
    const las::LasHeader& h = meta.header;
    LazFileFields f;
    Las14Header& out = f.header;
    out.fileSourceId = h.fileSourceId;
    out.globalEncoding = h.globalEncoding;
    out.projectId = h.projectId;
    out.systemId = h.systemIdentifier;
    out.software = h.generatingSoftware;
    out.creationDoy = h.creationDayOfYear;
    out.creationYear = h.creationYear;
    out.format = copc.pointFormat();
    out.extraBytes = static_cast<uint16_t>(copc.extraBytes());
    out.scale = h.scale;
    out.offset = h.offset;
    f.evlrSource = copc.sharedSource();

    ByteWriter vlrs;
    bool lazWritten = false;
    for (const las::VlrRecord& r : meta.vlrs) {
        if (IsCopcRecord(r)) continue;
        if (IsLazRecord(r)) {
            if (!lazWritten) AppendLazVlr(vlrs, out.format, out.extraBytes);
            lazWritten = true;
            ++f.vlrCount;
            continue;
        }
        std::vector<uint8_t> read;
        if (!r.payloadKept) {
            DDBT_ASSIGN_OR_RETURN(read, copc.source().ReadVector(r.dataOffset, static_cast<size_t>(r.dataSize)));
        }
        const std::vector<uint8_t>& payload = r.payloadKept ? r.payload : read;
        if (payload.size() > kMaxVlrPayload) return Corrupt("a VLR of " + std::to_string(payload.size()) + " bytes");
        AppendVlrHeader(vlrs, r.userId, r.recordId, static_cast<uint16_t>(payload.size()), r.description);
        vlrs.PutRaw(payload.data(), payload.size());
        ++f.vlrCount;
    }
    if (!lazWritten) {
        AppendLazVlr(vlrs, out.format, out.extraBytes);
        ++f.vlrCount;
    }
    f.vlrs = std::move(vlrs.v);

    for (const las::VlrRecord& r : meta.evlrs) {
        if (IsCopcRecord(r) || IsLazRecord(r)) continue;
        f.evlrs.push_back({r.userId, r.recordId, r.description, r.dataOffset, r.dataSize});
    }
    return f;
}

bool ChunksFitLazWriter(const CopcFile& copc) {
    const las::VlrRecord* laz = copc.metadata().FindVlr("laszip encoded", 22204);
    return laz != nullptr && laz->payloadKept &&
           laz->payload == LazVlrPayload(copc.pointFormat(), static_cast<uint16_t>(copc.extraBytes()));
}

struct LazWriter::State {
    LazFileFields f;
    std::optional<uint64_t> maxBytes;
    io::OutFile out;
    LazPointData data;
    uint64_t pointDataOffset = 0;
    uint64_t points = 0;
};

LazWriter::LazWriter() : s_(std::make_unique<State>()) {}
LazWriter::~LazWriter() = default;

Expected<std::unique_ptr<LazWriter>> LazWriter::Create(const std::string& path, LazFileFields fields,
                                                       std::optional<uint64_t> maxBytes) {
    std::unique_ptr<LazWriter> w(new LazWriter());
    State& s = *w->s_;
    s.f = std::move(fields);
    s.maxBytes = maxBytes;
    s.pointDataOffset = las::kHeaderSize14 + s.f.vlrs.size();
    if (s.pointDataOffset > UINT32_MAX) return OverflowError("the VLRs take more than a LAS header can address");
    DDBT_ASSIGN_OR_RETURN(s.out, io::OutFile::Create(path));
    DDBT_TRY(s.data.Begin(s.out, s.pointDataOffset));
    return w;
}

uint64_t LazWriter::BytesWritten() const noexcept { return s_->out.Tell(); }

Status LazWriter::AddChunk(uint32_t count, std::span<const uint8_t> chunk) {
    State& s = *s_;
    if (s.maxBytes && s.out.Tell() + chunk.size() > *s.maxBytes) return TooLargeStatus(*s.maxBytes);
    DDBT_TRY(s.data.Append(s.out, count, chunk));
    s.points += count;
    return Status();
}

Status LazWriter::Finish(const PointExtent& extent, uint64_t* fileSize) {
    State& s = *s_;
    DDBT_ASSIGN_OR_RETURN(const std::vector<uint8_t> table, s.data.TableBytes());
    uint64_t total = s.out.Tell() + table.size();
    for (const EvlrCopy& e : s.f.evlrs) total += las::kEvlrHeaderSize + e.dataSize;
    if (s.maxBytes && total > *s.maxBytes) return TooLargeStatus(*s.maxBytes);
    DDBT_TRY(s.data.Finish(s.out, table));

    const uint64_t evlrOffset = s.out.Tell();
    std::vector<uint8_t> block;
    for (const EvlrCopy& e : s.f.evlrs) {
        ByteWriter header;
        AppendEvlrHeader(header, e.user, e.record, e.dataSize, e.description);
        DDBT_TRY(s.out.Append(header.v));
        for (uint64_t done = 0; done < e.dataSize;) {
            const size_t n = static_cast<size_t>(std::min<uint64_t>(kCopyBlock, e.dataSize - done));
            block.resize(n);
            DDBT_TRY(s.f.evlrSource->Read(e.dataOffset + done, block));
            DDBT_TRY(s.out.Append(block));
            done += n;
        }
    }

    Las14Header h = s.f.header;
    h.pointDataOffset = static_cast<uint32_t>(s.pointDataOffset);
    h.vlrCount = s.f.vlrCount;
    extent.Bounds(h.scale, h.offset, h.min, h.max);
    h.evlrOffset = s.f.evlrs.empty() ? 0 : evlrOffset;
    h.evlrCount = static_cast<uint32_t>(s.f.evlrs.size());
    h.points = s.points;
    h.pointsByReturn = extent.byReturn;
    DDBT_TRY(s.out.WriteAt(0, Las14HeaderBytes(h)));
    DDBT_TRY(s.out.WriteAt(las::kHeaderSize14, s.f.vlrs));
    const uint64_t size = s.out.Size();
    DDBT_TRY(s.out.Finish());
    if (fileSize != nullptr) *fileSize = size;
    return Status();
}

}  // namespace ddbt::copc::build
