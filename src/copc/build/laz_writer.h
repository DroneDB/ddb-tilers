// SPDX-License-Identifier: MPL-2.0
//
// Writes a plain LAZ file (LAS 1.4, point format 6-8, layered LAZ with variable chunks) with the
// points of a COPC cut from it: no COPC info, no hierarchy, the same header fields and the same
// VLRs and EVLRs as the COPC (the LAZ VLR written again for the chunks it holds):
//
//   [header 375][VLRs][chunk table offset][chunks ...][chunk table][EVLRs]
//
// The header, with the point count, the bounds and the points by return of the points written, is
// written last and the file appears atomically (temporary + rename).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "copc/build/las_bytes.h"
#include "copc/copc/copc_file.h"
#include "core/util/status.h"

namespace ddbt::copc::build {

/// An EVLR of the source whose payload is copied to the output.
struct EvlrCopy {
    std::string user;
    uint16_t record = 0;
    std::string description;
    uint64_t dataOffset = 0;  // in the source
    uint64_t dataSize = 0;
};

/// Everything of the file that does not depend on the points written.
struct LazFileFields {
    Las14Header header;           // the point data offset, the counts, the bounds and the EVLR offset are set by the writer
    std::vector<uint8_t> vlrs;    // the VLR area: each record with its header
    uint32_t vlrCount = 0;
    std::vector<EvlrCopy> evlrs;  // written after the chunk table
    std::shared_ptr<const io::ByteSource> evlrSource;  // where the EVLR payloads are read
};

/// The fields of a LAZ file with the points of `copc`: its header fields (format, extra bytes, scale,
/// offset, global encoding, system identifier, generating software, creation date, file source and
/// project ids) and every VLR and EVLR of it but the COPC info, the COPC hierarchy and the LAZ VLR
/// (written again), whatever their kind: the CRS (WKT or GeoTIFF keys), the extra-bytes descriptors
/// as they are, the records of the host that made the file.
Expected<LazFileFields> LazFieldsOfCopc(const CopcFile& copc);

/// Whether the chunks of `copc` are chunks of the LAZ VLR that LazWriter writes (the same items
/// and options): such a chunk can be copied as it is.
bool ChunksFitLazWriter(const CopcFile& copc);

class LazWriter {
public:
    /// `maxBytes`: the file is refused (TooLarge) as soon as it holds more bytes than that.
    static Expected<std::unique_ptr<LazWriter>> Create(const std::string& path, LazFileFields fields,
                                                       std::optional<uint64_t> maxBytes = std::nullopt);
    ~LazWriter();

    /// Appends one chunk of `count` points. One thread at a time. TooLarge when the file passes `maxBytes`.
    Status AddChunk(uint32_t count, std::span<const uint8_t> chunk);

    /// Bytes written so far.
    uint64_t BytesWritten() const noexcept;

    /// Writes the chunk table, the EVLRs, the header and the VLRs and publishes the file, whose
    /// size (the whole of it) is checked against `maxBytes`. `extent`: the bounds and the returns
    /// of the points written.
    Status Finish(const PointExtent& extent, uint64_t* fileSize = nullptr);

private:
    LazWriter();
    struct State;
    std::unique_ptr<State> s_;
};

}  // namespace ddbt::copc::build
