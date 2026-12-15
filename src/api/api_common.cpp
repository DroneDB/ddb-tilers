// SPDX-License-Identifier: MPL-2.0
#include "api/api_common.h"

#include <cctype>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <system_error>

#include "core/io/remote_source.h"
#include "core/util/last_error.h"

namespace ddbt::api {

ddbtErr Fail(ddbtErr code, const std::string& message) {
    SetLastError(message);
    return code;
}

bool IsEmpty(const char* s) noexcept { return s == nullptr || *s == '\0'; }

bool NullOrBlank(const char* s) noexcept {
    if (s == nullptr) return true;
    for (; *s; ++s)
        if (!std::isspace(static_cast<unsigned char>(*s))) return false;
    return true;
}

ddbtErr CodeOf(cog::tiler::TileErrorCode code) noexcept {
    using cog::tiler::TileErrorCode;
    switch (code) {
        case TileErrorCode::kInvalidArgs: return DDBT_ERR_INVALIDARGS;
        case TileErrorCode::kRefused: return DDBT_ERR_REFUSED;
        case TileErrorCode::kNotFound: return DDBT_ERR_NOTFOUND;
        case TileErrorCode::kNotImplemented: return DDBT_ERR_NOT_IMPLEMENTED;
        case TileErrorCode::kCanceled: return DDBT_ERR_CANCELED;
        case TileErrorCode::kException: break;
    }
    return DDBT_ERR_EXCEPTION;
}

ddbtErr CodeOf(const Status& status) noexcept {
    switch (status.code()) {
        case StatusCode::kInvalidArgument: return DDBT_ERR_INVALIDARGS;
        case StatusCode::kNotFound: return DDBT_ERR_NOTFOUND;
        case StatusCode::kUnsupported: return DDBT_ERR_NOT_IMPLEMENTED;
        case StatusCode::kCancelled: return DDBT_ERR_CANCELED;
        case StatusCode::kNoSpace: return DDBT_ERR_NO_SPACE;
        case StatusCode::kRefused: return DDBT_ERR_REFUSED;
        case StatusCode::kTooLarge: return DDBT_ERR_TOO_LARGE;
        default: return DDBT_ERR_EXCEPTION;
    }
}

bool PathExists(const std::string& utf8Path) {
    std::error_code ec;
    return std::filesystem::exists(std::filesystem::path(std::u8string(utf8Path.begin(), utf8Path.end())), ec);
}

ddbtErr CopyOut(const std::string& text, char** out) {
    char* buf = static_cast<char*>(std::malloc(text.size() + 1));
    if (buf == nullptr) return Fail(DDBT_ERR_EXCEPTION, "Out of memory");
    std::memcpy(buf, text.c_str(), text.size() + 1);
    *out = buf;
    return DDBT_ERR_NONE;
}

encode::TileFormat ParseFormat(const char* outputFormat) {
    const std::string f = outputFormat != nullptr ? outputFormat : "";
    const auto parsed = encode::ParseTileFormat(f);
    if (!parsed) cog::tiler::FailInvalid("Unsupported image format: " + f);
    return *parsed;
}

namespace {

bool IsRemote(const std::string& path) {
    const auto starts = [&](const char* p) {
        const size_t n = std::strlen(p);
        if (path.size() < n) return false;
        for (size_t i = 0; i < n; ++i)
            if (std::tolower(static_cast<unsigned char>(path[i])) != p[i]) return false;
        return true;
    };
    return starts("http://") || starts("https://") || starts("s3://") || starts("/vsi");
}

[[noreturn]] void FailRemote(const std::string& path) {
    throw cog::tiler::TileError(cog::tiler::TileErrorCode::kNotImplemented, "Remote inputs are not supported yet: " + path);
}

}  // namespace

void RequireLocal(const std::string& path) {
    if (IsRemote(path)) FailRemote(path);
}

void RequireLocalOrUrl(const std::string& path) {
    if (IsRemote(path) && !io::IsRemotePath(path)) FailRemote(path);
}

namespace {

using cog::tiff::SampleType;
constexpr SampleType kGdalTypes[] = {SampleType::kU8,  SampleType::kI8,  SampleType::kU16, SampleType::kI16,
                                     SampleType::kU32, SampleType::kI32, SampleType::kU64, SampleType::kI64,
                                     SampleType::kF16, SampleType::kF32, SampleType::kF64};

}  // namespace

const char* GdalTypeName(SampleType t) noexcept {
    switch (t) {
        case SampleType::kU8: return "Byte";
        case SampleType::kI8: return "Int8";
        case SampleType::kU16: return "UInt16";
        case SampleType::kI16: return "Int16";
        case SampleType::kU32: return "UInt32";
        case SampleType::kI32: return "Int32";
        case SampleType::kU64: return "UInt64";
        case SampleType::kI64: return "Int64";
        case SampleType::kF16: return "Float16";
        case SampleType::kF32: return "Float32";
        case SampleType::kF64: return "Float64";
        default: return "Unknown";
    }
}

std::optional<SampleType> SampleTypeOfGdalName(std::string_view name) noexcept {
    for (const SampleType t : kGdalTypes)
        if (name == GdalTypeName(t)) return t;
    return std::nullopt;
}

cog::tiler::json::Value ColorTableJson(const std::vector<std::array<uint8_t, 4>>& table) {
    namespace json = cog::tiler::json;
    json::Value t = json::Array();
    for (const auto& c : table) {
        json::Value entry = json::Array();
        for (const uint8_t v : c) entry.arr.push_back(json::Unsigned(v));
        t.arr.push_back(std::move(entry));
    }
    return t;
}

}  // namespace ddbt::api
