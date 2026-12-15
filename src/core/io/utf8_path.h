// SPDX-License-Identifier: MPL-2.0
#pragma once

// Paths of the C API are UTF-8 on every OS: std::filesystem reads a std::string in the narrow code page on Windows, so
// a path goes through std::u8string to and from std::filesystem.

#include <filesystem>
#include <string>
#include <system_error>

namespace ddbt::io {

inline std::filesystem::path U8Path(const std::string& utf8) {
    return std::filesystem::path(std::u8string(utf8.begin(), utf8.end()));
}

inline std::string Utf8Of(const std::filesystem::path& p) {
    const std::u8string u = p.u8string();
    return std::string(u.begin(), u.end());
}

// The absolute path with "." / ".." and symbolic links resolved (the path as given when that fails).
inline std::string CanonicalOf(const std::string& utf8) {
    std::error_code ec;
    const std::filesystem::path abs = std::filesystem::absolute(U8Path(utf8), ec);
    if (ec) return utf8;
    const std::filesystem::path canon = std::filesystem::weakly_canonical(abs, ec);
    return ec ? utf8 : Utf8Of(canon);
}

// Whether two paths name the same file: the same canonical path, or (both existing) the same file through a link.
inline bool SameFile(const std::string& a, const std::string& b) {
    if (CanonicalOf(a) == CanonicalOf(b)) return true;
    std::error_code ec;
    return std::filesystem::equivalent(U8Path(a), U8Path(b), ec);  // false when either does not exist
}

}  // namespace ddbt::io
