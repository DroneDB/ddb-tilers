// SPDX-License-Identifier: MPL-2.0
#pragma once

// The peak resident memory of the test process, for tests that bound what an operation adds to it,
// and whether this build can measure it: a sanitizer's allocator and shadow memory (AddressSanitizer,
// ThreadSanitizer, MemorySanitizer) raise the peak several times over, so a bound that holds in a
// release build fails there for no fault of the code. Such a test skips with PeakMemoryUnmeasurable().

#include <fstream>
#include <optional>
#include <string>

namespace ddbt::test {

/// The sanitizer this build runs under (one of those that raise the memory of the process), or
/// nullptr. GCC defines __SANITIZE_ADDRESS__ / __SANITIZE_THREAD__, Clang answers __has_feature.
inline const char* MemorySanitizerOfBuild() {
#if defined(__SANITIZE_THREAD__)
    return "ThreadSanitizer";
#elif defined(__SANITIZE_ADDRESS__)
    return "AddressSanitizer";
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
    return "ThreadSanitizer";
#elif __has_feature(address_sanitizer)
    return "AddressSanitizer";
#elif __has_feature(memory_sanitizer)
    return "MemorySanitizer";
#else
    return nullptr;
#endif
#else
    return nullptr;
#endif
}

/// The peak resident memory of the process (VmHWM, KiB): Linux only, -1 elsewhere.
inline long PeakKib() {
    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line))
        if (line.rfind("VmHWM:", 0) == 0) return std::stol(line.substr(6));
    return -1;
}

/// The peak resident memory of the process (VmHWM, KiB) after it is reset to the current one: Linux
/// only, -1 elsewhere.
inline long ResetPeakKib() {
#ifdef __linux__
    std::ofstream("/proc/self/clear_refs") << "5";
#endif
    return PeakKib();
}

/// Why this build cannot bound the peak memory of the process (no peak to read, or a sanitizer that
/// inflates it), or nothing when it can: GTEST_SKIP() << *reason.
inline std::optional<std::string> PeakMemoryUnmeasurable() {
    if (const char* sanitizer = MemorySanitizerOfBuild())
        return std::string("the peak memory is not that of a release build under ") + sanitizer;
    if (PeakKib() < 0) return std::string("the peak memory of the process is read on Linux");
    return std::nullopt;
}

}  // namespace ddbt::test
