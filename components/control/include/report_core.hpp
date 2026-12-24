#pragma once
// Text for Cmd::Log packets. NO ESP-IDF includes, so test/host_tests.cpp runs it on a PC.
//
// A LogBody carries 24 bytes of text and no terminator (len says how much is valid), so
// messages have to be short: "armed", "arm refused: no link", "unsupported cmd 5/1".

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "protocol.hpp"

namespace report {

// printf-style text into a LogBody. Anything past 24 bytes is cut; len is what was kept and
// the unused tail is zeroed.
inline cmd::LogBody make_body_v(const char *fmt, va_list ap)
{
    cmd::LogBody b{};
    char tmp[sizeof(b.text) + 1];
    const int n = std::vsnprintf(tmp, sizeof(tmp), fmt, ap);
    const size_t len = n < 0 ? 0 : std::min(static_cast<size_t>(n), sizeof(b.text));
    std::memcpy(b.text, tmp, len);
    b.len = static_cast<uint8_t>(len);
    return b;
}

inline cmd::LogBody make_body(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
inline cmd::LogBody make_body(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const cmd::LogBody b = make_body_v(fmt, ap);
    va_end(ap);
    return b;
}

}  // namespace report
