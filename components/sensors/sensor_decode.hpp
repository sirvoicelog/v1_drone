#pragma once
// Pure decoding for the sensors component: byte-stream parsers and unit
// conversions. NO ESP-IDF includes, so tests/host_tests.cpp can run all of it on a PC.
// Hardware access and tasks live in sensors.cpp. Private header (not in include/).

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sensors.hpp"

namespace sensors {
namespace decode {

// ============================================================ JY901S IMU ====

constexpr size_t kJyPktLen = 11;

// Byte-stream parser: handles packets split across reads, verifies the checksum,
// and resyncs on garbage (a 0x55 inside a payload can't cause a false packet).
class JY901Parser {
public:
    bool feed(uint8_t b, uint8_t (&out)[kJyPktLen])
    {
        if (n_ == 0 && b != 0x55) return false;
        buf_[n_++] = b;
        if (n_ < kJyPktLen) return false;

        uint8_t sum = 0;
        for (size_t i = 0; i < kJyPktLen - 1; i++) sum += buf_[i];

        if (sum == buf_[kJyPktLen - 1]) {
            std::memcpy(out, buf_, kJyPktLen);
            n_ = 0;
            good_++;
            return true;
        }

        // Bad checksum: drop the false header and restart from the next 0x55, if any.
        bad_++;
        size_t k = 1;
        while (k < kJyPktLen && buf_[k] != 0x55) k++;
        n_ = kJyPktLen - k;
        if (n_ > 0) std::memmove(buf_, buf_ + k, n_);
        return false;
    }

    uint32_t good() const { return good_; }
    uint32_t bad()  const { return bad_; }

private:
    uint8_t  buf_[kJyPktLen] = {};
    size_t   n_    = 0;
    uint32_t good_ = 0;
    uint32_t bad_  = 0;
};

inline int16_t jy_raw(const uint8_t *p)
{
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}
inline float jy_axis(const uint8_t *p, float full_scale)
{
    return static_cast<float>(jy_raw(p)) / 32768.0f * full_scale;
}

// Apply one checksum-verified packet to `cur`. Returns true if it carried data we use.
inline bool jy_apply(const uint8_t (&pkt)[kJyPktLen], ImuData &cur, int64_t now_us)
{
    const uint8_t *d = &pkt[2];
    switch (pkt[1]) {
    case 0x51:  // acceleration -> m/s^2
        for (int a = 0; a < 3; a++) cur.acc[a]  = jy_axis(d + 2 * a, 16.0f) * 9.80665f;
        cur.acc_us = now_us;
        return true;
    case 0x52:  // angular velocity -> deg/s
        for (int a = 0; a < 3; a++) cur.gyro[a] = jy_axis(d + 2 * a, 2000.0f);
        cur.gyro_us = now_us;
        return true;
    case 0x53:  // roll / pitch / yaw -> deg
        for (int a = 0; a < 3; a++) cur.rpy[a]  = jy_axis(d + 2 * a, 180.0f);
        cur.rpy_us = now_us;
        return true;
    case 0x54:  // magnetic field -> raw counts
        for (int a = 0; a < 3; a++) cur.mag[a]  = jy_raw(d + 2 * a);
        return true;
    default:
        return false;   // time / quaternion etc. - not used
    }
}

// ================================================== MTF-02P (MSPv2 stream) ====

namespace msp {

constexpr uint16_t FN_RANGEFINDER = 0x1F01;  // u8 quality, i32 distance_mm
constexpr uint16_t FN_OPTIC_FLOW  = 0x1F02;  // u8 quality, i32 motionX, i32 motionY
constexpr size_t   MAX_PAYLOAD    = 32;

inline uint8_t crc8_dvb_s2(uint8_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0xD5) : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

template <typename T>
inline T read_le(const uint8_t *p)
{
    T v;
    std::memcpy(&v, p, sizeof(T));  // ESP32-S3 is little-endian
    return v;
}

struct Frame {
    uint16_t func;
    uint16_t size;
    uint8_t  payload[MAX_PAYLOAD];
};

class Parser {
public:
    bool feed(uint8_t b, Frame &out)
    {
        switch (state_) {
        case State::Dollar:
            if (b == '$') state_ = State::X;
            break;
        case State::X:
            state_ = (b == 'X') ? State::Dir : resync(b);
            break;
        case State::Dir:
            if (b == '<' || b == '>') { crc_ = 0; state_ = State::Flag; }
            else state_ = resync(b);
            break;
        case State::Flag:
            crc_ = crc8_dvb_s2(crc_, b);
            state_ = State::FnLo;
            break;
        case State::FnLo:
            crc_ = crc8_dvb_s2(crc_, b);
            func_ = b;
            state_ = State::FnHi;
            break;
        case State::FnHi:
            crc_ = crc8_dvb_s2(crc_, b);
            func_ |= static_cast<uint16_t>(b) << 8;
            state_ = State::SizeLo;
            break;
        case State::SizeLo:
            crc_ = crc8_dvb_s2(crc_, b);
            size_ = b;
            state_ = State::SizeHi;
            break;
        case State::SizeHi:
            crc_ = crc8_dvb_s2(crc_, b);
            size_ |= static_cast<uint16_t>(b) << 8;
            idx_ = 0;
            if (size_ > MAX_PAYLOAD) state_ = State::Dollar;
            else state_ = (size_ == 0) ? State::Crc : State::Payload;
            break;
        case State::Payload:
            crc_ = crc8_dvb_s2(crc_, b);
            payload_[idx_++] = b;
            if (idx_ >= size_) state_ = State::Crc;
            break;
        case State::Crc:
            state_ = State::Dollar;
            if (b == crc_) {
                out.func = func_;
                out.size = size_;
                std::memcpy(out.payload, payload_, size_);
                return true;
            }
            bad_crc_++;
            break;
        }
        return false;
    }

    uint32_t bad_crc() const { return bad_crc_; }

private:
    enum class State { Dollar, X, Dir, Flag, FnLo, FnHi, SizeLo, SizeHi, Payload, Crc };

    State resync(uint8_t b) { return (b == '$') ? State::X : State::Dollar; }

    State    state_ = State::Dollar;
    uint8_t  crc_ = 0;
    uint16_t func_ = 0, size_ = 0, idx_ = 0;
    uint8_t  payload_[MAX_PAYLOAD] = {};
    uint32_t bad_crc_ = 0;
};

}  // namespace msp

// Apply one verified frame to `cur`. Returns true if it was a frame we use.
inline bool flow_apply(const msp::Frame &f, FlowData &cur, int64_t now_us)
{
    if (f.func == msp::FN_RANGEFINDER && f.size == 5) {
        cur.range_q        = f.payload[0];
        cur.dist_mm        = msp::read_le<int32_t>(&f.payload[1]);
        cur.dist_update_us = now_us;
        return true;
    }
    if (f.func == msp::FN_OPTIC_FLOW && f.size == 9) {
        cur.flow_q = f.payload[0];
        cur.raw_x  = msp::read_le<int32_t>(&f.payload[1]);
        cur.raw_y  = msp::read_le<int32_t>(&f.payload[5]);

        // Assumed same scaling as Micolink: speed(cm/s) = motion * dist(m)
        const float dist_m = static_cast<float>(cur.dist_mm) / 1000.0f;
        const bool  dist_ok = cur.dist_mm > 0;
        cur.vx = dist_ok ? static_cast<float>(cur.raw_x) * dist_m : 0.0f;
        cur.vy = dist_ok ? static_cast<float>(cur.raw_y) * dist_m : 0.0f;
        cur.last_update_us = now_us;
        return true;
    }
    return false;
}

// ============================================================ VL53L5CX ====

// Keep only zones the sensor reports as valid (target_status 5 or 9); others -> 0.
inline void tof_zones(const uint8_t status[64], const int16_t dist_mm[64], uint16_t (&out)[64])
{
    for (int z = 0; z < 64; z++) {
        const bool ok = (status[z] == 5 || status[z] == 9) && dist_mm[z] > 0;
        out[z] = ok ? static_cast<uint16_t>(dist_mm[z]) : 0;
    }
}

// ================================================================ MCP3421 ====

// Big-endian `data_bytes` (2 or 3) holding a `bits`-bit two's-complement sample.
inline int32_t mcp3421_raw(const uint8_t *buf, int data_bytes, int bits)
{
    uint32_t u = 0;
    for (int i = 0; i < data_bytes; i++) u = (u << 8) | buf[i];
    u &= (1u << bits) - 1u;

    int32_t val = static_cast<int32_t>(u);
    if (u & (1u << (bits - 1))) val -= (1 << bits);
    return val;
}

// ================================================================ MCP9808 ====

// rx = {upper, lower} of the ambient-temperature register.
// 12-bit magnitude (0.0625 C/LSB) plus a sign flag in bit 4 of the upper byte.
inline float mcp9808_celsius(const uint8_t rx[2])
{
    const bool negative = (rx[0] & 0x10) != 0;
    const int  raw      = ((rx[0] & 0x0F) << 8) | rx[1];

    float t = static_cast<float>(raw) * 0.0625f;
    if (negative) t -= 256.0f;      // two's complement: -0.25 C reads back as 255.75
    return t;
}

}  // namespace decode
}  // namespace sensors
