#pragma once
// Pure parts of the telemetry component: sensors:: snapshot -> wire body
// conversion, and the stream scheduler. NO ESP-IDF includes, so
// tests/host_tests.cpp can run all of it on a PC. Private header (not in include/).

#include <cstddef>
#include <cstdint>

#include "protocol.hpp"
#include "sensors.hpp"

namespace telem {

// Drone uptime in ms of the SAMPLE (not of the send), so the receiver can see staleness.
inline uint32_t to_ms(int64_t us) { return us > 0 ? static_cast<uint32_t>(us / 1000) : 0; }

// The sensors:: structs are NOT wire formats (different size and layout), and
// cmd::build() refuses any body whose size doesn't match (cmd, sub). Convert first.
// Element-wise copies: the wire bodies are packed, so no pointers into them.

inline cmd::ImuBody to_body(const sensors::ImuData &d)
{
    cmd::ImuBody b{};
    b.t_ms = to_ms(d.last_update_us);
    for (int i = 0; i < 3; i++) {
        b.acc[i]  = d.acc[i];
        b.gyro[i] = d.gyro[i];
        b.rpy[i]  = d.rpy[i];
    }
    return b;
}

inline cmd::FlowBody to_body(const sensors::FlowData &d)
{
    cmd::FlowBody b{};
    b.t_ms    = to_ms(d.last_update_us);
    b.dist_mm = d.dist_mm;
    b.range_q = d.range_q;
    b.flow_q  = d.flow_q;
    b.vx      = d.vx;
    b.vy      = d.vy;
    return b;
}

inline cmd::TofBody to_body(const sensors::TofData &d)
{
    cmd::TofBody b{};
    b.t_ms = to_ms(d.last_update_us);
    for (int i = 0; i < 64; i++) b.mm[i] = d.mm[i];   // 0 = invalid zone (already filtered by sensors)
    return b;
}

inline cmd::ScalarBody to_body(const sensors::BatteryData &d)
{
    cmd::ScalarBody b{};
    b.t_ms  = to_ms(d.last_update_us);
    b.value = d.pack_volts;                           // volts, pack (not the ADC pin)
    return b;
}

inline cmd::ScalarBody to_body(const sensors::TempData &d)
{
    cmd::ScalarBody b{};
    b.t_ms  = to_ms(d.last_update_us);
    b.value = d.celsius;
    return b;
}

// Periodic streams. Each has its own period and a start offset (stagger), so they
// don't all fire in the same tick.
class Schedule {
public:
    static constexpr size_t kMax = 8;

    bool add(cmd::SensorType t, uint32_t period_ms, uint32_t offset_ms, int64_t start_us)
    {
        if (n_ >= kMax || period_ms == 0) return false;
        e_[n_++] = Entry{t, static_cast<int64_t>(period_ms) * 1000,
                         start_us + static_cast<int64_t>(offset_ms) * 1000};
        return true;
    }

    // Calls fn(type) for every stream that is due at now_us and advances it.
    // Returns when the next stream is due (INT64_MAX if there are none).
    // A stream that fell behind (task was starved) skips ahead rather than
    // sending a burst of back-to-back samples.
    template <typename F>
    int64_t run_due(int64_t now_us, F &&fn)
    {
        int64_t wake = INT64_MAX;
        for (size_t i = 0; i < n_; i++) {
            Entry &x = e_[i];
            if (now_us >= x.next_us) {
                fn(x.type);
                x.next_us += x.period_us;                          // keeps the cadence, no drift
                if (x.next_us <= now_us) x.next_us = now_us + x.period_us;
            }
            if (x.next_us < wake) wake = x.next_us;
        }
        return wake;
    }

private:
    struct Entry { cmd::SensorType type; int64_t period_us; int64_t next_us; };
    Entry  e_[kMax] = {};
    size_t n_ = 0;
};

}  // namespace telem
