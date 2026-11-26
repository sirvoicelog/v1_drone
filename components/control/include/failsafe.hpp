#pragma once
#include <cstdint>

// Link-loss supervision. Pure logic: no ESP-IDF, no motors, no clock of its own,
// so it can be unit-tested on a PC. The caller supplies timestamps (esp_timer, us).
namespace failsafe {

class LinkMonitor {
public:
    explicit constexpr LinkMonitor(int64_t timeout_us) : timeout_us_(timeout_us) {}

    // A heartbeat arrived at t_us (use cmd::Message::rx_us, the arrival time).
    // Out-of-order timestamps never move the clock backwards.
    void heartbeat(int64_t t_us)
    {
        if (!seen_ || t_us > last_us_) last_us_ = t_us;
        seen_ = true;
    }

    // True if a heartbeat has been seen within the timeout.
    bool alive(int64_t now_us) const { return seen_ && (now_us - last_us_) <= timeout_us_; }

    // Call every control tick. `armed` = any motor armed (a ramp-down still counts).
    // Returns true exactly once per link loss: the moment the motors should be
    // disarmed. It stays latched until the motors are no longer armed, so the
    // ramp-down is not restarted every tick.
    bool trip(int64_t now_us, bool armed)
    {
        if (!armed) { tripped_ = false; return false; }
        if (tripped_ || alive(now_us)) return false;
        tripped_ = true;
        return true;
    }

private:
    int64_t timeout_us_;
    int64_t last_us_ = 0;
    bool    seen_    = false;
    bool    tripped_ = false;
};

}  // namespace failsafe
