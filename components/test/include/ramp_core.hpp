#pragma once
// Pure logic of the ramp test ("drone d test ramp"): the duty profile, the quiet-baseline
// average, and the "is the drone moving?" detector. NO ESP-IDF includes, so it is
// host-testable; test.cpp feeds it real sensor readings and drives the motors.

#include <cmath>
#include <cstdint>

namespace ramp {

// How far a reading must move from the baseline to count as motion.
struct Limits {
    float   tilt_deg;   // roll or pitch
    float   gyro_dps;   // any gyro axis
    int32_t flow_mm;    // optical-flow rangefinder
    int32_t tof_mm;     // nearest valid ToF zone
};

// One look at the sensors. Flow and ToF are optional: a sensor that is missing or stale simply
// does not vote.
struct Sample {
    float   roll = 0.0f, pitch = 0.0f;
    float   gyro[3] = {};
    bool    have_flow = false;
    int32_t flow_mm   = 0;
    bool    have_tof  = false;
    int32_t tof_mm    = 0;
};

enum class Trigger : uint8_t { None, Tilt, Gyro, Flow, Tof };

inline const char *name(Trigger t)
{
    switch (t) {
    case Trigger::Tilt: return "tilt";
    case Trigger::Gyro: return "gyro";
    case Trigger::Flow: return "flow";
    case Trigger::Tof:  return "tof";
    case Trigger::None: break;
    }
    return "none";
}

// Smallest signed difference of two angles in degrees (roll can wrap at +-180).
inline float angle_diff(float a, float b)
{
    float d = std::fmod(a - b, 360.0f);
    if (d > 180.0f)  d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    return d;
}

// Average of the readings taken while the motors were still at 0%: what "not moving" looks like
// for this drone on this surface (gyro bias included).
class Baseline {
public:
    void add(const Sample &s)
    {
        ++n_;
        roll_ += s.roll; pitch_ += s.pitch;
        for (int i = 0; i < 3; i++) gyro_[i] += s.gyro[i];
        if (s.have_flow) { ++nf_; flow_ += s.flow_mm; }
        if (s.have_tof)  { ++nt_; tof_  += s.tof_mm; }
    }
    int count() const { return n_; }

    Sample mean() const
    {
        Sample m;
        if (n_ == 0) return m;
        m.roll = static_cast<float>(roll_ / n_);
        m.pitch = static_cast<float>(pitch_ / n_);
        for (int i = 0; i < 3; i++) m.gyro[i] = static_cast<float>(gyro_[i] / n_);
        // a sensor only counts if it was there for most of the baseline
        if (nf_ * 2 > n_) { m.have_flow = true; m.flow_mm = static_cast<int32_t>(flow_ / nf_); }
        if (nt_ * 2 > n_) { m.have_tof  = true; m.tof_mm  = static_cast<int32_t>(tof_  / nt_); }
        return m;
    }

private:
    int    n_ = 0, nf_ = 0, nt_ = 0;
    double roll_ = 0, pitch_ = 0, gyro_[3] = {}, flow_ = 0, tof_ = 0;
};

// Which detector (if any) says the drone is moving. A NaN reading never triggers: sensor faults
// are the staleness check's job, not this one's.
inline Trigger detect(const Sample &ref, const Sample &now, const Limits &lim)
{
    if (std::fabs(angle_diff(now.roll,  ref.roll))  >= lim.tilt_deg ||
        std::fabs(angle_diff(now.pitch, ref.pitch)) >= lim.tilt_deg) return Trigger::Tilt;
    for (int i = 0; i < 3; i++) {
        if (std::fabs(now.gyro[i] - ref.gyro[i]) >= lim.gyro_dps) return Trigger::Gyro;
    }
    if (ref.have_flow && now.have_flow && std::abs(now.flow_mm - ref.flow_mm) >= lim.flow_mm) return Trigger::Flow;
    if (ref.have_tof  && now.have_tof  && std::abs(now.tof_mm  - ref.tof_mm)  >= lim.tof_mm)  return Trigger::Tof;
    return Trigger::None;
}

// "Motion" has to persist, or one vibration spike would end the test early.
class Debounce {
public:
    // True once `active` has held without a break for confirm_us.
    bool update(bool active, int64_t now_us, int64_t confirm_us)
    {
        if (!active) { since_ = -1; return false; }
        if (since_ < 0) since_ = now_us;
        return now_us - since_ >= confirm_us;
    }
    bool active() const { return since_ >= 0; }   // a detection is being confirmed right now
    void reset() { since_ = -1; }

private:
    int64_t since_ = -1;
};

// Duty after `elapsed_us` of ramping: linear, never above the cap.
inline float duty_at(float start, float rate_per_s, float cap, int64_t elapsed_us)
{
    if (elapsed_us < 0) elapsed_us = 0;
    const float d = start + rate_per_s * (static_cast<float>(elapsed_us) / 1.0e6f);
    return d < cap ? d : cap;
}

}  // namespace ramp
