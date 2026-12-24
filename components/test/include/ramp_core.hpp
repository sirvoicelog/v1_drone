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
        if (n_ == 0) {
            rmin_ = rmax_ = s.roll; pmin_ = pmax_ = s.pitch;
            for (int i = 0; i < 3; i++) gmin_[i] = gmax_[i] = s.gyro[i];
        } else {
            rmin_ = std::fmin(rmin_, s.roll);   rmax_ = std::fmax(rmax_, s.roll);
            pmin_ = std::fmin(pmin_, s.pitch);  pmax_ = std::fmax(pmax_, s.pitch);
            for (int i = 0; i < 3; i++) { gmin_[i] = std::fmin(gmin_[i], s.gyro[i]); gmax_[i] = std::fmax(gmax_[i], s.gyro[i]); }
        }
        ++n_;
        roll_ += s.roll; pitch_ += s.pitch;
        for (int i = 0; i < 3; i++) gyro_[i] += s.gyro[i];
        if (s.have_flow) { ++nf_; flow_ += s.flow_mm; }
        if (s.have_tof)  { ++nt_; tof_  += s.tof_mm; }
    }
    int count() const { return n_; }

    // Was the drone sitting still while this was taken? (not held, not bumped, not sliding)
    // NaN readings make this false.
    bool still(float tilt_spread_deg, float gyro_spread_dps) const
    {
        if (n_ == 0) return false;
        if (!(rmax_ - rmin_ <= tilt_spread_deg) || !(pmax_ - pmin_ <= tilt_spread_deg)) return false;
        for (int i = 0; i < 3; i++) if (!(gmax_[i] - gmin_[i] <= gyro_spread_dps)) return false;
        return true;
    }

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
    float  rmin_ = 0, rmax_ = 0, pmin_ = 0, pmax_ = 0, gmin_[3] = {}, gmax_[3] = {};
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

// How far past its reference the detector that fired is (degrees, degrees/second or mm), and that
// detector's limit. For the log: they show how close a detection was to noise, and what to tune.
inline float excess(const Sample &ref, const Sample &now, Trigger t)
{
    switch (t) {
    case Trigger::Tilt:
        return std::fmax(std::fabs(angle_diff(now.roll, ref.roll)), std::fabs(angle_diff(now.pitch, ref.pitch)));
    case Trigger::Gyro: {
        float m = 0.0f;
        for (int i = 0; i < 3; i++) m = std::fmax(m, std::fabs(now.gyro[i] - ref.gyro[i]));
        return m;
    }
    case Trigger::Flow: return static_cast<float>(std::abs(now.flow_mm - ref.flow_mm));
    case Trigger::Tof:  return static_cast<float>(std::abs(now.tof_mm  - ref.tof_mm));
    case Trigger::None: break;
    }
    return 0.0f;
}

inline float limit_of(Trigger t, const Limits &lim)
{
    switch (t) {
    case Trigger::Tilt: return lim.tilt_deg;
    case Trigger::Gyro: return lim.gyro_dps;
    case Trigger::Flow: return static_cast<float>(lim.flow_mm);
    case Trigger::Tof:  return static_cast<float>(lim.tof_mm);
    case Trigger::None: break;
    }
    return 0.0f;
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

// Is the drone back at the flat reference? (roll and pitch both within tol_deg of it)
inline bool is_level(const Sample &now, float flat_roll, float flat_pitch, float tol_deg)
{
    return std::fabs(angle_diff(now.roll,  flat_roll))  <= tol_deg &&
           std::fabs(angle_diff(now.pitch, flat_pitch)) <= tol_deg;
}

// Linear ramp-down: `from` at 0, `to` at total_us and after. For bringing ONE lifted motor back
// down (disarm_all only does all four).
inline float down_to(float from, float to, int64_t elapsed_us, int64_t total_us)
{
    if (total_us <= 0 || elapsed_us >= total_us) return to;
    if (elapsed_us <= 0) return from;
    return from + (to - from) * (static_cast<float>(elapsed_us) / static_cast<float>(total_us));
}

// Corner test result: how much more (or less) drive each motor needs than the average one to lift
// its corner. mult[i] = drive[i] / mean(drive). 1.00 = average; above 1 = needs more than average
// (weak motor or heavy side), so give it that much more command to even the four out. Drive is
// duty x pack volts, so battery sag between the four runs cancels out. False unless all four lifted.
inline bool corner_ratios(const float drive[4], const bool lifted[4], float mult[4])
{
    float sum = 0.0f;
    for (int i = 0; i < 4; i++) {
        if (!lifted[i] || !(drive[i] > 0.0f)) return false;
        sum += drive[i];
    }
    const float mean = sum / 4.0f;
    for (int i = 0; i < 4; i++) mult[i] = drive[i] / mean;
    return true;
}

inline int lifted_count(const bool lifted[4])
{
    int n = 0;
    for (int i = 0; i < 4; i++) n += lifted[i] ? 1 : 0;
    return n;
}

// Duty the held motors should be at. By drive (drive_volts > 0): duty = drive / pack volts, so a
// sagging pack makes the duty rise and the effective motor voltage stay put. Otherwise a fixed duty.
// Always within [arm_duty, cap].
inline float bias_target(bool by_drive, float drive_volts, float fixed_duty, float pack_volts,
                         float arm_duty, float cap)
{
    float d = by_drive ? drive_volts / (pack_volts > 1.0f ? pack_volts : 1.0f) : fixed_duty;
    if (d > cap) d = cap;
    if (d < arm_duty) d = arm_duty;
    return d;
}

// Straight line from a (frac 0) to b (frac 1); frac is clamped.
inline float lerp(float a, float b, float frac)
{
    if (!(frac > 0.0f)) return a;
    if (frac >= 1.0f) return b;
    return a + (b - a) * frac;
}

// What to tell the user after a bias test in which some corners were "tipped" by the bias alone.
// A real tip happens around the lift level, so lowering the bias to a little under the lowest one
// helps. A tip far below the bias level is not physical (three motors that low cannot move the
// drone): that is a detector firing on vibration, sliding or sensor noise.
struct BiasAdvice {
    enum class Kind : uint8_t { None, LowerBias, SuspectTrigger } kind = Kind::None;
    float volts = 0.0f;   // LowerBias: the drive to try
};
inline BiasAdvice advise_bias(float lowest_tipped_drive, float bias_drive_volts, float sane_frac, float margin)
{
    BiasAdvice a;
    if (!(lowest_tipped_drive > 0.0f)) return a;
    if (lowest_tipped_drive >= sane_frac * bias_drive_volts) {
        a.kind = BiasAdvice::Kind::LowerBias;
        a.volts = lowest_tipped_drive * margin;
    } else {
        a.kind = BiasAdvice::Kind::SuspectTrigger;
    }
    return a;
}

}  // namespace ramp
