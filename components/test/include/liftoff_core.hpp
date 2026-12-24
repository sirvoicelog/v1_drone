#pragma once
// Pure logic of the liftoff test ("drone d test liftoff"): telling a tip from a rise, the drive profile,
// the per-motor command, and the tilt -> strength estimate. NO ESP-IDF includes, so it is host-testable;
// test.cpp feeds it real sensor readings and drives the motors.

#include <cmath>
#include <cstdint>

#include "ramp_core.hpp"

namespace liftoff {

// One look at the sensors against the flat reference, split into the two things liftoff cares about.
struct Look {
    bool          tip  = false;   // roll/pitch moved, or it is rotating: one side came up first
    ramp::Trigger tip_by = ramp::Trigger::None;   // Tilt or Gyro
    bool          rise = false;   // the range grew: the whole drone is going up
    float         droll = 0.0f, dpitch = 0.0f;   // tilt from the flat reference (degrees)
    float         rate_roll = 0.0f, rate_pitch = 0.0f;   // gyro x / y minus the baseline (deg/s)
    int32_t       rise_mm = 0;    // the larger range growth of flow and ToF; 0 if neither voted
};

// `use_flow` / `use_tof` are the kDetectFlow / kDetectTof switches. Tilt and gyro are always on: they are
// what cuts the motors. A NaN reading never triggers (staleness is the caller's job).
inline Look look(const ramp::Sample &ref, const ramp::Sample &now, float tilt_deg, float gyro_dps,
                 int32_t rise_mm, bool use_flow, bool use_tof)
{
    Look l;
    l.droll      = ramp::angle_diff(now.roll,  ref.roll);
    l.dpitch     = ramp::angle_diff(now.pitch, ref.pitch);
    l.rate_roll  = now.gyro[0] - ref.gyro[0];
    l.rate_pitch = now.gyro[1] - ref.gyro[1];

    if (std::fabs(l.droll) >= tilt_deg || std::fabs(l.dpitch) >= tilt_deg) {
        l.tip = true; l.tip_by = ramp::Trigger::Tilt;
    } else {
        for (int i = 0; i < 3; i++) {   // yaw too: a drone spinning on the spot is not lifting
            if (std::fabs(now.gyro[i] - ref.gyro[i]) >= gyro_dps) { l.tip = true; l.tip_by = ramp::Trigger::Gyro; break; }
        }
    }

    int32_t grew = 0;   // signed: only a LONGER range is a rise
    if (use_flow && ref.have_flow && now.have_flow) grew = now.flow_mm - ref.flow_mm;
    if (use_tof  && ref.have_tof  && now.have_tof)  { const int32_t g = now.tof_mm - ref.tof_mm; if (g > grew) grew = g; }
    l.rise_mm = grew > 0 ? grew : 0;
    l.rise    = rise_mm > 0 && l.rise_mm >= rise_mm;
    return l;
}

// Drive volts after `elapsed_us`: a smooth climb from the arm level to `start_v` over spin_us, then a
// straight ramp, never above the cap.
inline float drive_at(int64_t elapsed_us, float arm_v, float start_v, int64_t spin_us,
                      float volts_per_s, float cap_v)
{
    if (elapsed_us < 0) elapsed_us = 0;
    float v;
    if (spin_us > 0 && elapsed_us < spin_us) {
        v = ramp::lerp(arm_v, start_v, static_cast<float>(elapsed_us) / static_cast<float>(spin_us));
    } else {
        v = start_v + volts_per_s * (static_cast<float>(elapsed_us - spin_us) / 1.0e6f);
    }
    return v < cap_v ? v : cap_v;
}

// Duty for ONE motor: the common duty divided by that motor's strength, kept between the arm duty
// (a motor below it may stall) and the cap. A zero, negative or NaN strength is treated as average.
inline float command(float base_duty, float strength, float floor_duty, float cap_duty)
{
    const float s = strength > 0.01f ? strength : 1.0f;
    float c = base_duty / s;
    if (!(c >= floor_duty)) c = floor_duty;   // also catches NaN
    if (c > cap_duty) c = cap_duty;
    return c;
}

// The highest duty any motor may be given: cap_drive_v / pack volts, never above 100%.
inline float cap_duty(float cap_drive_v, float pack_volts)
{
    const float d = cap_drive_v / (pack_volts > 1.0f ? pack_volts : 1.0f);
    return d < 1.0f ? d : 1.0f;
}

// What a tip says about the motors.
struct Trim {
    float per_dps;     // fractional strength difference per deg/s of rotation
    float min_step, max_step;
    float s_min, s_max;   // the strengths stay inside these
    float flip_floor;     // when the tilt flipped since the last proposal, the step halves but not below this
};

// What the previous ACCEPTED proposal assumed, so the next one can tell it overshot.
struct Memory {
    bool  valid = false;
    float ur = 0.0f, up = 0.0f;   // its unit tilt direction
    float step = 0.0f;
    int   streak = 0;             // consecutive accepted proposals that saw the same tilt direction
};

struct Estimate {
    bool    valid = false;       // false: the direction was unclear, or the step rounded to no change
    float   strength[4] = {};    // proposed (rounded to 0.001, same mean as the current ones)
    uint8_t rose_mask = 0;       // bit i: motor i's corner came up first (it is the strong side)
    float   step = 0.0f;         // the side-to-side difference that was assumed
    float   ur = 0.0f, up = 0.0f;   // the unit tilt direction: keep it, with step and streak, as the next run's Memory
    int     streak = 0;
};

// Turn a tip into proposed strengths.
//
// Model: the corners that rose first are the ones whose thrust, at the duties the test commanded, was
// ahead. roll_sign / pitch_sign say which corners those are for a given tilt (see cfg::kMotorRollSign).
// With the current strengths s_i in use, the motors' true strengths are about s_i * (1 + e_i), where
//     e_i = 0.5 * step * (roll_sign[i] * ur + pitch_sign[i] * up)        (ur, up: the unit tilt direction)
// A tilt only shows two of the three ways four motors can differ (roll-like and pitch-like); the third,
// a diagonal twist, does not tip anything and is not estimated.
//
// The DIRECTION is solid. The SIZE is a damped guess from how fast it was rotating (see Trim): take it as a
// nudge in the right direction and run it again. The step is then managed like a bisection, because how
// fast it was rotating at the 3 degree mark says little about how big the imbalance is (tilt grows very
// non-linearly with it):
//   - the first run uses the rate-based size;
//   - the tilt flipped since the last accepted proposal: it overshot, so half its step (not below flip_floor);
//   - the same direction again: keep the step; after two in a row in that direction it is too timid: x1.5.
//
// Strength means drive effectiveness (thrust ~ (strength x command)^2), so e_i is a difference in DRIVE.
inline Estimate estimate(const float cur[4], float droll, float dpitch, float rate_roll, float rate_pitch,
                         const int8_t roll_sign[4], const int8_t pitch_sign[4], const Trim &t,
                         const Memory &prev = Memory{})
{
    Estimate e;
    float ur = droll, up = dpitch;
    float mag = std::hypot(ur, up);
    if (!(mag >= 1.0f)) {            // barely tilted: the rates still say which way it started to go
        ur = rate_roll; up = rate_pitch;
        mag = std::hypot(ur, up);
        if (!(mag >= 5.0f)) return e;
    }
    ur /= mag; up /= mag;
    e.ur = ur; e.up = up;

    const float rate = std::hypot(rate_roll, rate_pitch);
    float step = t.per_dps * (rate == rate ? rate : 0.0f);   // NaN -> 0
    if (step < t.min_step) step = t.min_step;
    if (step > t.max_step) step = t.max_step;
    if (prev.valid) {
        if (ur * prev.ur + up * prev.up < 0.0f) {   // flipped: the last proposal went too far
            step = 0.5f * prev.step;
            if (step < t.flip_floor) step = t.flip_floor;
            e.streak = 0;
        } else {                                    // same way again
            step = prev.step;
            e.streak = prev.streak + 1;
            if (e.streak >= 2) {
                step *= 1.5f;
                if (step > t.max_step) step = t.max_step;
            }
        }
    }
    e.step = step;

    float cur_sum = 0.0f, est_sum = 0.0f;
    float raw[4];
    for (int i = 0; i < 4; i++) {
        const float ei = 0.5f * step * (static_cast<float>(roll_sign[i]) * ur + static_cast<float>(pitch_sign[i]) * up);
        raw[i] = cur[i] * (1.0f + ei);
        cur_sum += cur[i];
        est_sum += raw[i];
        if (ei > 0.1f * step) e.rose_mask |= static_cast<uint8_t>(1u << i);
    }
    const float norm = est_sum > 0.0f ? cur_sum / est_sum : 1.0f;   // keep the average strength where it was
    bool changed = false;
    for (int i = 0; i < 4; i++) {
        float v = std::round(raw[i] * norm * 1000.0f) / 1000.0f;
        if (v < t.s_min) v = t.s_min;
        if (v > t.s_max) v = t.s_max;
        e.strength[i] = v;
        if (std::fabs(v - cur[i]) >= 0.0005f) changed = true;
    }
    e.valid = changed;
    return e;
}

}  // namespace liftoff
