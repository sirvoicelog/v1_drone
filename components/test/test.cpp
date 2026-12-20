#include "test.hpp"

#include <algorithm>
#include <cmath>

#include "config.hpp"
#include "motors.hpp"
#include "ramp_core.hpp"
#include "sensors.hpp"

#include "esp_log.h"

namespace {

constexpr const char *TAG = "Test";

constexpr int64_t kSpinUs             = 1'000'000;   // spin macro: how long the motors run
constexpr int     kMinBaselineSamples = 5;           // distinct IMU packets needed before arming
constexpr int64_t kStaleUs            = static_cast<int64_t>(cfg::kRampSensorStaleMs) * 1000;

constexpr int64_t ms_us(uint32_t ms) { return static_cast<int64_t>(ms) * 1000; }

enum class Phase : uint8_t { Idle, Spin, Baseline, Ramp, CornerRamp, Settle };

Phase          g_phase    = Phase::Idle;
Test::Kind     g_kind     = Test::Kind::Spin;
uint8_t        g_progress = 0;
int64_t        g_until_us = 0;            // spin: end time
int64_t        g_t0_us    = 0;            // baseline start, then ramp start
int64_t        g_baseline_us = 0;         // how long this baseline lasts
ramp::Baseline g_baseline;
ramp::Sample   g_ref;                     // detector reference for the current ramp
ramp::Debounce g_debounce;
ramp::Debounce g_level;
int64_t        g_last_imu_us = 0;         // last IMU packet the baseline took
float          g_duty    = 0.0f;          // the duty being reported: the ramping motor's (all four, for ramp)
float          g_volts   = 0.0f;
ramp::Trigger  g_trigger = ramp::Trigger::None;
float          g_w[4]    = {};            // last (quantised) duty written to each motor

// The flat reference of the run: roll/pitch of the still baseline.
bool           g_first_baseline = false;
bool           g_flat_valid = false;
float          g_flat_roll = 0.0f, g_flat_pitch = 0.0f;

// Corner / bias-corner test
int            g_corner = 0;
float          g_c_drive[4] = {};
bool           g_c_lifted[4] = {};
bool           g_c_tipped[4] = {};        // bias test: the held motors alone tipped it
float          g_bias_duty = 0.0f;        // bias test: where the held motors are now
int64_t        g_settle_t0_us = 0;
float          g_down_from[4] = {}, g_down_to[4] = {};
bool           g_down_done = false;

// What the 10-bit PWM can actually hold: duty rounded down to a step, as motors.cpp does.
float quantise(float duty)
{
    return std::floor(duty * cfg::kPwmMaxDuty) / static_cast<float>(cfg::kPwmMaxDuty);
}

// Write a motor's duty only when its 10-bit value actually changes.
void write(int i, float duty)
{
    const float q = quantise(duty);
    if (q != g_w[i]) {
        motors::set(i, q);
        g_w[i] = q;
    }
}
void write_all(float duty) { for (int i = 0; i < motors::kCount; i++) write(i, duty); }

// Set a motor to an exact value (not rounded down) and remember what the hardware now holds.
void set_exact(int i, float duty)
{
    motors::set(i, duty);
    g_w[i] = quantise(duty);
}

bool is_corner_kind() { return g_kind == Test::Kind::Corner || g_kind == Test::Kind::BiasCorner; }

// How long the held motors take to come up and settle before the corner motor starts (bias test).
int64_t bias_total_us()
{
    return g_kind == Test::Kind::BiasCorner ? ms_us(cfg::kBiasRampMs) + ms_us(cfg::kBiasHoldMs) : 0;
}

ramp::Limits limits()
{
    const float tilt = is_corner_kind() ? cfg::kCornerTiltDeg : cfg::kLiftTiltDeg;
    return {tilt, cfg::kLiftGyroDps, cfg::kLiftFlowMm, cfg::kLiftTofMm};
}

// Everything the detector looks at. False = the IMU is missing or stale: the one sensor the
// ramp cannot run without. Flow and ToF just do not vote when they are missing or stale.
bool read_sample(int64_t now_us, ramp::Sample &out, int64_t &imu_us)
{
    sensors::ImuData imu;
    if (!sensors::imu_get(imu)) return false;
    if (now_us - imu.rpy_us > kStaleUs || now_us - imu.gyro_us > kStaleUs) return false;

    out = {};
    out.roll  = imu.rpy[0];
    out.pitch = imu.rpy[1];
    for (int i = 0; i < 3; i++) out.gyro[i] = imu.gyro[i];
    imu_us = imu.last_update_us;

    sensors::FlowData f;
    if (sensors::flow_get(f) && f.dist_mm > 0 && now_us - f.dist_update_us <= kStaleUs) {
        out.have_flow = true;
        out.flow_mm   = f.dist_mm;
    }

    sensors::TofData t;
    if (sensors::tof_get(t) && now_us - t.last_update_us <= kStaleUs) {
        uint16_t nearest = 0;
        for (uint16_t mm : t.mm) {
            if (mm != 0 && (nearest == 0 || mm < nearest)) nearest = mm;
        }
        if (nearest != 0) { out.have_tof = true; out.tof_mm = nearest; }
    }
    return true;
}

// The run ended by itself: bring the motors down gently (it may be off the ground).
Test::Event end_run(Test::Event e)
{
    motors::disarm_all(cfg::kFailsafeRampMs);
    g_progress = 5;
    g_phase    = Phase::Idle;
    return e;
}

// Pack voltage, kept up to date; true if it is below the minimum.
bool battery_low()
{
    sensors::BatteryData b;
    if (!sensors::battery_get(b)) return false;
    g_volts = b.pack_volts;
    return b.pack_volts < cfg::kRampMinPackVolts;
}

void begin_baseline(int64_t now_us, uint32_t ms)
{
    g_baseline    = ramp::Baseline{};
    g_last_imu_us = 0;
    g_t0_us       = now_us;
    g_baseline_us = ms_us(ms);
    g_progress    = 3;
    g_phase       = Phase::Baseline;
}

// Corner `g_corner` starts: its motor sits at the arm duty and will climb. The other three sit at
// the corner test's bias duty (0), or for the bias test start at the arm duty and come up slowly.
void begin_corner_ramp(int64_t now_us)
{
    const bool bias = g_kind == Test::Kind::BiasCorner;
    for (int i = 0; i < motors::kCount; i++) {
        set_exact(i, (i == g_corner || bias) ? cfg::kArmDuty : cfg::kCornerBiasDuty);
    }
    g_progress  = 4;
    g_phase     = Phase::CornerRamp;
    g_t0_us     = now_us;
    g_duty      = cfg::kArmDuty;
    g_bias_duty = cfg::kArmDuty;
    g_debounce.reset();
}

Test::Event step_baseline(int64_t now_us)
{
    ramp::Sample s;
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) return end_run(Test::Event::SensorFault);

    if (imu_us != g_last_imu_us) {   // one entry per IMU packet, not per poll
        g_last_imu_us = imu_us;
        g_baseline.add(s);
    }
    if (now_us - g_t0_us < g_baseline_us) return Test::Event::None;

    if (g_baseline.count() < kMinBaselineSamples) {
        ESP_LOGE(TAG, "baseline: only %d IMU packets", g_baseline.count());
        return end_run(Test::Event::SensorFault);
    }
    const ramp::Sample mean = g_baseline.mean();

    if (g_first_baseline) {   // the first baseline of a run defines "flat"
        if (!g_baseline.still(cfg::kStillTiltSpreadDeg, cfg::kStillGyroSpreadDps)) {
            ESP_LOGW(TAG, "not still during the baseline: held or bumped?");
            return end_run(Test::Event::NotStill);
        }
        g_flat_roll = mean.roll;
        g_flat_pitch = mean.pitch;
        g_flat_valid = true;
        g_first_baseline = false;
        ESP_LOGI(TAG, "flat reference: roll %.2f pitch %.2f", g_flat_roll, g_flat_pitch);
    }
    // Always measure tilt against the run's flat reference, so it cannot creep from corner to corner.
    g_ref = mean;
    g_ref.roll  = g_flat_roll;
    g_ref.pitch = g_flat_pitch;
    ESP_LOGI(TAG, "baseline: %d samples, flow %s, tof %s", g_baseline.count(),
             g_ref.have_flow ? "yes" : "no", g_ref.have_tof ? "yes" : "no");

    if (!motors::any_armed()) {
        motors::arm_all();   // spins at kArmDuty: where every ramp starts
        if (!motors::any_armed()) {
            ESP_LOGE(TAG, "arm failed");
            return end_run(Test::Event::ArmFailed);
        }
        for (int i = 0; i < motors::kCount; i++) g_w[i] = quantise(cfg::kArmDuty);   // what arm() just wrote
    }

    if (is_corner_kind()) {
        begin_corner_ramp(now_us);
        return Test::Event::None;
    }
    g_progress = 4;
    g_phase    = Phase::Ramp;
    g_t0_us    = now_us;
    g_duty     = cfg::kArmDuty;
    g_debounce.reset();
    return Test::Event::None;
}

Test::Event step_ramp(int64_t now_us)
{
    // Never ramp blind: no IMU data, no ramp.
    ramp::Sample s;
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) {
        ESP_LOGE(TAG, "IMU stale, stopping");
        return end_run(Test::Event::SensorFault);
    }
    if (battery_low()) {
        ESP_LOGW(TAG, "pack at %.2f V, stopping", g_volts);
        return end_run(Test::Event::LowBattery);
    }

    // Detect first, so a lift on the very tick the cap is reached still counts as a lift.
    const ramp::Trigger trig = ramp::detect(g_ref, s, limits());
    if (g_debounce.update(trig != ramp::Trigger::None, now_us, ms_us(cfg::kRampConfirmMs))) {
        g_trigger = trig;
        ESP_LOGI(TAG, "motion (%s) at duty %.3f, %.2f V", ramp::name(trig), g_duty, g_volts);
        return end_run(Test::Event::Lifted);
    }

    g_duty = ramp::duty_at(cfg::kArmDuty, cfg::kRampRatePerSec, cfg::kRampCapDuty, now_us - g_t0_us);
    write_all(g_duty);

    // At the cap with nothing seen: stop (but let a detection that is mid-confirmation finish).
    if (g_duty >= cfg::kRampCapDuty && !g_debounce.active()) {
        ESP_LOGW(TAG, "cap %.2f reached, no motion", g_duty);
        return end_run(Test::Event::CapReached);
    }
    return Test::Event::None;
}

// This corner is done (lifted, reached its cap, or the bias alone tipped the drone): start bringing
// the motors back down. The corner test only has the one motor to lower; the bias test has all four.
Test::Event finish_corner(int64_t now_us, bool lifted, bool tipped)
{
    g_c_lifted[g_corner] = lifted;
    g_c_tipped[g_corner] = tipped;
    g_c_drive[g_corner]  = g_duty * g_volts;
    g_settle_t0_us = now_us;
    g_down_done    = false;
    g_level.reset();
    for (int i = 0; i < motors::kCount; i++) {
        g_down_from[i] = g_w[i];
        if (g_kind == Test::Kind::BiasCorner) g_down_to[i] = 0.0f;
        else                                  g_down_to[i] = (i == g_corner) ? cfg::kCornerBiasDuty : g_w[i];
    }
    g_phase = Phase::Settle;
    ESP_LOGI(TAG, "corner %d: %s at duty %.3f, %.2f V (drive %.2f V)", g_corner + 1,
             tipped ? "bias tipped" : lifted ? "lifted" : "no lift", g_duty, g_volts, g_c_drive[g_corner]);
    return Test::Event::CornerResult;
}

Test::Event step_corner_ramp(int64_t now_us)
{
    ramp::Sample s;
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) {
        ESP_LOGE(TAG, "IMU stale, stopping");
        return end_run(Test::Event::SensorFault);
    }
    if (battery_low()) {
        ESP_LOGW(TAG, "pack at %.2f V, stopping", g_volts);
        return end_run(Test::Event::LowBattery);
    }

    const int64_t since     = now_us - g_t0_us;
    const int64_t bias_us   = bias_total_us();
    const bool    bias_stage = since < bias_us;   // the held motors are still coming up / settling

    // Bias test: the three other motors climb to their target, then hold it. In drive mode the
    // target follows the pack voltage, so the effective motor voltage stays put as the pack sags.
    if (g_kind == Test::Kind::BiasCorner) {
        const float target = ramp::bias_target(cfg::kBiasByDrive, cfg::kBiasDriveVolts, cfg::kBiasDuty,
                                               g_volts, cfg::kArmDuty, cfg::kCornerCapDuty);
        const float frac = static_cast<float>(since) / static_cast<float>(ms_us(cfg::kBiasRampMs));
        g_bias_duty = ramp::lerp(cfg::kArmDuty, target, frac);
        for (int i = 0; i < motors::kCount; i++) if (i != g_corner) write(i, g_bias_duty);
    }

    // The same detectors the whole way: during the bias stage a detection means the three held motors
    // alone moved the drone (the bias is too high); afterwards it means this corner lifted.
    const ramp::Trigger trig = ramp::detect(g_ref, s, limits());
    if (g_debounce.update(trig != ramp::Trigger::None, now_us, ms_us(cfg::kRampConfirmMs))) {
        g_trigger = trig;
        if (bias_stage) {
            g_duty = g_bias_duty;
            return finish_corner(now_us, false, true);
        }
        return finish_corner(now_us, true, false);
    }
    if (bias_stage) return Test::Event::None;   // the corner motor waits (at the arm duty) until the bias has settled

    g_duty = ramp::duty_at(cfg::kArmDuty, cfg::kRampRatePerSec, cfg::kCornerCapDuty, since - bias_us);
    write(g_corner, g_duty);   // this motor only

    if (g_duty >= cfg::kCornerCapDuty && !g_debounce.active()) {
        return finish_corner(now_us, false, false);
    }
    return Test::Event::None;
}

// After a corner: bring the motor(s) down, pause, and wait until the drone is back at the flat
// reference (a lifted corner can leave it tipped or slid) before the next corner starts.
Test::Event step_settle(int64_t now_us)
{
    ramp::Sample s;
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) {
        ESP_LOGE(TAG, "IMU stale, stopping");
        return end_run(Test::Event::SensorFault);
    }
    if (battery_low()) {
        ESP_LOGW(TAG, "pack at %.2f V, stopping", g_volts);
        return end_run(Test::Event::LowBattery);
    }

    const int64_t el = now_us - g_settle_t0_us;

    if (!g_down_done) {   // gradually, not in one jump
        const int64_t total = ms_us(cfg::kCornerRampDownMs);
        for (int i = 0; i < motors::kCount; i++) {
            if (g_down_from[i] == g_down_to[i]) continue;   // not moving (the corner test's idle motors)
            write(i, ramp::down_to(g_down_from[i], g_down_to[i], el, total));
        }
        if (el < total) return Test::Event::None;
        for (int i = 0; i < motors::kCount; i++) {
            if (g_down_from[i] != g_down_to[i]) set_exact(i, g_down_to[i]);   // land exactly on the target
        }
        g_down_done = true;
    }

    if (g_corner == motors::kCount - 1) return end_run(Test::Event::CornerSummary);   // last one: nothing to wait for

    if (el < ms_us(cfg::kCornerSettleMs)) return Test::Event::None;   // the pause between corners

    const bool level = ramp::is_level(s, g_flat_roll, g_flat_pitch, cfg::kLevelTolDeg);
    if (g_level.update(level, now_us, ms_us(cfg::kLevelHoldMs))) {
        ++g_corner;
        begin_baseline(now_us, cfg::kCornerBaselineMs);
        return Test::Event::None;
    }
    if (el >= ms_us(cfg::kCornerSettleMs) + ms_us(cfg::kCornerLevelTimeoutMs)) {
        ESP_LOGW(TAG, "not back to flat after corner %d (roll %.1f pitch %.1f, flat %.1f %.1f)",
                 g_corner + 1, s.roll, s.pitch, g_flat_roll, g_flat_pitch);
        return end_run(Test::Event::NotLevel);
    }
    return Test::Event::None;
}

}  // namespace

Test::Start Test::start(Kind kind, int64_t now_us)
{
    if (g_phase != Phase::Idle) return Start::Busy;

    g_kind     = kind;
    g_progress = 1;
    g_trigger  = ramp::Trigger::None;
    g_duty     = 0.0f;

    sensors::ImuData d;
    if (!sensors::imu_get(d)) {
        ESP_LOGE(TAG, "IMU get failed");
        return Start::ImuFailed;
    }
    g_progress = 2;

    if (kind != Kind::Spin) {   // ramp, corner and bias: high power, so a battery reading is required
        sensors::BatteryData b;
        if (!sensors::battery_get(b)) {
            ESP_LOGE(TAG, "no battery reading: refusing a high-power test");
            return Start::BatteryFailed;
        }
        g_volts = b.pack_volts;
        if (b.pack_volts < cfg::kRampMinPackVolts) {
            ESP_LOGW(TAG, "pack at %.2f V, below %.2f", b.pack_volts, cfg::kRampMinPackVolts);
            return Start::LowBattery;
        }

        motors::prearm_all();   // outputs at 0%: the baseline is taken while the motors are quiet
        g_first_baseline = true;
        g_flat_valid     = false;
        g_corner         = 0;
        for (int i = 0; i < 4; i++) { g_c_drive[i] = 0.0f; g_c_lifted[i] = false; g_c_tipped[i] = false; g_w[i] = 0.0f; }
        g_ref = {};
        begin_baseline(now_us, cfg::kRampBaselineMs);
        return Start::Started;
    }

    motors::prearm_all();
    g_progress = 3;
    motors::arm_all();
    if (!motors::any_armed()) {   // e.g. a previous disarm is still ramping down
        ESP_LOGE(TAG, "arm failed");
        return Start::ArmFailed;
    }
    g_progress = 4;
    g_until_us = now_us + kSpinUs;
    g_phase    = Phase::Spin;
    return Start::Started;
}

Test::Event Test::step(int64_t now_us)
{
    switch (g_phase) {
    case Phase::Idle:
        return Event::None;
    case Phase::Spin:
        if (now_us < g_until_us) return Event::None;
        motors::disarm_all(cfg::kLedcMaxRampMs);
        g_progress = 5;
        g_phase    = Phase::Idle;
        return Event::Done;
    case Phase::Baseline:   return step_baseline(now_us);
    case Phase::Ramp:       return step_ramp(now_us);
    case Phase::CornerRamp: return step_corner_ramp(now_us);
    case Phase::Settle:     return step_settle(now_us);
    }
    return Event::None;
}

void Test::abort()               { g_phase = Phase::Idle; }
bool Test::running()             { return g_phase != Phase::Idle; }
uint8_t Test::progress()         { return g_progress; }
float Test::duty()               { return g_duty; }
float Test::pack_volts()         { return g_volts; }
float Test::drive_volts()        { return g_duty * g_volts; }
const char *Test::trigger()      { return ramp::name(g_trigger); }
int Test::corner()               { return g_corner; }
bool Test::corner_lifted()       { return g_c_lifted[g_corner]; }
bool Test::corner_bias_tipped()  { return g_c_tipped[g_corner]; }
bool Test::ratios(float mult[4]) { return ramp::corner_ratios(g_c_drive, g_c_lifted, mult); }
int Test::lifted_count()         { return ramp::lifted_count(g_c_lifted); }
int Test::bias_tipped_count()    { return ramp::lifted_count(g_c_tipped); }

float Test::min_bias_tipped_drive()
{
    float lowest = 0.0f;
    for (int i = 0; i < 4; i++) {
        if (g_c_tipped[i] && (lowest == 0.0f || g_c_drive[i] < lowest)) lowest = g_c_drive[i];
    }
    return lowest;
}

const char *Test::name()
{
    switch (g_kind) {
    case Kind::Ramp:       return "ramp";
    case Kind::Corner:     return "corner";
    case Kind::BiasCorner: return "bias";
    case Kind::Spin:       break;
    }
    return "test";
}

bool Test::flat(float &roll_deg, float &pitch_deg)
{
    if (!g_flat_valid) return false;
    roll_deg  = g_flat_roll;
    pitch_deg = g_flat_pitch;
    return true;
}
