#include "test.hpp"

#include <algorithm>
#include <cmath>

#include "config.hpp"
#include "liftoff_core.hpp"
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

enum class Phase : uint8_t { Idle, Spin, Baseline, Ramp, CornerRamp, Settle, LiftRamp, Hover, Descend };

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
float          g_trig_val = 0.0f, g_trig_lim = 0.0f;   // the latest detection: how far past its limit
ramp::Trigger  g_c_trig[4] = {};                       // which detector ended each corner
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
int64_t        g_wait_t0_us = 0;          // when the drone first counted as flat: the "being handled" clock starts here
bool           g_waited_flat = false, g_waited_still = false;   // each wait is announced once per corner
Test::Wait     g_wait_reason = Test::Wait::Flat;
float          g_lvl_err_r = 0.0f, g_lvl_err_p = 0.0f;

// Liftoff test
float               g_strength[4] = {1.0f, 1.0f, 1.0f, 1.0f};   // cfg::gMotorStrength as it was when the run started
Test::LiftoffReport g_lift;
bool                g_est_pending = false;     // a proposal is waiting for Accept / Decline
liftoff::Memory     g_trim_pending;            // what that proposal assumed: becomes g_trim_mem if it is accepted
liftoff::Memory     g_trim_mem;                // what the last ACCEPTED proposal assumed (damps the next one)
float               g_last_applied[4] = {};    // the strengths that proposal set; if the config differs, the user changed it and the memory is void
bool                g_have_applied = false;
ramp::Debounce      g_rise_db;
int64_t             g_hover_t0_us = 0;
float               g_hover_drive = 0.0f;      // drive volts held during the hover (the duty follows the pack)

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
    // A detector that is switched off gets a limit nothing can reach.
    const float tilt = is_corner_kind() ? cfg::kCornerTiltDeg : cfg::kLiftTiltDeg;
    return {cfg::kDetectTilt ? tilt : INFINITY,
            cfg::kDetectGyro ? cfg::kLiftGyroDps : INFINITY,
            cfg::kDetectFlow ? cfg::kLiftFlowMm : INT32_MAX,
            cfg::kDetectTof  ? cfg::kLiftTofMm  : INT32_MAX};
}

// Remember which detector fired and by how much (for the log).
void note_detection(ramp::Trigger trig, const ramp::Sample &s)
{
    g_trigger  = trig;
    g_trig_val = ramp::excess(g_ref, s, trig);
    g_trig_lim = ramp::limit_of(trig, limits());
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
    g_c_trig[g_corner] = ramp::Trigger::None;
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
    else if (!g_baseline.still(cfg::kStillTiltSpreadDeg, cfg::kStillGyroSpreadDps)) {
        // Flat again, but something is still moving it (a hand righting it, a bump): never spin up
        // under that. Look again, and say so once.
        if (now_us - g_wait_t0_us >= ms_us(cfg::kCornerLevelTimeoutMs)) {
            ESP_LOGW(TAG, "still being handled after %u ms, giving up", static_cast<unsigned>(cfg::kCornerLevelTimeoutMs));
            return end_run(Test::Event::NotStill);
        }
        begin_baseline(now_us, cfg::kCornerBaselineMs);
        if (!g_waited_still) {
            g_waited_still = true;
            g_wait_reason  = Test::Wait::Still;
            return Test::Event::Waiting;
        }
        return Test::Event::None;
    }
    // Always measure tilt against the run's flat reference, so it cannot creep from corner to corner.
    g_ref = mean;
    g_ref.roll  = g_flat_roll;
    g_ref.pitch = g_flat_pitch;
    ESP_LOGI(TAG, "baseline: %d samples, flow %s, tof %s", g_baseline.count(),
             g_ref.have_flow ? "yes" : "no", g_ref.have_tof ? "yes" : "no");

    if (g_kind == Test::Kind::Liftoff) {
        // Preflight, before anything spins. Level is ABSOLUTE here (the flat reference above only proves it
        // was still): lifting off a slope sends it sideways. NaN fails the comparison, so it fails the check.
        if (!(std::fabs(g_flat_roll) <= cfg::kLiftoffLevelTolDeg && std::fabs(g_flat_pitch) <= cfg::kLiftoffLevelTolDeg)) {
            g_lift.roll = g_flat_roll;
            g_lift.pitch = g_flat_pitch;
            ESP_LOGW(TAG, "liftoff: not level (roll %.1f pitch %.1f, limit %.1f)", g_flat_roll, g_flat_pitch, cfg::kLiftoffLevelTolDeg);
            return end_run(Test::Event::PreflightTilt);
        }
        // Without a range there is no way to see a rise, and the ramp would keep climbing past lift.
        if (!(cfg::kDetectFlow && g_ref.have_flow) && !(cfg::kDetectTof && g_ref.have_tof)) {
            ESP_LOGW(TAG, "liftoff: no flow or ToF range");
            return end_run(Test::Event::NoRangeSensor);
        }
    }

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
    if (g_kind == Test::Kind::Liftoff) {
        g_progress = 4;
        g_phase    = Phase::LiftRamp;
        g_t0_us    = now_us;
        g_duty     = cfg::kArmDuty;
        g_debounce.reset();
        g_rise_db.reset();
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
        note_detection(trig, s);
        ESP_LOGI(TAG, "motion (%s %.1f, limit %.1f) at duty %.3f, %.2f V", ramp::name(trig), g_trig_val, g_trig_lim, g_duty, g_volts);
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
    g_waited_flat  = g_waited_still = false;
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
    float target = 0.0f;
    if (g_kind == Test::Kind::BiasCorner) {
        target = ramp::bias_target(cfg::kBiasByDrive, cfg::kBiasDriveVolts, cfg::kBiasDuty,
                                   g_volts, cfg::kArmDuty, cfg::kCornerCapDuty);
        const float frac = static_cast<float>(since) / static_cast<float>(ms_us(cfg::kBiasRampMs));
        g_bias_duty = ramp::lerp(cfg::kArmDuty, target, frac);
        for (int i = 0; i < motors::kCount; i++) if (i != g_corner) write(i, g_bias_duty);
    }

    // The same detectors the whole way: during the bias stage a detection means the three held motors
    // alone moved the drone (the bias is too high); afterwards it means this corner lifted.
    // While the held motors are still too low to move the drone, whatever the sensors report is
    // vibration or sliding, not motion: look, but do not act on it (kBiasBlindFrac).
    const bool blind = bias_stage && g_bias_duty < cfg::kBiasBlindFrac * target;
    const ramp::Trigger trig = blind ? ramp::Trigger::None : ramp::detect(g_ref, s, limits());
    if (g_debounce.update(trig != ramp::Trigger::None, now_us, ms_us(cfg::kRampConfirmMs))) {
        note_detection(trig, s);
        g_c_trig[g_corner] = trig;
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
        g_wait_t0_us = now_us;
        begin_baseline(now_us, cfg::kCornerBaselineMs);
        return Test::Event::None;
    }
    // Not flat a little after the pause: say so once, so a drone lying on its side is not mistaken for a hang.
    if (!level && !g_waited_flat && el >= ms_us(cfg::kCornerSettleMs) + 500'000) {
        g_waited_flat = true;
        g_wait_reason = Test::Wait::Flat;
        g_lvl_err_r   = ramp::angle_diff(s.roll,  g_flat_roll);
        g_lvl_err_p   = ramp::angle_diff(s.pitch, g_flat_pitch);
        ESP_LOGW(TAG, "after corner %d: not flat (roll %+.0f pitch %+.0f off), waiting", g_corner + 1, g_lvl_err_r, g_lvl_err_p);
        return Test::Event::Waiting;
    }
    if (el >= ms_us(cfg::kCornerSettleMs) + ms_us(cfg::kCornerLevelTimeoutMs)) {
        ESP_LOGW(TAG, "not back to flat after corner %d (roll %.1f pitch %.1f, flat %.1f %.1f)",
                 g_corner + 1, s.roll, s.pitch, g_flat_roll, g_flat_pitch);
        return end_run(Test::Event::NotLevel);
    }
    return Test::Event::None;
}

// ---- Liftoff test ----

// All four motors: the common duty, each divided by its own strength.
void write_liftoff(float base_duty)
{
    const float cap = liftoff::cap_duty(cfg::kLiftoffCapDriveV, g_volts);
    for (int i = 0; i < motors::kCount; i++) {
        write(i, liftoff::command(base_duty, g_strength[i], cfg::kArmDuty, cap));
    }
}

float drive_to_duty(float drive_v) { return drive_v / (g_volts > 1.0f ? g_volts : 1.0f); }

// It is tipping (or spinning). Cut NOW: a ramp-down would keep the props pushing a drone that is going
// over, into the ground, with the motors still driven. Then work out what the tilt says about the motors.
Test::Event liftoff_tip(const liftoff::Look &lk, bool in_air)
{
    motors::cut_all();

    g_trigger  = lk.tip_by;
    g_trig_val = g_trig_lim = 0.0f;
    g_lift.in_air   = in_air;
    g_lift.trigger  = ramp::name(lk.tip_by);
    g_lift.roll     = lk.droll;
    g_lift.pitch    = lk.dpitch;
    g_lift.rate_dps = std::hypot(lk.rate_roll, lk.rate_pitch);

    const liftoff::Trim trim = {cfg::kLiftoffTrimPerDps, cfg::kLiftoffTrimMinStep, cfg::kLiftoffTrimMaxStep,
                                cfg::kStrengthMin, cfg::kStrengthMax, cfg::kLiftoffTrimFlipFloor};
    const liftoff::Estimate e = liftoff::estimate(g_strength, lk.droll, lk.dpitch, lk.rate_roll, lk.rate_pitch,
                                                  cfg::kMotorRollSign, cfg::kMotorPitchSign, trim, g_trim_mem);
    g_trim_pending = {e.valid, e.ur, e.up, e.step, e.streak};
    g_lift.have_estimate = e.valid;
    g_lift.rose_mask     = e.rose_mask;
    for (int i = 0; i < 4; i++) g_lift.estimate[i] = e.valid ? e.strength[i] : g_strength[i];
    g_est_pending = e.valid;

    ESP_LOGW(TAG, "liftoff: %s (%s) at drive %.2f V, roll %+.1f pitch %+.1f, %.0f dps, cut",
             in_air ? "tipped in the air" : "tipped at lift", g_lift.trigger, g_duty * g_volts,
             lk.droll, lk.dpitch, g_lift.rate_dps);
    g_progress = 5;
    g_phase    = Phase::Idle;
    return Test::Event::LiftoffTip;
}

// The common part of every liftoff step: the sensors the run cannot go on without.
bool liftoff_inputs(int64_t now_us, ramp::Sample &s, Test::Event &ended)
{
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) {
        ESP_LOGE(TAG, "IMU stale, stopping");
        ended = end_run(Test::Event::SensorFault);
        return false;
    }
    if (battery_low()) {
        ESP_LOGW(TAG, "pack at %.2f V, stopping", g_volts);
        ended = end_run(Test::Event::LowBattery);
        return false;
    }
    return true;
}

Test::Event step_liftoff_ramp(int64_t now_us)
{
    ramp::Sample s;
    Test::Event ended = Test::Event::None;
    if (!liftoff_inputs(now_us, s, ended)) return ended;

    const liftoff::Look lk = liftoff::look(g_ref, s, cfg::kLiftoffTipDeg, cfg::kLiftGyroDps, cfg::kLiftoffRiseMm,
                                           cfg::kDetectFlow, cfg::kDetectTof);

    // A tip first, so a tick that both tilts and rises is a tip, and before this tick raises the power.
    if (g_debounce.update(lk.tip, now_us, ms_us(cfg::kLiftoffTipConfirmMs))) return liftoff_tip(lk, false);

    // It is going up with no tip: hold what it is doing for a moment, a touch under, then bring it down.
    if (g_rise_db.update(lk.rise && !lk.tip, now_us, ms_us(cfg::kLiftoffRiseConfirmMs))) {
        g_hover_drive  = g_duty * g_volts * cfg::kLiftoffHoverBackoff;
        g_hover_t0_us  = now_us;
        g_lift.rise_mm = lk.rise_mm;
        g_lift.roll    = lk.droll;
        g_lift.pitch   = lk.dpitch;
        g_duty         = drive_to_duty(g_hover_drive);
        write_liftoff(g_duty);
        g_debounce.reset();
        g_phase = Phase::Hover;
        ESP_LOGI(TAG, "liftoff: level rise %d mm at drive %.2f V, holding", static_cast<int>(lk.rise_mm), g_hover_drive);
        return Test::Event::None;
    }

    const float drive = liftoff::drive_at(now_us - g_t0_us, cfg::kArmDuty * g_volts, cfg::kLiftoffStartDriveV,
                                          ms_us(cfg::kLiftoffSpinUpMs), cfg::kLiftoffRampVoltsPerSec,
                                          cfg::kLiftoffCapDriveV);
    g_duty = drive_to_duty(drive);
    write_liftoff(g_duty);

    // At the cap with nothing seen (let a detection that is mid-confirmation finish first).
    if (drive >= cfg::kLiftoffCapDriveV && !g_debounce.active() && !g_rise_db.active()) {
        ESP_LOGW(TAG, "liftoff: cap %.2f V reached, no motion", drive);
        return end_run(Test::Event::CapReached);
    }
    return Test::Event::None;
}

// Holding. The tilt limit is wider than at lift (it is flying now), but past it the motors are cut.
Test::Event step_hover(int64_t now_us)
{
    ramp::Sample s;
    Test::Event ended = Test::Event::None;
    if (!liftoff_inputs(now_us, s, ended)) return ended;

    const liftoff::Look lk = liftoff::look(g_ref, s, cfg::kLiftoffHoverTiltDeg, cfg::kLiftGyroDps, cfg::kLiftoffRiseMm,
                                           cfg::kDetectFlow, cfg::kDetectTof);
    if (g_debounce.update(lk.tip, now_us, ms_us(cfg::kLiftoffTipConfirmMs))) return liftoff_tip(lk, true);

    g_lift.rise_mm = lk.rise_mm;
    g_lift.roll    = lk.droll;
    g_lift.pitch   = lk.dpitch;

    g_duty = drive_to_duty(g_hover_drive);   // the drive stays put as the pack sags
    write_liftoff(g_duty);

    if (lk.rise_mm >= cfg::kLiftoffMaxRiseMm || now_us - g_hover_t0_us >= ms_us(cfg::kLiftoffHoverMs)) {
        // Ramped, not cut: it is a few centimetres up, so either lands it, and a ramp does not slam a
        // loaded motor off. The tilt check stays on until the motors are down.
        motors::disarm_all(static_cast<int>(cfg::kLiftoffDescendMs));
        g_t0_us = now_us;
        g_debounce.reset();
        g_phase = Phase::Descend;
    }
    return Test::Event::None;
}

Test::Event step_descend(int64_t now_us)
{
    ramp::Sample s;
    int64_t imu_us = 0;
    if (read_sample(now_us, s, imu_us)) {   // a missing sample now is not worth cutting for: it is going down anyway
        const liftoff::Look lk = liftoff::look(g_ref, s, cfg::kLiftoffHoverTiltDeg, cfg::kLiftGyroDps, cfg::kLiftoffRiseMm,
                                               cfg::kDetectFlow, cfg::kDetectTof);
        if (g_debounce.update(lk.tip, now_us, ms_us(cfg::kLiftoffTipConfirmMs))) return liftoff_tip(lk, true);
    }
    if (now_us - g_t0_us < ms_us(cfg::kLiftoffDescendMs) + 100'000) return Test::Event::None;   // the fade, plus a margin
    g_trim_mem = {};   // it got off the ground level: whatever was being tuned is done
    g_progress = 5;
    g_phase    = Phase::Idle;
    return Test::Event::LiftoffLevel;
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

        if (kind == Kind::Liftoff) {
            // Copy the live strengths now: changing them mid-run must not change a run in progress.
            // Anything out of range (or NaN) counts as average.
            g_lift = Test::LiftoffReport{};
            for (int i = 0; i < 4; i++) {
                const float v = cfg::gMotorStrength[i].load();
                g_strength[i]      = (v >= cfg::kStrengthMin && v <= cfg::kStrengthMax) ? v : 1.0f;
                g_lift.strength[i] = g_strength[i];
            }
            g_est_pending = false;   // a new run replaces any proposal that was never answered
            g_rise_db.reset();
            // The damping memory only means something if the strengths are still what the last accepted
            // proposal set. Any other change (set by hand, reset) starts the halving over.
            bool same = g_have_applied;
            for (int i = 0; i < 4 && same; i++) same = std::fabs(g_strength[i] - g_last_applied[i]) < 5e-4f;
            if (!same) g_trim_mem = {};
        }

        motors::prearm_all();   // outputs at 0%: the baseline is taken while the motors are quiet
        g_first_baseline = true;
        g_flat_valid     = false;
        g_corner         = 0;
        for (int i = 0; i < 4; i++) { g_c_drive[i] = 0.0f; g_c_lifted[i] = false; g_c_tipped[i] = false; g_w[i] = 0.0f; g_c_trig[i] = ramp::Trigger::None; }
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
    case Phase::LiftRamp:   return step_liftoff_ramp(now_us);
    case Phase::Hover:      return step_hover(now_us);
    case Phase::Descend:    return step_descend(now_us);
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
float Test::trigger_value()      { return g_trig_val; }
float Test::trigger_limit()      { return g_trig_lim; }
const char *Test::corner_trigger_name(int c)
{
    if (c < 0 || c > 3 || g_c_trig[c] == ramp::Trigger::None) return "-";
    return ramp::name(g_c_trig[c]);
}
int Test::corner()               { return g_corner; }
bool Test::corner_lifted()       { return g_c_lifted[g_corner]; }
Test::Wait Test::wait_reason()   { return g_wait_reason; }
float Test::level_error_roll()   { return g_lvl_err_r; }
float Test::level_error_pitch()  { return g_lvl_err_p; }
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
    case Kind::Liftoff:    return "liftoff";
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

const Test::LiftoffReport &Test::liftoff() { return g_lift; }
bool Test::estimate_pending() { return g_est_pending; }

bool Test::apply_estimate()
{
    if (!g_est_pending) return false;
    for (int i = 0; i < 4; i++) {
        cfg::gMotorStrength[i].store(g_lift.estimate[i]);
        g_last_applied[i] = g_lift.estimate[i];
    }
    g_have_applied = true;
    g_trim_mem     = g_trim_pending;
    g_est_pending  = false;
    return true;
}

bool Test::discard_estimate()
{
    const bool had = g_est_pending;
    g_est_pending = false;
    return had;
}
