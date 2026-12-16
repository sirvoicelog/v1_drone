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

constexpr int64_t kSpinUs          = 1'000'000;   // spin macro: how long the motors run
constexpr int     kMinBaselineSamples = 5;        // distinct IMU packets needed before arming
constexpr int64_t kStaleUs         = static_cast<int64_t>(cfg::kRampSensorStaleMs) * 1000;

enum class Phase : uint8_t { Idle, Spin, Baseline, Ramp };

Phase                g_phase    = Phase::Idle;
Test::Kind           g_kind     = Test::Kind::Spin;
uint8_t              g_progress = 0;
int64_t              g_until_us = 0;     // spin: end time
int64_t              g_t0_us    = 0;     // baseline start, then ramp start
ramp::Baseline       g_baseline;
ramp::Sample         g_ref;              // the baseline mean, once it is done
ramp::Debounce       g_debounce;
int64_t              g_last_imu_us = 0;  // last IMU packet the baseline took
float                g_duty      = 0.0f;
float                g_applied   = 0.0f; // last duty written to the motors (quantised)
float                g_volts     = 0.0f;
ramp::Trigger        g_trigger   = ramp::Trigger::None;

// What the 10-bit PWM can actually hold: duty rounded down to a step, as motors.cpp does.
float quantise(float duty)
{
    return std::floor(duty * cfg::kPwmMaxDuty) / static_cast<float>(cfg::kPwmMaxDuty);
}

ramp::Limits limits()
{
    return {cfg::kLiftTiltDeg, cfg::kLiftGyroDps, cfg::kLiftFlowMm, cfg::kLiftTofMm};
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

// The ramp ended by itself: bring the motors down gently (it may be off the ground).
Test::Event end_ramp(Test::Event e)
{
    motors::disarm_all(cfg::kFailsafeRampMs);
    g_progress = 5;
    g_phase    = Phase::Idle;
    return e;
}

Test::Event step_baseline(int64_t now_us)
{
    ramp::Sample s;
    int64_t imu_us = 0;
    if (!read_sample(now_us, s, imu_us)) return end_ramp(Test::Event::SensorFault);

    if (imu_us != g_last_imu_us) {   // one entry per IMU packet, not per poll
        g_last_imu_us = imu_us;
        g_baseline.add(s);
    }
    if (now_us - g_t0_us < static_cast<int64_t>(cfg::kRampBaselineMs) * 1000) return Test::Event::None;

    if (g_baseline.count() < kMinBaselineSamples) {
        ESP_LOGE(TAG, "baseline: only %d IMU packets", g_baseline.count());
        return end_ramp(Test::Event::SensorFault);
    }
    g_ref = g_baseline.mean();
    ESP_LOGI(TAG, "baseline: %d samples, flow %s, tof %s", g_baseline.count(),
             g_ref.have_flow ? "yes" : "no", g_ref.have_tof ? "yes" : "no");

    motors::arm_all();   // spins at kArmDuty: where the ramp starts
    if (!motors::any_armed()) {
        ESP_LOGE(TAG, "arm failed");
        return end_ramp(Test::Event::ArmFailed);
    }
    g_progress = 4;
    g_phase    = Phase::Ramp;
    g_t0_us    = now_us;
    g_duty     = cfg::kArmDuty;
    g_applied  = quantise(cfg::kArmDuty);   // what arm() just wrote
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
        return end_ramp(Test::Event::SensorFault);
    }

    sensors::BatteryData b;
    if (sensors::battery_get(b)) {
        g_volts = b.pack_volts;
        if (b.pack_volts < cfg::kRampMinPackVolts) {
            ESP_LOGW(TAG, "pack at %.2f V, stopping", b.pack_volts);
            return end_ramp(Test::Event::LowBattery);
        }
    }

    // Detect first, so a lift on the very tick the cap is reached still counts as a lift.
    const ramp::Trigger trig = ramp::detect(g_ref, s, limits());
    if (g_debounce.update(trig != ramp::Trigger::None, now_us,
                          static_cast<int64_t>(cfg::kRampConfirmMs) * 1000)) {
        g_trigger = trig;
        ESP_LOGI(TAG, "motion (%s) at duty %.3f, %.2f V", ramp::name(trig), g_duty, g_volts);
        return end_ramp(Test::Event::Lifted);
    }

    g_duty = ramp::duty_at(cfg::kArmDuty, cfg::kRampRatePerSec, cfg::kRampCapDuty, now_us - g_t0_us);

    // Write only when the 10-bit duty actually changes.
    const float q = quantise(g_duty);
    if (q != g_applied) {
        for (int i = 0; i < motors::kCount; i++) motors::set(i, q);
        g_applied = q;
    }

    // At the cap with nothing seen: stop (but let a detection that is mid-confirmation finish).
    if (g_duty >= cfg::kRampCapDuty && !g_debounce.active()) {
        ESP_LOGW(TAG, "cap %.2f reached, no motion", g_duty);
        return end_ramp(Test::Event::CapReached);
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

    if (kind == Kind::Ramp) {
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
        g_progress     = 3;
        g_baseline     = ramp::Baseline{};
        g_ref          = {};
        g_last_imu_us  = 0;
        g_t0_us        = now_us;
        g_phase        = Phase::Baseline;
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
    case Phase::Baseline:
        return step_baseline(now_us);
    case Phase::Ramp:
        return step_ramp(now_us);
    }
    return Event::None;
}

void Test::abort()               { g_phase = Phase::Idle; }
bool Test::running()             { return g_phase != Phase::Idle; }
uint8_t Test::progress()         { return g_progress; }
const char *Test::name()         { return g_kind == Kind::Ramp ? "ramp" : "test"; }
float Test::duty()               { return g_duty; }
float Test::pack_volts()         { return g_volts; }
const char *Test::trigger()      { return ramp::name(g_trigger); }
