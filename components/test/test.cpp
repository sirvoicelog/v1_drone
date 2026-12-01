#include "test.hpp"

#include "config.hpp"
#include "motors.hpp"
#include "sensors.hpp"

#include "esp_log.h"

namespace {

constexpr const char *TAG = "Test";
constexpr int64_t kSpinUs = 1'000'000;   // how long the motors run

bool    g_running  = false;
int64_t g_until_us = 0;
uint8_t g_progress = 0;

}  // namespace

Test::Start Test::start(int64_t now_us)
{
    if (g_running) return Start::Busy;

    g_progress = 1;
    sensors::ImuData d;
    if (!sensors::imu_get(d)) {
        ESP_LOGE(TAG, "IMU get failed");
        return Start::ImuFailed;
    }
    g_progress = 2;

    motors::prearm_all();
    g_progress = 3;

    motors::arm_all();
    if (!motors::any_armed()) {   // e.g. a previous disarm is still ramping down
        ESP_LOGE(TAG, "arm failed");
        return Start::ArmFailed;
    }
    g_progress = 4;

    g_until_us = now_us + kSpinUs;
    g_running  = true;
    return Start::Started;
}

Test::Event Test::step(int64_t now_us)
{
    if (!g_running || now_us < g_until_us) return Event::None;

    motors::disarm_all(cfg::kLedcMaxRampMs);
    g_progress = 5;
    g_running  = false;
    return Event::Done;
}

void Test::abort()           { g_running = false; }
bool Test::running()         { return g_running; }
uint8_t Test::progress()     { return g_progress; }
