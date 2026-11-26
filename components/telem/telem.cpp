#include "telem.hpp"

#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "comms.hpp"
#include "config.hpp"
#include "sensors.hpp"
#include "telem_core.hpp"

namespace telem {
namespace {

// Every SensorData packet uses ONE priority, on purpose. The TX queue reorders by
// priority but counters are assigned when a packet is built, and the receiver drops
// anything whose counter is not newer than the last one it saw. A higher-priority
// packet overtaking an older queued one would make that older one look stale and
// get silently dropped. Same priority = FIFO = counters stay in order on the air.
constexpr sendq::Priority kPriority = sendq::Priority::Low;

cmd::Mac g_stream_dest{};   // set once in start(), before the task exists

template <typename Body>
sendq::PushResult send_body(const cmd::Mac &dest, cmd::SensorType s, const Body &body, uint8_t retries)
{
    return comms::send_cmd(dest, cmd::Cmd::SensorData, static_cast<uint8_t>(s), body, kPriority, retries);
}

// Sample one sensor and hand it to comms. Shared by the stream and request().
sendq::PushResult send_sensor(const cmd::Mac &dest, cmd::SensorType s, uint8_t retries)
{
    switch (s) {
    case cmd::SensorType::Imu: {
        sensors::ImuData d;
        return sensors::imu_get(d) ? send_body(dest, s, to_body(d), retries) : sendq::PushResult::Invalid;
    }
    case cmd::SensorType::Flow: {
        sensors::FlowData d;
        return sensors::flow_get(d) ? send_body(dest, s, to_body(d), retries) : sendq::PushResult::Invalid;
    }
    case cmd::SensorType::Tof: {
        sensors::TofData d;
        return sensors::tof_get(d) ? send_body(dest, s, to_body(d), retries) : sendq::PushResult::Invalid;
    }
    case cmd::SensorType::Voltage: {
        sensors::BatteryData d;
        return sensors::battery_get(d) ? send_body(dest, s, to_body(d), retries) : sendq::PushResult::Invalid;
    }
    case cmd::SensorType::Temp: {
        sensors::TempData d;
        return sensors::temp_get(d) ? send_body(dest, s, to_body(d), retries) : sendq::PushResult::Invalid;
    }
    case cmd::SensorType::Uwb:
        break;   // no body defined yet
    }
    return sendq::PushResult::Invalid;   // also: a value off the wire that is not a SensorType
}

void telem_task(void *)
{
    Schedule sched;
    const int64_t t0 = esp_timer_get_time();
    sched.add(cmd::SensorType::Imu,     cfg::kTelemImuMs,     0, t0);
    sched.add(cmd::SensorType::Flow,    cfg::kTelemFlowMs,    5, t0);
    sched.add(cmd::SensorType::Tof,     cfg::kTelemTofMs,    10, t0);
    sched.add(cmd::SensorType::Voltage, cfg::kTelemBatteryMs, 15, t0);
    sched.add(cmd::SensorType::Temp,    cfg::kTelemTempMs,   20, t0);

    for (;;) {
        // A sensor with no sample yet is skipped (send_sensor returns Invalid); comms
        // already logs a full TX queue, so there is nothing more to do with the result.
        const int64_t wake = sched.run_due(esp_timer_get_time(), [](cmd::SensorType s) {
            send_sensor(g_stream_dest, s, cfg::kPassiveTelemRetries);
        });

        const int64_t wait_ms = (wake - esp_timer_get_time() + 999) / 1000;   // round up
        TickType_t ticks = wait_ms > 0 ? pdMS_TO_TICKS(static_cast<uint32_t>(wait_ms)) : 0;
        if (ticks == 0) ticks = 1;   // never spin
        vTaskDelay(ticks);
    }
}

}  // namespace

void start(const cmd::Mac &stream_dest)
{
    static const char *TAG = "telem";
    if (!cmd::is_unicast(stream_dest)) {
        ESP_LOGW(TAG, "no unicast stream destination (set cfg::kPeerMac to the controller's MAC): "
                      "passive telemetry is OFF, request() still works");
        return;
    }
    g_stream_dest = stream_dest;
    xTaskCreatePinnedToCore(telem_task, "telem", cfg::kStackDefault, nullptr,
                            cfg::kTelemPrio, nullptr, cfg::kSensorCore);
}

sendq::PushResult request(cmd::SensorType s, const cmd::Mac &dest)
{
    return send_sensor(dest, s, comms::kDefaultRetries);
}

}  // namespace telem
