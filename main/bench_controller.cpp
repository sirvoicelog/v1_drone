#include "bench_controller.hpp"

#include <cinttypes>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "comms.hpp"
#include "config.hpp"
#include "protocol.hpp"

namespace {

// Everything is unicast to ONE drone: cfg::kPeerMac. There is no broadcast, so a Cut here
// cannot reach any other drone.
void send_heartbeat()
{
    comms::send_cmd(cfg::kPeerMac, cmd::Cmd::Heartbeat, static_cast<uint8_t>(cmd::HeartbeatType::Send),
                    sendq::Priority::Normal);
}
void send_motion(cmd::MotionType t, sendq::Priority p)
{
    comms::send_cmd(cfg::kPeerMac, cmd::Cmd::Motion, static_cast<uint8_t>(t), p, 3);
}

// 15 s cycle, heartbeat at 10 Hz. Expected drone log:
//    2.0 s  Arm                      -> "armed"
//    6.0 s  heartbeat stops
//    6.4 s  (drone side)             -> "failsafe: heartbeat lost, disarming"
//    7.0 s  Arm (still silent)       -> "arm refused: no heartbeat"
//    9.0 s  heartbeat resumes
//   10.0 s  Arm                      -> "armed"
//   13.0 s  Cut                      -> "cut"
void bench_task(void *)
{
    constexpr uint32_t kStepMs = 100, kCycleMs = 15000;
    for (uint32_t ms = 0;; ms += kStepMs) {
        const uint32_t t = ms % kCycleMs;
        const bool silent = (t >= 6000 && t < 9000);

        if (!silent) send_heartbeat();
        if (t == 2000 || t == 7000 || t == 10000) send_motion(cmd::MotionType::Arm, sendq::Priority::High);
        if (t == 13000)                           send_motion(cmd::MotionType::Cut, sendq::Priority::Critical);

        vTaskDelay(pdMS_TO_TICKS(kStepMs));
    }
}


// Drains the rx queue (nothing else does on this board) and prints what the drone
// streams: packets per sensor each second, plus the latest decoded values.
// t_ms is the DRONE's uptime at the sample: if it stops advancing, the data is stale.
void rx_task(void *)
{
    static const char *TAG = "bench_rx";

    unsigned n_imu = 0, n_flow = 0, n_tof = 0, n_batt = 0, n_temp = 0;   // packets in the last second
    bool got_imu = false, got_flow = false, got_tof = false, got_batt = false, got_temp = false;
    cmd::ImuBody imu{}; cmd::FlowBody flow{}; cmd::TofBody tof{}; cmd::ScalarBody batt{}, temp{};

    TickType_t last = xTaskGetTickCount();
    cmd::Message m;

    for (;;) {
        if (xQueueReceive(comms::rx_queue(), &m, pdMS_TO_TICKS(100)) == pdTRUE &&
            m.h.cmd == cmd::Cmd::SensorData) {
            switch (static_cast<cmd::SensorType>(m.h.sub)) {
            case cmd::SensorType::Imu:     imu  = m.get<cmd::ImuBody>();    ++n_imu;  got_imu  = true; break;
            case cmd::SensorType::Flow:    flow = m.get<cmd::FlowBody>();   ++n_flow; got_flow = true; break;
            case cmd::SensorType::Tof:     tof  = m.get<cmd::TofBody>();    ++n_tof;  got_tof  = true; break;
            case cmd::SensorType::Voltage: batt = m.get<cmd::ScalarBody>(); ++n_batt; got_batt = true; break;
            case cmd::SensorType::Temp:    temp = m.get<cmd::ScalarBody>(); ++n_temp; got_temp = true; break;
            case cmd::SensorType::Uwb:     break;
            }
        }

        const TickType_t now = xTaskGetTickCount();
        if (now - last < pdMS_TO_TICKS(1000)) continue;
        last = now;

        ESP_LOGI(TAG, "rx/s: imu=%u flow=%u tof=%u batt=%u temp=%u", n_imu, n_flow, n_tof, n_batt, n_temp);
        n_imu = n_flow = n_tof = n_batt = n_temp = 0;

        if (got_imu)  ESP_LOGI(TAG, "IMU  t=%" PRIu32 " ms acc[%.2f %.2f %.2f] gyro[%.1f %.1f %.1f] rpy[%.1f %.1f %.1f]",
                               imu.t_ms, imu.acc[0], imu.acc[1], imu.acc[2], imu.gyro[0], imu.gyro[1], imu.gyro[2],
                               imu.rpy[0], imu.rpy[1], imu.rpy[2]);
        if (got_flow) ESP_LOGI(TAG, "FLOW t=%" PRIu32 " ms dist=%" PRId32 " mm (q=%u/%u) v=(%.1f, %.1f)",
                               flow.t_ms, flow.dist_mm, flow.range_q, flow.flow_q, flow.vx, flow.vy);
        if (got_tof) {
            unsigned valid = 0; unsigned min_mm = 0xFFFF;
            for (int z = 0; z < 64; z++) if (tof.mm[z] != 0) { ++valid; if (tof.mm[z] < min_mm) min_mm = tof.mm[z]; }
            ESP_LOGI(TAG, "TOF  t=%" PRIu32 " ms valid zones=%u/64 nearest=%u mm", tof.t_ms, valid, valid ? min_mm : 0u);
        }
        if (got_batt) ESP_LOGI(TAG, "BATT t=%" PRIu32 " ms %.2f V", batt.t_ms, batt.value);
        if (got_temp) ESP_LOGI(TAG, "TEMP t=%" PRIu32 " ms %.2f C", temp.t_ms, temp.value);
    }
}

}  // namespace

void bench_controller_start()
{
    if (cmd::is_unicast(cfg::kPeerMac)) {
        xTaskCreatePinnedToCore(bench_task, "bench_ctl", cfg::kStackDefault, nullptr,
                                cfg::kMonitorPrio, nullptr, cfg::kSensorCore);
    } else {
        ESP_LOGE("bench", "cfg::kPeerMac is not set: set it to the DRONE's MAC (printed at its boot). "
                          "Not sending anything; only listening.");
    }
    xTaskCreatePinnedToCore(rx_task, "bench_rx", cfg::kStackDefault, nullptr,
                            cfg::kMonitorPrio, nullptr, cfg::kSensorCore);
}
