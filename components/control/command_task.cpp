#include "control.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "comms.hpp"
#include "config.hpp"
#include "failsafe.hpp"
#include "motors.hpp"
#include "protocol.hpp"
#include "telem.hpp"

namespace control {
namespace {

void command_task(void *)
{
    static const char *TAG = "cmd";

    // At the default 100 Hz tick, pdMS_TO_TICKS(5) is 0 and xQueueReceive would
    // never block: this task would spin at high priority and starve the idle task.
    TickType_t wait = pdMS_TO_TICKS(5);
    if (wait == 0) wait = 1;

    failsafe::LinkMonitor link(static_cast<int64_t>(cfg::kHeartbeatTimeoutMs) * 1000);
    cmd::Message m;

    for (;;) {
        if (comms::cut_requested()) {   // ahead of the queue, every iteration
            motors::cut_all();
            comms::clear_cut();
        }
        motors::update_all();

        // Link-loss failsafe. Runs every tick, not only when a packet arrives,
        // because the failure it catches is packets NOT arriving.
        if (link.trip(esp_timer_get_time(), motors::any_armed())) {
            ESP_LOGW(TAG, "failsafe: heartbeat lost, disarming");
            motors::disarm_all(cfg::kFailsafeRampMs);
        }

        if (xQueueReceive(comms::rx_queue(), &m, wait) != pdTRUE) continue;

        switch (m.h.cmd) {
        case cmd::Cmd::Motion:
            switch (static_cast<cmd::MotionType>(m.h.sub)) {
            case cmd::MotionType::Arm:
                // Never arm without a live link, or the failsafe would disarm it
                // on the next tick. Judged when the command is processed, so a
                // stale Arm that sat in the queue is refused too.
                if (link.alive(esp_timer_get_time())) {
                    motors::arm_all();
                    ESP_LOGI(TAG, "armed");
                } else {
                    ESP_LOGW(TAG, "arm refused: no heartbeat");
                }
                break;
            case cmd::MotionType::Disarm:
                motors::disarm_all();
                ESP_LOGI(TAG, "disarm");
                break;
            case cmd::MotionType::Cut:
                motors::cut_all();
                ESP_LOGW(TAG, "cut");
                break;
            case cmd::MotionType::SetAltitude:
                ESP_LOGI(TAG, "alt=%.2f", m.get<cmd::Float1>().f);
                break;
            default: break;   // not implemented yet
            }
            break;

        case cmd::Cmd::Heartbeat:
            switch (static_cast<cmd::HeartbeatType>(m.h.sub)) {
            case cmd::HeartbeatType::Send:      // "I'm alive"
                link.heartbeat(m.rx_us);
                break;
            case cmd::HeartbeatType::Request:   // "are you alive?" -> answer
                comms::send_cmd(m.src, cmd::Cmd::Heartbeat,          // answer the one who asked
                                static_cast<uint8_t>(cmd::HeartbeatType::Send),
                                sendq::Priority::Low);
                break;
            }
            break;

        case cmd::Cmd::SensorReq:
            switch (static_cast<cmd::SensorAction>(m.h.sub)) {
            case cmd::SensorAction::RequestData:   // one-shot; telem rejects ids it doesn't know
                telem::request(static_cast<cmd::SensorType>(m.get<cmd::SensorSel>().sensor), m.src);
                break;
            case cmd::SensorAction::Restart:
                ESP_LOGW(TAG, "sensor restart not implemented");
                break;
            }
            break;

        default: break;
        }
    }
}

}  // namespace

void start()
{
    xTaskCreatePinnedToCore(command_task, "command", cfg::kStackDefault, nullptr,
                            cfg::kCmdPrio, nullptr, cfg::kPidCore);
}

}  // namespace control
