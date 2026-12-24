#include "control.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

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
#include "ramp_core.hpp"
#include "report_core.hpp"
#include "telem.hpp"

#include "test.hpp"

namespace control {
namespace {

// The controller we last heard a command or heartbeat from. Events that are not an answer to
// a request (the failsafe tripping) are reported to it. Command task only.
cmd::Mac g_controller{};

// Who started the running test macro, so its "done" / "aborted" goes to them. Command task only.
cmd::Mac g_test_requester{};

// Tell a controller something as a short Cmd::Log packet (24 characters). Fire and forget; the
// call sites also write the same thing to the serial log. Every drone log goes out at one
// priority so they stay in order: a later one overtaking an earlier one would look stale.
void tell_v(const cmd::Mac &to, cmd::LogType level, const char *fmt, va_list ap)
{
    if (!cmd::is_unicast(to)) return;
    const cmd::LogBody body = report::make_body_v(fmt, ap);
    comms::send_cmd(to, cmd::Cmd::Log, static_cast<uint8_t>(level), body,
                    sendq::Priority::High, comms::kDefaultRetries);
}

// ... to whoever just asked.
void tell(const cmd::Mac &to, cmd::LogType level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
void tell(const cmd::Mac &to, cmd::LogType level, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    tell_v(to, level, fmt, ap);
    va_end(ap);
}

// ... to the last controller we heard from, else the configured one (cfg::kPeerMac).
void announce(cmd::LogType level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void announce(cmd::LogType level, const char *fmt, ...)
{
    const cmd::Mac &to = cmd::is_unicast(g_controller) ? g_controller : cfg::kPeerMac;
    va_list ap;
    va_start(ap, fmt);
    tell_v(to, level, fmt, ap);
    va_end(ap);
}

// Stop a running test macro because something made it unsafe or unwanted, and say so.
// The caller has already cut or disarmed the motors.
void abort_test(const char *why)
{
    if (!Test::running()) return;
    Test::abort();
    ESP_LOGW("cmd", "%s aborted: %s", Test::name(), why);
    tell(g_test_requester, cmd::LogType::Warning, "%s aborted: %s", Test::name(), why);
}

// Start a test macro for `from`. Both spin the motors, so both need the live link Prearm needs,
// judged when the command is processed so a stale one that sat in the queue is refused too.
void start_test(Test::Kind kind, const cmd::Mac &from, bool link_alive, int64_t now)
{
    const char *name = kind == Test::Kind::Ramp ? "ramp" : kind == Test::Kind::Corner ? "corner"
                     : kind == Test::Kind::BiasCorner ? "bias" : kind == Test::Kind::Liftoff ? "liftoff" : "test";
    if (!link_alive) {
        ESP_LOGW("cmd", "%s refused: no heartbeat", name);
        tell(from, cmd::LogType::Warning, "%s refused: no link", name);
        return;
    }
    switch (Test::start(kind, now)) {
    case Test::Start::Started:
        g_test_requester = from;
        ESP_LOGI("cmd", "%s started", name);
        tell(from, cmd::LogType::Info, "%s started", name);
        break;
    case Test::Start::Busy:
        tell(from, cmd::LogType::Warning, "%s busy", name);
        break;
    case Test::Start::ImuFailed:
        tell(from, cmd::LogType::Error, "%s: IMU failed", name);
        break;
    case Test::Start::ArmFailed:
        tell(from, cmd::LogType::Error, "%s: arm failed", name);
        break;
    case Test::Start::BatteryFailed:
        tell(from, cmd::LogType::Error, "%s: no battery", name);
        break;
    case Test::Start::LowBattery:
        tell(from, cmd::LogType::Warning, "%s: battery low", name);
        break;
    }
}

// The four motor strengths, two per packet (24 characters is all a log line holds).
void tell_strengths(const cmd::Mac &to)
{
    const float s0 = cfg::gMotorStrength[0].load(), s1 = cfg::gMotorStrength[1].load();
    const float s2 = cfg::gMotorStrength[2].load(), s3 = cfg::gMotorStrength[3].load();
    ESP_LOGI("cmd", "strengths %.3f %.3f %.3f %.3f", s0, s1, s2, s3);
    tell(to, cmd::LogType::Info, "m1 %.3f m2 %.3f", s0, s1);
    tell(to, cmd::LogType::Info, "m3 %.3f m4 %.3f", s2, s3);
}

// Cmd::Config / SetParam: one live-tunable value. Out-of-range and unknown keys are refused, not clamped:
// a typo should not silently become a different number.
void set_param(const cmd::Mac &from, const cmd::SetParamBody &p)
{
    const unsigned key = p.key;
    if (key >= static_cast<unsigned>(cmd::Param::MotorStrength1) && key <= static_cast<unsigned>(cmd::Param::MotorStrength4)) {
        const int i = static_cast<int>(key) - static_cast<int>(cmd::Param::MotorStrength1);
        if (!std::isfinite(p.value) || p.value < cfg::kStrengthMin || p.value > cfg::kStrengthMax) {
            tell(from, cmd::LogType::Warning, "m%d str: %.2f..%.2f only", i + 1, cfg::kStrengthMin, cfg::kStrengthMax);
            return;
        }
        cfg::gMotorStrength[i].store(p.value);
        ESP_LOGI("cmd", "motor %d strength = %.3f", i + 1, p.value);
        tell(from, cmd::LogType::Info, "m%d strength %.3f", i + 1, p.value);
        return;
    }
    tell(from, cmd::LogType::Warning, "unknown param %u", key);
}

void reset_params()
{
    for (auto &s : cfg::gMotorStrength) s.store(1.0f);
}

// "rose: m1 m4" for the corners whose bit is set.
void tell_rose(const cmd::Mac &to, uint8_t mask)
{
    char buf[25] = "rose first:";
    size_t n = std::strlen(buf);
    for (int i = 0; i < 4; i++) {
        if (mask & (1u << i)) n += static_cast<size_t>(std::snprintf(buf + n, sizeof(buf) - n, " m%d", i + 1));
    }
    tell(to, cmd::LogType::Info, "%s", buf);
}

// What a macro reports when it ends on its own. The ramp is the interesting one: the duty at
// which the drone first moved.
void report_test_event(Test::Event e)
{
    static const char *TAG = "cmd";
    switch (e) {
    case Test::Event::None:
        break;
    case Test::Event::Done:
        ESP_LOGI(TAG, "test done");
        tell(g_test_requester, cmd::LogType::Info, "test done");
        break;
    case Test::Event::Lifted:
        // The duty depends on the pack (it was 78% at 7.8 V and about 80% at 7.7 V); duty x pack volts, the
        // effective motor voltage, barely moves, so it is the number to compare between runs.
        ESP_LOGI(TAG, "ramp: motion (%s) at %.1f%%, %.2f V, drive %.2f V", Test::trigger(),
                 Test::duty() * 100.0f, Test::pack_volts(), Test::drive_volts());
        tell(g_test_requester, cmd::LogType::Info, "lift at %.1f%% by %s", Test::duty() * 100.0f, Test::trigger());
        tell(g_test_requester, cmd::LogType::Info, "%.2f V -> %.2f V drive", Test::pack_volts(), Test::drive_volts());
        tell(g_test_requester, cmd::LogType::Info, "%s %.1f (lim %.1f)", Test::trigger(), Test::trigger_value(), Test::trigger_limit());
        break;
    case Test::Event::CapReached:
        ESP_LOGW(TAG, "ramp: no motion up to %.0f%%, pack %.2f V", Test::duty() * 100.0f, Test::pack_volts());
        tell(g_test_requester, cmd::LogType::Warning, "no lift by %.0f%%, %.1f V", Test::duty() * 100.0f, Test::pack_volts());
        break;
    case Test::Event::SensorFault:
        tell(g_test_requester, cmd::LogType::Error, "%s: IMU fault", Test::name());
        break;
    case Test::Event::LowBattery:
        tell(g_test_requester, cmd::LogType::Warning, "%s: low batt %.2f V", Test::name(), Test::pack_volts());
        break;
    case Test::Event::NotStill:
        tell(g_test_requester, cmd::LogType::Warning, "%s: not still", Test::name());
        break;
    case Test::Event::NotLevel:
        ESP_LOGW(TAG, "corner: drone did not settle back to flat");
        tell(g_test_requester, cmd::LogType::Warning, "%s: not level, %d/4", Test::name(), Test::lifted_count());
        break;
    case Test::Event::CornerResult: {
        // m1..m4 are motor indices 0..3 (kMotorPins order), not a claim about where they sit on the frame
        const int m = Test::corner() + 1;
        const char *by = Test::corner_trigger_name(Test::corner());
        if (Test::corner_bias_tipped()) {
            // the three held motors alone set a detector off, before this corner's motor even started
            ESP_LOGW(TAG, "corner m%d: %s tripped with only the bias, duty %.1f%%, drive %.2f V", m, by,
                     Test::duty() * 100.0f, Test::drive_volts());
            tell(g_test_requester, cmd::LogType::Warning, "m%d bias tip %.1fV %s", m, Test::drive_volts(), by);
        } else if (Test::corner_lifted()) {
            ESP_LOGI(TAG, "corner m%d lifted at %.1f%%, drive %.2f V (%s)", m, Test::duty() * 100.0f, Test::drive_volts(), by);
            tell(g_test_requester, cmd::LogType::Info, "m%d lift %.1f%% (%.2fV)", m, Test::duty() * 100.0f, Test::drive_volts());
        } else {
            ESP_LOGW(TAG, "corner m%d: no lift by %.0f%%", m, Test::duty() * 100.0f);
            tell(g_test_requester, cmd::LogType::Warning, "m%d no lift by %.0f%%", m, Test::duty() * 100.0f);
        }
        if (Test::corner_trigger_name(Test::corner())[0] != '-') {   // how far past its limit the detector was
            tell(g_test_requester, cmd::LogType::Info, "m%d %s %.1f (lim %.1f)", m, by, Test::trigger_value(), Test::trigger_limit());
        }
        break;
    }
    case Test::Event::Waiting:
        if (Test::wait_reason() == Test::Wait::Flat) {
            ESP_LOGW(TAG, "%s: waiting for the drone to be flat again", Test::name());
            tell(g_test_requester, cmd::LogType::Info, "waiting: r%+.0f p%+.0f off", Test::level_error_roll(), Test::level_error_pitch());
        } else {
            ESP_LOGW(TAG, "%s: waiting for the drone to be left alone", Test::name());
            tell(g_test_requester, cmd::LogType::Info, "waiting: not still");
        }
        break;
    case Test::Event::CornerSummary: {
        float mult[4];
        if (Test::ratios(mult)) {
            ESP_LOGI(TAG, "corner multipliers: %.3f %.3f %.3f %.3f", mult[0], mult[1], mult[2], mult[3]);
            tell(g_test_requester, cmd::LogType::Info, "mult %.2f %.2f %.2f %.2f", mult[0], mult[1], mult[2], mult[3]);
        } else {
            tell(g_test_requester, cmd::LogType::Warning, "%s: %d/4 lifted", Test::name(), Test::lifted_count());
        }
        // which detector ended each corner: if it is the same noisy one every time, switch it off in config.hpp
        tell(g_test_requester, cmd::LogType::Info, "by: %s %s %s %s", Test::corner_trigger_name(0),
             Test::corner_trigger_name(1), Test::corner_trigger_name(2), Test::corner_trigger_name(3));
        if (Test::bias_tipped_count() > 0) {
            const ramp::BiasAdvice adv = ramp::advise_bias(Test::min_bias_tipped_drive(), cfg::kBiasDriveVolts,
                                                           cfg::kBiasSaneFrac, 0.9f);
            if (adv.kind == ramp::BiasAdvice::Kind::LowerBias) {
                tell(g_test_requester, cmd::LogType::Info, "try bias <= %.1f V", adv.volts);
            } else {   // tipped far below the bias level: not physical, so the sensors, not the bias
                tell(g_test_requester, cmd::LogType::Warning, "tips far below bias");
            }
        }
        break;
    }
    case Test::Event::ArmFailed:
        tell(g_test_requester, cmd::LogType::Error, "%s: arm failed", Test::name());
        break;
    case Test::Event::PreflightTilt:
        ESP_LOGW(TAG, "liftoff: not level at the start");
        tell(g_test_requester, cmd::LogType::Warning, "not level r%+.1f p%+.1f", Test::liftoff().roll, Test::liftoff().pitch);
        break;
    case Test::Event::NoRangeSensor:
        tell(g_test_requester, cmd::LogType::Warning, "%s: no range sensor", Test::name());
        break;
    case Test::Event::LiftoffLevel: {
        const Test::LiftoffReport &L = Test::liftoff();
        ESP_LOGI(TAG, "liftoff: level, up %d mm, tilt r%+.1f p%+.1f at the end of the hold", static_cast<int>(L.rise_mm), L.roll, L.pitch);
        tell(g_test_requester, cmd::LogType::Info, "level lift %d mm", static_cast<int>(L.rise_mm));
        tell(g_test_requester, cmd::LogType::Info, "held r%+.1f p%+.1f", L.roll, L.pitch);
        tell(g_test_requester, cmd::LogType::Info, "balanced: no change");
        break;
    }
    case Test::Event::LiftoffTip: {
        const Test::LiftoffReport &L = Test::liftoff();
        tell(g_test_requester, cmd::LogType::Warning, "%s %.2fV %s, cut", L.in_air ? "air tip" : "lift tip", Test::drive_volts(), L.trigger);
        tell(g_test_requester, cmd::LogType::Info, "r%+.1f p%+.1f %.0fdps", L.roll, L.pitch, L.rate_dps);
        if (L.have_estimate) {
            tell_rose(g_test_requester, L.rose_mask);
            ESP_LOGI(TAG, "liftoff: proposed strengths %.3f %.3f %.3f %.3f (using %.3f %.3f %.3f %.3f)",
                     L.estimate[0], L.estimate[1], L.estimate[2], L.estimate[3],
                     L.strength[0], L.strength[1], L.strength[2], L.strength[3]);
            tell(g_test_requester, cmd::LogType::Info, "est m1 %.3f m2 %.3f", L.estimate[0], L.estimate[1]);
            tell(g_test_requester, cmd::LogType::Info, "est m3 %.3f m4 %.3f", L.estimate[2], L.estimate[3]);
            tell(g_test_requester, cmd::LogType::Info, "apply est? y/n");
        } else {
            tell(g_test_requester, cmd::LogType::Info, "no estimate");
        }
        break;
    }
    }
}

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
            abort_test("cut");
        }
        motors::update_all();

        // Link-loss failsafe. Runs every tick, not only when a packet arrives,
        // because the failure it catches is packets NOT arriving.
        if (link.trip(esp_timer_get_time(), motors::any_armed())) {
            ESP_LOGW(TAG, "failsafe: heartbeat lost, disarming");
            motors::disarm_all(cfg::kFailsafeRampMs);
            abort_test("link");
            announce(cmd::LogType::Warning, "failsafe: link lost");
        }

        // Test macro: stepped here every tick, so the failsafe above and the Cut check keep running.
        // While a macro only has the motors prearmed (0%), the failsafe above has nothing to disarm,
        // so check the link here: never go on to arm without one.
        if (Test::running() && !motors::any_armed() && !link.alive(esp_timer_get_time())) {
            abort_test("link");
        }
        report_test_event(Test::step(esp_timer_get_time()));

        if (xQueueReceive(comms::rx_queue(), &m, wait) != pdTRUE) continue;
        g_controller = m.src;   // whoever is talking to us is who we report to

        switch (m.h.cmd) {
        case cmd::Cmd::Motion:
            switch (static_cast<cmd::MotionType>(m.h.sub)) {
            case cmd::MotionType::Prearm:
                if (Test::running()) {
                    tell(m.src, cmd::LogType::Warning, "busy: test running");
                    break;
                }
                // Never arm without a live link, or the failsafe would disarm it
                // on the next tick. Judged when the command is processed, so a
                // stale Prearm that sat in the queue is refused too.
                if (link.alive(esp_timer_get_time())) {
                    motors::prearm_all();
                    ESP_LOGI(TAG, "prearmed");
                    tell(m.src, cmd::LogType::Info, "prearmed");
                } else {
                    ESP_LOGW(TAG, "prearm refused: no heartbeat");
                    tell(m.src, cmd::LogType::Warning, "prearm refused: no link");
                }
                break;
            case cmd::MotionType::Arm:
                if (Test::running()) {
                    tell(m.src, cmd::LogType::Warning, "busy: test running");
                    break;
                }
                motors::arm_all();
                ESP_LOGI(TAG, "armed");
                tell(m.src, cmd::LogType::Info, "armed");
                break;
            case cmd::MotionType::Disarm:
                motors::disarm_all();
                abort_test("disarm");
                ESP_LOGI(TAG, "disarm");
                tell(m.src, cmd::LogType::Info, "disarmed");
                break;
            case cmd::MotionType::Cut:
                motors::cut_all();
                abort_test("cut");
                ESP_LOGW(TAG, "cut");
                tell(m.src, cmd::LogType::Warning, "CUT");
                break;
            case cmd::MotionType::SetAltitude:
                ESP_LOGI(TAG, "alt=%.2f", m.get<cmd::Float1>().f);
                tell(m.src, cmd::LogType::Warning, "unsupported cmd %u/%u",
                     static_cast<unsigned>(m.h.cmd), static_cast<unsigned>(m.h.sub));
                break;
            default:   // not implemented yet: say so instead of silently dropping it
                tell(m.src, cmd::LogType::Warning, "unsupported cmd %u/%u",
                     static_cast<unsigned>(m.h.cmd), static_cast<unsigned>(m.h.sub));
                break;
            }
            break;

        case cmd::Cmd::MotionRaw:   // no mixer/PID behind these yet
            tell(m.src, cmd::LogType::Warning, "unsupported cmd %u/%u",
                 static_cast<unsigned>(m.h.cmd), static_cast<unsigned>(m.h.sub));
            break;

        case cmd::Cmd::Config:
            switch (static_cast<cmd::ConfigType>(m.h.sub)) {
            case cmd::ConfigType::SetParam:
                set_param(m.src, m.get<cmd::SetParamBody>());
                break;
            case cmd::ConfigType::GetParam:   // any key: all of them are the same four numbers
                tell_strengths(m.src);
                break;
            case cmd::ConfigType::Reset:
                reset_params();
                ESP_LOGI(TAG, "tunables reset");
                tell_strengths(m.src);
                break;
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
            case cmd::SensorAction::RequestData: {   // one-shot; telem rejects ids it doesn't know
                const uint8_t sensor = m.get<cmd::SensorSel>().sensor;
                const sendq::PushResult r = telem::request(static_cast<cmd::SensorType>(sensor), m.src);
                if (r != sendq::PushResult::Ok && r != sendq::PushResult::OkEvicted) {
                    // no sample yet, or a sensor with no packet (uwb): answer anyway so the
                    // controller is not left waiting
                    tell(m.src, cmd::LogType::Warning, "no data: sensor %u", static_cast<unsigned>(sensor));
                }
                break;
            }
            case cmd::SensorAction::Restart:
                ESP_LOGW(TAG, "sensor restart not implemented");
                tell(m.src, cmd::LogType::Warning, "restart not impl");
                break;
            }
            break;
        case cmd::Cmd::Test: {
            const int64_t now = esp_timer_get_time();
            switch (static_cast<cmd::TestType>(m.h.sub)) {
            case cmd::TestType::Test: start_test(Test::Kind::Spin, m.src, link.alive(now), now); break;
            case cmd::TestType::Ramp: start_test(Test::Kind::Ramp, m.src, link.alive(now), now); break;
            case cmd::TestType::Corner: start_test(Test::Kind::Corner, m.src, link.alive(now), now); break;
            case cmd::TestType::BiasCorner: start_test(Test::Kind::BiasCorner, m.src, link.alive(now), now); break;
            case cmd::TestType::Liftoff: start_test(Test::Kind::Liftoff, m.src, link.alive(now), now); break;
            case cmd::TestType::Accept:   // "y" to the liftoff test's proposal
                if (Test::apply_estimate()) {
                    ESP_LOGI(TAG, "liftoff estimate applied");
                    tell(m.src, cmd::LogType::Info, "strengths set");
                    tell_strengths(m.src);
                } else {
                    tell(m.src, cmd::LogType::Warning, "no estimate pending");
                }
                break;
            case cmd::TestType::Decline:  // "n"
                tell(m.src, cmd::LogType::Info, Test::discard_estimate() ? "estimate dropped" : "no estimate pending");
                break;
            }
            break;
        }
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
