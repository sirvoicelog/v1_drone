#include "motors.hpp"

#include <cmath>
#include <cstdint>

#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "config.hpp"

static_assert(sizeof(cfg::kMotorPins) / sizeof(cfg::kMotorPins[0]) == motors::kCount,
              "cfg::kMotorPins size doesn't match motors::kCount");

namespace motors {
namespace {

constexpr ledc_mode_t kMode = LEDC_LOW_SPEED_MODE;

class Motor {
public:
    esp_err_t init(ledc_channel_t channel, gpio_num_t pin)
    {
        ledc_channel_config_t c = {};
        c.speed_mode = kMode;
        c.timer_sel  = LEDC_TIMER_0;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.duty       = 0;
        c.hpoint     = 0;
        c.gpio_num   = pin;
        c.channel    = channel;

        const esp_err_t err = ledc_channel_config(&c);
        if (err == ESP_OK) ch_ = channel;
        return err;
    }

    void prearm()
    {
        if (ch_ == LEDC_CHANNEL_MAX || disarming_) return;   // wait for a disarm to finish
        ledc_set_duty(kMode, ch_, 0);                         // re-enable output after a cut()
        ledc_update_duty(kMode, ch_);
        target_ = 0.0f;
        prearmed_  = true;
    }

    void arm()
    {
        if (!prearmed_ || ch_ == LEDC_CHANNEL_MAX || disarming_) return;
        armed_     = true;
        prearmed_  = false;
        target_    = cfg::kArmDuty;
        ledc_set_duty(kMode, ch_, static_cast<uint32_t>(target_ * cfg::kPwmMaxDuty));
        ledc_update_duty(kMode, ch_);
    }

    void disarm(int ramp_ms = -1)
    {
        if (!armed_ || ch_ == LEDC_CHANNEL_MAX) return;
        if (ramp_ms < 0) ramp_ms = static_cast<int>(cfg::kLedcMaxRampMs * target_);
        if (ramp_ms < kMinDisarmMs) ramp_ms = kMinDisarmMs;

        ledc_set_fade_with_time(kMode, ch_, 0, ramp_ms);
        ledc_fade_start(kMode, ch_, LEDC_FADE_NO_WAIT);
        target_      = 0.0f;
        disarming_   = true;
        disarm_done_ = esp_timer_get_time() + static_cast<int64_t>(ramp_ms + 20) * 1000;  // small margin
    }

    // Emergency: output low immediately, fade cancelled, no waiting.
    void cut()
    {
        armed_     = false;
        disarming_ = false;
        target_    = 0.0f;
        if (ch_ == LEDC_CHANNEL_MAX) return;
        ledc_stop(kMode, ch_, 0);
    }

    // Finishes a slow disarm once the fade is done.
    void update()
    {
        if (!disarming_) return;
        if (duty() == 0 || esp_timer_get_time() >= disarm_done_) {
            ledc_stop(kMode, ch_, 0);
            armed_     = false;
            disarming_ = false;
        }
    }

    void ramp(float value, int ramp_ms)
    {
        if (!armed_ || disarming_ || ch_ == LEDC_CHANNEL_MAX) return;
        value = clamp01(value);
        if (ramp_ms < 0) ramp_ms = static_cast<int>(cfg::kLedcMaxRampMs * std::fabs(value - target_));
        const uint32_t d = static_cast<uint32_t>(value * cfg::kPwmMaxDuty);

        ledc_set_fade_with_time(kMode, ch_, d, ramp_ms);
        ledc_fade_start(kMode, ch_, LEDC_FADE_NO_WAIT);
        target_ = value;
    }

    void set(float value)
    {
        if (!armed_ || disarming_ || ch_ == LEDC_CHANNEL_MAX) return;
        value = clamp01(value);
        const uint32_t d = static_cast<uint32_t>(value * cfg::kPwmMaxDuty);

        ledc_set_duty(kMode, ch_, d);
        ledc_update_duty(kMode, ch_);
        target_ = value;
    }

    bool  armed()  const { return armed_; }
    float target() const { return target_; }

private:
    static constexpr int kMinDisarmMs = 50;

    static float clamp01(float v)
    {
        if (!(v > 0.0f)) return 0.0f;   // also catches NaN
        return v > 1.0f ? 1.0f : v;
    }

    uint32_t duty() const { return ch_ == LEDC_CHANNEL_MAX ? 0 : ledc_get_duty(kMode, ch_); }

    bool           prearmed_       = false;
    bool           armed_       = false;
    bool           disarming_   = false;
    int64_t        disarm_done_ = 0;
    float          target_      = 0.0f;
    ledc_channel_t ch_          = LEDC_CHANNEL_MAX;
};

Motor g_motors[kCount];

bool valid(int i) { return i >= 0 && i < kCount; }

}  // namespace

void init()
{
    ledc_timer_config_t t = {};
    t.speed_mode      = kMode;
    t.timer_num       = LEDC_TIMER_0;
    t.duty_resolution = cfg::kPwmRes;
    t.freq_hz         = cfg::kPwmFreqHz;
    t.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ESP_ERROR_CHECK(ledc_fade_func_install(0));   // once only

    for (int i = 0; i < kCount; i++) {
        ESP_ERROR_CHECK(g_motors[i].init(
            static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + i), cfg::kMotorPins[i]));
    }
}

void prearm_all()               { for (auto &m : g_motors) m.prearm(); }
void arm_all()                  { for (auto &m : g_motors) m.arm(); }
void disarm_all(int ramp_ms) { for (auto &m : g_motors) m.disarm(ramp_ms); }
void cut_all()               { for (auto &m : g_motors) m.cut(); }
void update_all()            { for (auto &m : g_motors) m.update(); }

void  set(int i, float v)          { if (valid(i)) g_motors[i].set(v); }
void  ramp(int i, float v, int ms) { if (valid(i)) g_motors[i].ramp(v, ms); }
bool  armed(int i)                 { return valid(i) && g_motors[i].armed(); }
bool  any_armed()                  { for (auto &m : g_motors) if (m.armed()) return true; return false; }
float target(int i)                { return valid(i) ? g_motors[i].target() : 0.0f; }

}  // namespace motors
