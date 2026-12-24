#pragma once

namespace motors {

constexpr int kCount = 4;

// Configure the PWM timer and all channels. Call once, before anything else here.
void init();

// All of these must be called from ONE task (the control task). They are not
// thread-safe on purpose: a single owner is what makes Cut reliable.
void prearm_all();
void arm_all();
void disarm_all(int ramp_ms = -1);   // ramp down, then output off
void cut_all();                      // emergency: output low immediately
void update_all();                   // call every control tick; finishes slow disarms

// Per-motor output, value 0.0..1.0 (clamped, NaN -> 0). Ignored unless armed.
void set(int i, float value);                     // immediate: use for the PID/mixer output
void ramp(int i, float value, int ramp_ms = -1);  // hardware fade: arm/spin-up only

bool  armed(int i);
bool  any_armed();       // true while any motor is armed, including during a ramp-down
float target(int i);

}  // namespace motors
