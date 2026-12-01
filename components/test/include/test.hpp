#pragma once
#include <cstdint>

// The drone's built-in test macro, run as a state machine so it never blocks the control task.
// That task also runs the failsafe, the motor ramps and the Cut check every tick; a macro that
// waited inside it (vTaskDelay) would freeze all three, and the motors are single-owner (see
// motors.hpp), so the macro cannot simply run in a task of its own either.
//
// Everything here must be called from the control task.
class Test {
public:
    enum class Start : uint8_t { Started, Busy, ImuFailed, ArmFailed };
    enum class Event : uint8_t { None, Done };

    // Begin the macro: IMU check, prearm, arm, then spin for a second.
    static Start start(int64_t now_us);

    // Advance it. Call every control tick. Done = it finished on its own (the motors were
    // told to ramp down).
    static Event step(int64_t now_us);

    // Forget the running macro. The caller has already cut or disarmed the motors.
    static void abort();

    static bool    running();
    static uint8_t progress();   // 0 idle, 1 IMU check, 2 IMU ok, 3 prearmed, 4 spinning, 5 finished
};
