#pragma once
#include <cstdint>

// The drone's built-in test macros, run as state machines so they never block the control task.
// That task also runs the failsafe, the motor ramps and the Cut check every tick; a macro that
// waited inside it (vTaskDelay) would freeze all three, and the motors are single-owner (see
// motors.hpp), so a macro cannot simply run in a task of its own either.
//
//   Spin  "drone d test test"  IMU check, prearm, arm, spin for a second, ramped disarm.
//   Ramp  "drone d test ramp"  Raise all motors slowly until a sensor sees motion (the lift-off
//                              duty), the duty cap, or a fault. Then ramp down.
//
// Everything here must be called from the control task.
class Test {
public:
    enum class Kind  : uint8_t { Spin, Ramp };
    enum class Start : uint8_t { Started, Busy, ImuFailed, ArmFailed, BatteryFailed, LowBattery };
    enum class Event : uint8_t { None, Done, Lifted, CapReached, SensorFault, LowBattery, ArmFailed };

    // Begin a macro. Ramp refuses to start without a battery reading, or below the minimum voltage.
    static Start start(Kind kind, int64_t now_us);

    // Advance it. Call every control tick. Anything but None means it just ended on its own and
    // the motors were told to ramp down.
    static Event step(int64_t now_us);

    // Forget the running macro. The caller has already cut or disarmed the motors.
    static void abort();

    static bool        running();
    static uint8_t     progress();   // 0 idle ... 5 finished
    static const char *name();       // "test" or "ramp": what is running, or ran last

    // Ramp results, valid once it has ended (Lifted, CapReached, LowBattery):
    static float       duty();        // duty it had reached, 0..1
    static float       pack_volts();  // pack voltage at that moment
    static const char *trigger();     // which detector fired: "tilt", "gyro", "flow", "tof"
};
