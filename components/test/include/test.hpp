#pragma once
#include <cstdint>

// The drone's built-in test macros, run as state machines so they never block the control task.
// That task also runs the failsafe, the motor ramps and the Cut check every tick; a macro that
// waited inside it (vTaskDelay) would freeze all three, and the motors are single-owner (see
// motors.hpp), so a macro cannot simply run in a task of its own either.
//
//   Spin    "drone d test test"    IMU check, prearm, arm, spin for a second, ramped disarm.
//   Ramp    "drone d test ramp"    All four motors up slowly until a sensor sees motion (the
//                                  first-lift duty), the duty cap, or a fault. Then ramp down.
//   Corner  "drone d test corner"  The same, one motor at a time, with a pause between corners
//                                  and a check that the drone is flat again before the next one.
//                                  Result: a multiplier per motor.
//   Bias    "drone d test bias_corner"  The corner test with the other three motors held near lift
//                                  (kBiasDriveVolts) while one ramps: a corner that cannot lift
//                                  alone usually can this way. A corner whose bias alone tips the
//                                  drone is recorded as "bias tipped" and the run goes on.
//
// Ramp and Corner start with a quiet baseline. Its roll/pitch average is the "flat" reference
// for the run (flat()), taken only if the drone was still.
//
// Everything here must be called from the control task.
class Test {
public:
    enum class Kind  : uint8_t { Spin, Ramp, Corner, BiasCorner };
    enum class Start : uint8_t { Started, Busy, ImuFailed, ArmFailed, BatteryFailed, LowBattery };
    enum class Event : uint8_t {
        None,
        Done,           // spin finished
        Lifted,         // ramp: motion detected
        CapReached,     // ramp: cap reached, nothing moved
        SensorFault,    // IMU missing, stale, or too few packets
        LowBattery,     // pack sagged below the minimum
        ArmFailed,
        NotStill,       // the drone was being held or bumped during the baseline
        NotLevel,       // corner: it did not settle back to flat in time
        CornerResult,   // corner: one corner finished (corner(), corner_lifted(), duty(), drive_volts())
        CornerSummary,  // corner: all four done (ratios(), lifted_count())
    };

    // Begin a macro. Ramp and Corner refuse to start without a battery reading, or below the
    // minimum voltage.
    static Start start(Kind kind, int64_t now_us);

    // Advance it. Call every control tick. CornerResult does not end the run (the next corner
    // follows); every other event but None means it just ended and the motors were told to ramp down.
    static Event step(int64_t now_us);

    // Forget the running macro. The caller has already cut or disarmed the motors.
    static void abort();

    static bool        running();
    static uint8_t     progress();   // 0 idle ... 5 finished
    static const char *name();       // "test", "ramp", "corner" or "bias": what is running, or ran last

    // Ramp / corner results:
    static float       duty();         // duty it had reached, 0..1
    static float       pack_volts();   // pack voltage at that moment
    static float       drive_volts();  // duty x pack volts: the effective motor voltage. It stays
                                       // about the same as the pack sags, unlike the duty.
    static const char *trigger();      // which detector fired: "tilt", "gyro", "flow", "tof"

    // The flat reference of the current or last ramp/corner run (degrees). False if none was taken.
    static bool        flat(float &roll_deg, float &pitch_deg);

    // Corner test:
    static int         corner();         // 0..3: the corner in progress, or the one a CornerResult is about
    static bool        corner_lifted();  // did that corner lift (false = it reached the cap)
    static bool        corner_bias_tipped();     // bias test: the held motors alone tipped it (duty()/drive_volts() = the bias level)
    static int         bias_tipped_count();
    static float       min_bias_tipped_drive();  // lowest drive (volts) at which the bias alone tipped it; 0 if never
    static bool        ratios(float mult[4]);   // multiplier per motor; false unless all four lifted
    static int         lifted_count();
};
