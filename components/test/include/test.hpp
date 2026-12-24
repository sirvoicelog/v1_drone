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
//   Liftoff "drone d test liftoff"  Off the ground and straight back down. All four motors come up
//                                  together, each at (common duty / its strength), where the strengths are
//                                  cfg::gMotorStrength: set them live, run it, look. Preflight: level, still,
//                                  and a range sensor. If it TIPS the motors are cut at once (not ramped), the
//                                  tilt is reported, and better strengths are PROPOSED: the proposal waits for
//                                  Accept ("y") or Decline ("n"). If it RISES level it holds for a moment and
//                                  ramps down.
//
// Ramp and Corner start with a quiet baseline. Its roll/pitch average is the "flat" reference
// for the run (flat()), taken only if the drone was still.
//
// Everything here must be called from the control task.
class Test {
public:
    enum class Kind  : uint8_t { Spin, Ramp, Corner, BiasCorner, Liftoff };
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
        Waiting,        // corner: paused until the drone is flat / left alone (once per wait); the run goes on
        LiftoffTip,     // liftoff: it tipped, the motors were cut (liftoff(): where, how fast, the proposal)
        LiftoffLevel,   // liftoff: it went up level, held, and was ramped down (liftoff().rise_mm)
        PreflightTilt,  // liftoff: not level at the start (liftoff().roll / pitch = how far off)
        NoRangeSensor,  // liftoff: neither flow nor ToF is reporting, so a rise could not be seen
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
    static float       trigger_value();  // how far past its reference that detector was (degrees, deg/s or mm)
    static float       trigger_limit();  // ... and the limit it crossed: tells you how close to noise a detection was

    // The flat reference of the current or last ramp/corner run (degrees). False if none was taken.
    static bool        flat(float &roll_deg, float &pitch_deg);

    // What a Waiting event is about
    enum class Wait : uint8_t { Flat, Still };
    static Wait        wait_reason();
    static float       level_error_roll();    // Flat: how far roll / pitch are from the flat reference (degrees)
    static float       level_error_pitch();

    // Corner test:
    static int         corner();         // 0..3: the corner in progress, or the one a CornerResult is about
    static bool        corner_lifted();  // did that corner lift (false = it reached the cap)
    static const char *corner_trigger_name(int corner);   // "tilt", "gyro", "flow", "tof", or "-" if no detector fired for it
    static bool        corner_bias_tipped();     // bias test: the held motors alone tipped it (duty()/drive_volts() = the bias level)
    static int         bias_tipped_count();
    static float       min_bias_tipped_drive();  // lowest drive (volts) at which the bias alone tipped it; 0 if never
    static bool        ratios(float mult[4]);   // multiplier per motor; false unless all four lifted
    static int         lifted_count();

    // Liftoff test. Valid after LiftoffTip / LiftoffLevel / PreflightTilt (and strength[] from the start).
    struct LiftoffReport {
        bool        in_air = false;        // tip: it had already left the ground (hover or descent), not tipped AT lift
        const char *trigger = "-";         // tip: "tilt" or "gyro"
        float       roll = 0.0f, pitch = 0.0f;   // tip / level: tilt from the flat reference (degrees); preflight: absolute tilt
        float       rate_dps = 0.0f;       // tip: roll/pitch rotation rate at the cut
        int32_t     rise_mm = 0;           // level: how high it was at the end of the hold
        float       strength[4] = {1, 1, 1, 1};   // the strengths this run used
        bool        have_estimate = false; // tip: a proposal exists
        float       estimate[4] = {1, 1, 1, 1};   // the proposed strengths
        uint8_t     rose_mask = 0;         // tip: bit i = motor i's corner rose first
    };
    static const LiftoffReport &liftoff();

    // The answer to the proposal after a LiftoffTip. Accept stores the proposed strengths into
    // cfg::gMotorStrength (false if there is no proposal); Decline forgets it. Starting a new run also
    // forgets it. Both are for the control task, like everything else here.
    static bool        estimate_pending();
    static bool        apply_estimate();
    static bool        discard_estimate();
};
