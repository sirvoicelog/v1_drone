#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/i2c_types.h"
#include "driver/ledc.h"
#include "driver/uart.h"

// Board wiring, task layout and tunables.
// Chip addresses and register maps belong in the driver that uses them, not here.
namespace cfg {

// ---- Cores / task priorities ----
// The Wi-Fi task runs at priority 23, so everything here stays below it.
// Highest first: IMU (22) > command (21) > flow > tof > volt > temp > comms tx = monitor = telem
constexpr BaseType_t  kPidCore     = 1;
constexpr BaseType_t  kSensorCore  = 0;

constexpr UBaseType_t kImuPrio     = configMAX_PRIORITIES - 3;
constexpr UBaseType_t kCmdPrio     = kImuPrio - 1;
constexpr UBaseType_t kFlowPrio    = 6;
constexpr UBaseType_t kTofPrio     = 5;
constexpr UBaseType_t kVoltPrio    = 4;
constexpr UBaseType_t kTempPrio    = 3;
constexpr UBaseType_t kCommsTxPrio = 2;
constexpr UBaseType_t kMonitorPrio = 2;
constexpr UBaseType_t kTelemPrio   = 2;   // best-effort: below every sensor task

constexpr uint32_t    kStackDefault = 4096;
constexpr uint32_t    kStackTof     = 8192;

// ---- I2C ----
constexpr gpio_num_t kSdaPin       = GPIO_NUM_1;
constexpr gpio_num_t kSclPin       = GPIO_NUM_2;
constexpr i2c_port_t kI2cPort      = I2C_NUM_0;
constexpr uint32_t   kI2cFreqHz    = 400000;
constexpr uint16_t   kI2cTimeoutMs = 50;

constexpr gpio_num_t kTofLpnPin    = GPIO_NUM_40;

// ---- UARTs ----
constexpr uart_port_t kImuUartPort = UART_NUM_1;
constexpr gpio_num_t  kImuTxPin    = GPIO_NUM_17;
constexpr gpio_num_t  kImuRxPin    = GPIO_NUM_18;
constexpr uint32_t    kImuBaud     = 230400;
constexpr uint8_t     kImuTimeoutMs = 10;

constexpr uart_port_t kFlowUartPort = UART_NUM_2;
constexpr gpio_num_t  kFlowTxPin    = GPIO_NUM_41;
constexpr gpio_num_t  kFlowRxPin    = GPIO_NUM_42;
constexpr uint32_t    kFlowBaud     = 115200;

// ---- Power ----
constexpr float kMinVoltage     = 3.6f;   // failsafe threshold (not used yet). Pack or per-cell? decide when wiring it up.
constexpr float kBatteryDivider = 6.02f;  // pack volts = MCP3421 input volts * this (was kVoltageConversion; VERIFY with a multimeter)

// ---- Sensors ----
constexpr bool kSensorLogging = true;     // 2 Hz summary log of every sensor; set false once streaming works

// ---- PWM / motors ----
constexpr uint32_t         kPwmFreqHz     = 20000;
constexpr ledc_timer_bit_t kPwmRes        = LEDC_TIMER_10_BIT;
constexpr uint16_t         kPwmMaxDuty    = (1u << kPwmRes) - 1u;
constexpr uint32_t         kLedcMaxRampMs = 1000;   // 0 -> 100% duty
constexpr gpio_num_t       kMotorPins[4]  = {GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7};
constexpr float            kArmDuty      = 0.1f;

// ---- Ramp test ("drone d test ramp"): raise all motors until the drone moves ----
// Starts at kArmDuty (arming already spins the motors there) and climbs linearly. It stops at the
// first detector that holds for kRampConfirmMs, at the cap, or on any fault, then ramps down.
// FIRST RUNS: props off, then restrained. The cap is the only thing between a dead sensor and
// full power, so keep it low until the drone is on a stand.
constexpr float    kRampCapDuty      = 0.80f;   // never exceeded, whatever the sensors say
constexpr float    kRampRatePerSec   = 0.04f;   // duty per second (0.04 = 4 %/s)
constexpr uint32_t kRampBaselineMs   = 500;     // quiet period (motors at 0%) used as the reference
constexpr uint32_t kRampConfirmMs    = 30;      // a detector must hold this long: rejects vibration spikes
constexpr uint32_t kRampSensorStaleMs = 200;    // IMU sample older than this -> abort; never ramp blind
constexpr float    kRampMinPackVolts = 6.6f;    // 2S pack: refuse to start / abort below this (3.3 V per cell)
constexpr float    kLiftTiltDeg      = 3.0f;    // roll or pitch moved this far from the baseline
constexpr float    kLiftGyroDps      = 25.0f;   // any gyro axis moved this far from the baseline
constexpr int32_t  kLiftFlowMm       = 10;      // flow rangefinder moved this far (either direction)
constexpr int32_t  kLiftTofMm        = 15;      // nearest valid ToF zone moved this far (either direction)
// Switch a detector off if it false-triggers on your surface (a shiny floor can make ToF/flow jump, a
// hard floor carries vibration into the IMU). The log line "by: ..." says which detector fired.
constexpr bool     kDetectTilt       = true;
constexpr bool     kDetectGyro       = true;
constexpr bool     kDetectFlow       = true;
constexpr bool     kDetectTof        = true;
static_assert(kRampCapDuty > kArmDuty && kRampCapDuty <= 1.0f, "ramp cap must be above the arm duty");

// ---- Flat reference + stillness (ramp and corner tests) ----
// Both tests start with a quiet baseline. Its average roll/pitch becomes the "flat" reference for
// the whole run (see Test::flat()), but only if the drone really was still: a drone being held, or
// bumped, would give a bad reference. Spread = max minus min over the baseline.
constexpr float    kStillTiltSpreadDeg = 1.0f;   // roll / pitch
constexpr float    kStillGyroSpreadDps = 8.0f;   // each gyro axis

// ---- Corner test ("drone d test corner"): ramp ONE motor at a time ----
// For each motor in turn: quiet baseline, ramp that motor alone until the drone tilts, ramp it
// down, wait for the drone to settle back to the flat reference, then the next. Result: the
// duty (and duty x pack volts) at which each corner lifts, and a multiplier per motor.
// NOTE: for a symmetric frame, lifting one corner takes about HALF the drone's weight from that
// single motor, twice what hovering asks of it. If your thrust margin is small, a corner may never
// lift before the cap ("m2 no lift"). kCornerBiasDuty then gives a leave-one-out test: the other
// three motors are held at that duty (set it to ~90% of the all-motor `ramp` lift duty).
constexpr float    kCornerCapDuty       = kRampCapDuty;   // per-corner cap; raise it if corners need more
constexpr float    kCornerBiasDuty      = 0.0f;           // duty of the three motors that are not being ramped
constexpr float    kCornerTiltDeg       = kLiftTiltDeg;   // roll / pitch change that counts as "this corner lifted"
constexpr uint32_t kCornerBaselineMs    = 300;            // quiet period before each corner after the first
constexpr uint32_t kCornerRampDownMs    = 200;            // the lifted motor comes back down over this long
constexpr uint32_t kCornerSettleMs      = 2000;           // minimum pause between corners
constexpr float    kLevelTolDeg         = 1.5f;           // "back to flat": within this of the flat reference...
constexpr uint32_t kLevelHoldMs         = 300;            // ...for this long
constexpr uint32_t kCornerLevelTimeoutMs = 30000;         // not flat (or being handled) longer than this after the pause -> give up.
                                                          // The motors sit at 0% while it waits, so you have time to set it upright.
static_assert(kCornerBiasDuty >= 0.0f && kCornerBiasDuty < kCornerCapDuty, "bias must be below the corner cap");

// ---- Bias corner test ("drone d test bias_corner") ----
// Like the corner test, but while one motor ramps the other three are held near lift, so the ramped
// motor only has to supply the difference: a corner that cannot lift on its own often can this way.
// The three come up slowly (a step would sag an 8 V pack), hold briefly, and the whole drone is
// brought back to 0% and to flat between corners.
//
// Pick the level with kBiasByDrive: true holds the three at kBiasDriveVolts (duty x pack volts, so the
// duty follows the pack as it sags); false holds a fixed kBiasDuty.
// 6.1 V / 76% is where the all-motor `ramp` test first moved (6.03-6.10 V, 76-79%), i.e. AT lift: the
// corner opposite the ramped one can tip on the bias alone. That is recorded per corner as
// "bias tipped" and the run continues; the summary then suggests a lower bias.
constexpr bool     kBiasByDrive    = true;
constexpr float    kBiasDriveVolts = 6.1f;
constexpr float    kBiasDuty       = 0.76f;
constexpr uint32_t kBiasRampMs     = 1500;
constexpr uint32_t kBiasHoldMs     = 300;
// Three motors held below kBiasBlindFrac of the bias level cannot move the drone (thrust falls much
// faster than duty), so anything the sensors report there is vibration or sliding, and is ignored
// until the bias is that high. A detection further up still counts as "bias tipped"; if the lowest
// one is below kBiasSaneFrac of the bias level it is reported as a suspect early trigger, not as a
// reason to lower the bias.
constexpr float    kBiasBlindFrac  = 0.60f;
constexpr float    kBiasSaneFrac   = 0.80f;
static_assert(kBiasBlindFrac < kBiasSaneFrac && kBiasSaneFrac < 1.0f, "blind < sane < 1");
static_assert(kBiasDuty < kCornerCapDuty && kBiasDuty > kArmDuty, "fixed bias must be between the arm duty and the corner cap");

// ---- Live-tunable values (NOT constexpr) ----
// Changed while the drone runs, with Cmd::Config (SetParam / Reset), so "set, run the test, look" needs no
// reflash. The liftoff test copies them when it starts. They are atomics so a task other than the command
// task (a future mixer) can read them safely.
//
// gMotorStrength[i]: how much motor i gets out of each volt of drive, next to the average motor. 1.00 =
// average; 1.10 = the same thrust from 10% less drive. The liftoff test commands base_duty / strength, so a
// strong motor is eased off and a weak one pushed harder. Thrust goes with drive SQUARED, so 1.10 is about
// 21% more thrust at the same duty. It is exactly the inverse of the corner test's multiplier
// (strength = 1 / mult), because that multiplier is a ratio of drives too.
// m1..m4 are motor indices 0..3 (kMotorPins order), not a claim about where they sit on the frame.
constexpr float kStrengthMin = 0.50f;
constexpr float kStrengthMax = 2.00f;
inline std::atomic<float> gMotorStrength[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// ---- Liftoff test ("drone d test liftoff"): off the ground and straight back down ----
// All four motors come up together (each at base duty / its strength) until the drone moves:
//   - it TIPS (roll/pitch moves, or it starts rotating): the motors are CUT at once, not ramped down, so a
//     drone that is going over is not pushed into the ground with the props spinning. The tilt says which
//     side rose first, and an estimate of better strengths is offered (see Test::LiftoffReport).
//   - it RISES with no tip: hold briefly, then ramp down.
//   - nothing moves by kLiftoffCapDriveV: stop.
// Everything is in DRIVE volts (duty x pack volts), so a sagging pack does not move the lift point.
// PREFLIGHT: refuses to start unless it is sitting level and still, with a flow or ToF range to see a rise.
// FIRST RUNS: restrained, and with one hand near Cut.
constexpr float    kLiftoffStartDriveV     = 4.5f;    // where the fast climb ends and the slow ramp begins. Keep it well below
                                                      // lift: the all-motor ramp first moved at 6.0-6.1 V, and thrust goes with V^2
constexpr uint32_t kLiftoffSpinUpMs        = 1000;    // arm level -> kLiftoffStartDriveV, in one smooth climb (a step would sag the pack)
constexpr float    kLiftoffRampVoltsPerSec = 0.30f;   // slow ramp, about 3.7 %/s on an 8.2 V pack
constexpr float    kLiftoffCapDriveV       = 7.0f;    // no motor is ever driven above this: under the 7.4 V motor rating
constexpr float    kLiftoffLevelTolDeg     = 3.0f;    // preflight: |roll| and |pitch| (absolute, not just still) within this
constexpr float    kLiftoffTipDeg          = 3.0f;    // roll / pitch moved this far from flat while it is still ramping: a tip, cut. Raise it to
                                                      // allow a slightly crooked lift; the smaller, the less time a tipping drone has to dig in
constexpr uint32_t kLiftoffTipConfirmMs    = 15;      // a tip must hold this long to cut. Short on purpose: a false cut only aborts the test
constexpr int32_t  kLiftoffRiseMm          = 15;      // flow / ToF range grew this much: it is going up
constexpr uint32_t kLiftoffRiseConfirmMs   = 100;     // ... for this long (a single range glitch must not start a hover)
constexpr int32_t  kLiftoffMaxRiseMm       = 60;      // higher than this during the hover: start down at once
constexpr uint32_t kLiftoffHoverMs         = 400;     // how long it holds once it is up
constexpr float    kLiftoffHoverBackoff    = 0.95f;   // hover drive = drive at the moment the rise is confirmed x this (thrust ~ drive^2, so ~10%
                                                      // under weight). It has built up speed by then, so this brakes it: a hop, not a climb
constexpr float    kLiftoffHoverTiltDeg    = 8.0f;    // in the air, tilt past this from flat cuts the motors. Wider than the lift limit: with
                                                      // no control loop even a 1 % imbalance drifts a few degrees in half a second
constexpr uint32_t kLiftoffDescendMs       = 300;     // ramp-down after the hover; tilt still cuts during it
static_assert(kLiftoffStartDriveV < kLiftoffCapDriveV, "liftoff: start drive must be below the cap");
static_assert(kLiftoffHoverTiltDeg > kLiftoffTipDeg, "liftoff: hover tilt limit must be wider than the lift limit");

// How a tip becomes a strength estimate. Which way each motor's corner moves the IMU's roll / pitch reading
// when that motor pushes harder: +1 = the reading goes up, -1 = down. Only used for the estimate.
//   *** PITCH is inferred from your first bias_corner runs (m1 idle tipped it to pitch +60, m2 and m3 idle to -60).
//   *** ROLL is a GUESS (m1, m2 on one side; m3, m4 on the other). VERIFY it before trusting an estimate:
//   *** set one strength to 1.15 and run liftoff: the estimate must bring THAT motor's strength back DOWN.
constexpr int8_t kMotorRollSign[4]  = {+1, +1, -1, -1};
constexpr int8_t kMotorPitchSign[4] = {-1, +1, +1, -1};
// A tilt cannot separate the two motors of a diagonal (that is a twist, not a tilt), so the signs must form
// a proper X: each is +-1, and roll, pitch and "all four" are mutually orthogonal.
constexpr bool motor_signs_ok(const int8_t (&r)[4], const int8_t (&p)[4])
{
    int sr = 0, sp = 0, sx = 0;
    for (int i = 0; i < 4; i++) {
        if ((r[i] != 1 && r[i] != -1) || (p[i] != 1 && p[i] != -1)) return false;
        sr += r[i]; sp += p[i]; sx += r[i] * p[i];
    }
    return sr == 0 && sp == 0 && sx == 0;
}
static_assert(motor_signs_ok(kMotorRollSign, kMotorPitchSign), "kMotorRollSign / kMotorPitchSign must form an X: each sums to 0 and together they are orthogonal");
// Size of one proposed correction: the side-to-side strength difference it assumes, scaled by how fast the
// drone was rotating when it was cut. Small on purpose: it is a nudge to repeat, not a measurement.
// Repeated runs settle like a bisection: the step halves (down to kLiftoffTrimFlipFloor) each time the tilt
// flips direction between accepted proposals, and grows x1.5 after two runs in a row tilting the same way.
constexpr float    kLiftoffTrimPerDps      = 0.001f;  // 1 % per 10 deg/s ...
constexpr float    kLiftoffTrimMinStep     = 0.005f;  // ... but never under 0.5 % ...
constexpr float    kLiftoffTrimMaxStep     = 0.10f;   // ... or over 10 %
constexpr float    kLiftoffTrimFlipFloor   = 0.002f;  // the halving stops here

// ---- ESP-NOW ----
constexpr uint8_t  kChannel         = 1;       // both boards must match
constexpr size_t   kTxQueueCapacity = 16;
constexpr size_t   kRxQueueLen      = 8;
constexpr uint32_t kTxTimeoutMs     = 100;
constexpr uint32_t kLinkResyncMs    = 1000;    // peer silent this long => assume it rebooted, reset counters

// Every packet is unicast: there is no broadcast. A device only accepts frames addressed to
// its own MAC (printed at boot as "my STA MAC"), and every send names its destination.
constexpr size_t kMaxRxPeers = 8;   // distinct senders tracked for replay/stale filtering
                                    // (drone: 1-2 is plenty; a groundstation needs one per drone)

constexpr bool    kIsDrone         = true;     // false on the controller board
constexpr bool    kAcceptAnySource = true;     // DEV ONLY: when false, only kPeerMac may send to us

// The other end of the link. On the drone: the controller = the "default station". Passive
// telemetry streams here, it is where events with nobody to answer (failsafe tripped) are
// reported when no controller has talked to us yet, and it is the only accepted sender once
// kAcceptAnySource is false. Answers to requests (Log replies, one-shot sensor data) go to
// whoever asked and need no setting. On the second board: the drone the bench controller
// commands. All zeros = unset (telemetry stream and bench sender stay off).
constexpr std::array<uint8_t, 6> kPeerMac = {0, 0, 0, 0, 0, 0};

// ---- Telemetry (drone -> controller) ----
// Period of each SensorData stream. All streams are sent at Low priority, so they
// can never delay a heartbeat or a command in the TX queue.
constexpr uint32_t kTelemImuMs     = 50;     // 20 Hz
constexpr uint32_t kTelemFlowMs    = 50;     // 20 Hz
constexpr uint32_t kTelemTofMs     = 250;    //  4 Hz (the biggest packet, 139 bytes)
constexpr uint32_t kTelemBatteryMs = 500;    //  2 Hz
constexpr uint32_t kTelemTempMs    = 1000;   //  1 Hz
constexpr uint8_t  kPassiveTelemRetries = 0; // a late sample is worse than a lost one

// ---- Failsafe ----
// The controller must send a Heartbeat at >= 10 Hz while the drone is armed.
// 400 ms = 4 missed beats in a row, which a healthy link essentially never does.
constexpr uint32_t kHeartbeatTimeoutMs = 400;
constexpr int      kFailsafeRampMs     = 200;   // motor ramp-down on link loss (becomes "Land" once altitude hold exists)

// ---- Control (PID gains etc. later) ----

}  // namespace cfg
