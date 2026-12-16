#pragma once
#include <array>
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
static_assert(kRampCapDuty > kArmDuty && kRampCapDuty <= 1.0f, "ramp cap must be above the arm duty");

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
