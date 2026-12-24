#pragma once
#include <cstdint>

// Public face of the sensors component: plain data structs and snapshot getters.
// No driver types appear here, so including this header needs no extra REQUIRES.
//
// Every getter copies the latest sample and returns false until the first sample
// has arrived. Safe to call from any task on any core. `*_us` fields are
// esp_timer time (microseconds) of the sample, so staleness is
// `esp_timer_get_time() - last_update_us`, which is what the stale-data
// failsafes need.
namespace sensors {

struct ImuData {
    float    acc[3]  = {};          // m/s^2
    float    gyro[3] = {};          // deg/s
    float    rpy[3]  = {};          // deg
    int16_t  mag[3]  = {};          // raw counts (unscaled)
    uint32_t packets = 0;           // valid packets received
    uint32_t bad_checksum = 0;      // packets dropped by checksum
    // acc / gyro / rpy / mag arrive as separate packets, so each has its own stamp.
    int64_t  acc_us  = 0;
    int64_t  gyro_us = 0;           // the rate loop cares about THIS one
    int64_t  rpy_us  = 0;
    int64_t  last_update_us = 0;    // newest of any packet
};

struct FlowData {
    int32_t dist_mm = 0;            // rangefinder
    uint8_t range_q = 0;
    int32_t raw_x   = 0;            // optic flow, sensor units
    int32_t raw_y   = 0;
    uint8_t flow_q  = 0;
    float   vx = 0.0f, vy = 0.0f;   // cm/s. ASSUMED scaling (motion * dist_m), not yet verified
    int64_t dist_update_us = 0;     // last rangefinder frame
    int64_t last_update_us = 0;     // last optic-flow frame
};

struct TofData {
    uint16_t mm[64] = {};           // 0 = invalid zone. Sensor zone order, NOT flipped for display
    int64_t  last_update_us = 0;
};

struct BatteryData {
    float   adc_volts  = 0.0f;      // at the ADC input
    float   pack_volts = 0.0f;      // adc_volts * cfg::kBatteryDivider
    int64_t last_update_us = 0;
};

struct TempData {
    float   celsius = 0.0f;
    int64_t last_update_us = 0;
};

// Initialise the I2C bus and start every sensor task. Call once.
void start();

bool imu_get(ImuData &out);
bool flow_get(FlowData &out);
bool tof_get(TofData &out);
bool battery_get(BatteryData &out);
bool temp_get(TempData &out);

}  // namespace sensors
