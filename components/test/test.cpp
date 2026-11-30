#include "test.hpp"
#include "config.hpp"
#include "comms.hpp"
#include "motors.hpp"
#include "sensors.hpp"
#include "telem.hpp"
#include "protocol.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_timer.h"
#include "esp_log.h"

#include <cstdint>

int Test::run(uint8_t &progress_update)
{
    progress_update = 1;
    sensors::ImuData d;
    if (!sensors::imu_get(d)) {
        ESP_LOGE("Test", "IMU get failed");
        return -1;
    }
    progress_update = 2;

    motors::prearm_all();
    progress_update = 3;

    motors::arm_all();
    progress_update = 4;

    vTaskDelay(pdMS_TO_TICKS(1000));

    motors::disarm_all(cfg::kLedcMaxRampMs);
    progress_update = 5;
    
    return 0;
}