#pragma once

#include <stdint.h>
#include "led_strip.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class EasyLED {
private:
    led_strip_handle_t strip_handle;
    const char* TAG;
    
    // Tracks the background thread
    TaskHandle_t flash_task_handle; 

    // A struct to pass our color data into the background thread
    struct FlashConfig {
        uint8_t r, g, b, brightness;
        uint32_t delay_ms;
        int flashes_remaining;
        bool infinite;
        EasyLED* led_instance;
    };
    FlashConfig current_flash;

    // Internal helpers hidden from the user
    static void flashTask(void* pvParameters); 
    void endTasks();
    void _rawSetColour(uint8_t r, uint8_t g, uint8_t b);

public:
    EasyLED(uint32_t gpio_pin);
    ~EasyLED();

    void setColour(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = 255);
    void flashColour(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness, uint32_t delay_ms, int number = 0);
    void turnOff();
};