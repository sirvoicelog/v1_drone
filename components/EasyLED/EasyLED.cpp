#include "EasyLED.h"
#include "esp_log.h"

// Constructor
EasyLED::EasyLED(uint32_t gpio_pin) : TAG("EasyLED"), flash_task_handle(NULL) {
    led_strip_config_t strip_config = {};
    strip_config.strip_gpio_num = gpio_pin;
    strip_config.max_leds = 1;
    strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
    strip_config.led_model = LED_MODEL_WS2812;

    led_strip_rmt_config_t rmt_config = {};
    rmt_config.resolution_hz = 10 * 1000 * 1000;

    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &strip_handle));
    turnOff();
}

// Destructor
EasyLED::~EasyLED() {
    endTasks(); // Safely shut down threads before deleting hardware
    led_strip_del(strip_handle);
}

// --- INTERNAL HELPERS ---

// Safely interrupts the background thread and waits for it to exit
void EasyLED::endTasks() {
    if (flash_task_handle != NULL) {
        // 1. Send an instant "wake up and exit" signal to the thread
        xTaskNotifyGive(flash_task_handle);
        
        // 2. Wait politely for the thread to finish its hardware chat and clear its handle
        while(flash_task_handle != NULL) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

// Sets the actual hardware pins
void EasyLED::_rawSetColour(uint8_t r, uint8_t g, uint8_t b) {
    led_strip_set_pixel(strip_handle, 0, r, g, b);
    led_strip_refresh(strip_handle);
}

// The FreeRTOS Background Thread (Now with Graceful Exits!)
void EasyLED::flashTask(void* pvParameters) {
    FlashConfig* config = (FlashConfig*)pvParameters;
    
    while(config->infinite || config->flashes_remaining > 0) {
        
        // Turn ON
        config->led_instance->_rawSetColour(
            (config->r * config->brightness) / 255, 
            (config->g * config->brightness) / 255, 
            (config->b * config->brightness) / 255
        );
        
        // Interruptible Delay: Wait for the timer, OR instantly break if signaled!
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(config->delay_ms)) > 0) {
            break; 
        }
        
        // Turn OFF
        config->led_instance->_rawSetColour(0, 0, 0);
        
        // Interruptible Delay again
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(config->delay_ms)) > 0) {
            break; 
        }
        
        if (!config->infinite) {
            config->flashes_remaining--;
        }
    }
    
    // Cleanly signal to the main program that we are done, then self-destruct
    config->led_instance->flash_task_handle = NULL;
    vTaskDelete(NULL);
}

// --- USER COMMANDS ---

void EasyLED::turnOff() {
    endTasks();
    led_strip_clear(strip_handle);
}

void EasyLED::setColour(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
    endTasks(); // Safely interrupt any ongoing flash
    
    uint8_t adj_r = (r * brightness) / 255;
    uint8_t adj_g = (g * brightness) / 255;
    uint8_t adj_b = (b * brightness) / 255;
    
    _rawSetColour(adj_r, adj_g, adj_b);
}

void EasyLED::flashColour(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness, uint32_t delay_ms, int number) {
    endTasks(); // Ensure no other flash tasks are running

    // Load up the data struct for the new thread
    current_flash.r = r;
    current_flash.g = g;
    current_flash.b = b;
    current_flash.brightness = brightness;
    current_flash.delay_ms = delay_ms;
    current_flash.flashes_remaining = number;
    current_flash.infinite = (number == 0);
    current_flash.led_instance = this;

    // Spawn the background thread
    xTaskCreate(flashTask, "led_flash", 2048, &current_flash, 5, &flash_task_handle);
}