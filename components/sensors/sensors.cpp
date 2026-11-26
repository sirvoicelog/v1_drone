#include "sensors.hpp"

#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "vl53l5cx_api.h"

#include "config.hpp"
#include "sensor_decode.hpp"

namespace sensors {
namespace {   // everything below is private to this file

// ---- Chip constants (these describe the parts, not the board) --------------
constexpr uint8_t kTofAddr = 0x29;

constexpr uint8_t kMCP9808Addr    = 0x18;
constexpr uint8_t kMCP9808RegTemp = 0x05;

constexpr uint8_t kMCP3421Addr     = 0x68;
constexpr uint8_t kMCP3421BitRdy   = 0x80;
constexpr uint8_t kMCP3421BitCont  = 0x10;
constexpr uint8_t kMCP3421CfgMask  = 0x1F;
enum class Resolution : uint8_t { BITS_12 = 0, BITS_14 = 1, BITS_16 = 2, BITS_18 = 3 };
enum class Gain       : uint8_t { X1 = 0, X2 = 1, X4 = 2, X8 = 3 };

// ---- Latest-sample storage -------------------------------------------------
// One writer task per sensor, any number of readers on any core. Each sensor has
// its own lock so a slow copy on core 0 can never delay the IMU write on core 1.
// The critical section is just a struct copy.
template <typename T>
class Snapshot {
public:
    void set(const T &v)
    {
        portENTER_CRITICAL(&mux_);
        v_ = v;
        portEXIT_CRITICAL(&mux_);
    }
    // Returns false until the first sample has been stored.
    bool get(T &out) const
    {
        portENTER_CRITICAL(&mux_);
        out = v_;
        portEXIT_CRITICAL(&mux_);
        return out.last_update_us != 0;
    }
private:
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    T v_{};
};

Snapshot<ImuData>     g_imu;
Snapshot<FlowData>    g_flow;
Snapshot<TofData>     g_tof;
Snapshot<BatteryData> g_battery;
Snapshot<TempData>    g_temp;

// ---- I2C bus ---------------------------------------------------------------
i2c_master_bus_handle_t g_i2c_bus = nullptr;

// Adds a device to the shared bus. The IDF I2C master driver locks the bus per
// transaction, so several tasks can safely use different device handles.
esp_err_t i2c_add_device(uint8_t addr, i2c_master_dev_handle_t *out)
{
    i2c_device_config_t d = {};
    d.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    d.device_address  = addr;
    d.scl_speed_hz    = cfg::kI2cFreqHz;
    return i2c_master_bus_add_device(g_i2c_bus, &d, out);
}

esp_err_t i2c_bus_init()
{
    i2c_master_bus_config_t c = {};
    c.i2c_port          = cfg::kI2cPort;
    c.sda_io_num        = cfg::kSdaPin;
    c.scl_io_num        = cfg::kSclPin;
    c.clk_source        = I2C_CLK_SRC_DEFAULT;
    c.glitch_ignore_cnt = 7;
    c.flags.enable_internal_pullup = true;   // fallback only: use external 2.2k-4.7k pull-ups at 400 kHz
    return i2c_new_master_bus(&c, &g_i2c_bus);
}

// ---- Temperature -----------------------------------------------------------
class MCP9808 {
public:
    ~MCP9808() { end(); }

    esp_err_t begin()
    {
        end();
        return i2c_add_device(kMCP9808Addr, &dev_);
    }

    void end()
    {
        if (dev_) {
            i2c_master_bus_rm_device(dev_);
            dev_ = nullptr;
        }
    }

    esp_err_t read_temperature(float &temperature)
    {
        if (!dev_) return ESP_ERR_INVALID_STATE;

        uint8_t reg = kMCP9808RegTemp;
        uint8_t rx[2] = {};
        esp_err_t ret = i2c_master_transmit_receive(dev_, &reg, 1, rx, 2, cfg::kI2cTimeoutMs);
        if (ret != ESP_OK) return ret;

        temperature = decode::mcp9808_celsius(rx);
        return ESP_OK;
    }

private:
    i2c_master_dev_handle_t dev_ = nullptr;
};

// ---- Voltage ---------------------------------------------------------------
class MCP3421 {
public:
    ~MCP3421() { end(); }

    esp_err_t begin(Resolution res, Gain gain)
    {
        end();

        res_        = res;
        bits_       = 12 + 2 * static_cast<int>(res);
        data_bytes_ = (res == Resolution::BITS_18) ? 3 : 2;
        lsb_volts_  = 4.096f / static_cast<float>(1u << bits_) /
                      static_cast<float>(1u << static_cast<int>(gain));
        cfg_byte_   = kMCP3421BitCont |
                      (static_cast<uint8_t>(res) << 2) |
                      static_cast<uint8_t>(gain);

        esp_err_t ret = i2c_master_probe(g_i2c_bus, kMCP3421Addr, 100);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "No ACK at 0x%02X (check wiring, power, pull-ups, address variant)",
                     kMCP3421Addr);
            return ret;
        }

        ret = i2c_add_device(kMCP3421Addr, &dev_);
        if (ret != ESP_OK) {
            dev_ = nullptr;
            return ret;
        }

        ret = write_config();
        if (ret != ESP_OK) end();
        return ret;
    }

    void end()
    {
        if (dev_) {
            i2c_master_bus_rm_device(dev_);
            dev_ = nullptr;
        }
    }

    // ESP_OK                fresh sample
    // ESP_ERR_NOT_FINISHED  not ready yet (not an error)
    // ESP_ERR_INVALID_STATE chip had lost its settings, reconfigured
    // other                 I2C failure
    esp_err_t read(float &volts, int32_t &raw)
    {
        if (!dev_) return ESP_ERR_INVALID_STATE;

        uint8_t buf[4] = {};
        const size_t len = data_bytes_ + 1;

        esp_err_t ret = i2c_master_receive(dev_, buf, len, cfg::kI2cTimeoutMs);
        if (ret != ESP_OK) return ret;

        const uint8_t status = buf[data_bytes_];

        if ((status & kMCP3421CfgMask) != (cfg_byte_ & kMCP3421CfgMask)) {
            ESP_LOGW(TAG, "Config mismatch (read 0x%02X, expected 0x%02X), rewriting",
                     status, cfg_byte_);
            write_config();
            return ESP_ERR_INVALID_STATE;
        }

        if (status & kMCP3421BitRdy) return ESP_ERR_NOT_FINISHED;

        raw   = decode::mcp3421_raw(buf, data_bytes_, bits_);
        volts = static_cast<float>(raw) * lsb_volts_;
        return ESP_OK;
    }

    uint32_t conversion_time_ms() const
    {
        switch (res_) {
            case Resolution::BITS_12: return 5;
            case Resolution::BITS_14: return 17;
            case Resolution::BITS_16: return 67;
            default:                  return 267;
        }
    }

private:
    esp_err_t write_config() { return i2c_master_transmit(dev_, &cfg_byte_, 1, cfg::kI2cTimeoutMs); }

    static constexpr const char *TAG = "MCP3421";

    i2c_master_dev_handle_t dev_ = nullptr;
    Resolution res_        = Resolution::BITS_18;
    int        bits_       = 18;
    int        data_bytes_ = 3;
    float      lsb_volts_  = 0.000015625f;
    uint8_t    cfg_byte_   = 0x1C;
};

// ---- UART helper -----------------------------------------------------------
// uart_read_bytes(..., N, timeout) waits until it has N bytes or the timeout
// expires, so a 64-byte read on a slow stream delays every sample by the whole
// timeout. Block for the first byte only, then take whatever else is buffered.
int uart_read_available(uart_port_t port, uint8_t *buf, size_t cap, TickType_t wait)
{
    int n = uart_read_bytes(port, buf, 1, wait);
    if (n <= 0) return n;

    size_t avail = 0;
    uart_get_buffered_data_len(port, &avail);
    if (avail > cap - 1) avail = cap - 1;
    if (avail > 0) {
        const int m = uart_read_bytes(port, buf + 1, avail, 0);
        if (m > 0) n += m;
    }
    return n;
}

// ---- IMU -------------------------------------------------------------------
void gyro_task(void *)
{
    static const char *TAG = "imu";

    // Installed from THIS task, so the UART interrupt is allocated on core 1.
    uart_config_t ucfg = {};
    ucfg.baud_rate  = cfg::kImuBaud;
    ucfg.data_bits  = UART_DATA_8_BITS;
    ucfg.parity     = UART_PARITY_DISABLE;
    ucfg.stop_bits  = UART_STOP_BITS_1;
    ucfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_param_config(cfg::kImuUartPort, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(cfg::kImuUartPort, cfg::kImuTxPin, cfg::kImuRxPin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(cfg::kImuUartPort, 1024, 0, 0, nullptr, 0));
    ESP_LOGI(TAG, "JY901S on UART%d (RX=GPIO%d TX=GPIO%d), running on core %d",
             (int)cfg::kImuUartPort, (int)cfg::kImuRxPin, (int)cfg::kImuTxPin, xPortGetCoreID());

    TickType_t timeout = pdMS_TO_TICKS(cfg::kImuTimeoutMs);
    if (timeout == 0) timeout = 1;

    decode::JY901Parser parser;
    ImuData     cur;                    // working copy owned by this task
    uint8_t     pkt[decode::kJyPktLen];
    uint8_t     rx[64];

    // No logging in this loop: the console lock is shared with core 0 tasks.
    while (true) {
        const int n = uart_read_available(cfg::kImuUartPort, rx, sizeof(rx), timeout);
        if (n <= 0) continue;

        const int64_t now = esp_timer_get_time();
        bool updated = false;
        for (int i = 0; i < n; i++) {
            if (!parser.feed(rx[i], pkt)) continue;
            if (decode::jy_apply(pkt, cur, now)) updated = true;
        }

        if (updated) {
            cur.packets        = parser.good();
            cur.bad_checksum   = parser.bad();
            cur.last_update_us = now;
            g_imu.set(cur);
        }
    }
}

// ---- Temperature / voltage -------------------------------------------------
void temp_task(void *)
{
    static const char *TAG = "MCP9808";
    static MCP9808 sensor;

    while (sensor.begin() != ESP_OK) {
        ESP_LOGE(TAG, "Init failed, retrying in 1 s...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "ready");

    while (true) {
        float c = 0.0f;
        if (sensor.read_temperature(c) == ESP_OK) {
            TempData t;
            t.celsius        = c;
            t.last_update_us = esp_timer_get_time();
            g_temp.set(t);
        } else {
            ESP_LOGE(TAG, "Read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

void adc_task(void *)
{
    static const char *TAG = "MCP3421";
    static MCP3421 adc;

    while (adc.begin(Resolution::BITS_18, Gain::X1) != ESP_OK) {
        ESP_LOGE(TAG, "Init failed, retrying in 1 s...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "running: continuous, 18-bit, gain x1");

    int consecutive_failures = 0;

    while (true) {
        float   volts = 0.0f;
        int32_t raw   = 0;

        esp_err_t err = adc.read(volts, raw);

        if (err == ESP_OK) {
            consecutive_failures = 0;
            BatteryData b;
            b.adc_volts      = volts;
            b.pack_volts     = volts * cfg::kBatteryDivider;
            b.last_update_us = esp_timer_get_time();
            g_battery.set(b);
        } else if (err == ESP_ERR_NOT_FINISHED) {
            ESP_LOGD(TAG, "Conversion not ready yet");
        } else if (err == ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "Settings were lost and have been re-applied");
        } else {
            consecutive_failures++;
            ESP_LOGW(TAG, "I2C read failed: %s (%d in a row)",
                     esp_err_to_name(err), consecutive_failures);

            if (consecutive_failures >= 5) {
                ESP_LOGE(TAG, "Too many failures, re-initializing device");
                adc.end();
                vTaskDelay(pdMS_TO_TICKS(500));
                while (adc.begin(Resolution::BITS_18, Gain::X1) != ESP_OK) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
                consecutive_failures = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(adc.conversion_time_ms() + 30));
    }
}

// ---- Optical flow ----------------------------------------------------------
void flow_task(void *)
{
    uart_config_t ucfg = {};
    ucfg.baud_rate  = cfg::kFlowBaud;
    ucfg.data_bits  = UART_DATA_8_BITS;
    ucfg.parity     = UART_PARITY_DISABLE;
    ucfg.stop_bits  = UART_STOP_BITS_1;
    ucfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(cfg::kFlowUartPort, 1024, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(cfg::kFlowUartPort, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(cfg::kFlowUartPort, cfg::kFlowTxPin, cfg::kFlowRxPin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    decode::msp::Parser parser;
    decode::msp::Frame  f;
    FlowData            cur;            // working copy owned by this task
    uint8_t             rx[128];

    while (true) {
        const int n = uart_read_available(cfg::kFlowUartPort, rx, sizeof(rx), pdMS_TO_TICKS(50));
        if (n <= 0) continue;

        const int64_t now = esp_timer_get_time();
        bool updated = false;
        for (int i = 0; i < n; i++) {
            if (!parser.feed(rx[i], f)) continue;
            if (decode::flow_apply(f, cur, now)) updated = true;
        }
        if (updated) g_flow.set(cur);
    }
}

// ---- VL53L5CX 8x8 ToF ------------------------------------------------------
bool tof_start(VL53L5CX_Configuration &dev, i2c_master_dev_handle_t h)
{
    static const char *TAG = "ToF_Matrix";

    // Power-cycle the sensor via LPN so a retry always starts from a clean state.
    gpio_set_level(cfg::kTofLpnPin, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(cfg::kTofLpnPin, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    std::memset(&dev, 0, sizeof(dev));
    dev.platform.address = kTofAddr;
    dev.platform.handle  = h;

    vl53l5cx_stop_ranging(&dev);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t alive = 0;
    vl53l5cx_is_alive(&dev, &alive);
    if (!alive) {
        ESP_LOGE(TAG, "8x8 sensor not responding");
        return false;
    }

    // Firmware upload (~84 KB) takes a couple of seconds; the other tasks keep
    // talking on the bus between its chunks.
    if (vl53l5cx_init(&dev) != 0) {
        ESP_LOGE(TAG, "8x8 init failed");
        return false;
    }

    if (vl53l5cx_set_resolution(&dev, VL53L5CX_RESOLUTION_8X8) != 0 ||
        vl53l5cx_set_ranging_frequency_hz(&dev, 15) != 0 ||
        vl53l5cx_start_ranging(&dev) != 0) {
        ESP_LOGE(TAG, "8x8 configure/start failed");
        return false;
    }
    return true;
}

void tof_task(void *)
{
    static const char *TAG = "ToF_Matrix";

    // Big structs: static, not on the task stack.
    static VL53L5CX_Configuration dev;
    static VL53L5CX_ResultsData   res;

    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << cfg::kTofLpnPin;
    io.mode         = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&io));

    i2c_master_dev_handle_t h = nullptr;
    ESP_ERROR_CHECK(i2c_add_device(kTofAddr, &h));

    while (!tof_start(dev, h)) {
        ESP_LOGE(TAG, "Init failed, retrying in 1 s...");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "VL53L5CX ready at 0x%02X", kTofAddr);

    TofData out;

    while (true) {
        uint8_t ready = 0;
        vl53l5cx_check_data_ready(&dev, &ready);

        if (ready) {
            vl53l5cx_get_ranging_data(&dev, &res);
            decode::tof_zones(res.target_status, res.distance_mm, out.mm);   // invalid zones -> 0
            out.last_update_us = esp_timer_get_time();
            g_tof.set(out);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---- Console summary (cfg::kSensorLogging) ---------------------------------
// One task prints from the snapshots, so the sensor tasks never touch the console.
void monitor_task(void *)
{
    static const char *TAG = "sensors";
    static char line[512];
    unsigned n = 0;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(500));
        const int64_t now = esp_timer_get_time();

        ImuData i;
        if (!g_imu.get(i)) {
            ESP_LOGW(TAG, "No IMU data yet (check wiring / baud rate)");
        } else {
            const int64_t age_ms = (now - i.last_update_us) / 1000;
            if (age_ms > 500) ESP_LOGW(TAG, "IMU data is stale (%lld ms old)", (long long)age_ms);
            ESP_LOGI(TAG, "ACC[%.2f %.2f %.2f] m/s2 | GYRO[%.1f %.1f %.1f] dps | RPY[%.2f %.2f %.2f] deg | MAG[%d %d %d] raw | pkts=%" PRIu32 " bad=%" PRIu32,
                     i.acc[0], i.acc[1], i.acc[2],
                     i.gyro[0], i.gyro[1], i.gyro[2],
                     i.rpy[0], i.rpy[1], i.rpy[2],
                     i.mag[0], i.mag[1], i.mag[2],
                     i.packets, i.bad_checksum);
        }

        FlowData f;
        if (g_flow.get(f)) {
            ESP_LOGI(TAG, "FLOW dist=%" PRId32 " mm (q=%u) | raw=(%" PRId32 ",%" PRId32 ") q=%u | vel=(%.2f, %.2f) cm/s",
                     f.dist_mm, f.range_q, f.raw_x, f.raw_y, f.flow_q, f.vx, f.vy);
        }

        BatteryData b;
        if (g_battery.get(b)) {
            ESP_LOGI(TAG, "BATT adc=%.4f V | pack=%.2f V", b.adc_volts, b.pack_volts);
        }

        TempData t;
        if (g_temp.get(t)) {
            ESP_LOGI(TAG, "TEMP %.2f C", t.celsius);
        }

        if ((++n % 2) == 0) {   // ToF matrix at 1 Hz, as ONE log call so output can't interleave
            TofData z;
            if (g_tof.get(z)) {
                size_t pos = 0;
                line[0] = '\0';
                for (int y = 0; y < 8; y++) {
                    for (int x = 0; x < 8; x++) {
                        const int zone = (7 - y) * 8 + x;   // flipped for display only
                        int w;
                        if (z.mm[zone] != 0) w = std::snprintf(line + pos, sizeof(line) - pos, "%4d ", (int)z.mm[zone]);
                        else                 w = std::snprintf(line + pos, sizeof(line) - pos, "  -- ");
                        if (w < 0 || (size_t)w >= sizeof(line) - pos) break;
                        pos += w;
                    }
                    if (pos + 2 < sizeof(line)) { line[pos++] = '\n'; line[pos] = '\0'; }
                }
                ESP_LOGI(TAG, "ToF 8x8 matrix (mm):\n%s", line);
            }
        }
    }
}

}  // namespace

// ---- Public API (declared in sensors.hpp) ----------------------------------

void start()
{
    ESP_ERROR_CHECK(i2c_bus_init());

    // Core 1: IMU/gyro, alone, highest priority.
    xTaskCreatePinnedToCore(gyro_task, "gyro", cfg::kStackDefault, nullptr, cfg::kImuPrio, nullptr, cfg::kPidCore);

    // Core 0: everything else.
    xTaskCreatePinnedToCore(flow_task, "flow", cfg::kStackDefault, nullptr, cfg::kFlowPrio, nullptr, cfg::kSensorCore);
    xTaskCreatePinnedToCore(adc_task,  "adc",  cfg::kStackDefault, nullptr, cfg::kVoltPrio, nullptr, cfg::kSensorCore);
    xTaskCreatePinnedToCore(tof_task,  "tof",  cfg::kStackTof,     nullptr, cfg::kTofPrio,  nullptr, cfg::kSensorCore);
    xTaskCreatePinnedToCore(temp_task, "temp", cfg::kStackDefault, nullptr, cfg::kTempPrio, nullptr, cfg::kSensorCore);

    if (cfg::kSensorLogging) {
        xTaskCreatePinnedToCore(monitor_task, "sensor_mon", cfg::kStackDefault, nullptr, cfg::kMonitorPrio, nullptr, cfg::kSensorCore);
    }
}

bool imu_get(ImuData &out)         { return g_imu.get(out); }
bool flow_get(FlowData &out)       { return g_flow.get(out); }
bool tof_get(TofData &out)         { return g_tof.get(out); }
bool battery_get(BatteryData &out) { return g_battery.get(out); }
bool temp_get(TempData &out)       { return g_temp.get(out); }

}  // namespace sensors
