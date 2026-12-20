#include "k10_sensors.h"

#include "application.h"
#include "mcp_server.h"
#include "settings.h"

#include <esp_log.h>
#include <esp_timer.h>

#include <cmath>

#define TAG "K10Sensors"

namespace {

constexpr uint32_t kSensorI2cSpeedHz = 100000;  // same as GC2145 SCCB on this bus
constexpr int kI2cTimeoutMs = 100;

constexpr int kPollPeriodMs = 50;          // ~20 Hz accelerometer polling
constexpr int kLightEveryTicks = 20;       // ~1 s
constexpr int kEnvEveryTicks = 40;         // ~2 s
constexpr int kRetryInitEveryTicks = 200;  // ~10 s retry for sensors that failed init
constexpr UBaseType_t kTaskPriority = 1;   // below opus (2), audio output (4), audio input (8)
constexpr uint32_t kTaskStackBytes = 4096;

constexpr int kBusResetErrorThreshold = 10;
constexpr int64_t kBusResetCooldownMs = 5000;

constexpr int kAht20MeasureWaitMs = 80;
constexpr int kAht20BusyPollMs = 10;
constexpr int kAht20BusyPollMax = 10;

// SC7A20H registers
constexpr uint8_t kSc7WhoAmI = 0x0F;
constexpr uint8_t kSc7WhoAmIValue = 0x11;
constexpr uint8_t kSc7Ctrl1 = 0x20;
constexpr uint8_t kSc7Ctrl4 = 0x23;
constexpr uint8_t kSc7Status = 0x27;
constexpr uint8_t kSc7OutXL = 0x28;
constexpr uint8_t kSc7AutoIncrement = 0x80;
constexpr uint8_t kSc7StatusZyxda = 0x08;

// LTR303ALS registers
constexpr uint8_t kLtrContr = 0x80;
constexpr uint8_t kLtrPartId = 0x86;
constexpr uint8_t kLtrPartIdValue = 0xA0;
constexpr uint8_t kLtrManufId = 0x87;
constexpr uint8_t kLtrManufIdValue = 0x05;
constexpr uint8_t kLtrDataCh1L = 0x88;

// AHT20
constexpr uint8_t kAht20Calibrated = 0x08;
constexpr uint8_t kAht20Busy = 0x80;

constexpr const char* kShakeNamespace = "k10_shake";
constexpr const char* kShakeEventText = "[事件] 用户刚刚摇晃了设备，请用你的角色主动回应一句。";

int64_t NowMs() { return esp_timer_get_time() / 1000; }

double Round1(float v) { return std::round(static_cast<double>(v) * 10.0) / 10.0; }

}  // namespace

K10Sensors::K10Sensors(i2c_master_bus_handle_t bus) : bus_(bus) {
    i2c_mutex_ = xSemaphoreCreateMutex();
    cache_mutex_ = xSemaphoreCreateMutex();
}

K10Sensors::~K10Sensors() {
    // The board lives for the whole firmware lifetime; the task is not stopped.
}

bool K10Sensors::LockI2c(TickType_t ticks) {
    return i2c_mutex_ != nullptr && xSemaphoreTake(i2c_mutex_, ticks) == pdTRUE;
}

void K10Sensors::UnlockI2c() {
    if (i2c_mutex_ != nullptr) {
        xSemaphoreGive(i2c_mutex_);
    }
}

esp_err_t K10Sensors::AddDevice(uint8_t addr, i2c_master_dev_handle_t* out) {
    if (*out != nullptr) {
        return ESP_OK;
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = kSensorI2cSpeedHz,
        .scl_wait_us = 0,
        .flags =
            {
                .disable_ack_check = 0,
            },
    };
    esp_err_t err = i2c_master_bus_add_device(bus_, &cfg, out);
    if (err != ESP_OK) {
        *out = nullptr;
        ESP_LOGW(TAG, "add device 0x%02x failed: %s", addr, esp_err_to_name(err));
    }
    return err;
}

esp_err_t K10Sensors::WriteBytes(i2c_master_dev_handle_t dev, const uint8_t* data, size_t len) {
    if (dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = i2c_master_transmit(dev, data, len, kI2cTimeoutMs);
    NoteResult(err, NowMs());
    return err;
}

esp_err_t K10Sensors::WriteReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value) {
    const uint8_t buf[2] = {reg, value};
    return WriteBytes(dev, buf, sizeof(buf));
}

esp_err_t K10Sensors::ReadRegs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t* data,
                               size_t len) {
    if (dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    // Single combined transaction so nothing else can slip in between address and data.
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, data, len, kI2cTimeoutMs);
    NoteResult(err, NowMs());
    return err;
}

esp_err_t K10Sensors::ReadDirect(i2c_master_dev_handle_t dev, uint8_t* data, size_t len) {
    if (dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = i2c_master_receive(dev, data, len, kI2cTimeoutMs);
    NoteResult(err, NowMs());
    return err;
}

void K10Sensors::NoteResult(esp_err_t err, int64_t now_ms) {
    if (err == ESP_OK) {
        consecutive_errors_ = 0;
        return;
    }
    ++consecutive_errors_;
    ++i2c_error_total_;
    if (consecutive_errors_ < kBusResetErrorThreshold) {
        return;
    }
    if (last_bus_reset_ms_ != 0 && now_ms - last_bus_reset_ms_ < kBusResetCooldownMs) {
        return;
    }
    last_bus_reset_ms_ = now_ms == 0 ? 1 : now_ms;
    consecutive_errors_ = 0;
    ++bus_reset_total_;
    ESP_LOGW(TAG, "I2C consecutive failures, resetting bus (total errors %lu, resets %lu)",
             static_cast<unsigned long>(i2c_error_total_),
             static_cast<unsigned long>(bus_reset_total_));
    esp_err_t r = i2c_master_bus_reset(bus_);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_reset failed: %s", esp_err_to_name(r));
    }
}

bool K10Sensors::InitSc7a20h() {
    if (AddDevice(k10::kSc7a20hAddr, &sc7a20h_) != ESP_OK) {
        return false;
    }
    uint8_t id = 0;
    if (ReadRegs(sc7a20h_, kSc7WhoAmI, &id, 1) != ESP_OK) {
        return false;
    }
    if (id != kSc7WhoAmIValue) {
        ESP_LOGW(TAG, "SC7A20H WHO_AM_I mismatch: 0x%02x", id);
        return false;
    }
    // BDU=1, HR=1, +/-2g first, then 100 Hz with XYZ enabled.
    if (WriteReg(sc7a20h_, kSc7Ctrl4, 0x88) != ESP_OK ||
        WriteReg(sc7a20h_, kSc7Ctrl1, 0x57) != ESP_OK) {
        return false;
    }
    ESP_LOGI(TAG, "SC7A20H ready");
    return true;
}

bool K10Sensors::InitLtr303() {
    if (AddDevice(k10::kLtr303Addr, &ltr303_) != ESP_OK) {
        return false;
    }
    uint8_t part = 0;
    uint8_t manuf = 0;
    if (ReadRegs(ltr303_, kLtrPartId, &part, 1) != ESP_OK ||
        ReadRegs(ltr303_, kLtrManufId, &manuf, 1) != ESP_OK) {
        return false;
    }
    if (part != kLtrPartIdValue || manuf != kLtrManufIdValue) {
        ESP_LOGW(TAG, "LTR303ALS ID mismatch: part 0x%02x manuf 0x%02x", part, manuf);
        return false;
    }
    if (WriteReg(ltr303_, kLtrContr, 0x01) != ESP_OK) {  // active, gain 1x
        return false;
    }
    ESP_LOGI(TAG, "LTR303ALS ready");
    return true;
}

bool K10Sensors::InitAht20() {
    if (AddDevice(k10::kAht20Addr, &aht20_) != ESP_OK) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(40));  // power-on wait
    uint8_t status = 0;
    if (ReadDirect(aht20_, &status, 1) != ESP_OK) {
        return false;
    }
    if ((status & kAht20Calibrated) == 0) {
        const uint8_t init_cmd[3] = {0xBE, 0x08, 0x00};
        if (WriteBytes(aht20_, init_cmd, sizeof(init_cmd)) != ESP_OK) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        if (ReadDirect(aht20_, &status, 1) != ESP_OK) {
            return false;
        }
        if ((status & kAht20Calibrated) == 0) {
            ESP_LOGW(TAG, "AHT20 not calibrated, status 0x%02x", status);
        }
    }
    ESP_LOGI(TAG, "AHT20 ready, status 0x%02x", status);
    return true;
}

bool K10Sensors::ReadAccel(k10::AccelSample& out) {
    uint8_t status = 0;
    if (ReadRegs(sc7a20h_, kSc7Status, &status, 1) != ESP_OK) {
        return false;
    }
    if ((status & kSc7StatusZyxda) == 0) {
        return false;  // no new data yet; not an I2C error
    }
    uint8_t buf[6];
    if (ReadRegs(sc7a20h_, kSc7OutXL | kSc7AutoIncrement, buf, sizeof(buf)) != ESP_OK) {
        return false;
    }
    out = k10::DecodeSc7a20h(buf);
    return true;
}

bool K10Sensors::ReadLight(k10::LightSample& out) {
    uint8_t buf[4];
    if (ReadRegs(ltr303_, kLtrDataCh1L, buf, sizeof(buf)) != ESP_OK) {
        return false;
    }
    out = k10::DecodeLtr303(buf);
    return true;
}

bool K10Sensors::ReadEnvironment(k10::EnvSample& out, bool* locked) {
    *locked = true;
    const uint8_t measure_cmd[3] = {0xAC, 0x33, 0x00};
    if (WriteBytes(aht20_, measure_cmd, sizeof(measure_cmd)) != ESP_OK) {
        return false;
    }
    // Do not hold the I2C mutex while waiting for the conversion.
    UnlockI2c();
    vTaskDelay(pdMS_TO_TICKS(kAht20MeasureWaitMs));
    if (!LockI2c(pdMS_TO_TICKS(1000))) {
        *locked = false;
        return false;
    }
    uint8_t status = 0;
    for (int i = 0; i < kAht20BusyPollMax; ++i) {
        if (ReadDirect(aht20_, &status, 1) != ESP_OK) {
            return false;
        }
        if ((status & kAht20Busy) == 0) {
            break;
        }
        UnlockI2c();
        vTaskDelay(pdMS_TO_TICKS(kAht20BusyPollMs));
        if (!LockI2c(pdMS_TO_TICKS(1000))) {
            *locked = false;
            return false;
        }
    }
    if ((status & kAht20Busy) != 0) {
        ESP_LOGW(TAG, "AHT20 still busy, status 0x%02x", status);
        return false;
    }
    uint8_t buf[6];
    if (ReadDirect(aht20_, buf, sizeof(buf)) != ESP_OK) {
        return false;
    }
    out = k10::DecodeAht20(buf);
    return true;
}

void K10Sensors::LoadShakeConfig() {
    Settings settings(kShakeNamespace);
    shake_cfg_.enabled = settings.GetBool("enabled", true);
    int sensitivity = settings.GetInt("sensitivity", 2);
    shake_cfg_.sensitivity = (sensitivity < 1 || sensitivity > 3) ? 2 : sensitivity;
    shake_cfg_.cooldown_s = 12;
    detector_.SetSensitivity(shake_cfg_.sensitivity);
    ESP_LOGI(TAG, "shake config: enabled=%d sensitivity=%d cooldown=%ds", shake_cfg_.enabled,
             shake_cfg_.sensitivity, shake_cfg_.cooldown_s);
}

bool K10Sensors::Start() {
    if (started_) {
        return true;
    }
    if (bus_ == nullptr || i2c_mutex_ == nullptr || cache_mutex_ == nullptr) {
        ESP_LOGE(TAG, "sensor init skipped: bus or mutex missing");
        return false;
    }
    LoadShakeConfig();

    if (!LockI2c(pdMS_TO_TICKS(1000))) {
        ESP_LOGE(TAG, "sensor init skipped: I2C mutex timeout");
        return false;
    }
    accel_ok_ = InitSc7a20h();
    light_ok_ = InitLtr303();
    env_ok_ = InitAht20();
    UnlockI2c();
    ESP_LOGI(TAG, "sensor init: accel=%d light=%d env=%d", accel_ok_, light_ok_, env_ok_);

    // Let the sensors finish their first conversions before the task starts reading.
    vTaskDelay(pdMS_TO_TICKS(100));

    BaseType_t ok = xTaskCreate(&K10Sensors::TaskEntry, "k10_sensors", kTaskStackBytes, this,
                                kTaskPriority, &task_);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create sensor task");
        return false;
    }
    started_ = true;
    return accel_ok_ || light_ok_ || env_ok_;
}

void K10Sensors::TaskEntry(void* arg) {
    static_cast<K10Sensors*>(arg)->TaskLoop();
    vTaskDelete(nullptr);
}

void K10Sensors::TaskLoop() {
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick = 0;
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kPollPeriodMs));
        ++tick;
        const int64_t now = NowMs();

        if (LockI2c(pdMS_TO_TICKS(100))) {
            // Retry sensors that failed to initialize, at a slow cadence.
            if (tick % kRetryInitEveryTicks == 0) {
                if (!accel_ok_)
                    accel_ok_ = InitSc7a20h();
                if (!light_ok_)
                    light_ok_ = InitLtr303();
                if (!env_ok_)
                    env_ok_ = InitAht20();
            }

            if (accel_ok_) {
                k10::AccelSample s;
                if (ReadAccel(s)) {
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                        accel_.valid = true;
                        accel_.value = s;
                        accel_.updated_ms = now;
                        xSemaphoreGive(cache_mutex_);
                    }
                    UnlockI2c();
                    HandleShake(s, now);
                    if (!LockI2c(pdMS_TO_TICKS(100))) {
                        continue;
                    }
                }
            }

            if (light_ok_ && tick % kLightEveryTicks == 0) {
                k10::LightSample l;
                if (ReadLight(l) && xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                    light_.valid = true;
                    light_.value = l;
                    light_.updated_ms = now;
                    xSemaphoreGive(cache_mutex_);
                }
            }

            if (env_ok_ && tick % kEnvEveryTicks == 0) {
                k10::EnvSample e;
                bool locked = true;
                // ReadEnvironment may drop and re-take i2c_mutex_.
                const bool env_read = ReadEnvironment(e, &locked);
                if (!locked) {
                    continue;
                }
                if (env_read && xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                    env_.valid = true;
                    env_.value = e;
                    env_.updated_ms = NowMs();
                    xSemaphoreGive(cache_mutex_);
                }
            }
            UnlockI2c();
        }
    }
}

void K10Sensors::HandleShake(const k10::AccelSample& s, int64_t now_ms) {
    k10::ShakeConfig cfg;
    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        cfg = shake_cfg_;
        xSemaphoreGive(cache_mutex_);
    } else {
        return;
    }
    detector_.SetSensitivity(cfg.sensitivity);
    if (!cfg.enabled) {
        detector_.Reset();
        return;
    }
    const bool shake = detector_.Feed(s.x_mg, s.y_mg, s.z_mg, now_ms);
    if (!shake) {
        return;
    }
    auto& app = Application::GetInstance();
    const bool idle = app.GetDeviceState() == kDeviceStateIdle;
    if (!gate_.Allow(shake, cfg, idle, now_ms)) {
        ESP_LOGI(TAG, "shake detected but not triggering (idle=%d cooldown=%d)", idle,
                 gate_.InCooldown(now_ms, cfg.cooldown_s));
        return;
    }
    gate_.OnTriggered(now_ms);
    ESP_LOGI(TAG, "shake detected, invoking wake word event");
    app.WakeWordInvoke(kShakeEventText);
}

void K10Sensors::RegisterMcpTools() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.sensor.get_environment",
                "读取板载 AHT20 的温度(℃)和相对湿度(%)。返回 JSON："
                "{\"temperature_c\",\"humidity_pct\",\"age_ms\"}。",
                PropertyList(), [this](const PropertyList& properties) -> ToolResult {
                    (void)properties;
                    CachedEnv e;
                    bool ok = env_ok_;
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                        e = env_;
                        xSemaphoreGive(cache_mutex_);
                    }
                    if (!ok || !e.valid) {
                        return std::unexpected("温湿度传感器暂不可用或尚无有效读数");
                    }
                    cJSON* json = cJSON_CreateObject();
                    cJSON_AddNumberToObject(json, "temperature_c", Round1(e.value.temperature_c));
                    cJSON_AddNumberToObject(json, "humidity_pct", Round1(e.value.humidity_pct));
                    cJSON_AddNumberToObject(json, "age_ms",
                                            static_cast<double>(NowMs() - e.updated_ms));
                    return json;
                });

    mcp.AddTool("self.sensor.get_light",
                "读取板载 LTR303ALS 环境光原始计数。ch0 为原始计数，ch1_visible "
                "为另一通道原始计数（通道含义以数据手册为准）。"
                "返回 JSON：{\"ch0\",\"ch1_visible\",\"age_ms\"}。",
                PropertyList(), [this](const PropertyList& properties) -> ToolResult {
                    (void)properties;
                    CachedLight l;
                    bool ok = light_ok_;
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                        l = light_;
                        xSemaphoreGive(cache_mutex_);
                    }
                    if (!ok || !l.valid) {
                        return std::unexpected("光线传感器暂不可用或尚无有效读数");
                    }
                    cJSON* json = cJSON_CreateObject();
                    cJSON_AddNumberToObject(json, "ch0", l.value.ch0);
                    cJSON_AddNumberToObject(json, "ch1_visible", l.value.ch1);
                    cJSON_AddNumberToObject(json, "age_ms",
                                            static_cast<double>(NowMs() - l.updated_ms));
                    return json;
                });

    mcp.AddTool("self.sensor.get_acceleration",
                "读取板载 SC7A20H 三轴加速度(mg)和姿态。orientation 取值 face_up/face_down/"
                "tilt_x/tilt_y/unknown（轴向需实机标定）。返回 JSON："
                "{\"x_mg\",\"y_mg\",\"z_mg\",\"orientation\",\"age_ms\"}。",
                PropertyList(), [this](const PropertyList& properties) -> ToolResult {
                    (void)properties;
                    CachedAccel a;
                    bool ok = accel_ok_;
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                        a = accel_;
                        xSemaphoreGive(cache_mutex_);
                    }
                    if (!ok || !a.valid) {
                        return std::unexpected("加速度传感器暂不可用或尚无有效读数");
                    }
                    cJSON* json = cJSON_CreateObject();
                    cJSON_AddNumberToObject(json, "x_mg", a.value.x_mg);
                    cJSON_AddNumberToObject(json, "y_mg", a.value.y_mg);
                    cJSON_AddNumberToObject(json, "z_mg", a.value.z_mg);
                    cJSON_AddStringToObject(json, "orientation",
                                            k10::OrientationName(k10::ClassifyOrientation(
                                                a.value.x_mg, a.value.y_mg, a.value.z_mg)));
                    cJSON_AddNumberToObject(json, "age_ms",
                                            static_cast<double>(NowMs() - a.updated_ms));
                    return json;
                });

    mcp.AddTool(
        "self.sensor.get_all",
        "一次读取板载温湿度、环境光和三轴加速度。某一路不可用时对应字段 available=false。",
        PropertyList(), [this](const PropertyList& properties) -> ToolResult {
            (void)properties;
            CachedEnv e;
            CachedLight l;
            CachedAccel a;
            bool env_ok = env_ok_;
            bool light_ok = light_ok_;
            bool accel_ok = accel_ok_;
            if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                e = env_;
                l = light_;
                a = accel_;
                xSemaphoreGive(cache_mutex_);
            }
            const int64_t now = NowMs();
            cJSON* root = cJSON_CreateObject();

            cJSON* env = cJSON_AddObjectToObject(root, "environment");
            if (env_ok && e.valid) {
                cJSON_AddBoolToObject(env, "available", true);
                cJSON_AddNumberToObject(env, "temperature_c", Round1(e.value.temperature_c));
                cJSON_AddNumberToObject(env, "humidity_pct", Round1(e.value.humidity_pct));
                cJSON_AddNumberToObject(env, "age_ms", static_cast<double>(now - e.updated_ms));
            } else {
                cJSON_AddBoolToObject(env, "available", false);
            }

            cJSON* light = cJSON_AddObjectToObject(root, "light");
            if (light_ok && l.valid) {
                cJSON_AddBoolToObject(light, "available", true);
                cJSON_AddNumberToObject(light, "ch0", l.value.ch0);
                cJSON_AddNumberToObject(light, "ch1_visible", l.value.ch1);
                cJSON_AddNumberToObject(light, "age_ms", static_cast<double>(now - l.updated_ms));
            } else {
                cJSON_AddBoolToObject(light, "available", false);
            }

            cJSON* accel = cJSON_AddObjectToObject(root, "acceleration");
            if (accel_ok && a.valid) {
                cJSON_AddBoolToObject(accel, "available", true);
                cJSON_AddNumberToObject(accel, "x_mg", a.value.x_mg);
                cJSON_AddNumberToObject(accel, "y_mg", a.value.y_mg);
                cJSON_AddNumberToObject(accel, "z_mg", a.value.z_mg);
                cJSON_AddStringToObject(accel, "orientation",
                                        k10::OrientationName(k10::ClassifyOrientation(
                                            a.value.x_mg, a.value.y_mg, a.value.z_mg)));
                cJSON_AddNumberToObject(accel, "age_ms", static_cast<double>(now - a.updated_ms));
            } else {
                cJSON_AddBoolToObject(accel, "available", false);
            }
            return root;
        });

    mcp.AddTool("self.shake.get_config",
                "查询摇一摇主动触发的开关、灵敏度(1低/2中/3高)和冷却时间(秒)。", PropertyList(),
                [this](const PropertyList& properties) -> ToolResult {
                    (void)properties;
                    k10::ShakeConfig cfg;
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                        cfg = shake_cfg_;
                        xSemaphoreGive(cache_mutex_);
                    }
                    cJSON* json = cJSON_CreateObject();
                    cJSON_AddBoolToObject(json, "enabled", cfg.enabled);
                    cJSON_AddNumberToObject(json, "sensitivity", cfg.sensitivity);
                    cJSON_AddNumberToObject(json, "cooldown_s", cfg.cooldown_s);
                    return json;
                });

    mcp.AddTool("self.shake.set_config",
                "设置摇一摇主动触发。enabled：是否开启；sensitivity：灵敏度 1=低(阈值高)、"
                "2=中、3=高(阈值低)。设置会保存。",
                PropertyList({
                    Property("enabled", kPropertyTypeBoolean, true),
                    Property("sensitivity", kPropertyTypeInteger, 2, 1, 3),
                }),
                [this](const PropertyList& properties) -> ToolResult {
                    bool enabled = properties["enabled"].value<bool>();
                    int sensitivity = properties["sensitivity"].value<int>();
                    if (sensitivity < 1 || sensitivity > 3) {
                        return std::unexpected("sensitivity 必须在 1 到 3 之间");
                    }
                    {
                        Settings settings(kShakeNamespace, true);
                        settings.SetBool("enabled", enabled);
                        settings.SetInt("sensitivity", sensitivity);
                    }
                    if (xSemaphoreTake(cache_mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
                        shake_cfg_.enabled = enabled;
                        shake_cfg_.sensitivity = sensitivity;
                        xSemaphoreGive(cache_mutex_);
                    }
                    ESP_LOGI(TAG, "shake config set: enabled=%d sensitivity=%d", enabled,
                             sensitivity);
                    return true;
                });
}
