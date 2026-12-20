#ifndef K10_SENSORS_H
#define K10_SENSORS_H

// Unihiker K10 (df-k10) onboard sensors + shake-to-wake.
// Sensors share the board I2C bus (port 1, SDA=GPIO47 / SCL=GPIO48) with XL9535, GC2145 and
// ES7243E.

#include <driver/i2c_master.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cstddef>
#include <cstdint>

// ---------------------------------------------------------------------------
// Pure logic (no ESP-IDF dependency beyond stdint): decoding, orientation and
// shake detection. Compiled as-is by the host unit tests.
// ---------------------------------------------------------------------------
namespace k10 {

constexpr uint8_t kSc7a20hAddr = 0x19;
constexpr uint8_t kLtr303Addr = 0x29;
constexpr uint8_t kAht20Addr = 0x38;

// ---- SC7A20H --------------------------------------------------------------
// 6 bytes from OUT_X_L..OUT_Z_H, little-endian, 12-bit left-justified.
inline int16_t DecodeSc7a20hAxis(uint8_t lo, uint8_t hi) {
    uint16_t raw = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
    int32_t v = raw >= 0x8000 ? static_cast<int32_t>(raw) - 0x10000 : static_cast<int32_t>(raw);
    return static_cast<int16_t>(v >> 4);  // arithmetic shift by 4, 1 mg/LSB at +/-2g HR
}

struct AccelSample {
    int16_t x_mg = 0;
    int16_t y_mg = 0;
    int16_t z_mg = 0;
};

inline AccelSample DecodeSc7a20h(const uint8_t b[6]) {
    return AccelSample{DecodeSc7a20hAxis(b[0], b[1]), DecodeSc7a20hAxis(b[2], b[3]),
                       DecodeSc7a20hAxis(b[4], b[5])};
}

enum class Orientation { kFaceUp, kFaceDown, kTiltX, kTiltY, kUnknown };

inline const char* OrientationName(Orientation o) {
    switch (o) {
        case Orientation::kFaceUp:
            return "face_up";
        case Orientation::kFaceDown:
            return "face_down";
        case Orientation::kTiltX:
            return "tilt_x";
        case Orientation::kTiltY:
            return "tilt_y";
        default:
            return "unknown";
    }
}

// Axis mapping is a design assumption and must be confirmed on real hardware:
// |z| dominant and positive -> face_up, negative -> face_down; otherwise the
// dominant lateral axis gives tilt_x / tilt_y. Near-zero magnitude -> unknown.
inline Orientation ClassifyOrientation(int x_mg, int y_mg, int z_mg) {
    auto abs_i = [](int v) { return v < 0 ? -v : v; };
    const int ax = abs_i(x_mg);
    const int ay = abs_i(y_mg);
    const int az = abs_i(z_mg);
    constexpr int kDominantMg = 650;
    constexpr int kMinMagnitudeMg = 300;
    if (ax < kMinMagnitudeMg && ay < kMinMagnitudeMg && az < kMinMagnitudeMg) {
        return Orientation::kUnknown;
    }
    if (az >= kDominantMg && az >= ax && az >= ay) {
        return z_mg >= 0 ? Orientation::kFaceUp : Orientation::kFaceDown;
    }
    if (ax >= kDominantMg && ax > az && ax >= ay) {
        return Orientation::kTiltX;
    }
    if (ay >= kDominantMg && ay > az && ay > ax) {
        return Orientation::kTiltY;
    }
    return Orientation::kUnknown;
}

// ---- LTR303ALS ------------------------------------------------------------
// 4 bytes read from 0x88: CH1_L, CH1_H (visible+IR), CH0_L, CH0_H (visible).
struct LightSample {
    uint16_t ch0 = 0;
    uint16_t ch1 = 0;
};

inline LightSample DecodeLtr303(const uint8_t b[4]) {
    LightSample s;
    s.ch1 = static_cast<uint16_t>(b[0]) | (static_cast<uint16_t>(b[1]) << 8);
    s.ch0 = static_cast<uint16_t>(b[2]) | (static_cast<uint16_t>(b[3]) << 8);
    return s;
}

// ---- AHT20 ----------------------------------------------------------------
// 6 bytes: status, RH[19:12], RH[11:4], RH[3:0]<<4|T[19:16], T[15:8], T[7:0].
struct EnvSample {
    float temperature_c = 0.0f;
    float humidity_pct = 0.0f;
};

inline uint32_t Aht20RawHumidity(const uint8_t b[6]) {
    return (static_cast<uint32_t>(b[1]) << 12) | (static_cast<uint32_t>(b[2]) << 4) |
           (static_cast<uint32_t>(b[3]) >> 4);
}

inline uint32_t Aht20RawTemperature(const uint8_t b[6]) {
    return ((static_cast<uint32_t>(b[3]) & 0x0F) << 16) | (static_cast<uint32_t>(b[4]) << 8) |
           static_cast<uint32_t>(b[5]);
}

inline EnvSample DecodeAht20(const uint8_t b[6]) {
    EnvSample s;
    s.humidity_pct = static_cast<float>(Aht20RawHumidity(b)) * 100.0f / 1048576.0f;
    s.temperature_c = static_cast<float>(Aht20RawTemperature(b)) * 200.0f / 1048576.0f - 50.0f;
    return s;
}

// ---- Shake detection ------------------------------------------------------
struct ShakeConfig {
    bool enabled = true;
    int sensitivity = 2;  // 1 = low sensitivity (high threshold) .. 3 = high sensitivity
    int cooldown_s = 12;
};

// Sensitivity 1/2/3 -> high/medium/low impulse threshold (suggested values, tune on hardware).
inline int ShakeThresholdMg(int sensitivity) {
    switch (sensitivity) {
        case 1:
            return 1200;
        case 3:
            return 450;
        case 2:
        default:
            return 750;
    }
}

// Detects a shake: >= 3 impulses (d = |dx|+|dy|+|dz| > threshold) inside a 1.0 s window,
// with at least one axis direction reversal between consecutive impulses.
class ShakeDetector {
public:
    static constexpr int64_t kWindowMs = 1000;
    static constexpr int kMinImpulses = 3;
    static constexpr int kImpulseNoiseFloorMg = 40;  // ignore sign of tiny axis deltas

    void SetSensitivity(int sensitivity) {
        sensitivity_ = (sensitivity < 1 || sensitivity > 3) ? 2 : sensitivity;
    }
    int sensitivity() const { return sensitivity_; }

    void Reset() {
        has_prev_ = false;
        ResetWindow();
    }

    // Feed one accelerometer sample. Returns true when a shake gesture completes on this sample.
    bool Feed(int x_mg, int y_mg, int z_mg, int64_t now_ms) {
        if (!has_prev_) {
            prev_x_ = x_mg;
            prev_y_ = y_mg;
            prev_z_ = z_mg;
            has_prev_ = true;
            return false;
        }
        const int dx = x_mg - prev_x_;
        const int dy = y_mg - prev_y_;
        const int dz = z_mg - prev_z_;
        prev_x_ = x_mg;
        prev_y_ = y_mg;
        prev_z_ = z_mg;

        const int d = Abs(dx) + Abs(dy) + Abs(dz);
        if (d <= ShakeThresholdMg(sensitivity_)) {
            if (window_active_ && now_ms - window_start_ms_ > kWindowMs) {
                ResetWindow();
            }
            return false;
        }

        if (window_active_ && now_ms - window_start_ms_ > kWindowMs) {
            ResetWindow();
        }
        if (!window_active_) {
            window_active_ = true;
            window_start_ms_ = now_ms;
        }
        ++impulse_count_;

        const int sx = Sign(dx);
        const int sy = Sign(dy);
        const int sz = Sign(dz);
        if (impulse_count_ > 1) {
            if ((sx != 0 && last_sx_ != 0 && sx != last_sx_) ||
                (sy != 0 && last_sy_ != 0 && sy != last_sy_) ||
                (sz != 0 && last_sz_ != 0 && sz != last_sz_)) {
                reversal_ = true;
            }
        }
        if (sx != 0)
            last_sx_ = sx;
        if (sy != 0)
            last_sy_ = sy;
        if (sz != 0)
            last_sz_ = sz;

        if (impulse_count_ >= kMinImpulses && reversal_) {
            ResetWindow();
            return true;
        }
        return false;
    }

    int impulse_count() const { return impulse_count_; }

private:
    static int Abs(int v) { return v < 0 ? -v : v; }
    int Sign(int v) const {
        if (v > kImpulseNoiseFloorMg)
            return 1;
        if (v < -kImpulseNoiseFloorMg)
            return -1;
        return 0;
    }
    void ResetWindow() {
        window_active_ = false;
        impulse_count_ = 0;
        reversal_ = false;
        last_sx_ = last_sy_ = last_sz_ = 0;
    }

    int sensitivity_ = 2;
    bool has_prev_ = false;
    int prev_x_ = 0;
    int prev_y_ = 0;
    int prev_z_ = 0;
    bool window_active_ = false;
    int64_t window_start_ms_ = 0;
    int impulse_count_ = 0;
    bool reversal_ = false;
    int last_sx_ = 0;
    int last_sy_ = 0;
    int last_sz_ = 0;
};

// Trigger gate: shake only fires when enabled, device idle, and outside the cooldown.
class ShakeTriggerGate {
public:
    void OnTriggered(int64_t now_ms) {
        last_trigger_ms_ = now_ms;
        has_triggered_ = true;
    }
    bool InCooldown(int64_t now_ms, int cooldown_s) const {
        return has_triggered_ &&
               (now_ms - last_trigger_ms_) < static_cast<int64_t>(cooldown_s) * 1000;
    }
    bool Allow(bool shake_detected, const ShakeConfig& cfg, bool device_idle,
               int64_t now_ms) const {
        return shake_detected && cfg.enabled && device_idle && !InCooldown(now_ms, cfg.cooldown_s);
    }

private:
    bool has_triggered_ = false;
    int64_t last_trigger_ms_ = 0;
};

}  // namespace k10

// ---------------------------------------------------------------------------
// Board driver: I2C access, polling task, cache and MCP tools.
// ---------------------------------------------------------------------------
class K10Sensors {
public:
    explicit K10Sensors(i2c_master_bus_handle_t bus);
    ~K10Sensors();
    K10Sensors(const K10Sensors&) = delete;
    K10Sensors& operator=(const K10Sensors&) = delete;

    // Initializes whichever sensors respond; a failed sensor does not stop the others.
    // Starts the polling task if at least one sensor initialized.
    bool Start();
    void RegisterMcpTools();

private:
    struct CachedEnv {
        bool valid = false;
        k10::EnvSample value;
        int64_t updated_ms = 0;
    };
    struct CachedLight {
        bool valid = false;
        k10::LightSample value;
        int64_t updated_ms = 0;
    };
    struct CachedAccel {
        bool valid = false;
        k10::AccelSample value;
        int64_t updated_ms = 0;
    };

    static void TaskEntry(void* arg);
    void TaskLoop();

    // I2C helpers. Caller holds i2c_mutex_. Never abort on error.
    esp_err_t AddDevice(uint8_t addr, i2c_master_dev_handle_t* out);
    esp_err_t WriteBytes(i2c_master_dev_handle_t dev, const uint8_t* data, size_t len);
    esp_err_t WriteReg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value);
    esp_err_t ReadRegs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t* data, size_t len);
    esp_err_t ReadDirect(i2c_master_dev_handle_t dev, uint8_t* data, size_t len);
    void NoteResult(esp_err_t err, int64_t now_ms);

    bool InitSc7a20h();
    bool InitLtr303();
    bool InitAht20();
    bool ReadAccel(k10::AccelSample& out);
    bool ReadLight(k10::LightSample& out);
    // Called with i2c_mutex_ held. Releases and re-acquires it while the AHT20 converts.
    // *locked reports whether i2c_mutex_ is still held on return.
    bool ReadEnvironment(k10::EnvSample& out, bool* locked);

    bool LockI2c(TickType_t ticks);
    void UnlockI2c();

    void LoadShakeConfig();
    void HandleShake(const k10::AccelSample& s, int64_t now_ms);

    i2c_master_bus_handle_t bus_;
    i2c_master_dev_handle_t sc7a20h_ = nullptr;
    i2c_master_dev_handle_t ltr303_ = nullptr;
    i2c_master_dev_handle_t aht20_ = nullptr;
    SemaphoreHandle_t i2c_mutex_ = nullptr;
    SemaphoreHandle_t cache_mutex_ = nullptr;
    TaskHandle_t task_ = nullptr;
    bool started_ = false;

    bool accel_ok_ = false;
    bool light_ok_ = false;
    bool env_ok_ = false;

    int consecutive_errors_ = 0;
    int64_t last_bus_reset_ms_ = 0;
    uint32_t i2c_error_total_ = 0;
    uint32_t bus_reset_total_ = 0;

    CachedEnv env_;
    CachedLight light_;
    CachedAccel accel_;

    k10::ShakeDetector detector_;
    k10::ShakeTriggerGate gate_;
    k10::ShakeConfig shake_cfg_;
};

#endif  // K10_SENSORS_H
