#include "power_manager.h"

#include <algorithm>

namespace doll_battery {
namespace {

struct Point {
    int mv;
    int percent;
};

// 单节锂电典型放电曲线（25°C，0.2C）。平台段刻意保留足够分辨率，
// 尾部从 3.50V 才开始快速下降，确保 5% 关机点高于保护板切断电压。
constexpr Point kCurve[] = {
    {4200, 100}, {4150, 97}, {4100, 94}, {4050, 90}, {4000, 86}, {3950, 82},
    {3900, 78},  {3860, 73}, {3820, 68}, {3780, 62}, {3750, 56}, {3720, 50},
    {3700, 45},  {3680, 40}, {3660, 35}, {3640, 30}, {3620, 25}, {3600, 20},
    {3570, 15},  {3540, 10}, {3500, 5},  {3300, 0},
};
constexpr size_t kCurveSize = sizeof(kCurve) / sizeof(kCurve[0]);

constexpr int kMinValidMv = 2500;
constexpr int kMaxValidMv = 4500;
constexpr int64_t kLowConfirmMs = 30 * 1000;
constexpr int64_t kDischargeStepMs = 10 * 1000;
constexpr int64_t kChargeStepMs = 10 * 1000;
constexpr int64_t kUpCorrectionMs = 60 * 1000;
constexpr int64_t kChargeDownCorrectionMs = 180 * 1000;
// 满电后电压回落阶段：每 5 分钟最多降 1%，100%→92% 约需 40 分钟。
constexpr int64_t kFullDecayStepMs = 5 * 60 * 1000;

}  // namespace

int LevelFromVoltage(int voltage_mv) {
    if (voltage_mv >= kCurve[0].mv) {
        return 100;
    }
    if (voltage_mv <= kCurve[kCurveSize - 1].mv) {
        return 0;
    }
    for (size_t i = 1; i < kCurveSize; ++i) {
        if (voltage_mv >= kCurve[i].mv) {
            const auto& hi = kCurve[i - 1];
            const auto& lo = kCurve[i];
            return lo.percent + (voltage_mv - lo.mv) * (hi.percent - lo.percent) /
                                    (hi.mv - lo.mv);
        }
    }
    return 0;
}

const char* StateName(State state) {
    switch (state) {
        case State::kDischarging:
            return "discharging";
        case State::kCharging:
            return "charging";
        case State::kFull:
            return "full";
        case State::kLow:
            return "low";
        case State::kCritical:
            return "critical";
        default:
            return "unknown";
    }
}

bool IsSupportedCapacity(int capacity_mah) {
    return capacity_mah == 1000 || capacity_mah == 1500 || capacity_mah == 2000;
}

void Model::Configure(int capacity_mah) {
    capacity_mah_ = IsSupportedCapacity(capacity_mah) ? capacity_mah : 1500;
    Reset();
}

void Model::Reset() {
    snapshot_ = {};
    snapshot_.capacity_mah = capacity_mah_;
    last_step_ms_ = -1;
    up_since_ms_ = -1;
    down_since_ms_ = -1;
    low_since_ms_ = -1;
    full_decay_ = false;
}

int Model::ChargeOffsetMv() const {
    // 容量越大，电芯内阻通常越小，恒流阶段压升越低。
    if (capacity_mah_ <= 1000) {
        return 90;
    }
    if (capacity_mah_ <= 1500) {
        return 70;
    }
    return 55;
}

void Model::ApplyDisplayLevel(int target, bool charging, int64_t now_ms) {
    if (snapshot_.level < 0) {
        snapshot_.level = target;
        last_step_ms_ = now_ms;
        return;
    }
    if (target == snapshot_.level) {
        up_since_ms_ = -1;
        down_since_ms_ = -1;
        return;
    }

    if (target > snapshot_.level) {
        down_since_ms_ = -1;
        if (charging) {
            // 充电时允许较快上升，但每次最多 3%，避免插电瞬间跳到 99%。
            if (last_step_ms_ < 0 || now_ms - last_step_ms_ >= kChargeStepMs) {
                snapshot_.level += std::min(3, target - snapshot_.level);
                last_step_ms_ = now_ms;
            }
        } else {
            // 放电时向上修正必须持续 60 秒，过滤 4G 发射结束后的电压回弹。
            if (up_since_ms_ < 0) {
                up_since_ms_ = now_ms;
            } else if (now_ms - up_since_ms_ >= kUpCorrectionMs) {
                snapshot_.level += 1;
                up_since_ms_ = now_ms;
            }
        }
        return;
    }

    up_since_ms_ = -1;
    if (charging) {
        // 充电时电压被抬高，允许向下修正，但必须持续 3 分钟，防止误掉。
        if (down_since_ms_ < 0) {
            down_since_ms_ = now_ms;
        } else if (now_ms - down_since_ms_ >= kChargeDownCorrectionMs) {
            snapshot_.level -= 1;
            down_since_ms_ = now_ms;
        }
    } else {
        if (full_decay_) {
            // 满电后刚拔电：先保持 100%，再每 5 分钟降 1%，避免用户看到 100→92 的跳变。
            if (last_step_ms_ < 0 || now_ms - last_step_ms_ >= kFullDecayStepMs) {
                snapshot_.level -= 1;
                last_step_ms_ = now_ms;
            }
            if (snapshot_.level - target <= 1) {
                full_decay_ = false;
            }
            return;
        }
        if (last_step_ms_ < 0 || now_ms - last_step_ms_ >= kDischargeStepMs) {
            snapshot_.level -= std::min(2, snapshot_.level - target);
            last_step_ms_ = now_ms;
        }
    }
}

State Model::ResolveState(int protection_level, bool charging, bool full, bool usb,
                          bool valid, int64_t now_ms) const {
    if (!valid) {
        return State::kUnknown;
    }
    if (full) {
        return State::kFull;
    }
    if (charging) {
        return State::kCharging;
    }
    if (!usb && low_since_ms_ >= 0 && now_ms - low_since_ms_ >= kLowConfirmMs) {
        return State::kCritical;
    }
    if (!usb && protection_level >= 0 && protection_level <= kLowPercent) {
        return State::kLow;
    }
    if (usb) {
        // USB 在但既不在充电也未充满：电池未接或充电异常，不标记放电。
        return State::kUnknown;
    }
    return State::kDischarging;
}

Snapshot Model::Update(const Reading& reading, int64_t now_ms) {
    const bool valid = reading.valid && reading.voltage_mv >= kMinValidMv &&
                       reading.voltage_mv <= kMaxValidMv;

    snapshot_.capacity_mah = capacity_mah_;
    snapshot_.usb_present = reading.usb_present;
    snapshot_.estimated = reading.estimated;

    if (!valid) {
        // 采样失败时保留上次显示值，只把状态标为未知，避免上报假 0%。
        snapshot_.state = State::kUnknown;
        snapshot_.charging = false;
        snapshot_.discharging = false;
        snapshot_.full = false;
        return snapshot_;
    }

    snapshot_.voltage_mv = reading.voltage_mv;

    const bool charging = reading.usb_present && reading.charge_active;
    const bool full = reading.usb_present && !reading.charge_active && reading.charge_done;
    snapshot_.charging = charging;
    snapshot_.full = full;
    snapshot_.discharging = !reading.usb_present;

    const int offset = charging ? ChargeOffsetMv() : 0;
    const int ocv = std::max(kMinValidMv, reading.voltage_mv - offset);
    const int protection = LevelFromVoltage(ocv);
    snapshot_.protection_level = protection;

    const bool low = !charging && !full &&
                     (protection <= kCriticalPercent || reading.voltage_mv < kShutdownMv);
    if (low) {
        if (low_since_ms_ < 0) {
            low_since_ms_ = now_ms;
        }
    } else {
        low_since_ms_ = -1;
    }

    const State state =
        ResolveState(protection, charging, full, reading.usb_present, valid, now_ms);
    snapshot_.state = state;

    if (full) {
        snapshot_.level = 100;
        full_decay_ = true;
        last_step_ms_ = now_ms;
        up_since_ms_ = -1;
        down_since_ms_ = -1;
        return snapshot_;
    }

    int target = protection;
    if (charging) {
        // 充电时永远不显示 100%，只有 DONE 才允许满电，避免虚高卡死。
        target = std::min(target, 99);
    }
    ApplyDisplayLevel(target, charging, now_ms);
    return snapshot_;
}

}  // namespace doll_battery

// 硬件层。主机测试时用 -DDOLL_BATTERY_HOST_TEST 编译，只保留上面的纯逻辑模型。
#ifndef DOLL_BATTERY_HOST_TEST

#include "config.h"
#include "settings.h"

#include <driver/gpio.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_io_expander.h>
#include <esp_log.h>
#include <esp_timer.h>

namespace {
constexpr char kTag[] = "DollBattery";
constexpr int kSampleCount = 16;
constexpr int kAdcFullScale = 4095;
constexpr int kAdcReferenceMv = 3300;
}  // namespace

BatteryMonitor::BatteryMonitor(void* io_expander) : io_expander_(io_expander) {}

BatteryMonitor::~BatteryMonitor() {
    if (cali_ != nullptr) {
        auto* cali = static_cast<adc_cali_handle_t>(cali_);
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        if (cali_is_curve_) {
            adc_cali_delete_scheme_curve_fitting(cali);
        }
#endif
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        if (!cali_is_curve_) {
            adc_cali_delete_scheme_line_fitting(cali);
        }
#endif
    }
    if (adc_ != nullptr) {
        adc_oneshot_del_unit(static_cast<adc_oneshot_unit_handle_t>(adc_));
    }
}

bool BatteryMonitor::Init() {
    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id = ADC_UNIT_1;
    adc_oneshot_unit_handle_t adc = nullptr;
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &adc);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "创建 ADC 单元失败：%s", esp_err_to_name(err));
        return false;
    }
    adc_ = adc;

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten = BATTERY_ADC_ATTEN;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    err = adc_oneshot_config_channel(adc, BATTERY_ADC_CHANNEL, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "配置电池 ADC 通道失败：%s", esp_err_to_name(err));
        return false;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t curve_cfg = {};
    curve_cfg.unit_id = ADC_UNIT_1;
    curve_cfg.chan = BATTERY_ADC_CHANNEL;
    curve_cfg.atten = BATTERY_ADC_ATTEN;
    curve_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    adc_cali_handle_t cali = nullptr;
    if (adc_cali_create_scheme_curve_fitting(&curve_cfg, &cali) == ESP_OK) {
        cali_ = cali;
        calibrated_ = true;
        cali_is_curve_ = true;
        ESP_LOGI(kTag, "ADC 曲线拟合校准已启用");
    }
#endif
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated_) {
        adc_cali_line_fitting_config_t line_cfg = {};
        line_cfg.unit_id = ADC_UNIT_1;
        line_cfg.atten = BATTERY_ADC_ATTEN;
        line_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
        adc_cali_handle_t cali = nullptr;
        if (adc_cali_create_scheme_line_fitting(&line_cfg, &cali) == ESP_OK) {
            cali_ = cali;
            calibrated_ = true;
            ESP_LOGI(kTag, "ADC 线性拟合校准已启用");
        }
    }
#endif
    if (!calibrated_) {
        // 不静默禁用：用 3.3V 参考做近似换算，并在上报里标记 estimated。
        ESP_LOGW(kTag, "ADC 校准不可用，电量使用近似换算");
    }

    Settings settings("battery", false);
    voltage_offset_mv_ = settings.GetInt("mv_offset", 0);
    if (voltage_offset_mv_ != 0) {
        ESP_LOGI(kTag, "电池电压校准偏移：%d mV", voltage_offset_mv_);
    }

    // 产线可为不同容量电芯写 NVS，避免每款电池单独编译固件。
    const int stored_capacity = settings.GetInt("capacity_mah", 0);
    const int capacity_mah = doll_battery::IsSupportedCapacity(stored_capacity)
                                 ? stored_capacity
                                 : BATTERY_CAPACITY_MAH;
    if (stored_capacity != 0) {
        ESP_LOGI(kTag, "电池容量来自 NVS：%d mAh", capacity_mah);
    }

    model_.Configure(capacity_mah);
    Update();
    return true;
}

int BatteryMonitor::ReadVoltageMv() {
    if (adc_ == nullptr) {
        return -1;
    }
    auto* adc = static_cast<adc_oneshot_unit_handle_t>(adc_);
    auto* cali = calibrated_ ? static_cast<adc_cali_handle_t>(cali_) : nullptr;

    int samples[kSampleCount] = {};
    for (int i = 0; i < kSampleCount; ++i) {
        int raw = 0;
        if (adc_oneshot_read(adc, BATTERY_ADC_CHANNEL, &raw) != ESP_OK) {
            return -1;
        }
        int mv = 0;
        if (cali != nullptr) {
            if (adc_cali_raw_to_voltage(cali, raw, &mv) != ESP_OK) {
                return -1;
            }
        } else {
            mv = raw * kAdcReferenceMv / kAdcFullScale;
        }
        samples[i] = mv;
    }

    // 去掉两端各 1/4，取中间 8 个样本平均，抑制 4G 发射等瞬时尖峰。
    std::sort(samples, samples + kSampleCount);
    int sum = 0;
    for (int i = kSampleCount / 4; i < kSampleCount * 3 / 4; ++i) {
        sum += samples[i];
    }
    const int average = sum / (kSampleCount / 2);
    return average * BATTERY_VOLTAGE_DIVIDER + voltage_offset_mv_;
}

bool BatteryMonitor::ReadChargePins(bool& charging, bool& done) {
    charging = false;
    done = false;
    if (io_expander_ == nullptr) {
        return false;
    }
    uint32_t inputs = 0;
    const auto err = esp_io_expander_get_level(
        static_cast<esp_io_expander_handle_t>(io_expander_),
        IO_EXPANDER_CHARGING | IO_EXPANDER_CHARGE_DONE, &inputs);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "读取充电状态失败：%s", esp_err_to_name(err));
        return false;
    }
    // 两个状态脚均为低有效，上拉电源来自 USB_5V。
    charging = (inputs & IO_EXPANDER_CHARGING) == 0;
    done = (inputs & IO_EXPANDER_CHARGE_DONE) == 0;
    return true;
}

bool BatteryMonitor::Update() {
    const int voltage_mv = ReadVoltageMv();
    const bool usb_present = gpio_get_level(USB_DETECT_GPIO) != 0;
    const int64_t now_ms = esp_timer_get_time() / 1000;

    // 充电状态脚在 TCA9554 上，走 I2C。USB 插拔时立即刷新，其余时间 10 秒一次，
    // 避免每秒占用共享 I2C 总线影响 IMU 和触摸轮询。
    const bool usb_changed = usb_present != last_usb_present_;
    if (usb_present && (usb_changed || last_charge_read_ms_ < 0 ||
                        now_ms - last_charge_read_ms_ >= 10 * 1000)) {
        bool charging = false;
        bool done = false;
        if (ReadChargePins(charging, done)) {
            last_charging_ = charging;
            last_charge_done_ = done;
            last_charge_read_ms_ = now_ms;
        }
    }
    if (!usb_present) {
        last_charging_ = false;
        last_charge_done_ = false;
    }
    last_usb_present_ = usb_present;

    doll_battery::Reading reading;
    reading.voltage_mv = voltage_mv;
    reading.usb_present = usb_present;
    reading.charge_active = last_charging_;
    reading.charge_done = last_charge_done_;
    reading.valid = voltage_mv > 0;
    reading.estimated = !calibrated_;

    const auto snapshot = model_.Update(reading, now_ms);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_ = snapshot;
    }

    if (!reading.valid) {
        ESP_LOGW(kTag, "电池采样无效，保持上次电量 %d%%", snapshot.level);
    }
    return reading.valid;
}

doll_battery::Snapshot BatteryMonitor::GetSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshot_;
}

bool BatteryMonitor::IsUsbPresent() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshot_.usb_present;
}

#endif  // DOLL_BATTERY_HOST_TEST
