#ifndef AI_DUAL_EYED_DOLL_POWER_MANAGER_H
#define AI_DUAL_EYED_DOLL_POWER_MANAGER_H

#include <cstdint>
#include <mutex>

namespace doll_battery {

// 电量状态。kLow / kCritical 是放电时的分级，充电时始终为 kCharging / kFull。
enum class State : uint8_t {
    kUnknown = 0,
    kDischarging,
    kCharging,
    kFull,
    kLow,
    kCritical,
};

struct Reading {
    int voltage_mv = 0;
    bool usb_present = false;
    bool charge_active = false;  // 充电中（CHRG 低有效）
    bool charge_done = false;    // 充满（DONE 低有效）
    bool valid = false;
    bool estimated = false;      // ADC 未校准，数值为近似值
};

struct Snapshot {
    int level = -1;             // 显示/上报值，-1 表示未知
    int protection_level = -1;  // 保护判断值，不做显示平滑
    int voltage_mv = 0;
    int capacity_mah = 0;
    bool charging = false;
    bool discharging = false;
    bool full = false;
    bool usb_present = false;
    bool estimated = false;
    State state = State::kUnknown;
};

// 电量分级阈值（放电时）。集中在这里，避免 config.h 与算法各写一份。
constexpr int kLowPercent = 20;
constexpr int kCriticalPercent = 5;
constexpr int kShutdownMv = 3250;

// 单节锂电 OCV 曲线。3.50V 对应 5%，给 4G 发射压降留出约 200mV 余量；
// 3.30V 对应 0%，高于保护板典型 2.5–2.8V 切断点，避免硬切断。
int LevelFromVoltage(int voltage_mv);

// 支持的量产容量（mAh）。未知值回退到 1500。
bool IsSupportedCapacity(int capacity_mah);

const char* StateName(State state);

// 纯逻辑模型：输入一次采样，输出显示值、保护值和状态。
// 不依赖 ESP-IDF，可在主机上直接测试。
class Model {
public:
    void Configure(int capacity_mah);
    void Reset();

    Snapshot Update(const Reading& reading, int64_t now_ms);

    const Snapshot& GetSnapshot() const { return snapshot_; }

private:
    int ChargeOffsetMv() const;
    void ApplyDisplayLevel(int target, bool charging, int64_t now_ms);
    State ResolveState(int protection_level, bool charging, bool full, bool usb,
                       bool valid, int64_t now_ms) const;

    int capacity_mah_ = 1500;
    Snapshot snapshot_;
    int64_t last_step_ms_ = -1;
    int64_t up_since_ms_ = -1;
    int64_t down_since_ms_ = -1;
    int64_t low_since_ms_ = -1;
    // 满电后充电器停止，电压会从 4.2V 回落到 4.05–4.10V。若立刻按 OCV 查表，
    // 显示会从 100% 跳到 92%。用慢降模式把这段回落摊到几十分钟。
    bool full_decay_ = false;
};

}  // namespace doll_battery

// 负责本板的 ADC 采样、USB/充电状态读取和 NVS 校准偏移。
// 纯算法在 doll_battery::Model，本类只做硬件访问，便于主机侧测试。
class BatteryMonitor {
public:
    // 句柄用 void* 保存，避免头文件依赖 ESP-IDF，主机测试可直接包含本文件。
    explicit BatteryMonitor(void* io_expander);
    ~BatteryMonitor();

    BatteryMonitor(const BatteryMonitor&) = delete;
    BatteryMonitor& operator=(const BatteryMonitor&) = delete;

    bool Init();
    bool Update();

    doll_battery::Snapshot GetSnapshot() const;
    bool IsUsbPresent() const;
    bool IsCalibrated() const { return calibrated_; }

private:
    int ReadVoltageMv();
    bool ReadChargePins(bool& charging, bool& done);

    void* io_expander_ = nullptr;
    void* adc_ = nullptr;
    void* cali_ = nullptr;
    bool calibrated_ = false;
    bool cali_is_curve_ = false;
    int voltage_offset_mv_ = 0;
    bool last_usb_present_ = false;
    bool last_charging_ = false;
    bool last_charge_done_ = false;
    int64_t last_charge_read_ms_ = -1;
    doll_battery::Model model_;
    mutable std::mutex mutex_;
    doll_battery::Snapshot snapshot_;
};

#endif  // AI_DUAL_EYED_DOLL_POWER_MANAGER_H
