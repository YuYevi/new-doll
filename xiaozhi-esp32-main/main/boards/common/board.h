#ifndef BOARD_H
#define BOARD_H

#include <esp_system.h>
#include <cJSON.h>
#include <http.h>
#include <mqtt.h>
#include <network_interface.h>
#include <udp.h>
#include <web_socket.h>
#include <cstdint>
#include <functional>
#include <string>

#include "led/led.h"
#include "backlight.h"
#include "camera.h"
#include "assets.h"

/**
 * Network events for unified callback
 */
enum class NetworkEvent {
    Scanning,              // Network is scanning (WiFi scanning, etc.)
    Connecting,            // Network is connecting (data: SSID/network name)
    Connected,             // Network connected successfully (data: SSID/network name)
    Disconnected,          // Network disconnected
    WifiConfigModeEnter,   // Entered WiFi configuration mode
    WifiConfigModeExit,    // Exited WiFi configuration mode
    // Cellular modem specific events
    ModemDetecting,        // Detecting modem (baud rate, module type)
    ModemErrorNoSim,       // No SIM card detected
    ModemErrorRegDenied,   // Network registration denied
    ModemErrorInitFailed,  // Modem initialization failed
    ModemErrorTimeout      // Operation timeout
};

// Power save level enumeration
enum class PowerSaveLevel {
    LOW_POWER,    // Maximum power saving (lowest power consumption)
    BALANCED,     // Medium power saving (balanced)
    PERFORMANCE,  // No power saving (maximum power consumption / full performance)
};

enum class BleSetupMode : uint8_t {
    BIND_ONLY = 0x00,
    WIFI_PROVISION_AND_BIND = 0x01,
};

// 电量状态。顺序与板级模型一致，板卡可用 switch 转换，避免依赖枚举数值。
enum class BatteryState : uint8_t {
    kUnknown = 0,
    kDischarging,
    kCharging,
    kFull,
    kLow,
    kCritical,
};

struct BatteryInfo {
    int level = -1;          // 0–100，-1 表示未知
    int voltage_mv = 0;      // 电池电压，0 表示无采样能力
    int capacity_mah = 0;    // 电芯标称容量，0 表示未配置
    bool charging = false;
    bool discharging = false;
    bool full = false;
    bool estimated = false;  // ADC 未校准，数值为近似值
    BatteryState state = BatteryState::kUnknown;
};

const char* BatteryStateName(BatteryState state);

// Network event callback type (event, data)
// data contains additional info like SSID for Connecting/Connected events
using NetworkEventCallback = std::function<void(NetworkEvent event, const std::string& data)>;

void* create_board();
class AudioCodec;
class Display;
class Board {
private:
    Board(const Board&) = delete; // 禁用拷贝构造函数
    Board& operator=(const Board&) = delete; // 禁用赋值操作

protected:
    Board();
    std::string GenerateUuid();

    // The "system" block of GetDeviceStatusJson. Shared, so the answer does not depend
    // on which network stack a board happens to be built on.
    void AddSystemStatus(cJSON* root);

    // 软件生成的设备唯一标识
    std::string uuid_;

public:
    static Board& GetInstance() {
        static Board* instance = static_cast<Board*>(create_board());
        return *instance;
    }

    virtual ~Board() = default;
    virtual std::string GetBoardType() = 0;
    virtual std::string GetUuid() { return uuid_; }
    virtual std::string GetImei() { return {}; }
    virtual std::string GetIccid() { return {}; }
    virtual Backlight* GetBacklight() { return nullptr; }
    virtual Led* GetLed();
    virtual AudioCodec* GetAudioCodec() = 0;
    virtual bool GetTemperature(float& esp32temp);
    virtual Display* GetDisplay();
    virtual Camera* GetCamera();
    virtual NetworkInterface* GetNetwork() = 0;
    virtual void StartNetwork() = 0;
    virtual void SetNetworkEventCallback(NetworkEventCallback callback) { (void)callback; }
    virtual const char* GetNetworkStateIcon() = 0;
    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging);
    // 带电压、状态和容量的扩展信息。默认实现回退到 GetBatteryLevel。
    virtual bool GetBatteryInfo(BatteryInfo& info);
    virtual std::string GetSystemInfoJson();
    static const char* ResetReasonName(esp_reset_reason_t reason);
    virtual void SetPowerSaveLevel(PowerSaveLevel level) = 0;
    // 空闲熄屏超时（分钟）：0 = 永不息屏。板卡不支持时返回 -1 / false。
    virtual int GetScreenTimeoutMinutes() { return -1; }
    virtual bool SetScreenTimeoutMinutes(int minutes) {
        (void)minutes;
        return false;
    }
    virtual std::string GetBoardJson() = 0;
    virtual std::string GetDeviceStatusJson() = 0;
    virtual bool EnterBleBindMode(BleSetupMode setup_mode = BleSetupMode::BIND_ONLY) {
        (void)setup_mode;
        return false;
    }
    virtual void ExitBleBindMode() {}
    virtual bool IsBleBindModeActive() const { return false; }
    virtual bool AllowAutomaticSetup() const { return true; }
    virtual bool OnRemoteUnbind() { return false; }
    virtual void OnSetupModeChanged(bool active, BleSetupMode setup_mode) {
        (void)active;
        (void)setup_mode;
    }
};

#define DECLARE_BOARD(BOARD_CLASS_NAME) \
void* create_board() { \
    return new BOARD_CLASS_NAME(); \
}

#endif // BOARD_H
