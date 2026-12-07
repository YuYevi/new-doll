#ifndef MQTT_CONTROL_H
#define MQTT_CONTROL_H

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <esp_timer.h>

class MqttControlTransport;
struct cJSON;

class MqttControl {
public:
    static MqttControl& GetInstance();

    void Start();
    // 在关闭网络前调用，支持重复调用。
    void Stop(const std::string& reason = "shutdown");
    bool IsConnected() const;
    // 仅允许在关机或重启任务中等待，避免阻塞应用主循环。
    bool WaitStopped(uint32_t timeout_ms = 45000);

private:
    MqttControl();
    ~MqttControl();

    static void RetryTimerCallback(void* arg);
    static void BatteryTimerCallback(void* arg);
    bool RegisterDevice();
    bool ConnectBroker();
    void StartLocked();
    void ScheduleConnectionSetup(uint32_t client_generation, uint32_t connection_generation);
    void HandleCommand(const std::string& payload);
    bool PublishDeviceInfo();
    void PublishBatteryIfChanged();
    bool PublishJson(const char* suffix, const cJSON* json, bool stop_after = false);
    void ScheduleRetry();
    std::string DeviceId() const;
    std::string BuildTopic(const char* suffix) const;

    bool Submit(std::function<void()> job, bool replace_pending = false);
    void Worker();
    void StopLocked(const std::string& reason);
    std::mutex jobs_mutex_;
    std::deque<std::function<void()>> jobs_;
    TaskHandle_t worker_ = nullptr;
    EventGroupHandle_t stopped_event_ = nullptr;
    std::atomic_bool stop_requested_{true};
    std::atomic<uint32_t> request_generation_{0};
    std::atomic<unsigned> pending_commands_{0};
    std::atomic_bool offline_pending_{false};
    bool telemetry_pending_ = false;
    std::string offline_reason_;
    std::mutex mutex_;
    std::unique_ptr<MqttControlTransport> mqtt_;
    esp_timer_handle_t retry_timer_ = nullptr;
    esp_timer_handle_t battery_timer_ = nullptr;
    std::atomic<int> last_battery_level_{-1};
    std::atomic<int> last_battery_state_{0};
    std::atomic<int64_t> last_battery_report_us_{0};
    std::atomic<bool> connected_{false};
    std::atomic<bool> stopped_{true};
    std::atomic<bool> setup_pending_{false};
    std::atomic<uint32_t> client_generation_{0};
    std::atomic<uint32_t> connection_generation_{0};
};

#endif
