#include "mqtt_control.h"
#include "mqtt_control_transport.h"

#include "application.h"
#include "audio_codec.h"
#include "board.h"
#include "settings.h"
#include "system_info.h"

#include <esp_app_desc.h>
#include <esp_log.h>
#include <cJSON.h>
#include <mqtt.h>

#include <ota_url.h>
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>

#define TAG "MqttControl"

namespace {

constexpr int kTokenRefreshAheadSeconds = 3600;
constexpr int kRetryDelayUs = 15 * 1000 * 1000;
constexpr int kStatusAckTimeoutMs = 3000;
// 电量上报节流：至少间隔 60 秒，且变化达到 2% 或状态切换才发送。
constexpr int64_t kBatteryReportIntervalUs = 60LL * 1000 * 1000;
constexpr int kBatteryLevelDelta = 2;

std::string BuildStatus(const std::string& device_id, bool online, const std::string& reason,
                        bool will = false) {
    cJSON* status = cJSON_CreateObject();
    if (status == nullptr) {
        return {};
    }
    const time_t now = time(nullptr);
    bool complete = cJSON_AddBoolToObject(status, "online", online) != nullptr &&
                    cJSON_AddStringToObject(status, "deviceId", device_id.c_str()) != nullptr &&
                    cJSON_AddStringToObject(status, "reason", reason.c_str()) != nullptr;
    // 遗嘱消息在连接前准备，因此无法确定实际发送时间。
    complete =
        (will || now < 1577836800
             ? cJSON_AddNullToObject(status, "timestamp")
             : cJSON_AddNumberToObject(status, "timestamp", static_cast<double>(now))) != nullptr &&
        complete;
    char* json = complete ? cJSON_PrintUnformatted(status) : nullptr;
    std::string result = json != nullptr ? json : "";
    cJSON_free(json);
    cJSON_Delete(status);
    return result;
}

std::string GetAuthUrl() {
    // OTA 的 mqtt_control.auth_url 会写入 mqtt_ctrl，认证地址只使用这一份。
    return Settings("mqtt_ctrl", false).GetString("auth_url");
}

bool ParseEndpoint(const std::string& endpoint, std::string* host, int* port) {
    if (endpoint.empty() || endpoint.size() > 256 ||
        endpoint.find_first_of("/\"\\ \r\n\t") != std::string::npos)
        return false;
    const auto colon = endpoint.rfind(':');
    *port = 1883;
    *host = colon == std::string::npos ? endpoint : endpoint.substr(0, colon);
    if (host->empty() || host->find(':') != std::string::npos)
        return false;
    if (colon == std::string::npos)
        return true;
    const auto text = endpoint.substr(colon + 1);
    int parsed = 0;
    if (text.empty() || text.size() > 5)
        return false;
    for (const auto ch : text) {
        if (ch < '0' || ch > '9')
            return false;
        parsed = parsed * 10 + ch - '0';
    }
    *port = parsed;
    return parsed > 0 && parsed <= 65535;
}

cJSON* BuildDeviceInfo() {
    auto& board = Board::GetInstance();
    cJSON* info = cJSON_CreateObject();
    if (info == nullptr) {
        return nullptr;
    }

    // 蜂窝网络标识保持字符串格式，保留可能存在的前导零。
    bool complete =
        cJSON_AddStringToObject(info, "mac_address", SystemInfo::GetMacAddress().c_str()) !=
            nullptr &&
        cJSON_AddStringToObject(info, "uuid", board.GetUuid().c_str()) != nullptr &&
        cJSON_AddStringToObject(info, "version", esp_app_get_description()->version) != nullptr &&
        cJSON_AddStringToObject(info, "imei", board.GetImei().c_str()) != nullptr &&
        cJSON_AddStringToObject(info, "iccid", board.GetIccid().c_str()) != nullptr;

    auto* backlight = board.GetBacklight();
    complete =
        (backlight != nullptr ? cJSON_AddNumberToObject(info, "brightness", backlight->brightness())
                              : cJSON_AddNullToObject(info, "brightness")) != nullptr &&
        complete;
    auto* codec = board.GetAudioCodec();
    complete = (codec != nullptr ? cJSON_AddNumberToObject(info, "volume", codec->output_volume())
                                 : cJSON_AddNullToObject(info, "volume")) != nullptr &&
               complete;
    // 0 表示永不息屏；不支持空闲熄屏的板卡给 null。
    const int screen_timeout = board.GetScreenTimeoutMinutes();
    complete = (screen_timeout >= 0
                    ? cJSON_AddNumberToObject(info, "screen_timeout_minutes", screen_timeout)
                    : cJSON_AddNullToObject(info, "screen_timeout_minutes")) != nullptr &&
               complete;
    BatteryInfo battery_info;
    const bool has_battery = board.GetBatteryInfo(battery_info);
    complete = (has_battery ? cJSON_AddNumberToObject(info, "battery_level", battery_info.level)
                            : cJSON_AddNullToObject(info, "battery_level")) != nullptr &&
               complete;
    if (has_battery) {
        complete =
            cJSON_AddBoolToObject(info, "battery_charging", battery_info.charging) != nullptr &&
            complete;
        complete = cJSON_AddStringToObject(info, "battery_state",
                                           BatteryStateName(battery_info.state)) != nullptr &&
                   complete;
        complete = cJSON_AddNumberToObject(info, "battery_voltage_mv",
                                           battery_info.voltage_mv) != nullptr &&
                   complete;
        complete = cJSON_AddNumberToObject(info, "battery_capacity_mah",
                                           battery_info.capacity_mah) != nullptr &&
                   complete;
        complete = cJSON_AddBoolToObject(info, "battery_estimated",
                                         battery_info.estimated) != nullptr &&
                   complete;
    }
    if (!complete) {
        cJSON_Delete(info);
        return nullptr;
    }

    return info;
}

}  // namespace

MqttControl& MqttControl::GetInstance() {
    static MqttControl instance;
    return instance;
}

MqttControl::MqttControl() {
    esp_timer_create_args_t timer_args = {
        .callback = &MqttControl::RetryTimerCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "mqtt_ctrl_retry",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &retry_timer_));
    esp_timer_create_args_t battery_args = {
        .callback = &MqttControl::BatteryTimerCallback,
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "mqtt_ctrl_battery",
        .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&battery_args, &battery_timer_));
    stopped_event_ = xEventGroupCreate();
    ESP_ERROR_CHECK(stopped_event_ ? ESP_OK : ESP_ERR_NO_MEM);
    xEventGroupSetBits(stopped_event_, BIT0);
}

MqttControl::~MqttControl() {
    if (retry_timer_ != nullptr) {
        esp_timer_stop(retry_timer_);
        esp_timer_delete(retry_timer_);
        retry_timer_ = nullptr;
    }
    if (battery_timer_ != nullptr) {
        esp_timer_stop(battery_timer_);
        esp_timer_delete(battery_timer_);
        battery_timer_ = nullptr;
    }
}

void MqttControl::BatteryTimerCallback(void* arg) {
    static_cast<MqttControl*>(arg)->PublishBatteryIfChanged();
}

bool MqttControl::Submit(std::function<void()> job, bool replace_pending) {
    {
        std::lock_guard<std::mutex> lock(jobs_mutex_);
        if (!worker_ && xTaskCreate([](void* arg) { static_cast<MqttControl*>(arg)->Worker(); },
                                    "mqtt_control", 8192, this, 2, &worker_) != pdPASS) {
            ESP_LOGE(TAG, "创建 MQTT 控制工作任务失败");
            return false;
        }
        if (replace_pending)
            jobs_.clear();
        if (jobs_.size() >= 16) {
            ESP_LOGW(TAG, "MQTT 控制工作队列已满");
            return false;
        }
        jobs_.push_back(std::move(job));
    }
    xTaskNotifyGive(worker_);
    return true;
}

void MqttControl::Worker() {
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (true) {
            std::function<void()> job;
            {
                std::lock_guard<std::mutex> lock(jobs_mutex_);
                if (jobs_.empty())
                    break;
                job = std::move(jobs_.front());
                jobs_.pop_front();
            }
            job();
        }
    }
}

void MqttControl::RetryTimerCallback(void* arg) {
    auto* self = static_cast<MqttControl*>(arg);
    const uint32_t generation = self->client_generation_;
    if (!self->Submit([self, generation]() {
            std::lock_guard<std::mutex> lock(self->mutex_);
            if (generation != self->client_generation_)
                return;
            if (self->stopped_ || self->stop_requested_) {
                if (self->offline_pending_)
                    self->StopLocked(self->offline_reason_);
                return;
            }
            if (self->connected_ && self->setup_pending_) {
                self->ScheduleConnectionSetup(generation, self->connection_generation_);
            } else if (self->connected_ && self->telemetry_pending_) {
                self->PublishDeviceInfo();
            } else {
                self->StartLocked();
            }
        })) {
        self->ScheduleRetry();
    }
}

std::string MqttControl::DeviceId() const { return SystemInfo::GetMacAddress(); }

std::string MqttControl::BuildTopic(const char* suffix) const {
    return "device/" + DeviceId() + "/" + suffix;
}

void MqttControl::ScheduleRetry() {
    if ((stopped_ && !offline_pending_) || retry_timer_ == nullptr) {
        return;
    }
    esp_timer_stop(retry_timer_);
    esp_timer_start_once(retry_timer_, kRetryDelayUs);
}

bool MqttControl::RegisterDevice() {
    const std::string url = GetAuthUrl();
    if (!wifi_config::IsValidOtaUrl(url)) {
        ESP_LOGE(TAG, "OTA 响应缺少有效的认证地址");
        return false;
    }
    Settings auth("auth", false);
    const int expires_at = auth.GetInt("expires", 0);
    const bool expiring =
        expires_at <= 0 ||
        time(nullptr) >= static_cast<time_t>(expires_at - kTokenRefreshAheadSeconds);
    // 不复用其他认证服务或旧版固件留下的令牌。
    if (!auth.GetString("token").empty() && !expiring && auth.GetString("auth_url") == url) {
        return true;
    }

    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "网络尚未就绪，无法注册设备");
        return false;
    }
    auto http = network->CreateHttp(1);
    if (http == nullptr) {
        ESP_LOGE(TAG, "创建认证 HTTP 客户端失败");
        return false;
    }

    const std::string device_id = DeviceId();
    cJSON* req = cJSON_CreateObject();
    cJSON_AddStringToObject(req, "deviceId", device_id.c_str());
    char* req_str = cJSON_PrintUnformatted(req);
    std::string body = req_str != nullptr ? req_str : "";
    cJSON_free(req_str);
    cJSON_Delete(req);
    if (body.empty()) {
        ESP_LOGE(TAG, "构建认证请求失败");
        return false;
    }

    http->SetTimeout(30000);
    http->SetHeader("Content-Type", "application/json");
    http->SetContent(std::move(body));
    ESP_LOGI(TAG, "注册设备 %s，认证地址：%s", device_id.c_str(), url.c_str());
    if (auto opened = http->Open("POST", url); !opened) {
        ESP_LOGE(TAG, "连接认证服务器失败：%s", opened.error().ToString().c_str());
        return false;
    }
    const auto status_code = http->GetStatusCode();
    std::string response = http->ReadAll();
    http->Close();
    if (!status_code || *status_code != 200) {
        ESP_LOGE(TAG, "设备注册被拒绝，HTTP 状态码=%d", status_code ? *status_code : -1);
        return false;
    }

    cJSON* root = cJSON_Parse(response.c_str());
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "解析认证响应失败");
        return false;
    }
    cJSON* code = cJSON_GetObjectItem(root, "code");
    if (code != nullptr && (!cJSON_IsNumber(code) || code->valueint != 100000)) {
        ESP_LOGE(TAG, "设备注册被拒绝，业务状态码=%d", code->valueint);
        cJSON_Delete(root);
        return false;
    }
    cJSON* data = cJSON_GetObjectItem(root, "data");
    cJSON* payload = cJSON_IsObject(data) ? data : root;
    cJSON* token = cJSON_GetObjectItem(payload, "token");
    cJSON* expires = cJSON_GetObjectItem(payload, "expires");
    if (!cJSON_IsString(token) || token->valuestring == nullptr || token->valuestring[0] == '\0' ||
        std::strlen(token->valuestring) > 2048 || !cJSON_IsNumber(expires) ||
        !std::isfinite(expires->valuedouble) || expires->valueint <= 0) {
        ESP_LOGE(TAG, "认证响应缺少有效的令牌或有效期");
        cJSON_Delete(root);
        return false;
    }

    const time_t token_expires_at = time(nullptr) + static_cast<time_t>(expires->valueint);
    if (token_expires_at > INT32_MAX || token_expires_at <= time(nullptr)) {
        cJSON_Delete(root);
        return false;
    }
    if (stop_requested_) {
        cJSON_Delete(root);
        return false;
    }
    Settings writable("auth", true);
    writable.SetString("token", token->valuestring);
    writable.SetInt("expires", static_cast<int32_t>(token_expires_at));
    writable.SetString("auth_url", url);
    ESP_LOGI(TAG, "设备注册成功，令牌将在 %d 秒后过期", expires->valueint);
    cJSON_Delete(root);
    return true;
}

bool MqttControl::ConnectBroker() {
    Settings settings("mqtt_ctrl", false);
    std::string host;
    int port = 1883;
    if (!ParseEndpoint(settings.GetString("endpoint"), &host, &port)) {
        ESP_LOGE(TAG, "缺少有效的 MQTT 控制服务器地址");
        return false;
    }

    const std::string device_id = DeviceId();
    std::string client_id = settings.GetString("client_id");
    std::string username = settings.GetString("username");
    if (client_id.empty()) {
        client_id = device_id;
    }
    if (username.empty()) {
        username = device_id;
    }
    const std::string password = Settings("auth", false).GetString("token");
    if (device_id.empty() || password.empty()) {
        ESP_LOGE(TAG, "MQTT 认证凭据不完整");
        return false;
    }

    if (Board::GetInstance().GetBoardType() == "ml307") {
        const std::string* values[] = {&client_id, &username, &password};
        for (const auto* value : values) {
            if (value->size() > 2048 || value->find_first_of("\"\\\r\n") != std::string::npos) {
                ESP_LOGE(TAG, "模组 MQTT 认证凭据无效");
                return false;
            }
        }
    }

    auto network = Board::GetInstance().GetNetwork();
    if (network == nullptr) {
        ESP_LOGE(TAG, "网络尚未就绪，无法连接 MQTT");
        return false;
    }
    mqtt_ = std::make_unique<MqttControlTransport>(*network, Board::GetInstance().GetBoardType());
    if (mqtt_ == nullptr) {
        ESP_LOGE(TAG, "创建 MQTT 客户端失败");
        return false;
    }

    int keepalive = settings.GetInt("keepalive", 120);
    // ML307 的 AT+MQTTCFG keepalive 取值是 60–65535，OTA 下发的 30 会被模组拒绝。
    if (keepalive < 60) {
        keepalive = 60;
    }
    mqtt_->SetKeepAlive(std::min(keepalive, 65535));
    const std::string will = BuildStatus(device_id, false, "connection_lost", true);
    if (will.empty() || !mqtt_->SetWill(BuildTopic("status"), will)) {
        ESP_LOGE(TAG, "MQTT 传输无法配置离线遗嘱");
        mqtt_.reset();
        return false;
    }
    const uint32_t generation = client_generation_;
    mqtt_->OnConnected([this, generation]() {
        if (stop_requested_ || stopped_ || generation != client_generation_) {
            return;
        }
        connected_ = true;
        setup_pending_ = true;
        const uint32_t connection = ++connection_generation_;
        if (retry_timer_ != nullptr) {
            esp_timer_stop(retry_timer_);
        }
        ESP_LOGI(TAG, "MQTT 控制通道已连接，设备=%s", DeviceId().c_str());
        ScheduleConnectionSetup(generation, connection);
    });
    mqtt_->OnMessage([this, generation](const std::string& topic, const std::string& payload) {
        if (stop_requested_ || stopped_ || generation != client_generation_ ||
            topic != BuildTopic("cmd")) {
            return;
        }
        // 命令处理和回执发送放到模组 URC 回调之外执行，避免阻塞串口解析。
        if (payload.size() > 4096 || pending_commands_.fetch_add(1) >= 8) {
            if (payload.size() <= 4096)
                --pending_commands_;
            return;
        }
        const uint32_t connection = connection_generation_;
        Application::GetInstance().Schedule([this, generation, connection, payload]() {
            struct PendingGuard {
                std::atomic<unsigned>& count;
                ~PendingGuard() { --count; }
            } guard{pending_commands_};
            if (!stop_requested_ && !stopped_ && connected_ && generation == client_generation_ &&
                connection == connection_generation_) {
                HandleCommand(payload);
            }
        });
    });
    mqtt_->OnDisconnected([this, generation]() {
        if (stop_requested_ || stopped_ || generation != client_generation_) {
            return;
        }
        connected_ = false;
        ++connection_generation_;
        ESP_LOGW(TAG, "MQTT 控制通道已断开");
        ScheduleRetry();
    });
    mqtt_->OnError([this, generation](const std::string& error) {
        if (stop_requested_ || stopped_ || generation != client_generation_) {
            return;
        }
        connected_ = false;
        ++connection_generation_;
        ESP_LOGE(TAG, "MQTT 控制通道异常：%s", error.c_str());
        ScheduleRetry();
    });

    ESP_LOGI(TAG, "正在连接 MQTT %s:%d，客户端=%s", host.c_str(), port, client_id.c_str());
    if (auto connected = mqtt_->Connect(host, port, client_id, username, password); !connected) {
        ESP_LOGE(TAG, "MQTT 连接失败：%s", connected.error().ToString().c_str());
        if (connected.error().code == NetworkErrc::AuthRejected)
            Settings("auth", true).EraseAll();
        ++client_generation_;
        ++connection_generation_;
        mqtt_.reset();
        connected_ = false;
        return false;
    }
    return true;
}

void MqttControl::ScheduleConnectionSetup(uint32_t generation, uint32_t connection) {
    // 等待模组处理完连接 URC，再发送后续 AT 命令。
    if (!Submit([this, generation, connection]() {
            vTaskDelay(pdMS_TO_TICKS(500));
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (stop_requested_ || stopped_ || !connected_ || mqtt_ == nullptr ||
                    !setup_pending_ || generation != client_generation_ ||
                    connection != connection_generation_) {
                    return;
                }
                const std::string status = BuildStatus(DeviceId(), true, "connected");
                if (!mqtt_->Subscribe(BuildTopic("cmd"), 1) || status.empty() ||
                    !mqtt_->PublishRetained(BuildTopic("status"), status, kStatusAckTimeoutMs)) {
                    ESP_LOGW(TAG, "MQTT 订阅或上线状态发布失败，将重试");
                    ScheduleRetry();
                    return;
                }
                setup_pending_ = false;
                ESP_LOGI(TAG, "MQTT 服务器已确认上线状态：%s", BuildTopic("status").c_str());
            }
            PublishDeviceInfo();
        })) {
        ScheduleRetry();
    }
}

bool MqttControl::PublishJson(const char* suffix, const cJSON* json, bool stop_after) {
    if (!json)
        return false;
    char* encoded = cJSON_PrintUnformatted(json);
    if (!encoded)
        return false;
    std::string payload(encoded);
    cJSON_free(encoded);
    const auto generation = client_generation_.load();
    const auto connection = connection_generation_.load();
    return Submit([this, suffix = std::string(suffix), payload = std::move(payload), generation,
                   connection, stop_after]() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_requested_ || stopped_ || !connected_ || !mqtt_ ||
            generation != client_generation_ || connection != connection_generation_)
            return;
        const bool published = mqtt_->Publish(BuildTopic(suffix.c_str()), payload, 1);
        if (suffix == "telemetry")
            telemetry_pending_ = !published;
        if (!published) {
            ESP_LOGW(TAG, "发布 %s 失败", suffix.c_str());
            if (telemetry_pending_)
                ScheduleRetry();
        }
        if (stop_after) {
            stop_requested_ = true;
            ++client_generation_;
            StopLocked("unbind");
        }
    });
}

bool MqttControl::PublishDeviceInfo() {
    cJSON* info = BuildDeviceInfo();
    if (info == nullptr) {
        ESP_LOGE(TAG, "构建设备信息失败");
        telemetry_pending_ = true;
        ScheduleRetry();
        return false;
    }
    const bool published = PublishJson("telemetry", info);
    cJSON_Delete(info);
    if (published) {
        BatteryInfo battery;
        if (Board::GetInstance().GetBatteryInfo(battery)) {
            last_battery_level_ = battery.level;
            last_battery_state_ = static_cast<int>(battery.state);
            last_battery_report_us_ = esp_timer_get_time();
        }
        if (battery_timer_ != nullptr && !esp_timer_is_active(battery_timer_)) {
            esp_timer_start_periodic(battery_timer_, kBatteryReportIntervalUs);
        }
        ESP_LOGI(TAG, "设备信息已加入发送队列：%s", BuildTopic("telemetry").c_str());
    } else {
        telemetry_pending_ = true;
        ScheduleRetry();
    }
    return published;
}

void MqttControl::PublishBatteryIfChanged() {
    if (!IsConnected()) {
        return;
    }
    BatteryInfo info;
    if (!Board::GetInstance().GetBatteryInfo(info)) {
        return;
    }
    const int64_t now = esp_timer_get_time();
    const int last_level = last_battery_level_.load();
    const bool state_changed = static_cast<int>(info.state) != last_battery_state_.load();
    const bool level_changed =
        last_level < 0 || std::abs(info.level - last_level) >= kBatteryLevelDelta;
    const bool due = now - last_battery_report_us_.load() >= kBatteryReportIntervalUs;
    // 状态切换立即上报；单纯电量变化必须同时满足 2% 和 60 秒，避免频繁唤醒 4G。
    if (!state_changed && !(level_changed && due)) {
        return;
    }
    PublishDeviceInfo();
}

void MqttControl::HandleCommand(const std::string& payload) {
    const char* parse_end = nullptr;
    cJSON* command =
        cJSON_ParseWithLengthOpts(payload.c_str(), payload.size() + 1, &parse_end, true);
    if (!cJSON_IsObject(command) || parse_end != payload.c_str() + payload.size()) {
        ESP_LOGW(TAG, "MQTT 命令的 JSON 格式无效");
        cJSON_Delete(command);
        return;
    }
    const cJSON* msg_id = cJSON_GetObjectItemCaseSensitive(command, "msgId");
    const cJSON* method = cJSON_GetObjectItemCaseSensitive(command, "method");
    if (!cJSON_IsString(msg_id) || msg_id->valuestring == nullptr ||
        msg_id->valuestring[0] == '\0') {
        ESP_LOGW(TAG, "MQTT 命令缺少 msgId");
        cJSON_Delete(command);
        return;
    }

    cJSON* ack = cJSON_CreateObject();
    if (ack == nullptr) {
        cJSON_Delete(command);
        return;
    }
    bool complete = cJSON_AddStringToObject(ack, "msgId", msg_id->valuestring) != nullptr;

    const char* reason = nullptr;
    bool unbind_requested = false;
    if (!cJSON_IsString(method) || method->valuestring == nullptr) {
        reason = "missing_method";
    } else {
        complete =
            cJSON_AddStringToObject(ack, "method", method->valuestring) != nullptr && complete;
        if (std::strcmp(method->valuestring, "set_volume") == 0 ||
            std::strcmp(method->valuestring, "set_brightness") == 0) {
            const bool set_volume = std::strcmp(method->valuestring, "set_volume") == 0;
            const cJSON* params = cJSON_GetObjectItemCaseSensitive(command, "params");
            const cJSON* value = cJSON_GetObjectItemCaseSensitive(params, "value");
            auto& board = Board::GetInstance();
            auto* codec = set_volume ? board.GetAudioCodec() : nullptr;
            auto* backlight = set_volume ? nullptr : board.GetBacklight();
            if (!cJSON_IsObject(params) || !cJSON_IsNumber(value) ||
                !std::isfinite(value->valuedouble)) {
                reason = "invalid_params";
            } else if (set_volume ? codec == nullptr : backlight == nullptr) {
                reason = set_volume ? "audio_unavailable" : "backlight_unavailable";
            } else {
                // 与参考工程一致：先舍去小数，再限制到 0–100。
                const int percentage = std::clamp(value->valueint, 0, 100);
                cJSON* result = cJSON_CreateObject();
                if (result == nullptr ||
                    cJSON_AddNumberToObject(result, set_volume ? "volume" : "brightness",
                                            percentage) == nullptr ||
                    !cJSON_AddItemToObject(ack, "result", result)) {
                    cJSON_Delete(result);
                    reason = "result_build_failed";
                } else if (complete) {
                    // 复用板级已有的静音和设置保存逻辑。
                    if (set_volume) {
                        codec->SetOutputVolume(percentage);
                    } else {
                        backlight->SetBrightness(static_cast<uint8_t>(percentage), true);
                    }
                }
            }
        } else if (std::strcmp(method->valuestring, "set_screen_timeout") == 0) {
            // 空闲熄屏超时：minutes = 0 表示永不息屏，1–1440 表示分钟数。
            const cJSON* params = cJSON_GetObjectItemCaseSensitive(command, "params");
            const cJSON* minutes = cJSON_GetObjectItemCaseSensitive(params, "minutes");
            const bool integer_minutes =
                cJSON_IsNumber(minutes) && std::isfinite(minutes->valuedouble) &&
                minutes->valuedouble == static_cast<double>(minutes->valueint);
            if (!cJSON_IsObject(params) || !integer_minutes) {
                reason = "invalid_params";
            } else if (minutes->valueint < 0 || minutes->valueint > 1440) {
                reason = "invalid_params";
            } else if (!Board::GetInstance().SetScreenTimeoutMinutes(minutes->valueint)) {
                reason = "screen_timeout_unsupported";
            } else {
                cJSON* result = cJSON_CreateObject();
                if (result == nullptr ||
                    cJSON_AddNumberToObject(result, "screen_timeout_minutes", minutes->valueint) ==
                        nullptr ||
                    !cJSON_AddItemToObject(ack, "result", result)) {
                    cJSON_Delete(result);
                    reason = "result_build_failed";
                }
            }
        } else if (std::strcmp(method->valuestring, "unbind") == 0) {
            ESP_LOGI(TAG, "收到远程解绑命令");
            unbind_requested = true;
            if (!Board::GetInstance().OnRemoteUnbind()) {
                reason = "unbind_failed";
            }
        } else if (std::strcmp(method->valuestring, "device_info") != 0) {
            reason = "unsupported_command";
        } else if (cJSON* info = BuildDeviceInfo(); info != nullptr) {
            if (!cJSON_AddItemToObject(ack, "result", info)) {
                cJSON_Delete(info);
                complete = false;
            }
        } else {
            reason = "device_info_build_failed";
        }
    }
    complete = cJSON_AddStringToObject(ack, "status", reason == nullptr ? "success" : "failed") !=
                   nullptr &&
               complete;
    if (reason != nullptr) {
        complete = cJSON_AddStringToObject(ack, "reason", reason) != nullptr && complete;
    }
    if (complete) {
        if (!PublishJson("ack", ack, unbind_requested) && unbind_requested)
            Stop("unbind");
    } else {
        ESP_LOGE(TAG, "构建 MQTT 命令回执失败");
        if (unbind_requested)
            Stop("unbind");
    }
    // 保持控制传输连接，直到 ACK 已加入发送队列。Stop() 会发布已确认的保留离线状态，
    // 在断开连接前也可作为此前 QoS 1 ACK 的顺序屏障。
    cJSON_Delete(ack);
    cJSON_Delete(command);
}

void MqttControl::Start() {
    stop_requested_ = false;
    const auto request = ++request_generation_;
    xEventGroupClearBits(stopped_event_, BIT0);
    if (!Submit([this, request]() {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_requested_ || request != request_generation_)
                return;
            stopped_ = false;
            offline_pending_ = false;
            StartLocked();
        })) {
        stop_requested_ = true;
        xEventGroupSetBits(stopped_event_, BIT0);
    }
}

void MqttControl::StartLocked() {
    if (stop_requested_)
        return;
    if (mqtt_ != nullptr && connected_)
        return;
    ++client_generation_;
    ++connection_generation_;
    if (mqtt_) {
        mqtt_.reset();
        connected_ = false;
    }
    if (!RegisterDevice() || stop_requested_ || !ConnectBroker())
        ScheduleRetry();
}

void MqttControl::Stop(const std::string& reason) {
    stop_requested_ = true;
    ++request_generation_;
    ++client_generation_;
    esp_timer_stop(retry_timer_);
    if (battery_timer_ != nullptr) {
        esp_timer_stop(battery_timer_);
    }
    {
        std::lock_guard<std::mutex> lock(jobs_mutex_);
        if (!worker_)
            return;
    }
    xEventGroupClearBits(stopped_event_, BIT0);
    Submit(
        [this, reason]() {
            std::lock_guard<std::mutex> lock(mutex_);
            StopLocked(reason);
        },
        true);
}

void MqttControl::StopLocked(const std::string& reason) {
    stopped_ = true;
    ++connection_generation_;
    esp_timer_stop(retry_timer_);
    if (battery_timer_ != nullptr) {
        esp_timer_stop(battery_timer_);
    }
    setup_pending_ = false;
    const bool was_connected = connected_.exchange(false) || offline_pending_;
    offline_pending_ = false;
    if (mqtt_) {
        const auto offline = BuildStatus(DeviceId(), false, reason);
        if (was_connected && !offline.empty() &&
            mqtt_->PublishRetained(BuildTopic("status"), offline, kStatusAckTimeoutMs)) {
            mqtt_->Disconnect();
            mqtt_.reset();
        } else {
            // 正常断开会抑制遗嘱发布；保持连接，直到离线状态获得确认或网络断开、设备断电。
            offline_pending_ = true;
            offline_reason_ = reason;
            ScheduleRetry();
            ESP_LOGW(TAG, "离线状态尚未确认，保留遗嘱并重试");
        }
    }
    xEventGroupSetBits(stopped_event_, BIT0);
}

bool MqttControl::WaitStopped(uint32_t timeout_ms) {
    return (xEventGroupWaitBits(stopped_event_, BIT0, pdFALSE, pdFALSE, pdMS_TO_TICKS(timeout_ms)) &
            BIT0) != 0;
}

bool MqttControl::IsConnected() const { return !stop_requested_ && !stopped_ && connected_; }
