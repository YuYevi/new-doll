#pragma once

// 上下线状态由应用控制通道实现，托管 MQTT 组件和 ESP-IDF 源码保持原样。
#include <esp_crt_bundle.h>
#include <at_modem.h>
#include <mqtt_client.h>
#include <network_interface.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <list>
#include <mutex>
#include <set>
#include <vector>

class MqttControlTransport : public Mqtt {
public:
    explicit MqttControlTransport(NetworkInterface& network, const std::string& board_type) {
        events_ = xEventGroupCreate();
        if (events_ == nullptr)
            return;
        if (board_type == "ml307") {
            // Ml307Board::GetNetwork() 返回其 AtModem，经 DualNetworkBoard 选择时也相同。
            uart_ = static_cast<AtModem&>(network).GetAtUart();
            cellular_ = network.CreateMqtt(kModemId);
            urc_ = uart_->RegisterUrcCallback(
                [this](const std::string& command, const std::vector<AtArgumentValue>& args) {
                    if (command == "MQTTPUB" && args.size() >= 3 && args[0].int_value == kModemId) {
                        published_id_ = args[1].int_value;
                    } else if (command == "MQTTURC" && args.size() >= 3 &&
                               args[1].int_value == kModemId) {
                        if (args[0].string_value == "puback")
                            ConfirmPublish(args[2].int_value);
                        if (args[0].string_value == "conn" && args[2].int_value != 0) {
                            xEventGroupSetBits(events_, kDisconnected);
                        }
                    }
                });
        }
    }

    ~MqttControlTransport() override {
        if (uart_)
            uart_->UnregisterUrcCallback(urc_);
        // 蜂窝客户端析构仅注销回调；离线状态未获确认时，不能主动发送正常断开指令。
        cellular_.reset();
        Disconnect();
        if (events_)
            vEventGroupDelete(events_);
    }

    bool SetWill(const std::string& topic, const std::string& payload) {
        if (topic.empty() || topic.size() > 256 || payload.size() > 256 ||
            topic.find_first_of("\"\\\r\n") != std::string::npos)
            return false;
        will_topic_ = topic;
        will_payload_ = payload;
        return true;
    }

    NetworkResult<> Connect(std::string host, int port, std::string client_id, std::string username,
                            std::string password) override {
        if (events_ == nullptr || will_topic_.empty())
            return Fail(NetworkError::NotInitialized());
        if (uart_) {
            if (!cellular_)
                return Fail(NetworkError::NotInitialized());
            // MCU 重启后，模组仍可能保留之前的连接。
            xEventGroupClearBits(events_, kDisconnected);
            if (cellular_->IsConnected()) {
                cellular_->Disconnect();
                if (!(xEventGroupWaitBits(events_, kDisconnected, pdTRUE, pdFALSE,
                                          pdMS_TO_TICKS(10000)) &
                      kDisconnected))
                    return Fail(NetworkError::Timeout());
            }
            if (!uart_->SendCommand("AT+MQTTCFG=\"reconn\",2,0") ||
                !uart_->SendCommand("AT+MQTTCFG=\"encoding\",2,1,1"))
                return Fail(NetworkError::AtCommandFailed());
            bool configured = uart_->SendCommand("AT+MQTTCFG=\"willoption\",2,1,1,1") &&
                              uart_->SendCommand("AT+MQTTCFG=\"willpayload\",2,\"" + will_topic_ +
                                                 "\",\"" + uart_->EncodeHex(will_payload_) + "\"");
            bool restored = uart_->SendCommand("AT+MQTTCFG=\"encoding\",2,0,1").has_value();
            if (!configured || !restored)
                return Fail(NetworkError::AtCommandFailed());
            if (port != 8883 && !uart_->SendCommand("AT+MQTTCFG=\"ssl\",2,0"))
                return Fail(NetworkError::AtCommandFailed());
            cellular_->SetKeepAlive(keep_alive_seconds_);
            return cellular_->Connect(host, port, client_id, username, password);
        }

        esp_mqtt_client_config_t config = {};
        config.task.stack_size = 4096;
        config.broker.address.hostname = host.c_str();
        config.broker.address.port = port;
        config.broker.address.transport =
            port == 8883 ? MQTT_TRANSPORT_OVER_SSL : MQTT_TRANSPORT_OVER_TCP;
        if (port == 8883)
            config.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
        config.credentials.client_id = client_id.c_str();
        config.credentials.username = username.c_str();
        config.credentials.authentication.password = password.c_str();
        config.session.keepalive = keep_alive_seconds_;
        config.session.last_will.topic = will_topic_.c_str();
        config.session.last_will.msg = will_payload_.c_str();
        config.session.last_will.msg_len = will_payload_.size();
        config.session.last_will.qos = 1;
        config.session.last_will.retain = true;
        config.network.disable_auto_reconnect = true;
        client_ = esp_mqtt_client_init(&config);
        if (client_ == nullptr)
            return Fail(NetworkError::NotInitialized());
        if (esp_mqtt_client_register_event(
                client_, MQTT_EVENT_ANY,
                [](void* arg, esp_event_base_t, int32_t id, void* data) {
                    static_cast<MqttControlTransport*>(arg)->OnEvent(
                        id, static_cast<esp_mqtt_event_t*>(data));
                },
                this) != ESP_OK ||
            esp_mqtt_client_start(client_) != ESP_OK)
            return Fail(NetworkError::ConnectFailed());
        const auto bits = xEventGroupWaitBits(events_, kConnected | kDisconnected, pdTRUE, pdFALSE,
                                              pdMS_TO_TICKS(10000));
        if ((bits & kConnected) && connected_)
            return {};
        return Fail(auth_rejected_ ? NetworkError::AuthRejected(last_native_error_)
                                   : NetworkError::ConnectFailed(last_native_error_));
    }

    void Disconnect() override {
        if (cellular_)
            cellular_->Disconnect();
        if (client_) {
            esp_mqtt_client_stop(client_);
            esp_mqtt_client_destroy(client_);
            client_ = nullptr;
        }
        connected_ = false;
    }

    bool Publish(std::string topic, std::string payload, int qos = 0) override {
        if (cellular_)
            return cellular_->Publish(topic, payload, qos);
        return connected_ && esp_mqtt_client_publish(client_, topic.c_str(), payload.data(),
                                                     payload.size(), qos, 0) >= 0;
    }

    // 调用时需持有控制通道互斥锁；先启用确认记录，防止 PUBACK 早于发布调用返回消息编号。
    bool PublishRetained(const std::string& topic, const std::string& payload, int timeout_ms) {
        BeginPublishConfirmation();
        int id = -1;
        if (uart_) {
            published_id_ = -1;
            const std::string command =
                "AT+MQTTPUB=2,\"" + topic + "\",1,1,0," + std::to_string(payload.size());
            if (uart_->SendCommandWithData(command, 1000, true, payload.data(), payload.size()))
                id = published_id_;
        } else if (connected_) {
            id = esp_mqtt_client_publish(client_, topic.c_str(), payload.data(), payload.size(), 1,
                                         1);
        }
        return WaitPublishConfirmation(id, timeout_ms);
    }

    bool Subscribe(std::string topic, int qos = 0) override {
        return cellular_ ? cellular_->Subscribe(topic, qos)
                         : connected_ &&
                               esp_mqtt_client_subscribe_single(client_, topic.c_str(), qos) > 0;
    }
    bool Unsubscribe(std::string topic) override {
        return cellular_ ? cellular_->Unsubscribe(topic)
                         : connected_ && esp_mqtt_client_unsubscribe(client_, topic.c_str()) > 0;
    }
    bool IsConnected() override { return cellular_ ? cellular_->IsConnected() : connected_.load(); }

    void OnConnected(std::function<void()> cb) override {
        if (cellular_)
            cellular_->OnConnected(std::move(cb));
        else
            Mqtt::OnConnected(std::move(cb));
    }
    void OnDisconnected(std::function<void()> cb) override {
        if (cellular_)
            cellular_->OnDisconnected(std::move(cb));
        else
            Mqtt::OnDisconnected(std::move(cb));
    }
    void OnMessage(std::function<void(const std::string&, const std::string&)> cb) override {
        if (cellular_)
            cellular_->OnMessage(std::move(cb));
        else
            Mqtt::OnMessage(std::move(cb));
    }
    void OnError(std::function<void(const std::string&)> cb) override {
        if (cellular_)
            cellular_->OnError(std::move(cb));
        else
            Mqtt::OnError(std::move(cb));
    }

protected:
    void BeginPublishConfirmation() {
        std::lock_guard<std::mutex> lock(ack_mutex_);
        confirmed_ids_.clear();
        confirming_ = true;
    }
    void ConfirmPublish(int id) {
        std::lock_guard<std::mutex> lock(ack_mutex_);
        if (confirming_ && id > 0 && confirmed_ids_.size() < 16) {
            confirmed_ids_.insert(id);
            ack_cv_.notify_all();
        }
    }
    bool WaitPublishConfirmation(int id, int timeout_ms) {
        std::unique_lock<std::mutex> lock(ack_mutex_);
        bool confirmed =
            id > 0 && ack_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                       [&]() { return confirmed_ids_.count(id) != 0; });
        confirming_ = false;
        confirmed_ids_.clear();
        return confirmed;
    }

private:
    static constexpr int kModemId = 2;
    static constexpr EventBits_t kConnected = BIT0;
    static constexpr EventBits_t kDisconnected = BIT1;
    std::unique_ptr<Mqtt> cellular_;
    std::shared_ptr<AtUart> uart_;
    std::list<UrcCallback>::iterator urc_;
    esp_mqtt_client_handle_t client_ = nullptr;
    EventGroupHandle_t events_ = nullptr;
    std::atomic<bool> connected_{false};
    std::atomic<int> published_id_{-1};
    std::atomic<int> last_native_error_{0};
    std::atomic_bool auth_rejected_{false};
    std::string will_topic_, will_payload_, message_topic_, message_payload_;
    std::mutex ack_mutex_;
    std::condition_variable ack_cv_;
    std::set<int> confirmed_ids_;
    bool confirming_ = false;

    void OnEvent(int32_t id, esp_mqtt_event_t* event) {
        switch (id) {
            case MQTT_EVENT_CONNECTED:
                connected_ = true;
                if (on_connected_callback_)
                    on_connected_callback_();
                xEventGroupSetBits(events_, kConnected);
                break;
            case MQTT_EVENT_DISCONNECTED:
                connected_ = false;
                if (on_disconnected_callback_)
                    on_disconnected_callback_();
                xEventGroupSetBits(events_, kDisconnected);
                break;
            case MQTT_EVENT_PUBLISHED:
                ConfirmPublish(event->msg_id);
                break;
            case MQTT_EVENT_DATA:
                if (event->total_data_len < 0 || event->total_data_len > 4096 ||
                    event->data_len < 0 || event->current_data_offset < 0 ||
                    event->data_len > event->total_data_len - event->current_data_offset ||
                    event->topic_len < 0 || event->topic_len > 256) {
                    message_topic_.clear();
                    message_payload_.clear();
                    break;
                }
                if (event->current_data_offset == 0) {
                    message_topic_ =
                        event->topic_len > 0 ? std::string(event->topic, event->topic_len) : "";
                    message_payload_.clear();
                }
                if (static_cast<size_t>(event->current_data_offset) != message_payload_.size()) {
                    message_payload_.clear();
                    break;
                }
                if (event->data_len > 0)
                    message_payload_.append(event->data, event->data_len);
                if (message_payload_.size() == static_cast<size_t>(event->total_data_len)) {
                    if (on_message_callback_)
                        on_message_callback_(message_topic_, message_payload_);
                    message_payload_.clear();
                }
                break;
            case MQTT_EVENT_ERROR:
                connected_ = false;
                auth_rejected_ =
                    event->error_handle &&
                    event->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED &&
                    (event->error_handle->connect_return_code ==
                         MQTT_CONNECTION_REFUSE_BAD_USERNAME ||
                     event->error_handle->connect_return_code ==
                         MQTT_CONNECTION_REFUSE_NOT_AUTHORIZED);
                last_native_error_ =
                    event->error_handle ? event->error_handle->esp_tls_last_esp_err : -1;
                if (on_error_callback_)
                    on_error_callback_("MQTT 连接异常");
                xEventGroupSetBits(events_, kDisconnected);
                break;
            default:
                break;
        }
    }
};
