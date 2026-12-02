#ifndef ML307_BOARD_H
#define ML307_BOARD_H

#include <at_modem.h>
#include <atomic>
#include <memory>
#include <mutex>
#include "board.h"

class Ml307Board : public Board {
protected:
    std::unique_ptr<AtModem> modem_;
    std::atomic_bool network_stop_requested_{false};
    std::atomic_bool network_started_{false};
    bool RetryDelay(int milliseconds);
    std::mutex identity_mutex_;
    std::string imei_, iccid_;
    gpio_num_t tx_pin_;
    gpio_num_t rx_pin_;
    gpio_num_t dtr_pin_;
    NetworkEventCallback network_event_callback_;

    virtual std::string GetBoardJson() override;

    // Internal helper to trigger network event callback
    void OnNetworkEvent(NetworkEvent event, const std::string& data = "");
    
    // Network initialization task (runs in FreeRTOS task)
    static void NetworkTaskEntry(void* arg);
    void NetworkTask();

public:
    Ml307Board(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin = GPIO_NUM_NC);
    virtual std::string GetBoardType() override;
    virtual void StartNetwork() override;
    void RequestNetworkStop() { network_stop_requested_ = true; }
    virtual void SetNetworkEventCallback(NetworkEventCallback callback) override;
    virtual NetworkInterface* GetNetwork() override;
    std::string GetImei() override;
    std::string GetIccid() override;
    virtual const char* GetNetworkStateIcon() override;
    virtual void SetPowerSaveLevel(PowerSaveLevel level) override;
    virtual AudioCodec* GetAudioCodec() override { return nullptr; }
    virtual std::string GetDeviceStatusJson() override;
};

#endif // ML307_BOARD_H
