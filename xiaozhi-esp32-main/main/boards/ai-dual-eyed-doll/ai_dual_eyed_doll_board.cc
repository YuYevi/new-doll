#include <esp_attr.h>
#include <esp_rtc_time.h>
#include <esp_sleep.h>
#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/box_audio_codec.h"
#include "codecs/es8311_audio_codec.h"
#include "common/board_power.h"
#include "common/board_sounds.h"
#include "common/power_manager.h"
#include "common/dual_eye_display.h"
#include "common/lsm6ds3tr_c.h"
#include "config.h"
#include "dual_network_board.h"
#include "led/gpio_led.h"
#include "mcp_server.h"
#include "mqtt_control.h"
#include "power_save_timer.h"
#include "system_reset.h"

#include <atomic>
#include <memory>

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <driver/i2c_master.h>
#include <wifi_station.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_io_expander_tca9554.h>
#include <esp_timer.h>

#define TAG "AiDualEyedDoll"

#define AUDIO_INPUT_REFERENCE true

// RTC 内存仅用于区分自动休眠与手动关机；冷启动和软件复位不会跳过开机检查。
static RTC_DATA_ATTR bool s_standby_sleep = false;
static RTC_DATA_ATTR bool s_low_battery_shutdown = false;
static RTC_DATA_ATTR uint64_t s_sleep_started_us = 0;
static RTC_DATA_ATTR uint64_t s_standby_wake_mask = 0;

// BOE 0.9 英寸 ST7735S 电源、帧率、VCOM 和伽马设置。
struct PanelInitCmd {
    uint8_t cmd;
    const uint8_t* data;
    size_t data_bytes;
};

static const PanelInitCmd kBoePanelInit[] = {
    {0xB1, (const uint8_t[]){0x02, 0x35, 0x36}, 3},
    {0xB2, (const uint8_t[]){0x02, 0x35, 0x36}, 3},
    {0xB3, (const uint8_t[]){0x02, 0x35, 0x36, 0x02, 0x35, 0x36}, 6},
    {0xB4, (const uint8_t[]){0x00}, 1},
    {0xC0, (const uint8_t[]){0xA2, 0x02, 0x84}, 3},
    {0xC1, (const uint8_t[]){0xC5}, 1},
    {0xC2, (const uint8_t[]){0x0D, 0x00}, 2},
    {0xC3, (const uint8_t[]){0x8A, 0x2A}, 2},
    {0xC4, (const uint8_t[]){0x8D, 0xEE}, 2},
    {0xC5, (const uint8_t[]){0x02}, 1},
    {0xE0,
     (const uint8_t[]){0x12, 0x1C, 0x10, 0x18, 0x33, 0x2C, 0x25, 0x28, 0x28, 0x27, 0x2F, 0x3C, 0x00,
                       0x03, 0x03, 0x10},
     16},
    {0xE1,
     (const uint8_t[]){0x12, 0x1C, 0x10, 0x18, 0x2D, 0x28, 0x23, 0x28, 0x28, 0x26, 0x2F, 0x3B, 0x00,
                       0x03, 0x03, 0x10},
     16},
};

class AiDualEyedDollBoard : public DualNetworkBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    esp_io_expander_handle_t io_expander_ = nullptr;
    std::unique_ptr<Button> boot_button_;
    std::atomic_bool shutting_down_{false};
    std::atomic<uint32_t> sleep_request_generation_{0};
    std::atomic<int64_t> last_user_activity_us_{0};
    bool standby_sleep_ = false;
    bool standby_wakeup_ = false;
    bool wake_report_pending_ = false;
    struct WakeReport {
        int reset_reason = 0;
        bool was_standby = false;
        uint32_t causes = 0;
        uint64_t gpio_mask = 0;
        uint64_t armed_mask = 0;
        uint64_t sleep_duration_us = 0;
    } wake_report_;
    bool power_button_released_ = false;
    bool power_press_accepted_ = false;
    DualEyeDisplay* display_ = nullptr;
    i2c_master_bus_handle_t codec_i2c_bus_;
    std::unique_ptr<BatteryMonitor> battery_;
    bool charge_standby_ = false;
    BatteryState last_battery_state_ = BatteryState::kUnknown;
    bool low_battery_notified_ = false;
    std::unique_ptr<Lsm6ds3trC> imu_;
    std::unique_ptr<PowerSaveTimer> power_save_timer_;
    esp_timer_handle_t battery_timer_ = nullptr;
    esp_timer_handle_t touch_timer_ = nullptr;
    int64_t touch_ready_after_ = 0;
    struct TouchState {
        int raw_level = 0;
        int stable_level = 0;
        int64_t raw_changed_us = 0;
        int64_t last_event_us = 0;
    };
    TouchState touch_state_[2] = {};

    static void BatteryTimerCallback(void* arg) {
        auto* self = static_cast<AiDualEyedDollBoard*>(arg);
        // USB 原生串口重连会漏掉最早的启动日志，第一次周期回调再补报。
        if (self->wake_report_pending_) {
            self->wake_report_pending_ = false;
            self->LogWakeupReport();
        }
        self->PollBattery();
    }

    void LogWakeupReport() {
        ESP_LOGI(TAG,
                 "休眠诊断：reset=%d, standby=%d, causes=0x%lx, GPIO mask=0x%llx, "
                 "armed=0x%llx, sleep_ms=%llu",
                 wake_report_.reset_reason, wake_report_.was_standby,
                 static_cast<unsigned long>(wake_report_.causes),
                 static_cast<unsigned long long>(wake_report_.gpio_mask),
                 static_cast<unsigned long long>(wake_report_.armed_mask),
                 static_cast<unsigned long long>(wake_report_.sleep_duration_us / 1000));
        if (wake_report_.reset_reason == ESP_RST_DEEPSLEEP) {
            ESP_LOGI(TAG, "唤醒来源：KEY=%d TOUCH1=%d TOUCH2=%d IMU=%d",
                     (wake_report_.causes & (1UL << ESP_SLEEP_WAKEUP_EXT0)) != 0,
                     (wake_report_.gpio_mask & (1ULL << TOUCH_1_GPIO)) != 0,
                     (wake_report_.gpio_mask & (1ULL << TOUCH_2_GPIO)) != 0,
                     (wake_report_.gpio_mask & (1ULL << IMU_INT1_GPIO)) != 0);
        }
    }

    // 每秒轮询电池与 USB；电量的平滑、分级和关机确认都由 battery_model 按时间处理。
    void PollBattery() {
        if (!battery_ || shutting_down_) {
            return;
        }
        battery_->Update();
        BatteryInfo info;
        if (!GetBatteryInfo(info)) {
            return;
        }
        HandleBatteryState(info);
    }

    void HandleBatteryState(const BatteryInfo& info) {
        // 拔出 USB 后退出充电待机，重新按空闲超时计时。
        if (charge_standby_ && !info.charging && !info.full && !battery_->IsUsbPresent()) {
            Application::GetInstance().Schedule([this]() {
                if (!charge_standby_) {
                    return;
                }
                ExitChargeStandby();
                if (power_save_timer_) {
                    power_save_timer_->WakeUp();
                }
            });
        }

        if (info.state == last_battery_state_) {
            return;
        }
        const BatteryState previous = last_battery_state_;
        last_battery_state_ = info.state;
        ESP_LOGI(TAG, "电量 %d%%（%d mV，%s），状态 %s -> %s", info.level, info.voltage_mv,
                 info.estimated ? "近似" : "校准", BatteryStateName(previous),
                 BatteryStateName(info.state));

        if (info.state == BatteryState::kLow || info.state == BatteryState::kCritical) {
            if (!low_battery_notified_) {
                low_battery_notified_ = true;
                if (display_) {
                    display_->NotifyLowBattery();
                }
            }
        } else {
            low_battery_notified_ = false;
        }

        if (info.state == BatteryState::kCritical) {
            EnterLowBatteryShutdown(info);
        }
    }

    void EnterLowBatteryShutdown(const BatteryInfo& info) {
        if (shutting_down_) {
            return;
        }
        ESP_LOGW(TAG, "电量 %d%%（%d mV）已到关机阈值，关闭设备等待充电", info.level,
                 info.voltage_mv);
        // RTC 标志用于下次开机时判断是否仍处于低电量，避免反复开机耗光电池。
        s_low_battery_shutdown = true;
        Application::GetInstance().Schedule([this]() {
            if (shutting_down_) {
                return;
            }
            Shutdown(false);
        });
    }

    void InitializeCodecI2c()
    {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &codec_i2c_bus_));
    }

    void InitializeI2c() {
        ESP_ERROR_CHECK(gpio_set_level(POWER_EN2_GPIO, POWER_EN2_ACTIVE_LEVEL));
        ESP_ERROR_CHECK(gpio_set_direction(POWER_EN2_GPIO, GPIO_MODE_OUTPUT));
        vTaskDelay(pdMS_TO_TICKS(20));

        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_1,
            .sda_io_num = I2C_SDA_IO,
            .scl_io_num = I2C_SCL_IO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags =
                {
                    .enable_internal_pullup = 1,
                },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeTca9554() { io_expander_ = DollPower::InitializeExpander(i2c_bus_); }

    bool QualifyPowerOn() {
        if (standby_wakeup_)
            return true;
        const bool ext0_wakeup =
            (esp_sleep_get_wakeup_causes() & (1UL << ESP_SLEEP_WAKEUP_EXT0)) != 0;
        if (esp_reset_reason() != ESP_RST_POWERON && !ext0_wakeup)
            return true;
        ESP_LOGI(TAG, "长按电源键 %d 毫秒开机", POWER_BUTTON_HOLD_MS);
        const auto start = esp_timer_get_time();
        while (esp_timer_get_time() - start < POWER_BUTTON_HOLD_MS * 1000LL) {
            if (gpio_get_level(BOOT_BUTTON_GPIO) != POWER_BUTTON_ACTIVE_LEVEL)
                return false;
            vTaskDelay(pdMS_TO_TICKS(POWER_BUTTON_POLL_MS));
        }
        return gpio_get_level(BOOT_BUTTON_GPIO) == POWER_BUTTON_ACTIVE_LEVEL;
    }

    void ConfigureWakeAndPowerOff() {
        s_standby_sleep = false;
        DollPower::HoldOffState(io_expander_);
        // 按住关机时先关闭外设，连续松开 100 毫秒后再开启高电平唤醒。
        int released_samples = 0;
        while (released_samples < 5) {
            released_samples = gpio_get_level(BOOT_BUTTON_GPIO) != POWER_BUTTON_ACTIVE_LEVEL
                                   ? released_samples + 1
                                   : 0;
            vTaskDelay(pdMS_TO_TICKS(POWER_BUTTON_POLL_MS));
        }
        ESP_ERROR_CHECK(esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL));
        ESP_ERROR_CHECK(rtc_gpio_set_direction(BOOT_BUTTON_GPIO, RTC_GPIO_MODE_INPUT_ONLY));
        ESP_ERROR_CHECK(rtc_gpio_pullup_dis(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_pulldown_en(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_init(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, POWER_BUTTON_ACTIVE_LEVEL));
        ESP_LOGI(TAG, "外设已关闭，进入深睡，GPIO8 高电平唤醒");
        esp_deep_sleep_start();
    }

    uint64_t WaitForStandbyWakeInputs(bool motion_wakeup) {
        constexpr int kIdleSamples = 6;  // 20 ms 间隔的 6 次采样覆盖完整 100 ms。
        const gpio_num_t pins[] = {TOUCH_1_GPIO, TOUCH_2_GPIO, IMU_INT1_GPIO};
        const int pin_count = motion_wakeup ? 3 : 2;
        int released_samples[3] = {};
        int button_released_samples = 0;
        uint64_t ready_mask = 0;
        uint64_t wanted_mask = (1ULL << TOUCH_1_GPIO) | (1ULL << TOUCH_2_GPIO);
        if (motion_wakeup)
            wanted_mask |= 1ULL << IMU_INT1_GPIO;
        // 必须连续空闲 100 ms。传感器异常最多等待 2 s，电源键则始终等待松开。
        for (int attempt = 0; attempt < 100 || button_released_samples < kIdleSamples; ++attempt) {
            vTaskDelay(pdMS_TO_TICKS(20));
            button_released_samples =
                rtc_gpio_get_level(BOOT_BUTTON_GPIO) != POWER_BUTTON_ACTIVE_LEVEL
                    ? button_released_samples + 1
                    : 0;
            ready_mask = 0;
            for (int i = 0; i < pin_count; ++i) {
                const auto pin = pins[i];
                const bool released = rtc_gpio_get_level(pin) != 0;
                released_samples[i] = released ? released_samples[i] + 1 : 0;
                if (released_samples[i] >= kIdleSamples)
                    ready_mask |= 1ULL << pin;
                if (!released && pin == IMU_INT1_GPIO && motion_wakeup && imu_ &&
                    !imu_->ClearMotionWake()) {
                    imu_->Stop();
                    wanted_mask &= ~(1ULL << IMU_INT1_GPIO);
                    motion_wakeup = false;
                }
            }
            ready_mask &= wanted_mask;
            if (ready_mask == wanted_mask && button_released_samples >= kIdleSamples)
                break;
        }
        const auto blocked_mask = wanted_mask & ~ready_mask;
        if (blocked_mask) {
            ESP_LOGW(TAG, "唤醒输入未恢复空闲，本次禁用 GPIO mask=0x%llx，保留电源键及其他正常输入",
                     static_cast<unsigned long long>(blocked_mask));
        }
        if (motion_wakeup && !(ready_mask & (1ULL << IMU_INT1_GPIO)) && imu_)
            imu_->Stop();
        ESP_LOGI(TAG, "入睡前电平：KEY=%d TOUCH1=%d TOUCH2=%d IMU=%d，EXT1=0x%llx",
                 rtc_gpio_get_level(BOOT_BUTTON_GPIO), rtc_gpio_get_level(TOUCH_1_GPIO),
                 rtc_gpio_get_level(TOUCH_2_GPIO), rtc_gpio_get_level(IMU_INT1_GPIO),
                 static_cast<unsigned long long>(ready_mask));
        return ready_mask;
    }

    void ConfigureWakeAndStandby() {
        // 先切换电源及信号状态，保留 I2C；所有电源扰动结束后再启用运动中断。
        DollPower::PrepareSleepState(io_expander_, true);
        vTaskDelay(pdMS_TO_TICKS(200));
        const bool motion_wakeup = imu_ && imu_->EnableMotionWake();
        ESP_ERROR_CHECK(esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL));
        ESP_ERROR_CHECK(rtc_gpio_init(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_set_direction(BOOT_BUTTON_GPIO, RTC_GPIO_MODE_INPUT_ONLY));
        ESP_ERROR_CHECK(rtc_gpio_pullup_dis(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_pulldown_en(BOOT_BUTTON_GPIO));
        ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, POWER_BUTTON_ACTIVE_LEVEL));

        for (auto pin : {TOUCH_1_GPIO, TOUCH_2_GPIO, IMU_INT1_GPIO}) {
            ESP_ERROR_CHECK(rtc_gpio_init(pin));
            ESP_ERROR_CHECK(rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY));
            ESP_ERROR_CHECK(rtc_gpio_pullup_dis(pin));
            ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(pin));
        }
        const auto wake_mask = WaitForStandbyWakeInputs(motion_wakeup);
        DollPower::HoldSleepBus(true);
        if (wake_mask)
            ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(wake_mask, ESP_EXT1_WAKEUP_ANY_LOW));
        s_standby_sleep = true;
        s_standby_wake_mask = wake_mask | (1ULL << BOOT_BUTTON_GPIO);
        s_sleep_started_us = esp_rtc_get_time_us();
        ESP_LOGI(TAG, "进入深度休眠：电源键 GPIO8，外设唤醒 GPIO mask=0x%llx",
                 static_cast<unsigned long long>(wake_mask));
        esp_deep_sleep_start();
    }

    void Shutdown(bool standby = false) {
        standby_sleep_ = standby;
        // 保留定时器对象到深睡，避免与尚未返回的 esp_timer 回调发生析构竞争。
        if (power_save_timer_)
            power_save_timer_->SetEnabled(false);
        Application::GetInstance().PrepareForShutdown(standby ? "sleep" : "shutdown");
        esp_timer_stop(touch_timer_);
        esp_timer_stop(battery_timer_);
        static_cast<GpioLed*>(GetLed())->TurnOff();
        GetBacklight()->SetBrightness(0);
        // 松键等待和外设收尾在独立任务运行。
        ESP_ERROR_CHECK(xTaskCreate(
                            [](void* arg) {
                                auto* self = static_cast<AiDualEyedDollBoard*>(arg);
                                MqttControl::GetInstance().WaitStopped();
                                self->PrepareNetworkForSleep();
                                while (self->IsBleBindModeActive()) {
                                    self->ExitBleBindMode();
                                    vTaskDelay(pdMS_TO_TICKS(20));
                                }
                                if (self->imu_)
                                    self->imu_->Stop();
                                vTaskDelay(pdMS_TO_TICKS(550));
                                self->GetAudioCodec()->EnableInput(false);
                                self->GetAudioCodec()->EnableOutput(false);
                                self->display_->SetScreenEnabled(false);
                                ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0));
                                ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0));
                                if (self->standby_sleep_)
                                    self->ConfigureWakeAndStandby();
                                else
                                    self->ConfigureWakeAndPowerOff();
                            },
                            "doll_poweroff", 4096, this, 5, nullptr) == pdPASS
                            ? ESP_OK
                            : ESP_ERR_NO_MEM);
    }

    void InitializeSpi()
    {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_SPI_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_SPI_SCK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeButtons() {
        boot_button_ = std::make_unique<Button>(BOOT_BUTTON_GPIO, true, POWER_BUTTON_HOLD_MS);
        power_button_released_ = gpio_get_level(BOOT_BUTTON_GPIO) != POWER_BUTTON_ACTIVE_LEVEL;
        boot_button_->OnPressDown([this]() {
            power_press_accepted_ = power_button_released_;
            // 任何一次按下都算活动，按下即亮屏。
            NotifyUserActivity();
        });
        boot_button_->OnPressUp([this]() { power_button_released_ = true; });
        boot_button_->OnClick([this]() {
            if (!power_press_accepted_ || shutting_down_)
                return;
            Application::GetInstance().Schedule([this]() {
                if (shutting_down_)
                    return;
                Application::GetInstance().ToggleChatState();
            });
        });
        boot_button_->OnDoubleClick([this]() {
            ESP_LOGI(TAG, "电源键双击");
            if (!power_press_accepted_ || shutting_down_)
                return;
            Application::GetInstance().Schedule([this]() {
                if (!shutting_down_)
                    Application::GetInstance().ToggleSetupMode(
                        GetNetworkType() == NetworkType::WIFI
                            ? BleSetupMode::WIFI_PROVISION_AND_BIND
                            : BleSetupMode::BIND_ONLY);
            });
        });
        boot_button_->OnMultipleClick(
            [this]() {
                if (!power_press_accepted_ || shutting_down_)
                    return;
                Application::GetInstance().Schedule([this]() {
                    if (!shutting_down_)
                        SwitchNetworkType();
                });
            },
            3);
        boot_button_->OnLongPress([this]() {
            // 忽略开机时的首次持续按压，直到松开并重新按下。
            if (!power_press_accepted_ || shutting_down_.exchange(true))
                return;
            Application::GetInstance().Schedule([this]() { Shutdown(); });
        });
    }

    void CreateEyePanel(gpio_num_t cs_pin, esp_lcd_panel_io_handle_t* panel_io,
                        esp_lcd_panel_handle_t* panel) {
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = cs_pin;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = 0;
        io_config.pclk_hz = DISPLAY_SPI_CLOCK_HZ;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, panel_io));

        // 使用 ST7789 兼容驱动初始化 ST7735S。
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR;
        panel_config.bits_per_pixel = DISPLAY_BITS_PER_PIXEL;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(*panel_io, &panel_config, panel));
        ESP_ERROR_CHECK(esp_lcd_panel_init(*panel));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(*panel, false));
        for (const auto& item : kBoePanelInit) {
            ESP_ERROR_CHECK(
                esp_lcd_panel_io_tx_param(*panel_io, item.cmd, item.data, item.data_bytes));
        }
        ESP_ERROR_CHECK(esp_lcd_panel_set_gap(*panel, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y));
        ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(*panel, DISPLAY_SWAP_XY));
        ESP_ERROR_CHECK(esp_lcd_panel_mirror(*panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y));
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(*panel, DISPLAY_INVERT_COLOR));
    }

    void InitializeEyes() {
        // 共用复位前先拉高两个片选，之后左右眼使用独立的 SPI 设备。
        for (const auto cs_pin : {DISPLAY_SPI_CS1_PIN, DISPLAY_SPI_CS2_PIN}) {
            ESP_ERROR_CHECK(gpio_set_level(cs_pin, 1));
            ESP_ERROR_CHECK(gpio_set_direction(cs_pin, GPIO_MODE_OUTPUT));
        }
        ESP_ERROR_CHECK(gpio_set_level(DISPLAY_RES, 0));
        ESP_ERROR_CHECK(gpio_set_direction(DISPLAY_RES, GPIO_MODE_OUTPUT));
        vTaskDelay(pdMS_TO_TICKS(50));
        ESP_ERROR_CHECK(gpio_set_level(DISPLAY_RES, 1));
        vTaskDelay(pdMS_TO_TICKS(120));

        esp_lcd_panel_io_handle_t left_io = nullptr, right_io = nullptr;
        esp_lcd_panel_handle_t left_panel = nullptr, right_panel = nullptr;
        CreateEyePanel(DISPLAY_SPI_CS2_PIN, &left_io, &left_panel);
        CreateEyePanel(DISPLAY_SPI_CS1_PIN, &right_io, &right_panel);
        display_ = new DualEyeDisplay(left_io, left_panel, right_io, right_panel);
    }

    void PlayTouchReaction(const char* emotion, const std::string_view& sound) {
        Application::GetInstance().Schedule([this, emotion, sound]() {
            if (shutting_down_ || display_ == nullptr)
                return;
            // 反应未完成时不重复播放表情，也不追加提示音。
            if (!display_->ShowReaction(emotion))
                return;
            const auto state = Application::GetInstance().GetDeviceState();
            // 对话期间只显示表情，避免本地提示音干扰语音。
            if (state != kDeviceStateConnecting && state != kDeviceStateListening &&
                state != kDeviceStateSpeaking) {
                Application::GetInstance().PlaySound(sound);
            }
        });
    }

    static bool OnShake(void* context) {
        auto* board = static_cast<AiDualEyedDollBoard*>(context);
        if (board->shutting_down_ || board->display_ == nullptr)
            return false;
        // 摇晃也算用户活动，先退出熄屏档再播反馈动画。
        board->NotifyUserActivity();
        return board->display_->ShowReaction("vertigo");
    }

    void OnTouch(int index) {
        if (shutting_down_)
            return;
        ESP_LOGI(TAG, "触摸输入 %d", index + 1);
        NotifyUserActivity();
        if (index == 0)
            PlayTouchReaction("happy", BoardSounds::OGG_SHORT_LAUGH);
        else
            PlayTouchReaction("angry", BoardSounds::OGG_TSUNDERE);
    }

    void PollTouches() {
        if (shutting_down_)
            return;
        const gpio_num_t pins[] = {TOUCH_1_GPIO, TOUCH_2_GPIO};
        const int64_t now = esp_timer_get_time();
        const bool ready = now >= touch_ready_after_;
        for (int i = 0; i < 2; ++i) {
            const int level = gpio_get_level(pins[i]);
            auto& state = touch_state_[i];
            if (level != state.raw_level) {
                state.raw_level = level;
                state.raw_changed_us = now;
                continue;
            }
            if (level == state.stable_level ||
                now - state.raw_changed_us < TOUCH_DEBOUNCE_MS * 1000LL)
                continue;
            state.stable_level = level;
            // 直接模式仅响应稳定的低电平按下，校准和松手不触发。
            if (!ready || level != TOUCH_ACTIVE_LEVEL ||
                now - state.last_event_us < TOUCH_INTERVAL_MS * 1000LL)
                continue;
            state.last_event_us = now;
            OnTouch(i);
        }
    }

    void InitializeInputs() {
        gpio_config_t config = {};
        config.pin_bit_mask = (1ULL << TOUCH_1_GPIO) | (1ULL << TOUCH_2_GPIO) |
                              (1ULL << USB_DETECT_GPIO) | (1ULL << IO_EXPANDER_INT_GPIO) |
                              (1ULL << IMU_INT1_GPIO);
        config.mode = GPIO_MODE_INPUT;
        ESP_ERROR_CHECK(gpio_config(&config));
        // TCA9554 INT 为开漏输出，触摸和 USB 检测不启用内部上下拉。
        ESP_ERROR_CHECK(gpio_pullup_en(IO_EXPANDER_INT_GPIO));
        const gpio_num_t pins[] = {TOUCH_1_GPIO, TOUCH_2_GPIO};
        const int64_t now = esp_timer_get_time();
        for (int i = 0; i < 2; ++i) {
            const int level = gpio_get_level(pins[i]);
            touch_state_[i] = {
                .raw_level = level,
                .stable_level = level,
                .raw_changed_us = now,
                .last_event_us = 0,
            };
        }
        touch_ready_after_ = now + TOUCH_SETTLE_MS * 1000LL;

        esp_timer_create_args_t timer_args = {};
        timer_args.callback = [](void* arg) {
            static_cast<AiDualEyedDollBoard*>(arg)->PollTouches();
        };
        timer_args.arg = this;
        timer_args.name = "touch";
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &touch_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(touch_timer_, TOUCH_POLL_MS * 1000LL));
    }

    void InitializeBatteryAdc()
    {
        battery_ = std::make_unique<BatteryMonitor>(io_expander_);
        if (!battery_->Init()) {
            ESP_LOGE(TAG, "电池监测初始化失败，电量显示和上报将不可用");
            battery_.reset();
        }
    }

    void InitializeTimer()
    {
        esp_timer_create_args_t timer_args = {
            .callback = &BatteryTimerCallback,
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "battery_timer",
            .skip_unhandled_events = false,
        };

        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &battery_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(battery_timer_, BATTERY_READ_INTERVAL_MS * 1000LL));
    }

    // 默认 3 分钟无交互熄屏并深睡，手动关机仍由 3 秒长按触发。
    // 实际值以 NVS 为准（MQTT/网页可改），180 秒只是键缺失时的兜底。
    void InitializePowerSaveTimer() {
        power_save_timer_ = std::make_unique<PowerSaveTimer>(-1, 180, -1);
        power_save_timer_->OnEnterSleepMode([this]() {
            if (shutting_down_)
                return;
            const auto generation = ++sleep_request_generation_;
            // 回调运行在 esp_timer 任务，应用状态及收尾入口交给主循环。
            Application::GetInstance().Schedule([this, generation]() {
                if (shutting_down_ || generation != sleep_request_generation_.load())
                    return;
                const int timeout = power_save_timer_->GetSleepTimeoutMinutes();
                // 活动可能恰好发生在定时器判定到期、调用本回调之前。
                // 再核对真实时间，避免该次活动被新请求的代次覆盖。
                if (timeout <= 0 ||
                    esp_timer_get_time() - last_user_activity_us_.load() <
                        timeout * 60 * 1000000LL ||
                    !Application::GetInstance().CanEnterSleepMode()) {
                    power_save_timer_->WakeUp();
                    return;
                }
                // 插着 USB 时只熄屏，不深睡：充电期间保持在线，避免 App 显示离线。
                if (battery_ && battery_->IsUsbPresent()) {
                    ESP_LOGI(TAG, "USB 供电，熄屏进入充电待机");
                    EnterChargeStandby();
                    power_save_timer_->WakeUp();
                    return;
                }
                if (!shutting_down_.exchange(true)) {
                    ESP_LOGI(TAG, "空闲超时，关闭屏幕并准备深度休眠");
                    Shutdown(true);
                }
            });
        });
        power_save_timer_->OnExitSleepMode([this]() {
            // 新活动或禁用超时会使已排队、尚未提交的休眠请求失效。
            ++sleep_request_generation_;
        });
        power_save_timer_->SetEnabled(true);
    }

    // 触摸、摇晃、按键都算用户活动；传感器回调不能直接操作定时器对象。
    void NotifyUserActivity() {
        if (shutting_down_)
            return;
        last_user_activity_us_ = esp_timer_get_time();
        ++sleep_request_generation_;
        Application::GetInstance().Schedule([this]() {
            if (charge_standby_) {
                ExitChargeStandby();
            }
            if (!shutting_down_ && power_save_timer_)
                power_save_timer_->WakeUp();
        });
    }

    // 充电待机：屏幕和背光关闭，但 CPU、网络和 MQTT 保持运行。
    void EnterChargeStandby() {
        if (charge_standby_ || shutting_down_)
            return;
        charge_standby_ = true;
        if (display_) {
            display_->SetScreenEnabled(false);
        }
        GetBacklight()->SetBrightness(0);
        ESP_LOGI(TAG, "进入充电待机，保持联网");
    }

    void ExitChargeStandby() {
        if (!charge_standby_)
            return;
        charge_standby_ = false;
        if (display_ && display_->SetScreenEnabled(true)) {
            GetBacklight()->RestoreBrightness();
        }
        ESP_LOGI(TAG, "退出充电待机");
    }

    // 低电量关机后再次开机时，若仍未充电且电量依旧低于阈值，保持关机。
    void CheckLowBatteryLock() {
        if (!s_low_battery_shutdown) {
            return;
        }
        BatteryInfo info;
        const bool known = GetBatteryInfo(info);
        const bool usb = battery_ && battery_->IsUsbPresent();
        if (usb || (known && (info.charging || info.full))) {
            ESP_LOGI(TAG, "已接入 USB，解除低电量关机锁定");
            s_low_battery_shutdown = false;
            return;
        }
        if (!known || info.level < 0 || info.level >= doll_battery::kCriticalPercent) {
            s_low_battery_shutdown = false;
            return;
        }
        ESP_LOGW(TAG, "电量仍为 %d%%，低于关机阈值，保持关机", info.level);
        auto* led = static_cast<GpioLed*>(GetLed());
        for (int i = 0; i < 5; ++i) {
            led->TurnOn();
            vTaskDelay(pdMS_TO_TICKS(120));
            led->TurnOff();
            vTaskDelay(pdMS_TO_TICKS(120));
        }
        ConfigureWakeAndPowerOff();
    }

public:
    std::string GetSystemInfoJson() override {
        std::string json = DualNetworkBoard::GetSystemInfoJson();
        if (json.find("\"role\"") != std::string::npos) {
            return json;
        }
        const auto pos = json.rfind('}');
        if (pos == std::string::npos) {
            return json;
        }
        json.insert(pos, std::string(",\"role\":\"") + DEVICE_ROLE_NAME + "\"");
        return json;
    }

    AiDualEyedDollBoard()
        : DualNetworkBoard(ML307_TX_PIN, ML307_RX_PIN, ML307_DTR_PIN, DEFAULT_NETWORK_TYPE) {
        ESP_LOGI(TAG, "Initializing AiDualEyedDoll Board");
        const auto wakeup_causes = esp_sleep_get_wakeup_causes();
        wake_report_.reset_reason = esp_reset_reason();
        wake_report_.was_standby = s_standby_sleep;
        wake_report_.causes = wakeup_causes;
        wake_report_.gpio_mask = esp_sleep_get_ext1_wakeup_status();
        if (s_standby_sleep) {
            wake_report_.armed_mask = s_standby_wake_mask;
            if (wake_report_.reset_reason == ESP_RST_DEEPSLEEP && s_sleep_started_us)
                wake_report_.sleep_duration_us = esp_rtc_get_time_us() - s_sleep_started_us;
        }
        wake_report_pending_ = true;
        LogWakeupReport();
        standby_wakeup_ =
            esp_reset_reason() == ESP_RST_DEEPSLEEP && s_standby_sleep &&
            (wakeup_causes & ((1UL << ESP_SLEEP_WAKEUP_EXT0) | (1UL << ESP_SLEEP_WAKEUP_EXT1)));
        s_standby_sleep = false;
        if (standby_wakeup_) {
            ESP_LOGI(TAG, "深度休眠唤醒：causes=0x%lx, GPIO mask=0x%llx，直接恢复运行",
                     static_cast<unsigned long>(wakeup_causes),
                     static_cast<unsigned long long>(esp_sleep_get_ext1_wakeup_status()));
        }
        DollPower::RestoreSafeState();
        InitializeI2c();
        InitializeTca9554();
        if (!QualifyPowerOn())
            ConfigureWakeAndPowerOff();
        DollPower::EnablePeripherals(io_expander_, GetNetworkType() == NetworkType::ML307);
        vTaskDelay(pdMS_TO_TICKS(100));
        InitializeCodecI2c();
        InitializeSpi();
        InitializeEyes();
        InitializeInputs();
        InitializeButtons();
        InitializeBatteryAdc();

        // 开机立即采真实电压，不使用关机前的缓存值。
        PollBattery();
        CheckLowBatteryLock();

        InitializeTimer();
        imu_ = std::make_unique<Lsm6ds3trC>(i2c_bus_, OnShake, this);
        imu_->Start();
        InitializePowerSaveTimer();

        if (display_->SetScreenEnabled(true))
            GetBacklight()->RestoreBrightness();
        else
            ESP_LOGE(TAG, "双眼动画尚未就绪，保持背光关闭");
    }

    ~AiDualEyedDollBoard() {
        esp_timer_stop(touch_timer_);
        esp_timer_delete(touch_timer_);
        esp_timer_stop(battery_timer_);
        esp_timer_delete(battery_timer_);
        imu_.reset();
        battery_.reset();
    }

    bool AllowAutomaticSetup() const override { return false; }

    bool OnRemoteUnbind() override {
        if (shutting_down_)
            return false;
        return Application::GetInstance().HandleRemoteUnbind(
            GetNetworkType() == NetworkType::WIFI ? BleSetupMode::WIFI_PROVISION_AND_BIND
                                                  : BleSetupMode::BIND_ONLY);
    }

    void OnSetupModeChanged(bool active, BleSetupMode mode) override {
        if (!display_ || shutting_down_)
            return;
        display_->SetSetupMode(active, mode == BleSetupMode::WIFI_PROVISION_AND_BIND);
        if (active) {
            display_->ShowNotification(
                mode == BleSetupMode::WIFI_PROVISION_AND_BIND ? "蓝牙配网与绑定" : "蓝牙绑定",
                180000);
            display_->SetEmotion("neutral");
        } else {
            display_->ShowNotification("蓝牙会话已结束");
        }
    }

    virtual Led* GetLed() override {
        // 背光使用 timer0/channel0，运行灯使用独立的 timer1/channel1。
        static GpioLed led(BUILTIN_LED_GPIO, 0, LEDC_TIMER_1, LEDC_CHANNEL_1);
        return &led;
    }

    virtual AudioCodec *GetAudioCodec() override
    {
        // static Es8311AudioCodec audio_codec(codec_i2c_bus_, I2C_NUM_0, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
        //                                     AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
        //                                     AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8311_ADDR, true);
        static BoxAudioCodec audio_codec(
            codec_i2c_bus_, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE, AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8311_ADDR, AUDIO_CODEC_ES7210_ADDR,
            AUDIO_INPUT_REFERENCE,
            28.0f,  // 物理 MIC1 的人声增益。
            2,      // 物理 MIC3 作为播放回声参考输入。
            0.0f);  // 回声参考增益。
        return &audio_codec;
    }

    virtual Display *GetDisplay() override
    {
        return display_;
    }

    virtual Backlight *GetBacklight() override
    {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    // 获取最后一次读取的电池电压(mV)
    int GetBatteryVoltage()
    {
        return battery_ ? battery_->GetSnapshot().voltage_mv : 0;
    }

    // 空闲熄屏超时（分钟），0 表示永不熄屏；由 MQTT 远程设置。
    int GetScreenTimeoutMinutes() override {
        return power_save_timer_ != nullptr ? power_save_timer_->GetSleepTimeoutMinutes() : -1;
    }

    bool SetScreenTimeoutMinutes(int minutes) override {
        if (power_save_timer_ == nullptr) {
            return false;
        }
        return power_save_timer_->SetSleepTimeoutMinutes(minutes);
    }

    virtual bool GetBatteryInfo(BatteryInfo& info) override {
        if (!battery_) {
            return false;
        }
        const auto snapshot = battery_->GetSnapshot();
        if (snapshot.level < 0) {
            return false;
        }
        info.level = snapshot.level;
        info.voltage_mv = snapshot.voltage_mv;
        info.capacity_mah = snapshot.capacity_mah;
        info.charging = snapshot.charging;
        info.discharging = snapshot.discharging;
        info.full = snapshot.full;
        info.estimated = snapshot.estimated;
        switch (snapshot.state) {
            case doll_battery::State::kDischarging:
                info.state = BatteryState::kDischarging;
                break;
            case doll_battery::State::kCharging:
                info.state = BatteryState::kCharging;
                break;
            case doll_battery::State::kFull:
                info.state = BatteryState::kFull;
                break;
            case doll_battery::State::kLow:
                info.state = BatteryState::kLow;
                break;
            case doll_battery::State::kCritical:
                info.state = BatteryState::kCritical;
                break;
            default:
                info.state = BatteryState::kUnknown;
                break;
        }
        return true;
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        BatteryInfo info;
        if (!GetBatteryInfo(info)) {
            return false;
        }
        level = info.level;
        charging = info.charging;
        discharging = info.discharging;
        return true;
    }
};

DECLARE_BOARD(AiDualEyedDollBoard);
