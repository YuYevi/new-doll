#include <esp_sleep.h>
#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/box_audio_codec.h"
#include "codecs/es8311_audio_codec.h"
#include "common/board_power.h"
#include "common/board_sounds.h"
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
#define BATTERY_READ_INTERVAL_MS (10 * 1000)  // 10 秒

#define AUDIO_INPUT_REFERENCE true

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
    bool power_button_released_ = false;
    bool power_press_accepted_ = false;
    DualEyeDisplay* display_ = nullptr;
    i2c_master_bus_handle_t codec_i2c_bus_;
    adc_oneshot_unit_handle_t adc1_handle_;
    adc_cali_handle_t adc1_cali_handle_;
    bool adc_calibrated_;
    std::atomic<int> last_battery_voltage_{0};
    std::atomic<int> last_battery_percentage_{-1};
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
        static_cast<AiDualEyedDollBoard*>(arg)->UpdateBatteryStatus();
    }

    // 更新电池状态
    void UpdateBatteryStatus() {
        const int voltage = ReadBatteryVoltage();
        if (voltage <= 0)
            return;
        last_battery_voltage_ = voltage;
        last_battery_percentage_ = CalculateBatteryPercentage(voltage);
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

    void Shutdown() {
        // 先摘掉待机定时器：它的析构只停表不唤醒，避免关机动画途中被点亮屏幕。
        power_save_timer_.reset();
        Application::GetInstance().PrepareForShutdown();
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
        // 初始化 ADC1 单次采样模式
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = ADC_UNIT_1,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle_));

        // 配置 ADC 通道
        adc_oneshot_chan_cfg_t config = {
            .atten = BATTERY_ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle_, BATTERY_ADC_CHANNEL, &config));

        // 初始化校准
        adc_cali_handle_t handle = NULL;
        esp_err_t ret = ESP_FAIL;
        adc_calibrated_ = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        if (!adc_calibrated_)
        {
            ESP_LOGI(TAG, "使用曲线拟合校准方案");
            adc_cali_curve_fitting_config_t cali_config = {
                .unit_id = ADC_UNIT_1,
                .chan = BATTERY_ADC_CHANNEL,
                .atten = BATTERY_ADC_ATTEN,
                .bitwidth = ADC_BITWIDTH_DEFAULT,
            };
            ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
            if (ret == ESP_OK)
            {
                adc_calibrated_ = true;
            }
        }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        if (!adc_calibrated_)
        {
            ESP_LOGI(TAG, "使用线性拟合校准方案");
            adc_cali_line_fitting_config_t cali_config = {
                .unit_id = ADC_UNIT_1,
                .atten = BATTERY_ADC_ATTEN,
                .bitwidth = ADC_BITWIDTH_DEFAULT,
            };
            ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
            if (ret == ESP_OK)
            {
                adc_calibrated_ = true;
            }
        }
#endif

        adc1_cali_handle_ = handle;
        if (ret == ESP_OK)
        {
            ESP_LOGI(TAG, "ADC校准成功");
        }
        else if (ret == ESP_ERR_NOT_SUPPORTED || !adc_calibrated_)
        {
            ESP_LOGW(TAG, "eFuse未烧录，跳过软件校准");
        }
        else
        {
            ESP_LOGE(TAG, "无效参数或内存不足");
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

    // 默认 3 分钟无交互熄屏，不自动关机（关机仍由 3 秒长按触发）。
    // 实际值以 NVS 为准（MQTT/网页可改），180 秒只是键缺失时的兜底。
    // cpu_max_freq 传 -1：本档只切屏幕与背光，不改 CPU 频率，也不关唤醒词。
    void InitializePowerSaveTimer() {
        power_save_timer_ = std::make_unique<PowerSaveTimer>(-1, 180, -1);
        power_save_timer_->OnEnterSleepMode([this]() {
            if (shutting_down_ || display_ == nullptr)
                return;
            ESP_LOGI(TAG, "空闲熄屏，关闭背光与动画");
            // 画面先消失，背光再淡出；总量级 40 mA 的待机收益主要来自这一句。
            display_->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(0);
        });
        power_save_timer_->OnExitSleepMode([this]() {
            if (shutting_down_ || display_ == nullptr)
                return;
            ESP_LOGI(TAG, "唤醒亮屏");
            // 先整帧重绘再亮背光，避免唤醒瞬间闪出熄屏前的旧画面。
            display_->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness();
        });
        power_save_timer_->SetEnabled(true);
    }

    // 触摸、摇晃、按键都算用户活动：重置倒计时并立即退出熄屏档。
    void NotifyUserActivity() {
        if (power_save_timer_ != nullptr) {
            power_save_timer_->WakeUp();
        }
    }

    // 读取电池电压(mV)
    int ReadBatteryVoltage()
    {
        int adc_raw = 0;
        long long sum = 0;
        int voltage = 0;
        for (int i = 0; i < 10; i++)
        {
            if (adc_oneshot_read(adc1_handle_, BATTERY_ADC_CHANNEL, &adc_raw) != ESP_OK) return 0;
            sum += adc_raw;
        }
        adc_raw = sum / 10;

        // ESP_LOGI(TAG, "电池ADC原始数据: %d", adc_raw);

        if (adc_calibrated_)
        {
            if (adc_cali_raw_to_voltage(adc1_cali_handle_, adc_raw, &voltage) != ESP_OK) return 0;
        }

        // R11=200kΩ、R9=100kΩ，采样电压为电池电压的 1/3。
        return voltage * BATTERY_VOLTAGE_DIVIDER;
    }

    // 计算电池电量百分比
    int CalculateBatteryPercentage(int voltage)
    {
        if (!adc_calibrated_ || voltage <= 0)
        {
            return -1; // 返回-1表示无法读取
        }

        // 假设电池电压范围为3.0V-4.2V
        const int min_voltage = 3000; // 3.0V
        const int max_voltage = 4200; // 4.2V

        if (voltage < min_voltage)
        {
            return 0;
        }
        else if (voltage > max_voltage)
        {
            return 100;
        }
        else
        {
            return (voltage - min_voltage) * 100 / (max_voltage - min_voltage);
        }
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

        // 初始读取一次电量
        UpdateBatteryStatus();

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

        // 释放ADC资源
        ESP_ERROR_CHECK(adc_oneshot_del_unit(adc1_handle_));

        if (adc_calibrated_) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
            ESP_ERROR_CHECK(adc_cali_delete_scheme_curve_fitting(adc1_cali_handle_));
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
            ESP_ERROR_CHECK(adc_cali_delete_scheme_line_fitting(adc1_cali_handle_));
#endif
        }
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
        return last_battery_voltage_;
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

    // 获取最后一次计算的电池电量百分比
    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        const bool usb_powered = gpio_get_level(USB_DETECT_GPIO) != 0;
        level = last_battery_percentage_.load();
        // 未插 USB 时状态输出没有上拉电源，不能用其低电平判断充电或充满。
        // P3 为充电状态，P2 为充满状态，均为低电平有效。
        charging = false;
        discharging = !usb_powered;
        if (usb_powered) {
            uint32_t inputs = 0;
            if (esp_io_expander_get_level(io_expander_,
                                          IO_EXPANDER_CHARGING | IO_EXPANDER_CHARGE_DONE,
                                          &inputs) != ESP_OK) {
                return false;
            }
            charging = (inputs & IO_EXPANDER_CHARGING) == 0;
            if (!charging && (inputs & IO_EXPANDER_CHARGE_DONE) == 0)
                level = 100;
        }
        return level >= 0;
    }
};

DECLARE_BOARD(AiDualEyedDollBoard);
