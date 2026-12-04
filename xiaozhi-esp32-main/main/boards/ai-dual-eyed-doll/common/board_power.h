#pragma once

#include <esp_io_expander_tca9554.h>
#include "config.h"
#include "power_gpio.h"

namespace DollPower {
struct Output { gpio_num_t pin; int off_level; };
inline constexpr Output kControls[] = {
    {AUDIO_CODEC_PA_PIN, 0},
    {DISPLAY_BACKLIGHT_PIN, 0},
    {POWER_EN2_GPIO, !POWER_EN2_ACTIVE_LEVEL},
    {BUILTIN_LED_GPIO, 0},
};
// 音频位于核心模组内部，底板没有音频电源使能脚。
// 4G 关闭时将 UART TX 保持低电平，避免串口向模组反向供电。
inline constexpr gpio_num_t kSignalOutputs[] = {
    DISPLAY_SPI_SCK_PIN, DISPLAY_SPI_MOSI_PIN, DISPLAY_DC_PIN,          DISPLAY_RES,
    DISPLAY_SPI_CS1_PIN, DISPLAY_SPI_CS2_PIN,  AUDIO_I2S_GPIO_MCLK,     AUDIO_I2S_GPIO_BCLK,
    AUDIO_I2S_GPIO_WS,   AUDIO_I2S_GPIO_DOUT,  AUDIO_CODEC_I2C_SDA_PIN, AUDIO_CODEC_I2C_SCL_PIN,
    ML307_TX_PIN,
};
inline constexpr gpio_num_t kSignalInputs[] = {
    ML307_RX_PIN,    AUDIO_I2S_GPIO_DIN,   TOUCH_1_GPIO,  TOUCH_2_GPIO,
    USB_DETECT_GPIO, IO_EXPANDER_INT_GPIO, IMU_INT1_GPIO,
};

inline void RestoreSafeState() {
    for (const auto& control : kControls)
        DollGpio::RestoreOutput(control.pin, control.off_level);
    for (auto pin : kSignalOutputs) DollGpio::RestoreOutput(pin, 0);
    for (auto pin : kSignalInputs) DollGpio::RestoreInput(pin);
    DollGpio::RestoreOutput(I2C_SDA_IO, 0);
    DollGpio::RestoreOutput(I2C_SCL_IO, 0);
    DollGpio::RestoreInput(BOOT_BUTTON_GPIO);
    // KEY_ON 高有效；启动检查与正常按键检测使用相同的下拉状态。
    ESP_ERROR_CHECK(gpio_pulldown_en(BOOT_BUTTON_GPIO));
    // 解除全局保持前，所有引脚均已完成安全配置。
    gpio_deep_sleep_hold_dis();
}

inline esp_io_expander_handle_t InitializeExpander(i2c_master_bus_handle_t bus) {
    esp_io_expander_handle_t expander = nullptr;
    ESP_ERROR_CHECK(esp_io_expander_new_i2c_tca9554(bus, I2C_ADDRESS, &expander));
    // 通用 set_level 要求先配置输出；此处先写锁存值，再切换方向，避免 P6 瞬间拉高。
    ESP_ERROR_CHECK(expander->write_output_reg(expander, IO_EXPANDER_LCD_ENABLE));
    ESP_ERROR_CHECK(esp_io_expander_set_dir(
        expander, IO_EXPANDER_LCD_ENABLE | IO_EXPANDER_4G_ENABLE, IO_EXPANDER_OUTPUT));
    // P0～P5 保持输入，包括 KEY_1、充满及充电状态，不驱动这些外部信号。
    return expander;
}

inline void EnablePeripherals(esp_io_expander_handle_t expander, bool cellular) {
    ESP_ERROR_CHECK(esp_io_expander_set_level(expander, IO_EXPANDER_LCD_ENABLE, 0));
    ESP_ERROR_CHECK(gpio_set_level(POWER_EN2_GPIO, POWER_EN2_ACTIVE_LEVEL));
    ESP_ERROR_CHECK(esp_io_expander_set_level(expander, IO_EXPANDER_4G_ENABLE, cellular ? 1 : 0));
    ESP_ERROR_CHECK(gpio_set_level(BUILTIN_LED_GPIO, 1));
}

inline void PrepareSleepState(esp_io_expander_handle_t expander, bool standby) {
    for (auto pin : kSignalOutputs) DollGpio::Hold(pin, true, 0);
    for (auto pin : kSignalInputs) {
        // 唤醒输入交给 RTC 控制器，不能锁住输入使能/复用状态。
        if (standby && (pin == TOUCH_1_GPIO || pin == TOUCH_2_GPIO || pin == IMU_INT1_GPIO))
            continue;
        DollGpio::Hold(pin, false);
    }
    // 底板 I2C 必须可用，先关闭扩展器控制的电源，再隔离总线。
    ESP_ERROR_CHECK(esp_io_expander_set_level(expander, IO_EXPANDER_4G_ENABLE, 0));
    ESP_ERROR_CHECK(esp_io_expander_set_level(expander, IO_EXPANDER_LCD_ENABLE, 1));
    // 自动休眠保留触摸、IMU 电源；手动关机才切断这路供电。
    for (const auto& control : kControls) {
        const int level =
            standby && control.pin == POWER_EN2_GPIO ? POWER_EN2_ACTIVE_LEVEL : control.off_level;
        DollGpio::Hold(control.pin, true, level);
    }
}

inline void HoldSleepBus(bool standby) {
    // IMU 清除锁存事件后再隔离 I2C；外设仍带电时不拉低带上拉的总线。
    DollGpio::Hold(I2C_SDA_IO, !standby, 0);
    DollGpio::Hold(I2C_SCL_IO, !standby, 0);
    gpio_deep_sleep_hold_en();
}

inline void HoldOffState(esp_io_expander_handle_t expander) {
    PrepareSleepState(expander, false);
    HoldSleepBus(false);
}
} // DollPower 命名空间
