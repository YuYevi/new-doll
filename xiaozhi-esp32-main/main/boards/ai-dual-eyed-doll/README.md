# AI Dual-Eyed Doll (心域回响)

本目录提供 AI Dual-Eyed Doll (心域回响) 的板级支持。

## 硬件接口

- 音频：ES8311 音频播放与 ES7210 音频采集，通过 I2C 配置，I2S 引脚见 `config.h`。
- 显示：两个 BOE 0.9 英寸 ST7735S LCD，分辨率均为 128×128，同步显示当前工程界面。SCLK=GPIO9、MOSI=GPIO14、DC=GPIO11、CS1=GPIO12、CS2=GPIO13、RST=GPIO10，GPIO1 控制共用背光；SPI 时钟 40 MHz，双轴镜像，偏移 `(2, 2)`，启用颜色反转。
- 按键：KEY_ON（GPIO8，高电平有效）用于按住说话、启动时进入 Wi-Fi 配网，以及长按 2 秒切换网络。
- KEY1 已移除，TCA9554 P0 保持输入，未启用按键功能。
- 触摸：Touch_out1=GPIO16、Touch_out2=GPIO17。按翻转输出模式识别每次触摸，仅打印通道和电平；上电后的前 2 秒忽略校准变化。
- 摇动：LSM6DS3TR-C，I2C 地址 `0x6B`，通过加速度轮询检测摇晃，仅打印日志；GPIO15 保持输入。
- 状态灯：GPIO42，随系统状态变化；与 LCD 背光使用独立 PWM 通道。
- 4G：ML307，MCU UART TX=GPIO4、RX=GPIO5，DTR 未连接。H2 的 `EN_4G` 未接 MCU，不作为电源控制脚。
- IO 扩展器：TCA9554，I2C SDA=GPIO6、SCL=GPIO7，地址 `0x20`；GPIO18 为中断输入；P6 高电平开启 4G 5 V 升压，P7 低电平开启屏幕电源。
- 电池：GPIO3 / ADC1_CH2，200kΩ / 100kΩ 分压，采样电压乘 3。GPIO41 检测 USB 供电，TCA9554 P3/P2 分别检测充电/充满（低电平有效）；USB 断开时忽略这两个状态脚，USB 供电时不标记放电。

## 网络切换

在 `config.h` 中设置 `DEFAULT_NETWORK_TYPE`：`1` 为 4G（当前默认值），`0` 为 Wi-Fi，修改后需重新编译烧录。该配置在 NVS 无网络记录时生效；已有 NVS `network/type` 记录时优先使用保存值（`1` 为 4G，`0` 为 Wi-Fi）。长按 KEY_ON 2 秒切换网络模式，保存选择、显示提示并重启生效。Wi-Fi 模式关闭 4G 升压；启动阶段单击 KEY_ON 可进入 Wi-Fi 配网流程。

底板接线详见 `docs/底板V0.2硬件接口速查.md` 及对应原理图、网表。屏幕及其他外设功能仍需实板验证。

## 构建

在固件仓库目录执行：

```sh
python scripts/build.py ai-dual-eyed-doll --name ai-dual-eyed-doll
```

手动配置时，在 `idf.py menuconfig` 的目标板卡菜单中选择“AI Dual-Eyed Doll (心域回响)”。
