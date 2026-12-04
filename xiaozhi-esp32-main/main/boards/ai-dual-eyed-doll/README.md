# AI Dual-Eyed Doll (心域回响)

本目录提供 AI Dual-Eyed Doll (心域回响) 的板级支持。

## 硬件接口

- 音频：ES8311 音频播放与 ES7210 音频采集，输入、输出均为 24 kHz。MIC1 为人声输入，增益 28 dB；MIC3 为播放回声参考，增益 0 dB。默认启用设备端对话 AEC，通过 I2C 配置，I2S 引脚见 `config.h`。
- 显示：两个 BOE 0.9 英寸 ST7735S LCD，分辨率均为 128×128，左右屏使用独立片选播放双眼动画。SCLK=GPIO9、MOSI=GPIO14、DC=GPIO11、CS1=GPIO12（FPC2，右眼）、CS2=GPIO13（FPC1，左眼）、RST=GPIO10，GPIO1 控制共用背光；SPI 时钟 40 MHz，双轴镜像，偏移 `(2, 2)`，启用颜色反转。
- 电源键：KEY_ON（GPIO8，高电平有效），单击切换对话，双击进入／退出蓝牙配网或绑定，三击切换网络，长按 3 秒开关机。
- KEY1 已移除，TCA9554 P0 保持输入，未启用按键功能。
- 触摸：Touch_out1=GPIO16、Touch_out2=GPIO17。与参考工程一致使用直接模式、低电平按下；上电 2 秒内忽略校准变化，电平稳定 50 毫秒后确认边沿，同通道触发间隔为 300 毫秒，松手不触发。
- 摇动：LSM6DS3TR-C，I2C 地址 `0x6B`，通过加速度轮询检测摇晃并播放一轮眩晕动画；GPIO15 保持输入。
- 状态灯：GPIO42，随系统状态变化；与 LCD 背光使用独立 PWM 通道。
- 4G：ML307，MCU UART TX=GPIO4、RX=GPIO5，DTR 未连接。H2 的 `EN_4G` 未接 MCU，不作为电源控制脚。
- IO 扩展器：TCA9554，I2C SDA=GPIO6、SCL=GPIO7，地址 `0x20`；GPIO18 为中断输入；P6 高电平开启 4G 5 V 升压，P7 低电平开启屏幕电源。
- 电池：GPIO3 / ADC1_CH2，200kΩ / 100kΩ 分压，采样电压乘 3。GPIO41 检测 USB 供电，TCA9554 P3/P2 分别检测充电/充满（低电平有效）；USB 断开时忽略这两个状态脚，USB 供电时不标记放电。

## 网络切换

在 `config.h` 中设置 `DEFAULT_NETWORK_TYPE`：`1` 为 4G（当前默认值），`0` 为 Wi-Fi，修改后需重新编译烧录。该配置在 NVS 无网络记录时生效；已有 NVS `network/type` 记录时优先使用保存值（`1` 为 4G，`0` 为 Wi-Fi）。三击 KEY_ON 切换网络模式，保存选择、显示提示并重启生效。Wi-Fi 模式关闭 4G 升压。

## 双眼表情显示

使用参考工程的 `DualEyeDisplay` 和 `assets/animations/dual_eye.anim`。屏幕只显示动画，不启用小智原生文字、图标、emoji、聊天气泡或状态栏，也不向服务端声明字形推送能力。

资源包包含 14 组动画、2,882 个左右眼画面，尺寸为 128×128、目标帧率 25 FPS。播放器使用 RGB565 XOR 差分和 zlib 解压，按左右眼分别传输；每次 DMA 完成后才复用像素缓冲区。首帧完成后才打开双屏和背光，缺少或损坏资源时保持屏幕关闭。

普通表情支持平静（`calm`）、开心（`happy`）、惊讶（`surprised`）、生气（`angry`）、伤心（`sad`）、困倦（`sleepy`）、害羞（`shy`）、眩晕（`vertigo`）。对话协议的 `neutral` 映射为平静，`laughing` 等映射为开心，`crying` 映射为伤心，`thinking`／`confused`／`shocked` 映射为眩晕，其他未识别表情回退到平静。

- 开机播放一轮 `power_on`，之后循环普通表情。
- 手动蓝牙会话中，根据网络模式循环 `network_wifi` 或 `network4g`；退出、绑定完成或超时后恢复普通表情。
- 沿用电量不高于 0%、未充电且正在放电的条件，进入低电量时播放一轮 `battery`，不增加电池阈值或周期提醒。
- 触摸 1 播放一轮开心动画及短笑声，触摸 2 播放一轮生气动画及傲娇语音；连接对话、聆听、播报期间只播放动画，摇晃始终只播放眩晕动画。触摸音频直接使用参考工程的两个 OGG 文件。
- 一轮触摸或摇晃反应完成前忽略新的反应请求，结束后恢复当前应显示的动画。显示优先级为触摸／摇晃反应、低电量、开机、配网／绑定、普通表情。资源中的 `mute`、`unmute` 保留，不新增静音功能。

动画文件经现有 `build_default_assets.py --extra_files` 流程进入资源包，构建时一并打包和烧录。当前 `assets.bin` 仅包含 `dual_eye.anim`、`srmodels.bin` 和 `index.json`，没有原生字体和 emoji 文件。动画资源在开机初始化时加载，更新动画需重新烧录资源分区。

## 蓝牙配网与绑定

双击 KEY_ON 开启 180 秒蓝牙会话，再次双击退出。Wi-Fi 模式提供热点扫描、凭据提交与绑定；4G 模式只提供绑定，保持蜂窝联网，不启动 Wi-Fi。首次没有 Wi-Fi 凭据或后台重连超时时，等待用户双击进入会话，不自动开启热点或蓝牙。会话期间暂停语音对话和唤醒，退出后恢复。

蓝牙名称为 `MMXY-XXXX`，后四位为 Wi-Fi MAC 地址末两字节。ADV 包包含完整名称和 BluFi 服务 UUID `0xffff`；SCAN_RSP 包使用与 `twin-eye` 相同的 30 字节服务数据：类型 `0x01`、版本 `0x02`、字段标记 `0x07`、6 字节 Device-Id、16 字节 Client-Id、1 字节模式（`0x00` 仅绑定，`0x01` 配网并绑定）。两个 ID 与设备向云端发送的身份一致。

蓝牙断连后会在剩余会话时间内继续广播。Wi-Fi 连接成功仅表示配网完成，还需云端确认绑定；确认成功后自动关闭蓝牙。已绑定设备重新打开会话时不会立即退出。旧会话的 Wi-Fi 回调、过期或乱序的云端响应不会结束新会话。180 秒超时后关闭蓝牙，已提交的凭据仍可用于后台联网。

当前工程使用 ESP-IDF 6.0.2 的 PSA Crypto BluFi 安全协议，手机端须支持 `ffdhe3072`、`SHA-256` 和 `AES-CTR`；使用旧版 BluFi 加密流程的客户端需同步适配。

## OTA 与 MQTT 控制

默认 OTA 地址与 `twin-eye` 一致，为 `https://www.xinyhx.com/apimmxy/device/ota/`。构建配置和 Kconfig 默认值均使用该地址。

绑定／激活成功后，从 OTA 响应中的 `mqtt_control` 获取独立的设备管理通道配置，保存到 NVS `mqtt_ctrl`。它与语音对话的 `mqtt`／`websocket` 配置分别管理；4G 使用 MQTT 槽位 2，不占用语音 MQTT 的槽位 0。服务端配置示例：

```json
{
  "mqtt_control": {
    "endpoint": "broker.example.com:1883",
    "auth_url": "https://example.com/device/register",
    "keepalive": 120
  }
}
```

`endpoint` 格式为主机或 `主机:端口`，默认端口 1883，8883 使用 TLS。可选 `client_id`、`username` 为空时均使用设备 MAC；`keepalive` 限制在 60–65535 秒，未提供时为 120 秒。仅保存已知字段；缺少必需字段或字段类型不正确时不启动该通道。蓝牙绑定状态轮询只读激活状态，不覆盖运行中的通道配置。

认证时向 `auth_url` POST `{"deviceId":"AA:BB:CC:DD:EE:FF"}`。响应支持顶层或 `data` 内的 `token`、`expires`，其中 `expires` 为有效期秒数；若包含 `code`，必须为 `100000`。令牌作为 MQTT 密码，按认证地址缓存到 NVS `auth`；接近到期一小时以内、认证地址改变或连接被拒绝时重新认证，不在日志中输出令牌。

| Topic | 用途 | QoS / retain |
| --- | --- | --- |
| `device/<MAC>/cmd` | 下行控制命令 | 订阅 QoS 1 |
| `device/<MAC>/ack` | 命令执行结果 | QoS 1，不保留 |
| `device/<MAC>/telemetry` | 每次连接完成后的设备信息 | QoS 1，不保留 |
| `device/<MAC>/status` | 上下线状态及异常断线遗嘱 | QoS 1，保留 |

设备信息包含 `mac_address`、`uuid`、`version`、`imei`、`iccid`、`brightness`、`volume`、`battery_level`、`screen_timeout_minutes`。IMEI／ICCID 保持字符串以保留前导零，Wi-Fi 模式下为空字符串；无背光、音频或电池能力时，对应数值为 `null`。`screen_timeout_minutes` 为当前空闲熄屏时长（分钟），0 表示永不息屏。与参考工程一致，不增加固定周期上报；`device_info` 命令通过 ACK 的 `result` 返回当前信息。

命令示例：

```json
{"msgId":"volume-1","method":"set_volume","params":{"value":60}}
{"msgId":"screen-1","method":"set_screen_timeout","params":{"minutes":3}}
```

支持 `set_volume`、`set_brightness`、`set_screen_timeout`、`device_info`、`unbind`。音量／亮度数值截去小数并限制到 0–100；`set_screen_timeout` 的 `minutes` 必须是 0–1440 的整数，0 表示永不息屏；缺少参数、非数字、小数、越界和不支持的命令返回失败。ACK 保留 `msgId`、`method`，例如：

```json
{"msgId":"volume-1","method":"set_volume","result":{"volume":60},"status":"success"}
{"msgId":"screen-1","method":"set_screen_timeout","result":{"screen_timeout_minutes":3},"status":"success"}
{"msgId":"bad-1","method":"set_volume","status":"failed","reason":"invalid_params"}
```

上线确认后发布 `{"online":true,"deviceId":"<MAC>","reason":"connected","timestamp":<秒级时间>}`。正常关机、重启、升级、重置或解绑时先发布保留离线状态，并最多等待 PUBACK 3 秒；未确认时保留连接及遗嘱并重试，避免干净断开导致服务端继续保留在线状态。异常断电／掉线由 Broker 发布 `reason=connection_lost` 的离线遗嘱；遗嘱时间未知，因此 `timestamp=null`，本机时间尚未同步时也使用 `null`。关机／重启后台任务先等待控制工作结束，再关闭网络／重启；超时仍继续关机，由遗嘱补充离线状态。

HTTP 认证、AT 命令、发布和 PUBACK 等待均在独立工作任务执行。连接、订阅／上线确认、设备信息发布失败后每 15 秒重试；网络恢复后重新连接并上报，升级失败后恢复控制通道。工作队列、命令积压和 Wi-Fi 消息拼接均有长度限制；旧连接的命令不会跨连接执行。

远程 `unbind` 会关闭旧对话、清空播放与发送队列、使旧协议回调失效，持久删除 `auth`、`mqtt_ctrl`、`mqtt`、`websocket` 凭据，然后按当前网络进入蓝牙配网并绑定或仅绑定会话。先发送解绑 ACK，再发送离线状态。重新绑定确认后重新查询 OTA、初始化对话及控制通道；重复解绑不会关闭已经开启的蓝牙会话。

## 电源键与上下电

| 操作 | 行为 |
| --- | --- |
| 单击 | 切换对话；配网／绑定期间忽略 |
| 双击 | 按当前网络进入／退出蓝牙配网或绑定 |
| 三击 | 保存 Wi-Fi／4G 选择并重启 |
| 长按 3 秒 | 开机或关机 |

冷上电和深睡唤醒均检查按键是否持续按下 3 秒，提前松开会保持关机。软件重启直接启动，便于切换网络后自动恢复。开机长按必须先松开，再次长按才能触发关机，避免开机后立即关机。

关机停止蓝牙、网络重试、音频、触摸和 IMU，关闭背光和运行灯；隔离 SPI、音频及 4G 信号后，经 TCA9554 关闭 P6 的 4G 升压、拉高 P7 关闭屏幕，最后关闭 GPIO2 的外设电源并保持相关引脚。按键连续松开 100 毫秒后进入 GPIO8 高电平唤醒的深睡。软件关机为外设断电加 MCU 深睡，核心模组仍有供电。

## 空闲熄屏

默认 3 分钟无操作后熄屏：关闭双眼显示、背光淡出，动画任务同步停摆，不再周期唤醒 CPU。触摸、摇晃、按键或语音唤醒都会立即退出熄屏，先整帧重绘再恢复背光，避免闪出熄屏前的旧画面。熄屏不影响唤醒词监听和 MQTT 控制通道。

时长保存在 NVS `wifi/sleep_dim_min`（分钟），与网页端睡眠设置共用同一组键；0 表示永不息屏。`set_screen_timeout` 写入后立即生效，但不重启空闲计时——例如已静置 5 分钟的设备改成 3 分钟会立刻熄屏。该设置只熄屏，不自动关机，长按电源键 3 秒仍是唯一的关机方式。

底板接线详见 `docs/底板V0.2硬件接口速查.md` 及对应原理图、网表。屏幕及其他外设功能仍需实板验证。

## 构建

在固件仓库目录执行：

```sh
python scripts/build.py ai-dual-eyed-doll --name ai-dual-eyed-doll
```

手动配置时，在 `idf.py menuconfig` 选择“AI Dual-Eyed Doll (心域回响)”，关闭 Hotspot、开启 ESP-BluFi，并选择 Bluedroid。板级构建入口会自动设置这些选项及蓝牙内存配置。

本板型与参考工程一样使用 32 MB Flash、`partitions/v2/32m.csv` 分区表，并开启实验功能及超过 16 MB 地址范围的四线 Flash 缓存访问。这些选项与蓝牙配网、蓝牙内存和主任务栈配置已同步到 `sdkconfig.defaults.esp32s3`：目标为 ESP32-S3 且没有 `sdkconfig` 和 `build` 时，可直接点击“构建项目”生成配置并编译。已有 `sdkconfig` 不会被默认值自动覆盖，可通过上述板级构建入口重新生成。由于分区布局发生变化，需擦除后全量烧录引导程序、分区表、应用和资源。

## 验证

主机测试 `scripts/tests/test_doll_setup.py` 执行实际会话状态类和板级按键函数，覆盖超时、旧回调及乱序响应、短按取消开机、首次持续按压保护、单／双／三击路由和关机只触发一次。原有触摸及电池状态测试继续保留。

MQTT 专项主机测试执行实际控制逻辑、PUBACK／拼包处理、NVS 删除、解绑／重绑及升级失败恢复／重启流程，覆盖认证缓存、上下线确认、离线失败保留遗嘱、队列满时重试、设备信息、参数校验和旧连接回调隔离。OTA 地址测试覆盖旧官方地址迁移、自定义地址保留及无效地址回退。

ESP-IDF 6.0.2 的 `ai-dual-eyed-doll`（ESP32-S3、当前板型配置为 32 MB）构建通过。应用为 `build/xiaozhi.bin`，大小 2,650,224 字节，应用分区剩余 37%；资源为 `build/generated_assets.bin`，大小 6,096,621 字节，位于 `0xA00000` 的 16 MiB 资源分区内。最终 ELF 未包含原生 Noto、Material Symbols、普惠或 Font Awesome 字体数据符号。

双眼显示的 5 项主机测试通过，逐帧验证全部参考画面的解码结果、RGB565 发送顺序，并覆盖开机／配网／低电量状态、表情映射、损坏资源拒绝、DMA 超时保护及不同显示方式的字体能力声明。全量测试运行 156 项，与修改前 151 项相比保持相同的 18 个失败、57 个错误和 5 项跳过，无新增失败；既有问题主要为缺失的其他板型及 Windows 主机工具限制。

首次使用须同时烧录应用和资源分区，仅更新应用不会带入动画。当前构建的 `idf.py flash` 已包含两者。实板仍需核验左右眼对应、颜色和镜像、动画帧率、配网切换、低电量提示及关机后双屏关闭。

实板需核验手机扫描与身份解析、Wi-Fi 扫描及凭据连接、4G 绑定、云端确认后退出、再次双击及超时退出、长按关机后的外设电平和电流、松键与深睡唤醒。MQTT 尚需连接真实服务分别验证 Wi-Fi／4G 认证、上报与命令、网络中断重连、突然断电遗嘱、关机／重启离线确认和解绑后重绑；OTA 需核验真实服务响应与升级包兼容性。编译及主机测试不能替代这些硬件验证。
