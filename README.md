# UMI ESP32-S3 CAN 电动夹爪控制

这个项目用于把原来依赖 **广成科技 GCAN/USBCAN CAN 盒** 的电动夹爪控制方式，扩展为 **ESP32-S3 + CAN 收发器模块** 的嵌入式控制方式。这样在数据采集平台之外，也可以用一块 ESP32-S3 通过串口命令或网页控制台直接控制 UMI 电动夹爪。

原数据采集平台里，电动夹爪通过广成科技 CAN 盒接入电脑；本项目保留同一套 CAN 协议，把 CAN 盒替换为 ESP32-S3 内置 TWAI/CAN 控制器 + 外部 CAN 收发器，从而提高硬件适配的多样性。

## 项目功能

- ESP32-S3 串口转 CAN 控制电动夹爪。
- 兼容原 GCAN 版本使用的 CAN 协议。
- 支持位置、速度、电流、清错、停止、刹车、找零、查询等命令。
- 支持发送原始 CAN 帧，方便继续调试协议。
- 支持自动识别电机 ID，默认 ID 为 `0x15`。
- 默认低噪声串口输出，避免 RX 日志刷屏。
- 提供 `web/control.html` 可视化控制页面，可通过浏览器 Web Serial 连接 CH340 串口。

## 硬件

- 主控：ESP32-S3 开发板。
- CAN 收发器模块：野火小智 CAN 收发器模块，收发器芯片 `SIT1042AQT/3`。
- 电动夹爪：使用原 UMI 数据采集平台中的 CANMIT 电动夹爪协议。
- CAN 波特率：`1Mbps`。
- 默认电机 ID：`0x15`。
- 配置广播 ID：`0x7FF`。

## 接线

当前固件使用下面这组 CAN 引脚：

| ESP32-S3 | CAN 收发器模块 |
| --- | --- |
| GPIO4 | TXD / CTX |
| GPIO5 | RXD / CRX |
| GND | GND |
| 5V | VCC |

CAN 总线侧：

| CAN 收发器模块 | 电动夹爪 |
| --- | --- |
| CANH | CANH |
| CANL | CANL |
| GND | 夹爪电源 GND |

注意事项：

- ESP32-S3、CAN 模块、夹爪电源需要共地。
- 野火 CAN 模块自带 `120Ω` 终端电阻拨码开关，单夹爪调试时建议先拨到 `ON`。
- 如果总线不通，优先检查 CANH/CANL、共地、终端电阻、夹爪供电。
- 这个项目使用的是 CAN 收发器模块，不是 MCP2515 SPI CAN 模块。

## 目录结构

```text
can_transceiver/
├─ CMakeLists.txt
├─ main/
│  ├─ CMakeLists.txt
│  └─ main.cpp
├─ include/
│  └─ GripperProtocolIdf.hpp
├─ docs/
│  ├─ protocol.md
│  └─ wiring.md
├─ web/
│  └─ control.html
├─ sdkconfig.defaults
├─ sdkconfig
└─ README.md
```

## 编译与烧录

本项目使用 ESP-IDF，目标芯片为 `esp32s3`。

如果你的 ESP-IDF 安装在本机常用路径，可以使用：

```powershell
$env:IDF_TOOLS_PATH='C:\Espressif'
. D:\Espressif\esp-idf-v6.0.1-copy\export.ps1
idf.py set-target esp32s3
idf.py build
idf.py -p COM8 flash monitor
```

把 `COM8` 改成设备管理器里 CH340 对应的串口号。

## 串口测试流程

连接 CH340 串口后，波特率使用 `115200`。

先测试串口：

```text
help
status
```

再测试 CAN：

```text
rxlog on
query_id
query_pos
status
```

正常情况下可以看到类似：

```text
[RX] ID=0x7FF DLC=5 DATA=FF FF 01 00 15
[AUTO] detected motor id: 0x015
[RX] ID=0x015 DLC=6 DATA=A0 01 ...
```

如果 `status` 中看到：

```text
tx_error=0 rx_error=0 bus_error=0 total_rx>0
```

说明 CAN 通信正常。

## 串口命令

基础命令：

```text
help
status
rxlog on
rxlog off
txlog on
txlog off
diag on
diag off
```

ID 和查询：

```text
id 15
query_id
query_pos
query_speed
query_current
```

位置控制：

```text
open
close
pos 100
pos 1000 25 5
pos 2250 50 4
pos 4500 50 4
norm 0
norm 0.5
norm 1
```

`pos <deg> [rpm] [amp]` 中：

- `deg` 是目标位置，范围建议 `0~4500`。
- `rpm` 是位置运动过程中的速度上限。
- `amp` 是位置运动过程中的电流上限。

速度控制：

```text
speed 5 2
speed -5 2
speed 0
```

电流控制：

```text
current 0.2
current 0.5
current 0
```

安全和零点：

```text
clear
stop
halt
zero
find_zero
```

原始 CAN 帧：

```text
raw 7FF FF FF 00 82
tx 15 E0 01
```

## 三种控制模式

### 位置控制

位置控制的目标是到达某个位置：

```text
pos 1000 25 5
```

含义是运动到 `1000 deg`，速度不超过 `25 rpm`，电流不超过 `5 A`。这里的速度和电流是限制条件，不是主目标。日常开合夹爪建议优先使用位置控制。

### 速度控制

速度控制的目标是持续按照某个速度运动：

```text
speed 5 2
```

含义是以 `5 rpm` 运动，电流不超过 `2 A`。速度控制不会自动到某个位置停止，需要再发送 `speed 0`、`stop` 或 `halt`。

### 电流控制

电流控制的目标是直接输出电流/力矩：

```text
current 0.5
```

电流控制不包含目标位置和速度限制，空载时可能动作很快，需要从小电流开始测试。

## Web 控制台

项目提供了一个本地网页控制台：

```text
web/control.html
```

可以直接用 Chrome 或 Edge 打开，也可以启动本地静态服务：

```powershell
python -m http.server 8088
```

然后访问：

```text
http://127.0.0.1:8088/web/control.html
```

页面通过 Web Serial API 连接 CH340 串口，可视化发送 `open`、`close`、`pos`、`query`、`status` 等命令，并显示 RX/TX 日志和夹爪状态。

## 与原 GCAN 平台的关系

原数据采集平台使用广成科技 CAN 盒，初始化参数为：

```text
Timing0 = 0x00
Timing1 = 0x14
CAN bitrate = 1Mbps
motorId = 0x15
configId = 0x7FF
```

本项目复用了同样的协议帧：

- `query_id`：`ID=0x7FF DATA=FF FF 00 82`
- `query_pos`：`ID=0x015 DATA=E0 01`
- 位置控制、速度控制、电流控制的打包方式与原 `ElectricGripper.cpp` 保持一致。

因此它可以作为原 CAN 盒控制链路的 ESP32-S3 适配版本。

## 调试建议

1. 先确认串口通：`help`、`status`。
2. 再确认 CAN 通：`rxlog on`、`query_id`、`query_pos`。
3. 第一次运动不要直接大行程，先试：

```text
pos 100 25 2
query_pos
status
```

4. 确认方向和机械空间后，再测试 `open`、`close`。
5. 速度控制和电流控制需要谨慎使用，测试后及时发送 `speed 0`、`current 0`、`stop` 或 `halt`。
