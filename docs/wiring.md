# 接线说明

## ESP32-S3 到 CAN 模块

项目默认使用：

- `GPIO36`：CAN_TX。
- `GPIO37`：CAN_RX。

如果 CAN 模块丝印是 `TXD/RXD` 或 `CTX/CRX`，通常这样接：

```text
ESP32-S3 GPIO36 CAN_TX  -> 模块 TXD / CTX
ESP32-S3 GPIO37 CAN_RX  -> 模块 RXD / CRX
ESP32-S3 3V3            -> 模块 VIO
ESP32-S3 GND            -> 模块 GND
```

如果 CAN 模块丝印是普通串口风格 `TX/RX`，有些模块需要交叉：

```text
ESP32-S3 GPIO36 CAN_TX  -> 模块 RX
ESP32-S3 GPIO37 CAN_RX  -> 模块 TX
ESP32-S3 3V3            -> 模块 VIO
ESP32-S3 GND            -> 模块 GND
```

如果上电后一直没有 CAN 反馈，可以先互换 GPIO36/GPIO37 到模块 TX/RX 的接线。

## VIO 是什么

`VIO` 通常是逻辑电平参考脚。

ESP32-S3 是 3.3V IO，所以 `VIO` 通常接 ESP32-S3 的 `3V3`。

如果模块还有 `VCC` 或 `5V`，请按模块说明供电。常见情况是：

- `VCC` 接 5V，给 CAN 收发器芯片供电。
- `VIO` 接 3.3V，给逻辑电平参考。

不要把 ESP32-S3 的 IO 直接接到 5V 逻辑信号上。

## CANH/CANL/GND

```text
模块 CANH -> 夹爪 CANH
模块 CANL -> 夹爪 CANL
模块 GND  -> 夹爪控制电源 GND，建议共地
```

CAN 的主要信号是 CANH/CANL 差分信号，但共地可以减少共模干扰，实际调试时建议接上。

## 终端电阻

CAN 总线两端通常需要 120 欧终端电阻。

如果只有 ESP32-S3 CAN 模块和一个电动夹爪，通常总线两端各一个 120 欧。很多模块或设备内部可能已经带了终端电阻，调试前可以用万用表量 CANH/CANL 之间的电阻：

- 接近 60 欧：两端终端电阻都在。
- 接近 120 欧：只有一端终端电阻。
- 很大或开路：没有终端电阻。
