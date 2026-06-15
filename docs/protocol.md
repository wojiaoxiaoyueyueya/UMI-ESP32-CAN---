# 电动夹爪 CAN 协议摘要

## 总线参数

- 帧类型：标准 CAN 帧。
- 波特率：1Mbps。
- 默认电机 ID：`0x15`。
- 配置广播 ID：`0x7FF`。
- 行程范围：`0~4500°`。

## 位置控制

位置控制帧发送到电机 ID，长度为 8 字节。

参数：

- `positionDeg`：目标位置，单位为度，范围 `0~4500`。
- `speedRpm`：速度，单位为 rpm。
- `currentLimitA`：电流限制，单位为 A。

打包逻辑与原 Windows 项目 `ElectricGripper::sendPositionControl` 保持一致：

- `Byte0[7:5] = 0x01` 表示位置控制模式。
- 目标位置使用 `float32` 的 bit 数据拆入 `Byte0~Byte4`。
- 速度编码为 `rpm * 10`。
- 电流编码为 `A * 10`。
- `returnType = 1`，请求返回位置、速度、电流和温度。

## 配置命令

配置命令发送到 `0x7FF`，长度通常为 4 字节：

```text
Byte0 = motorId high
Byte1 = motorId low
Byte2 = 0x00
Byte3 = command
```

常用命令：

| 功能 | 数据 |
| --- | --- |
| 设置当前点为零点 | `<idH> <idL> 00 03` |
| 查找零点 | `<idH> <idL> 00 10` |
| 停止 | `<idH> <idL> 00 FF` |
| 查询电机 ID | `FF FF 00 82` |

## 反馈解析

反馈帧通常使用电机 ID。

`Byte0[7:5]` 为反馈类型：

- `1`：位置、速度、电流、电机温度、MOS 温度。
- `2`：位置、电流、电机温度。
- `3`：速度、电流、电机温度。

当前项目会打印原始 CAN 帧，同时把位置、速度、电流和温度解析到 `FeedbackState`。
