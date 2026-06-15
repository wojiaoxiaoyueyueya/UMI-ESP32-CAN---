#include <ctype.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// ESP-IDF 6.0 推荐新的 esp_twai node API，但旧版 TWAI API 仍然可用。
// 本项目只使用一个 CAN 控制器，旧 API 更简洁；这里屏蔽官方弃用提示，避免 warning 被当成 error。
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include <driver/twai.h>
#pragma GCC diagnostic pop
#include <driver/uart.h>
#include <driver/usb_serial_jtag.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "GripperProtocolIdf.hpp"

namespace {

uint32_t motorId = gripper_idf::DEFAULT_MOTOR_ID;
gripper_idf::FeedbackState feedback;
char inputLine[160] = {};
size_t inputLen = 0;
bool canStarted = false;
int64_t lastInputUs = 0;
bool rxLogEnabled = false;
bool txLogEnabled = false;
uint32_t rxFrameCount = 0;
twai_message_t lastRxFrame = {};
bool hasLastRxFrame = false;
uint32_t lastAliveMs = 0;
bool serialByteLogEnabled = false;
bool aliveLogEnabled = false;
bool autoLearnFromFeedback = true;

char* nextToken(char*& cursor) {
    while (*cursor == ' ' || *cursor == '\t') ++cursor;
    if (*cursor == '\0') return nullptr;

    char* start = cursor;
    while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t') ++cursor;
    if (*cursor != '\0') {
        *cursor = '\0';
        ++cursor;
    }
    return start;
}

void toLower(char* text) {
    for (; *text; ++text) *text = static_cast<char>(tolower(*text));
}

uint32_t parseHexNumber(const char* text) {
    if (!text) return 0;
    return static_cast<uint32_t>(strtoul(text, nullptr, 16));
}

bool isHexDigit(char c) {
    return (c >= '0' && c <= '9') ||
           (c >= 'a' && c <= 'f') ||
           (c >= 'A' && c <= 'F');
}

bool decodeHexTextLine(const char* line, char* out, size_t outSize) {
    size_t outLen = 0;
    const char* p = line;
    bool decodedAny = false;

    while (*p != '\0') {
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '\0') break;

        if (!isHexDigit(p[0]) || !isHexDigit(p[1])) {
            return false;
        }
        if (p[2] != '\0' && p[2] != ' ' && p[2] != '\t') {
            return false;
        }

        char byteText[3] = {p[0], p[1], '\0'};
        uint8_t value = static_cast<uint8_t>(strtoul(byteText, nullptr, 16));
        if (value == '\r' || value == '\n') {
            break;
        }
        if (outLen + 1 >= outSize) {
            return false;
        }
        out[outLen++] = static_cast<char>(value);
        decodedAny = true;

        p += 2;
        while (*p == ' ' || *p == '\t') ++p;
    }

    out[outLen] = '\0';
    return decodedAny;
}

// 打印帮助信息：列出所有可用的串口命令及其详细说明
void printHelp() {
    printf("\ncan_transceiver serial commands:\n");
    
    // 基础帮助命令：显示所有可用命令列表
    printf("  help                         Show commands\n");
    
    // 状态查询命令：打印CAN总线状态和夹爪当前状态信息
    printf("  status                       Print CAN and gripper state\n");
    
    // 接收日志开关：开启/关闭实时打印接收到的CAN帧数据，用于调试观察总线数据
    printf("  rxlog on|off                 Enable or disable live RX frame printing\n");
    
    // 发送日志开关：开启/关闭打印发送的CAN帧数据，用于调试观察发送的数据
    printf("  txlog on|off                 Enable or disable TX frame printing\n");
    
    // 诊断日志开关：开启/关闭串口字节级日志和心跳日志，用于深度调试串口通信
    printf("  diag on|off                  Enable or disable serial byte and heartbeat logs\n");
    
    // 设置电机ID：设置目标电机的CAN ID，用于指定与哪个电机通信，示例：id 15 或 id 0x15
    printf("  id <hex>                     Set motor id, example: id 15\n");
    
    // 广播查询电机ID：发送广播帧查询总线上所有电机的ID，电机收到后会回复自己的ID
    printf("  query_id                     Broadcast query motor id\n");
    
    // 查询位置：发送查询命令获取电机当前位置角度
    printf("  query_pos                    Query position\n");
    
    // 查询速度：发送查询命令获取电机当前转速
    printf("  query_speed                  Query speed\n");
    
    // 查询电流：发送查询命令获取电机当前电流
    printf("  query_current                Query current\n");
    
    // 位置控制：控制电机转到指定角度(0-4500度)，可指定转速和电流限制，默认使用配置值
    printf("  pos <deg> [rpm] [amp]        Position control, 0~4500 deg\n");
    
    // 归一化位置控制：通过0-1的归一化值控制位置(0=完全打开,1=完全闭合)，自动映射到0-4500度范围
    printf("  norm <0..1> [rpm] [amp]      Position by normalized travel\n");
    
    // 完全打开夹爪：快捷命令，移动到0度位置(完全打开状态)
    printf("  open                         Move to 0 deg\n");
    
    // 完全闭合夹爪：快捷命令，移动到4500度位置(完全闭合状态)
    printf("  close                        Move to 4500 deg\n");
    
    // 速度控制：控制电机以指定转速运行，可设置电流限制，默认使用限制测试电流
    printf("  speed <rpm> [amp]            Speed control\n");
    
    // 电流控制：直接控制电机输出电流，用于力控模式
    printf("  current <amp>                Current control\n");
    
    // 清除错误：发送空位置帧清除电机错误状态，用于复位报警
    printf("  clear                        Clear error by sending empty position frame\n");
    
    // 广播停止命令：向所有电机发送紧急停止命令，所有电机会立即停止运行
    printf("  stop                         Broadcast stop command\n");
    
    // 刹车命令：发送刹车指令使电机保持当前位置，提供保持力矩
    printf("  halt                         Brake command\n");
    
    // 设置当前位置为零点：将电机当前位置设为新的零点(0度)，用于重新标定
    printf("  zero                         Set current position as zero\n");
    
    // 寻找零点：触发电机自动寻找机械零点的过程
    printf("  find_zero                    Find zero\n");
    
    // 低速限位测试：发送特定配置进行低速限位测试，用于检测机械限位
    printf("  min_limit                    Low-speed limit test\n");
    
    // 发送原始CAN帧：手动构造并发送标准CAN帧，id为十六进制，b0-b7为数据字节(十六进制)
    printf("  raw <id> <b0> ... <b7>       Send raw standard CAN frame, bytes are hex\n");
    
    // tx命令：与raw命令功能完全相同，是raw的别名，用于兼容习惯
    printf("  tx  <id> <b0> ... <b7>       Same as raw\n\n");
}

void printFrame(const char* tag, const twai_message_t& msg) {
    printf("%s ID=0x%03lX DLC=%u DATA=", tag,
           static_cast<unsigned long>(msg.identifier),
           msg.data_length_code);
    for (int i = 0; i < msg.data_length_code; ++i) {
        printf("%02X", msg.data[i]);
        if (i + 1 < msg.data_length_code) printf(" ");
    }
    printf("\n");
}

bool sendFrame(uint32_t id, const uint8_t* data, uint8_t len) {
    if (!canStarted) {
        printf("[TX] failed: CAN is not started\n");
        return false;
    }
    if (len > 8) len = 8;

    twai_message_t msg = {};
    msg.identifier = id;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);

    esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        printf("[TX] failed: err=%d ID=0x%03lX\n", err, static_cast<unsigned long>(id));
        return false;
    }

    if (txLogEnabled) {
        printFrame("[TX]", msg);
    } else {
        printf("[TX] ok ID=0x%03lX DLC=%u\n",
               static_cast<unsigned long>(msg.identifier),
               msg.data_length_code);
    }
    return true;
}

void sendConfig(uint8_t command) {
    uint8_t data[4] = {
        static_cast<uint8_t>(motorId >> 8),
        static_cast<uint8_t>(motorId & 0xFF),
        0x00,
        command
    };
    sendFrame(gripper_idf::CONFIG_CAN_ID, data, 4);
}

void sendQueryMotorId() {
    uint8_t data[4] = {0xFF, 0xFF, 0x00, 0x82};
    sendFrame(gripper_idf::CONFIG_CAN_ID, data, 4);
}

void sendPosition(float deg,
                  float rpm = gripper_idf::DEFAULT_SPEED_RPM,
                  float amp = gripper_idf::DEFAULT_CURRENT_A) {
    uint8_t data[8] = {};
    gripper_idf::packPositionControl(deg, rpm, amp, data);
    sendFrame(motorId, data, 8);
}

void sendSpeed(float rpm, float amp = gripper_idf::LIMIT_TEST_CURRENT_A) {
    uint8_t data[7] = {};
    gripper_idf::packSpeedControl(rpm, amp, data);
    sendFrame(motorId, data, 7);
}

void sendCurrent(float amp) {
    uint8_t data[3] = {};
    gripper_idf::packCurrentControl(amp, data);
    sendFrame(motorId, data, 3);
}

void sendHalt() {
    uint8_t data[3] = {};
    data[0] = (0x03 << 5) | (0x03 << 2);
    sendFrame(motorId, data, 3);
}

void sendClearError() {
    uint8_t data[8] = {};
    data[0] = 0x01 << 5;
    sendFrame(motorId, data, 8);
}

void sendQuery(uint8_t code) {
    uint8_t data[2] = {static_cast<uint8_t>(0x07 << 5), code};
    sendFrame(motorId, data, 2);
}

void printStatus() {
    twai_status_info_t status = {};
    if (canStarted) {
        twai_get_status_info(&status);
    }

    printf("[CAN] started=%d state=%d tx_error=%lu rx_error=%lu msgs_to_rx=%lu msgs_to_tx=%lu bus_error=%lu\n",
           canStarted ? 1 : 0,
           canStarted ? status.state : -1,
           static_cast<unsigned long>(canStarted ? status.tx_error_counter : 0),
           static_cast<unsigned long>(canStarted ? status.rx_error_counter : 0),
           static_cast<unsigned long>(canStarted ? status.msgs_to_rx : 0),
           static_cast<unsigned long>(canStarted ? status.msgs_to_tx : 0),
           static_cast<unsigned long>(canStarted ? status.bus_error_count : 0));
    printf("[LOG] rxlog=%d txlog=%d diag=%d total_rx=%lu\n",
           rxLogEnabled ? 1 : 0,
           txLogEnabled ? 1 : 0,
           aliveLogEnabled ? 1 : 0,
           static_cast<unsigned long>(rxFrameCount));
    if (hasLastRxFrame) {
        printFrame("[LAST_RX]", lastRxFrame);
    }
    printf("[GRIPPER] id=0x%03lX has=%d pos=%.2fdeg vel=%.2frpm current=%.2fA motorT=%.1fC mosT=%.1fC err=0x%02X age=%lums\n",
           static_cast<unsigned long>(motorId),
           feedback.hasData ? 1 : 0,
           feedback.positionDeg,
           feedback.velocityRpm,
           feedback.currentA,
           feedback.motorTempC,
           feedback.mosTempC,
           feedback.errorCode,
           feedback.hasData ? static_cast<unsigned long>(gripper_idf::millis() - feedback.lastUpdateMs) : 0UL);
}

void handleRawCommand(char*& cursor) {
    char* idText = nextToken(cursor);
    if (!idText) {
        printf("usage: raw <id> <b0> ... <b7>\n");
        return;
    }

    uint32_t id = parseHexNumber(idText);
    uint8_t bytes[8] = {};
    uint8_t len = 0;
    while (len < 8) {
        char* b = nextToken(cursor);
        if (!b) break;
        bytes[len++] = static_cast<uint8_t>(parseHexNumber(b));
    }

    sendFrame(id, bytes, len);
}

void handleCommand(char* line) {
    char decodedLine[160] = {};
    if (decodeHexTextLine(line, decodedLine, sizeof(decodedLine))) {
        printf("[CMD-HEX] %s -> %s\n", line, decodedLine);
        line = decodedLine;
    } else {
        printf("[CMD] %s\n", line);
    }

    char* cursor = line;
    char* cmd = nextToken(cursor);
    if (!cmd) return;
    toLower(cmd);

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        printHelp();
    } else if (strcmp(cmd, "status") == 0) {
        printStatus();
    } else if (strcmp(cmd, "rxlog") == 0) {
        char* mode = nextToken(cursor);
        if (!mode) {
            printf("rxlog is %s\n", rxLogEnabled ? "on" : "off");
            return;
        }
        toLower(mode);
        if (strcmp(mode, "on") == 0 || strcmp(mode, "1") == 0) {
            rxLogEnabled = true;
            printf("rxlog on\n");
        } else if (strcmp(mode, "off") == 0 || strcmp(mode, "0") == 0) {
            rxLogEnabled = false;
            printf("rxlog off\n");
        } else {
            printf("usage: rxlog on|off\n");
        }
    } else if (strcmp(cmd, "txlog") == 0) {
        char* mode = nextToken(cursor);
        if (!mode) {
            printf("txlog is %s\n", txLogEnabled ? "on" : "off");
            return;
        }
        toLower(mode);
        if (strcmp(mode, "on") == 0 || strcmp(mode, "1") == 0) {
            txLogEnabled = true;
            printf("txlog on\n");
        } else if (strcmp(mode, "off") == 0 || strcmp(mode, "0") == 0) {
            txLogEnabled = false;
            printf("txlog off\n");
        } else {
            printf("usage: txlog on|off\n");
        }
    } else if (strcmp(cmd, "diag") == 0) {
        char* mode = nextToken(cursor);
        if (!mode) {
            printf("diag is %s\n", aliveLogEnabled ? "on" : "off");
            return;
        }
        toLower(mode);
        if (strcmp(mode, "on") == 0 || strcmp(mode, "1") == 0) {
            aliveLogEnabled = true;
            serialByteLogEnabled = true;
            printf("diag on\n");
        } else if (strcmp(mode, "off") == 0 || strcmp(mode, "0") == 0) {
            aliveLogEnabled = false;
            serialByteLogEnabled = false;
            printf("diag off\n");
        } else {
            printf("usage: diag on|off\n");
        }
    } else if (strcmp(cmd, "id") == 0) {
        char* idText = nextToken(cursor);
        if (!idText) {
            printf("usage: id <hex>, example: id 15 or id 0x15\n");
            return;
        }
        motorId = parseHexNumber(idText);
        feedback.motorId = motorId;
        autoLearnFromFeedback = false;
        printf("motor id set to 0x%03lX\n", static_cast<unsigned long>(motorId));
    } else if (strcmp(cmd, "query_id") == 0) {
        sendQueryMotorId();
    } else if (strcmp(cmd, "pos") == 0) {
        char* degText = nextToken(cursor);
        char* rpmText = nextToken(cursor);
        char* ampText = nextToken(cursor);
        if (!degText) {
            printf("usage: pos <deg> [rpm] [amp]\n");
            return;
        }
        sendPosition(static_cast<float>(atof(degText)),
                     rpmText ? static_cast<float>(atof(rpmText)) : gripper_idf::DEFAULT_SPEED_RPM,
                     ampText ? static_cast<float>(atof(ampText)) : gripper_idf::DEFAULT_CURRENT_A);
    } else if (strcmp(cmd, "norm") == 0) {
        char* normText = nextToken(cursor);
        char* rpmText = nextToken(cursor);
        char* ampText = nextToken(cursor);
        if (!normText) {
            printf("usage: norm <0..1> [rpm] [amp]\n");
            return;
        }
        float norm = static_cast<float>(atof(normText));
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        sendPosition(norm * gripper_idf::SAFE_TRAVEL_DEG,
                     rpmText ? static_cast<float>(atof(rpmText)) : gripper_idf::DEFAULT_SPEED_RPM,
                     ampText ? static_cast<float>(atof(ampText)) : gripper_idf::DEFAULT_CURRENT_A);
    } else if (strcmp(cmd, "open") == 0) {
        sendPosition(0.0f);
    } else if (strcmp(cmd, "close") == 0) {
        sendPosition(gripper_idf::SAFE_TRAVEL_DEG);
    } else if (strcmp(cmd, "speed") == 0) {
        char* rpmText = nextToken(cursor);
        char* ampText = nextToken(cursor);
        if (!rpmText) {
            printf("usage: speed <rpm> [amp]\n");
            return;
        }
        sendSpeed(static_cast<float>(atof(rpmText)),
                  ampText ? static_cast<float>(atof(ampText)) : gripper_idf::LIMIT_TEST_CURRENT_A);
    } else if (strcmp(cmd, "current") == 0) {
        char* ampText = nextToken(cursor);
        if (!ampText) {
            printf("usage: current <amp>\n");
            return;
        }
        sendCurrent(static_cast<float>(atof(ampText)));
    } else if (strcmp(cmd, "clear") == 0) {
        sendClearError();
    } else if (strcmp(cmd, "stop") == 0) {
        sendConfig(0xFF);
    } else if (strcmp(cmd, "halt") == 0) {
        sendHalt();
    } else if (strcmp(cmd, "zero") == 0) {
        sendConfig(0x03);
    } else if (strcmp(cmd, "find_zero") == 0) {
        sendConfig(0x10);
    } else if (strcmp(cmd, "query_pos") == 0) {
        sendQuery(0x01);
    } else if (strcmp(cmd, "query_speed") == 0) {
        sendQuery(0x02);
    } else if (strcmp(cmd, "query_current") == 0) {
        sendQuery(0x03);
    } else if (strcmp(cmd, "min_limit") == 0) {
        uint8_t data[7] = {0x40, 0x41, 0x20, 0x00, 0x00, 0x00, 0x32};
        sendFrame(motorId, data, 7);
    } else if (strcmp(cmd, "raw") == 0 || strcmp(cmd, "tx") == 0) {
        handleRawCommand(cursor);
    } else {
        printf("unknown command: %s\n", cmd);
        printHelp();
    }
}

bool setupCan() {
    twai_general_config_t generalConfig = TWAI_GENERAL_CONFIG_DEFAULT(
        gripper_idf::CAN_TX_GPIO,
        gripper_idf::CAN_RX_GPIO,
        TWAI_MODE_NORMAL
    );
    generalConfig.tx_queue_len = 16;
    generalConfig.rx_queue_len = 32;

    twai_timing_config_t timingConfig = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t filterConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&generalConfig, &timingConfig, &filterConfig);
    if (err != ESP_OK) {
        printf("twai_driver_install failed: %d\n", err);
        return false;
    }

    err = twai_start();
    if (err != ESP_OK) {
        printf("twai_start failed: %d\n", err);
        return false;
    }

    printf("CAN ready: bitrate=%lu tx_gpio=%d rx_gpio=%d default_motor_id=0x%03lX\n",
           static_cast<unsigned long>(gripper_idf::CAN_BITRATE),
           static_cast<int>(gripper_idf::CAN_TX_GPIO),
           static_cast<int>(gripper_idf::CAN_RX_GPIO),
           static_cast<unsigned long>(motorId));
    return true;
}

void receiveCan() {
    twai_message_t msg = {};
    while (twai_receive(&msg, 0) == ESP_OK) {
        lastRxFrame = msg;
        hasLastRxFrame = true;
        ++rxFrameCount;
        if (rxLogEnabled) {
            printFrame("[RX]", msg);
        }

        if (msg.identifier == gripper_idf::CONFIG_CAN_ID && msg.data_length_code >= 5 &&
            msg.data[0] == 0xFF && msg.data[1] == 0xFF && msg.data[2] == 0x01 && msg.data[3] != 0x80) {
            uint32_t detectedId = (static_cast<uint32_t>(msg.data[3]) << 8) | msg.data[4];
            if (detectedId >= 1 && detectedId <= 0x7FE) {
                motorId = detectedId;
                feedback.motorId = motorId;
                autoLearnFromFeedback = false;
                printf("[AUTO] detected motor id: 0x%03lX\n", static_cast<unsigned long>(motorId));
            }
        } else if (msg.identifier >= 1 && msg.identifier <= 0x7FE && msg.data_length_code >= 2) {
            if (msg.identifier != motorId) {
                if (!autoLearnFromFeedback || feedback.hasData) {
                    continue;
                }
                motorId = msg.identifier;
                feedback.motorId = motorId;
                autoLearnFromFeedback = false;
                printf("[AUTO] learned motor id from feedback: 0x%03lX\n", static_cast<unsigned long>(motorId));
            }
            gripper_idf::parseFeedback(msg, feedback);
        }
    }
}

void executeBufferedCommand() {
    inputLine[inputLen] = '\0';
    if (inputLen > 0) handleCommand(inputLine);
    inputLen = 0;
    lastInputUs = 0;
}

void appendSerialByte(uint8_t byte) {
    if (serialByteLogEnabled) {
        printf("[SERIAL_RX] 0x%02X\n", byte);
    }

    // 串口助手有的发 LF，有的发 CRLF；两种换行都作为一条命令结束。
    if (byte == '\r' || byte == '\n') {
        executeBufferedCommand();
        return;
    }

    // 忽略退格键，避免串口助手本地编辑时把控制字符塞进命令。
    if (byte == '\b' || byte == 0x7F) return;

    if (inputLen + 1 < sizeof(inputLine)) {
        inputLine[inputLen++] = static_cast<char>(byte);
        lastInputUs = esp_timer_get_time();
    } else {
        printf("[SERIAL] command too long, cleared\n");
        inputLen = 0;
        lastInputUs = 0;
    }
}

void handleSerialInput() {
    uint8_t buffer[64] = {};

    // 同时监听 UART0 和 ESP32-S3 原生 USB Serial/JTAG，避免开发板 USB 口类型不一致导致只能看日志、不能输入。
    int len = uart_read_bytes(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM), buffer, sizeof(buffer), 0);
    for (int i = 0; i < len; ++i) {
        appendSerialByte(buffer[i]);
    }

    int usbLen = usb_serial_jtag_read_bytes(buffer, sizeof(buffer), 0);
    for (int i = 0; i < usbLen; ++i) {
        appendSerialByte(buffer[i]);
    }

    // 有些串口工具只发送文本、不追加换行；短暂停顿后自动执行这一行命令。
    if (inputLen > 0 && lastInputUs > 0 && esp_timer_get_time() - lastInputUs > 300000) {
        executeBufferedCommand();
    }
}

void setupSerial() {
    setvbuf(stdin, nullptr, _IONBF, 0);
    setvbuf(stdout, nullptr, _IONBF, 0);

    if (!uart_is_driver_installed(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM))) {
        const uart_config_t uartConfig = {
            .baud_rate = CONFIG_ESP_CONSOLE_UART_BAUDRATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = 0,
            .source_clk = UART_SCLK_DEFAULT,
            .flags = {},
        };
        ESP_ERROR_CHECK(uart_driver_install(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM),
                                            2048, 0, 0, nullptr, 0));
        ESP_ERROR_CHECK(uart_param_config(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM), &uartConfig));
        ESP_ERROR_CHECK(uart_set_pin(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM),
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE));
    }

    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t usbConfig = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        esp_err_t usbErr = usb_serial_jtag_driver_install(&usbConfig);
        if (usbErr != ESP_OK) {
            printf("[USB_SERIAL_JTAG] driver install failed: %d\n", usbErr);
        }
    }

    // 命令解析直接读取 UART/USB 驱动，避免 VFS/stdin 在不同串口工具下行为不一致。
    fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
}

void printAliveIfNeeded() {
    if (!aliveLogEnabled) return;

    uint32_t now = gripper_idf::millis();
    if (now - lastAliveMs >= 2000) {
        lastAliveMs = now;
        printf("[ALIVE] can=%d rx=%lu input_len=%u usb=%d\n",
               canStarted ? 1 : 0,
               static_cast<unsigned long>(rxFrameCount),
               static_cast<unsigned>(inputLen),
               usb_serial_jtag_is_connected() ? 1 : 0);
    }
}

} // namespace

extern "C" void app_main(void) {
    setupSerial();

    printf("\nESP32-S3 CAN serial controller for electric gripper\n");
    printf("APP BUILD: %s %s\n", __DATE__, __TIME__);
    printf("The board will not move the gripper automatically. Send serial commands to transmit CAN frames.\n");
    printf("Type 'help' for commands. Live RX/TX/diagnostic logs are off by default.\n");

    canStarted = setupCan();

    while (true) {
        receiveCan();
        handleSerialInput();
        printAliveIfNeeded();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}
