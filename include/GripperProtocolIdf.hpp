#pragma once

#include <stdint.h>
#include <string.h>
#include <driver/gpio.h>
#include <driver/twai.h>
#include <esp_timer.h>

// ESP-IDF native version of the electric gripper CAN protocol.
namespace gripper_idf {

static constexpr gpio_num_t CAN_TX_GPIO = GPIO_NUM_4;
static constexpr gpio_num_t CAN_RX_GPIO = GPIO_NUM_5;
static constexpr uint32_t CAN_BITRATE = 1000000;
static constexpr uint32_t DEFAULT_MOTOR_ID = 0x15;
static constexpr uint32_t CONFIG_CAN_ID = 0x7FF;
static constexpr float SAFE_TRAVEL_DEG = 4500.0f;
static constexpr float DEFAULT_SPEED_RPM = 200.0f;
static constexpr float DEFAULT_CURRENT_A = 4.0f;
static constexpr float LIMIT_TEST_CURRENT_A = 5.0f;

struct FeedbackState {
    bool hasData = false;
    bool motorEnabled = false;
    uint32_t motorId = DEFAULT_MOTOR_ID;
    float positionDeg = 0.0f;
    float positionRad = 0.0f;
    float velocityRpm = 0.0f;
    float currentA = 0.0f;
    float motorTempC = 0.0f;
    float mosTempC = 0.0f;
    uint8_t errorCode = 0;
    uint8_t raw[8] = {};
    uint8_t rawLen = 0;
    uint32_t lastUpdateMs = 0;
};

inline uint32_t millis() {
    return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
}

inline void packPositionControl(float positionDeg,
                                float speedRpm,
                                float currentLimitA,
                                uint8_t out[8]) {
    if (positionDeg < 0.0f) positionDeg = 0.0f;
    if (positionDeg > SAFE_TRAVEL_DEG) positionDeg = SAFE_TRAVEL_DEG;
    if (speedRpm < 0.0f) speedRpm = 0.0f;
    if (currentLimitA < 0.0f) currentLimitA = 0.0f;

    uint32_t posBits = 0;
    memcpy(&posBits, &positionDeg, sizeof(posBits));

    uint16_t speedCode = static_cast<uint16_t>(speedRpm * 10.0f);
    if (speedCode > 0x7FFF) speedCode = 0x7FFF;

    uint16_t currentCode = static_cast<uint16_t>(currentLimitA * 10.0f);
    if (currentCode > 0x0FFF) currentCode = 0x0FFF;

    const uint8_t returnType = 1;
    out[0] = (0x01 << 5) | ((posBits >> 27) & 0x1F);
    out[1] = (posBits >> 19) & 0xFF;
    out[2] = (posBits >> 11) & 0xFF;
    out[3] = (posBits >> 3) & 0xFF;
    out[4] = ((posBits & 0x07) << 5) | ((speedCode >> 10) & 0x1F);
    out[5] = (speedCode >> 2) & 0xFF;
    out[6] = ((speedCode & 0x03) << 6) | ((currentCode >> 6) & 0x3F);
    out[7] = ((currentCode & 0x3F) << 2) | (returnType & 0x03);
}

inline void packSpeedControl(float speedRpm, float currentLimitA, uint8_t out[7]) {
    uint32_t speedBits = 0;
    memcpy(&speedBits, &speedRpm, sizeof(speedBits));

    uint16_t currentCode = static_cast<uint16_t>(currentLimitA * 10.0f);
    const uint8_t reserveState = 0;
    const uint8_t returnType = 1;

    out[0] = (0x02 << 5) | (reserveState << 2) | returnType;
    out[1] = (speedBits >> 24) & 0xFF;
    out[2] = (speedBits >> 16) & 0xFF;
    out[3] = (speedBits >> 8) & 0xFF;
    out[4] = speedBits & 0xFF;
    out[5] = (currentCode >> 8) & 0xFF;
    out[6] = currentCode & 0xFF;
}

inline void packCurrentControl(float currentA, uint8_t out[3]) {
    int16_t currentCode = static_cast<int16_t>(currentA * 100.0f);
    const uint8_t reserveState = 0;
    const uint8_t returnType = 1;

    out[0] = (0x03 << 5) | (reserveState << 2) | returnType;
    out[1] = (currentCode >> 8) & 0xFF;
    out[2] = currentCode & 0xFF;
}

inline bool parseFeedback(const twai_message_t& frame, FeedbackState& state) {
    if (frame.data_length_code < 2) return false;

    const uint8_t returnType = (frame.data[0] >> 5) & 0x07;
    const uint8_t errorMsg = static_cast<uint8_t>((frame.data[0] & 0x1F) << 3);

    state.rawLen = frame.data_length_code > 8 ? 8 : frame.data_length_code;
    memcpy(state.raw, frame.data, state.rawLen);
    state.errorCode = errorMsg;
    state.motorId = frame.identifier;
    state.lastUpdateMs = millis();
    state.motorEnabled = returnType > 0;

    constexpr float PI_VALUE = 3.14159265358979f;

    if (returnType == 1 && frame.data_length_code >= 8) {
        uint16_t posRatio = (static_cast<uint16_t>(frame.data[1]) << 8) | frame.data[2];
        int16_t posMRad = static_cast<int16_t>(posRatio);
        state.positionRad = posMRad / 500.0f;
        state.positionDeg = state.positionRad * 180.0f / PI_VALUE;

        uint16_t velRatio = (static_cast<uint16_t>(frame.data[3]) << 4) | (frame.data[4] >> 4);
        state.velocityRpm = static_cast<int16_t>(velRatio);

        uint16_t curRatio = ((frame.data[4] & 0x0F) << 8) | frame.data[5];
        state.currentA = static_cast<int16_t>(curRatio) / 100.0f;
        state.motorTempC = static_cast<int8_t>(frame.data[6]) - 50.0f;
        state.mosTempC = static_cast<int8_t>(frame.data[7]) - 50.0f;
        state.hasData = true;
        return true;
    }

    if (returnType == 2 && frame.data_length_code >= 8) {
        uint32_t posBits = (static_cast<uint32_t>(frame.data[1]) << 24) |
                           (static_cast<uint32_t>(frame.data[2]) << 16) |
                           (static_cast<uint32_t>(frame.data[3]) << 8) |
                           frame.data[4];
        memcpy(&state.positionDeg, &posBits, sizeof(state.positionDeg));
        state.positionRad = state.positionDeg * PI_VALUE / 180.0f;

        uint16_t curRatio = (static_cast<uint16_t>(frame.data[5]) << 8) | frame.data[6];
        state.currentA = static_cast<int16_t>(curRatio) / 100.0f;
        state.motorTempC = static_cast<int8_t>(frame.data[7]) - 50.0f;
        state.hasData = true;
        return true;
    }

    if (returnType == 3 && frame.data_length_code >= 8) {
        uint32_t velBits = (static_cast<uint32_t>(frame.data[1]) << 24) |
                           (static_cast<uint32_t>(frame.data[2]) << 16) |
                           (static_cast<uint32_t>(frame.data[3]) << 8) |
                           frame.data[4];
        memcpy(&state.velocityRpm, &velBits, sizeof(state.velocityRpm));

        uint16_t curRatio = (static_cast<uint16_t>(frame.data[5]) << 8) | frame.data[6];
        state.currentA = static_cast<int16_t>(curRatio) / 100.0f;
        state.motorTempC = static_cast<int8_t>(frame.data[7]) - 50.0f;
        state.hasData = true;
        return true;
    }

    if (returnType == 5 && frame.data_length_code >= 6) {
        uint8_t queryCode = frame.data[1];
        uint32_t valueBits = (static_cast<uint32_t>(frame.data[2]) << 24) |
                             (static_cast<uint32_t>(frame.data[3]) << 16) |
                             (static_cast<uint32_t>(frame.data[4]) << 8) |
                             frame.data[5];
        float value = 0.0f;
        memcpy(&value, &valueBits, sizeof(value));

        if (queryCode == 1) {
            state.positionRad = value;
            state.positionDeg = value * 180.0f / PI_VALUE;
        } else if (queryCode == 2) {
            state.velocityRpm = value * 60.0f / (2.0f * PI_VALUE);
        } else if (queryCode == 3) {
            state.currentA = value;
        }
        state.hasData = true;
        return true;
    }

    state.hasData = true;
    return true;
}

} // namespace gripper_idf
