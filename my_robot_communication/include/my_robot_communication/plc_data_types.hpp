#pragma once
#include <cstdint>

struct PlcReadData {
    uint16_t control_word = 0;
    uint16_t mode = 0;
    uint16_t heartbeat_rx = 0;
    float target_x = 0.0f, target_y = 0.0f, target_theta = 0.0f;
    float manual_v = 0.0f, manual_w = 0.0f;
    float manual_wl = 0.0f, manual_wr = 0.0f;
};

struct PlcWriteData {
    uint16_t status_word = 0;
    uint16_t battery = 95;
    uint16_t heartbeat_echo = 0;
    float current_x = 0.0f, current_y = 0.0f, current_theta = 0.0f;
    float current_v = 0.0f, current_w = 0.0f;
    float current_wl = 0.0f, current_wr = 0.0f;
};