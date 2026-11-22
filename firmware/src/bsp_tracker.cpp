/**
 * @file bsp_tracker.cpp
 * @brief 五路 TCRT5000 红外循迹传感器驱动实现
 */

#include "bsp_tracker.h"

static bool s_black_is_high = true;

void bsp_tracker_init(void) {
    // STM32 FT (5V 耐受) 引脚按手册须配置为浮空输入，
    // 既兼容 3.3V 供电，也兼容后续模块改接 5V 供电提高灵敏度
    pinMode(PIN_TRACKER_S1, INPUT);
    pinMode(PIN_TRACKER_S2, INPUT);
    pinMode(PIN_TRACKER_S3, INPUT);
    pinMode(PIN_TRACKER_S4, INPUT);
    pinMode(PIN_TRACKER_S5, INPUT);
}

void bsp_tracker_set_polarity(bool black_is_high) {
    s_black_is_high = black_is_high;
}

bool bsp_tracker_get_polarity(void) {
    return s_black_is_high;
}

uint8_t bsp_tracker_read_raw(void) {
    uint8_t raw = 0;
    int target = s_black_is_high ? HIGH : LOW;

    if (digitalRead(PIN_TRACKER_S1) == target) raw |= (1 << 0);
    if (digitalRead(PIN_TRACKER_S2) == target) raw |= (1 << 1);
    if (digitalRead(PIN_TRACKER_S3) == target) raw |= (1 << 2);
    if (digitalRead(PIN_TRACKER_S4) == target) raw |= (1 << 3);
    if (digitalRead(PIN_TRACKER_S5) == target) raw |= (1 << 4);

    return raw;
}

uint8_t bsp_tracker_get_black_count(void) {
    uint8_t raw = bsp_tracker_read_raw();
    uint8_t cnt = 0;
    for (uint8_t i = 0; i < 5; i++) {
        if (raw & (1 << i)) cnt++;
    }
    return cnt;
}

bool bsp_tracker_is_all_black(void) {
    return bsp_tracker_get_black_count() >= 4;
}

bool bsp_tracker_is_all_white(void) {
    return bsp_tracker_read_raw() == 0;
}

bool bsp_tracker_is_centered(void) {
    uint8_t raw = bsp_tracker_read_raw();
    return (raw == 0b00100) || (raw == 0b01110) || (raw == 0b00110) || (raw == 0b01100);
}
