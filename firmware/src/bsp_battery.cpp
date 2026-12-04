/**
 * @file bsp_battery.cpp
 * @brief 2S 18650 电池电压 ADC 采样与滑动滤波实现 (PB0)
 */

#include "bsp_battery.h"

static float s_voltage_v = 0.0f;
static uint32_t s_last_sample_ms = 0;

static float read_instant_voltage(void) {
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        sum += (uint32_t)analogRead(PIN_BAT_ADC);
    }
    float avg_raw = (float)sum * 0.25f;
    float v_adc = avg_raw * (3.3f / 4095.0f);
    return v_adc * BAT_DIVIDER_RATIO;
}

void bsp_battery_init(void) {
    pinMode(PIN_BAT_ADC, INPUT_ANALOG);
#if defined(ARDUINO_ARCH_STM32)
    analogReadResolution(12);
#endif
    s_voltage_v = read_instant_voltage();
    s_last_sample_ms = millis();
}

void bsp_battery_update(void) {
    uint32_t now = millis();
    // 每 100ms 采样滤波一次，零性能损耗
    if (now - s_last_sample_ms < 100) {
        return;
    }
    s_last_sample_ms = now;

    float inst = read_instant_voltage();
    if (s_voltage_v < 0.5f) {
        s_voltage_v = inst;
    } else {
        s_voltage_v = 0.85f * s_voltage_v + 0.15f * inst;
    }
}

float bsp_battery_get_voltage(void) {
    return s_voltage_v;
}

uint16_t bsp_battery_get_centivolts(void) {
    if (s_voltage_v <= 0.0f) return 0;
    return (uint16_t)(s_voltage_v * 100.0f + 0.5f);
}

bool bsp_battery_is_low(void) {
    return (s_voltage_v > 4.5f && s_voltage_v < BATTERY_LOW_WARNING_V);
}
