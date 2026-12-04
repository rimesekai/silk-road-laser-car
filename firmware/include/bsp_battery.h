/**
 * @file bsp_battery.h
 * @brief 2S 18650 电池电压实时检测模块 (PB0 ADC1_IN8)
 * @note 对应分线板 R上=30kΩ / R下=15kΩ (3.0x 分压) 网络，用于 OLED 显示与低压报警
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

void bsp_battery_init(void);
void bsp_battery_update(void);

/**
 * @brief 获取滤波后当前电池电压 (单位: V，如 7.85f)
 */
float bsp_battery_get_voltage(void);

/**
 * @brief 获取电池电压百分之一伏整数值 (如 785 代表 7.85V，供 OLED 无浮点格式化使用)
 */
uint16_t bsp_battery_get_centivolts(void);

/**
 * @brief 判断 2S 锂电池是否处于低压欠压报警状态 (4.5V < Vbat < BATTERY_LOW_WARNING_V)
 * @note 若仅插 ST-Link 调试无电池 (Vbat < 4.5V)，不误报欠压
 */
bool bsp_battery_is_low(void);

#ifdef __cplusplus
}
#endif
