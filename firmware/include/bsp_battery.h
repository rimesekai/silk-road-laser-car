/**
 * @file bsp_battery.h
 * @brief 3S 18650 电池电压实时检测模块 (PB0 ADC1_IN8)
 * @note 对应分线板 R1/R2 1:3 分压网络，用于 OLED 显示、低压报警与电机 PWM 前馈补偿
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
 * @brief 获取滤波后当前电池电压 (单位: V，如 11.85f)
 */
float bsp_battery_get_voltage(void);

/**
 * @brief 获取电池电压百分之一伏整数值 (如 1185 代表 11.85V，供 OLED 无浮点格式化使用)
 */
uint16_t bsp_battery_get_centivolts(void);

/**
 * @brief 判断 3S 锂电池是否处于低压欠压报警状态 (5.0V < Vbat < BATTERY_LOW_WARNING_V)
 * @note 若仅插 ST-Link 调试 (Vbat < 5.0V)，不误报欠压
 */
bool bsp_battery_is_low(void);

#ifdef __cplusplus
}
#endif
