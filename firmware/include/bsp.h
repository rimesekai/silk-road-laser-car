/**
 * @file bsp.h
 * @brief STM32F103C8T6 丝路循迹避障小车（激光测距版 v3.0）统一板级支持包 (BSP)
 */

#pragma once

#include "bsp_pins.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_tracker.h"
#include "bsp_tof.h"
#include "bsp_battery.h"
#include "bsp_beep_key.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 整体硬件外设初始化（按安全顺序：AFIO原子重映射 -> 电池ADC -> 按键蜂鸣器 -> 电机 -> 编码器 -> 循迹 -> I2C恢复与三路ToF）
 */
void bsp_init(void);

/**
 * @brief 高频非阻塞后台服务（按键/蜂鸣器、编码器防溢出累计、三路激光轮询、电池电压采样）
 */
void bsp_update(void);

#ifdef __cplusplus
}
#endif
