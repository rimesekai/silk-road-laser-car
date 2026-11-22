/**
 * @file bsp_motor.h
 * @brief TB6612FNG 双路直流减速电机驱动接口 (带 6V/12V 安全限幅与电压前馈补偿)
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化电机驱动 GPIO 与 20kHz 静音 PWM
 */
void bsp_motor_init(uint32_t pwm_freq = 20000);

/**
 * @brief 配置左右轮方向极性翻转 (修正装反或接反)
 */
void bsp_motor_set_inversion(bool invert_left, bool invert_right);

/**
 * @brief 设置全局最高安全 PWM 限幅 (默认取 MOTOR_MAX_SAFE_PWM)
 */
void bsp_motor_set_max_pwm(int16_t max_pwm);

/**
 * @brief 获取当前全局最高安全 PWM 限幅
 */
int16_t bsp_motor_get_max_pwm(void);

/**
 * @brief 设置左轮 PWM (-255 ~ +255，内部自动受 max_pwm 保护与电压前馈补偿)
 */
void bsp_motor_set_left(int16_t speed);

/**
 * @brief 设置右轮 PWM (-255 ~ +255，内部自动受 max_pwm 保护与电压前馈补偿)
 */
void bsp_motor_set_right(int16_t speed);

/**
 * @brief 同时设置左右两轮速度
 */
void bsp_motor_set_speed(int16_t left_speed, int16_t right_speed);

/**
 * @brief TB6612 硬件能耗短路急刹 (IN1=HIGH, IN2=HIGH 瞬间抱死)
 */
void bsp_motor_brake(void);

/**
 * @brief 滑行自由停止 (IN1=LOW, IN2=LOW, PWM=0)
 */
void bsp_motor_stop(void);

#ifdef __cplusplus
}
#endif
