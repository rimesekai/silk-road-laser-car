/**
 * @file app_brake.h
 * @brief 终点线识别 (500mm 宽黑线) 与编码器闭环零反弹急刹算法 (稳拿 20 分停止分)
 * @note 关键改进：
 *       1. 避障状态机激活期间自动屏蔽终点检测，杜绝绕障回切斜压黑线误刹停；
 *       2. 合理起跑盲区屏蔽 (里程 >= 5.2m，或无条件时间兜底 >= 10.0s，覆盖单侧编码器掉线)；
 *       3. 编码器监测零反弹反接急刹：安全限幅反推 (-135) 直到前向轮速降为 <=0 或满 65ms 立即切 TB6612 短路抱死，
 *          既保护 6V TT 齿轮，又防止过度反推倒退冲回线外！
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"
#include "bsp_tracker.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BRAKE_STATE_DISARMED = 0,
    BRAKE_STATE_ARMED,
    BRAKE_STATE_CONFIRM,
    BRAKE_STATE_REVERSE_PULSE,
    BRAKE_STATE_SHORT_BRAKE,
    BRAKE_STATE_STOPPED
} BrakeState_t;

typedef struct {
    float    arm_min_distance_m;    ///< 编码器有效时的布防里程门槛 (默认 5.2m)
    uint32_t arm_fallback_time_ms;  ///< 无条件时间兜底布防门槛 (默认 10000ms，覆盖单侧编码器掉线)
    uint16_t max_reverse_pulse_ms;  ///< 反接脉冲最大时长上限 (默认 65ms，轮速归零即提前退出)
    int16_t  reverse_pwm;           ///< 安全反接力度 (默认 -135，自动受 MOTOR_MAX_SAFE_PWM 保护)
    uint8_t  min_black_sensors;     ///< 终点全黑判定探头数 (默认 >=4 路)
} AppBrakeConfig_t;

void app_brake_init(const AppBrakeConfig_t *config = NULL);

/**
 * @brief 在 100Hz 控制周期中调用
 * @param current_distance_m 当前累计里程 (m)
 * @param obstacle_active    当前是否处于避障绕行中 (true 时挂起终点识别防误触)
 * @return true 正在执行终点急刹或已停稳；false 正常行驶
 */
bool app_brake_update(float current_distance_m, bool obstacle_active);

BrakeState_t app_brake_get_state(void);
bool         app_brake_is_stopped(void);
void         app_brake_emergency_stop(void);
void         app_brake_reset(void);

#ifdef __cplusplus
}
#endif
