/**
 * @file app_obstacle.h
 * @brief 三路 VL53L0X 激光 ToF 四段式梯形避障状态机 (正前0° + 左前+25° + 右前-25°)
 * @note 针对 243.8×192mm 车身与丝路 4 处 3D 打印地标（最大 150×100mm，含 1kg 配重）设计：
 *       CONFIRM (真新帧确认+减速循迹) ->
 *       TURN_OUT (外偏 45°) ->
 *       DIAG_OUT (斜出 190mm 拉开侧向净空) ->
 *       TURN_PARALLEL (回正与赛道平行) ->
 *       PASS_PARALLEL (平行越障 260mm，内侧激光动态监测延长防刮尾) ->
 *       TURN_IN (内切 38° 朝向黑线) ->
 *       SEARCH_LINE (慢速寻线) ->
 *       ALIGN_LINE (航向回正+居中对齐，全状态带超时保护防死锁)
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"
#include "bsp_tof.h"
#include "bsp_motor.h"
#include "bsp_tracker.h"
#include "bsp_encoder.h"
#include "app_mpu6050.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OBST_STATE_IDLE = 0,
    OBST_STATE_CONFIRM,
    OBST_STATE_TURN_OUT,
    OBST_STATE_DIAG_OUT,
    OBST_STATE_TURN_PARALLEL,
    OBST_STATE_PASS_PARALLEL,
    OBST_STATE_TURN_IN,
    OBST_STATE_SEARCH_LINE,
    OBST_STATE_ALIGN_LINE
} ObstacleState_t;

typedef enum {
    BYPASS_DIR_NONE = 0,
    BYPASS_DIR_RIGHT,       ///< 障碍偏左，向右侧绕行
    BYPASS_DIR_LEFT         ///< 障碍偏右，向左侧绕行
} BypassDirection_t;

typedef struct {
    uint16_t trigger_center_mm;     ///< 正前 ToF 触发距离 (mm，推荐 250~280)
    uint16_t trigger_side_mm;       ///< 左前/右前 ±25° ToF 触发距离 (mm，推荐 170~190，默认 180；过大易误触发赛段完成标识)
    uint16_t side_clear_mm;         ///< 平行越障阶段内侧激光判定障碍仍未完全通过的门槛 (mm)
    float    turn_out_deg;          ///< 外偏转角 (度，推荐 45°)
    float    turn_in_deg;           ///< 内切寻线转角 (度，推荐 38°)
    float    diag_out_mm;           ///< 斜出拉开横向净空的行进距离 (mm，推荐 190mm)
    float    pass_parallel_min_mm;  ///< 平行越障最短直行距离 (mm，推荐 260mm)
    float    pass_parallel_max_mm;  ///< 内侧激光持续见障时的最大延长距离 (mm，推荐 380mm)
    int16_t  turn_pwm;              ///< 原地转向 PWM
    int16_t  cruise_pwm;            ///< 绕障直行 PWM
    int16_t  search_pwm;            ///< 寻线慢行 PWM
    uint8_t  confirm_frames;        ///< 需连续满足的“真实新激光帧”数 (默认 2)
    uint32_t cooldown_ms;           ///< 绕障完成后防二次误触发冷却时间 (ms)
} AppObstacleConfig_t;

void app_obstacle_init(const AppObstacleConfig_t *config = NULL);

/**
 * @brief 在 100Hz 固定控制周期内更新三路激光避障状态机
 * @param dt 控制周期 (s，典型 0.01f)
 * @return true 避障正在接管底盘控制；false 空闲（交由常规 PID 循迹）
 */
bool app_obstacle_update(float dt);

ObstacleState_t   app_obstacle_get_state(void);
BypassDirection_t app_obstacle_get_direction(void);
uint8_t           app_obstacle_get_cleared_count(void);
const char*       app_obstacle_get_state_name(void);
void              app_obstacle_reset(void);

#ifdef __cplusplus
}
#endif
