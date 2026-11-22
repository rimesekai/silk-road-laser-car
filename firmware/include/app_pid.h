/**
 * @file app_pid.h
 * @brief 五路 TCRT5000 加权循迹 PID 控制器（支持 SAFE/FAST 双竞速档位与可选编码器内环速度闭环）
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
    RACE_PROFILE_SAFE = 0,      ///< 第 1 轮保底求稳档（确保循迹+避障+终点停稳全拿满）
    RACE_PROFILE_FAST = 1       ///< 第 2/3 轮竞速冲刺档（抢 40 分时间分）
} RaceSpeedProfile_t;

typedef struct {
    // 外环循迹 PID 增益
    float kp;
    float ki;
    float kd;

    // 基准与限幅参数 (PWM 量纲)
    int16_t base_speed;         ///< 直道巡航基准 PWM
    int16_t min_turn_speed;     ///< 急弯保底基准 PWM
    int16_t max_speed;          ///< 单轮输出上限 (<= MOTOR_MAX_SAFE_PWM)

    // 广告布平滑特性参数
    float curve_slowdown_rate;  ///< 曲率自适应降速系数
    float max_diff_rate;        ///< 100Hz 下单步差速斜率限幅
    float integral_limit;       ///< 积分限幅
    float integral_zone;        ///< 积分分离区间

    // 内部状态
    float last_error;
    float prev_diff_output;
    float integral;
    float filtered_derivative;
    float last_valid_error;
    uint32_t lost_line_time_ms;

    // 可选编码器内环速度 PI 状态
    int32_t last_enc_l;
    int32_t last_enc_r;
    float speed_int_l;
    float speed_int_r;
} AppPidController_t;

void app_pid_init(AppPidController_t *pid = NULL);
void app_pid_reset(AppPidController_t *pid = NULL);

/**
 * @brief 预设丢线恢复偏向记忆（用于绕障回线后引导 PID 朝黑线方向吸附）
 */
void app_pid_seed_last_error(float last_err, AppPidController_t *pid = NULL);

/**
 * @brief 一键切换保底档 (SAFE) / 冲刺档 (FAST) 参数配置
 */
void app_pid_apply_profile(RaceSpeedProfile_t profile, AppPidController_t *pid = NULL);
RaceSpeedProfile_t app_pid_get_profile(void);

void app_pid_set_params(float kp, float ki, float kd, int16_t base_speed, AppPidController_t *pid = NULL);

/**
 * @brief 纯函数：计算 5 路循迹原始加权偏差（无任何副作用，不会污染 PID 内部丢线记忆）
 * @param raw_bits 五路位掩码
 * @param[out] has_line 若至少检测到 1 路黑线则置 true，全白置 false
 * @return 加权偏差 [-4.0, +4.0]；全白时返回 0.0f
 */
float app_pid_compute_raw_error(uint8_t raw_bits, bool *has_line = NULL);

/**
 * @brief 执行一次 100Hz (dt=0.01s) 循迹闭环计算并驱动电机
 * @param speed_scale 速度缩放因子 (正常循迹传 1.0f，避障确认减速阶段可传 0.55f)
 */
float app_pid_track_step(AppPidController_t *pid, float dt, float speed_scale,
                         int16_t *out_left_pwm, int16_t *out_right_pwm);

AppPidController_t* app_pid_get_default_instance(void);

#ifdef __cplusplus
}
#endif
