/**
 * @file app_brake.cpp
 * @brief 终点线识别与编码器监测零反弹急刹实现
 */

#include "app_brake.h"
#include <math.h>

static AppBrakeConfig_t s_cfg;
static BrakeState_t     s_state = BRAKE_STATE_DISARMED;

static uint32_t s_race_start_ms       = 0;
static uint32_t s_pulse_start_ms      = 0;
static uint32_t s_hold_start_ms       = 0;
static int32_t  s_prev_enc_sum        = 0;
static bool     s_enc_was_moving      = false;
static float    s_last_dist_m         = 0.0f;
static uint32_t s_last_dist_change_ms = 0;

void app_brake_init(const AppBrakeConfig_t *config) {
    if (config != NULL) {
        s_cfg = *config;
    } else {
        s_cfg.arm_min_distance_m   = 5.2f;
        s_cfg.arm_fallback_time_ms = 10000;
        s_cfg.max_reverse_pulse_ms = 65;
        s_cfg.reverse_pwm          = -245;
        s_cfg.min_black_sensors    = 4;
    }
    app_brake_reset();
}

void app_brake_reset(void) {
    s_state               = BRAKE_STATE_DISARMED;
    s_race_start_ms       = millis();
    s_pulse_start_ms      = 0;
    s_hold_start_ms       = 0;
    s_prev_enc_sum        = bsp_encoder_get_left_total() + bsp_encoder_get_right_total();
    s_enc_was_moving      = false;
    s_last_dist_m         = 0.0f;
    s_last_dist_change_ms = s_race_start_ms;
}

bool app_brake_update(float current_distance_m, bool obstacle_active) {
    uint32_t now = millis();

    // 实时追踪编码器里程是否有持续增量（2.5s 停滞判定）：enc_alive 供刹车反接阶段判断
    // 编码器是否可信——编码器半途失效时改走 65ms 定时反接路径，不误等一个不会到来的轮速归零事件
    if (fabsf(current_distance_m - s_last_dist_m) >= 0.02f) {
        s_last_dist_m         = current_distance_m;
        s_last_dist_change_ms = now;
    }
    bool enc_stalled = (now - s_last_dist_change_ms >= 2500);
    bool enc_alive   = (current_distance_m > 0.25f) && !enc_stalled;

    switch (s_state) {
        case BRAKE_STATE_DISARMED: {
            // 布防条件（满足其一）：里程 >= 5.2m，或无条件 10s 时间兜底。
            // 兜底不再要求编码器"从未动过"：单侧编码器掉线时里程仍会半速增长，
            // dist_ok 与停滞判定会同时失效，无条件兜底保证刹车必然布防。
            // 10s 时车早已驶离起始线，赛道中途不存在其他 500mm 横线，提前布防无副作用。
            bool dist_ok = (current_distance_m >= s_cfg.arm_min_distance_m);
            bool time_ok = (now - s_race_start_ms >= s_cfg.arm_fallback_time_ms);
            if (dist_ok || time_ok) {
                s_state = BRAKE_STATE_ARMED;
            }
            return false;
        }

        case BRAKE_STATE_ARMED: {
            if (obstacle_active) {
                return false; // 绕障期间挂起终点检测，防止斜切黑线误刹停
            }
            if (bsp_tracker_get_black_count() >= s_cfg.min_black_sensors) {
                s_state = BRAKE_STATE_CONFIRM;
            }
            return false;
        }

        case BRAKE_STATE_CONFIRM: {
            if (obstacle_active) {
                s_state = BRAKE_STATE_ARMED;
                return false;
            }
            // 连续第二帧 (10ms 后) 仍检测到 >=4 路黑线，确认为 500mm 终点线！
            if (bsp_tracker_get_black_count() >= s_cfg.min_black_sensors) {
                int32_t enc_now = bsp_encoder_get_left_total() + bsp_encoder_get_right_total();
                // 只有确认时编码器仍在真实工作，才启用轮速归零判停；半途失效则退回 65ms 定时反推
                s_enc_was_moving = enc_alive;
                s_prev_enc_sum   = enc_now;
                s_pulse_start_ms = now;

                bsp_motor_set_speed(s_cfg.reverse_pwm, s_cfg.reverse_pwm);
                s_state = BRAKE_STATE_REVERSE_PULSE;
                return true;
            }
            s_state = BRAKE_STATE_ARMED;
            return false;
        }

        case BRAKE_STATE_REVERSE_PULSE: {
            int32_t enc_now = bsp_encoder_get_left_total() + bsp_encoder_get_right_total();
            int32_t d_sum   = enc_now - s_prev_enc_sum;
            s_prev_enc_sum  = enc_now;

            uint32_t elapsed = now - s_pulse_start_ms;
            // 只要前向轮速已经刹到 <= 0（开始停住，至少经历 15ms 后判停），或达到最大时长 65ms，立即切短路抱死！
            bool stopped_by_enc = (s_enc_was_moving && elapsed >= 15 && d_sum <= 0);
            bool timeout_hit    = (elapsed >= s_cfg.max_reverse_pulse_ms);

            if (stopped_by_enc || timeout_hit) {
                bsp_motor_brake();
                s_hold_start_ms = now;
                s_state = BRAKE_STATE_SHORT_BRAKE;
            } else {
                bsp_motor_set_speed(s_cfg.reverse_pwm, s_cfg.reverse_pwm);
            }
            return true;
        }

        case BRAKE_STATE_SHORT_BRAKE: {
            bsp_motor_brake();
            if (now - s_hold_start_ms >= 200) {
                s_state = BRAKE_STATE_STOPPED;
            }
            return true;
        }

        case BRAKE_STATE_STOPPED: {
            bsp_motor_brake();
            return true;
        }

        default:
            s_state = BRAKE_STATE_DISARMED;
            return false;
    }
}

BrakeState_t app_brake_get_state(void) {
    return s_state;
}

bool app_brake_is_stopped(void) {
    return (s_state == BRAKE_STATE_STOPPED);
}

void app_brake_emergency_stop(void) {
    bsp_motor_brake();
    s_state = BRAKE_STATE_STOPPED;
}
