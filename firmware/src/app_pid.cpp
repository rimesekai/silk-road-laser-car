/**
 * @file app_pid.cpp
 * @brief 五路 TCRT5000 加权循迹 PID 与可选编码器内环速度闭环实现
 */

#include "app_pid.h"
#include <math.h>

static AppPidController_t s_default_pid;
static RaceSpeedProfile_t s_active_profile = RACE_PROFILE_SAFE;

// S1(极左) ~ S5(极右) 权重分布
static const float SENSOR_WEIGHTS[5] = { -4.0f, -2.0f, 0.0f, +2.0f, +4.0f };

void app_pid_apply_profile(RaceSpeedProfile_t profile, AppPidController_t *pid) {
    if (pid == NULL) pid = &s_default_pid;
    s_active_profile = profile;

    int16_t safe_cap = bsp_motor_get_max_pwm();

    if (profile == RACE_PROFILE_FAST) {
        // 竞速冲刺档（6.0V 稳压 VM 下标定：第 2/3 轮冲刺时间分）
        pid->kp                  = 62.0f;
        pid->ki                  = 0.34f;
        pid->kd                  = 16.0f;
        pid->base_speed          = (safe_cap < 240) ? safe_cap : 240;
        pid->min_turn_speed      = 130;
        pid->max_speed           = safe_cap;
        pid->curve_slowdown_rate = 24.0f;
        pid->max_diff_rate       = 40.0f;
    } else {
        // 保底求稳档（6.0V 稳压 VM 下标定：第 1 轮确保 4 段循迹 + 4 避障 + 20 分刹车全稳拿）
        pid->kp                  = 52.0f;
        pid->ki                  = 0.30f;
        pid->kd                  = 13.0f;
        pid->base_speed          = (safe_cap < 195) ? safe_cap : 195;
        pid->min_turn_speed      = 110;
        pid->max_speed           = safe_cap;
        pid->curve_slowdown_rate = 18.0f;
        pid->max_diff_rate       = 30.0f;
    }

    pid->integral_limit = 50.0f;
    pid->integral_zone  = 1.6f;
}

RaceSpeedProfile_t app_pid_get_profile(void) {
    return s_active_profile;
}

void app_pid_init(AppPidController_t *pid) {
    if (pid == NULL) pid = &s_default_pid;
    app_pid_apply_profile(RACE_PROFILE_SAFE, pid);
    app_pid_reset(pid);
}

void app_pid_reset(AppPidController_t *pid) {
    if (pid == NULL) pid = &s_default_pid;
    pid->last_error          = 0.0f;
    pid->prev_diff_output    = 0.0f;
    pid->integral            = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->last_valid_error    = 0.0f;
    pid->lost_line_time_ms   = 0;
    pid->last_enc_l          = bsp_encoder_get_left_total();
    pid->last_enc_r          = bsp_encoder_get_right_total();
    pid->speed_int_l         = 0.0f;
    pid->speed_int_r         = 0.0f;
}

void app_pid_seed_last_error(float last_err, AppPidController_t *pid) {
    if (pid == NULL) pid = &s_default_pid;
    pid->last_valid_error = last_err;
    pid->last_error       = last_err;
}

void app_pid_set_params(float kp, float ki, float kd, int16_t base_speed, AppPidController_t *pid) {
    if (pid == NULL) pid = &s_default_pid;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->base_speed = base_speed;
}

float app_pid_compute_raw_error(uint8_t raw_bits, bool *has_line) {
    float sum_w = 0.0f;
    uint8_t cnt = 0;

    for (uint8_t i = 0; i < 5; i++) {
        if (raw_bits & (1 << i)) {
            sum_w += SENSOR_WEIGHTS[i];
            cnt++;
        }
    }

    if (has_line != NULL) {
        *has_line = (cnt > 0);
    }

    if (cnt == 0) {
        return 0.0f;
    }
    // >=4 路全黑（起跑线/终点横线）强制输出 0 保持直行不乱扭
    if (cnt >= 4) {
        return 0.0f;
    }
    return sum_w / (float)cnt;
}

float app_pid_track_step(AppPidController_t *pid, float dt, float speed_scale,
                         int16_t *out_left_pwm, int16_t *out_right_pwm) {
    if (pid == NULL) pid = &s_default_pid;
    if (dt < 0.002f || dt > 0.1f) dt = 0.01f;
    if (speed_scale < 0.2f) speed_scale = 0.2f;
    if (speed_scale > 1.2f) speed_scale = 1.2f;

    // 1. 计算无副作用原始加权偏差，并仅在本控制步内维护丢线记忆
    uint8_t raw_bits = bsp_tracker_read_raw();
    bool has_line = false;
    float error = app_pid_compute_raw_error(raw_bits, &has_line);

    if (has_line) {
        if (fabsf(error) > 0.05f) {
            pid->last_valid_error = error;
        }
        pid->lost_line_time_ms = 0;
    } else {
        if (pid->lost_line_time_ms == 0) {
            pid->lost_line_time_ms = millis();
        }
        // 修复：若丢线前为直行 (last_valid_error == 0)，保持直行不莫名向右猛拐
        if (pid->last_valid_error < -0.1f) {
            error = -4.5f;
        } else if (pid->last_valid_error > 0.1f) {
            error = +4.5f;
        } else {
            error = 0.0f;
        }
    }

    // 2. 比例项 (P)
    float p_term = pid->kp * error;

    // 3. 积分分离 + 抗饱和 (I)
    if (fabsf(error) <= pid->integral_zone && has_line) {
        pid->integral += error * dt;
        if (pid->integral > pid->integral_limit)  pid->integral = pid->integral_limit;
        if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    } else {
        pid->integral *= 0.92f;
    }
    float i_term = pid->ki * pid->integral;

    // 4. 微分项一阶低通滤波 (D)
    float raw_d = (error - pid->last_error) / dt;
    pid->filtered_derivative = 0.65f * pid->filtered_derivative + 0.35f * raw_d;
    float d_term = pid->kd * pid->filtered_derivative;
    pid->last_error = error;

    // 5. 差速斜率限制 (Slew Rate Limiting)
    float target_diff = p_term + i_term + d_term;
    float diff_step = target_diff - pid->prev_diff_output;
    if (diff_step > pid->max_diff_rate)  diff_step = pid->max_diff_rate;
    if (diff_step < -pid->max_diff_rate) diff_step = -pid->max_diff_rate;
    float smooth_diff = pid->prev_diff_output + diff_step;
    pid->prev_diff_output = smooth_diff;

    // 6. 弯道自适应降速 + 外部缩放（如避障确认减速阶段）
    int16_t scaled_base = (int16_t)((float)pid->base_speed * speed_scale);
    int16_t dynamic_base = scaled_base - (int16_t)(fabsf(error) * pid->curve_slowdown_rate * speed_scale);
    int16_t scaled_min = (int16_t)((float)pid->min_turn_speed * speed_scale);
    if (dynamic_base < scaled_min) {
        dynamic_base = scaled_min;
    }

    // 7. 混合差速输出（黑线偏左 error<0 -> diff<0 -> 左轮慢右轮快 -> 向左回正）
    int32_t left_cmd  = (int32_t)dynamic_base + (int32_t)smooth_diff;
    int32_t right_cmd = (int32_t)dynamic_base - (int32_t)smooth_diff;

#if ENABLE_SPEED_CLOSED_LOOP
    // 可选内环编码器速度 PI 闭环：将 6.0V VM 下的 PWM 指令线性映射为目标轮速 (约 0.23 cm/s 每 PWM 单位)
    int32_t cur_l = bsp_encoder_get_left_total();
    int32_t cur_r = bsp_encoder_get_right_total();
    float meas_cms_l = ((float)(cur_l - pid->last_enc_l) * CAR_MM_PER_PULSE * 0.1f) / dt;
    float meas_cms_r = ((float)(cur_r - pid->last_enc_r) * CAR_MM_PER_PULSE * 0.1f) / dt;
    pid->last_enc_l = cur_l;
    pid->last_enc_r = cur_r;

    const float PWM_TO_CMS = 0.23f;
    float tgt_cms_l = (float)left_cmd * PWM_TO_CMS;
    float tgt_cms_r = (float)right_cmd * PWM_TO_CMS;

    float err_l = tgt_cms_l - meas_cms_l;
    float err_r = tgt_cms_r - meas_cms_r;

    pid->speed_int_l += err_l * dt * 2.5f;
    pid->speed_int_r += err_r * dt * 2.5f;
    if (pid->speed_int_l > 40.0f)  pid->speed_int_l = 40.0f;
    if (pid->speed_int_l < -40.0f) pid->speed_int_l = -40.0f;
    if (pid->speed_int_r > 40.0f)  pid->speed_int_r = 40.0f;
    if (pid->speed_int_r < -40.0f) pid->speed_int_r = -40.0f;

    left_cmd  += (int32_t)(err_l * 1.4f + pid->speed_int_l);
    right_cmd += (int32_t)(err_r * 1.4f + pid->speed_int_r);
#endif

    // 8. 终极安全限幅
    int16_t max_lim = bsp_motor_get_max_pwm();
    if (pid->max_speed < max_lim) max_lim = pid->max_speed;
    if (left_cmd > max_lim)   left_cmd = max_lim;
    if (left_cmd < -max_lim)  left_cmd = -max_lim;
    if (right_cmd > max_lim)  right_cmd = max_lim;
    if (right_cmd < -max_lim) right_cmd = -max_lim;

    bsp_motor_set_speed((int16_t)left_cmd, (int16_t)right_cmd);

    if (out_left_pwm != NULL)  *out_left_pwm  = (int16_t)left_cmd;
    if (out_right_pwm != NULL) *out_right_pwm = (int16_t)right_cmd;
    return error;
}

AppPidController_t* app_pid_get_default_instance(void) {
    return &s_default_pid;
}
