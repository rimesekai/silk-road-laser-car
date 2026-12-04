/**
 * @file app_obstacle.cpp
 * @brief 三路 VL53L0X 四段式梯形避障状态机实现（v3.1 悬臂回线补偿 + 停稳锁航向版）
 */

#include "app_obstacle.h"
#include "app_pid.h"
#include "bsp_beep_key.h"
#include <math.h>

static AppObstacleConfig_t s_cfg;
static ObstacleState_t     s_state = OBST_STATE_IDLE;
static BypassDirection_t   s_dir   = BYPASS_DIR_NONE;

static uint8_t  s_cleared_count    = 0;
static uint32_t s_last_clear_ms    = 0;
static uint8_t  s_confirm_hits     = 0;
static uint32_t s_last_tof_seq     = 0;
static uint32_t s_last_confirm_ms  = 0;

static float    s_base_yaw_deg     = 0.0f;  ///< 触发避障停稳后的原始赛道基准航向
static float    s_target_yaw_deg   = 0.0f;  ///< 当前子阶段的目标航向
static float    s_stage_start_mm   = 0.0f;  ///< 当前子阶段起始里程 (mm)
static uint32_t s_stage_start_ms   = 0;     ///< 当前子阶段进入时刻 (防死锁超时)
static uint32_t s_settle_until_ms  = 0;     ///< 阶段切换 60ms 短刹停稳截止时刻
static bool     s_yaw_locked       = false; ///< TURN_OUT 停稳后是否已锁存基准航向
static bool     s_line_touched     = false; ///< SEARCH_LINE 是否已首次触及黑线
static float    s_touch_dist_mm    = 0.0f;  ///< SEARCH_LINE 首次触线时的里程快照
static uint32_t s_touch_time_ms    = 0;     ///< SEARCH_LINE 首次触线时的时间快照

// 进入新子阶段，可选附加 60ms 短刹停稳窗口消除广告布惯性滑行
static void enter_stage(ObstacleState_t next_state, uint16_t settle_ms = 60) {
    uint32_t now = millis();
    s_state           = next_state;
    s_stage_start_ms  = now;
    s_settle_until_ms = (settle_ms > 0) ? (now + settle_ms) : now;
    s_stage_start_mm  = bsp_encoder_get_distance_mm();
    s_line_touched    = false;
    if (settle_ms > 0) {
        bsp_motor_brake();
    }
}

// 负反馈航向保持直行（左转为正 yaw > target -> 需右转 -> 左快右慢；按 6.0V VM 标定）
static void drive_heading_hold(int16_t base_pwm, float target_yaw_deg) {
    float yaw_err = app_mpu_get_yaw() - target_yaw_deg;
    int16_t adj = (int16_t)(yaw_err * 4.2f);
    if (adj > 75)  adj = 75;
    if (adj < -75) adj = -75;
    bsp_motor_set_speed(base_pwm + adj, base_pwm - adj);
}

// 原地旋转至目标角度（左正右负），到达返回 true
static bool rotate_toward_yaw(float target_yaw_deg, int16_t turn_pwm, float tol_deg) {
    float err = target_yaw_deg - app_mpu_get_yaw();
    if (fabsf(err) <= tol_deg) {
        return true;
    }
    int16_t pwm = turn_pwm;
    if (fabsf(err) < 15.0f) {
        pwm = (int16_t)(turn_pwm * 0.65f);
        if (pwm < 100) pwm = 100;
    }
    if (err > 0.0f) {
        bsp_motor_set_speed(-pwm, pwm);
    } else {
        bsp_motor_set_speed(pwm, -pwm);
    }
    return false;
}

static bool any_beam_triggered(uint16_t d_l, uint16_t d_c, uint16_t d_r) {
    return (d_c <= s_cfg.trigger_center_mm) ||
           (d_l <= s_cfg.trigger_side_mm)   ||
           (d_r <= s_cfg.trigger_side_mm);
}

static BypassDirection_t decide_bypass_direction(uint16_t d_l, uint16_t d_c, uint16_t d_r) {
    bool l_hit = (d_l <= s_cfg.trigger_side_mm);
    bool r_hit = (d_r <= s_cfg.trigger_side_mm);

    if (l_hit && !r_hit) return BYPASS_DIR_RIGHT;
    if (r_hit && !l_hit) return BYPASS_DIR_LEFT;

    if (d_l < d_r) return BYPASS_DIR_RIGHT;
    if (d_r < d_l) return BYPASS_DIR_LEFT;
    (void)d_c;
    return BYPASS_DIR_RIGHT;
}

static void finish_bypass(uint32_t now) {
    // 记住绕障回线方向（右绕回线时黑线在车左侧 -2.5，左绕回线时黑线在车右侧 +2.5）
    float seed_err = (s_dir == BYPASS_DIR_RIGHT) ? -2.5f : +2.5f;
    bsp_motor_brake();
    bsp_buzzer_beep(80);
    s_cleared_count++;
    s_last_clear_ms = now;
    s_state = OBST_STATE_IDLE;
    s_dir   = BYPASS_DIR_NONE;
    app_pid_reset(NULL);
    app_pid_seed_last_error(seed_err, NULL);
}

void app_obstacle_init(const AppObstacleConfig_t *config) {
    if (config != NULL) {
        s_cfg = *config;
    } else {
        s_cfg.trigger_center_mm    = 260;
        // 侧向触发 180mm：按传感器偏置(约 ±31mm)+25° 光束几何换算，对应物体离黑线中心约
        // 120~133mm，可排除赛段完成标识(主办方须给 250mm 宽车留 ≥130mm 净空)与终点光电门误触发，
        // 同时保留超出车体半宽(96mm)约 25~30mm 的刮擦裕量；正前 260mm 不变，贴线真实障碍由正前光束兜底。
        s_cfg.trigger_side_mm      = 180;
        s_cfg.side_clear_mm        = 280;
        s_cfg.turn_out_deg         = 45.0f;
        s_cfg.turn_in_deg          = 38.0f;
        s_cfg.diag_out_mm          = 190.0f;
        s_cfg.pass_parallel_min_mm = 260.0f;
        s_cfg.pass_parallel_max_mm = 380.0f;
        s_cfg.turn_pwm             = 155;
        s_cfg.cruise_pwm           = 185;
        s_cfg.search_pwm           = 140;
        s_cfg.confirm_frames       = 2;
        s_cfg.cooldown_ms          = 2000;
    }
    app_obstacle_reset();
}

void app_obstacle_reset(void) {
    s_state           = OBST_STATE_IDLE;
    s_dir             = BYPASS_DIR_NONE;
    s_cleared_count   = 0;
    s_last_clear_ms   = 0;
    s_confirm_hits    = 0;
    s_last_tof_seq    = bsp_tof_get_sample_seq();
    s_last_confirm_ms = 0;
    s_stage_start_ms  = millis();
    s_settle_until_ms = 0;
    s_stage_start_mm  = 0.0f;
    s_yaw_locked      = false;
    s_line_touched    = false;
}

bool app_obstacle_update(float dt) {
    uint32_t now = millis();
    uint16_t d_l = bsp_tof_get_left_mm();
    uint16_t d_c = bsp_tof_get_center_mm();
    uint16_t d_r = bsp_tof_get_right_mm();
    uint32_t seq = bsp_tof_get_sample_seq();

    // 统一处理各阶段起始的 60ms 短刹停稳窗口，消除轮胎在广告布上的残余滑移
    if (s_state != OBST_STATE_IDLE && s_state != OBST_STATE_CONFIRM) {
        if ((int32_t)(now - s_settle_until_ms) < 0) {
            bsp_motor_brake();
            return true;
        }
        // 在停稳结束的瞬间刷新该阶段起始里程快照；若刚进入 TURN_OUT，在此刻锁存静止基准航向
        if (s_settle_until_ms != 0) {
            s_settle_until_ms = 0;
            s_stage_start_mm  = bsp_encoder_get_distance_mm();
            if (s_state == OBST_STATE_TURN_OUT && !s_yaw_locked) {
                s_base_yaw_deg   = app_mpu_get_yaw();
                s_target_yaw_deg = (s_dir == BYPASS_DIR_RIGHT)
                                   ? (s_base_yaw_deg - s_cfg.turn_out_deg)
                                   : (s_base_yaw_deg + s_cfg.turn_out_deg);
                s_yaw_locked = true;
            }
        }
    }

    switch (s_state) {
        case OBST_STATE_IDLE: {
            if (s_last_clear_ms != 0 && (now - s_last_clear_ms < s_cfg.cooldown_ms)) {
                return false;
            }
            if (any_beam_triggered(d_l, d_c, d_r)) {
                s_confirm_hits    = 1;
                s_last_tof_seq    = seq;
                s_last_confirm_ms = now;
                s_yaw_locked      = false;
                enter_stage(OBST_STATE_CONFIRM, 0);
                return true;
            }
            return false;
        }

        case OBST_STATE_CONFIRM: {
            app_pid_track_step(NULL, dt, 0.55f, NULL, NULL);

            // 必须间隔 >= 22ms 且收到新激光序号，防止被另一侧未触发的异步激光跨通道“催熟”
            if ((now - s_last_confirm_ms >= 22) && (seq != s_last_tof_seq)) {
                s_last_tof_seq    = seq;
                s_last_confirm_ms = now;
                if (any_beam_triggered(d_l, d_c, d_r)) {
                    s_confirm_hits++;
                    if (s_confirm_hits >= s_cfg.confirm_frames) {
                        s_dir        = decide_bypass_direction(d_l, d_c, d_r);
                        s_yaw_locked = false;
                        enter_stage(OBST_STATE_TURN_OUT, 60);
                    }
                } else {
                    s_state = OBST_STATE_IDLE;
                    return false;
                }
            }
            if (now - s_stage_start_ms > 200) {
                s_state = OBST_STATE_IDLE;
                return false;
            }
            return true;
        }

        case OBST_STATE_TURN_OUT: {
            bool reached = rotate_toward_yaw(s_target_yaw_deg, s_cfg.turn_pwm, 3.0f);
            if (reached || (now - s_stage_start_ms > 1800)) {
                enter_stage(OBST_STATE_DIAG_OUT, 60);
            }
            return true;
        }

        case OBST_STATE_DIAG_OUT: {
            drive_heading_hold(s_cfg.cruise_pwm, s_target_yaw_deg);
            float traveled = bsp_encoder_get_distance_mm() - s_stage_start_mm;
            if (traveled >= s_cfg.diag_out_mm || (now - s_stage_start_ms > 2000)) {
                s_target_yaw_deg = s_base_yaw_deg;
                enter_stage(OBST_STATE_TURN_PARALLEL, 60);
            }
            return true;
        }

        case OBST_STATE_TURN_PARALLEL: {
            bool reached = rotate_toward_yaw(s_target_yaw_deg, s_cfg.turn_pwm, 3.0f);
            if (reached || (now - s_stage_start_ms > 1800)) {
                enter_stage(OBST_STATE_PASS_PARALLEL, 60);
            }
            return true;
        }

        case OBST_STATE_PASS_PARALLEL: {
            drive_heading_hold(s_cfg.cruise_pwm, s_base_yaw_deg);
            float traveled = bsp_encoder_get_distance_mm() - s_stage_start_mm;

            uint16_t inner_mm = (s_dir == BYPASS_DIR_RIGHT) ? d_l : d_r;
            bool inner_still_sees = (inner_mm <= s_cfg.side_clear_mm);

            bool min_done = (traveled >= s_cfg.pass_parallel_min_mm);
            bool max_done = (traveled >= s_cfg.pass_parallel_max_mm) || (now - s_stage_start_ms > 3200);

            if ((min_done && !inner_still_sees) || max_done) {
                s_target_yaw_deg = (s_dir == BYPASS_DIR_RIGHT)
                                   ? (s_base_yaw_deg + s_cfg.turn_in_deg)
                                   : (s_base_yaw_deg - s_cfg.turn_in_deg);
                enter_stage(OBST_STATE_TURN_IN, 60);
            }
            return true;
        }

        case OBST_STATE_TURN_IN: {
            bool reached = rotate_toward_yaw(s_target_yaw_deg, s_cfg.turn_pwm, 3.0f);
            if (reached || (now - s_stage_start_ms > 1800)) {
                enter_stage(OBST_STATE_SEARCH_LINE, 50);
            }
            return true;
        }

        case OBST_STATE_SEARCH_LINE: {
            drive_heading_hold(s_cfg.search_pwm, s_target_yaw_deg);
            uint8_t raw = bsp_tracker_read_raw();
            float cur_mm = bsp_encoder_get_distance_mm();
            float traveled = cur_mm - s_stage_start_mm;

            // 车头长悬臂补偿（探头在后轮轴前 182mm）：
            // 外侧探头首次碰到黑线后，继续前探 55mm（或直到中间探头 S2/S3/S4 压线），
            // 让后轮轴跨近黑线再回正，彻底避免原地旋转把车头甩出黑线 10cm！
            if (!s_line_touched && raw != 0) {
                s_line_touched  = true;
                s_touch_dist_mm = cur_mm;
                s_touch_time_ms = now;
            }

            if (s_line_touched) {
                bool center_hit   = ((raw & 0b01110) != 0);
                bool advance_done = ((cur_mm - s_touch_dist_mm) >= 55.0f) || (now - s_touch_time_ms >= 260);
                if (center_hit || advance_done) {
                    s_target_yaw_deg = s_base_yaw_deg;
                    app_pid_reset(NULL);
                    app_pid_seed_last_error((s_dir == BYPASS_DIR_RIGHT) ? -3.0f : +3.0f, NULL);
                    enter_stage(OBST_STATE_ALIGN_LINE, 40);
                    return true;
                }
            }

            if (traveled >= 440.0f || (now - s_stage_start_ms > 2600)) {
                s_target_yaw_deg = s_base_yaw_deg;
                app_pid_reset(NULL);
                app_pid_seed_last_error((s_dir == BYPASS_DIR_RIGHT) ? -3.0f : +3.0f, NULL);
                enter_stage(OBST_STATE_ALIGN_LINE, 40);
            }
            return true;
        }

        case OBST_STATE_ALIGN_LINE: {
            uint8_t raw = bsp_tracker_read_raw();
            bool centered = ((raw & 0b01110) != 0);
            float yaw_err = fabsf(app_mpu_get_yaw() - s_base_yaw_deg);

            if (raw != 0) {
                // 只要任意探头见线，立即用 65% 速度的闭环 PID 向前把后轮轴顺滑拉上黑线！
                app_pid_track_step(NULL, dt, 0.65f, NULL, NULL);
                if (centered && (yaw_err <= 14.0f || (now - s_stage_start_ms > 450))) {
                    finish_bypass(now);
                    return true;
                }
            } else {
                // 若瞬时脱线，慢速原地回正至赛道基准航向（yaw_ok 且满 500ms 后交由带方向记忆的 PID 寻回黑线）
                bool yaw_ok = rotate_toward_yaw(s_base_yaw_deg, (int16_t)(s_cfg.turn_pwm * 0.8f), 8.0f);
                if (yaw_ok && (now - s_stage_start_ms > 500)) {
                    finish_bypass(now);
                    return true;
                }
            }

            if (now - s_stage_start_ms > 1200) {
                finish_bypass(now);
            }
            return true;
        }

        default:
            s_state = OBST_STATE_IDLE;
            return false;
    }
}

ObstacleState_t app_obstacle_get_state(void) {
    return s_state;
}

BypassDirection_t app_obstacle_get_direction(void) {
    return s_dir;
}

uint8_t app_obstacle_get_cleared_count(void) {
    return s_cleared_count;
}

const char* app_obstacle_get_state_name(void) {
    switch (s_state) {
        case OBST_STATE_CONFIRM:       return "OBS-CHK";
        case OBST_STATE_TURN_OUT:      return "OBS-OUT";
        case OBST_STATE_DIAG_OUT:      return "OBS-DIG";
        case OBST_STATE_TURN_PARALLEL: return "OBS-PAR";
        case OBST_STATE_PASS_PARALLEL: return "OBS-PAS";
        case OBST_STATE_TURN_IN:       return "OBS-IN";
        case OBST_STATE_SEARCH_LINE:   return "OBS-SRC";
        case OBST_STATE_ALIGN_LINE:    return "OBS-ALN";
        default:                       return "TRACK";
    }
}
