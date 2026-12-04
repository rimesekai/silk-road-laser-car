/**
 * @file main.cpp
 * @brief STM32F103C8T6 丝路循迹避障智能小车（激光测距版 v3.0）顶层系统主程序
 * @note 100% 严格对齐《寻迹避障小车（激光测距版）部件接线与安装孔位表.docx》与 car.step
 *
 * 相比 v2.0 的全部核心修复与升级：
 * 1. 彻底禁用 USART1(PA9/PA10)，彻底消除对左编码器 PA9 (TIM1_CH2) 的引脚冲突；
 * 2. 原子写入 AFIO->MAPR，彻底消除二次重映射反手重开 JTAG 导致 K1/K2/PB4 失效的硅片陷阱；
 * 3. 编码器采用单一真源 32 位累计快照，彻底消除里程/速度/航向互吞清零 Bug；
 * 4. 三路 VL53L0X (0x30/0x31/0x32) 真非阻塞连续测距 + 60~600mm 遮光筒滤波 + 3 点中值滤波；
 * 5. 四段式梯形避障（修复 PASS_FORWARD 正反馈符号、修复真新帧确认、补齐每阶段超时保护）；
 * 6. 编码器监测零反弹终点急刹（绕障期间自动挂起、速度归零即切 TB6612 短路抱死）；
 * 7. PB0 电池电压实时监测、低压报警与电机 PWM 电压前馈补偿；
 * 8. 严格固定 100Hz (10ms) 控制周期调度；RUNNING 全程（巡航/避障/刹车）暂停 OLED 刷屏，
 *    消除终点刹车第二帧确认被 ~25ms I2C 刷屏推迟、错过 20mm 压线窗口的丢分风险；
 * 9. OLED 纯定点整数格式化（彻底修复 STM32 newlib-nano %f 空白 Bug），固定 state_str 消除悬垂指针。
 *
 * 按键操作速查：
 * - [主菜单 MENU]
 *     K1 短按：进入 Mode 1 比赛就绪 (READY)
 *     K2 短按：进入 Mode 0 硬件全检诊断 (SELFTEST)
 *     K3 短按：切换比赛速度档位 SAFE(保底) / FAST(冲刺)
 *     K3 长按：切换五路循迹黑线有效极性 (H/L)
 * - [Mode 0 硬件全检 SELFTEST]
 *     K2 短按：步进切换电机测试 (停止 -> 左转 -> 右转 -> 双前 -> 双退 -> 短路抱死)
 *     K1 短按：直达 Mode 1 比赛就绪 (READY)
 *     K3 短按：编码器与偏航角归零（方便手转轮胎 1 圈标定 PPR）
 *     K3 长按：安全停机并返回主菜单
 * - [Mode 1 比赛就绪 READY -> 倒计时 -> 巡航 RUNNING]
 *     K1 短按：启动 3 秒声光倒计时自动发车
 *     K3 短按：在 READY 页切换 SAFE/FAST；运行中任意时刻按 K3 立即触发紧急急停 (E-STOP)
 *     K3 长按：在 READY 页返回主菜单
 * - [紧急急停 E-STOP]
 *     急停后立即短路抱死并保持；等触发急停的 K3 完全松开（释放事件被丢弃）后，
 *     K1 短按解锁返回主菜单——防止松键 CLICK 误回菜单把抱死释放成滑行
 */

#include <Arduino.h>
#include <string.h>
#include "bsp.h"
#include "app.h"

// ==============================================================================
// 1. 顶层状态与自检子阶段定义
// ==============================================================================
enum SystemState_t {
    SYS_STATE_BOOT = 0,
    SYS_STATE_MENU,
    SYS_STATE_SELFTEST,
    SYS_STATE_RACE_READY,
    SYS_STATE_RACE_COUNTDOWN,
    SYS_STATE_RACE_RUNNING,
    SYS_STATE_RACE_FINISHED,
    SYS_STATE_ESTOP
};

enum SelfTestMotorStage_t {
    TEST_MOT_STOP = 0,
    TEST_MOT_LEFT_FWD,
    TEST_MOT_RIGHT_FWD,
    TEST_MOT_BOTH_FWD,
    TEST_MOT_BOTH_REV,
    TEST_MOT_SHORT_BRAKE,
    TEST_MOT_STAGE_COUNT
};

static const char *s_mot_stage_names[TEST_MOT_STAGE_COUNT] = {
    "M:STOP",
    "M:L-FWD",
    "M:R-FWD",
    "M:BOTH-F",
    "M:BOTH-R",
    "M:BRAKE"
};

// ==============================================================================
// 2. 全局运行态与固定 100Hz 调度节拍变量
// ==============================================================================
static constexpr uint32_t CONTROL_PERIOD_MS = 10;   ///< 严格 100Hz (10ms) 控制周期

static SystemState_t        s_sys_state = SYS_STATE_BOOT;
static SelfTestMotorStage_t s_test_stage = TEST_MOT_STOP;
static AppUiData_t          s_telemetry;

static uint32_t s_last_ctrl_ms       = 0;
static uint32_t s_race_start_ms      = 0;
static uint32_t s_countdown_start_ms = 0;
static int8_t   s_last_countdown_sec = -1;
static bool     s_countdown_gyro_cal = false;
static bool     s_estop_wait_k3_release = false;

// 独立编码器里程快照（绝不与其他模块竞争）
static int32_t  s_prev_speed_enc_sum = 0;
static float    s_total_dist_m       = 0.0f;
static float    s_current_speed_cms  = 0.0f;

static void set_state_label(const char *label) {
    strncpy(s_telemetry.state_str, label, sizeof(s_telemetry.state_str) - 1);
    s_telemetry.state_str[sizeof(s_telemetry.state_str) - 1] = '\0';
}

// ==============================================================================
// 3. 遥测数据同步（纯只读，无副作用）
// ==============================================================================
static void sync_telemetry_readonly(void) {
    s_telemetry.tracker_raw        = bsp_tracker_read_raw();
    s_telemetry.tracker_error      = app_pid_compute_raw_error(s_telemetry.tracker_raw, NULL);
    s_telemetry.tracker_black_high = bsp_tracker_get_polarity();

    s_telemetry.tof_left_mm        = bsp_tof_get_left_mm();
    s_telemetry.tof_center_mm      = bsp_tof_get_center_mm();
    s_telemetry.tof_right_mm       = bsp_tof_get_right_mm();
    s_telemetry.tof_left_ok        = bsp_tof_is_online(TOF_CH_LEFT);
    s_telemetry.tof_center_ok      = bsp_tof_is_online(TOF_CH_CENTER);
    s_telemetry.tof_right_ok       = bsp_tof_is_online(TOF_CH_RIGHT);
    s_telemetry.obstacles_cleared  = app_obstacle_get_cleared_count();

    s_telemetry.bat_centivolts     = bsp_battery_get_centivolts();
    s_telemetry.bat_low            = bsp_battery_is_low();
    s_telemetry.fast_profile       = (app_pid_get_profile() == RACE_PROFILE_FAST);

    s_telemetry.yaw_deg            = app_mpu_get_yaw();
    s_telemetry.mpu_online         = app_mpu_is_hardware_online();
    s_telemetry.enc_left_total     = bsp_encoder_get_left_total();
    s_telemetry.enc_right_total    = bsp_encoder_get_right_total();

    s_telemetry.key1_down          = bsp_key_is_down(KEY_ID_1);
    s_telemetry.key2_down          = bsp_key_is_down(KEY_ID_2);
    s_telemetry.key3_down          = bsp_key_is_down(KEY_ID_3);
}

// ==============================================================================
// 4. 状态切换统一入口
// ==============================================================================
static void switch_system_state(SystemState_t next_state) {
    s_sys_state = next_state;

    switch (next_state) {
        case SYS_STATE_MENU:
            bsp_motor_stop();
            s_telemetry.page = UI_PAGE_MENU;
            set_state_label("MENU");
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
            break;

        case SYS_STATE_SELFTEST:
            s_test_stage = TEST_MOT_STOP;
            bsp_motor_stop();
            s_telemetry.page = UI_PAGE_SELFTEST;
            set_state_label(s_mot_stage_names[s_test_stage]);
            bsp_buzzer_beep(60);
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
            break;

        case SYS_STATE_RACE_READY:
            bsp_motor_stop();
            s_telemetry.page = UI_PAGE_RUN;
            set_state_label("READY");
            s_telemetry.run_time_ms = 0;
            s_telemetry.distance_m  = 0.0f;
            s_telemetry.speed_cms   = 0.0f;
            bsp_buzzer_beep(80);
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
            break;

        case SYS_STATE_RACE_COUNTDOWN:
            bsp_motor_stop();
            (void)bsp_key_get_event(KEY_ID_3);
            s_countdown_start_ms = millis();
            s_last_countdown_sec = -1;
            s_countdown_gyro_cal = false;
            s_telemetry.page = UI_PAGE_RUN;
            set_state_label("COUNT");
            break;

        case SYS_STATE_RACE_RUNNING:
            bsp_encoder_reset();
            app_mpu_reset_yaw();
            app_pid_reset(NULL);
            app_obstacle_reset();
            app_brake_reset();
            (void)bsp_key_get_event(KEY_ID_3);

            s_prev_speed_enc_sum = 0;
            s_total_dist_m       = 0.0f;
            s_current_speed_cms  = 0.0f;
            s_race_start_ms      = millis();
            s_telemetry.page     = UI_PAGE_RUN;
            set_state_label("TRACK");
            break;

        case SYS_STATE_RACE_FINISHED:
            bsp_motor_brake();
            s_telemetry.page = UI_PAGE_FINISH;
            set_state_label("FINISH");
            bsp_buzzer_beep_pattern(3, 80, 80); // 终点胜利三响（仅此处鸣响一次，不重复）
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
            break;

        case SYS_STATE_ESTOP:
            app_brake_emergency_stop();
            // 若因按下 K3 进入急停，锁存等待松键后再排空事件，防止松键产生的 CLICK 误退回菜单或漏入主菜单
            s_estop_wait_k3_release = bsp_key_is_down(KEY_ID_3);
            (void)bsp_key_get_event(KEY_ID_3);
            (void)bsp_key_get_event(KEY_ID_1);
            s_telemetry.page = UI_PAGE_RUN;
            set_state_label("E-STOP");
            bsp_buzzer_beep_pattern(2, 180, 90);
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
            break;

        default:
            break;
    }
}

// ==============================================================================
// 5. 各模式 100Hz 处理逻辑
// ==============================================================================
static void handle_state_menu(void) {
    if (bsp_key_was_clicked(KEY_ID_1)) {
        switch_system_state(SYS_STATE_RACE_READY);
        return;
    }
    if (bsp_key_was_clicked(KEY_ID_2)) {
        switch_system_state(SYS_STATE_SELFTEST);
        return;
    }
    if (bsp_key_was_long_pressed(KEY_ID_3)) {
        // 长按 K3：翻转五路循迹极性（应对不同厂家 TCRT5000 高低电平相反）
        bsp_tracker_set_polarity(!bsp_tracker_get_polarity());
        bsp_buzzer_beep_pattern(2, 50, 50);
    } else if (bsp_key_was_clicked(KEY_ID_3)) {
        // 短按 K3：一键切换 SAFE(保底求稳) / FAST(竞速冲刺)
        RaceSpeedProfile_t next_prof = (app_pid_get_profile() == RACE_PROFILE_SAFE)
                                       ? RACE_PROFILE_FAST
                                       : RACE_PROFILE_SAFE;
        app_pid_apply_profile(next_prof, NULL);
        bsp_buzzer_beep(next_prof == RACE_PROFILE_FAST ? 120 : 40);
    }

    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
    app_ui_render(false, 120);
}

static void handle_state_selftest(void) {
    // K2 短按：步进电机方向与抱死验证
    if (bsp_key_was_clicked(KEY_ID_2)) {
        s_test_stage = (SelfTestMotorStage_t)(((int)s_test_stage + 1) % TEST_MOT_STAGE_COUNT);
        switch (s_test_stage) {
            case TEST_MOT_STOP:        bsp_motor_stop();                break;
            case TEST_MOT_LEFT_FWD:    bsp_motor_set_speed(165, 0);     break;
            case TEST_MOT_RIGHT_FWD:   bsp_motor_set_speed(0, 165);     break;
            case TEST_MOT_BOTH_FWD:    bsp_motor_set_speed(165, 165);   break;
            case TEST_MOT_BOTH_REV:    bsp_motor_set_speed(-165, -165); break;
            case TEST_MOT_SHORT_BRAKE: bsp_motor_brake();               break;
            default:                   bsp_motor_stop();                break;
        }
        set_state_label(s_mot_stage_names[s_test_stage]);
        bsp_buzzer_beep(35);
    }

    // K1 短按：直达比赛就绪
    if (bsp_key_was_clicked(KEY_ID_1)) {
        switch_system_state(SYS_STATE_RACE_READY);
        return;
    }

    // K3 长按退回主菜单；K3 短按清零编码器与偏航角（非破坏性事件检测，互不干扰！）
    if (bsp_key_was_long_pressed(KEY_ID_3)) {
        switch_system_state(SYS_STATE_MENU);
        return;
    }
    if (bsp_key_was_clicked(KEY_ID_3)) {
        bsp_encoder_reset();
        app_mpu_recalibrate(); // 自检页按 K3 同步重校陀螺仪静止零偏并清零航向/编码器
        bsp_buzzer_beep(45);
    }

    // 任意一路激光进入 180mm 内时短促滴声辅助验机
    static uint32_t s_last_prox_beep = 0;
    if (bsp_tof_get_left_mm() < 180 || bsp_tof_get_center_mm() < 180 || bsp_tof_get_right_mm() < 180) {
        if (millis() - s_last_prox_beep > 300) {
            bsp_buzzer_beep(20);
            s_last_prox_beep = millis();
        }
    }

    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
    app_ui_render(false, 120);
}

static void handle_state_race_ready(void) {
    if (bsp_key_was_clicked(KEY_ID_1)) {
        switch_system_state(SYS_STATE_RACE_COUNTDOWN);
        return;
    }
    if (bsp_key_was_long_pressed(KEY_ID_3)) {
        switch_system_state(SYS_STATE_MENU);
        return;
    }
    if (bsp_key_was_clicked(KEY_ID_3)) {
        RaceSpeedProfile_t next_prof = (app_pid_get_profile() == RACE_PROFILE_SAFE)
                                       ? RACE_PROFILE_FAST
                                       : RACE_PROFILE_SAFE;
        app_pid_apply_profile(next_prof, NULL);
        bsp_buzzer_beep(next_prof == RACE_PROFILE_FAST ? 120 : 40);
    }

    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
    app_ui_render(false, 150);
}

static void handle_state_race_countdown(void) {
    if (bsp_key_was_clicked(KEY_ID_3)) {
        switch_system_state(SYS_STATE_RACE_READY);
        return;
    }

    uint32_t elapsed = millis() - s_countdown_start_ms;
    int8_t rem = 3 - (int8_t)(elapsed / 1000);

    // 倒计时过 800ms 后（手指已离开 K1，车身在起跑线上 100% 静止），自动重新校准陀螺仪零偏，
    // 彻底消除刚开机手扶车身拨电源开关导致的零偏污染！
    if (!s_countdown_gyro_cal && elapsed >= 800) {
        s_countdown_gyro_cal = true;
        app_mpu_recalibrate();
    }

    if (rem > 0) {
        if (rem != s_last_countdown_sec) {
            s_last_countdown_sec = rem;
            bsp_buzzer_beep(70);
            char tmp[16];
            snprintf(tmp, sizeof(tmp), "GO: %d", (int)rem);
            set_state_label(tmp); // 安全拷贝进固定字符数组，零悬垂指针
            sync_telemetry_readonly();
            app_ui_update_data(&s_telemetry);
            app_ui_render(true, 0);
        }
    } else {
        bsp_buzzer_beep(220);
        switch_system_state(SYS_STATE_RACE_RUNNING);
    }
}

static void handle_state_race_running(float dt) {
    // 1. K3 任意时刻一键急停
    if (bsp_key_was_clicked(KEY_ID_3) || bsp_key_is_down(KEY_ID_3)) {
        switch_system_state(SYS_STATE_ESTOP);
        return;
    }

    // 2. 基于编码器 32 位 total 快照计算精准总里程与瞬时车速 (cm/s)
    int32_t enc_sum = bsp_encoder_get_left_total() + bsp_encoder_get_right_total();
    int32_t d_sum   = enc_sum - s_prev_speed_enc_sum;
    s_prev_speed_enc_sum = enc_sum;

    float d_mm = (float)d_sum * 0.5f * CAR_MM_PER_PULSE;
    s_total_dist_m = bsp_encoder_get_distance_mm() * 0.001f;
    float inst_cms = (d_mm * 0.1f) / dt;
    s_current_speed_cms = 0.7f * s_current_speed_cms + 0.3f * inst_cms;

    s_telemetry.run_time_ms = millis() - s_race_start_ms;
    s_telemetry.distance_m  = s_total_dist_m;
    s_telemetry.speed_cms   = s_current_speed_cms;

    // 3. 终点线识别与零反弹急刹判定（绕障过程中自动屏蔽防误触）
    bool in_obstacle = (app_obstacle_get_state() != OBST_STATE_IDLE);
    bool braking = app_brake_update(s_total_dist_m, in_obstacle);
    if (braking) {
        if (app_brake_is_stopped()) {
            switch_system_state(SYS_STATE_RACE_FINISHED);
            return;
        }
        set_state_label("BRAKE");
        // 刹车瞬间禁止刷 OLED，保证 100% CPU 响应刹车速度归零检测！
        return;
    }

    // 4. 三路 VL53L0X 四段式梯形避障状态机
    bool bypassing = app_obstacle_update(dt);
    if (bypassing) {
        set_state_label(app_obstacle_get_state_name());
        // 避障精准转向与越障期间暂停 OLED 全屏 I2C 刷屏，彻底消除 25ms 卡顿！
        return;
    }

    // 5. 常规 5 路加权自适应 PID 循迹
    set_state_label("TRACK");
    app_pid_track_step(NULL, dt, 1.0f, NULL, NULL);

    // 6. RUNNING 全程暂停 OLED 刷屏：终点线仅 20mm 宽，0.65m/s 下压线约 31ms，
    //    而一次 1KB sendBuffer 的 I2C 传输阻塞 ~25ms，足以把刹车 CONFIRM 第二帧检查
    //    从 +10ms 推迟到 +35ms、错过压线窗口导致冲线不停（20 分停止分归零）。
    //    遥测仍在每拍同步，FINISH / E-STOP 切页时会以 force render 一次性刷新整屏。
    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
}

static void handle_state_race_finished(void) {
    bsp_motor_brake();
    if (bsp_key_was_clicked(KEY_ID_1) || bsp_key_was_clicked(KEY_ID_3)) {
        switch_system_state(SYS_STATE_MENU);
        return;
    }
    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
    app_ui_render(false, 300);
}

static void handle_state_estop(void) {
    bsp_motor_brake();

    // 必须等触发急停的 K3 彻底松开并丢弃本次释放事件，再允许 K1 主动解锁返回菜单
    if (s_estop_wait_k3_release) {
        if (!bsp_key_is_down(KEY_ID_3)) {
            (void)bsp_key_get_event(KEY_ID_3);
            s_estop_wait_k3_release = false;
        }
    } else if (bsp_key_was_clicked(KEY_ID_1)) {
        switch_system_state(SYS_STATE_MENU);
        return;
    }

    sync_telemetry_readonly();
    app_ui_update_data(&s_telemetry);
    app_ui_render(false, 250);
}

// ==============================================================================
// 6. 系统入口 setup / loop
// ==============================================================================
void setup(void) {
    // 重要：严禁调用 Serial.begin()！USART1_TX 位于 PA9，与左轮编码器 B 相冲突！
    memset(&s_telemetry, 0, sizeof(s_telemetry));

    // 1. 初始化底层外设（含 AFIO 原子重映射、电池 ADC、电机、编码器、循迹、I2C 恢复与三路 VL53L0X）
    bsp_init();

    // 2. 初始化上层算法与 OLED UI（含极简 MPU6050 静止零偏校准，请保持车身静止约 0.3s）
    app_init();

    // 3. 开机传感器自检提示音：3路 ToF + MPU 全在线短鸣 2 声，任一离线长鸣 3 声告警
    bool all_sensors_ok = bsp_tof_is_online(TOF_CH_LEFT) &&
                          bsp_tof_is_online(TOF_CH_CENTER) &&
                          bsp_tof_is_online(TOF_CH_RIGHT) &&
                          app_mpu_is_hardware_online();
    if (all_sensors_ok) {
        bsp_buzzer_beep_pattern(2, 50, 50);
    } else {
        bsp_buzzer_beep_pattern(3, 220, 120);
    }

    // 4. 展示欢迎启动屏 1.2 秒（期间保持蜂鸣器与后台更新正常运作）
    uint32_t t0 = millis();
    while (millis() - t0 < 1200) {
        bsp_update();
        delay(5);
    }

    s_last_ctrl_ms = millis();
    switch_system_state(SYS_STATE_MENU);
}

void loop(void) {
    // 高频非阻塞底层服务（按键、蜂鸣器、编码器防溢出累计、三路 VL53L0X 中断标志轮询、电池 ADC）
    bsp_update();

    // 严格固定 10ms (100Hz) 控制节拍调度：保证 PID 微分项、斜率限幅、陀螺仪积分完全稳定
    uint32_t now_ms = millis();
    if (now_ms - s_last_ctrl_ms < CONTROL_PERIOD_MS) {
        return;
    }
    float dt = (float)(now_ms - s_last_ctrl_ms) * 0.001f;
    s_last_ctrl_ms = now_ms;
    if (dt < 0.005f || dt > 0.05f) {
        dt = 0.01f;
    }

    // 唯一调用点：100Hz 刷新 MPU6050 2字节 GYRO_Z 与编码器航向角
    app_mpu_update();

    switch (s_sys_state) {
        case SYS_STATE_MENU:           handle_state_menu();            break;
        case SYS_STATE_SELFTEST:       handle_state_selftest();        break;
        case SYS_STATE_RACE_READY:     handle_state_race_ready();      break;
        case SYS_STATE_RACE_COUNTDOWN: handle_state_race_countdown();  break;
        case SYS_STATE_RACE_RUNNING:   handle_state_race_running(dt);  break;
        case SYS_STATE_RACE_FINISHED:  handle_state_race_finished();   break;
        case SYS_STATE_ESTOP:          handle_state_estop();           break;
        default:                       switch_system_state(SYS_STATE_MENU); break;
    }
}
