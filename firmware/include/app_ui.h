/**
 * @file app_ui.h
 * @brief 0.96寸 I2C OLED 实时仪表盘 (纯定点整数格式化，零 %f 空白 Bug，零悬垂指针)
 * @note 硬件引脚：PB6(SCL) / PB7(SDA), 地址 0x3C
 *       - 支持显示三路 VL53L0X (L/C/R)、电池电压 (PB0)、速度档位 (SAFE/FAST)、五路循迹、编码器与偏航角
 *       - 所有字符串严格控制在 128px 屏宽内无截断
 *       - 比赛高速/避障/刹车期间支持可配置刷屏节流，避免 25ms I2C 刷新阻塞关键动作
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UI_PAGE_MENU = 0,
    UI_PAGE_RUN,
    UI_PAGE_SELFTEST,
    UI_PAGE_FINISH
} UiPage_t;

typedef struct {
    UiPage_t page;

    uint32_t run_time_ms;
    char     state_str[16];         ///< 固定字符数组，彻底杜绝栈悬垂指针！

    uint8_t  tracker_raw;
    float    tracker_error;
    bool     tracker_black_high;

    float    distance_m;
    float    speed_cms;

    // 三路 VL53L0X 激光 ToF 测距与在线标志
    uint16_t tof_left_mm;
    uint16_t tof_center_mm;
    uint16_t tof_right_mm;
    bool     tof_left_ok;
    bool     tof_center_ok;
    bool     tof_right_ok;
    uint8_t  obstacles_cleared;

    // 电池电压与档位
    uint16_t bat_centivolts;        ///< 例如 1185 代表 11.85V
    bool     bat_low;
    bool     fast_profile;          ///< false=SAFE, true=FAST

    // 姿态与编码器/按键
    float    yaw_deg;
    bool     mpu_online;
    int32_t  enc_left_total;
    int32_t  enc_right_total;
    bool     key1_down;
    bool     key2_down;
    bool     key3_down;
} AppUiData_t;

bool app_ui_init(void);
void app_ui_set_page(UiPage_t page);
UiPage_t app_ui_get_page(void);
void app_ui_update_data(const AppUiData_t *data);

/**
 * @brief 非阻塞渲染屏幕
 * @param force_render 强制立即刷新 (切页或倒计时跳秒时传 true)
 * @param min_interval_ms 最小刷新间隔 (Menu/SelfTest 推荐 120ms，比赛巡航推荐 350ms 降干扰)
 */
void app_ui_render(bool force_render = false, uint32_t min_interval_ms = 120);

void app_ui_show_splash(const char *version = "v3.0");

#ifdef __cplusplus
}
#endif
