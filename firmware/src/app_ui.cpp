/**
 * @file app_ui.cpp
 * @brief 0.96寸 SSD1306 OLED 实时仪表盘实现（纯定点整数格式化，全面兼容 STM32 newlib-nano）
 */

#include "app_ui.h"
#include "bsp_tof.h"
#include <U8g2lib.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

static AppUiData_t s_ui;
static uint32_t    s_last_render_ms = 0;
static bool        s_oled_ok = false;

// 将单路 ToF 毫米值格式化为 2 字符："--"离线, "++"无障碍, "06"~"60"厘米
static void fmt_tof_2ch(char out[3], bool online, uint16_t mm) {
    if (!online) {
        out[0] = '-'; out[1] = '-'; out[2] = '\0';
        return;
    }
    if (mm >= TOF_NO_OBSTACLE_MM || mm > TOF_VALID_MAX_MM) {
        out[0] = '>'; out[1] = '6'; out[2] = '\0'; // >60cm 无障碍
        return;
    }
    uint16_t cm = (mm + 5) / 10;
    if (cm > 99) cm = 99;
    out[0] = (char)('0' + (cm / 10));
    out[1] = (char)('0' + (cm % 10));
    out[2] = '\0';
}

bool app_ui_init(void) {
    // Wire 已由 bsp_tof_init() 完成总线恢复与 400kHz 初始化，此处仅设置 U8g2 时钟
    u8g2.setBusClock(400000);
    s_oled_ok = u8g2.begin();

    memset(&s_ui, 0, sizeof(s_ui));
    s_ui.page = UI_PAGE_MENU;
    strncpy(s_ui.state_str, "MENU", sizeof(s_ui.state_str) - 1);
    s_last_render_ms = 0;
    return s_oled_ok;
}

void app_ui_set_page(UiPage_t page) {
    s_ui.page = page;
}

UiPage_t app_ui_get_page(void) {
    return s_ui.page;
}

void app_ui_update_data(const AppUiData_t *data) {
    if (data != NULL) {
        s_ui = *data;
        s_ui.state_str[sizeof(s_ui.state_str) - 1] = '\0';
    }
}

void app_ui_show_splash(const char *version) {
    if (!s_oled_ok) return;
    char buf[24];

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(14, 18, "SILK ROAD ToF");
    u8g2.drawHLine(0, 22, 128);

    u8g2.setFont(u8g2_font_6x10_tr);
    snprintf(buf, sizeof(buf), "STM32F103 %s", version ? version : "v3.0");
    u8g2.drawStr(14, 38, buf);
    u8g2.drawStr(14, 52, "3xVL53L0X + MPU6050");
    u8g2.sendBuffer();
}

static void render_menu_page(void) {
    char buf[36];
    uint16_t v_int = s_ui.bat_centivolts / 100;
    uint16_t v_dec = (s_ui.bat_centivolts % 100) / 10;

    u8g2.setFont(u8g2_font_6x10_tr);
    snprintf(buf, sizeof(buf), "SILK ROAD v3  %2u.%uV", v_int, v_dec);
    u8g2.drawStr(2, 10, buf);
    u8g2.drawHLine(0, 13, 128);

    snprintf(buf, sizeof(buf), "K1: Race Mode [%s]", s_ui.fast_profile ? "FAST" : "SAFE");
    u8g2.drawStr(2, 28, buf);

    u8g2.drawStr(2, 41, "K2: SelfTest (Mode0)");

    snprintf(buf, sizeof(buf), "K3:Spd  Hold:Pol[%c]", s_ui.tracker_black_high ? 'H' : 'L');
    u8g2.drawStr(2, 54, buf);

    if (s_ui.bat_low) {
        uint16_t warn10 = (uint16_t)(BATTERY_LOW_WARNING_V * 10.0f + 0.5f);
        snprintf(buf, sizeof(buf), "!! LOW BATTERY <%u.%uV",
                 (unsigned)(warn10 / 10), (unsigned)(warn10 % 10));
        u8g2.drawStr(2, 64, buf);
    } else {
        snprintf(buf, sizeof(buf), "ToF:%d%d%d MPU:%s",
                 s_ui.tof_left_ok ? 1 : 0,
                 s_ui.tof_center_ok ? 1 : 0,
                 s_ui.tof_right_ok ? 1 : 0,
                 s_ui.mpu_online ? "OK" : "NO");
        u8g2.drawStr(2, 64, buf);
    }
}

static void render_run_page(void) {
    char buf[36];
    char tl[3], tc[3], tr[3];
    fmt_tof_2ch(tl, s_ui.tof_left_ok,   s_ui.tof_left_mm);
    fmt_tof_2ch(tc, s_ui.tof_center_ok, s_ui.tof_center_mm);
    fmt_tof_2ch(tr, s_ui.tof_right_ok,  s_ui.tof_right_mm);

    u8g2.setFont(u8g2_font_6x10_tr);

    // 顶栏：状态 + 计时(秒.十分秒) + 5路红外黑线指示块
    snprintf(buf, sizeof(buf), "%-7s", s_ui.state_str);
    u8g2.drawStr(0, 10, buf);

    uint32_t sec = s_ui.run_time_ms / 1000;
    uint32_t tenth = (s_ui.run_time_ms % 1000) / 100;
    snprintf(buf, sizeof(buf), "%2lu.%lus", (unsigned long)sec, (unsigned long)tenth);
    u8g2.drawStr(48, 10, buf);

    for (uint8_t i = 0; i < 5; i++) {
        uint8_t x = 97 + i * 6;
        if (s_ui.tracker_raw & (1 << i)) {
            u8g2.drawBox(x, 2, 5, 8);
        } else {
            u8g2.drawFrame(x, 2, 5, 8);
        }
    }
    u8g2.drawHLine(0, 13, 128);

    // 第2行：里程 + 电池电压 + 档位
    int32_t d_cm = (int32_t)(s_ui.distance_m * 100.0f);
    if (d_cm < 0) d_cm = 0;
    uint16_t v_int = s_ui.bat_centivolts / 100;
    uint16_t v_dec = (s_ui.bat_centivolts % 100) / 10;
    snprintf(buf, sizeof(buf), "D:%2ld.%02ldm %2u.%uV %s",
             (long)(d_cm / 100), (long)(d_cm % 100),
             v_int, v_dec,
             s_ui.fast_profile ? "FST" : "SAF");
    u8g2.drawStr(0, 25, buf);

    // 第3行：三路 ToF 激光距离 (cm)
    snprintf(buf, sizeof(buf), "L:%s C:%s R:%s cm", tl, tc, tr);
    u8g2.drawStr(0, 38, buf);

    // 第4行：偏航角 + 绕障计数
    int32_t yaw10 = (int32_t)(s_ui.yaw_deg * 10.0f);
    char y_sign = (yaw10 < 0) ? '-' : '+';
    if (yaw10 < 0) yaw10 = -yaw10;
    snprintf(buf, sizeof(buf), "Yaw:%c%3ld.%ld Obs:%u/4",
             y_sign, (long)(yaw10 / 10), (long)(yaw10 % 10),
             (unsigned)s_ui.obstacles_cleared);
    u8g2.drawStr(0, 51, buf);

    // 第5行：瞬时车速 + 姿态来源
    int32_t spd = (int32_t)(s_ui.speed_cms);
    snprintf(buf, sizeof(buf), "Spd:%3ldcm/s %s",
             (long)spd,
             s_ui.mpu_online ? "MPU:OK" : "ENC:OK");
    u8g2.drawStr(0, 63, buf);
}

static void render_selftest_page(void) {
    char buf[36];
    char tl[3], tc[3], tr[3];
    fmt_tof_2ch(tl, s_ui.tof_left_ok,   s_ui.tof_left_mm);
    fmt_tof_2ch(tc, s_ui.tof_center_ok, s_ui.tof_center_mm);
    fmt_tof_2ch(tr, s_ui.tof_right_ok,  s_ui.tof_right_mm);

    uint16_t v_int = s_ui.bat_centivolts / 100;
    uint16_t v_dec = (s_ui.bat_centivolts % 100) / 10;

    u8g2.setFont(u8g2_font_6x10_tr);
    snprintf(buf, sizeof(buf), "T0[%-8s] %2u.%uV", s_ui.state_str, v_int, v_dec);
    u8g2.drawStr(0, 10, buf);
    u8g2.drawHLine(0, 13, 128);

    // 第1行：5路循迹 + 极性 + 偏差
    int32_t err10 = (int32_t)(s_ui.tracker_error * 10.0f);
    char e_sign = (err10 < 0) ? '-' : '+';
    if (err10 < 0) err10 = -err10;
    snprintf(buf, sizeof(buf), "TRK:%c%c%c%c%c P:%c E:%c%ld.%ld",
             (s_ui.tracker_raw & 0x01) ? '1' : '.',
             (s_ui.tracker_raw & 0x02) ? '1' : '.',
             (s_ui.tracker_raw & 0x04) ? '1' : '.',
             (s_ui.tracker_raw & 0x08) ? '1' : '.',
             (s_ui.tracker_raw & 0x10) ? '1' : '.',
             s_ui.tracker_black_high ? 'H' : 'L',
             e_sign, (long)(err10 / 10), (long)(err10 % 10));
    u8g2.drawStr(0, 24, buf);

    // 第2行：三路 ToF 激光
    snprintf(buf, sizeof(buf), "TOF L:%s C:%s R:%s cm", tl, tc, tr);
    u8g2.drawStr(0, 36, buf);

    // 第3行：编码器累计脉冲（用于手转 1 圈标定 PPR）
    snprintf(buf, sizeof(buf), "E:L%-5ld R%-5ld",
             (long)s_ui.enc_left_total, (long)s_ui.enc_right_total);
    u8g2.drawStr(0, 49, buf);

    // 第4行：按键 + 偏航角 + MPU
    int32_t yaw_i = (int32_t)s_ui.yaw_deg;
    char ys = (yaw_i < 0) ? '-' : '+';
    if (yaw_i < 0) yaw_i = -yaw_i;
    snprintf(buf, sizeof(buf), "K:%d%d%d Y:%c%3ld %s",
             s_ui.key1_down ? 1 : 0,
             s_ui.key2_down ? 1 : 0,
             s_ui.key3_down ? 1 : 0,
             ys, (long)yaw_i,
             s_ui.mpu_online ? "MPU" : "NO-M");
    u8g2.drawStr(0, 62, buf);
}

static void render_finish_page(void) {
    char buf[36];

    u8g2.setFont(u8g2_font_7x14B_tr);
    u8g2.drawStr(20, 14, "** FINISH **");
    u8g2.drawHLine(0, 17, 128);

    u8g2.setFont(u8g2_font_6x10_tr);
    uint32_t sec  = s_ui.run_time_ms / 1000;
    uint32_t csec = (s_ui.run_time_ms % 1000) / 10;
    snprintf(buf, sizeof(buf), "Time : %3lu.%02lu s", (unsigned long)sec, (unsigned long)csec);
    u8g2.drawStr(4, 29, buf);

    int32_t d_cm = (int32_t)(s_ui.distance_m * 100.0f);
    if (d_cm < 0) d_cm = 0;
    snprintf(buf, sizeof(buf), "Dist : %2ld.%02ld m", (long)(d_cm / 100), (long)(d_cm % 100));
    u8g2.drawStr(4, 41, buf);

    uint16_t v_int = s_ui.bat_centivolts / 100;
    uint16_t v_dec = (s_ui.bat_centivolts % 100) / 10;
    snprintf(buf, sizeof(buf), "Obs:%u/4  Bat:%2u.%uV",
             (unsigned)s_ui.obstacles_cleared, v_int, v_dec);
    u8g2.drawStr(4, 52, buf);

    u8g2.drawStr(4, 63, "BRAKE LOCKED [K1/K3]");
}

void app_ui_render(bool force_render, uint32_t min_interval_ms) {
    if (!s_oled_ok) return;

    uint32_t now = millis();
    if (!force_render && (now - s_last_render_ms < min_interval_ms)) {
        return;
    }
    s_last_render_ms = now;

    u8g2.clearBuffer();
    switch (s_ui.page) {
        case UI_PAGE_MENU:     render_menu_page();     break;
        case UI_PAGE_RUN:      render_run_page();      break;
        case UI_PAGE_SELFTEST: render_selftest_page(); break;
        case UI_PAGE_FINISH:   render_finish_page();   break;
        default:               render_menu_page();     break;
    }
    u8g2.sendBuffer();
}
