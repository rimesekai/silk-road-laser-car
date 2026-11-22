/**
 * @file app.cpp
 * @brief 上层算法与应用模块统一初始化
 */

#include "app.h"

void app_init(void) {
    app_mpu_init();
    app_pid_init(NULL);
    app_obstacle_init(NULL);
    app_brake_init(NULL);
    app_ui_init();
    app_ui_show_splash("v3.0");
}
