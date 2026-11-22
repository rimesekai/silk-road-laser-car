/**
 * @file app.h
 * @brief STM32F103C8T6 丝路循迹避障小车（激光测距版 v3.0）上层应用统一入口
 */

#pragma once

#include "bsp.h"
#include "app_mpu6050.h"
#include "app_pid.h"
#include "app_obstacle.h"
#include "app_brake.h"
#include "app_ui.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_init(void);

#ifdef __cplusplus
}
#endif
