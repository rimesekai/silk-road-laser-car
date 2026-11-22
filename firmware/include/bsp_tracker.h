/**
 * @file bsp_tracker.h
 * @brief 五路 TCRT5000 红外循迹传感器模块驱动
 * @note 引脚：S1(PB12), S2(PB13), S3(PB14), S4(PB15), S5(PB8)（均为 FT 5V耐受引脚）
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

void bsp_tracker_init(void);

/**
 * @brief 设置黑线输出有效极性 (true: 见黑输出 HIGH；false: 见黑输出 LOW)
 */
void bsp_tracker_set_polarity(bool black_is_high);

/**
 * @brief 查询当前极性设置
 */
bool bsp_tracker_get_polarity(void);

/**
 * @brief 读取五路传感器位掩码 (bit0=S1极左 .. bit4=S5极右, 1=检测到黑线)
 */
uint8_t bsp_tracker_read_raw(void);

/**
 * @brief 获取检测到黑线的通道数 (0 ~ 5)
 */
uint8_t bsp_tracker_get_black_count(void);

/**
 * @brief 判断是否全黑 (>=4 路检测到黑线，起跑线/终点线特征)
 */
bool bsp_tracker_is_all_black(void);

/**
 * @brief 判断是否全白脱线
 */
bool bsp_tracker_is_all_white(void);

/**
 * @brief 判断小车是否居中对齐黑线
 */
bool bsp_tracker_is_centered(void);

#ifdef __cplusplus
}
#endif
