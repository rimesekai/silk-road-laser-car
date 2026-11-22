/**
 * @file bsp_encoder.h
 * @brief STM32 硬件定时器正交编码器接口 (TIM1 PA8/PA9 + TIM3 重映射 PB4/PB5)
 * @note 采用单一真源 32 位累计计数设计：
 *       所有上层消费者（里程计、速度闭环、航向推算、终点刹车）均通过 total 快照做差，
 *       彻底杜绝多模块重复读取 delta 相互清零的经典并发 Bug！
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 原子配置 AFIO 重映射（禁用 JTAG 保留 SWD + TIM3 部分重映射 1）
 * @note 解决 STM32F1 AFIO->MAPR SWJ_CFG 只写位被二次写入覆盖的硅片陷阱
 */
void bsp_afio_apply_remaps(void);

/**
 * @brief 初始化 TIM1 与 TIM3 硬件 4 倍频正交编码器接口
 */
void bsp_encoder_init(void);

/**
 * @brief 配置编码器正方向极性翻转 (若前进读出负数则置为 true)
 */
void bsp_encoder_set_inversion(bool invert_left, bool invert_right);

/**
 * @brief 刷新硬件 16 位计数器至 32 位防溢出累计器 (在主循环高频调用)
 */
void bsp_encoder_update(void);

/**
 * @brief 获取左轮 32 位累计总脉冲数 (无副作用，可任意多处读取)
 */
int32_t bsp_encoder_get_left_total(void);

/**
 * @brief 获取右轮 32 位累计总脉冲数 (无副作用，可任意多处读取)
 */
int32_t bsp_encoder_get_right_total(void);

/**
 * @brief 获取左右两轮平均行驶总距离 (毫米 mm)
 */
float bsp_encoder_get_distance_mm(void);

/**
 * @brief 清零左右轮硬件计数器与 32 位累计值
 */
void bsp_encoder_reset(void);

#ifdef __cplusplus
}
#endif
