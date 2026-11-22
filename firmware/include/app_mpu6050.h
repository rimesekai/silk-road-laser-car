/**
 * @file app_mpu6050.h
 * @brief 轻量级 MPU6050 寄存器直读驱动与双轮编码器航向角 (Yaw) 融合模块
 * @note 无需任何 Adafruit 依赖（节省 ~15KB Flash，I2C 仅读 2 字节 GYRO_Z，速度提升 5 倍）
 *       硬件引脚：PB6 (SCL), PB7 (SDA), 地址 0x68
 *       航向约定：逆时针(左转)为正 (+deg)，顺时针(右转)为负 (-deg)
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 MPU6050 并静止采集 120 帧校准 Z 轴陀螺仪零偏
 * @return true 硬件在线且校准成功；false 硬件离线（自动降级为编码器航向推算）
 */
bool app_mpu_init(void);

/**
 * @brief 重新执行静止零偏校准（例如车架放稳后按键校准）
 * @note  兼做运行中掉线后的重探测恢复：若 MPU 因 I2C 连续失败被降级，
 *        本函数会先探测 WHO_AM_I，恢复在线则自动重配寄存器并重新校准
 */
bool app_mpu_recalibrate(void);

/**
 * @brief 周期性更新偏航角积分（应在固定 100Hz 控制节拍中唯一调用一次）
 */
void app_mpu_update(void);

/**
 * @brief 获取当前相对偏航角 (单位：度 °，左正右负)
 */
float app_mpu_get_yaw(void);

/**
 * @brief 重置偏航角归零
 */
void app_mpu_reset_yaw(void);

/**
 * @brief 查询物理 MPU6050 是否在线
 */
bool app_mpu_is_hardware_online(void);

#ifdef __cplusplus
}
#endif
