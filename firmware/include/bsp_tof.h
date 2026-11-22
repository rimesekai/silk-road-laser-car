/**
 * @file bsp_tof.h
 * @brief 三路 VL53L0X 激光 ToF 测距传感器非阻塞连续驱动
 * @note 严格对齐《寻迹避障小车（激光测距版）部件接线与安装孔位表.docx》：
 *       - 共享 I2C1 (PB6 SCL / PB7 SDA, 400kHz)
 *       - 正前 0°  : XSHUT -> PB10，上电动态分配地址 0x30
 *       - 左前 +25°: XSHUT -> PB11，上电动态分配地址 0x31
 *       - 右前 -25°: XSHUT -> PC13，上电动态分配地址 0x32
 *       - 光路遮光筒（Ø7×24mm，离地 56.5mm，上仰 5°）：只采信 60 ~ 600 mm 有效回波
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

// 光路有效采信区间 (mm)：< 60mm 滤除遮光筒近场串扰，> 600mm 滤除 1m 外广告布地面反射
#define TOF_VALID_MIN_MM        60
#define TOF_VALID_MAX_MM        600
#define TOF_NO_OBSTACLE_MM      999     ///< 无有效障碍时的统一返回值 (mm)

typedef enum {
    TOF_CH_CENTER = 0,          ///< 正前 0°  (0x30, PB10)
    TOF_CH_LEFT   = 1,          ///< 左前 +25° (0x31, PB11)
    TOF_CH_RIGHT  = 2,          ///< 右前 -25° (0x32, PC13)
    TOF_CH_COUNT  = 3
} TofChannel_t;

/**
 * @brief STM32F1 I2C1 总线死锁恢复（上电前自动发送 9 个 SCL 时钟脉冲释放挂死的从机）
 */
void bsp_i2c_bus_recover(void);

/**
 * @brief 依次拉高三只 VL53L0X 的 XSHUT 并改址为 0x30 / 0x31 / 0x32，启动 20ms 连续测距
 * @return 成功在线的 ToF 传感器数量 (0 ~ 3)
 */
uint8_t bsp_tof_init(void);

/**
 * @brief 完全非阻塞轮询三路 VL53L0X 数据就绪中断标志
 * @note  内置 5ms 节流门控（~200Hz）：绝不漏 50Hz 数据帧，同时避免在 loop() 中
 *        无谓狂刷 I2C 状态寄存器；单次耗时 < 0.2ms，绝不卡主循环
 */
void bsp_tof_update(void);

/**
 * @brief 获取指定通道经 3 点中值滤波后的有效障碍距离 (mm，无障碍返回 TOF_NO_OBSTACLE_MM)
 */
uint16_t bsp_tof_get_mm(TofChannel_t ch);

/**
 * @brief 便捷接口：获取左/中/右距离 (mm)
 */
uint16_t bsp_tof_get_left_mm(void);
uint16_t bsp_tof_get_center_mm(void);
uint16_t bsp_tof_get_right_mm(void);

/**
 * @brief 获取指定通道最近一帧原始未过滤距离 (mm，仅用于 Mode 0 诊断遮光筒串扰)
 */
uint16_t bsp_tof_get_raw_mm(TofChannel_t ch);

/**
 * @brief 获取某通道是否正常在线初始化
 */
bool bsp_tof_is_online(TofChannel_t ch);

/**
 * @brief 获取全局激光采样递增序号（每当任意一只 ToF 更新了真实新帧时 +1，供避障防抖判定）
 */
uint32_t bsp_tof_get_sample_seq(void);

#ifdef __cplusplus
}
#endif
