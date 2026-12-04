/**
 * @file bsp_pins.h
 * @brief STM32F103C8T6 丝路循迹避障小车（激光测距版 v3.2 - 2S+6V稳压适配版）完整引脚映射与全局配置
 * @note 对齐《寻迹避障小车（两节电池版）部件接线与安装孔位表.docx》与最新采购零件清单
 *
 * 关键硬件与电气约束（固件级防护）：
 * 1. AFIO 原子重映射：STM32F103 的 AFIO->MAPR 中 SWJ_CFG[2:0] 为只写位（读回为 0）。
 *    每次写 AFIO->MAPR 必须同时写入 SWJ_CFG_JTAGDISABLE | TIM3_REMAP_PARTIALREMAP，
 *    防止二次写入意外重新开启 JTAG 导致 PB3(K1)、PA15(K2)、PB4(右编码器A) 失效。
 * 2. 严禁开启 USART1 (PA9/PA10)：PA9 为左编码器 B 相 (TIM1_CH2)，固件完全禁止初始化 Serial(USART1)。
 * 3. PB5 非 5V 耐受引脚：请组员将磁编码器 VCC 改接 3.3V，或在 PB5 加 1k/2k 分压电阻。
 * 4. TB6612 VCC 建议接 3.3V（若接 5V，VIH_min=3.5V 超过 STM32 3.3V 电平）。
 * 5. 三路 VL53L0X 遮光筒（Ø7×24mm，离地 56.5mm，上仰 5°）：有效采信区间 60~600 mm。
 */

#pragma once

#include <Arduino.h>

#ifdef __cplusplus
extern "C" {
#endif

// ==============================================================================
// 0. 整车物理参数与安全开关（现场调车优先修改区）
// ==============================================================================

// 电机供电模式与安全限幅：
// - 新版两节电池方案：TB6612 VM 由独立 LM2596 稳压至恒定 6.0V，已与 6V TT 电机额定电压匹配，
//   须放开全占空比 (255)，否则电机最高仅 3.88V 严重动力不足。
// - 若后续改回无降压直连 3S 电池 (11.1V~12.6V)，将 MOTOR_VM_IS_REGULATED_6V 改为 0 即可恢复 165 安全限幅。
#define MOTOR_VM_IS_REGULATED_6V    1
#define MOTOR_IS_6V_TT              1

#if MOTOR_VM_IS_REGULATED_6V
    #define MOTOR_MAX_SAFE_PWM      255     ///< VM 已硬件稳压至 6.0V，放开满占空比
#elif MOTOR_IS_6V_TT
    #define MOTOR_MAX_SAFE_PWM      165     ///< 3S 直连保护：12.6V 下等效 8.1V 峰值，保护 6V TT 电机
#else
    #define MOTOR_MAX_SAFE_PWM      255     ///< 12V 电机满占空比
#endif

// 是否启用编码器内环速度闭环 PI 控制：
// - 默认 0：开环 PWM（6.0V 稳压供电下速度本身恒定；标定磁编码器 PPR 后可设为 1）
// - 设为 1：启用左右轮编码器速度闭环（请先在 Mode 0 手转轮胎 1 圈测出精确 CAR_ENC_PULSES_PER_REV 后开启）
#define ENABLE_SPEED_CLOSED_LOOP    0

// 是否启用电源电压前馈补偿：
// - 设为 0（新版 2S 方案）：TB6612 VM 由 LM2596 恒压在 6.0V，不随电池掉电漂移；若开启反而会在满电 8.4V 时错误降速
// - 若改回电池直连 VM，再设为 1
#define ENABLE_BATTERY_COMPENSATION 0
#define BATTERY_NOMINAL_VOLTAGE_V   7.4f    ///< 2S 18650 标称基准电压 (V，满电 8.4V)
#define BATTERY_LOW_WARNING_V       6.8f    ///< 2S 锂电低压报警门槛 (3.4V/节，兼顾 6V/5V 降压模块压差余量)

// PB0 电池电压分压比：V_bat = V_adc * BAT_DIVIDER_RATIO
// 两节电池版接线表：R上 = 30kΩ，R下 = 15kΩ -> 分压比 = (30+15)/15 = 3.0（8.4V 满电对应 2.80V <= 3.3V）
// 若实测显示电压与万用表不符，按 (万用表实测值 / OLED显示值 * 原值) 微调此宏
#define BAT_DIVIDER_RATIO           3.0f

// 整车几何参数（车轮按最新采购清单实标 Ø68mm；轮距 166mm）
#define CAR_WHEEL_DIAMETER_MM       68.0f   ///< 尾轴磁编码器配套越野轮外径 Ø68 mm
#define CAR_WHEEL_TRACK_MM          166.0f  ///< 左右驱动轮中心距 (car.step 实测: Y=-83 ~ +83 = 166.0 mm)
// 磁编码器 TT 电机（塑料轴常见 1:48 减速比 + 13 线 AB 霍尔磁环）：13 × 48 × 4 = 2496 脉冲/圈
// （部分商家批次为 11 线=2112 或 16 线=3072，实车上电后仍须进 Mode 0 手转轮胎 1 圈复核！）
#define CAR_ENC_PULSES_PER_REV      2496.0f ///< 磁编码器输出轴每圈 4 倍频脉冲数 (13线 × 1:48 × 4倍频)
#define CAR_MM_PER_PULSE            ((3.14159265f * CAR_WHEEL_DIAMETER_MM) / CAR_ENC_PULSES_PER_REV)

// 极性快速反转开关（现场实测若发现电机反转、编码器往负数计或 MPU 左转变负，直接改 0 -> 1 即可，无需翻代码）
#define MOTOR_INVERT_LEFT           0       ///< 左轮电机方向反转 (0=默认, 1=反转)
#define MOTOR_INVERT_RIGHT          0       ///< 右轮电机方向反转 (0=默认, 1=反转)
#define ENCODER_INVERT_LEFT         0       ///< 左编码器计数反转 (前推为负时改 1)
#define ENCODER_INVERT_RIGHT        0       ///< 右编码器计数反转 (前推为负时改 1)
#define MPU_INVERT_YAW              0       ///< MPU6050 偏航角反转 (模块反贴导致左转为负时改 1)

// ==============================================================================
// 1. 五路红外循迹模块 TCRT5000 (S1 ~ S5，物理从左至右)
// ==============================================================================
#define PIN_TRACKER_S1              PB12    ///< 极左 S1 (FT 5V耐受)
#define PIN_TRACKER_S2              PB13    ///< 左中 S2 (FT 5V耐受)
#define PIN_TRACKER_S3              PB14    ///< 正中 S3 (FT 5V耐受)
#define PIN_TRACKER_S4              PB15    ///< 右中 S4 (FT 5V耐受)
#define PIN_TRACKER_S5              PB8     ///< 极右 S5 (FT 5V耐受)
#define TRACKER_CHANNEL_NUM         5

// ==============================================================================
// 2. 共享 I2C1 总线 (3只 VL53L0X + 0.96寸 OLED + MPU6050)
// ==============================================================================
#define PIN_I2C_SCL                 PB6     ///< I2C1 SCL (400kHz)
#define PIN_I2C_SDA                 PB7     ///< I2C1 SDA (400kHz)

// 三路 VL53L0X 激光 ToF 测距模块 (均带 Ø7×24mm 遮光筒，离地 56.5mm，上仰 5°)
#define PIN_TOF_CENTER_XSHUT        PB10    ///< 正前 0° ToF 片选 XSHUT -> 改址 0x30
#define PIN_TOF_LEFT_XSHUT          PB11    ///< 左前 +25° ToF 片选 XSHUT -> 改址 0x31
#define PIN_TOF_RIGHT_XSHUT         PC13    ///< 右前 -25° ToF 片选 XSHUT -> 改址 0x32

#define TOF_ADDR_CENTER             0x30    ///< 正前 ToF 动态分配 I2C 地址
#define TOF_ADDR_LEFT               0x31    ///< 左前 ToF 动态分配 I2C 地址
#define TOF_ADDR_RIGHT              0x32    ///< 右前 ToF 动态分配 I2C 地址

#define OLED_I2C_ADDRESS            0x3C    ///< 0.96寸 SSD1306 OLED 地址
#define MPU6050_I2C_ADDRESS         0x68    ///< MPU6050 陀螺仪地址

// ==============================================================================
// 3. TB6612FNG 双路电机驱动
// ==============================================================================
#define PIN_MOTOR_PWMA              PA0     ///< 左电机 PWM (TIM2_CH1, 20kHz)
#define PIN_MOTOR_AIN1              PA2     ///< 左电机方向 AIN1
#define PIN_MOTOR_AIN2              PA3     ///< 左电机方向 AIN2

#define PIN_MOTOR_PWMB              PA1     ///< 右电机 PWM (TIM2_CH2, 20kHz)
#define PIN_MOTOR_BIN1              PA6     ///< 右电机方向 BIN1
#define PIN_MOTOR_BIN2              PA7     ///< 右电机方向 BIN2

#define MOTOR_STBY_TIED_3V3         1       ///< STBY 硬件接 3.3V 常高使能

// ==============================================================================
// 4. TT 减速电机 双路硬件正交编码器 (尾轴左/右)
// ==============================================================================
// 左编码器：TIM1 原生通道 (严禁启用 USART1 抢占 PA9！)
#define PIN_ENC_L_A                 PA8     ///< 左编码器 A 相 (TIM1_CH1, FT)
#define PIN_ENC_L_B                 PA9     ///< 左编码器 B 相 (TIM1_CH2, FT)

// 右编码器：TIM3 部分重映射 1 (CH1->PB4, CH2->PB5)
#define PIN_ENC_R_A                 PB4     ///< 右编码器 A 相 (TIM3_CH1 Partial Remap, 原JNTRST, FT)
#define PIN_ENC_R_B                 PB5     ///< 右编码器 B 相 (TIM3_CH2 Partial Remap, 非5V耐受!)

// ==============================================================================
// 5. 电池电压检测 ADC (PB0)
// ==============================================================================
#define PIN_BAT_ADC                 PB0     ///< 电池电压分压采样口 (ADC1_IN8)

// ==============================================================================
// 6. 按键 ×3 与 有源蜂鸣器
// ==============================================================================
#define PIN_KEY1                    PB3     ///< 按键 K1 (原 JTDO，SWJ 释放，低有效)
#define PIN_KEY2                    PA15    ///< 按键 K2 (原 JTDI，SWJ 释放，低有效)
#define PIN_KEY3                    PA12    ///< 按键 K3 (标准 GPIO，低有效)

#define PIN_BUZZER                  PB9     ///< 蜂鸣器 (经 1kΩ+S8050 驱动，高电平发声)

// ==============================================================================
// 7. 预留空闲引脚 (PA4, PA5, PB1 均空出，PA13/PA14 保留给 ST-Link SWD)
// ==============================================================================
#define PIN_SPARE_1                 PA4
#define PIN_SPARE_2                 PA5
#define PIN_SPARE_3                 PB1

#ifdef __cplusplus
}
#endif
