/**
 * @file bsp.cpp
 * @brief 统一板级支持包 (BSP) 初始化与非阻塞后台调度实现
 */

#include "bsp.h"

void bsp_init(void) {
    // 1. 原子配置 AFIO（禁用 JTAG 保留 SWD + TIM3 部分重映射 1）
    bsp_afio_apply_remaps();

    // 2. 先初始化电池电压采样（供后续电机驱动电压前馈补偿使用）
    bsp_battery_init();

    // 3. 初始化按键 (PB3/PA15/PA12) 与蜂鸣器 (PB9)
    bsp_beep_key_init();

    // 4. 初始化 TB6612 双路电机驱动 (20kHz 静音 PWM，自动限幅保护)与极性开关
    bsp_motor_init(20000);
    bsp_motor_set_inversion(MOTOR_INVERT_LEFT != 0, MOTOR_INVERT_RIGHT != 0);

    // 5. 初始化双路硬件正交编码器 (TIM1 PA8/PA9 + TIM3 PB4/PB5)与极性开关
    bsp_encoder_init();
    bsp_encoder_set_inversion(ENCODER_INVERT_LEFT != 0, ENCODER_INVERT_RIGHT != 0);

    // 6. 初始化五路 TCRT5000 循迹输入
    bsp_tracker_init();

    // 7. 恢复并初始化 I2C1 总线，依次枚举三只 VL53L0X (0x30 / 0x31 / 0x32)
    bsp_tof_init();
}

void bsp_update(void) {
    bsp_beep_key_update();
    bsp_encoder_update();
    bsp_tof_update();
    bsp_battery_update();
}
