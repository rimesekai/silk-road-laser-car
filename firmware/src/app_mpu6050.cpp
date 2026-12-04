/**
 * @file app_mpu6050.cpp
 * @brief 极简 MPU6050 寄存器直读驱动与编码器航向角 (Yaw) 备份融合实现
 */

#include "app_mpu6050.h"
#include "bsp_encoder.h"
#include <Wire.h>
#include <math.h>

// MPU6050 关键寄存器地址
static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
static constexpr uint8_t REG_CONFIG       = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t REG_GYRO_ZOUT_H  = 0x47;
static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t REG_WHO_AM_I     = 0x75;

// FS_SEL = 1 (±500 deg/s) 对应标度因数 = 65.5 LSB / (deg/s)
static constexpr float GYRO_SENSITIVITY_500DPS = 65.5f;

static bool     s_mpu_online = false;
static uint8_t  s_gyro_fail_streak = 0;   ///< 运行中 GYRO_Z 连续读失败计数（>=5 判定掉线降级）
static float    s_gyro_z_bias_dps = 0.0f;
static float    s_yaw_mpu_deg = 0.0f;
static float    s_yaw_enc_deg = 0.0f;
static uint32_t s_last_update_us = 0;

// 独立编码器累计快照，避免与其他模块争夺 delta
static int32_t  s_last_enc_l = 0;
static int32_t  s_last_enc_r = 0;

static bool mpu_write_reg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_I2C_ADDRESS);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0);
}

static bool mpu_read_reg(uint8_t reg, uint8_t *out) {
    Wire.beginTransmission(MPU6050_I2C_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom((uint8_t)MPU6050_I2C_ADDRESS, (uint8_t)1) != 1) {
        return false;
    }
    *out = Wire.read();
    return true;
}

static bool mpu_read_gyro_z_dps(float *out_dps) {
    Wire.beginTransmission(MPU6050_I2C_ADDRESS);
    Wire.write(REG_GYRO_ZOUT_H);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom((uint8_t)MPU6050_I2C_ADDRESS, (uint8_t)2) != 2) {
        return false;
    }
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    int16_t raw = (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
    *out_dps = (float)raw / GYRO_SENSITIVITY_500DPS;
    return true;
}

// 唤醒并重配 MPU6050：X 轴陀螺 PLL 时钟源 + 200Hz 采样 + 44Hz 低通（抑制 TT 电机振动）+ ±500°/s 量程
static bool mpu_reconfigure(void) {
    if (!mpu_write_reg(REG_PWR_MGMT_1, 0x01)) {
        return false;
    }
    delay(20);
    mpu_write_reg(REG_SMPLRT_DIV, 0x04);
    mpu_write_reg(REG_CONFIG, 0x03);
    mpu_write_reg(REG_GYRO_CONFIG, 0x08);
    delay(20);
    return true;
}

bool app_mpu_recalibrate(void) {
    // 若此前因运行中连续读失败被降级，先探测是否恢复在线；芯片若曾复位必须重配量程寄存器
    // （复位后 FS_SEL=0 -> 131 LSB/(deg/s)，不重配会导致航向标度错 2 倍）。本函数在每次
    // 比赛倒计时 800ms 静止时与自检页 K3 清零时都会调用，即掉线后每轮自动尝试恢复。
    if (!s_mpu_online) {
        uint8_t who = 0;
        if (!mpu_read_reg(REG_WHO_AM_I, &who) || who == 0x00 || who == 0xFF) {
            return false;
        }
        if (!mpu_reconfigure()) {
            return false;
        }
        s_mpu_online = true;
    }
    s_gyro_fail_streak = 0;

    float sum = 0.0f;
    uint16_t valid_cnt = 0;
    for (int i = 0; i < 120; i++) {
        float gz = 0.0f;
        if (mpu_read_gyro_z_dps(&gz)) {
            sum += gz;
            valid_cnt++;
        }
        delay(2);
    }

    if (valid_cnt > 20) {
        s_gyro_z_bias_dps = sum / (float)valid_cnt;
    }
    app_mpu_reset_yaw();
    return (valid_cnt > 20);
}

bool app_mpu_init(void) {
    uint8_t who = 0;
    if (!mpu_read_reg(REG_WHO_AM_I, &who) || who == 0x00 || who == 0xFF) {
        s_mpu_online = false;
        app_mpu_reset_yaw();
        return false;
    }

    if (!mpu_reconfigure()) {
        s_mpu_online = false;
        app_mpu_reset_yaw();
        return false;
    }

    s_mpu_online = true;
    s_gyro_fail_streak = 0;
    app_mpu_recalibrate();
    return true;
}

void app_mpu_update(void) {
    uint32_t now_us = micros();
    if (s_last_update_us == 0) {
        s_last_update_us = now_us;
        s_last_enc_l = bsp_encoder_get_left_total();
        s_last_enc_r = bsp_encoder_get_right_total();
        return;
    }

    float dt = (float)(now_us - s_last_update_us) * 1e-6f;
    s_last_update_us = now_us;
    if (dt <= 0.0005f || dt > 0.2f) {
        dt = 0.01f;
    }

    // 1. 仅读取 2 字节 GYRO_Z 并梯形/死区积分；连续 5 次读失败(50ms@100Hz)判定运行中掉线，
    //    自动切编码器航向（硬件计数器持续推算，始终可用），避免绕障用冻结航向原地死转
    if (s_mpu_online) {
        float gz_dps = 0.0f;
        if (mpu_read_gyro_z_dps(&gz_dps)) {
            s_gyro_fail_streak = 0;
            float rate = gz_dps - s_gyro_z_bias_dps;
#if MPU_INVERT_YAW
            rate = -rate;
#endif
            // 滤除静态微漂 (< 0.45 deg/s)
            if (fabsf(rate) > 0.45f) {
                s_yaw_mpu_deg += rate * dt;
            }
        } else {
            if (s_gyro_fail_streak < 255) {
                s_gyro_fail_streak++;
            }
            if (s_gyro_fail_streak >= 5) {
                // 无缝接管：轮胎打滑会让编码器航向与陀螺航向拉开几度~十几度偏差，
                // 若直接切源，drive_heading_hold / rotate_toward_yaw 会读到一个阶跃角并猛打差速。
                // 掉线瞬间把编码器航向基准对齐到掉线前最后一帧陀螺值（<=50ms 内，仍可信），
                // 后续编码器增量继续积分，偏航读数连续无跳变；恢复时 reset_yaw 会把两者一并清零。
                s_yaw_enc_deg = s_yaw_mpu_deg;
                s_mpu_online = false;
            }
        }
    }

    // 2. 同步基于自身编码器快照推算航向角（使用 car.step 实测轮距 166.0 mm）
    int32_t cur_l = bsp_encoder_get_left_total();
    int32_t cur_r = bsp_encoder_get_right_total();
    int32_t dl = cur_l - s_last_enc_l;
    int32_t dr = cur_r - s_last_enc_r;
    s_last_enc_l = cur_l;
    s_last_enc_r = cur_r;

    float d_left_mm  = (float)dl * CAR_MM_PER_PULSE;
    float d_right_mm = (float)dr * CAR_MM_PER_PULSE;
    // 左转时右轮走得比左轮多 (d_right > d_left -> +deg)
    float d_yaw_deg  = ((d_right_mm - d_left_mm) / CAR_WHEEL_TRACK_MM) * 57.2957795f;
    s_yaw_enc_deg   += d_yaw_deg;
}

float app_mpu_get_yaw(void) {
    return s_mpu_online ? s_yaw_mpu_deg : s_yaw_enc_deg;
}

void app_mpu_reset_yaw(void) {
    s_yaw_mpu_deg    = 0.0f;
    s_yaw_enc_deg    = 0.0f;
    s_last_update_us = micros();
    s_last_enc_l     = bsp_encoder_get_left_total();
    s_last_enc_r     = bsp_encoder_get_right_total();
}

bool app_mpu_is_hardware_online(void) {
    return s_mpu_online;
}
