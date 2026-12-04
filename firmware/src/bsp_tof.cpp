/**
 * @file bsp_tof.cpp
 * @brief 三路 VL53L0X 激光 ToF 测距传感器非阻塞连续驱动实现
 */

#include "bsp_tof.h"
#include <Wire.h>
#include <VL53L0X.h>

static VL53L0X s_tof[TOF_CH_COUNT];
static const uint32_t s_xshut_pins[TOF_CH_COUNT] = {
    PIN_TOF_CENTER_XSHUT,   // 0: 正前 PB10
    PIN_TOF_LEFT_XSHUT,     // 1: 左前 PB11
    PIN_TOF_RIGHT_XSHUT     // 2: 右前 PC13
};
static const uint8_t s_target_addrs[TOF_CH_COUNT] = {
    TOF_ADDR_CENTER,        // 0x30
    TOF_ADDR_LEFT,          // 0x31
    TOF_ADDR_RIGHT          // 0x32
};

static bool     s_online[TOF_CH_COUNT]   = { false, false, false };
static uint16_t s_raw_mm[TOF_CH_COUNT]   = { TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM };
static uint16_t s_filt_mm[TOF_CH_COUNT]  = { TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM };
static uint16_t s_hist[TOF_CH_COUNT][3]  = {
    { TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM },
    { TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM },
    { TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM, TOF_NO_OBSTACLE_MM }
};
static uint8_t  s_hist_idx[TOF_CH_COUNT] = { 0, 0, 0 };
static uint8_t  s_err_streak[TOF_CH_COUNT] = { 0, 0, 0 };
static uint32_t s_sample_seq = 0;

static void handle_tof_comm_error(int idx) {
    if (s_err_streak[idx] < 255) {
        s_err_streak[idx]++;
    }
    // 连续 5 次 I2C 失败 (25ms@200Hz) 说明传感器松脱或掉电复位，清空冻结距离防触发幻影绕障
    if (s_err_streak[idx] >= 5) {
        s_raw_mm[idx]  = TOF_NO_OBSTACLE_MM;
        s_filt_mm[idx] = TOF_NO_OBSTACLE_MM;
        s_hist[idx][0] = s_hist[idx][1] = s_hist[idx][2] = TOF_NO_OBSTACLE_MM;
    }
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

void bsp_i2c_bus_recover(void) {
    // 防止 STM32 复位瞬间有从机拉死 SDA 导致 I2C1 BUSY 挂死
    pinMode(PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(10);

    if (digitalRead(PIN_I2C_SDA) == LOW) {
        for (int i = 0; i < 9; i++) {
            digitalWrite(PIN_I2C_SCL, LOW);
            delayMicroseconds(10);
            digitalWrite(PIN_I2C_SCL, HIGH);
            delayMicroseconds(10);
            if (digitalRead(PIN_I2C_SDA) == HIGH) {
                break;
            }
        }
        // 生成 STOP 信号释放总线
        pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
        digitalWrite(PIN_I2C_SDA, LOW);
        delayMicroseconds(10);
        digitalWrite(PIN_I2C_SCL, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_I2C_SDA, HIGH);
        delayMicroseconds(10);
    }
}

uint8_t bsp_tof_init(void) {
    // 1. 先恢复 I2C 总线并初始化 400kHz I2C1
    bsp_i2c_bus_recover();
    Wire.begin();
    Wire.setClock(400000);

    // 2. 同时拉低三只 ToF 的 XSHUT，全部进入硬件复位关断态
    for (int i = 0; i < TOF_CH_COUNT; i++) {
        pinMode(s_xshut_pins[i], OUTPUT);
        digitalWrite(s_xshut_pins[i], LOW);
        s_online[i] = false;
        s_raw_mm[i] = TOF_NO_OBSTACLE_MM;
        s_filt_mm[i] = TOF_NO_OBSTACLE_MM;
        s_hist[i][0] = s_hist[i][1] = s_hist[i][2] = TOF_NO_OBSTACLE_MM;
        s_hist_idx[i] = 0;
        s_err_streak[i] = 0;
    }
    delay(20);

    // 3. 逐只上电 -> 初始化 -> 改配独立 I2C 地址 (0x30 / 0x31 / 0x32) -> 启动连续测距
    uint8_t online_cnt = 0;
    for (int i = 0; i < TOF_CH_COUNT; i++) {
        digitalWrite(s_xshut_pins[i], HIGH);
        delay(15); // 等待内部 2.8V LDO 与 MCU 启动稳定

        s_tof[i].setBus(&Wire);
        s_tof[i].setTimeout(100);
        if (s_tof[i].init(true)) {
            s_tof[i].setAddress(s_target_addrs[i]);
            // 20ms 高速连续测距预算 (~50Hz)，兼顾响应速度与信噪比
            s_tof[i].setMeasurementTimingBudget(20000);
            s_tof[i].startContinuous();
            s_online[i] = true;
            online_cnt++;
        } else {
            // 若该路掉线，重新拉低 XSHUT 避免占用默认 0x29 地址干扰下一只初始化
            digitalWrite(s_xshut_pins[i], LOW);
            s_online[i] = false;
        }
    }

    s_sample_seq = 0;
    return online_cnt;
}

void bsp_tof_update(void) {
    // 内置 5ms 节流门控（~200Hz）：ToF 20ms 才出 1 帧（50Hz），无需在每次 loop() 狂轮询
    // 状态寄存器。门控后 3 路 I2C 查询总线/CPU 占用从 ~70% 压到 <5%，且 200Hz 采样率
    // 保证绝不漏掉任何 50Hz 数据帧（中断标志保持到被清除，不丢数据）
    static uint32_t s_last_poll_ms = 0;
    uint32_t now_ms = millis();
    if ((now_ms - s_last_poll_ms) < 5) {
        return;
    }
    s_last_poll_ms = now_ms;

    for (int i = 0; i < TOF_CH_COUNT; i++) {
        if (!s_online[i]) {
            continue;
        }

        // 真正非阻塞轮询：先读中断状态寄存器 (0x13)，有新数据才取数，绝不 while 死等
        uint8_t status = s_tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
        if (s_tof[i].last_status != 0) {
            handle_tof_comm_error(i);
            continue;
        }
        if ((status & 0x07) == 0) {
            s_err_streak[i] = 0;
            continue;
        }

        uint16_t raw = s_tof[i].readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
        if (s_tof[i].last_status != 0) {
            handle_tof_comm_error(i);
            continue;
        }
        s_err_streak[i] = 0;
        s_tof[i].writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);

        s_raw_mm[i] = raw;

        // 按光路设计要点采信 60 ~ 600 mm 区间；越界记为无障碍 (999 mm)
        uint16_t valid = (raw >= TOF_VALID_MIN_MM && raw <= TOF_VALID_MAX_MM)
                         ? raw
                         : TOF_NO_OBSTACLE_MM;

        // 3 点滑动中值滤波：
        // - 单帧偶发毛刺 [999, 999, 120] -> 中值 999（直接滤除）
        // - 连续两帧真实障碍 [999, 220, 215] -> 中值 220（无拖尾零延迟检出）
        s_hist[i][s_hist_idx[i]] = valid;
        s_hist_idx[i] = (uint8_t)((s_hist_idx[i] + 1) % 3);
        s_filt_mm[i] = median3(s_hist[i][0], s_hist[i][1], s_hist[i][2]);

        s_sample_seq++;
    }
}

uint16_t bsp_tof_get_mm(TofChannel_t ch) {
    if (ch >= TOF_CH_COUNT) return TOF_NO_OBSTACLE_MM;
    return s_filt_mm[ch];
}

uint16_t bsp_tof_get_left_mm(void) {
    return s_filt_mm[TOF_CH_LEFT];
}

uint16_t bsp_tof_get_center_mm(void) {
    return s_filt_mm[TOF_CH_CENTER];
}

uint16_t bsp_tof_get_right_mm(void) {
    return s_filt_mm[TOF_CH_RIGHT];
}

uint16_t bsp_tof_get_raw_mm(TofChannel_t ch) {
    if (ch >= TOF_CH_COUNT) return TOF_NO_OBSTACLE_MM;
    return s_raw_mm[ch];
}

bool bsp_tof_is_online(TofChannel_t ch) {
    if (ch >= TOF_CH_COUNT) return false;
    return s_online[ch];
}

uint32_t bsp_tof_get_sample_seq(void) {
    return s_sample_seq;
}
