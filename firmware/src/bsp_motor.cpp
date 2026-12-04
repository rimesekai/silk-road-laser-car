/**
 * @file bsp_motor.cpp
 * @brief TB6612FNG 双路直流减速电机驱动实现
 * @note 特性：
 *       1. 20kHz 高频静音 PWM（TIM2_CH1/CH2 on PA0/PA1）
 *       2. 支持 MOTOR_MAX_SAFE_PWM 安全限幅（6V 稳压 VM 下为 255；3S 直连时为 165）
 *       3. 支持基于 PB0 实测电池电压的前馈补偿（6V 稳压 VM 下默认关闭）
 *       4. 支持 TB6612 短路抱死急刹（IN1=H, IN2=H）
 */

#include "bsp_motor.h"
#include "bsp_battery.h"

static bool s_invert_left = false;
static bool s_invert_right = false;
static int16_t s_max_pwm = MOTOR_MAX_SAFE_PWM;

static int16_t apply_safety_and_compensation(int16_t cmd) {
    if (cmd == 0) {
        return 0;
    }

#if ENABLE_BATTERY_COMPENSATION
    float vbat = bsp_battery_get_voltage();
    // 仅在检测到有效 2S 电池接入 (> 5.8V 且 < 9.0V) 时启用电压前馈补偿
    // 若通过 ST-Link 5V 单独调试无电池供电，则保持原值不放大
    if (vbat > 5.8f && vbat < 9.0f) {
        float scale = BATTERY_NOMINAL_VOLTAGE_V / vbat;
        if (scale < 0.80f) scale = 0.80f;
        if (scale > 1.20f) scale = 1.20f;
        cmd = (int16_t)((float)cmd * scale);
    }
#endif

    if (cmd > s_max_pwm)  cmd = s_max_pwm;
    if (cmd < -s_max_pwm) cmd = -s_max_pwm;
    return cmd;
}

void bsp_motor_init(uint32_t pwm_freq) {
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_BIN1, OUTPUT);
    pinMode(PIN_MOTOR_BIN2, OUTPUT);
    pinMode(PIN_MOTOR_PWMA, OUTPUT);
    pinMode(PIN_MOTOR_PWMB, OUTPUT);

#if defined(ARDUINO_ARCH_STM32)
    analogWriteFrequency(pwm_freq);
    analogWriteResolution(8);
#endif

    s_max_pwm = MOTOR_MAX_SAFE_PWM;
    bsp_motor_stop();
}

void bsp_motor_set_inversion(bool invert_left, bool invert_right) {
    s_invert_left = invert_left;
    s_invert_right = invert_right;
}

void bsp_motor_set_max_pwm(int16_t max_pwm) {
    if (max_pwm < 40)  max_pwm = 40;
    if (max_pwm > 255) max_pwm = 255;
    s_max_pwm = max_pwm;
}

int16_t bsp_motor_get_max_pwm(void) {
    return s_max_pwm;
}

void bsp_motor_set_left(int16_t speed) {
    if (s_invert_left) {
        speed = -speed;
    }
    speed = apply_safety_and_compensation(speed);

    if (speed > 0) {
        digitalWrite(PIN_MOTOR_AIN1, HIGH);
        digitalWrite(PIN_MOTOR_AIN2, LOW);
        analogWrite(PIN_MOTOR_PWMA, (uint32_t)speed);
    } else if (speed < 0) {
        digitalWrite(PIN_MOTOR_AIN1, LOW);
        digitalWrite(PIN_MOTOR_AIN2, HIGH);
        analogWrite(PIN_MOTOR_PWMA, (uint32_t)(-speed));
    } else {
        digitalWrite(PIN_MOTOR_AIN1, LOW);
        digitalWrite(PIN_MOTOR_AIN2, LOW);
        analogWrite(PIN_MOTOR_PWMA, 0);
    }
}

void bsp_motor_set_right(int16_t speed) {
    if (s_invert_right) {
        speed = -speed;
    }
    speed = apply_safety_and_compensation(speed);

    if (speed > 0) {
        digitalWrite(PIN_MOTOR_BIN1, HIGH);
        digitalWrite(PIN_MOTOR_BIN2, LOW);
        analogWrite(PIN_MOTOR_PWMB, (uint32_t)speed);
    } else if (speed < 0) {
        digitalWrite(PIN_MOTOR_BIN1, LOW);
        digitalWrite(PIN_MOTOR_BIN2, HIGH);
        analogWrite(PIN_MOTOR_PWMB, (uint32_t)(-speed));
    } else {
        digitalWrite(PIN_MOTOR_BIN1, LOW);
        digitalWrite(PIN_MOTOR_BIN2, LOW);
        analogWrite(PIN_MOTOR_PWMB, 0);
    }
}

void bsp_motor_set_speed(int16_t left_speed, int16_t right_speed) {
    bsp_motor_set_left(left_speed);
    bsp_motor_set_right(right_speed);
}

void bsp_motor_brake(void) {
    // TB6612 短路能耗制动真值表：IN1=H, IN2=H 时无论 PWM 为何值均短路下桥臂抱死
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);
    analogWrite(PIN_MOTOR_PWMA, 255);
    analogWrite(PIN_MOTOR_PWMB, 255);
}

void bsp_motor_stop(void) {
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);
    analogWrite(PIN_MOTOR_PWMA, 0);
    analogWrite(PIN_MOTOR_PWMB, 0);
}
