/**
 * @file bsp_beep_key.cpp
 * @brief 按键消抖状态机与非阻塞蜂鸣器驱动实现
 */

#include "bsp_beep_key.h"
#include "bsp_encoder.h"

struct KeyState {
    uint32_t pin;
    bool is_pressed;
    bool long_press_emitted;
    uint32_t press_start_ms;
    KeyEvent_t event;
};

static KeyState s_keys[3] = {
    { PIN_KEY1, false, false, 0, KEY_EVENT_NONE },
    { PIN_KEY2, false, false, 0, KEY_EVENT_NONE },
    { PIN_KEY3, false, false, 0, KEY_EVENT_NONE }
};

static bool s_buzzer_active = false;
static uint32_t s_buzzer_deadline_ms = 0;

static uint8_t  s_pattern_count = 0;
static uint16_t s_pattern_on_ms = 0;
static uint16_t s_pattern_off_ms = 0;
static bool     s_pattern_in_gap = false;

void bsp_beep_key_init(void) {
    // 统一通过原子重映射释放 PB3(K1) 与 PA15(K2)，避免破坏 TIM3 重映射
    bsp_afio_apply_remaps();

    pinMode(PIN_KEY1, INPUT_PULLUP);
    pinMode(PIN_KEY2, INPUT_PULLUP);
    pinMode(PIN_KEY3, INPUT_PULLUP);

    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);

    s_buzzer_active = false;
    s_pattern_count = 0;
}

void bsp_beep_key_update(void) {
    uint32_t now = millis();

    // 1. 按键消抖与长短按状态机
    for (int i = 0; i < 3; i++) {
        bool raw_down = (digitalRead(s_keys[i].pin) == LOW);

        if (raw_down) {
            if (!s_keys[i].is_pressed) {
                s_keys[i].is_pressed = true;
                s_keys[i].long_press_emitted = false;
                s_keys[i].press_start_ms = now;
            } else if (!s_keys[i].long_press_emitted && (now - s_keys[i].press_start_ms >= 900)) {
                s_keys[i].event = KEY_EVENT_LONG_PRESS;
                s_keys[i].long_press_emitted = true;
            }
        } else if (s_keys[i].is_pressed) {
            uint32_t dur = now - s_keys[i].press_start_ms;
            if (dur >= 25 && !s_keys[i].long_press_emitted) {
                s_keys[i].event = KEY_EVENT_CLICK;
            }
            s_keys[i].is_pressed = false;
            s_keys[i].long_press_emitted = false;
        }
    }

    // 2. 蜂鸣器非阻塞节拍（使用防溢出差值比较）
    if (s_pattern_count > 0) {
        if ((int32_t)(now - s_buzzer_deadline_ms) >= 0) {
            if (!s_pattern_in_gap) {
                digitalWrite(PIN_BUZZER, LOW);
                s_pattern_count--;
                if (s_pattern_count > 0) {
                    s_pattern_in_gap = true;
                    s_buzzer_deadline_ms = now + s_pattern_off_ms;
                }
            } else {
                digitalWrite(PIN_BUZZER, HIGH);
                s_pattern_in_gap = false;
                s_buzzer_deadline_ms = now + s_pattern_on_ms;
            }
        }
    } else if (s_buzzer_active) {
        if ((int32_t)(now - s_buzzer_deadline_ms) >= 0) {
            digitalWrite(PIN_BUZZER, LOW);
            s_buzzer_active = false;
        }
    }
}

KeyEvent_t bsp_key_get_event(KeyId_t key_id) {
    if (key_id < KEY_ID_1 || key_id > KEY_ID_3) return KEY_EVENT_NONE;
    int idx = (int)key_id - 1;
    KeyEvent_t ev = s_keys[idx].event;
    s_keys[idx].event = KEY_EVENT_NONE;
    return ev;
}

bool bsp_key_was_clicked(KeyId_t key_id) {
    if (key_id < KEY_ID_1 || key_id > KEY_ID_3) return false;
    int idx = (int)key_id - 1;
    if (s_keys[idx].event == KEY_EVENT_CLICK) {
        s_keys[idx].event = KEY_EVENT_NONE;
        return true;
    }
    return false;
}

bool bsp_key_was_long_pressed(KeyId_t key_id) {
    if (key_id < KEY_ID_1 || key_id > KEY_ID_3) return false;
    int idx = (int)key_id - 1;
    if (s_keys[idx].event == KEY_EVENT_LONG_PRESS) {
        s_keys[idx].event = KEY_EVENT_NONE;
        return true;
    }
    return false;
}

bool bsp_key_is_down(KeyId_t key_id) {
    if (key_id < KEY_ID_1 || key_id > KEY_ID_3) return false;
    return (digitalRead(s_keys[(int)key_id - 1].pin) == LOW);
}

void bsp_buzzer_on(void) {
    s_pattern_count = 0;
    s_buzzer_active = false;
    digitalWrite(PIN_BUZZER, HIGH);
}

void bsp_buzzer_off(void) {
    s_pattern_count = 0;
    s_buzzer_active = false;
    digitalWrite(PIN_BUZZER, LOW);
}

void bsp_buzzer_beep(uint16_t duration_ms) {
    s_pattern_count = 0;
    digitalWrite(PIN_BUZZER, HIGH);
    s_buzzer_active = true;
    s_buzzer_deadline_ms = millis() + duration_ms;
}

void bsp_buzzer_beep_pattern(uint8_t count, uint16_t on_ms, uint16_t off_ms) {
    if (count == 0) return;
    s_buzzer_active = false;
    s_pattern_count = count;
    s_pattern_on_ms = on_ms;
    s_pattern_off_ms = off_ms;
    s_pattern_in_gap = false;
    digitalWrite(PIN_BUZZER, HIGH);
    s_buzzer_deadline_ms = millis() + on_ms;
}
