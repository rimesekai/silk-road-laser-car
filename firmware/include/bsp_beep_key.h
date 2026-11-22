/**
 * @file bsp_beep_key.h
 * @brief 按键输入 (非破坏性长短按事件查询) 与 非阻塞蜂鸣器驱动
 * @note K1(PB3), K2(PA15), K3(PA12) 公共端接地，内置上拉；PB9 经 S8050 高电平驱动蜂鸣器
 */

#pragma once

#include <Arduino.h>
#include "bsp_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    KEY_ID_1 = 1,   ///< K1 (PB3)
    KEY_ID_2 = 2,   ///< K2 (PA15)
    KEY_ID_3 = 3    ///< K3 (PA12)
} KeyId_t;

typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_CLICK,
    KEY_EVENT_LONG_PRESS
} KeyEvent_t;

void bsp_beep_key_init(void);
void bsp_beep_key_update(void);

KeyEvent_t bsp_key_get_event(KeyId_t key_id);

/**
 * @brief 仅当挂起事件确实为 CLICK 时消费并返回 true（不会误吞 LONG_PRESS！）
 */
bool bsp_key_was_clicked(KeyId_t key_id);

/**
 * @brief 仅当挂起事件确实为 LONG_PRESS 时消费并返回 true（不会误吞 CLICK！）
 */
bool bsp_key_was_long_pressed(KeyId_t key_id);

bool bsp_key_is_down(KeyId_t key_id);

void bsp_buzzer_on(void);
void bsp_buzzer_off(void);
void bsp_buzzer_beep(uint16_t duration_ms);
void bsp_buzzer_beep_pattern(uint8_t count, uint16_t on_ms, uint16_t off_ms);

#ifdef __cplusplus
}
#endif
