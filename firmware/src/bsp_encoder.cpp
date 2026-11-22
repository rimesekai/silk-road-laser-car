/**
 * @file bsp_encoder.cpp
 * @brief STM32 硬件定时器正交编码器驱动实现 (TIM1 + TIM3 部分重映射 1)
 */

#include "bsp_encoder.h"

#if defined(ARDUINO_ARCH_STM32) || defined(STM32F1) || defined(STM32F103xB)
#include <stm32f1xx.h>
#endif

static bool s_enc_invert_left = false;
static bool s_enc_invert_right = false;

static uint16_t s_last_hw_left = 0;
static uint16_t s_last_hw_right = 0;

static int32_t s_total_left = 0;
static int32_t s_total_right = 0;

void bsp_afio_apply_remaps(void) {
#if defined(RCC) && defined(AFIO)
    RCC->APB2ENR |= (RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN);
    // 关键修复：SWJ_CFG[2:0] 在 STM32F103 中为只写位（读回为 000），
    // 必须在单次写入中同时置入 SWJ_CFG_JTAGDISABLE 与 TIM3_REMAP_PARTIALREMAP！
    uint32_t mapr = AFIO->MAPR;
    mapr &= ~(AFIO_MAPR_SWJ_CFG | AFIO_MAPR_TIM3_REMAP);
    mapr |= (AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_TIM3_REMAP_PARTIALREMAP);
    AFIO->MAPR = mapr;
#endif
}

void bsp_encoder_init(void) {
    // 1. 先执行原子重映射（释放 PB3/PB4/PA15 并映射 TIM3 到 PB4/PB5）
    bsp_afio_apply_remaps();

    // 2. 配置编码器输入引脚为浮空输入（避免内部上拉干扰分压电阻或破坏 FT 5V 耐受条件）
    //    若所购编码器为开漏输出，可改为 INPUT_PULLUP
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);

    // 再次确保 pinMode 后 AFIO 原子重映射未被覆盖
    bsp_afio_apply_remaps();

#if defined(RCC) && defined(TIM1) && defined(TIM3)
    // 3. 开启 TIM1 与 TIM3 时钟
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    // 4. 配置 TIM1 (左轮：PA8 / PA9) - 硬件 4 倍频正交编码器模式
    TIM1->CR1   = 0;
    TIM1->PSC   = 0;                                             // 明确清零预分频器
    TIM1->ARR   = 0xFFFF;                                        // 满量程 16 位计数
    TIM1->SMCR  = (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1);             // Encoder Mode 3 (TI1 + TI2)
    TIM1->CCMR1 = (1U << 0) | (1U << 8) | (6U << 4) | (6U << 12);// CC1S=01, CC2S=01, ICxF=0110 (强抗干扰数字滤波)
    TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;                 // 使能 TI1FP1/TI2FP2 输入通道（上升沿，兼容所有 F103/兼容片）
    TIM1->EGR   = TIM_EGR_UG;                                    // 立即装载 PSC/ARR 影子寄存器
    TIM1->CNT   = 0;
    TIM1->CR1  |= TIM_CR1_CEN;

    // 5. 配置 TIM3 (右轮：PB4 / PB5 部分重映射) - 硬件 4 倍频正交编码器模式
    TIM3->CR1   = 0;
    TIM3->PSC   = 0;
    TIM3->ARR   = 0xFFFF;
    TIM3->SMCR  = (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1);
    TIM3->CCMR1 = (1U << 0) | (1U << 8) | (6U << 4) | (6U << 12);
    TIM3->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CNT   = 0;
    TIM3->CR1  |= TIM_CR1_CEN;
#endif

    s_last_hw_left  = 0;
    s_last_hw_right = 0;
    s_total_left    = 0;
    s_total_right   = 0;
}

void bsp_encoder_set_inversion(bool invert_left, bool invert_right) {
    s_enc_invert_left = invert_left;
    s_enc_invert_right = invert_right;
}

void bsp_encoder_update(void) {
#if defined(TIM1) && defined(TIM3)
    uint16_t cur_l = (uint16_t)(TIM1->CNT);
    uint16_t cur_r = (uint16_t)(TIM3->CNT);

    int16_t dl = (int16_t)(cur_l - s_last_hw_left);
    int16_t dr = (int16_t)(cur_r - s_last_hw_right);

    s_last_hw_left  = cur_l;
    s_last_hw_right = cur_r;

    if (s_enc_invert_left)  dl = -dl;
    if (s_enc_invert_right) dr = -dr;

    s_total_left  += (int32_t)dl;
    s_total_right += (int32_t)dr;
#endif
}

int32_t bsp_encoder_get_left_total(void) {
    bsp_encoder_update();
    return s_total_left;
}

int32_t bsp_encoder_get_right_total(void) {
    bsp_encoder_update();
    return s_total_right;
}

float bsp_encoder_get_distance_mm(void) {
    bsp_encoder_update();
    return ((float)(s_total_left + s_total_right) * 0.5f) * CAR_MM_PER_PULSE;
}

void bsp_encoder_reset(void) {
#if defined(TIM1) && defined(TIM3)
    TIM1->CNT = 0;
    TIM3->CNT = 0;
#endif
    s_last_hw_left  = 0;
    s_last_hw_right = 0;
    s_total_left    = 0;
    s_total_right   = 0;
}
