#pragma once

// Board 1126002. Keep the final stop/ALERT test and the DAC write in
// one short critical section. No RTOS or bus transactions with IRQs masked.
#include "bsp/periph_setup/Inc/main.h"
#include <stm32g0xx_hal.h>

static bool bench_clock(uint32_t *value)
{
    // TIM2 is the 1 MHz HAL time base, not the RTOS tick.
    if (TIM2->ARR != 999U || !(TIM2->CR1 & TIM_CR1_CEN)) return false;
    for (unsigned i = 0; i < 12; ++i) {
        uint32_t ms = HAL_GetTick(), sub = TIM2->CNT;
        if (!(TIM2->SR & TIM_SR_UIF) && ms == HAL_GetTick()) {
            *value = ms * 1000U + sub;
            return true;
        }
    }
    return false;
}

static bool bench_pins(bool gate, bool twenty)
{
    const uint32_t b = GPIOB->IDR;
    return (b & LM_EN_Pin) && !!(b & OUT_EN_MCU_Pin) == gate &&
           !!(GPIOB->ODR & OUT_EN_MCU_Pin) == gate &&
           !!(GPIOC->IDR & SNS_SW_Pin) == twenty &&
           !!(GPIOC->ODR & SNS_SW_Pin) == twenty && (DAC1->CR & DAC_CR_EN1);
}

static uint32_t bench_dac(void) { return DAC1->DOR1; }
static void bench_set_code(uint32_t code) { DAC1->DHR12R1 = code; }
#ifdef BENCH_80R
static void bench_return_twenty(void) { GPIOC->BSRR = SNS_SW_Pin; }
#endif

static bool bench_edge(const DividerTransition *t, uint32_t *start)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool ok = bench_live(t, true) && bench_dac() == bench_start_code;
    if (ok) {
        // On the 20 mOhm range this is only a timing marker.
        if (!BENCH_FIXED_20) {
            GPIOC->BRR = SNS_SW_Pin;
            __DSB();
        }
        ok = bench_clock(start);
    }
    __set_PRIMASK(mask);
    return ok;
}

static bool bench_commit(const DividerTransition *t, uint32_t start,
                         uint32_t *elapsed, uint32_t code)
{
    uint32_t mask = __get_PRIMASK(), now = 0;
    __disable_irq();
    bool ok = bench_live(t, BENCH_FIXED_20) && bench_dac() == bench_start_code && bench_clock(&now);
    if (ok) {
        *elapsed = now - start;
        ok = *elapsed >= 5001U && *elapsed <= 5500U;
        if (ok) bench_set_code(code);
    }
    __set_PRIMASK(mask);
    return ok;
}
