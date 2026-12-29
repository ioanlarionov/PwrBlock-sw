/*
 * Copyright 2026 Everypin
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "lm51772.h"
#include "lm51772_conf.h"
#include "main.h"

#include <stm32g0xx_hal.h>

bool lm51772_read(void* bus_handler, uint8_t reg_addr, uint8_t* rx_buff)
{
    return HAL_I2C_Mem_Read_IT(
               (I2C_HandleTypeDef*)bus_handler,
               LM51772_ADDR,
               reg_addr,
               I2C_MEMADD_SIZE_8BIT,
               rx_buff,
               1
           ) == HAL_OK;
}

bool lm51772_write(void* bus_handler, uint8_t reg_addr, uint8_t* tx_buff)
{
    return HAL_I2C_Mem_Write_IT(
               (I2C_HandleTypeDef*)bus_handler,
               LM51772_ADDR,
               reg_addr,
               I2C_MEMADD_SIZE_8BIT,
               tx_buff,
               1
           ) == HAL_OK;
}

#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
// LM51772 Rev D p.62, I2C auto-increment, LSB at 0x0C then MSB at 0x0D.
bool lm51772_write_target_pair(void *bus_handler, uint8_t bytes[2])
{
    return HAL_I2C_Mem_Write_IT((I2C_HandleTypeDef *)bus_handler, LM51772_ADDR,
        LM51772_REG_VOUT_TARGET1_LSB, I2C_MEMADD_SIZE_8BIT, bytes, 2) == HAL_OK;
}
#endif

void lm51772_on(void)
{
    HAL_GPIO_WritePin(LM_EN_GPIO_Port, LM_EN_Pin, GPIO_PIN_SET);
}

void lm51772_off(void)
{
    HAL_GPIO_WritePin(LM_EN_GPIO_Port, LM_EN_Pin, GPIO_PIN_RESET);
}

/* Starts inhibited before the RTOS or monitor initialization. */
static volatile bool     output_inhibited = true;
static volatile uint32_t output_generation;

bool lm51772_alert_active(void)
{
    return HAL_GPIO_ReadPin(INA_ALERT_GPIO_Port, INA_ALERT_Pin) ==
           GPIO_PIN_RESET;
}

// Invalidate queued starts and any pending range restoration immediately.
// A user OFF must never acknowledge an existing protection latch.
void lm51772_output_cancel(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ++output_generation;
    HAL_GPIO_WritePin(OUT_EN_MCU_GPIO_Port, OUT_EN_MCU_Pin, GPIO_PIN_RESET);
    __set_PRIMASK(primask);
}

void lm51772_output_trip(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    output_inhibited = true;
    ++output_generation;
    HAL_GPIO_WritePin(OUT_EN_MCU_GPIO_Port, OUT_EN_MCU_Pin, GPIO_PIN_RESET);
    __set_PRIMASK(primask);
}

uint32_t lm51772_output_generation(void)
{
    return output_generation;
}

bool lm51772_output_rearm(uint32_t generation)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool allowed = generation == output_generation && !lm51772_alert_active();
    if (allowed) output_inhibited = false;
    __set_PRIMASK(primask);
    return allowed;
}

bool lm51772_output_get(void)
{
    return !output_inhibited && !lm51772_alert_active() &&
           HAL_GPIO_ReadPin(OUT_EN_MCU_GPIO_Port, OUT_EN_MCU_Pin) ==
               GPIO_PIN_SET;
}

void lm51772_output_set_guarded(bool enabled, uint32_t generation)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
#ifdef DIV_TRACE_ISOLATED
    // Keep the terminal gate low for all paths including button and queued ON.
    enabled = false;
#endif
    bool allow = enabled && generation == output_generation &&
                 !output_inhibited && !lm51772_alert_active();
    HAL_GPIO_WritePin(
        OUT_EN_MCU_GPIO_Port,
        OUT_EN_MCU_Pin,
        allow ? GPIO_PIN_SET : GPIO_PIN_RESET
    );
    __set_PRIMASK(primask);
}

void lm51772_output_set(bool enabled)
{
    lm51772_output_set_guarded(enabled, lm51772_output_generation());
}

#ifdef Q10_COMMISSIONING
bool lm51772_shunt_20mohm_selected(void)
{
    return HAL_GPIO_ReadPin(SNS_SW_GPIO_Port, SNS_SW_Pin) == GPIO_PIN_SET;
}
#endif

void lm51772_shunt_fixed_20mohm_init(void)
{
    // PC13 high selects Q9 / 20 mOhm. GPIO boot state is also high.
    HAL_GPIO_WritePin(SNS_SW_GPIO_Port, SNS_SW_Pin, GPIO_PIN_SET);
}
