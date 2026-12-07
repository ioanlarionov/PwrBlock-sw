/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Everypin
 */
#include "usb2422.h"

#include <string.h>

#include "main.h"

#define USB2422_ADDRESS       (0x2CU << 1)
#define USB2422_BLOCK_SIZE    32U
#define USB2422_TIMEOUT_MS    50U
#define USB2422_STCD          0xFFU
#define USB2422_USB_ATTACH    0x01U

extern I2C_HandleTypeDef hi2c1;

static bool ready;

/* USB2422 DS00001726B, table 4-3: reproduce the internal ROM defaults.
 * SMBus reset defaults are mostly zero, so the complete image is required.
 * Self-powered, HS enabled, single TT, both ports enabled/removable;
 * individual power/OC reporting, no battery charging, no port remapping.
 * Rev.1 does not connect PRTPWR/OCS to power switches; retain the ROM
 * configuration (OCS inputs have internal pull-ups), not unsupported modes.
 * Reserved registers and unused string descriptors must remain zero.
 */
static const uint8_t config[256] = {
    [0x00] = 0x24, // VID 0x0424 (Microchip default)
    [0x01] = 0x04,
    [0x02] = 0x22, // PID 0x2422
    [0x03] = 0x24,
    [0x04] = 0xA0, // Device revision 0x00A0
    [0x06] = 0x8B, // CFG1
    [0x07] = 0x20, // CFG2: 8 ms OC timer, no dynamic power switching
    [0x08] = 0x02, // CFG3: strings disabled, standard port mapping
    [0x0C] = 0x01, // MAXPS: 2 mA upstream draw, self-powered
    [0x0D] = 0x32, // MAXPB
    [0x0E] = 0x01, // HCMCS
    [0x0F] = 0x32, // HCMCB
    [0x10] = 0x32, // PWRT: 100 ms
};

static HAL_StatusTypeDef write_block(uint8_t reg, const uint8_t* data,
                                    uint8_t count)
{
    // SMBus Block Write: command/register, byte count, then payload.
    // A plain I2C register write without the count is rejected by USB2422.
    uint8_t frame[USB2422_BLOCK_SIZE + 2U];
    frame[0] = reg;
    frame[1] = count;
    memcpy(&frame[2], data, count);
    return HAL_I2C_Master_Transmit(&hi2c1, USB2422_ADDRESS, frame,
                                   count + 2U, USB2422_TIMEOUT_MS);
}

void usb2422_init(void)
{
    ready = false;
    HAL_GPIO_WritePin(USBHUB_NRST_GPIO_Port, USBHUB_NRST_Pin, GPIO_PIN_RESET);
    HAL_Delay(1); // RESET_N minimum 1 us; also discharge C111.

    // CFG_SEL0 shares SCL: release reset only with an idle bus so the hub
    // samples SMBus mode. No other I2C users may run during this sequence.
    if (HAL_GPIO_ReadPin(I2C1_SCL_GPIO_Port, I2C1_SCL_Pin) != GPIO_PIN_SET ||
        HAL_GPIO_ReadPin(I2C1_SDA_GPIO_Port, I2C1_SDA_Pin) != GPIO_PIN_SET) {
        return;
    }
    HAL_GPIO_WritePin(USBHUB_NRST_GPIO_Port, USBHUB_NRST_Pin, GPIO_PIN_SET);
    HAL_Delay(20); // Oscillator/reset settling before the first SMBus transfer.

    for (uint16_t reg = 0; reg < sizeof(config); reg += USB2422_BLOCK_SIZE) {
        if (write_block((uint8_t)reg, &config[reg], USB2422_BLOCK_SIZE) != HAL_OK) {
            goto fail;
        }
    }

    // Attach only after the entire image has been accepted (STCD was zero).
    const uint8_t attach = USB2422_USB_ATTACH;
    if (write_block(USB2422_STCD, &attach, 1) != HAL_OK) {
        goto fail;
    }
    ready = true;
    return;

fail:
    HAL_GPIO_WritePin(USBHUB_NRST_GPIO_Port, USBHUB_NRST_Pin, GPIO_PIN_RESET);
}

bool usb2422_is_ready(void)
{
    return ready;
}
