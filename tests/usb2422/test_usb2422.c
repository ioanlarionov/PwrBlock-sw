#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "usb2422.h"

I2C_HandleTypeDef hi2c1;
static uint8_t registers[256];
static unsigned calls, fail_at, attach_count, reset_ms, settle_ms;
static HAL_StatusTypeDef failure;
static GPIO_PinState reset_level;
static int stuck_pin;

void HAL_GPIO_WritePin(int port, int pin, GPIO_PinState state)
{
    assert(port == USBHUB_NRST_GPIO_Port && pin == USBHUB_NRST_Pin);
    if (state == GPIO_PIN_SET) {
        assert(reset_ms >= 1);
        assert(stuck_pin == 0);
    }
    reset_level = state;
}

GPIO_PinState HAL_GPIO_ReadPin(int port, int pin)
{
    assert(port == I2C1_SCL_GPIO_Port);
    assert(pin == I2C1_SCL_Pin || pin == I2C1_SDA_Pin);
    return pin == stuck_pin ? GPIO_PIN_RESET : GPIO_PIN_SET;
}

void HAL_Delay(uint32_t ms)
{
    if (reset_level == GPIO_PIN_RESET) reset_ms += ms;
    else settle_ms += ms;
}

HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef* bus, uint16_t addr,
                                         uint8_t* data, uint16_t size,
                                         uint32_t timeout)
{
    assert(bus == &hi2c1 && addr == 0x58);
    assert(reset_level == GPIO_PIN_SET && settle_ms >= 20);
    assert(timeout > 0 && timeout <= 50);
    assert(size == data[1] + 2 && data[1] > 0 && data[1] <= 32);
    ++calls;
    if (calls <= 8) {
        assert(data[0] == (calls - 1) * 32 && data[1] == 32);
        if (calls == 8) assert(data[33] == 0); // No premature attach.
    } else {
        assert(calls == 9 && data[0] == 0xFF && data[1] == 1 && data[2] == 1);
    }
    if (calls == fail_at) return failure;
    memcpy(&registers[data[0]], &data[2], data[1]);
    if (data[0] == 0xFF) ++attach_count;
    return HAL_OK;
}

static void reset_mock(void)
{
    memset(registers, 0xCC, sizeof(registers));
    calls = fail_at = attach_count = reset_ms = settle_ms = 0;
    stuck_pin = 0;
    reset_level = GPIO_PIN_RESET;
}

int main(void)
{
    assert(!usb2422_is_ready());
    reset_mock();
    usb2422_init();
    assert(usb2422_is_ready() && calls == 9 && attach_count == 1);
    assert(reset_level == GPIO_PIN_SET);
    const uint8_t rom_header[] = {
        0x24, 0x04, 0x22, 0x24, 0xA0, 0, 0x8B, 0x20, 0x02,
        0, 0, 0, 1, 0x32, 1, 0x32, 0x32
    };
    assert(memcmp(registers, rom_header, sizeof(rom_header)) == 0);
    for (unsigned i = sizeof(rom_header); i < 255; ++i) assert(registers[i] == 0);
    assert(registers[255] == 1);

    // Every transfer failure must abort, skip attach, and hold reset.
    for (unsigned status = HAL_ERROR; status <= HAL_TIMEOUT; ++status) {
        for (unsigned transfer = 1; transfer <= 9; ++transfer) {
            reset_mock();
            fail_at = transfer;
            failure = (HAL_StatusTypeDef)status;
            usb2422_init();
            assert(!usb2422_is_ready() && calls == transfer && attach_count == 0);
            assert(reset_level == GPIO_PIN_RESET);
        }
    }
    for (int pin = I2C1_SCL_Pin; pin <= I2C1_SDA_Pin; ++pin) {
        reset_mock();
        stuck_pin = pin;
        usb2422_init();
        assert(!usb2422_is_ready() && calls == 0 && reset_level == GPIO_PIN_RESET);
    }
    puts("USB2422: framing, full image, attach ordering and failure paths passed");
    return 0;
}
