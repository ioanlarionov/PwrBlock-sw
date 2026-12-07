#pragma once
#include <stdint.h>

typedef struct { int unused; } I2C_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
#define USBHUB_NRST_GPIO_Port 1
#define USBHUB_NRST_Pin 6
#define I2C1_SCL_GPIO_Port 2
#define I2C1_SCL_Pin 9
#define I2C1_SDA_GPIO_Port 2
#define I2C1_SDA_Pin 10

void HAL_GPIO_WritePin(int port, int pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(int port, int pin);
void HAL_Delay(uint32_t ms);
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef* bus, uint16_t addr,
                                         uint8_t* data, uint16_t size,
                                         uint32_t timeout);
