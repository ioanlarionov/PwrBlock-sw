#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    void* Instance;
} SPI_HandleTypeDef;

typedef struct
{
    int unused;
} I2C_HandleTypeDef;

#define SPI1                  ((void*)1)
#define HAL_OK                0
#define GPIO_PIN_SET          1
#define GPIO_PIN_RESET        0
#define I2C_MEMADD_SIZE_8BIT  1
#define INA_ALERT_GPIO_Port   1
#define INA_ALERT_Pin         12
#define OUT_EN_MCU_GPIO_Port  1
#define OUT_EN_MCU_Pin        14
#define INA_SPI_NSS_GPIO_Port 1
#define INA_SPI_NSS_Pin       4
#define LM_EN_GPIO_Port       1
#define LM_EN_Pin             2
#define SNS_SW_GPIO_Port      1
#define SNS_SW_Pin            13
void     HAL_GPIO_WritePin(int port, int pin, int value);
int      HAL_GPIO_ReadPin(int port, int pin);
uint32_t __get_PRIMASK(void);
void     __disable_irq(void);
void     __set_PRIMASK(uint32_t value);
int      HAL_I2C_Mem_Read_IT(
         I2C_HandleTypeDef*, unsigned, unsigned, unsigned, uint8_t*, unsigned
     );
int HAL_I2C_Mem_Write_IT(
    I2C_HandleTypeDef*, unsigned, unsigned, unsigned, uint8_t*, unsigned
);
int HAL_SPI_TransmitReceive_IT(
    SPI_HandleTypeDef*, uint8_t*, uint8_t*, uint16_t
);
void HAL_SPI_Abort(SPI_HandleTypeDef*);
