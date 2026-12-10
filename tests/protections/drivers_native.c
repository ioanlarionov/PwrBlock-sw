#include "bsp/drivers/ina229/ina229.c"
#include "bsp/drivers/lm51772/lm51772.c"
#include <assert.h>
#include <string.h>
static int        pins[32], masks, callbacks_count;
SPI_HandleTypeDef hspi1 = {SPI1};

void HAL_GPIO_WritePin(int p, int n, int v)
{
    (void)p;
    pins[n] = v;
}

int HAL_GPIO_ReadPin(int p, int n)
{
    (void)p;
    return pins[n];
}

uint32_t __get_PRIMASK(void)
{
    return (uint32_t)masks;
}

void __disable_irq(void)
{
    masks = 1;
}

void __set_PRIMASK(uint32_t m)
{
    masks = (int)m;
}

int HAL_I2C_Mem_Read_IT(
    I2C_HandleTypeDef* a,
    unsigned           b,
    unsigned           c,
    unsigned           d,
    uint8_t*           e,
    unsigned           f
)
{
    (void)a;
    (void)b;
    (void)c;
    (void)d;
    (void)e;
    (void)f;
    return 0;
}

int HAL_I2C_Mem_Write_IT(
    I2C_HandleTypeDef* a,
    unsigned           b,
    unsigned           c,
    unsigned           d,
    uint8_t*           e,
    unsigned           f
)
{
    (void)a;
    (void)b;
    (void)c;
    (void)d;
    (void)e;
    (void)f;
    return 0;
}

int HAL_SPI_TransmitReceive_IT(
    SPI_HandleTypeDef* a, uint8_t* b, uint8_t* c, uint16_t d
)
{
    (void)a;
    (void)b;
    memset(c, 0x55, d);
    return 0;
}

void HAL_SPI_Abort(SPI_HandleTypeDef* a)
{
    (void)a;
}

static void done(void)
{
    callbacks_count++;
}

int main(int argc, char** argv)
{
    assert(argc == 3);
    pins[12] = 1;
    if (!strcmp(argv[1], "gpio")) {
        lm51772_output_set(true);
        assert(!pins[14]);
        assert(lm51772_output_rearm(0));
        lm51772_output_set(true);
        assert(pins[14]);
        uint32_t queued = lm51772_output_generation();
        lm51772_output_trip();
        assert(!pins[14]);
        lm51772_output_set(true);
        assert(!pins[14]);
        pins[12] = 0;
        assert(!lm51772_output_rearm(lm51772_output_generation()));
        pins[12] = 1;
        assert(lm51772_output_rearm(lm51772_output_generation()));
        assert(!pins[14]);
        lm51772_output_set_guarded(true, queued);
        assert(!pins[14]);
        lm51772_output_set(true);
        assert(pins[14]);
        pins[12] = 0;
        assert(!lm51772_output_get());
        lm51772_output_set(true);
        assert(!pins[14]);
        masks = 1;
        lm51772_output_trip();
        assert(masks == 1);
    }
    else if (!strcmp(argv[1], "spi_write_destination")) {
        uint8_t previous[3] = {0}, value[2] = {0x80, 0};
        ina229_init(5, done);
        assert(ina229_reg_read(INA229_REG_VBUS, previous));
        HAL_SPI_TxRxCpltCallback(&hspi1);
        assert(previous[0] == 0x55);
        memset(previous, 0xAA, 3);
        assert(ina229_reg_write(INA229_REG_DIAG_ALRT, value));
        HAL_SPI_TxRxCpltCallback(&hspi1);
        assert(
            previous[0] == 0xAA && previous[1] == 0xAA && previous[2] == 0xAA &&
            callbacks_count == 2
        );
        ina229_serialize_shunt_cal(.030f, value);
        assert(value[0] == 14 && value[1] == 166); /* 3750 */
    }
    else
        assert(0);
    return 0;
}
