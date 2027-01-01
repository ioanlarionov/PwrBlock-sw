#pragma once

#include "scpi/scpi.h"
#include "regulator/regulator_task.h"

// Only the USB command dispatcher owns the parser registers.
static void sync_output_status(scpi_t *ctx)
{
#ifdef Q10_CONTINUOUS
    uint32_t rising;
    scpi_reg_val_t bits = regulator_questionable(&rising);
    scpi_reg_val_t old = SCPI_RegGet(ctx, SCPI_REG_QUESC);
    SCPI_RegSet(ctx, SCPI_REG_QUESC, (old & ~3U) | bits);
    SCPI_RegSetBits(ctx, SCPI_REG_QUES, rising);
#else
    (void)ctx;
#endif
}

static scpi_result_t output_questionable_condition(scpi_t *ctx)
{
    sync_output_status(ctx);
    return SCPI_StatusQuestionableConditionQ(ctx);
}

static scpi_result_t output_questionable_event(scpi_t *ctx)
{
    sync_output_status(ctx);
    return SCPI_StatusQuestionableEventQ(ctx);
}

static scpi_result_t output_status_byte(scpi_t *ctx)
{
    sync_output_status(ctx);
    return SCPI_CoreStbQ(ctx);
}

static scpi_result_t output_clear_status(scpi_t *ctx)
{
    sync_output_status(ctx);
    return SCPI_CoreCls(ctx);
}

static scpi_result_t output_status_preset(scpi_t *ctx)
{
    sync_output_status(ctx);
    return SCPI_StatusPreset(ctx);
}

static scpi_result_t output_reset(scpi_t *ctx)
{
#ifdef Q10_CONTINUOUS
    if (!regulator_scpi_reset()) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    sync_output_status(ctx);
#else
    (void)ctx;
#endif
    return SCPI_RES_OK;
}
