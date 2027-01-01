#include "scpi_def.h"
#include "output_status.h"
#include "regulator/regulator.h"
#include "regulator/regulator_task.h"
#include "indication/indication.h"
#include "control/control.h"
#include "control/protection_control.h"
#include "scpi/scpi.h"
#include "bsp/periph_setup/Inc/main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

char         scpi_input_buffer[SCPI_INPUT_BUFFER_LENGTH];
scpi_error_t scpi_error_queue_data[SCPI_ERROR_QUEUE_SIZE];
scpi_t       scpi_context;

extern uint8_t buffer_in[225];
extern size_t  buffer_in_len;

extern uint32_t diagnostic_reset_flags;
extern volatile uint32_t diagnostic_pd_contracts;
extern volatile uint32_t diagnostic_pd_losses;

#ifdef BENCH_SCPI
#include <math.h>

static scpi_result_t bench_time(scpi_t *ctx, bool hold)
{
    scpi_number_t p;
    scpi_parameter_t extra;
    if (!SCPI_ParamNumber(ctx, scpi_special_numbers_def, &p, TRUE))
        return SCPI_RES_ERR;
    if (SCPI_Parameter(ctx, &extra, FALSE) || p.special ||
        (p.unit != SCPI_UNIT_NONE && p.unit != SCPI_UNIT_SECOND))
        goto invalid;
    double ms = p.content.value * 1000.;
    if (!isfinite(ms) || ms < 0.99999 || ms > (hold ? 1000.00001 : 2000.00001))
        goto invalid;
    uint32_t duration = (uint32_t)(ms + .5);
    if (fabs(ms - duration) > .00001) goto invalid;
    if (!regulator_bench_time_set(hold, duration)) {
        SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
        return SCPI_RES_ERR;
    }
    return SCPI_RES_OK;
invalid:
    SCPI_ErrorPush(ctx, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    return SCPI_RES_ERR;
}

static scpi_result_t SCPI_CCWait(scpi_t *ctx) { return bench_time(ctx, false); }
static scpi_result_t SCPI_CCHold(scpi_t *ctx) { return bench_time(ctx, true); }
static scpi_result_t SCPI_CCWaitQ(scpi_t *ctx)
{
    SCPI_ResultDouble(ctx, regulator_bench_time_ms(false) / 1000.);
    return SCPI_RES_OK;
}
static scpi_result_t SCPI_CCHoldQ(scpi_t *ctx)
{
    SCPI_ResultDouble(ctx, regulator_bench_time_ms(true) / 1000.);
    return SCPI_RES_OK;
}
static scpi_result_t SCPI_CCCountQ(scpi_t *ctx)
{
    if (regulator_bench_busy()) return SCPI_RES_ERR;
    SCPI_ResultUInt32(ctx, regulator_bench_count());
    return SCPI_RES_OK;
}
static scpi_result_t SCPI_CCSampleQ(scpi_t *ctx)
{
    int32_t i;
    BenchSample a;
    if (!SCPI_ParamInt32(ctx, &i, TRUE) || i < 0 || regulator_bench_busy() ||
        !regulator_bench_sample((uint32_t)i, &a)) return SCPI_RES_ERR;
    SCPI_ResultUInt32(ctx, a.pair_us);
    SCPI_ResultInt32(ctx, a.mv);
    SCPI_ResultInt32(ctx, a.ma);
    SCPI_ResultUInt32(ctx, a.mode_lag_us);
    SCPI_ResultUInt32(ctx, a.mode);
    SCPI_ResultUInt32(ctx, a.status);
    return SCPI_RES_OK;
}
#endif

#ifdef Q10_CONTINUOUS
static scpi_result_t SCPI_OutputModeQ(scpi_t *ctx)
{
    RegulatorDrvOutMode mode = regulator_drv_mode_get();
    const char *name = !regulator_output_get() ? "OFF" :
        mode == REGULATOR_DRV_OUT_MODE_CC ? "CC" :
        mode == REGULATOR_DRV_OUT_MODE_CV ? "CV" : "START";
    SCPI_ResultCharacters(ctx, name, strlen(name));
    return SCPI_RES_OK;
}
#endif

static scpi_result_t SCPI_DividerQ(scpi_t* context)
{
    SCPI_ResultUInt32(context, regulator_drv_divider());
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_DividerTraceQ(scpi_t* context)
{
    DividerTrace t = regulator_drv_trace();
    SCPI_ResultUInt32(context, t.stage);
    SCPI_ResultUInt32(context, t.fault);
    SCPI_ResultUInt32(context, t.reg);
    SCPI_ResultUInt32(context, t.mask);
    SCPI_ResultUInt32(context, t.expected);
    SCPI_ResultUInt32(context, t.actual);
    SCPI_ResultUInt32(context, t.status_before);
    SCPI_ResultUInt32(context, t.status_final);
    SCPI_ResultUInt32(context, t.elapsed_ms);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_DividerTimingQ(scpi_t* context)
{
    uint32_t count, stop, select;
    regulator_drv_timing(&count, &stop, &select);
    SCPI_ResultUInt32(context, count);
    SCPI_ResultUInt32(context, stop);
    SCPI_ResultUInt32(context, select);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_PdEventsQ(scpi_t* context)
{
    SCPI_ResultUInt32(context, diagnostic_pd_contracts);
    SCPI_ResultUInt32(context, diagnostic_pd_losses);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_UptimeQ(scpi_t* context)
{
    SCPI_ResultUInt32(context, HAL_GetTick());
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_ResetCauseQ(scpi_t* context)
{
    SCPI_ResultUInt32(context, diagnostic_reset_flags);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_ButtonLed(scpi_t* context)
{
    int32_t red, green, blue;
    if (!SCPI_ParamInt32(context, &red, TRUE) ||
        !SCPI_ParamInt32(context, &green, TRUE) ||
        !SCPI_ParamInt32(context, &blue, TRUE)) return SCPI_RES_ERR;
    if (!indication_button_rgb_set(red, green, blue)) {
        SCPI_ErrorPush(context, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
        return SCPI_RES_ERR;
    }
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_ButtonLedQ(scpi_t* context)
{
    uint32_t rgb = indication_button_rgb_get();
    SCPI_ResultInt32(context, (rgb >> 16) & 0xFF);
    SCPI_ResultInt32(context, (rgb >> 8) & 0xFF);
    SCPI_ResultInt32(context, rgb & 0xFF);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_ButtonLedAuto(scpi_t* context)
{
    (void)context;
    indication_button_follow_out();
    return SCPI_RES_OK;
}

#ifdef Q10_COMMISSIONING
#ifdef BENCH_80R
#ifndef BENCH_30R_SCPI
static scpi_result_t SCPI_BenchRun(scpi_t *ctx)
{
    if (regulator_bench_request()) return SCPI_RES_OK;
    SCPI_ErrorPush(ctx, SCPI_ERROR_EXECUTION_ERROR);
    return SCPI_RES_ERR;
}
#endif
static scpi_result_t SCPI_BenchQ(scpi_t *ctx)
{
    BenchTrace t = regulator_bench_trace();
    SCPI_ResultUInt32(ctx, t.phase);
    SCPI_ResultUInt32(ctx, t.delay_us);
    SCPI_ResultUInt32(ctx, t.dac_before);
    SCPI_ResultUInt32(ctx, t.dac_after);
    SCPI_ResultInt32(ctx, t.before_mv);
    SCPI_ResultInt32(ctx, t.before_ma);
    SCPI_ResultInt32(ctx, t.after_mv);
    SCPI_ResultInt32(ctx, t.after_ma);
    SCPI_ResultUInt32(ctx, t.status);
    SCPI_ResultUInt32(ctx, t.cv_mode);
    SCPI_ResultInt32(ctx, t.first_cc_mv);
    SCPI_ResultInt32(ctx, t.first_cc_ma);
    SCPI_ResultUInt32(ctx, t.first_cc_status);
    SCPI_ResultUInt32(ctx, t.first_cc_mode);
    SCPI_ResultUInt32(ctx, t.last_cc_mode);
    SCPI_ResultUInt32(ctx, t.rise_delay_us);
    SCPI_ResultUInt32(ctx, t.rise_mv);
    SCPI_ResultUInt32(ctx, t.target_code);
    SCPI_ResultUInt32(ctx, t.target_delay_us);
    SCPI_ResultUInt32(ctx, t.sample_delay_us);
    SCPI_ResultUInt32(ctx, t.issue_delay_us);
    SCPI_ResultUInt32(ctx, t.cc_seen_us);
    SCPI_ResultInt32(ctx, t.charge_max_ma);
    SCPI_ResultInt32(ctx, t.charge_pair_mv);
    SCPI_ResultUInt32(ctx, t.charge_read_us);
    SCPI_ResultUInt32(ctx, t.cc_ready_us);
    return SCPI_RES_OK;
}
#endif

static scpi_result_t SCPI_UvQ(scpi_t *ctx)
{
    uint32_t values[6];
    if (!regulator_uv_snapshot(values)) return SCPI_RES_ERR;
    for (unsigned i = 0; i < 6; ++i) SCPI_ResultUInt32(ctx, values[i]);
    return SCPI_RES_OK;
}

static scpi_result_t SCPI_StartQ(scpi_t *ctx)
{
    StartTrace t = regulator_start_trace();
    SCPI_ResultUInt32(ctx, t.phase);
    SCPI_ResultInt32(ctx, t.terminal_mv);
    SCPI_ResultUInt32(ctx, t.command_mv);
    SCPI_ResultUInt32(ctx, t.lm_status);
    return SCPI_RES_OK;
}
#endif

const scpi_command_t scpi_commands[] = {
#ifdef Q10_COMMISSIONING
#ifdef BENCH_80R
#ifndef BENCH_30R_SCPI
    {.pattern = "DIAGnostic:RESistor:RUN", .callback = SCPI_BenchRun},
#endif
#ifdef BENCH_SCPI
    {.pattern = "DIAGnostic:RESistor:WAIT", .callback = SCPI_CCWait},
    {.pattern = "DIAGnostic:RESistor:WAIT?", .callback = SCPI_CCWaitQ},
    {.pattern = "DIAGnostic:RESistor:HOLD", .callback = SCPI_CCHold},
    {.pattern = "DIAGnostic:RESistor:HOLD?", .callback = SCPI_CCHoldQ},
    {.pattern = "DIAGnostic:RESistor:POINts?", .callback = SCPI_CCCountQ},
    {.pattern = "DIAGnostic:RESistor:DATA?", .callback = SCPI_CCSampleQ},
#endif
    {.pattern = "DIAGnostic:RESistor?", .callback = SCPI_BenchQ},
#endif
    {.pattern = "DIAGnostic:UV?", .callback = SCPI_UvQ},
    {.pattern = "DIAGnostic:STARt?", .callback = SCPI_StartQ},
#endif
    {.pattern = "DIAGnostic:DIVider:TRACe?", .callback = SCPI_DividerTraceQ},
    {.pattern = "DIAGnostic:DIVider:TIMing?", .callback = SCPI_DividerTimingQ},
    {.pattern = "DIAGnostic:DIVider?", .callback = SCPI_DividerQ},
    {.pattern = "DIAGnostic:PD:EVENts?", .callback = SCPI_PdEventsQ},
    {.pattern = "DIAGnostic:UPTime?", .callback = SCPI_UptimeQ},
    {.pattern = "DIAGnostic:RESet:CAUSe?", .callback = SCPI_ResetCauseQ},
    {.pattern = "DIAGnostic:LED:BUTTON:AUTO", .callback = SCPI_ButtonLedAuto},
    {.pattern = "DIAGnostic:LED:BUTTON", .callback = SCPI_ButtonLed},
    {.pattern = "DIAGnostic:LED:BUTTON?", .callback = SCPI_ButtonLedQ},
    /* IEEE Mandated Commands (SCPI std V1999.0 4.1.1) */
    {
     .pattern  = "*CLS",
     .callback = output_clear_status,
     },
    {
     .pattern  = "*ESE",
     .callback = SCPI_CoreEse,
     },
    {
     .pattern  = "*ESE?",
     .callback = SCPI_CoreEseQ,
     },
    {
     .pattern  = "*ESR?",
     .callback = SCPI_CoreEsrQ,
     },
    {
     .pattern  = "*IDN?",
     .callback = SCPI_CoreIdnQ,
     },
    {
     .pattern  = "*OPC",
     .callback = SCPI_CoreOpc,
     },
    {
     .pattern  = "*OPC?",
     .callback = SCPI_CoreOpcQ,
     },
    {
     .pattern  = "*RST",
     .callback = SCPI_CoreRst,
     },
    {
     .pattern  = "*SRE",
     .callback = SCPI_CoreSre,
     },
    {
     .pattern  = "*SRE?",
     .callback = SCPI_CoreSreQ,
     },
    {
     .pattern  = "*STB?",
     .callback = output_status_byte,
     },
    {
     .pattern  = "*TST?",
     .callback = SCPI_CoreTstQ,
     },
    {
     .pattern  = "*WAI",
     .callback = SCPI_CoreWai,
     },
    {
     .pattern  = "*SAV",
     .callback = SCPI_SaveState,
     },
    {
     .pattern  = "*RCL",
     .callback = SCPI_RecallState,
     },

    /* Required SCPI commands (SCPI std V1999.0 4.2.1) */
    {
     .pattern  = "SYSTem:ERRor[:NEXT]?",
     .callback = SCPI_SystemErrorNextQ,
     },
    {
     .pattern  = "SYSTem:ERRor:COUNt?",
     .callback = SCPI_SystemErrorCountQ,
     },
    {
     .pattern  = "SYSTem:VERSion?",
     .callback = SCPI_SystemVersionQ,
     },
    /* Base functions */
    {
     .pattern  = "OUTPut[:STATe]",
     .callback = SCPI_Output,
     },
    {
     .pattern  = "OUTPut[:STATe]?",
     .callback = SCPI_OutputQ,
     },
    /* SYSTem Subsystem */
    {
     .pattern  = "SYSTem:CAPability?",
     .callback = SCPI_SystemCapabilityQ,
     },
    {
     .pattern  = "SYSTem:LOCal",
     .callback = SCPI_SystemLocal,
     },
    {
     .pattern  = "SYSTem:REMote",
     .callback = SCPI_SystemRemote,
     },
    {
     .pattern  = "SYSTem:RWLock",
     .callback = SCPI_SystemRWlock,
     },
    /* SOURce Subsystem */
    {
     .pattern  = "[SOURce]:CURRent[:LEVel][:IMMediate][:AMPLitude]",
     .callback = SCPI_Current,
     },
    {
     .pattern  = "[SOURce]:CURRent[:LEVel][:IMMediate][:AMPLitude]?",
     .callback = SCPI_CurrentQ,
     },
    {
     .pattern  = "[SOURce]:VOLTage[:LEVel][:IMMediate][:AMPLitude]",
     .callback = SCPI_Voltage,
     },
    {
     .pattern  = "[SOURce]:VOLTage[:LEVel][:IMMediate][:AMPLitude]?",
     .callback = SCPI_VoltageQ,
     },
    {
     .pattern  = "[SOURce]:CURRent:PROTection:STATe",
     .callback = SCPI_CurrentProtectionState,
     },
    {
     .pattern  = "[SOURce]:CURRent:PROTection:STATe?",
     .callback = SCPI_CurrentProtectionStateQ,
     },
    {
     .pattern  = "[SOURce]:CURRent:PROTection:LEVel",
     .callback = SCPI_CurrentProtectionLevel,
     },
    {
     .pattern  = "[SOURce]:CURRent:PROTection:LEVel?",
     .callback = SCPI_CurrentProtectionLevelQ,
     },
    {
     .pattern  = "[SOURce]:CURRent:PROTection:CLEar",
     .callback = SCPI_CurrentProtectionClear,
     },
    {.pattern="[SOURce]:VOLTage:PROTection:LEVel", .callback=SCPI_VoltageProtectionLevel},
    {.pattern="[SOURce]:VOLTage:PROTection:LEVel?", .callback=SCPI_VoltageProtectionLevelQ},
    {.pattern="[SOURce]:POWer:PROTection:LEVel", .callback=SCPI_PowerProtectionLevel},
    {.pattern="[SOURce]:POWer:PROTection:LEVel?", .callback=SCPI_PowerProtectionLevelQ},
    {.pattern="[SOURce]:TEMPerature:PROTection:LEVel?", .callback=SCPI_TemperatureProtectionLevelQ},
#ifdef Q10_CONTINUOUS
    {.pattern="OUTPut:MODE?", .callback=SCPI_OutputModeQ},
#endif
    {.pattern="OUTPut:PROTection:TRIPped?", .callback=SCPI_ProtectionTrippedQ},
    {.pattern="OUTPut:PROTection:REASon?", .callback=SCPI_ProtectionReasonQ},
    {.pattern="OUTPut:PROTection:CLEar", .callback=SCPI_ProtectionClear},
    {.pattern="OUTPut:PROTection:EFFective?", .callback=SCPI_ProtectionEffectiveQ},
    // LM51772 status byte
    {
     .pattern  = "SOURce:STATus?",
     .callback = SCPI_SourceStatusQ,
     },
    {
     .pattern  = "SOURce:STATus:CLEar",
     .callback = SCPI_SourceStatusClear,
     },
    /* STATus subsystem */
    {
     .pattern  = "STATus:OPERation[:EVENt]?",
     .callback = SCPI_StatusOperationEventQ,
     },
    {
     .pattern  = "STATus:OPERation:CONDition?",
     .callback = SCPI_StatusOperationConditionQ,
     },
    {
     .pattern  = "STATus:OPERation:ENABle",
     .callback = SCPI_StatusOperationEnable,
     },
    {
     .pattern  = "STATus:OPERation:ENABle?",
     .callback = SCPI_StatusOperationEnableQ,
     },
    {
     .pattern  = "STATus:QUEStionable[:EVENt]?",
     .callback = output_questionable_event,
     },
    {
     .pattern  = "STATus:QUEStionable:CONDition?",
     .callback = output_questionable_condition,
     },
    {
     .pattern  = "STATus:QUEStionable:ENABle",
     .callback = SCPI_StatusQuestionableEnable,
     },
    {
     .pattern  = "STATus:QUEStionable:ENABle?",
     .callback = SCPI_StatusQuestionableEnableQ,
     },
    {
     .pattern  = "STATus:PRESet",
     .callback = output_status_preset,
     },
    /* MEASure subsystem */
    {
     .pattern  = "MEASure[:SCALar]:VOLTage[:DC]?",
     .callback = SCPI_MeasureVoltageQ,
     },
    {
     .pattern  = "MEASure[:SCALar]:CURRent[:DC]?",
     .callback = SCPI_MeasureCurrentQ,
     },
    {
     .pattern  = "MEASure[:SCALar]:POWer[:DC]?",
     .callback = SCPI_MeasurePowerQ,
     },
    {
     .pattern  = "MEASure[:SCALar]:TEMPerature:SHUNt?",
     .callback = SCPI_MeasureTemperatureShuntQ,
     },
    {
     .pattern  = "MEASure[:SCALar]:TEMPerature:TERMinal?",
     .callback = SCPI_MeasureTemperatureTerminalQ,
     },
    /* CALibration subsystem */
    {.pattern  = "CALibration:SECUre:STATe",
     .callback = SCPI_CalibrationSecureState},
    {.pattern  = "CALibration:SECUre:STATe?",
     .callback = SCPI_CalibrationSecureStateQ},
    {.pattern  = "CALibration:VOLTage:SLOPe",
     .callback = SCPI_CalibrationVoltageSlope},
    {.pattern  = "CALibration:VOLTage:SLOPe?",
     .callback = SCPI_CalibrationVoltageSlopeQ},
    {.pattern  = "CALibration:VOLTage:OFFSet",
     .callback = SCPI_CalibrationVoltageOffset},
    {.pattern  = "CALibration:VOLTage:OFFSet?",
     .callback = SCPI_CalibrationVoltageOffsetQ},
    {.pattern  = "CALibration:VOLTage:HIGH:SLOPe",
     .callback = SCPI_CalibrationVoltageSlope},
    {.pattern  = "CALibration:VOLTage:HIGH:SLOPe?",
     .callback = SCPI_CalibrationVoltageSlopeQ},
    {.pattern  = "CALibration:VOLTage:HIGH:OFFSet",
     .callback = SCPI_CalibrationVoltageOffset},
    {.pattern  = "CALibration:VOLTage:HIGH:OFFSet?",
     .callback = SCPI_CalibrationVoltageOffsetQ},
    {.pattern  = "CALibration:VOLTage:LOW:SLOPe",
     .callback = SCPI_CalibrationLowSlope},
    {.pattern  = "CALibration:VOLTage:LOW:SLOPe?",
     .callback = SCPI_CalibrationLowSlopeQ},
    {.pattern  = "CALibration:VOLTage:LOW:OFFSet",
     .callback = SCPI_CalibrationLowOffset},
    {.pattern  = "CALibration:VOLTage:LOW:OFFSet?",
     .callback = SCPI_CalibrationLowOffsetQ},
    {.pattern  = "CALibration:CURRent:SLOPe",
     .callback = SCPI_CalibrationCurrentSlope},
    {.pattern  = "CALibration:CURRent:SLOPe?",
     .callback = SCPI_CalibrationCurrentSlopeQ},
    {.pattern  = "CALibration:CURRent:OFFSet",
     .callback = SCPI_CalibrationCurrentOffset},
    {.pattern  = "CALibration:CURRent:OFFSet?",
     .callback = SCPI_CalibrationCurrentOffsetQ},
    {.pattern = "CALibration:STORe", .callback = SCPI_CalibrationStore},

    {.pattern = "CALibration:STORe?", .callback = SCPI_CalibrationStoreQ},
    SCPI_CMD_LIST_END
};

scpi_interface_t scpi_interface = {
    .error   = SCPI_Error,
    .write   = SCPI_Write,
    .control = SCPI_Control,
    .flush   = SCPI_Flush,
    .reset   = SCPI_Reset,
};

static size_t output_buffer_write(const char* data, size_t len)
{
    memcpy(buffer_in + buffer_in_len, data, len);
    buffer_in_len += len;
    buffer_in[buffer_in_len] = '\0';
    return len;
}

size_t SCPI_Write(scpi_t* context, const char* data, size_t len)
{
    (void)context;
    output_buffer_write(data, len);
    return SCPI_RES_OK;
}

scpi_result_t SCPI_Flush(scpi_t* context)
{
    (void)context;
    return SCPI_RES_OK;
}

int SCPI_Error(scpi_t* context, int_fast16_t err)
{
    (void)context;
    (void)err;
    return SCPI_RES_OK;
}

scpi_result_t SCPI_Control(
    scpi_t* context, scpi_ctrl_name_t ctrl, scpi_reg_val_t val
)
{
    (void)context;
    (void)ctrl;
    (void)val;
    return SCPI_RES_OK;
}

scpi_result_t SCPI_Reset(scpi_t* context)
{
    return output_reset(context);
}
