#include "scpi_def.h"
#include "regulator/regulator.h"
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
     .callback = SCPI_CoreCls,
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
     .callback = SCPI_CoreStbQ,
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
     .callback = SCPI_StatusQuestionableEventQ,
     },
    {
     .pattern  = "STATus:QUEStionable:CONDition?",
     .callback = SCPI_StatusQuestionableConditionQ,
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
     .callback = SCPI_StatusPreset,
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
    (void)context;
    return SCPI_RES_OK;
}
