#include "protection_control.h"
#include "monitor/monitor_task.h"
#include <math.h>
#include <string.h>

static scpi_result_t error(scpi_t* c, int16_t code)
{
    SCPI_ErrorPush(c, code);
    return SCPI_RES_ERR;
}

static scpi_result_t level_set(scpi_t* c, ProtectionKind kind, scpi_unit_t unit)
{
    scpi_number_t p;
    if (!SCPI_ParamNumber(c, scpi_special_numbers_def, &p, TRUE))
        return SCPI_RES_ERR;
    if (p.unit != unit && p.unit != SCPI_UNIT_NONE)
        return error(c, SCPI_ERROR_INVALID_SUFFIX);
    if (p.special || !isfinite(p.content.value))
        return error(c, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    double m = p.content.value * 1000.0;
    if (m < protection_min(kind) - 0.00001 ||
        m > protection_max(kind) + 0.00001 ||
        fabs(m / 10.0 - round(m / 10.0)) > 0.00001)
        return error(c, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    if (!monitor_protection_set(kind, (uint32_t)llround(m)))
        return error(c, SCPI_ERROR_EXECUTION_ERROR);
    return SCPI_RES_OK;
}

static scpi_result_t level_get(scpi_t* c, ProtectionKind kind)
{
    scpi_number_t p;
    double        value;
    if (!SCPI_ParamNumber(c, scpi_special_numbers_def, &p, FALSE)) {
        value = kind == PROT_POWER ? monitor_protection_effective(kind) :
                                     monitor_protection_get(kind) / 1000.0;
    }
    else if (p.special && p.content.tag == SCPI_NUM_MIN)
        value = protection_min(kind) / 1000.0;
    else if (p.special && p.content.tag == SCPI_NUM_MAX)
        value = protection_max(kind) / 1000.0;
    else
        return error(c, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    SCPI_ResultDouble(c, value);
    return SCPI_RES_OK;
}

scpi_result_t SCPI_CurrentProtectionState(scpi_t* c)
{
    bool state;
    if (!SCPI_ParamBool(c, &state, TRUE)) return SCPI_RES_ERR;
    if (!state) return error(c, SCPI_ERROR_EXECUTION_ERROR); /* always active */
    return SCPI_RES_OK;
}

scpi_result_t SCPI_CurrentProtectionStateQ(scpi_t* c)
{
    SCPI_ResultBool(c, true);
    return SCPI_RES_OK;
}

scpi_result_t SCPI_CurrentProtectionLevel(scpi_t* c)
{
    return level_set(c, PROT_CURRENT, SCPI_UNIT_AMPER);
}

scpi_result_t SCPI_CurrentProtectionLevelQ(scpi_t* c)
{
    return level_get(c, PROT_CURRENT);
}

scpi_result_t SCPI_VoltageProtectionLevel(scpi_t* c)
{
    return level_set(c, PROT_VOLTAGE, SCPI_UNIT_VOLT);
}

scpi_result_t SCPI_VoltageProtectionLevelQ(scpi_t* c)
{
    return level_get(c, PROT_VOLTAGE);
}

scpi_result_t SCPI_PowerProtectionLevel(scpi_t* c)
{
    return level_set(c, PROT_POWER, SCPI_UNIT_WATT);
}

scpi_result_t SCPI_PowerProtectionLevelQ(scpi_t* c)
{
    return level_get(c, PROT_POWER);
}

scpi_result_t SCPI_TemperatureProtectionLevelQ(scpi_t* c)
{
    SCPI_ResultDouble(c, 80);
    return SCPI_RES_OK;
}

scpi_result_t SCPI_ProtectionClear(scpi_t* c)
{
    return monitor_protection_clear() ? SCPI_RES_OK :
                                        error(c, SCPI_ERROR_EXECUTION_ERROR);
}

scpi_result_t SCPI_CurrentProtectionClear(scpi_t* c)
{
    return SCPI_ProtectionClear(c);
}

scpi_result_t SCPI_ProtectionTrippedQ(scpi_t* c)
{
    SCPI_ResultUInt32(c, monitor_protection_faults());
    return SCPI_RES_OK;
}

scpi_result_t SCPI_ProtectionReasonQ(scpi_t* c)
{
    const char* names[]  = {"OVP", "OCP", "OPP", "OTP", "MONITOR"};
    uint32_t    faults   = monitor_protection_faults();
    char        text[32] = "";
    for (unsigned i = 0; i < 5; i++)
        if (faults & (1U << i)) {
            if (text[0]) strcat(text, "|");
            strcat(text, names[i]);
        }
    if (!faults) strcpy(text, "NONE");
    SCPI_ResultCharacters(c, text, strlen(text));
    return SCPI_RES_OK;
}

scpi_result_t SCPI_ProtectionEffectiveQ(scpi_t* c)
{
    for (unsigned i = 0; i < 4; i++)
        SCPI_ResultDouble(c, monitor_protection_effective((ProtectionKind)i));
    return SCPI_RES_OK;
}
