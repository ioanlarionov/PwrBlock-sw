#pragma once
#include "control.h"
scpi_result_t SCPI_VoltageProtectionLevel(scpi_t* c);
scpi_result_t SCPI_VoltageProtectionLevelQ(scpi_t* c);
scpi_result_t SCPI_PowerProtectionLevel(scpi_t* c);
scpi_result_t SCPI_PowerProtectionLevelQ(scpi_t* c);
scpi_result_t SCPI_ProtectionReasonQ(scpi_t* c);
scpi_result_t SCPI_ProtectionTrippedQ(scpi_t* c);
scpi_result_t SCPI_ProtectionClear(scpi_t* c);
scpi_result_t SCPI_ProtectionEffectiveQ(scpi_t* c);
scpi_result_t SCPI_TemperatureProtectionLevelQ(scpi_t* c);
