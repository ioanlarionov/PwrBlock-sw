#pragma once
// Attended resistor profiles. Check the selected guard configuration
// throughout a run. Reprogramming a comparator always cancels the output.
#if defined(BENCH_30R_CC_MA) || defined(BENCH_30R_SCPI)
#if !defined(BENCH_80R) || defined(BENCH_80R_50MA) || defined(BENCH_30R) || defined(BENCH_25R)
#error "Conflicting resistor profiles"
#endif
// Keep the comparators unchanged during startup and hold.
#ifdef BENCH_30R_SCPI
#define BENCH_OVP_MV 9000
#define BENCH_OCP_MA 400
#ifdef BENCH_10R_SCPI
#ifdef BENCH_SCPI
#include "bsp/drivers/lm51772/lm51772_conf.h"
#include "config/protection_limits.h"
#define BENCH_MIN_SET_MA LM51772_CURRENT_MIN_MA
#define BENCH_MAX_SET_MA LM51772_CURRENT_MAX_MA
#define BENCH_MIN_SET_MV LM51772_HI_V_MIN_VOLTAGE_MV
#define BENCH_MAX_SET_MV PWRBLOCK_MAX_VOLTAGE_MV
#define BENCH_OVP_MAX_MV PWRBLOCK_OVP_MAX_MV
#define BENCH_OCP_MAX_MA PWRBLOCK_OCP_MAX_MA
#define BENCH_START_MA 700
#else
#define BENCH_OHMS 10
#define BENCH_MIN_SET_MA 400
#define BENCH_MIN_SET_MV 10000
#define BENCH_MAX_SET_MV 30500
#define BENCH_OVP_MAX_MV 31000
#define BENCH_MAX_SET_MA 3000
#define BENCH_OCP_MAX_MA 3300
#endif
#ifdef BENCH_SCPI
// The four settings are independent. Validate the combination only for ON.
// The host evaluates the load and accuracy from the recorded measurements.
static inline int bench_step_allowed(unsigned ma)
{
    return ma >= BENCH_MIN_SET_MA && ma <= BENCH_MAX_SET_MA;
}
static inline int bench_profile_allowed(unsigned mv, unsigned ma, unsigned ocp, unsigned ovp)
{
    return bench_step_allowed(ma) &&
           mv >= BENCH_MIN_SET_MV && mv <= BENCH_MAX_SET_MV && mv % LM51772_HI_V_VOLTAGE_STEP_MV == 0 &&
           ocp > ma && ocp <= BENCH_OCP_MAX_MA && ocp % 10U == 0 &&
           ovp > mv && ovp <= BENCH_OVP_MAX_MV && ovp % 10U == 0;
}
#else
static inline int bench_step_allowed(unsigned ma)
{
    return ma >= BENCH_MIN_SET_MA && ma <= BENCH_MAX_SET_MA && ma % 100U == 0;
}
static inline unsigned bench_command_mv(unsigned ma)
{
    return ma < 1000U ? 10000U : BENCH_OHMS * ma + 500U;
}
static inline int bench_profile_allowed(unsigned mv, unsigned ma, unsigned ocp, unsigned ovp)
{
    if (!bench_step_allowed(ma) || mv != bench_command_mv(ma)) return 0;
    if (ma < 1000U) return ocp == 1250U && ovp == 10500U;
    return ocp == ma + 300U && ovp == mv + 500U;
}
#endif
#define BENCH_FIXED_20 true
#else
#define BENCH_OVP_MAX_MV 10500
#define BENCH_MIN_SET_MA 150
#define BENCH_MAX_SET_MA 281
#define BENCH_MIN_SET_MV 9000
#define BENCH_MAX_SET_MV 10000
#define BENCH_OCP_MAX_MA 550
#define BENCH_SWITCH_MAX_MA 280
// Only the fixed 20 mOhm path may start with a higher shunt trip level.
static inline int bench_ocp_allowed(unsigned ma, unsigned limit)
{
    return limit == BENCH_OCP_MA ||
           (ma > BENCH_SWITCH_MAX_MA && ma <= BENCH_MAX_SET_MA &&
            limit > BENCH_OCP_MA && (limit <= 500U || limit == BENCH_OCP_MAX_MA) &&
            limit % 10U == 0);
}
// Only the fixed 20 mOhm run at 10 V / 281 mA may use the longer ramp profile.
static inline int bench_profile_allowed(unsigned mv, unsigned ma, unsigned ocp, unsigned ovp)
{
    if (ocp == BENCH_OCP_MAX_MA)
        return mv == 10000U && ma == 281U && ovp == BENCH_OVP_MAX_MV;
    return ovp == BENCH_OVP_MV && bench_ocp_allowed(ma, ocp);
}
#define BENCH_FIXED_20 (bench_run_ma > BENCH_SWITCH_MAX_MA)
#endif
#define BENCH_TRANSFER_MA bench_run_ma
#else
#if BENCH_30R_CC_MA == 150
#define BENCH_OVP_MV 5500
#define BENCH_TRANSFER_CODE 1733U
#elif BENCH_30R_CC_MA == 200
#define BENCH_OVP_MV 7000
#define BENCH_TRANSFER_CODE 2311U
#elif BENCH_30R_CC_MA == 250
#define BENCH_OVP_MV 8500
#define BENCH_TRANSFER_CODE 2888U
#elif BENCH_30R_CC_MA == 279
#define BENCH_OVP_MV 9000
#define BENCH_TRANSFER_CODE 3223U
#elif BENCH_30R_CC_MA == 280
#define BENCH_OVP_MV 9000
#define BENCH_TRANSFER_CODE 3235U
#else
#error "Unsupported current"
#endif
#if BENCH_30R_CC_MA == 279 || BENCH_30R_CC_MA == 280
#define BENCH_OCP_MA 400
#elif BENCH_30R_CC_MA >= 200
#define BENCH_OCP_MA 350
#else
#define BENCH_OCP_MA 300
#endif
#define BENCH_TRANSFER_MA BENCH_30R_CC_MA
#define BENCH_FIXED_20 false
#endif
#ifndef BENCH_SCPI
#ifdef BENCH_10R_SCPI
#define BENCH_START_MIN_MA 290
#define BENCH_START_MAX_MA 370
#else
#define BENCH_OHMS 30
#define BENCH_START_MIN_MA 90
#define BENCH_START_MAX_MA 138
#endif
#define BENCH_START_TOL_MV 450
#define BENCH_MIN_MA 30
#define BENCH_TARGET_MV (BENCH_TRANSFER_MA * BENCH_OHMS)
#ifdef BENCH_10R_SCPI
// Fixed-shunt characterization. Use the same inclusive window for each
// qualifying sample and for the four hold checks. OCP/OVP are independent.
#define BENCH_CC_MIN_MA (BENCH_TRANSFER_MA * 90 / 100)
#define BENCH_CC_MAX_MA (BENCH_TRANSFER_MA * 110 / 100)
#define BENCH_CC_MIN_MV (BENCH_TARGET_MV * 90 / 100)
#define BENCH_CC_MAX_MV (BENCH_TARGET_MV * 110 / 100)
#define BENCH_SETTLE_MAX_MA BENCH_CC_MAX_MA
#define BENCH_HOLD_MIN_MA BENCH_CC_MIN_MA
#define BENCH_HOLD_MAX_MA BENCH_CC_MAX_MA
#define BENCH_HOLD_MIN_MV BENCH_CC_MIN_MV
#define BENCH_HOLD_MAX_MV BENCH_CC_MAX_MV
#else
#define BENCH_SETTLE_MAX_MA (BENCH_TRANSFER_MA + 15)
#define BENCH_CC_MIN_MV (BENCH_TARGET_MV * 92 / 100)
#define BENCH_CC_MAX_MV (BENCH_TARGET_MV * 103 / 100)
#define BENCH_CC_MIN_MA (BENCH_TRANSFER_MA * 92 / 100)
#define BENCH_CC_MAX_MA (BENCH_TRANSFER_MA * 103 / 100)
#define BENCH_HOLD_MIN_MV (BENCH_TARGET_MV * 90 / 100)
#define BENCH_HOLD_MAX_MV (BENCH_TARGET_MV * 105 / 100)
#define BENCH_HOLD_MIN_MA (BENCH_TRANSFER_MA * 90 / 100)
#define BENCH_HOLD_MAX_MA (BENCH_TRANSFER_MA * 105 / 100)
#endif
#endif // legacy load windows
#else
#if defined(BENCH_80R_50MA)
#if !defined(BENCH_80R) || defined(BENCH_30R) || defined(BENCH_25R)
#error "Invalid 50 mA resistor profile"
#endif
#define BENCH_OVP_MV 5500
#elif defined(BENCH_30R)
#define BENCH_OVP_MV 9500
#else
#define BENCH_OVP_MV 8500
#endif
#ifdef BENCH_30R
#define BENCH_OCP_MA 450
#define BENCH_OHMS 30
#define BENCH_FIXED_20 true
#define BENCH_START_MIN_MA 90
#define BENCH_START_MAX_MA 138
#define BENCH_START_TOL_MV 450
#define BENCH_MIN_MA 80
#define BENCH_SETTLE_MAX_MA 335
#define BENCH_CC_MIN_MV 8250
#define BENCH_CC_MAX_MV 9350
#define BENCH_CC_MIN_MA 276
#define BENCH_CC_MAX_MA 309
#define BENCH_HOLD_MIN_MV 8000
#define BENCH_HOLD_MAX_MV 9400
#define BENCH_HOLD_MIN_MA 270
#define BENCH_HOLD_MAX_MA 315
#elif defined(BENCH_25R)
#define BENCH_OCP_MA 450
#define BENCH_OHMS 25
#define BENCH_FIXED_20 true
#define BENCH_START_MIN_MA 108
#define BENCH_START_MAX_MA 162
#define BENCH_START_TOL_MV 450
#define BENCH_MIN_MA 90
#define BENCH_SETTLE_MAX_MA 335
#define BENCH_CC_MIN_MV 6900
#define BENCH_CC_MAX_MV 7900
#define BENCH_CC_MIN_MA 276
#define BENCH_CC_MAX_MA 309
#define BENCH_HOLD_MIN_MV 6700
#define BENCH_HOLD_MAX_MV 8100
#define BENCH_HOLD_MIN_MA 270
#define BENCH_HOLD_MAX_MA 315
#else
#define BENCH_OCP_MA 300
#define BENCH_OHMS 80
#define BENCH_FIXED_20 false
#define BENCH_START_MIN_MA 32
#define BENCH_START_MAX_MA 60
#define BENCH_START_TOL_MV 900
#define BENCH_MIN_MA 30
#ifdef BENCH_80R_50MA
// One cold start at 3.3 V, then a single command for 10 V.
// The independent INA229 voltage trip remains at 5.5 V throughout.
#define BENCH_TRANSFER_MA 50
#define BENCH_TRANSFER_CODE 578U
#define BENCH_SETTLE_MAX_MA 65
#define BENCH_CC_MIN_MV 3750
#define BENCH_CC_MAX_MV 4100
#define BENCH_CC_MIN_MA 46
#define BENCH_CC_MAX_MA 52
#define BENCH_HOLD_MIN_MV 3700
#define BENCH_HOLD_MAX_MV 4350
#define BENCH_HOLD_MIN_MA 45
#define BENCH_HOLD_MAX_MA 53
#else
#define BENCH_TRANSFER_MA 100
#define BENCH_TRANSFER_CODE 1155U
#define BENCH_SETTLE_MAX_MA 125
#define BENCH_CC_MIN_MV 7500
#define BENCH_CC_MAX_MV 8100
#define BENCH_CC_MIN_MA 92
#define BENCH_CC_MAX_MA 103
#define BENCH_HOLD_MIN_MV 7400
#define BENCH_HOLD_MAX_MV 8350
#define BENCH_HOLD_MIN_MA 90
#define BENCH_HOLD_MAX_MA 105
#endif
#endif
#endif  // BENCH_30R_CC_MA

#ifndef BENCH_SCPI
static inline unsigned bench_expected_ovp_mv(unsigned ocp_ma)
{
#ifdef BENCH_10R_SCPI
    if (ocp_ma == 1250U) return 10500U;
    if (ocp_ma >= 1300U && ocp_ma <= BENCH_OCP_MAX_MA && bench_step_allowed(ocp_ma - 300U))
        return bench_command_mv(ocp_ma - 300U) + 500U;
#elif defined(BENCH_30R_SCPI)
    if (ocp_ma == BENCH_OCP_MAX_MA) return BENCH_OVP_MAX_MV;
#else
    (void)ocp_ma;
#endif
    return BENCH_OVP_MV;
}
static inline int bench_software_stop_mv(unsigned ocp_ma)
{
#ifdef BENCH_10R_SCPI
    return (int)bench_expected_ovp_mv(ocp_ma) - 200;
#elif defined(BENCH_30R_SCPI)
    if (ocp_ma == BENCH_OCP_MAX_MA) return 10300;
#else
    (void)ocp_ma;
#endif
    return BENCH_OVP_MV - 100;
}
#endif // legacy bench profiles
