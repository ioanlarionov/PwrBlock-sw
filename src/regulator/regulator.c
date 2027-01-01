/*
 * Copyright 2026 Everypin
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "regulator.h"
#ifdef Q10_COMMISSIONING
#include "monitor/monitor_task.h"
static osStatus_t cold_start(uint32_t generation);
static bool stop_stage(void);
static void invalidate_stage(void);
static StartTrace start_trace;
static uint16_t status_en_low, status_en_high;
static bool uv_ack_used, uv_blocked, gate_requested;
static uint32_t boot_contracts, boot_losses;
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
static bool bench_pins(bool gate, bool twenty);
static uint32_t bench_dac(void);
// The regulator worker checks the calibrated start code before cold start.
static uint32_t bench_start_code;
#ifdef Q10_CONTINUOUS
#define BENCH_FIXED_20 true
static uint32_t bench_run_ovp_mv, bench_run_ocp_ma;
// Only the regulator worker can drive Q10 or enable conversion. Command
// generations cancel stale requests, not time spent physically stopped.
static struct {
    uint32_t tick;
    bool valid;
} discharge;
static void observe_discharge(bool stopped);
static bool matches(uint8_t reg, uint8_t mask, uint8_t expected);
#else
#include "config/bench_limits.h"

#ifdef BENCH_30R_SCPI
// Only the regulator worker writes this snapshot. Each monitored read
// checks both signed INA229 limits and the selected current against it.
static int32_t bench_run_ocp_ma;
#else
#define bench_run_ocp_ma BENCH_OCP_MA
#endif
#ifdef BENCH_SCPI
// The worker snapshots each comparator separately. A protection write
// cancels the existing output generation, including pending starts.
static uint32_t bench_run_ovp_mv;
static uint32_t run_wait_ms, run_hold_ms;
// At most one sample per two RTOS ticks plus the initial CV sample.
// Never wrap over the start of the pulse. Read at OFF via SCPI or SWD.
enum { CC_CAPACITY = 1600 };
_Static_assert(sizeof(BenchSample) == 12, "Unexpected CC record size");
static volatile BenchSample diagnostic_cc_samples[CC_CAPACITY];
static volatile uint32_t diagnostic_cc_count;

uint32_t regulator_bench_count(void) { return diagnostic_cc_count; }

bool regulator_bench_sample(uint32_t index, BenchSample *out)
{
    if (index >= diagnostic_cc_count || !out) return false;
    *out = diagnostic_cc_samples[index];
    return true;
}

// Comparator values and their software mirrors come from the same SCPI snapshot.
static bool bench_in_limits(int32_t mv, int32_t ma)
{
    return mv >= 0 && (uint32_t)mv < bench_run_ovp_mv &&
           ma > -bench_run_ocp_ma && ma < bench_run_ocp_ma;
}
#else
#define bench_run_ovp_mv bench_expected_ovp_mv(bench_run_ocp_ma)
#define BENCH_STOP_MV bench_software_stop_mv(bench_run_ocp_ma)
#endif
#endif
static bool bench_clock(uint32_t *value);
static uint32_t bench_rise_us;
static int32_t bench_rise_mv;
#endif
static osStatus_t acknowledge_boot_uv(void);
#endif

#include <math.h>
#include "sys_status/sys_status.h"

#include "middleware/i2c_mgr/i2c_mgr.h"

#include "bsp/drivers/dac/dac.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "bsp/drivers/lm51772/lm51772_conf.h"

#include "storage/calib_const.h"

#ifdef BENCH_10R_SCPI
// Arm immediately before enabling conversion, not during the OFF discharge.
// The 1 kHz tick can drop Q10 even if the worker is waiting on a bus.
static volatile uint32_t bench_ticks_left;
void regulator_bench_tick(void)
{
    if (bench_ticks_left && --bench_ticks_left == 0U)
        lm51772_output_cancel();
}
#endif
#define REGULATOR_RXTX_TIMEOUT_MS (50)
// LM51772 rev.D table 8-20: 4.75 V + code * 0.125 V = 20.5 V.
#define REGULATOR_INPUT_IVP_CODE (126U)

extern I2CBusHandle i2c_bus1;

typedef struct
{
    uint32_t    v_target_mv;
    uint32_t    i_target_ma;
    uint32_t    v_calib_mv;
    uint32_t    i_calib_ma;
    bool        is_hiv_mode;
    bool        is_drv1_en;
    bool        is_ext_curr_lim_en;
    float_t     sns_shunt_r;
    osMutexId_t mutex;

    CalibConst_t calib_const;
    bool         calib_const_is_write_prot;

    RegulatorDrvOutMode mode;
    uint8_t             status_byte;
    RegulatorCallbacks  callbacks;

    bool is_init;
    bool voltage_config_valid;
} LM51772;

static LM51772 lm_drv;
extern volatile uint32_t diagnostic_pd_contracts, diagnostic_pd_losses;

// Private prototypes
static osStatus_t read(uint8_t reg, uint8_t* val);
static osStatus_t write(uint8_t reg, uint8_t* val);
static osStatus_t modify(uint8_t reg, uint8_t mask, uint8_t val);
static uint32_t   constrain(uint32_t val, uint32_t val_min, uint32_t val_max);
static uint32_t   constrain_f(float val, uint32_t val_min, uint32_t val_max);

static osStatus_t input_voltage_protection_setup(void)
{
    uint8_t threshold = REGULATOR_INPUT_IVP_CODE;
    uint8_t check;
    // PD sources are not sinks. Bound input rise when fPWM returns output
    // capacitor energy to VIN during a downward voltage transition.
    // Select IVP, not IVR (which deliberately regulates by reverse current).
    if (write(LM51772_REG_IVP_VOLTAGE, &threshold) != osOK ||
        read(LM51772_REG_IVP_VOLTAGE, &check) != osOK || check != threshold)
        return osError;
    const uint8_t mask = LM51772_MFR_SPECIFIC_D3_EN_IVP_Msk |
                         LM51772_MFR_SPECIFIC_D3_SEL_IVR_Msk;
    if (modify(LM51772_REG_MFR_SPECIFIC_D3, mask,
               LM51772_MFR_SPECIFIC_D3_EN_IVP_Msk) != osOK ||
        read(LM51772_REG_MFR_SPECIFIC_D3, &check) != osOK ||
        (check & mask) != LM51772_MFR_SPECIFIC_D3_EN_IVP_Msk)
        return osError;
    return osOK;
}

osStatus_t regulator_drv_init(RegulatorCallbacks* callbacks)
{
    // Init mutex for structures
    lm_drv.mutex = osMutexNew(NULL);
    // Register callback functios
    lm_drv.callbacks.on_mode_change = callbacks->on_mode_change;
    return regulator_drv_reset();
}

osStatus_t regulator_drv_reset(void)
{
    // Detach/reset must disconnect the terminals even if EEPROM/I2C stalls.
    lm51772_output_set(false);
    lm51772_off();
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) {
        return osError;
    }

#ifdef Q10_COMMISSIONING
    start_trace = (StartTrace){.terminal_mv = INT32_MIN, .lm_status = 256};
#ifdef Q10_CONTINUOUS
    discharge.valid = false;
#endif
#endif
    lm_drv.i_target_ma        = LM51772_DEFAULT_I_OUT;
    lm_drv.v_target_mv        = LM51772_DEFAULT_V_OUT;
    lm_drv.is_hiv_mode        = true;
    lm_drv.is_drv1_en         = false;
    lm_drv.is_ext_curr_lim_en = false;
    lm_drv.mode               = REGULATOR_DRV_OUT_MODE_OFF;
    lm_drv.sns_shunt_r        = LM51772_EXT_ILIM_FIXED_SHUNT_R;
    lm_drv.status_byte        = 0;

    // Init storage of calibration consts
    // (calib_const_init falls back to neutral coeffs on failure)
    lm_drv.calib_const_is_write_prot = true;
    osStatus_t calib_status          = calib_const_init(&lm_drv.calib_const);

    lm_drv.is_init = false;
    lm_drv.voltage_config_valid = false;

    osMutexRelease(lm_drv.mutex);
    return calib_status;
}

osStatus_t regulator_drv_setup(uint32_t voltage_mv, uint32_t current_ma)
{
    osStatus_t status = osError;
#ifdef Q10_CONTINUOUS
    discharge.valid = false;
#endif

    do {
        lm51772_output_set(false);
        lm51772_off();
        lm_drv.is_init = false;
        lm_drv.voltage_config_valid = false;
        // Select the 20 mOhm path with Q10 open and LM_EN low.
        lm51772_shunt_fixed_20mohm_init();

        if (input_voltage_protection_setup() != osOK) break;

#ifdef Q10_COMMISSIONING
        // EN/UVLO is still held low here. Save the evidence; 0x03 would
        // acknowledge every latched fault, including any unrelated ones.
        uint8_t boot;
        status_en_low = status_en_high = 256;
        uv_ack_used = gate_requested = false;
        uv_blocked = false;
        boot_contracts = diagnostic_pd_contracts;
        boot_losses = diagnostic_pd_losses;
        if (read(LM51772_REG_STATUS_BYTE, &boot) != osOK) break;
        status_en_low = boot;
        uv_blocked = (boot & ~LM51772_STATUS_BYTE_OFF_Msk) != 0;
#else
        if (regulator_drv_clear_faults() != osOK) break;
#endif

        // Disable output
        if (regulator_drv_output_set(false) != osOK) {
            status = osError;
            break;
        }

        // Set ILIM mode (internal via I2C or external via DAC)
        if (regulator_drv_ext_cur_lim_set(true) != osOK) {
            status = osError;
            break;
        }

        // Disable PCM window
        if (regulator_drv_pcm_set(LM51772_PCM_WIN_LO_0) != osOK) {
            status = osError;
            break;
        }

        // Set target output voltage
        if (regulator_drv_vout_set(voltage_mv) != osOK) {
            status = osError;
            break;
        }

        // Set target current limit
        if (regulator_drv_ilim_set(current_ma) != osOK) {
            status = osError;
            break;
        }

        // Set SRAMP to minimal
        if (regulator_drv_sramp_set(LM51772_MFR_D2_DVS_SLEW_RAMP_05mv_us) !=
            osOK) {
            status = osError;
            break;
        }

        // The fixed-path CDC gain would multiply the correction on 220 mOhm.
#ifdef BENCH_80R
        if (regulator_drv_cdc_en_set(false) != osOK) {
#else
        if (regulator_drv_cdc_en_set(true) != osOK) {
#endif
            status = osError;
            break;
        }

        if (regulator_drv_cdc_gain_set(LM51772_MFR_D8_CDC_GAIN_2000mv) != osOK) {
            status = osError;
            break;
        }

#ifdef Q10_COMMISSIONING
        // Discharge with conversion disabled, 25 mA setting. Do not select
        // discharge-until-threshold (nominal threshold is still 500 mV).
        uint8_t d2;
        if (modify(LM51772_REG_MFR_SPECIFIC_D2, 0x0f,
                   LM51772_MFR_SPECIFIC_D2_DISCHARGE_CONFIG0) != osOK ||
            read(LM51772_REG_MFR_SPECIFIC_D2, &d2) != osOK ||
            (d2 & 0x3f) != 0x32 || !stop_stage()) break;
#else
        if (regulator_drv_conv_en_set(true) != osOK) break;
#endif

        status = osOK;
    } while (0);

    // Internal flag of init ready
    if (status == osOK) {
        lm51772_on();
#ifdef Q10_COMMISSIONING
        uint8_t boot;
        if (read(LM51772_REG_STATUS_BYTE, &boot) != osOK) status = osError;
        else {
            status_en_high = lm_drv.status_byte = boot;
            if (boot & ~LM51772_STATUS_BYTE_OFF_Msk) uv_blocked = true;
        }
#endif
        lm_drv.is_init = status == osOK;
    }
    if (status != osOK) {
        lm51772_output_set(false);
        lm51772_off();
        lm_drv.is_drv1_en = false;
        lm_drv.is_init = false;
        lm_drv.voltage_config_valid = false;
    }

    return status;
}

osStatus_t regulator_drv_pcm_set(uint8_t val)
{
    uint8_t    buf    = val;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D9_PCM_WINDOW_LOW_Msk;
    osStatus_t status = osError;

    if (modify(LM51772_REG_MFR_SPECIFIC_D9, mask, buf) == osOK) {
        status = osOK;
    }

    return status;
}

osStatus_t regulator_drv_sramp_set(uint8_t val)
{
    uint8_t    buf    = val;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D2_DVS_SLEW_RAMP_Msk;
    osStatus_t status = osError;

    if (modify(LM51772_REG_MFR_SPECIFIC_D2, mask, buf) == osOK) {
        status = osOK;
    }

    return status;
}

osStatus_t regulator_drv_cdc_en_set(bool is_enabled)
{
    uint8_t    buf;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D8_EN_CDC_Msk;
    osStatus_t status = osError;


    if (is_enabled == true) {
        buf = LM51772_MFR_SPECIFIC_D8_EN_CDC;
    }
    else {
        buf = (uint8_t)~LM51772_MFR_SPECIFIC_D8_EN_CDC;
    }

    if (modify(LM51772_REG_MFR_SPECIFIC_D8, mask, buf) == osOK) {
        status = osOK;
    }

    return status;
}

osStatus_t regulator_drv_cdc_gain_set(uint8_t val)
{
    uint8_t    buf    = val;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D8_CDC_GAIN_Msk;
    osStatus_t status = osError;

    if (modify(LM51772_REG_MFR_SPECIFIC_D8, mask, buf) == osOK) {
        status = osOK;
    }

    return status;
}

osStatus_t regulator_drv_clear_faults(void)
{
#ifdef Q10_COMMISSIONING
    return acknowledge_boot_uv();
#else
    uint8_t buf;
    return read(LM51772_REG_CLEAR_FAULTS, &buf);
#endif
}

osStatus_t regulator_drv_conv_en_set(bool is_enabled)
{
    // Power-stage enables are independent on 1126002. Keep CONV_EN2
    // deasserted even while running, and use only D0[0] for the rising edge.
    // 0x81[1] is FORCE_DISCH (TI Rev.D table 8-9), never an enable.
    const uint8_t ctrl = LM51772_REG_USB_PD_CONTROL_0;
    const uint8_t mask = LM51772_USB_PD_CONTROL_0_CONV_EN2_Msk |
                         LM51772_USB_PD_CONTROL_0_FORCE_DISCH_Msk;
    const uint8_t d0 = LM51772_REG_MFR_SPECIFIC_D0;
    const uint8_t en = LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk;
    uint8_t value;
    if (is_enabled) {
#ifdef Q10_CONTINUOUS
        discharge.valid = false;
#endif
        if (read(ctrl, &value) != osOK || (value & mask)) return osError;
        return modify(d0, en, en);
    }
    // Try both writes even if the first transaction was ambiguous.
    bool ok = modify(d0, en, 0) == osOK;
    if (read(ctrl, &value) != osOK) {
        ok = false;
    } else {
        // Never reassert a forced discharge. Treat an unexpected bit as a fault.
        if (value & LM51772_USB_PD_CONTROL_0_FORCE_DISCH_Msk) ok = false;
        value &= (uint8_t)~mask;
        if (write(ctrl, &value) != osOK) ok = false;
    }
    if (read(ctrl, &value) != osOK || (value & mask)) ok = false;
    if (read(d0, &value) != osOK || (value & en)) ok = false;
    return ok ? osOK : osError;
}

osStatus_t regulator_drv_output_set(bool is_enabled)
{
    return regulator_drv_output_set_generation(is_enabled,lm51772_output_generation());
}

osStatus_t regulator_drv_output_set_generation(bool is_enabled, uint32_t generation)
{
    // Rev.1 uses PB14 and U17, not the unconnected LM51772 DRV1 pin.
    // OFF must not wait for an I2C transaction or driver mutex.
    if (!is_enabled) {
        lm51772_output_set(false);
    }
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) {
        return osError;
    }
#ifdef Q10_COMMISSIONING
    if (is_enabled) {
        osMutexRelease(lm_drv.mutex);
#ifdef BENCH_80R
        (void)generation;
        return osErrorResource;
#else
        return cold_start(generation);
#endif
    }
#ifdef Q10_CONTINUOUS
    // A repeated OFF must not mask an unexpected enable with its stop writes.
    if (discharge.valid)
        observe_discharge(matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk));
#endif
    if (lm_drv.is_init && !stop_stage()) {
        invalidate_stage();
        start_trace.phase = START_IO;
        osMutexRelease(lm_drv.mutex);
        return osError;
    }
#ifdef Q10_CONTINUOUS
    observe_discharge(lm_drv.is_init &&
                      matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk));
#endif
    start_trace.phase = START_IDLE;
#else
    if (is_enabled && !lm_drv.is_init) {
        osMutexRelease(lm_drv.mutex);
        return osErrorResource;
    }
#endif
    lm_drv.is_drv1_en = is_enabled;
    const bool notify_off = !is_enabled && lm_drv.mode != REGULATOR_DRV_OUT_MODE_OFF;
    if (!is_enabled) lm_drv.mode = REGULATOR_DRV_OUT_MODE_OFF;
#ifndef Q10_COMMISSIONING
    if (is_enabled) {
        lm51772_output_set_guarded(true,generation);
        lm_drv.is_drv1_en = lm51772_output_get();
        if (!lm_drv.is_drv1_en) {
            osMutexRelease(lm_drv.mutex);
            return osErrorResource;
        }
    }
#endif
    osMutexRelease(lm_drv.mutex);
    if (notify_off && lm_drv.callbacks.on_mode_change) {
        lm_drv.callbacks.on_mode_change();
    }
    return osOK;
}

bool regulator_drv_output_get(void)
{
    bool val = false;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm51772_output_get();
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

#define DIVIDER_THRESHOLD_MV 4000U
#define DIVIDER_PARK_MV      3300U
#define DIVIDER_PAUSE_MS     5U

typedef struct {
    uint32_t contracts, losses, generation;
    bool restore;
} DividerTransition;

static volatile bool changing_divider;
static volatile uint32_t completed_changes, last_stop_ms, last_select_ms;

uint32_t regulator_drv_divider(void)
{
    if (changing_divider || !lm_drv.is_init || !lm_drv.voltage_config_valid) return 0;
    return lm_drv.is_hiv_mode ? 20 : 10;
}

void regulator_drv_timing(uint32_t *count, uint32_t *stop, uint32_t *select)
{
    *count = completed_changes;
    *stop = last_stop_ms;
    *select = last_select_ms;
}

// Only the regulator task populates this trace. Publish the entire attempt
// under the normal driver mutex. No extra bus traffic in the switching path.
static DividerTrace trace_work, trace_last;

DividerTrace regulator_drv_trace(void)
{
    DividerTrace snapshot = {0};
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        snapshot = trace_last;
        osMutexRelease(lm_drv.mutex);
    }
    return snapshot;
}

static bool failed_at(uint8_t fault, uint8_t reg, uint8_t mask, uint8_t expected, uint8_t actual)
{
    if (changing_divider) {
        trace_work.fault = fault;
        trace_work.reg = reg;
        trace_work.mask = mask;
        trace_work.expected = expected;
        trace_work.actual = actual;
    }
    return false;
}

static bool stage_read(uint8_t reg, uint8_t *value, uint8_t mask, uint8_t expected)
{
    if (read(reg, value) != osOK) return failed_at(1, reg, mask, expected, 0);
    if (changing_divider && reg == LM51772_REG_STATUS_BYTE) trace_work.status_final = *value;
    if ((*value & mask) != expected) return failed_at(3, reg, mask, expected, *value);
    return true;
}

static bool stage_write(uint8_t reg, uint8_t value)
{
    return write(reg, &value) == osOK || failed_at(2, reg, 0xff, value, 0);
}

static bool isolated(const DividerTransition *t)
{
    bool ok = !lm51772_output_get() && !lm51772_alert_active() &&
           sys_status_get(SYS_STATUS_SRC_PWR_IN) == SYS_STATUS_OK &&
           sys_status_get(SYS_STATUS_SRC_MONITOR) == SYS_STATUS_OK &&
           t->contracts && t->contracts == diagnostic_pd_contracts &&
           t->losses == diagnostic_pd_losses;
    return ok || failed_at(4, 0, 0, 0, 0);
}

// Only the regulator task writes LM settings. Leave the mutex available for
// telemetry throughout each pause. OFF invalidates the saved ON generation.
static bool wait_isolated(const DividerTransition *t, uint32_t ms, uint32_t *elapsed)
{
    const uint32_t start = osKernelGetTickCount();
    const uint32_t freq = osKernelGetTickFreq();
    const uint32_t step = (freq * DIVIDER_PAUSE_MS + 999U) / 1000U;
    do {
        if (!isolated(t)) return false;
        if (osDelay(step) != osOK) return failed_at(5, 0, 0, 0, 0);
    } while (osKernelGetTickCount() - start < (freq * ms + 999U) / 1000U);
    if (elapsed) *elapsed = (osKernelGetTickCount() - start) * 1000U / freq;
    return isolated(t);
}

static bool matches(uint8_t reg, uint8_t mask, uint8_t expected)
{
    uint8_t value;
    return stage_read(reg, &value, mask, expected);
}

static bool code_matches(uint16_t code)
{
    return matches(LM51772_REG_VOUT_TARGET1_MSB, 0x0f, code >> 8) &&
           matches(LM51772_REG_VOUT_TARGET1_LSB, 0xff, code & 0xff);
}

static bool write_code(uint16_t code)
{
    uint8_t msb = code >> 8, lsb = code & 0xff;
    return stage_write(LM51772_REG_VOUT_TARGET1_MSB, msb) &&
           stage_write(LM51772_REG_VOUT_TARGET1_LSB, lsb) && code_matches(code);
}

#ifdef Q10_COMMISSIONING
// 1126002, rev.1: VBUS is on VOUT (after Q10). There is no ADC at TP51.
// 1.30 mF * 32 V / 17.5 mA = 2.38 s. This wait is a discharge budget,
// NOT a measurement of TP51. Verify TP51 externally before an attended run.
#define START_DISCHARGE_MS 2600U
#define START_SAMPLE_MS     110U  // two complete INA windows including tolerance
#define START_ZERO_MV        50
#define START_TRACK_MV      200
#define START_STEP_MV       100U
#define START_STEP_MS         5U
// DIV20 calibration validation bounds the corrected 32 V endpoint at 32.5 V.
// This is an internal drive limit, independent of the terminal OVP setting.
#define DIV20_MAX_CALIBRATED_MV 32500U



StartTrace regulator_start_trace(void)
{
    StartTrace snapshot = {.phase = START_IO};
    if (lm_drv.mutex && osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        snapshot = start_trace;
        osMutexRelease(lm_drv.mutex);
    }
    return snapshot;
}

static void publish_start(StartTrace *trace, StartPhase phase)
{
    trace->phase = phase;
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        start_trace = *trace;
        osMutexRelease(lm_drv.mutex);
    }
}

static bool stop_stage(void)
{
    // Do not change LM_EN or acknowledge a status bit on a normal stop.
    return regulator_drv_conv_en_set(false) == osOK;
}

static void invalidate_stage(void)
{
#ifdef Q10_CONTINUOUS
    discharge.valid = false;
#endif
    lm51772_output_cancel();
    lm51772_off();
    lm_drv.is_init = false;
    lm_drv.voltage_config_valid = false;
    lm_drv.is_drv1_en = false;
}

#ifdef Q10_CONTINUOUS
static void bench_set_code(uint32_t code);
#endif

static bool start_allowed(const DividerTransition *t, bool gate)
{
    return t->generation == lm51772_output_generation() &&
           lm51772_output_get() == gate && !lm51772_alert_active() &&
           lm51772_shunt_20mohm_selected() &&
           t->contracts && t->contracts == diagnostic_pd_contracts &&
           t->losses == diagnostic_pd_losses &&
           sys_status_get(SYS_STATUS_SRC_PWR_IN) == SYS_STATUS_OK &&
           sys_status_get(SYS_STATUS_SRC_MONITOR) == SYS_STATUS_OK;
}

static bool start_wait(const DividerTransition *t, bool gate, uint32_t ms)
{
    if (!ms) return start_allowed(t, gate);
    const uint32_t freq = osKernelGetTickFreq();
    const uint32_t begin = osKernelGetTickCount();
    const uint32_t period = (freq * ms + 999U) / 1000U;
    const uint32_t slice = (freq * 5U + 999U) / 1000U;
    if (!freq) return false;
    do {
        if (!start_allowed(t, gate) || osDelay(slice) != osOK) return false;
    } while (osKernelGetTickCount() - begin < period);
    return start_allowed(t, gate);
}

static bool start_status(StartTrace *trace, bool running)
{
    uint8_t status;
    if (read(LM51772_REG_STATUS_BYTE, &status) != osOK) return false;
    trace->lm_status = status;
    return status == (running ? 0U : LM51772_STATUS_BYTE_OFF_Msk);
}

static bool start_configuration(uint8_t running, uint8_t d8)
{
    // D2[5:4] = minimum DVS slew, [3:2] = 25 mA discharge,
    // [1] = discharge with CONV_EN, [0] = no threshold cutoff.
    return matches(LM51772_REG_MFR_SPECIFIC_D0, 1, running) &&
           matches(LM51772_REG_MFR_SPECIFIC_D8, 0xf0, d8) &&
           matches(LM51772_REG_MFR_SPECIFIC_D2, 0x3f, 0x32) &&
           matches(LM51772_REG_MFR_SPECIFIC_D3, 0xc0, 0x80) &&
           matches(LM51772_REG_IVP_VOLTAGE, 0xff, REGULATOR_INPUT_IVP_CODE) &&
           matches(LM51772_REG_MFR_SPECIFIC_D9, 0x20, 0x20) &&
           matches(LM51772_REG_USB_PD_CONTROL_0,
                   LM51772_USB_PD_CONTROL_0_FORCE_DISCH_Msk |
                   LM51772_USB_PD_CONTROL_0_CONV_EN2_Msk, 0);
}

#ifdef Q10_CONTINUOUS
// Called with the driver mutex on OFF and each idle poll, including after
// an asynchronous trip. Do not require a cleared monitor here: the clock
// proves only time in discharge mode. It never rearms or authorizes ON.
static bool discharge_pins_ok(void)
{
    return lm_drv.is_init && !uv_blocked && !changing_divider &&
           boot_contracts && boot_contracts == diagnostic_pd_contracts &&
           boot_losses == diagnostic_pd_losses &&
           sys_status_get(SYS_STATUS_SRC_PWR_IN) == SYS_STATUS_OK &&
           osKernelGetTickFreq() == 1000U && bench_pins(false, true);
}

static void observe_discharge(bool stopped)
{
    if (!stopped || !discharge_pins_ok() ||
        !matches(LM51772_REG_MFR_SPECIFIC_D0, LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk, 0) ||
        !matches(LM51772_REG_USB_PD_CONTROL_0,
                 LM51772_USB_PD_CONTROL_0_CONV_EN2_Msk |
                 LM51772_USB_PD_CONTROL_0_FORCE_DISCH_Msk, 0) ||
        !matches(LM51772_REG_MFR_SPECIFIC_D2, 0x3f, 0x32) ||
        !discharge_pins_ok()) {
        discharge.valid = false;
    } else if (!discharge.valid) {
        discharge.tick = osKernelGetTickCount();
        discharge.valid = true;
    }
}

static uint32_t remaining_discharge_ms(const DividerTransition *t, uint8_t d8)
{
    bool valid = discharge.valid;
    discharge.valid = false;
    // Check *before* stop_stage writes D0/81. Rewriting the enables must
    // never hide a converter that was running during the supposed OFF time.
    if (!valid || osKernelGetTickFreq() != 1000U || !start_allowed(t, false) ||
        !bench_pins(false, true) || !start_configuration(0, d8) ||
        !matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk))
        return START_DISCHARGE_MS;
    // Modular subtraction is conservative even after a full tick wrap.
    uint32_t elapsed = osKernelGetTickCount() - discharge.tick;
    return elapsed >= START_DISCHARGE_MS ? 0U : START_DISCHARGE_MS - elapsed;
}
#endif

// Only a deliberate SOUR:STAT:CLE may consume the boot latch. Never
// acknowledge in an ON path, during recovery, or after a running fault.
static bool uv_off(const DividerTransition *t, uint8_t expected)
{
    int32_t mv;
    return start_allowed(t, false) &&
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
           bench_pins(false, true) &&
#endif
           monitor_start_vbus(&mv) &&
           mv >= -START_ZERO_MV && mv <= START_ZERO_MV &&
           matches(LM51772_REG_MFR_SPECIFIC_D0, 1U, 0) &&
           matches(LM51772_REG_USB_PD_CONTROL_0, 3U, 0) &&
           matches(LM51772_REG_STATUS_BYTE, 0xff, expected) &&
           start_allowed(t, false);
}

static osStatus_t acknowledge_boot_uv(void)
{
    if (!lm_drv.mutex || osMutexAcquire(lm_drv.mutex, 100) != osOK) return osError;
    const DividerTransition t = {.generation=lm51772_output_generation(),
        .contracts=diagnostic_pd_contracts, .losses=diagnostic_pd_losses};
    const uint8_t off = LM51772_STATUS_BYTE_OFF_Msk;
    const uint8_t uv = off | LM51772_STATUS_BYTE_INPUT_Msk;
    uint8_t unused;
    osStatus_t result = osError;
    if (lm_drv.is_init && !lm_drv.is_drv1_en && !changing_divider &&
        start_trace.phase == START_IDLE && !uv_ack_used && !gate_requested &&
        status_en_low == uv && status_en_high == uv &&
        t.contracts == boot_contracts && t.losses == boot_losses &&
        uv_off(&t, uv) && start_wait(&t, false, START_SAMPLE_MS) && uv_off(&t, uv)) {
        uv_ack_used = true;
        if (read(LM51772_REG_CLEAR_FAULTS, &unused) == osOK &&
            uv_off(&t, off) && start_wait(&t, false, START_SAMPLE_MS) &&
            uv_off(&t, off) && start_wait(&t, false, START_SAMPLE_MS) &&
            uv_off(&t, off)) {
            lm_drv.status_byte = off;
            uv_blocked = false;
            result = osOK;
        }
    }
    osMutexRelease(lm_drv.mutex);
    return result;
}

bool regulator_uv_snapshot(uint32_t *r)
{
    if (!lm_drv.mutex || osMutexAcquire(lm_drv.mutex, 100) != osOK) return false;
    uint8_t status, d0, ctrl;
    bool ok = lm_drv.is_init && read(LM51772_REG_STATUS_BYTE, &status) == osOK &&
              read(LM51772_REG_USB_PD_CONTROL_0, &ctrl) == osOK &&
              read(LM51772_REG_MFR_SPECIFIC_D0, &d0) == osOK;
    if (ok) {
        r[0] = status; r[1] = ctrl; r[2] = d0;
        r[3] = status_en_low; r[4] = status_en_high; r[5] = uv_ack_used;
    }
    osMutexRelease(lm_drv.mutex);
    return ok;
}

static bool start_sample(StartTrace *s, int32_t expected)
{
    int32_t mv;
    if (!monitor_start_vbus(&mv)) return false;
    s->terminal_mv = mv;
    const int32_t limit = expected ? START_TRACK_MV : START_ZERO_MV;
    return mv >= expected - limit && mv <= expected + limit;
}

#ifdef Q10_CONTINUOUS
static bool apply_run_settings(const DividerTransition *t, StartTrace *s,
                               uint32_t step, uint32_t final, uint32_t code);

static uint32_t current_code_20(uint32_t trimmed_ma)
{
    // Same single rounding as the 20 mOhm capture firmware.
    return (trimmed_ma * 89271U + 42500U) / 85000U;
}
#endif

#ifdef Q10_CONTINUOUS
// Only repair a known temporary startup code on a stopped converter. Never
// use an unexpected readback as permission to overwrite the target.
static bool restore_start_target(const DividerTransition *t, uint8_t d8,
                                 uint16_t park, uint16_t target)
{
    uint8_t hi, lo;
    if (!isolated(t) || !bench_pins(false, true) || !start_configuration(0, d8) ||
        !matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk) ||
        read(LM51772_REG_VOUT_TARGET1_MSB, &hi) != osOK ||
        read(LM51772_REG_VOUT_TARGET1_LSB, &lo) != osOK) return false;
    const uint16_t actual = ((hi & 0x0fU) << 8) | lo;
    if (actual == target) return true;
    return actual == park && isolated(t) && bench_pins(false, true) &&
           write_code(target) && start_configuration(0, d8) && isolated(t);
}
#endif

static osStatus_t cold_start(uint32_t generation)
{
    // Only the regulator worker can start or reconfigure the converter.
    // Keep its mutex free: button OFF, telemetry and alert processing must run.
    const DividerTransition t = {.generation = generation,
        .contracts = diagnostic_pd_contracts, .losses = diagnostic_pd_losses};
    const uint32_t step = lm_drv.is_hiv_mode ? 20U : 10U;
#ifdef BENCH_80R
    const uint8_t d8 = 0xb0; // DIV20, CDC off
#else
    const uint8_t d8 = lm_drv.is_hiv_mode ? 0xf0 : 0x70;
#endif
    const uint32_t final = lm_drv.v_calib_mv / step * step;
    StartTrace s = {.terminal_mv = INT32_MIN, .lm_status = 256};
    StartPhase fault = START_INTERLOCK;
    if (lm51772_output_get()) return osOK; // repeated ON is idempotent
    if (!t.contracts || sys_status_get(SYS_STATUS_SRC_PWR_IN) != SYS_STATUS_OK) {
        fault = START_NO_PD;
        goto fail;
    }
    if (uv_blocked || t.contracts != boot_contracts || t.losses != boot_losses ||
        !lm_drv.is_init || !lm_drv.voltage_config_valid ||
        !lm_drv.is_ext_curr_lim_en || lm_drv.v_target_mv > PWRBLOCK_MAX_VOLTAGE_MV ||
        lm_drv.v_calib_mv > (lm_drv.is_hiv_mode ? DIV20_MAX_CALIBRATED_MV :
                             LM51772_LO_V_MAX_VOLTAGE_MV) ||
        final < (lm_drv.is_hiv_mode ? 3300U : 1000U) || !start_allowed(&t, false))
        goto fail;

#ifdef Q10_CONTINUOUS
    // Keep the user's calibrated limit in lm_drv while the converter starts.
    // The queued request does not override either protection threshold.
    bench_run_ocp_ma = monitor_protection_get(PROT_CURRENT);
    bench_run_ovp_mv = monitor_protection_get(PROT_VOLTAGE);
    if (!lm_drv.calib_const_is_write_prot || !bench_run_ocp_ma || !bench_run_ovp_mv ||
        !bench_pins(false, true) || !start_allowed(&t, false)) goto fail;
    const uint32_t run_code = current_code_20(lm_drv.i_calib_ma);
    const uint32_t start_ma = constrain_f(700.F * lm_drv.calib_const.val.i_slope +
        lm_drv.calib_const.val.i_offset, LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
    const uint32_t ceiling = current_code_20(start_ma);
    bench_start_code = run_code < ceiling ? run_code : ceiling;
    if (!bench_start_code || run_code > 4095U) goto fail;
#endif
    publish_start(&s, START_DISCHARGE);
    fault = START_IO;
#ifdef Q10_CONTINUOUS
    const uint32_t wait_ms = remaining_discharge_ms(&t, d8);
#else
    const uint32_t wait_ms = START_DISCHARGE_MS;
#endif
    if (!stop_stage()) {
        // Do not turn a failed first stop into a clean state by retrying it.
        invalidate_stage();
        publish_start(&s, START_IO);
        return osErrorResource;
    }
    if (!start_configuration(0, d8)) goto fail;
    s.command_mv = final < DIVIDER_PARK_MV ? final : DIVIDER_PARK_MV;
    if (!write_code(s.command_mv / step)) goto fail;
#ifdef Q10_CONTINUOUS
    bench_set_code(bench_start_code);
#endif
    fault = START_INTERLOCK;
    if (!start_wait(&t, false, wait_ms)) goto fail;
    // CONV_EN readback is only the command. Independently require the
    // LM51772 STATUS_BYTE.OFF indication with no warning or fault bits.
    fault = START_IO;
    if (!start_status(&s, false)) goto fail;
    fault = START_RESIDUAL;
    if (!start_sample(&s, 0) || !start_wait(&t, false, START_SAMPLE_MS) ||
        !start_sample(&s, 0)) goto fail;
    fault = START_IO;
    if (!start_configuration(0, d8) || !code_matches(s.command_mv / step) ||
        !start_status(&s, false) || !start_allowed(&t, false)) goto fail;

#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
    int32_t mv, ma;
    if (!bench_pins(false, true) || bench_dac() != bench_start_code ||
        !monitor_bench_pair(&mv, &ma, bench_run_ocp_ma, bench_run_ovp_mv) || mv < -50 || mv > 50 ||
        ma < -10 || ma > 10 || !start_status(&s, false) ||
        !start_allowed(&t, false)) goto fail;
#endif
    // Assert the gate request BEFORE enabling conversion. With a P-channel
    // switch the pin state does not guarantee conduction at low source voltage.
    // A gate request permanently closes the boot acknowledgement window.
    gate_requested = true;
    lm51772_output_set_guarded(true, generation);
    fault = START_RESIDUAL;
    if (!start_wait(&t, true, START_SAMPLE_MS) || !start_sample(&s, 0)) goto fail;
    publish_start(&s, START_RAMP);
    fault = START_IO;
    if (!start_configuration(0, d8) || !code_matches(s.command_mv / step) ||
        !start_status(&s, false) || !start_allowed(&t, true)) goto fail;
#ifdef BENCH_10R_SCPI
#ifdef BENCH_SCPI
    // Hard cutoff includes converter start and bus overhead. Max 3090 ms.
    bench_ticks_left = run_wait_ms + run_hold_ms + 90U;
#else
    bench_ticks_left = 930U;
#endif
#endif
    if (regulator_drv_conv_en_set(true) != osOK) goto fail;
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
    // TP51 is external only. Timestamp the first fast VBUS sample on
    // the terminal side of Q10. Reject a missed edge or stale residual.
    uint32_t enabled;
    if (!bench_clock(&enabled)) goto fail;
    fault = START_TRACKING;
    for (unsigned i = 0; ; ++i) {
        if (i >= 2000U || !start_allowed(&t, true) ||
            !monitor_bench_rise(&bench_rise_mv) || !bench_clock(&bench_rise_us) ||
            bench_rise_us - enabled > 20000U ||
            bench_rise_mv < -50 || bench_rise_mv > 600) goto fail;
        if (bench_rise_mv > START_ZERO_MV) break;
    }
    s.terminal_mv = bench_rise_mv;
#ifdef Q10_CONTINUOUS
    if (!start_configuration(1, d8) || !code_matches(s.command_mv / step) ||
        !start_allowed(&t, true) || !apply_run_settings(&t, &s, step, final, run_code))
        goto fail;
#else
    if (!start_configuration(1, d8) || s.command_mv != 3300 ||
        !code_matches(165) || !start_allowed(&t, true)) goto fail;
#endif
#else
    if (!start_configuration(1, d8)) goto fail;
    for (;;) {
        fault = START_TRACKING;
        if (!start_wait(&t, true, START_SAMPLE_MS) ||
            !start_status(&s, true) ||
            !start_sample(&s, (int32_t)s.command_mv) ||
            !start_configuration(1, d8) ||
            !start_allowed(&t, true)) goto fail;
        if (s.command_mv == final) break;
        // Bound each group of DVS writes and verify actual VBUS every volt.
        const uint32_t group = s.command_mv + 1000U;
        while (s.command_mv < final && s.command_mv < group) {
            uint32_t next = s.command_mv + START_STEP_MV;
            if (next > final) next = final;
            fault = START_IO;
            if (!start_allowed(&t, true) || !start_status(&s, true) ||
                !write_code(next / step) ||
                !start_wait(&t, true, START_STEP_MS)) goto fail;
            s.command_mv = next;
        }
    }
#endif
    lm_drv.is_drv1_en = true;
    publish_start(&s, START_RUNNING);
    return osOK;

fail:
#ifdef Q10_CONTINUOUS
    discharge.valid = false;
#endif
    if (generation != lm51772_output_generation()) fault = START_CANCELLED;
    lm51772_output_cancel();
    lm_drv.is_drv1_en = false;
    if (lm_drv.is_init && !stop_stage()) {
        invalidate_stage();
        fault = START_IO;
    }
#ifdef Q10_CONTINUOUS
    // Keep the original tracking sample for DIAG:STAR?. In particular a
    // failed 4 V start must not leave code 330 behind a cached code of 400.
    else if (fault == START_TRACKING && lm_drv.is_init && s.command_mv != final &&
             !restore_start_target(&t, d8, s.command_mv / step, final / step)) {
        invalidate_stage();
        fault = START_IO;
    }
#endif
    publish_start(&s, fault);
    return osErrorResource;
}

void regulator_start_poll(void)
{
    if (lm_drv.is_drv1_en && !lm51772_output_get()) {
        lm_drv.is_drv1_en = false;
        if (!stop_stage()) invalidate_stage();
        StartTrace s = regulator_start_trace();
        publish_start(&s, START_CANCELLED);
    }
}
#endif

#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
#ifdef BENCH_80R
// One attended run. No automatic retrigger or restoration of a live output.
static BenchTrace bench_trace;
#ifdef BENCH_30R_SCPI
// Owned only by the regulator worker from dequeue through full shutdown.
static int32_t bench_run_ma;
static uint16_t bench_target_code;
#else
#define bench_target_code 500U
#endif
#else
static uint16_t bench_target_code;
#endif
static bool bench_live(const DividerTransition *t, bool twenty);
#ifndef BENCH_HOST
#include "bench80_hw.h"
// CMSIS reports the minimum unused bytes. Read by SWD after the output is OFF.
volatile uint32_t diagnostic_bench_stack_free_bytes;
#else
static void bench_set_code(uint32_t code);
#ifdef BENCH_80R
static void bench_return_twenty(void);
#endif
static bool bench_edge(const DividerTransition *t, uint32_t *start);
static bool bench_commit(const DividerTransition *t, uint32_t start,
                         uint32_t *elapsed, uint32_t code);
#endif

#ifdef BENCH_80R
BenchTrace regulator_bench_trace(void)
{
    BenchTrace snapshot = {0};
    if (lm_drv.mutex && osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        snapshot = bench_trace;
        osMutexRelease(lm_drv.mutex);
    }
    return snapshot;
}

static void bench_publish(BenchTrace *b, uint32_t phase)
{
    b->phase = phase;
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        bench_trace = *b;
        osMutexRelease(lm_drv.mutex);
    }
}

#endif

static bool bench_live(const DividerTransition *t, bool twenty)
{
    return t->generation == lm51772_output_generation() &&
           lm51772_output_get() && !lm51772_alert_active() &&
           t->contracts == diagnostic_pd_contracts &&
           t->losses == diagnostic_pd_losses && bench_pins(true, twenty);
}

static bool bench_ok(const DividerTransition *t, bool twenty)
{
    return bench_live(t, twenty) &&
           sys_status_get(SYS_STATUS_SRC_PWR_IN) == SYS_STATUS_OK &&
           sys_status_get(SYS_STATUS_SRC_MONITOR) == SYS_STATUS_OK;
}

#ifdef BENCH_80R
#ifndef BENCH_SCPI
static bool bench_load_matches(int32_t mv, int32_t ma, int32_t tolerance_mv)
{
#ifdef BENCH_10R_SCPI
    // At 10 ohms, 10% of the expected voltage in mV equals the current in mA.
    _Static_assert(BENCH_OHMS == 10, "Relative load window requires 10 ohms");
    tolerance_mv = ma;
#endif
    const int32_t error = mv - BENCH_OHMS * ma;
    return ma > 0 && error >= -tolerance_mv && error <= tolerance_mv;
}
#endif

#ifdef BENCH_SCPI
static bool record_cc(uint32_t pair, uint32_t mode_time, int32_t mv, int32_t ma,
                      uint8_t mode, uint8_t status)
{
    uint32_t n = diagnostic_cc_count;
    if (n >= CC_CAPACITY || mode_time - pair > UINT16_MAX ||
        mv < 0 || mv > UINT16_MAX || ma < INT16_MIN || ma > INT16_MAX)
        return false;
    diagnostic_cc_samples[n] = (BenchSample){
        pair - bench_rise_us, (uint16_t)mv, (int16_t)ma,
        (uint16_t)(mode_time - pair), mode, status
    };
    diagnostic_cc_count = n + 1U;
    return true;
}
#endif

static bool bench_before(const DividerTransition *t, BenchTrace *b)
{
    uint32_t now;
    uint8_t status, mode;
    b->rise_mv = (uint32_t)bench_rise_mv;
    if (osKernelGetTickFreq() != 1000U || !bench_clock(&now)) return false;
    uint32_t elapsed = now - bench_rise_us;
#ifdef BENCH_SCPI
    // Capture the early ramp without doing bus I/O in the final DAC timing loop.
    for (unsigned j = 0; j < 5 && elapsed < 9000U; ++j) {
        uint32_t pair;
        int32_t mv, ma;
        if (!bench_ok(t, true) ||
            !monitor_bench_pair(&mv, &ma, bench_run_ocp_ma, bench_run_ovp_mv) ||
            !bench_clock(&pair) || read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK || !bench_clock(&now) ||
            !record_cc(pair, now, mv, ma, mode, status) ||
            (status & ~LM51772_STATUS_BYTE_OFF_Msk) || !bench_in_limits(mv, ma) ||
            !bench_ok(t, true) ||
            osDelay(2) != osOK || !bench_clock(&now)) return false;
        elapsed = now - bench_rise_us;
    }
    uint32_t before_pair;
#endif
    if (elapsed < 11000U && osDelay((11000U - elapsed) / 1000U + 1U) != osOK)
        return false;
    // Frame 81: the 11 ms sample still included capacitor charging.
    // Wait until 13 ms on TIM2 without changing the 15 ms shunt deadline.
    // Timestamp the beginning of the checked SPI read, not an ADC conversion.
    for (unsigned i = 0; ; ++i) {
        if (i >= 50000 || !bench_ok(t, true) || !bench_clock(&now)) return false;
        b->sample_delay_us = now - bench_rise_us;
        if (b->sample_delay_us > 14500U) return false;
        if (b->sample_delay_us >= 13000U) break;
    }
    if (!monitor_bench_pair(&b->before_mv, &b->before_ma, bench_run_ocp_ma, bench_run_ovp_mv) ||
#ifdef BENCH_SCPI
        !bench_clock(&before_pair) ||
#endif
        !bench_ok(t, true) || read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
        read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK) return false;
    b->cv_mode = mode;
#ifdef BENCH_SCPI
    if (!bench_clock(&now) || !record_cc(before_pair, now,
            b->before_mv, b->before_ma, mode, status)) return false;
#endif
    b->status = status;
    // Confirm the 3.3 V cold-start stage before transferring the setpoints.
    if (status || mode || b->before_mv < 3100 || b->before_mv > 3460 || !bench_ok(t, true))
        return false;
#ifdef BENCH_SCPI
    return bench_in_limits(b->before_mv, b->before_ma);
#else
    return b->before_ma >= BENCH_START_MIN_MA && b->before_ma <= BENCH_START_MAX_MA &&
           bench_load_matches(b->before_mv, b->before_ma, BENCH_START_TOL_MV);
#endif
}

#endif // capture-only load qualification

// One auto-increment transfer from 0x0C. Timestamp the call
// relative to DAC1, and separately the verified readback relative to VBUS.
static bool bench_direct(const DividerTransition *t, BenchTrace *b)
{
    static uint8_t pair[2];
    pair[0] = (uint8_t)bench_target_code;
    pair[1] = (uint8_t)(bench_target_code >> 8);
    uint32_t now;
    if (!bench_ok(t, BENCH_FIXED_20) || osMutexAcquire(i2c_bus1.mutex, 0) != osOK)
        return false;
    bool ok = bench_live(t, BENCH_FIXED_20) && bench_dac() == b->dac_after && bench_clock(&now);
    if (ok) {
        b->issue_delay_us = now - bench_rise_us - b->rise_delay_us - b->delay_us;
        ok = b->issue_delay_us <= 500U &&
             lm51772_write_target_pair(i2c_bus1.hi2c, pair) &&
             osSemaphoreAcquire(i2c_bus1.ready_sem, REGULATOR_RXTX_TIMEOUT_MS) == osOK;
    }
    osMutexRelease(i2c_bus1.mutex);
    if (!ok || !bench_ok(t, BENCH_FIXED_20) || !code_matches(bench_target_code) || !bench_clock(&now))
        return false;
    b->target_code = bench_target_code;
    b->target_delay_us = now - bench_rise_us;
    return true;
}

#ifdef BENCH_80R
// Keep INA229 armed throughout. Poll immediately during the internal DVS
// ramp. Report first CC separately from two consecutive valid CC samples.
static bool bench_wait_cc(const DividerTransition *t, BenchTrace *b)
{
    const uint8_t cc = LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk;
    unsigned good = 0;
    // The series shunt sees C97/C99 charge current as well as the load.
    // End the exception permanently on the first qualifying CC sample.
    // The acquisition timeout, INA229 comparators and ALERT remain active.
    bool charging = true;
#ifdef BENCH_10R_SCPI
#ifdef BENCH_SCPI
    const uint32_t timeout_us = run_wait_ms * 1000U;
    const unsigned max_polls = CC_CAPACITY;
#else
    const uint32_t timeout_us = 400000U;
    const unsigned max_polls = 512U;
#endif
#else
#ifdef BENCH_30R_SCPI
    const bool long_wait = bench_run_ocp_ma == BENCH_OCP_MAX_MA;
#else
    const bool long_wait = false;
#endif
    // Keep the iteration guard above the time limit even at one tick per poll.
    const uint32_t timeout_us = long_wait ? 1000000U : 200000U;
    const unsigned max_polls = long_wait ? 1024U : 128U;
#endif
    for (unsigned n = 0; n < max_polls; ++n) {
        uint8_t mode, status;
        uint32_t now;
        if (!bench_ok(t, BENCH_FIXED_20) || bench_dac() != b->dac_after ||
            !monitor_bench_pair(&b->after_mv, &b->after_ma, bench_run_ocp_ma, bench_run_ovp_mv)) return false;
        int32_t mv = b->after_mv, ma = b->after_ma;
#ifdef BENCH_SCPI
        uint32_t pair_us;
        if (!bench_clock(&pair_us)) return false;
#endif
        if (charging && ma > b->charge_max_ma) {
            if (!bench_clock(&now)) return false;
            b->charge_max_ma = ma;
            b->charge_pair_mv = mv;
            b->charge_read_us = now - bench_rise_us;
        }
#ifndef BENCH_SCPI
        if (mv < 3000 || mv > BENCH_STOP_MV || ma < BENCH_MIN_MA || ma >= bench_run_ocp_ma ||
            (!charging && ma > BENCH_SETTLE_MAX_MA)) return false;
#endif
        if (!bench_ok(t, BENCH_FIXED_20) || read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK ||
            !bench_clock(&now)) return false;
        b->status = status;
#ifdef BENCH_SCPI
        if (!record_cc(pair_us, now, mv, ma, mode, status) || !bench_in_limits(mv, ma)) return false;
#endif
        if ((status & ~LM51772_STATUS_BYTE_OFF_Msk) || (mode & ~cc) ||
            (status && !mode) || !bench_ok(t, BENCH_FIXED_20)) return false;
        if (mode == cc && !b->cc_seen_us) b->cc_seen_us = now - bench_rise_us;
        if (now - bench_rise_us - b->target_delay_us > timeout_us) return false;
        bool qualifies = mode == cc;
#ifndef BENCH_SCPI
        qualifies = qualifies && mv >= BENCH_CC_MIN_MV && mv <= BENCH_CC_MAX_MV &&
                    ma >= BENCH_CC_MIN_MA && ma <= BENCH_CC_MAX_MA &&
                    bench_load_matches(mv, ma, 240);
#endif
        if (qualifies) {
            charging = false;
            ++good;
        } else good = 0;
        if (good >= 2U) {
            if (!start_configuration(1, 0xb0) || !code_matches(bench_target_code) ||
                !matches(LM51772_REG_USB_PD_STATUS_0, 0xff, cc) ||
                !bench_ok(t, BENCH_FIXED_20) || bench_dac() != b->dac_after) return false;
            b->cc_ready_us = now - bench_rise_us;
            return true;
        }
        if (osDelay(2) != osOK) return false;
    }
    return false;
}

static bool bench_hold(const DividerTransition *t, BenchTrace *b)
{
#ifdef BENCH_SCPI
    uint32_t checked_us = b->cc_ready_us;
    for (unsigned n = 0; n < CC_CAPACITY; ++n) {
        uint8_t mode, status;
        uint32_t pair_us, now;
        if (!bench_ok(t, true) || osDelay(2) != osOK || !bench_ok(t, true) ||
            !monitor_bench_pair(&b->after_mv, &b->after_ma, bench_run_ocp_ma, bench_run_ovp_mv) ||
            !bench_clock(&pair_us) || read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK || !bench_clock(&now) ||
            !record_cc(pair_us, now, b->after_mv, b->after_ma, mode, status)) return false;
        b->status = status;
        uint32_t since_rise = now - bench_rise_us;
        bool done = pair_us - bench_rise_us - b->cc_ready_us >= run_hold_ms * 1000U;
        if (!done && mode == LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk) {
            b->first_cc_mv = b->after_mv;
            b->first_cc_ma = b->after_ma;
            b->first_cc_status = status;
            b->first_cc_mode = mode;
        } else b->last_cc_mode = mode;
        if (!bench_ok(t, true) || (status & ~LM51772_STATUS_BYTE_OFF_Msk) ||
            mode != LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk ||
            !bench_in_limits(b->after_mv, b->after_ma) || bench_dac() != b->dac_after)
            return false;
        if (done || since_rise - checked_us >= START_SAMPLE_MS * 1000U) {
            if (!start_configuration(1, 0xb0) || !code_matches(bench_target_code) ||
                !bench_ok(t, true)) return false;
            checked_us = since_rise;
        }
        if (done) return true;
    }
    return false;
#else
    for (unsigned n = 0; n < 4U; ++n) {
        for (unsigned i = 0; i < START_SAMPLE_MS / 5; ++i) {
            if (!bench_ok(t, BENCH_FIXED_20) || osDelay(5) != osOK) return false;
        }
        uint8_t status, mode;
        if (!bench_ok(t, BENCH_FIXED_20) || !monitor_bench_pair(&b->after_mv, &b->after_ma, bench_run_ocp_ma, bench_run_ovp_mv) ||
            !start_configuration(1, 0xb0) || !code_matches(bench_target_code) ||
            read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK) return false;
        b->status = status;
        if (n <= 2U) {
            b->first_cc_mv = b->after_mv;
            b->first_cc_ma = b->after_ma;
            b->first_cc_status = status;
            b->first_cc_mode = mode;
        } else b->last_cc_mode = mode;
        if (!bench_ok(t, BENCH_FIXED_20) || (status & ~LM51772_STATUS_BYTE_OFF_Msk) ||
            mode != LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk ||
#ifdef BENCH_10R_SCPI
            b->after_mv > BENCH_STOP_MV || b->after_ma >= bench_run_ocp_ma ||
#endif
            b->after_mv < BENCH_HOLD_MIN_MV || b->after_mv > BENCH_HOLD_MAX_MV ||
            b->after_ma < BENCH_HOLD_MIN_MA || b->after_ma > BENCH_HOLD_MAX_MA ||
            bench_dac() != b->dac_after) return false;
        if (n >= 2U && !bench_load_matches(b->after_mv, b->after_ma, 240)) return false;
    }
    return true;
#endif
}

#endif // capture-only CC wait and hold

static bool bench_transfer(const DividerTransition *t, BenchTrace *b, uint32_t code,
                           uint32_t latest_us)
{
    uint32_t start = 0;
    for (unsigned i = 0; ; ++i) {
        uint32_t now;
        if (i >= 50000 || !bench_ok(t, true) || !bench_clock(&now)) return false;
        b->rise_delay_us = now - bench_rise_us;
        if (b->rise_delay_us > latest_us - 20U) return false;
        if (b->rise_delay_us >= 15000U) break;
    }
    if (!bench_edge(t, &start)) return false;
    b->rise_delay_us = start - bench_rise_us;
    if (b->rise_delay_us < 15000U || b->rise_delay_us > latest_us ||
        osDelay(4) != osOK) return false;
    // An RTOS delay alone could be almost one tick early. Never sleep
    // or transact over I2C/SPI between the final timing check and DAC1.
    for (unsigned i = 0; i < 50000; ++i) {
        uint32_t now;
        if (!bench_ok(t, BENCH_FIXED_20) || !bench_clock(&now)) return false;
        b->delay_us = now - start;
        if (b->delay_us > 5500U) return false;
        if (b->delay_us >= 5001U)
            return bench_commit(t, start, &b->delay_us, code);
    }
    return false;
}

#ifdef Q10_CONTINUOUS
#define DIV10_READY_US 30000U

// DIV10 can still be slewing at 13 ms. Only a low CV reading or the
// transient OFF indication may wait. CC can legitimately limit VBUS.
static bool start_ready(const DividerTransition *t, StartTrace *s, bool div10)
{
    for (unsigned i = 0; i < 32U; ++i) {
        int32_t ma;
        uint8_t status, mode;
        uint32_t now;
        if (!bench_ok(t, true) ||
            !monitor_bench_pair(&s->terminal_mv, &ma, bench_run_ocp_ma, bench_run_ovp_mv) ||
            !bench_ok(t, true) || read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK ||
            !bench_clock(&now) || !bench_ok(t, true)) return false;
        s->lm_status = status;
        const bool cc = mode == LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk;
        if ((mode && !cc) || (status && status != LM51772_STATUS_BYTE_OFF_Msk) ||
            s->terminal_mv < 0 || s->terminal_mv > (int32_t)s->command_mv + START_TRACK_MV ||
            (uint32_t)s->terminal_mv >= bench_run_ovp_mv ||
            ma <= -(int32_t)bench_run_ocp_ma || ma >= (int32_t)bench_run_ocp_ma ||
            (div10 && now - bench_rise_us > DIV10_READY_US)) return false;
        if (cc || (!status && s->terminal_mv >= (int32_t)s->command_mv - START_TRACK_MV))
            return true;
        if (!div10 || now - bench_rise_us >= DIV10_READY_US || osDelay(1) != osOK)
            return false;
    }
    return false;
}

// End commissioning at the verified transfer. From here the normal regulator
// task owns the output in either CV or CC. No duration or load criteria.
static bool apply_run_settings(const DividerTransition *t, StartTrace *s,
                               uint32_t step, uint32_t final, uint32_t code)
{
    BenchTrace b = {0};
    uint32_t now;
    if (!bench_clock(&now) || osKernelGetTickFreq() != 1000U) return false;
    const uint32_t elapsed = now - bench_rise_us;
    const bool div10 = step == 10U;
    if (elapsed < 11000U && osDelay((11000U - elapsed) / 1000U + 1U) != osOK)
        return false;
    for (unsigned i = 0; ; ++i) {
        if (i >= 50000U || !bench_ok(t, true) || !bench_clock(&now) ||
            now - bench_rise_us > (div10 ? DIV10_READY_US : 14500U)) return false;
        if (now - bench_rise_us >= 13000U) break;
    }
    if (!start_ready(t, s, div10)) return false;

    bench_target_code = final / step;
    if (!bench_transfer(t, &b, code, div10 ? DIV10_READY_US + 500U : 15500U)) return false;
    for (unsigned i = 0; i < 32U; ++i) {
        b.dac_after = bench_dac();
        if (b.dac_after == code) break;
    }
    if (b.dac_after != code || !bench_direct(t, &b) || !bench_ok(t, true))
        return false;
    s->command_mv = final;
    return true;
}
#endif

#ifdef BENCH_80R
static uint32_t bench_code(uint32_t mohm, uint32_t ma)
{
    // The 20 mOhm trim does not apply to the 220 mOhm path.
    float v = (float)(mohm * ma) * LM51772_EXT_ILIM_RATIO_COEFF / 1000000.0F;
    return (uint32_t)(v * (4095.0F / 2.5F) + 0.5F);
}

#ifdef BENCH_SCPI
// Exact gain for R69/R72 on 002: 20 mOhm * 10 * (218 / 68) * 4095 /
// (1000 * 2.5) per calibrated mA. Round once, without an intermediate float.
static uint32_t bench_dac_20mohm(uint32_t ma)
{
    return (ma * 89271U + 42500U) / 85000U;
}
#endif

#ifdef BENCH_30R_SCPI
void regulator_bench_run(uint32_t generation, uint16_t requested_mv, uint16_t requested_ma)
{
    bench_run_ma = requested_ma;
    bench_run_ocp_ma = (int32_t)monitor_protection_get(PROT_CURRENT);
#ifdef BENCH_SCPI
    bench_run_ovp_mv = monitor_protection_get(PROT_VOLTAGE);
    diagnostic_cc_count = 0;
    run_wait_ms = regulator_bench_time_ms(false);
    run_hold_ms = regulator_bench_time_ms(true);
#endif
    bench_target_code = requested_mv / 20U;
#else
void regulator_bench_run(uint32_t generation)
{
#endif
    const DividerTransition t = {.generation=generation,
        .contracts=diagnostic_pd_contracts, .losses=diagnostic_pd_losses};
    const uint32_t first = bench_code(20, lm_drv.i_calib_ma);
#if defined(BENCH_30R_SCPI)
    const uint32_t trimmed = constrain_f((float)requested_ma * lm_drv.calib_const.val.i_slope +
                                        lm_drv.calib_const.val.i_offset,
                                        LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
#ifdef BENCH_SCPI
    const uint32_t next = bench_dac_20mohm(trimmed);
    // Keep the calibrated soft-start ceiling, never exceed the requested current.
    const uint32_t start_trim = constrain_f((float)BENCH_START_MA * lm_drv.calib_const.val.i_slope +
                                           lm_drv.calib_const.val.i_offset,
                                           LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
    const uint32_t idle = constrain_f(500.F * lm_drv.calib_const.val.i_slope +
                                     lm_drv.calib_const.val.i_offset,
                                     LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
    const uint32_t ceiling_code = bench_code(20, start_trim);
    const uint32_t start_code = next < ceiling_code ? next : ceiling_code;
    // Also cross-check the rounded code against the configured analog gain.
    // The float expression may round a value just under half a count upwards.
    const uint32_t reference = bench_code(20, trimmed);
    const bool valid_codes = run_wait_ms && run_wait_ms <= 2000U &&
        run_hold_ms && run_hold_ms <= 1000U &&
        bench_profile_allowed(requested_mv, requested_ma, bench_run_ocp_ma,
                                                  bench_run_ovp_mv) &&
        lm_drv.calib_const_is_write_prot && idle == lm_drv.i_calib_ma &&
        first == 510U && ceiling_code == 717U && next <= 4095U &&
        next <= reference + 1U && reference <= next + 1U;
#else
    const uint32_t next = BENCH_FIXED_20 ? bench_code(20, trimmed) : bench_code(220, requested_ma);
#ifdef BENCH_10R_SCPI
    // Check the computed DAC value against the independent 002 calibration table.
    // The short circuit on bench_profile_allowed also bounds the array index.
    static const uint16_t calibrated[] = {435, 538, 641, 743, 845, 947};
    static const uint16_t refit[] = {
        406, 510, 613, 717, 821, 925, 1029, 1133, 1237,
        1341, 1444, 1548, 1652, 1756, 1860, 1964, 2068, 2172,
        2275, 2379, 2483, 2587, 2691, 2795, 2899, 3003, 3106
    };
    _Static_assert(sizeof refit / sizeof *refit ==
                   (BENCH_MAX_SET_MA - BENCH_MIN_SET_MA) / 100 + 1, "10R DAC profile");
    static const uint16_t nominal[] = {420, 525, 630, 735, 840, 945};
    const uint16_t *codes = first == 510U ? refit : first == 538U ? calibrated : nominal;
    const uint32_t idle = constrain_f(500.F * lm_drv.calib_const.val.i_slope +
                                     lm_drv.calib_const.val.i_offset,
                                     LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
    const bool valid_codes = bench_profile_allowed(requested_mv, requested_ma, bench_run_ocp_ma,
                                                  monitor_protection_get(PROT_VOLTAGE)) &&
        lm_drv.calib_const_is_write_prot && idle == lm_drv.i_calib_ma &&
        (requested_ma <= 900U || first == 510U) &&
        first == codes[1] && next == codes[(requested_ma - BENCH_MIN_SET_MA) / 100U];
#else
    const bool valid_codes = bench_profile_allowed(requested_mv, requested_ma, bench_run_ocp_ma,
                                                  monitor_protection_get(PROT_VOLTAGE)) &&
        requested_mv >= BENCH_MIN_SET_MV && requested_mv <= BENCH_MAX_SET_MV &&
        !(requested_mv % 20U) && requested_ma >= BENCH_MIN_SET_MA && requested_ma <= BENCH_MAX_SET_MA &&
        (first == 538U || first == 525U) &&
        (BENCH_FIXED_20 ? (next == (first == 538U ? 313U : 295U)) :
                          (next >= 1733U && next <= 3235U));
#endif
#endif
#elif defined(BENCH_25R) || defined(BENCH_30R)
    // Same calibrated and truncated current as regulator_drv_ilim_set().
    uint32_t trimmed = constrain_f(300.0F * lm_drv.calib_const.val.i_slope +
                                   lm_drv.calib_const.val.i_offset,
                                   LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);
    const uint32_t next = bench_code(20, trimmed);
    const bool valid_codes = (first == 538U && next == 333U) ||
                             (first == 525U && next == 315U);
#else
    const uint32_t next = bench_code(220, BENCH_TRANSFER_MA);
    const bool valid_codes = (first == 538U || first == 525U) && next == BENCH_TRANSFER_CODE;
#endif
    BenchTrace b = {.status=256, .cv_mode=256, .first_cc_status=256,
                    .first_cc_mode=256, .last_cc_mode=256};
    uint32_t failure = 11;
    int32_t mv, ma;
    uint8_t status;
    bool touched = false;
    uint32_t saved_code = 0;
    bench_publish(&b, 1);
    if (t.contracts != boot_contracts || t.losses != boot_losses ||
        !lm_drv.is_init || lm_drv.is_drv1_en || !lm_drv.voltage_config_valid ||
        !lm_drv.is_hiv_mode || !lm_drv.is_ext_curr_lim_en ||
        lm_drv.v_target_mv != 5000 || lm_drv.i_target_ma != 500 ||
        lm_drv.v_calib_mv / 20 < 249 || lm_drv.v_calib_mv / 20 > 251 ||
        !valid_codes || first != bench_dac() ||
        !start_allowed(&t, false) || !bench_pins(false, true) ||
        !start_configuration(0, 0xb0) ||
        read(LM51772_REG_STATUS_BYTE, &status) != osOK) goto done;
    b.status = status;
    if (uv_blocked || status != LM51772_STATUS_BYTE_OFF_Msk ||
        !monitor_bench_pair(&mv, &ma, bench_run_ocp_ma, bench_run_ovp_mv) || mv < -50 || mv > 50 ||
        ma < -10 || ma > 10 || !start_allowed(&t, false)) goto done;

    saved_code = bench_start_code = first;
    touched = true;
    failure = 12;
#ifdef BENCH_SCPI
    bench_start_code = start_code;
    bench_set_code(bench_start_code);
#endif
    if (!start_wait(&t, false, 10) || bench_dac() != bench_start_code) goto done;
    b.dac_before = bench_dac();
    bench_publish(&b, 2);
    if (cold_start(generation) != osOK) {
        b.status = regulator_start_trace().lm_status;
        goto done;
    }
    failure = 13;
    if (!bench_before(&t, &b) || bench_dac() != bench_start_code) goto done;
    bench_publish(&b, 3);
    failure = 14;
    if (!bench_transfer(&t, &b, next, 15500U)) goto done;
    // Allow only the DAC peripheral pipeline, without an RTOS tick.
    for (unsigned i = 0; i < 32U; ++i) {
        b.dac_after = bench_dac();
        if (b.dac_after == next) break;
    }
    failure = 15;
    if (b.dac_after != next || !bench_direct(&t, &b) ||
        !bench_wait_cc(&t, &b) || !bench_hold(&t, &b)) goto done;
    failure = 0;

done:
    // Disconnect Q10 immediately. Stop both enables before restoring the DAC,
    // then allow ISET to settle before selecting the low-resistance shunt.
    lm51772_output_cancel();
#ifdef BENCH_10R_SCPI
    bench_ticks_left = 0;
#endif
    bool stopped = regulator_drv_output_set(false) == osOK;
    if (!stopped) failure = 16;
    if (touched) {
        if (!stopped || lm51772_output_get() || !start_configuration(0, 0xb0) ||
            !write_code(lm_drv.v_calib_mv / 20)) {
            invalidate_stage();
            failure = 16;
        }
        bench_start_code = first;
        bench_set_code(first);
        if (osDelay(10) != osOK || bench_dac() != first) {
            invalidate_stage();
            failure = 16;
        }
        bench_return_twenty();
        if (osDelay(10) != osOK || !lm51772_shunt_20mohm_selected() ||
            regulator_drv_ilim_set(500) != osOK || osDelay(1) != osOK ||
            bench_dac() != saved_code) {
            invalidate_stage();
            failure = 16;
        }
    }
    if (!failure && (generation + 1U != lm51772_output_generation() ||
        !isolated(&t) || !bench_pins(false, true) || !start_configuration(0, 0xb0) ||
        !matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk) ||
        monitor_protection_faults())) failure = 16;
#ifndef BENCH_HOST
    diagnostic_bench_stack_free_bytes = osThreadGetStackSpace(osThreadGetId());
#endif
    bench_publish(&b, failure ? failure : 4);
}
#endif // BENCH_80R
#endif

static bool verify_stage(const DividerTransition *t, uint8_t d0, uint8_t d8, uint16_t code)
{
    return matches(LM51772_REG_USB_PD_CONTROL_0, 3U, 0) &&
           matches(LM51772_REG_MFR_SPECIFIC_D0, 0xff, d0) &&
           matches(LM51772_REG_MFR_SPECIFIC_D8, 0xff, d8) && code_matches(code) &&
           matches(LM51772_REG_MFR_SPECIFIC_D3, 0xc0, 0x80) &&
           matches(LM51772_REG_IVP_VOLTAGE, 0xff, REGULATOR_INPUT_IVP_CODE) &&
           matches(LM51772_REG_MFR_SPECIFIC_D9, 0x20, 0x20) && isolated(t);
}

#ifdef Q10_CONTINUOUS
// Send both bytes in one transaction only while the original ON is valid.
// A cancelled operation can never request Q10 again.
static bool live_voltage_pair(uint16_t code, uint32_t generation)
{
    static uint8_t pair[2];
    pair[0] = (uint8_t)code;
    pair[1] = (uint8_t)(code >> 8);
    if (osMutexAcquire(i2c_bus1.mutex, REGULATOR_RXTX_TIMEOUT_MS) != osOK)
        return false;
    bool ok = lm51772_output_generation() == generation && lm51772_output_get() &&
              !lm51772_alert_active() &&
              lm51772_write_target_pair(i2c_bus1.hi2c, pair) &&
              osSemaphoreAcquire(i2c_bus1.ready_sem, REGULATOR_RXTX_TIMEOUT_MS) == osOK;
    osMutexRelease(i2c_bus1.mutex);
    return ok && code_matches(code);
}

static bool transfer_allowed(const DividerTransition *t)
{
    return (bench_ok(t, true) && t->contracts == boot_contracts &&
            t->losses == boot_losses && !uv_blocked) || failed_at(4, 0, 0, 0, 0);
}

// Only live transfers use the range boundary as the common nominal target.
// Cold start and isolated changes still use DIVIDER_PARK_MV (3.3 V).
_Static_assert(DIVIDER_THRESHOLD_MV % 20U == 0, "Both dividers need an exact code");
// A live change requires regulated CV at the common voltage. Allow the LM
// status to leave OFF after EN, and span multiple INA229 conversions.
static bool park_ready(const DividerTransition *t, uint32_t ocp, uint32_t ovp,
                       bool restarting)
{
    const uint32_t begin = osKernelGetTickCount();
    unsigned stable = 0;
    for (;;) {
        int32_t mv, ma;
        uint8_t status, mode;
        if (!transfer_allowed(t) ||
            !monitor_bench_pair(&mv, &ma, ocp, ovp) ||
            ma <= -(int32_t)ocp || ma >= (int32_t)ocp || mv < 0 || mv >= (int32_t)ovp)
            return failed_at(4, 0, 0, 0, 0);
        if (read(LM51772_REG_STATUS_BYTE, &status) != osOK ||
            read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK)
            return failed_at(1, LM51772_REG_STATUS_BYTE, 0, 0, 0);
        trace_work.status_final = status;
        if (status && !(restarting && status == LM51772_STATUS_BYTE_OFF_Msk))
            return failed_at(3, LM51772_REG_STATUS_BYTE, 0xff, 0, status);
        if (mode & ~LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk)
            return failed_at(3, LM51772_REG_USB_PD_STATUS_0, 0xff, 0, mode);
        uint32_t elapsed = osKernelGetTickCount() - begin;
        if (!mode && !status && mv >= (int32_t)DIVIDER_THRESHOLD_MV - 100 &&
            mv <= (int32_t)DIVIDER_THRESHOLD_MV + 100) ++stable;
        else stable = 0;
        // A precharged output can already read 3.3 V before soft start ends.
        if (stable >= 3 && (!restarting || elapsed >= 20U)) return transfer_allowed(t);
        if (elapsed >= 100U || osDelay(2) != osOK) return failed_at(5, 0, 0, 0, 0);
    }
}

static bool change_live_divider(bool high, uint16_t final_code, uint32_t generation)
{
    const DividerTransition t = {
        .generation = generation, .contracts = diagnostic_pd_contracts,
        .losses = diagnostic_pd_losses, .restore = true
    };
    const uint32_t ocp = monitor_protection_get(PROT_CURRENT);
    const uint32_t ovp = monitor_protection_get(PROT_VOLTAGE);
    const unsigned old_step = high ? 10U : 20U;
    const uint16_t park = DIVIDER_THRESHOLD_MV / old_step;
    const uint16_t next = DIVIDER_THRESHOLD_MV / (high ? 20U : 10U);
    const uint8_t d2_reg = LM51772_REG_MFR_SPECIFIC_D2;
    const uint8_t d8_reg = LM51772_REG_MFR_SPECIFIC_D8;
    uint8_t old_d2, old_d8;
    bool restore_d2 = false;
    trace_work.stage = 1;
    if (!lm_drv.voltage_config_valid || !lm_drv.is_ext_curr_lim_en ||
        !ocp || ovp <= DIVIDER_THRESHOLD_MV || osKernelGetTickFreq() != 1000U ||
        !transfer_allowed(&t) || monitor_protection_faults() ||
        !stage_read(d8_reg, &old_d8, 0xf0, high ? 0x70 : 0xf0) ||
        !stage_read(d2_reg, &old_d2, 0x3f, 0x32) ||
        !start_configuration(1, old_d8 & 0xf0) ||
        !code_matches(lm_drv.v_calib_mv / old_step) ||
        !matches(LM51772_REG_STATUS_BYTE, 0xff, 0) ||
        !matches(LM51772_REG_USB_PD_STATUS_0, 0xff, 0)) goto fail;

    trace_work.stage = 2;
    if (!transfer_allowed(&t) || !live_voltage_pair(park, generation) ||
        !park_ready(&t, ocp, ovp, false)) goto fail;

    // Suppress both automatic discharge and active down-ramp discharge only
    // while parked. Neither 0x81[0] nor FORCE_DISCH may be asserted.
    trace_work.stage = 3;
    uint8_t quiet = old_d2 & ~(LM51772_MFR_SPECIFIC_D2_DISCHARGE_CONFIG0 |
                               LM51772_MFR_SPECIFIC_D2_EN_ACTIVE_DVS);
    restore_d2 = true;
    if (!stage_write(d2_reg, quiet) || !matches(d2_reg, 0xff, quiet) ||
        !transfer_allowed(&t) || !stop_stage()) goto fail;
    const uint32_t stopped = osKernelGetTickCount();
    if (!matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk) ||
        !matches(d8_reg, 0xff, old_d8) || !code_matches(park) ||
        !matches(d2_reg, 0xff, quiet) || !transfer_allowed(&t)) goto fail;

    trace_work.stage = 4;
    uint8_t target = old_d8 ^ LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
    // In the upward direction preload 200 so DIV20 never sees code 400.
    // Always rewrite both bytes after D8. Only operate while confirmed stopped.
    if ((high && !write_code(next)) || !transfer_allowed(&t) ||
        !matches(LM51772_REG_MFR_SPECIFIC_D0, 1, 0) ||
        !matches(LM51772_REG_USB_PD_CONTROL_0, 3, 0) ||
        !stage_write(d8_reg, target) || !matches(d8_reg, 0xff, target) ||
        !write_code(next) || !matches(d2_reg, 0xff, quiet) ||
        !matches(LM51772_REG_MFR_SPECIFIC_D0, 1, 0) ||
        !matches(LM51772_REG_STATUS_BYTE, 0xff, LM51772_STATUS_BYTE_OFF_Msk))
        goto fail;
    const uint32_t selected = osKernelGetTickCount();
    trace_work.stage = 5;
    int32_t mv, ma;
    if (!monitor_bench_pair(&mv, &ma, ocp, ovp) ||
        mv < (int32_t)DIVIDER_THRESHOLD_MV - START_TRACK_MV ||
        mv > (int32_t)DIVIDER_THRESHOLD_MV + START_TRACK_MV ||
        mv >= (int32_t)ovp || ma <= -(int32_t)ocp || ma >= (int32_t)ocp ||
        !transfer_allowed(&t) || regulator_drv_conv_en_set(true) != osOK ||
        !matches(LM51772_REG_MFR_SPECIFIC_D0, 1, 1) ||
        !transfer_allowed(&t)) goto fail;
    uint32_t resumed = osKernelGetTickCount();
    trace_work.stage = 6;
    if (!stage_write(d2_reg, old_d2) || !matches(d2_reg, 0xff, old_d2)) goto fail;
    restore_d2 = false;
    if (!start_configuration(1, target & 0xf0) || !code_matches(next) ||
        !park_ready(&t, ocp, ovp, true)) goto fail;

    trace_work.stage = 7;
    if (!live_voltage_pair(final_code, generation) || !transfer_allowed(&t) ||
        !matches(d2_reg, 0xff, old_d2) || !matches(d8_reg, 0xff, target) ||
        !transfer_allowed(&t)) goto fail;
    last_stop_ms = selected - stopped;
    last_select_ms = resumed - selected;
    ++completed_changes;
    trace_work.stage = 10;
    return true;

fail:
    if (!trace_work.fault) trace_work.fault = 6;
    lm51772_output_cancel();
    lm_drv.is_drv1_en = false;
    if (!stop_stage()) lm51772_off();
    if (restore_d2 && (!stage_write(d2_reg, old_d2) || !matches(d2_reg, 0xff, old_d2)))
        lm51772_off();
    return false;
}
#endif

// Validate the real old pair before parking. Do not apply a user calibration
// to the intermediate 3.3 V. No wait for discharge of the terminal capacitor.
static bool change_divider(bool high, uint16_t final_code)
{
    const DividerTransition t = {
        .generation = lm51772_output_generation(),
        .contracts = diagnostic_pd_contracts, .losses = diagnostic_pd_losses,
        .restore = lm_drv.is_drv1_en && lm51772_output_get()
    };
    lm51772_output_set(false);
    lm_drv.is_drv1_en = false;
    uint8_t running, old_d8;
    const unsigned old_step = high ? 10 : 20;
    const uint16_t park = DIVIDER_PARK_MV / old_step;
    const uint16_t next = DIVIDER_PARK_MV / (high ? 20 : 10);
    trace_work.stage = 1;
#ifdef Q10_COMMISSIONING
    // During a range change, remove the gate and stop before selecting
    // the new divider. Even a previously live output must restart cold.
    if (!lm_drv.voltage_config_valid || !lm_drv.is_ext_curr_lim_en ||
        !stop_stage() || !stage_read(LM51772_REG_MFR_SPECIFIC_D0, &running, 1, 0) ||
        !stage_read(LM51772_REG_MFR_SPECIFIC_D8, &old_d8, 0xf0, high ? 0x70 : 0xf0) ||
        !verify_stage(&t, running, old_d8, lm_drv.v_calib_mv / old_step))
        return false;
    trace_work.stage = 3;
    uint32_t stop_ms, select_ms;
    if (!wait_isolated(&t, DIVIDER_PAUSE_MS, &stop_ms) ||
        !verify_stage(&t, running, old_d8, lm_drv.v_calib_mv / old_step))
        return false;
    trace_work.stage = 4;
    uint8_t target = old_d8 ^ LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
    if (!write_code(park) || (high && !write_code(next)) ||
        !stage_write(LM51772_REG_MFR_SPECIFIC_D8, target) ||
        !write_code(next) || !verify_stage(&t, running, target, next) ||
        !wait_isolated(&t, DIVIDER_PAUSE_MS, &select_ms) ||
        !write_code(final_code) ||
        !verify_stage(&t, running, target, final_code)) return false;
#else
    if (!lm_drv.voltage_config_valid || !lm_drv.is_ext_curr_lim_en)
        return failed_at(6, 0, 0, 0, 0);
    if (!stage_read(LM51772_REG_MFR_SPECIFIC_D0, &running, 1, 1) ||
        !stage_read(LM51772_REG_MFR_SPECIFIC_D8, &old_d8, 0xf0, high ? 0x70 : 0xf0) ||
        !verify_stage(&t, running, old_d8, lm_drv.v_calib_mv / old_step)) return false;

    trace_work.stage = 2;
    if (!write_code(park) || !wait_isolated(&t, 100, NULL) ||
        !verify_stage(&t, running, old_d8, park)) return false;

    uint32_t stop_ms, select_ms;
    uint8_t stopped = running & ~LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk;
    uint8_t target = old_d8 ^ LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
    // CONV_EN2 remains disabled after setup. Pulling PB13 low also forces
    // EN/UVLO below its falling threshold and can latch INPUT (0x08).
    // Setup, detach and failed transitions retain the GPIO fail-safe.
    trace_work.stage = 3;
    if (!stage_write(LM51772_REG_MFR_SPECIFIC_D0, stopped) ||
        !verify_stage(&t, stopped, old_d8, park) ||
        !wait_isolated(&t, DIVIDER_PAUSE_MS, &stop_ms) ||
        !verify_stage(&t, stopped, old_d8, park)) return false;

    trace_work.stage = 4;
    // Avoid even a stopped DIV20/code 330 pair. Rewrite both bytes after D8.
    if (high && (!write_code(next) || !verify_stage(&t, stopped, old_d8, next)))
        return false;
    if (!stage_write(LM51772_REG_MFR_SPECIFIC_D8, target) ||
        !matches(LM51772_REG_MFR_SPECIFIC_D8, 0xff, target) ||
        !matches(LM51772_REG_MFR_SPECIFIC_D0, 0xff, stopped) ||
        !write_code(next) || !verify_stage(&t, stopped, target, next) ||
        !wait_isolated(&t, DIVIDER_PAUSE_MS, &select_ms) ||
        !verify_stage(&t, stopped, target, next)) return false;
    trace_work.stage = 5;
    if (!stage_write(LM51772_REG_MFR_SPECIFIC_D0, running) ||
        !verify_stage(&t, running, target, next)) return false;

    trace_work.stage = 6;
    if (!verify_stage(&t, running, target, next) || !wait_isolated(&t, 120, NULL) ||
        !verify_stage(&t, running, target, next)) return false;
    trace_work.stage = 7;
    if (!write_code(final_code) || !wait_isolated(&t, 100, NULL)) return false;
    trace_work.stage = 8;
    if (!matches(LM51772_REG_STATUS_BYTE, 0xff, 0) ||
        !verify_stage(&t, running, target, final_code)) return false;
    trace_work.stage = 9;
    if (t.restore && t.generation == lm51772_output_generation()) {
        lm51772_output_set_guarded(true, t.generation);
        lm_drv.is_drv1_en = lm51772_output_get();
        if (!lm_drv.is_drv1_en && t.generation == lm51772_output_generation())
            return failed_at(7, 0, 0, 0, 0);
    }
#endif
    trace_work.stage = 10;
    last_stop_ms = stop_ms;
    last_select_ms = select_ms;
    ++completed_changes;
    return true;
}

osStatus_t regulator_drv_vout_set(uint32_t voltage_mv)
{
    voltage_mv = constrain(voltage_mv, LM51772_LO_V_MIN_VOLTAGE_MV,
                           PWRBLOCK_MAX_VOLTAGE_MV);
    const bool high = voltage_mv > DIVIDER_THRESHOLD_MV;
    const uint32_t v_min = high ? LM51772_HI_V_MIN_VOLTAGE_MV :
                                 LM51772_LO_V_MIN_VOLTAGE_MV;
    const uint32_t v_max = high ? LM51772_HI_V_MAX_VOLTAGE_MV :
                                 LM51772_LO_V_MAX_VOLTAGE_MV;
    const uint32_t step = high ? LM51772_HI_V_VOLTAGE_STEP_MV :
                                LM51772_LO_V_VOLTAGE_STEP_MV;
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) return osError;
    // Select by requested voltage, before calibration and quantization.
    const CalibConstProperties_t* c = &lm_drv.calib_const.val;
    const float calibrated = (float)voltage_mv * (high ? c->v_slope : c->low_slope) +
                             (high ? c->v_offset : c->low_offset);
    const uint32_t calibrated_mv = constrain_f(calibrated, v_min, v_max);
    const uint16_t code = (uint16_t)(calibrated_mv / step);
    uint8_t d8 = 0, check = 0;
    osStatus_t status = osError;
    bool crossing = lm_drv.is_init && high != lm_drv.is_hiv_mode;
#ifdef Q10_COMMISSIONING
    uint32_t generation = lm51772_output_generation();
    bool restore = crossing && lm_drv.is_drv1_en && lm51772_output_get();
#endif
    if (crossing) {
        changing_divider = true;
        osMutexRelease(lm_drv.mutex);
        const uint32_t started = osKernelGetTickCount();
        trace_work = (DividerTrace){.status_before = lm_drv.status_byte, .status_final = 256};
#ifdef Q10_CONTINUOUS
        bool success = restore ? change_live_divider(high, code, generation) :
                                 change_divider(high, code);
#else
        bool success = change_divider(high, code);
#endif
        trace_work.elapsed_ms = (osKernelGetTickCount() - started) * 1000U / osKernelGetTickFreq();
        if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) {
            lm51772_output_set(false);
            lm51772_off();
            lm_drv.is_init = false;
            changing_divider = false;
            return osError;
        }
        trace_last = trace_work;
        status = success ? osOK : osError;
    } else do {
        if (read(LM51772_REG_MFR_SPECIFIC_D8, &d8) != osOK) break;
        const bool range_change = !lm_drv.voltage_config_valid ||
            (!!(d8 & LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk) != high);
        // A running converter must not be stopped/reconfigured implicitly.
        // Unexpected divider readback is a fault, not a live range change.
        if (range_change && lm_drv.is_init) break;
        if (range_change) {
            // D8 and VOUT_A are separate transactions. Pause conversion so
            // the old code cannot run with a new divider (2x voltage).
            if (regulator_drv_conv_en_set(false) != osOK) break;
            d8 &= ~LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
            if (high) d8 |= LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
            if (write(LM51772_REG_MFR_SPECIFIC_D8, &d8) != osOK ||
                read(LM51772_REG_MFR_SPECIFIC_D8, &check) != osOK ||
                check != d8) break;
        }
        // TI section 7.3.8.2: rewrite VOUT_A after changing SEL_DIV20.
#ifdef Q10_CONTINUOUS
        if (lm51772_output_get()) {
            // Do not expose a mixed old/new voltage target on a byte boundary.
            if (!live_voltage_pair(code, generation)) break;
        } else
#endif
        if (!write_code(code)) break;
        // Setup enables conversion only after configuring ISET, slew and CDC.
        status = osOK;
    } while (0);
    if (status == osOK) {
        lm_drv.is_hiv_mode = high;
        lm_drv.v_calib_mv = calibrated_mv;
        lm_drv.v_target_mv = voltage_mv;
        lm_drv.voltage_config_valid = true;
    } else {
        // Unknown divider/code after I2C failure: use GPIO to disconnect and
        // stop conversion. A new regulator setup is needed to recover.
        lm51772_output_set(false);
        lm51772_off();
        lm_drv.is_drv1_en = false;
        lm_drv.is_init = false;
        lm_drv.voltage_config_valid = false;
    }
    changing_divider = false;
    osMutexRelease(lm_drv.mutex);
#if defined(Q10_COMMISSIONING) && !defined(Q10_CONTINUOUS)
    if (status == osOK && restore && generation == lm51772_output_generation()) {
#ifdef BENCH_80R
        return osErrorResource;
#else
        return cold_start(generation);
#endif
    }
#endif
    return status;
}

uint32_t regulator_drv_vout_get(void)
{
    uint32_t val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.v_target_mv;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_ilim_set(uint32_t current_ma)
{
    uint8_t    buf;
    osStatus_t status = osError;

    current_ma =
        constrain(current_ma, LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);

    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) {
        return osError;
    }

    // Calibration coeffs apply
    float i_calib_f = (float)current_ma * lm_drv.calib_const.val.i_slope +
                      lm_drv.calib_const.val.i_offset;

    // Re-clamp after calibration; no implicit headroom or setpoint scaling.
    lm_drv.i_calib_ma =
        constrain_f(i_calib_f, LM51772_CURRENT_MIN_MA, LM51772_CURRENT_MAX_MA);

    // With Q9 selected, the current shunt is R120 = 20 mOhm.
    // Current changes must not touch SNS_SW or D8 (CDC gain / voltage divider).

    if (lm_drv.is_ext_curr_lim_en == false) {
        buf = (uint8_t)(lm_drv.i_calib_ma / LM51772_CURRENT_LIM_STEP_MA);

        if (write(LM51772_REG_ILIM_THRESHOLD, &buf) == osOK) {
            status = osOK;
        }
    }
    else {
#ifdef Q10_CONTINUOUS
        bench_set_code(current_code_20(lm_drv.i_calib_ma));
#else
        float dac_vout = LM51772_EXT_ILIM_FIXED_SHUNT_R * LM51772_EXT_ILIM_RATIO_COEFF *
                         (float)lm_drv.i_calib_ma / 1000.0F;
        dac_write(dac_vout);
#endif
        status = osOK;
    }

    if (status == osOK) {
        lm_drv.i_target_ma = current_ma;
    }
    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return status;
}

uint32_t regulator_drv_ilim_get(void)
{
    uint32_t val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.i_target_ma;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

uint32_t regulator_drv_v_max_get(void)
{
    return PWRBLOCK_MAX_VOLTAGE_MV;
}

uint32_t regulator_drv_v_min_get(void)
{
    return LM51772_LO_V_MIN_VOLTAGE_MV;
}

uint32_t regulator_drv_i_max_get(void)
{
    return LM51772_CURRENT_MAX_MA;
}

uint32_t regulator_drv_i_min_get(void)
{
    return LM51772_CURRENT_MIN_MA;
}

osStatus_t regulator_drv_mode_poll(void)
{
    osStatus_t read_status = osError;
    uint8_t    val         = 0;

    if (lm_drv.is_init == false) {
        return osErrorResource;
    }

    read_status = read(LM51772_REG_STATUS_BYTE, &val);
#ifdef Q10_CONTINUOUS
    if (read_status != osOK || val != LM51772_STATUS_BYTE_OFF_Msk || lm_drv.is_drv1_en) {
        discharge.valid = false;
    } else if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        observe_discharge(true);
        osMutexRelease(lm_drv.mutex);
    } else {
        discharge.valid = false;
    }
#endif
    if (read_status == osOK) {
        RegulatorDrvOutMode new_mode;
        lm_drv.status_byte = val;

#ifdef Q10_CONTINUOUS
        // OFF in STATUS_BYTE is ambiguous while limiting current. Use the
        // dedicated CC_OPERATION flag and never acknowledge a latched alert.
        new_mode = REGULATOR_DRV_OUT_MODE_OFF;
        if (lm51772_output_get()) {
            uint8_t mode;
            if (read(LM51772_REG_USB_PD_STATUS_0, &mode) != osOK ||
                (mode & ~LM51772_USB_PD_STATUS_0_CC_OPERATION_Msk) ||
                (val & ~LM51772_STATUS_BYTE_OFF_Msk) || (val && !mode) ||
                !lm51772_shunt_20mohm_selected() || lm51772_alert_active() ||
                diagnostic_pd_contracts != boot_contracts ||
                diagnostic_pd_losses != boot_losses) {
                lm51772_output_cancel();
                return osError;
            }
            if (lm51772_output_get())
                new_mode = mode ? REGULATOR_DRV_OUT_MODE_CC : REGULATOR_DRV_OUT_MODE_CV;
        }
#else
        // Check is VOUT unit in off state
        if (val & LM51772_STATUS_BYTE_OFF_Msk) {
            // Device NOT providing VOUT
            new_mode = lm51772_output_get() ? REGULATOR_DRV_OUT_MODE_CC :
                                           REGULATOR_DRV_OUT_MODE_OFF;
        }
        else {
            // Device providing VOUT
            new_mode = lm51772_output_get() ? REGULATOR_DRV_OUT_MODE_CV :
                                           REGULATOR_DRV_OUT_MODE_OFF;
        }

#endif
        if (new_mode != lm_drv.mode) {
            // Acquire driver mutex
            if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
                lm_drv.mode = new_mode;
            }
            // Release driver mutex
            osMutexRelease(lm_drv.mutex);
            // Callback
            lm_drv.callbacks.on_mode_change();
        }
    }

    return read_status;
}

uint8_t regulator_drv_status_get(void)
{
    return lm_drv.status_byte;
}

osStatus_t regulator_drv_ext_cur_lim_set(bool is_enabled)
{
    uint8_t    buf;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D9_SEL_ISET_PIN_Msk;
    osStatus_t status = osError;

    if (is_enabled == true) {
        // Current control limiter by ext 16 pin -> ISET.
        buf = LM51772_MFR_SPECIFIC_D9_SEL_ISET_PIN;
    }
    else {
        // Current control limit by I2C (internal DAC).
        buf = (uint8_t)~LM51772_MFR_SPECIFIC_D9_SEL_ISET_PIN;
    }

    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) {
        return osError;
    }

    if (modify(LM51772_REG_MFR_SPECIFIC_D9, mask, buf) == osOK) {
        status                    = osOK;
        lm_drv.is_ext_curr_lim_en = is_enabled;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return status;
}

RegulatorDrvOutMode regulator_drv_mode_get(void)
{
    RegulatorDrvOutMode val = REGULATOR_DRV_OUT_MODE_OFF;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.mode;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

bool regulator_drv_calib_is_write_prot_get(void)
{
    bool val = true;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.calib_const_is_write_prot;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_calib_is_write_prot_set(bool state)
{
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) return osError;
#ifdef BENCH_10R_SCPI
    // SCPI stages the two coefficients separately. Apply them together only
    // when relocking the calibration at the isolated 500 mA idle point.
    bool refresh = state && !lm_drv.calib_const_is_write_prot && lm_drv.is_init &&
                   !lm_drv.is_drv1_en && lm_drv.is_ext_curr_lim_en &&
                   lm_drv.i_target_ma == 500 && lm_drv.v_target_mv == 5000 &&
                   !lm51772_output_get() && bench_pins(false, true) &&
                   lm_drv.calib_const.val.i_slope >= 0.97F &&
                   lm_drv.calib_const.val.i_slope <= 1.F &&
                   lm_drv.calib_const.val.i_offset >= -9.F &&
                   lm_drv.calib_const.val.i_offset <= 25.F;
#endif
    lm_drv.calib_const_is_write_prot = state;
    osMutexRelease(lm_drv.mutex);
#ifdef BENCH_10R_SCPI
    if (refresh) return regulator_drv_ilim_set(500);
#endif
    return osOK;
}

osStatus_t regulator_drv_calib_v_slope_set(float val)
{
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        if (lm_drv.calib_const_is_write_prot == false) {
            lm_drv.calib_const.val.v_slope = val;
        }
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return osOK;
}

float regulator_drv_calib_v_slope_get(void)
{
    float val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.calib_const.val.v_slope;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_calib_v_offset_set(float val)
{
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        if (lm_drv.calib_const_is_write_prot == false) {
            lm_drv.calib_const.val.v_offset = val;
        }
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return osOK;
}

float regulator_drv_calib_v_offset_get(void)
{
    float val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.calib_const.val.v_offset;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_calib_low_set(bool slope, float value)
{
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) return osError;
    osStatus_t status = osError;
    if (!lm_drv.calib_const_is_write_prot && !lm51772_output_get() &&
        !changing_divider) {
        if (slope && value >= 0.8F && value <= 1.2F) {
            lm_drv.calib_const.val.low_slope = value;
            status = osOK;
        } else if (!slope && value >= -500.F && value <= 500.F) {
            lm_drv.calib_const.val.low_offset = value;
            status = osOK;
        }
    }
    osMutexRelease(lm_drv.mutex);
    return status;
}

float regulator_drv_calib_low_get(bool slope)
{
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) != osOK) return 0.F;
    float value = slope ? lm_drv.calib_const.val.low_slope : lm_drv.calib_const.val.low_offset;
    osMutexRelease(lm_drv.mutex);
    return value;
}

osStatus_t regulator_drv_calib_i_slope_set(float val)
{
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        if (lm_drv.calib_const_is_write_prot == false) {
            lm_drv.calib_const.val.i_slope = val;
        }
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return osOK;
}

float regulator_drv_calib_i_slope_get(void)
{
    float val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.calib_const.val.i_slope;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_calib_i_offset_set(float val)
{
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        if (lm_drv.calib_const_is_write_prot == false) {
            lm_drv.calib_const.val.i_offset = val;
        }
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return osOK;
}

float regulator_drv_calib_i_offset_get(void)
{
    float val = 0;
    // Acquire driver mutex
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        val = lm_drv.calib_const.val.i_offset;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
    return val;
}

osStatus_t regulator_drv_calib_store(void)
{
    if (lm_drv.calib_const_is_write_prot == false) {
        return calib_const_store(&lm_drv.calib_const);
    }

    return osError;
}

static osStatus_t read(uint8_t reg, uint8_t* val)
{
    osStatus_t status = osOK;

    // I2C bus mutex acquire
    if (osMutexAcquire(i2c_bus1.mutex, osWaitForever) != osOK) {
        return osError;
    }

    // Process reading
    if (lm51772_read(i2c_bus1.hi2c, reg, val) == false) {
        status = osError;
    }
    else if (osSemaphoreAcquire(
                 i2c_bus1.ready_sem, REGULATOR_RXTX_TIMEOUT_MS
             ) != osOK) {
        // Wait for semaphore - reading done
        status = osError;
    }

    // I2C bus mutex release
    osMutexRelease(i2c_bus1.mutex);
    return status;
}

static osStatus_t write(uint8_t reg, uint8_t* val)
{
    osStatus_t status = osOK;

    // I2C bus mutex acquire
    if (osMutexAcquire(i2c_bus1.mutex, osWaitForever) != osOK) {
        return osError;
    }

    // Process writing
    if (lm51772_write(i2c_bus1.hi2c, reg, val) == false) {
        status = osError;
    }
    else if (osSemaphoreAcquire(
                 i2c_bus1.ready_sem, REGULATOR_RXTX_TIMEOUT_MS
             ) != osOK) {
        // Wait for semaphore - writing done
        status = osError;
    }

    // I2C bus mutex release
    osMutexRelease(i2c_bus1.mutex);
    return status;
}

static osStatus_t modify(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t current;
    if (read(reg, &current) != osOK) {
        return osError;
    }

    current &= ~mask;
    current |= (val & mask);

    return write(reg, &current);
}

static uint32_t constrain(uint32_t val, uint32_t val_min, uint32_t val_max)
{
    if (val > val_max) {
        return val_max;
    }

    if (val < val_min) {
        return val_min;
    }

    return val;
}

// Clamp a post-calibration float into [val_min, val_max] before it is cast to
// uint32_t. Calibration slope/offset come from user-supplied SCPI values and
// are not range-checked there, so NaN/Inf/negative/overflowing results must
// be caught here, ahead of the raw register write.
static uint32_t constrain_f(float val, uint32_t val_min, uint32_t val_max)
{
    if (!isfinite(val) || val <= (float)val_min) {
        return val_min;
    }

    if (val >= (float)val_max) {
        return val_max;
    }

    return (uint32_t)val;
}
