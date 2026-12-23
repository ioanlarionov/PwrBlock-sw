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
#endif

#include <math.h>
#include "sys_status/sys_status.h"

#include "middleware/i2c_mgr/i2c_mgr.h"

#include "bsp/drivers/dac/dac.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "bsp/drivers/lm51772/lm51772_conf.h"

#include "storage/calib_const.h"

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

    do {
        lm51772_output_set(false);
        lm51772_off();
        lm_drv.is_init = false;
        lm_drv.voltage_config_valid = false;
        // Q9 bypasses R125. Keep the 20 mOhm path selected at all times.
        lm51772_shunt_fixed_20mohm_init();

        if (input_voltage_protection_setup() != osOK) break;

        if (regulator_drv_clear_faults() != osOK) {
            status = osError;
            break;
        }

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

        // Use cable drop compensation on the fixed 20 mOhm shunt.
        if (regulator_drv_cdc_en_set(true) != osOK) {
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
        lm_drv.is_init = true;
    }
    else {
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
    uint8_t buf;
    return read(LM51772_REG_CLEAR_FAULTS, &buf);
}

osStatus_t regulator_drv_conv_en_set(bool is_enabled)
{
    uint8_t    buf;
    uint8_t    mask   = LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk;
    osStatus_t status = osError;

    if (is_enabled == true) {
        buf = LM51772_MFR_SPECIFIC_D0_CONV_EN;
    }
    else {
        buf = (uint8_t)~LM51772_MFR_SPECIFIC_D0_CONV_EN;
    }

    if (modify(LM51772_REG_MFR_SPECIFIC_D0, mask, buf) == osOK) {
        status = osOK;
    }

    return status;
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
        return cold_start(generation);
    }
    if (lm_drv.is_init && !stop_stage()) {
        invalidate_stage();
        start_trace.phase = START_IO;
        osMutexRelease(lm_drv.mutex);
        return osError;
    }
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

extern volatile uint32_t diagnostic_pd_contracts, diagnostic_pd_losses;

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
// NOT a measurement of the source side. Only for attended, unloaded tests.
#define START_DISCHARGE_MS 2600U
#define START_SAMPLE_MS     110U  // two complete INA windows including tolerance
#define START_ZERO_MV        50
#define START_TRACK_MV      200
#define START_STEP_MV       100U
#define START_STEP_MS         5U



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
    return regulator_drv_conv_en_set(false) == osOK &&
           matches(LM51772_REG_MFR_SPECIFIC_D0, 1, 0);
}

static void invalidate_stage(void)
{
    lm51772_output_cancel();
    lm51772_off();
    lm_drv.is_init = false;
    lm_drv.voltage_config_valid = false;
    lm_drv.is_drv1_en = false;
}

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
           matches(LM51772_REG_USB_PD_CONTROL_0, LM51772_USB_PD_CONTROL_0_FORCE_DISCH_Msk, 0);
}

static bool start_sample(StartTrace *s, int32_t expected)
{
    int32_t mv;
    if (!monitor_start_vbus(&mv)) return false;
    s->terminal_mv = mv;
    const int32_t limit = expected ? START_TRACK_MV : START_ZERO_MV;
    return mv >= expected - limit && mv <= expected + limit;
}

static osStatus_t cold_start(uint32_t generation)
{
    // Only the regulator worker can start or reconfigure the converter.
    // Keep its mutex free: button OFF, telemetry and alert processing must run.
    const DividerTransition t = {.generation = generation,
        .contracts = diagnostic_pd_contracts, .losses = diagnostic_pd_losses};
    const uint32_t step = lm_drv.is_hiv_mode ? 20U : 10U;
    const uint8_t d8 = lm_drv.is_hiv_mode ? 0xf0 : 0x70;
    const uint32_t final = lm_drv.v_calib_mv / step * step;
    StartTrace s = {.terminal_mv = INT32_MIN, .lm_status = 256};
    StartPhase fault = START_INTERLOCK;
    if (lm51772_output_get()) return osOK; // repeated ON is idempotent
    if (!t.contracts || sys_status_get(SYS_STATUS_SRC_PWR_IN) != SYS_STATUS_OK) {
        fault = START_NO_PD;
        goto fail;
    }
    if (!lm_drv.is_init || !lm_drv.voltage_config_valid ||
        !lm_drv.is_ext_curr_lim_en || final > PWRBLOCK_MAX_VOLTAGE_MV ||
        final < (lm_drv.is_hiv_mode ? 3300U : 1000U) || !start_allowed(&t, false))
        goto fail;

    publish_start(&s, START_DISCHARGE);
    fault = START_IO;
    if (!stop_stage() || !start_configuration(0, d8))
        goto fail;
    s.command_mv = final < DIVIDER_PARK_MV ? final : DIVIDER_PARK_MV;
    if (!write_code(s.command_mv / step)) goto fail;
    fault = START_INTERLOCK;
    if (!start_wait(&t, false, START_DISCHARGE_MS)) goto fail;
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

    // Assert the gate request BEFORE enabling conversion. With a P-channel
    // switch the pin state does not guarantee conduction at low source voltage.
    lm51772_output_set_guarded(true, generation);
    fault = START_RESIDUAL;
    if (!start_wait(&t, true, START_SAMPLE_MS) || !start_sample(&s, 0)) goto fail;
    publish_start(&s, START_RAMP);
    fault = START_IO;
    if (!start_configuration(0, d8) || !code_matches(s.command_mv / step) ||
        !start_status(&s, false) || !start_allowed(&t, true) ||
        regulator_drv_conv_en_set(true) != osOK || !start_configuration(1, d8))
        goto fail;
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
    lm_drv.is_drv1_en = true;
    publish_start(&s, START_RUNNING);
    return osOK;

fail:
    if (generation != lm51772_output_generation()) fault = START_CANCELLED;
    lm51772_output_cancel();
    lm_drv.is_drv1_en = false;
    if (lm_drv.is_init && !stop_stage()) {
        invalidate_stage();
        fault = START_IO;
    }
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

static bool verify_stage(const DividerTransition *t, uint8_t d0, uint8_t d8, uint16_t code)
{
    return matches(LM51772_REG_MFR_SPECIFIC_D0, 0xff, d0) &&
           matches(LM51772_REG_MFR_SPECIFIC_D8, 0xff, d8) && code_matches(code) &&
           matches(LM51772_REG_MFR_SPECIFIC_D3, 0xc0, 0x80) &&
           matches(LM51772_REG_IVP_VOLTAGE, 0xff, REGULATOR_INPUT_IVP_CODE) &&
           matches(LM51772_REG_MFR_SPECIFIC_D9, 0x20, 0x20) && isolated(t);
}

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
    // Stop only through D0.CONV_EN. Pulling PB13 low also forces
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
    uint8_t d8 = 0, d0 = 0, check = 0;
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
        bool success = change_divider(high, code);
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
            if (read(LM51772_REG_MFR_SPECIFIC_D0, &d0) != osOK) break;
            uint8_t stopped = d0 & ~LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk;
            if (write(LM51772_REG_MFR_SPECIFIC_D0, &stopped) != osOK ||
                read(LM51772_REG_MFR_SPECIFIC_D0, &check) != osOK ||
                (check & LM51772_MFR_SPECIFIC_D0_CONV_EN_Msk)) break;
            d8 &= ~LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
            if (high) d8 |= LM51772_MFR_SPECIFIC_D8_SEL_FB_DIV20_Msk;
            if (write(LM51772_REG_MFR_SPECIFIC_D8, &d8) != osOK ||
                read(LM51772_REG_MFR_SPECIFIC_D8, &check) != osOK ||
                check != d8) break;
        }
        // TI section 7.3.8.2: rewrite VOUT_A after changing SEL_DIV20.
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
#ifdef Q10_COMMISSIONING
    if (status == osOK && restore && generation == lm51772_output_generation())
        return cold_start(generation);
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
        float dac_vout = LM51772_EXT_ILIM_FIXED_SHUNT_R * LM51772_EXT_ILIM_RATIO_COEFF *
                         (float)lm_drv.i_calib_ma / 1000.0F;
        dac_write(dac_vout);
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
    if (read_status == osOK) {
        RegulatorDrvOutMode new_mode;
        lm_drv.status_byte = val;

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
    if (osMutexAcquire(lm_drv.mutex, osWaitForever) == osOK) {
        lm_drv.calib_const_is_write_prot = state;
    }

    // Release driver mutex
    osMutexRelease(lm_drv.mutex);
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
