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

#pragma once

#include <cmsis_os2.h>
#include <stdbool.h>

#ifdef Q10_COMMISSIONING
typedef enum {
    START_IDLE, START_DISCHARGE, START_RAMP, START_RUNNING, START_NO_PD,
    START_INTERLOCK, START_RESIDUAL, START_IO, START_TRACKING, START_CANCELLED
} StartPhase;
typedef struct {
    StartPhase phase;
    uint32_t command_mv, lm_status;
    int32_t terminal_mv;
} StartTrace;
StartTrace regulator_start_trace(void);
void regulator_start_poll(void);
bool regulator_uv_snapshot(uint32_t *values);
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
typedef struct {
    uint32_t phase, delay_us, dac_before, dac_after, status;
    int32_t before_mv, before_ma, after_mv, after_ma;
    // Keep the raw CC_OPERATION register distinct from STATUS_BYTE.OFF.
    uint32_t cv_mode, first_cc_status, first_cc_mode, last_cc_mode;
    int32_t first_cc_mv, first_cc_ma;
    uint32_t rise_delay_us, rise_mv, target_code, target_delay_us, sample_delay_us;
    uint32_t issue_delay_us, cc_seen_us;
    int32_t charge_max_ma, charge_pair_mv;
    uint32_t charge_read_us, cc_ready_us;
} BenchTrace;
#ifdef BENCH_80R
BenchTrace regulator_bench_trace(void);
#ifdef BENCH_SCPI
// Relative to the first rising VBUS read. The LM mode is read after the INA pair.
typedef struct {
    uint32_t pair_us;
    uint16_t mv;  // VBUS is unsigned and OVP can exceed 32.767 V.
    int16_t ma;
    uint16_t mode_lag_us;
    uint8_t mode, status;
} BenchSample;
bool regulator_bench_time_set(bool hold, uint32_t ms);
uint32_t regulator_bench_time_ms(bool hold);
uint32_t regulator_bench_count(void);
bool regulator_bench_sample(uint32_t index, BenchSample *out);
#endif
#ifdef BENCH_10R_SCPI
void regulator_bench_tick(void);
#endif
#ifdef BENCH_30R_SCPI
void regulator_bench_run(uint32_t generation, uint16_t mv, uint16_t ma);
#else
void regulator_bench_run(uint32_t generation);
#endif
#endif
#endif
#endif

/**
 * @brief Regulator driver output mode typedef.
 *
 */
typedef enum
{
    REGULATOR_DRV_OUT_MODE_OFF,
    REGULATOR_DRV_OUT_MODE_CC,
    REGULATOR_DRV_OUT_MODE_CV,
} RegulatorDrvOutMode;

/**
 * @brief Regulator callback prototype typedef.
 *
 */
typedef void (*RegulatorCb)(void);

/**
 * @brief Callback function container.
 *
 */
typedef struct
{
    RegulatorCb on_mode_change;
} RegulatorCallbacks;

/**
 * @brief Init regulator driver internals.
 *
 * @param callbacks Pointer to container of callback functions.
 * @return osStatus_t osOk - init done, osError - init fail.
 */
osStatus_t regulator_drv_init(RegulatorCallbacks* callbacks);

/**
 * @brief Reset internal states of regulator.
 *
 * @return osStatus_t osOk - reset done, osError - reset fail.
 */
osStatus_t regulator_drv_reset(void);

/**
 * @brief Base setup of regulator on power on.
 *
 * @param voltage_mv Initial Vout target in millivolts, applied before the
 * power stage is enabled so the converter soft-starts straight to it instead
 * of DVS-ramping to it afterwards.
 * @param current_ma Initial Ilim target in milliamperes.
 * @return osStatus_t osOk - setup done, osError - setup fail.
 */
osStatus_t regulator_drv_setup(uint32_t voltage_mv, uint32_t current_ma);

/**
 * @brief Set state of main output.
 *
 * @param is_enabled True - output is enabled, false - output is disabled.
 * @return osStatus_t osOk - set state done, osError - set state fail.
 */
osStatus_t regulator_drv_output_set(bool is_enabled);

/**
 * @brief Get state of main output.
 *
 * @return true Output is enabled.
 * @return false Output is disabled.
 */
bool regulator_drv_output_get(void);

/**
 * @brief Set value of Vout.
 *
 * @param voltage_mv Value of voltage in millivolts.
 * @return osStatus_t osOk - set state done, osError - set state fail.
 */
osStatus_t regulator_drv_vout_set(uint32_t voltage_mv);
// Last completed divider attempt, independent of later idle setpoint writes.
typedef struct {
    uint8_t stage;  // 0 none, 1 initial, 2 park, 3 stop, 4 select, 5 enable,
                    // 6 restart, 7 final, 8 status, 9 Q10, 10 complete
    uint8_t fault;  // 1 read, 2 write, 3 mismatch, 4 interlock, 5 delay, 6 setup, 7 Q10
    uint8_t reg, mask, expected, actual;
    uint8_t status_before; // Cached prior to transition
    uint16_t status_final; // 256 if not read
    uint32_t elapsed_ms;
} DividerTrace;

DividerTrace regulator_drv_trace(void);

uint32_t regulator_drv_divider(void);
void regulator_drv_timing(uint32_t *count, uint32_t *stop, uint32_t *select);

/**
 * @brief Get value of Vout.
 *
 * @return uint32_t Voltage in millivolts.
 */
uint32_t regulator_drv_vout_get(void);

/**
 * @brief Set value of Ilim.
 *
 * @param current_ma Value of current in millamperes.
 * @return osStatus_t osOk - set state done, osError - set state fail.
 */
osStatus_t regulator_drv_ilim_set(uint32_t current_ma);

/**
 * @brief Get value of Ilim.
 *
 * @return uint32_t Current in milliamperes.
 */
uint32_t regulator_drv_ilim_get(void);

/**
 * @brief Get max value of supported voltage to setup.
 *
 * @return uint32_t Voltage in millivolts.
 */
uint32_t regulator_drv_v_max_get(void);

/**
 * @brief Get min value of supported voltage to setup.
 *
 * @return uint32_t Voltage in millivolts.
 */
uint32_t regulator_drv_v_min_get(void);

/**
 * @brief Get max value of supported current to setup.
 *
 * @return uint32_t Current in milliamperes.
 */
uint32_t regulator_drv_i_max_get(void);

/**
 * @brief Get min value of supported current to setup.
 *
 * @return uint32_t Current in milliamperes.
 */
uint32_t regulator_drv_i_min_get(void);

/**
 * @brief Request for status from DC-DC driver and polling internal mode value
 * of output.
 *
 * @return osStatus_t osStatus_t osOk - polling done, osError - polling fail.
 */
osStatus_t regulator_drv_mode_poll(void);

/**
 * @brief Get value of driver output mode.
 *
 * @return RegulatorDrvOutMode Mode value.
 */
RegulatorDrvOutMode regulator_drv_mode_get(void);

/**
 * @brief Set external current limit mode.
 *
 * @param is_enabled True - external mode enabled (control via DAC), False -
 * external mode disabled (control via LM registers val).
 * @return osStatus_t osOk - set state done, osError - set state fail.
 */
osStatus_t regulator_drv_ext_cur_lim_set(bool is_enabled);

/**
 * @brief Set PCM window low threshold.
 *
 * @param val New value of PCM window.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_pcm_set(uint8_t val);

/**
 * @brief Sets the positive and negative Vo slew rate for DVS.
 *
 * @param val New value of SRAMP.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_sramp_set(uint8_t val);

/**
 * @brief Enables the cable drop compensation.
 *
 * @param is_enabled True - enable CDC, False - disable.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_cdc_en_set(bool is_enabled);

/**
 * @brief Selects the Gain for the CDC voltage (1V) with respect to Vout.
 *
 * @param val New value of CDC_GAIN.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_cdc_gain_set(uint8_t val);

/**
 * @brief Clear faults command.
 *
 * @return osStatus_t osOk - command done, osError - command fail.
 */
osStatus_t regulator_drv_clear_faults(void);

/**
 * @brief Get latched status byte, read on poll state
 *
 */
uint8_t regulator_drv_status_get(void);

/**
 * @brief Set power stage.
 *
 * @param is_enabled True - conversion (power stage) enabled, False - conversion
 * disabled.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_conv_en_set(bool is_enabled);

/**
 * @brief Getter for calibration mode state.
 *
 * @return true Calibration mode ON.
 * @return false Calibration mode OFF.
 */
bool regulator_drv_calib_is_write_prot_get(void);

/**
 * @brief Setter for calibration mode state.
 *
 * @param state true - calibration mode ON, false - calibration mode OFF.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_is_write_prot_set(bool state);

/**
 * @brief Setter for voltage slope.
 *
 * @param val Value of calibration const.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_v_slope_set(float val);
osStatus_t regulator_drv_calib_low_set(bool slope, float value);
float regulator_drv_calib_low_get(bool slope);

/**
 * @brief Getter for voltage slope.
 *
 * @return float Value of calibration const.
 */
float regulator_drv_calib_v_slope_get(void);

/**
 * @brief Setter for voltage offset.
 *
 * @param val Value of calibration const.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_v_offset_set(float val);

/**
 * @brief Getter for voltage offset.
 *
 * @return float Value of calibration const.
 */
float regulator_drv_calib_v_offset_get(void);

/**
 * @brief Setter for current slope.
 *
 * @param val Value of calibration const.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_i_slope_set(float val);

/**
 * @brief Getter for current slope.
 *
 * @return float Value of calibration const.
 */
float regulator_drv_calib_i_slope_get(void);

/**
 * @brief Setter for current offset.
 *
 * @param val Value of calibration const.
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_i_offset_set(float val);

/**
 * @brief Getter for current offset.
 *
 * @return float Value of calibration const.
 */
float regulator_drv_calib_i_offset_get(void);

/**
 * @brief Store all calibration consts in memory.
 *
 * @return osStatus_t osOk - setting done, osError - setting fail.
 */
osStatus_t regulator_drv_calib_store(void);

osStatus_t regulator_drv_output_set_generation(bool enabled,uint32_t generation);
