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

#include "regulator_task.h"

#include "regulator.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "sys_status/sys_status.h"

#include "storage/preset.h"

#include <cmsis_os2.h>
#if defined(Q10_CONTINUOUS) && !defined(BENCH_HOST)
#include "stm32g0xx.h"
#endif

#define REGULATOR_QUEUE_READ_TIMEOUT      (100)
#define REGULATOR_QUEUE_SIZE              (5U)
#define REGULATOR_DEFAULT_MEM_CELL_RECALL (1U)

typedef enum
{
    REGULATOR_CMD_INIT,
    REGULATOR_CMD_DEINIT,
    REGULATOR_CMD_SET_OUT_EN,
#ifdef Q10_CONTINUOUS
    REGULATOR_CMD_SCPI_RESET,
#endif
#ifdef BENCH_80R
    REGULATOR_CMD_BENCH,
#endif
    REGULATOR_CMD_SET_V,
    REGULATOR_CMD_SET_I,
    REGULATOR_CMD_PRESET_RECALL,
    REGULATOR_CMD_PRESET_STORE,
    REGULATOR_CMD_V_SLOPE_SET,
    REGULATOR_CMD_V_OFFSET_SET,
    REGULATOR_CMD_LOW_SLOPE_SET,
    REGULATOR_CMD_LOW_OFFSET_SET,
    REGULATOR_CMD_I_SLOPE_SET,
    REGULATOR_CMD_I_OFFSET_SET,
    REGULATOR_CMD_CALIB_CONST_WP_SET,
    REGULATOR_CMD_CALIB_CONST_STORE,
} RegulatorCmd;

typedef struct
{
    RegulatorCmd cmd;
    uint32_t output_generation;

    union
    {
        uint32_t u;
        float    f;
#ifdef BENCH_30R_SCPI
        struct { uint16_t mv, ma; } cc;
#endif
    } value;
} RegulatorQueueMessage;

typedef enum
{
    REGULATOR_STATE_CHECK_QUEUE,
    REGULATOR_STATE_POLL_DRV,
    REGULATOR_STATE_ERR,
} RegulatorState;

static osMessageQueueId_t regulator_q;
static RegulatorState     fsm_state;

#ifdef Q10_CONTINUOUS
// One SCPI producer. A reset is a single regulator transaction, not three
// independently droppable queue messages. Reject ON until it succeeds.
enum { RESET_OK, RESET_PENDING, RESET_FAILED };
static uint32_t reset_state;

static uint32_t reset_status(void)
{
    return __atomic_load_n(&reset_state, __ATOMIC_ACQUIRE);
}

static void reset_finish(bool ok)
{
    __atomic_store_n(&reset_state, ok ? RESET_OK : RESET_FAILED, __ATOMIC_RELEASE);
}

static bool submit_reset(void)
{
    if (reset_status() == RESET_PENDING) {
        lm51772_output_cancel();
        return false;
    }
    __atomic_store_n(&reset_state, RESET_PENDING, __ATOMIC_RELEASE);
    lm51772_output_cancel();
    RegulatorQueueMessage msg = {.cmd = REGULATOR_CMD_SCPI_RESET};
    if (regulator_q && osMessageQueuePut(regulator_q, &msg, 0U, 0U) == osOK)
        return true;
    reset_finish(false);
    return false;
}

bool regulator_scpi_reset(void)
{
    if (!submit_reset()) return false;
    // The USB task can yield while the worker stops conversion and selects
    // DIV10. Do not acknowledge *RST before the new setpoints are readable.
    const uint32_t start = osKernelGetTickCount();
    while (reset_status() == RESET_PENDING) {
        if (osKernelGetTickCount() - start >= osKernelGetTickFreq() ||
            osDelay(1) != osOK) return false;
    }
    return reset_status() == RESET_OK;
}

static bool apply_reset(void)
{
    // No CLEAR_FAULTS, protection rearm, EEPROM write or preset recall.
    const uint32_t mv = regulator_drv_v_min_get();
    const uint32_t ma = regulator_drv_i_min_get();
    return regulator_drv_output_set(false) == osOK &&
           !lm51772_output_get() && regulator_drv_divider() != 0 &&
           regulator_drv_ilim_set(ma) == osOK &&
           regulator_drv_vout_set(mv) == osOK &&
           regulator_drv_ilim_get() == ma && regulator_drv_vout_get() == mv &&
           !lm51772_output_get();
}

static bool enqueue_on(uint32_t generation)
{
    if (reset_status() != RESET_OK || !regulator_q) return false;
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_SET_OUT_EN, .value.u = 1,
        .output_generation = generation
    };
    return osMessageQueuePut(regulator_q, &msg, 0U, 0U) == osOK;
}

bool regulator_scpi_enable(void)
{
    return enqueue_on(lm51772_output_generation());
}
#endif

// Private prototypes
static void regulator_fsm_check_queue(void);
static void regulator_fsm_poll_drv(void);
static void regulator_fsm_err(void);
static void regulator_on_mode_change_cb(void);

void regulator_app_task(void* argument)
{
    (void)argument;

    // Init task queue
    regulator_q = osMessageQueueNew(
        REGULATOR_QUEUE_SIZE, sizeof(RegulatorQueueMessage), NULL
    );

    // Init driver instance
    RegulatorCallbacks callbacks = {
        .on_mode_change = regulator_on_mode_change_cb,
    };
    regulator_drv_init(&callbacks);

    // Init storage of presets
    preset_init();

    // Init FSM
    fsm_state = REGULATOR_STATE_CHECK_QUEUE;

    while (true) {
        switch (fsm_state) {
            case REGULATOR_STATE_CHECK_QUEUE: {
                regulator_fsm_check_queue();
                break;
            }

            case REGULATOR_STATE_POLL_DRV: {
                regulator_fsm_poll_drv();
                break;
            }

            case REGULATOR_STATE_ERR: {
                regulator_fsm_err();
                break;
            }
            default: break;
        }
    }
}

void regulator_init(void)
{
    lm51772_output_cancel();
    RegulatorQueueMessage msg = {.cmd = REGULATOR_CMD_INIT, .value.u = 0};
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

void regulator_deinit(void)
{
    lm51772_output_cancel();
    RegulatorQueueMessage msg = {.cmd = REGULATOR_CMD_DEINIT, .value.u = 0};
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

void regulator_v_set(uint32_t val_mv)
{
    RegulatorQueueMessage msg = {.cmd = REGULATOR_CMD_SET_V, .value.u = val_mv};
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

void regulator_preset_recall(uint8_t preset_id)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_PRESET_RECALL, .value.u = preset_id
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

void regulator_preset_store(uint8_t preset_id)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_PRESET_STORE, .value.u = preset_id
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

uint32_t regulator_v_get(void)
{
    return regulator_drv_vout_get();
}

uint32_t regulator_v_max_get(void)
{
    return regulator_drv_v_max_get();
}

uint32_t regulator_v_min_get(void)
{
    return regulator_drv_v_min_get();
}

uint8_t regulator_status_get(void)
{
    return regulator_drv_status_get();
}

uint8_t regulator_status_clear(void)
{
    return regulator_drv_clear_faults();
}

void regulator_i_set(uint32_t val_ma)
{
    RegulatorQueueMessage msg = {.cmd = REGULATOR_CMD_SET_I, .value.u = val_ma};
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

uint32_t regulator_i_get(void)
{
    return regulator_drv_ilim_get();
}

uint32_t regulator_i_max_get(void)
{
    return regulator_drv_i_max_get();
}

uint32_t regulator_i_min_get(void)
{
    return regulator_drv_i_min_get();
}

#ifdef BENCH_30R_SCPI
#include "config/bench_limits.h"
// A single outstanding ON, including queue time and the return to OFF.
static bool bench_busy;
#ifndef BENCH_HOST
#include "stm32g0xx.h"
#endif
static bool bench_try_claim(void)
{
#ifndef BENCH_HOST
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
#endif
    bool idle = !__atomic_load_n(&bench_busy, __ATOMIC_ACQUIRE);
    if (idle) __atomic_store_n(&bench_busy, true, __ATOMIC_RELEASE);
#ifndef BENCH_HOST
    __set_PRIMASK(mask);
#endif
    return idle;
}

bool regulator_bench_busy(void)
{
    return __atomic_load_n(&bench_busy, __ATOMIC_ACQUIRE);
}

#ifdef BENCH_SCPI
static uint32_t wait_ms = 400, hold_ms = 440;

uint32_t regulator_bench_time_ms(bool hold)
{
    return hold ? hold_ms : wait_ms;
}

bool regulator_bench_time_set(bool hold, uint32_t ms)
{
    // Same ownership as a queued start. No timing changes during a pulse.
    if (!bench_try_claim()) return false;
    bool ok = !lm51772_output_get() && ms >= 1 && ms <= (hold ? 1000U : 2000U);
    if (ok) {
        if (hold) hold_ms = ms;
        else wait_ms = ms;
    }
    __atomic_store_n(&bench_busy, false, __ATOMIC_RELEASE);
    return ok;
}
#endif

bool regulator_bench_request(uint16_t mv, uint16_t ma)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_BENCH, .value.cc = {mv, ma},
        .output_generation = lm51772_output_generation()
    };
    if (!regulator_q || lm51772_output_get() ||
#if defined(BENCH_10R_SCPI) && !defined(BENCH_SCPI)
        !bench_step_allowed(ma) || mv != bench_command_mv(ma) ||
#else
        ma < BENCH_MIN_SET_MA || ma > BENCH_MAX_SET_MA ||
#endif
        mv < BENCH_MIN_SET_MV || mv > BENCH_MAX_SET_MV || mv % 20U ||
        !bench_try_claim()) return false;
    if (osMessageQueuePut(regulator_q, &msg, 0U, 0U) == osOK) return true;
    __atomic_store_n(&bench_busy, false, __ATOMIC_RELEASE);
    return false;
}
#elif defined(BENCH_80R)
bool regulator_bench_request(void)
{
    if (!regulator_q || lm51772_output_get()) return false;
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_BENCH,
        .output_generation = lm51772_output_generation()
    };
    return osMessageQueuePut(regulator_q, &msg, 0U, 0U) == osOK;
}
#endif

void regulator_output_set(bool val)
{
    regulator_output_set_generation(val, lm51772_output_generation());
}

void regulator_output_set_generation(bool val, uint32_t generation)
{
#ifdef Q10_CONTINUOUS
    if (val) {
        (void)enqueue_on(generation);
        return;
    }
#endif
    if (!val) lm51772_output_cancel();
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_SET_OUT_EN, .value.u = val,
        .output_generation = generation
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

bool regulator_output_get(void)
{
    return regulator_drv_output_get();
}

void regulator_output_toggle(void)
{
    regulator_output_set(!regulator_drv_output_get());
}

bool regulator_calib_wp_get(void)
{
    return regulator_drv_calib_is_write_prot_get();
}

void regulator_calib_wp_set(bool state)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_CALIB_CONST_WP_SET, .value.u = state
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

void regulator_calib_v_slope_set(float val)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_V_SLOPE_SET, .value.f = val
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

float regulator_calib_v_slope_get(void)
{
    return regulator_drv_calib_v_slope_get();
}

void regulator_calib_v_offset_set(float val)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_V_OFFSET_SET, .value.f = val
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

float regulator_calib_v_offset_get(void)
{
    return regulator_drv_calib_v_offset_get();
}

void regulator_calib_i_slope_set(float val)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_I_SLOPE_SET, .value.f = val
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

float regulator_calib_i_slope_get(void)
{
    return regulator_drv_calib_i_slope_get();
}

void regulator_calib_i_offset_set(float val)
{
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_I_OFFSET_SET, .value.f = val
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

float regulator_calib_i_offset_get(void)
{
    return regulator_drv_calib_i_offset_get();
}

static volatile bool calibration_stored;

bool regulator_calib_store_verified(void)
{
    return calibration_stored;
}

bool regulator_calib_low_set(bool slope, float value)
{
    if (regulator_calib_wp_get() || regulator_output_get()) return false;
    RegulatorQueueMessage msg = {
        .cmd = slope ? REGULATOR_CMD_LOW_SLOPE_SET : REGULATOR_CMD_LOW_OFFSET_SET,
        .value.f = value
    };
    return osMessageQueuePut(regulator_q, &msg, 0U, 0U) == osOK;
}

float regulator_calib_low_get(bool slope)
{
    return regulator_drv_calib_low_get(slope);
}

void regulator_calib_store(void)
{
    calibration_stored = false;
    RegulatorQueueMessage msg = {
        .cmd = REGULATOR_CMD_CALIB_CONST_STORE, .value.u = 0
    };
    osMessageQueuePut(regulator_q, &msg, 0U, 0U);
}

// FSM states
static void regulator_fsm_check_queue(void)
{
    RegulatorQueueMessage msg;
    osStatus_t            status = osMessageQueueGet(
        regulator_q, &msg, NULL, REGULATOR_QUEUE_READ_TIMEOUT
    );
    if (status == osOK) {
        switch (msg.cmd) {
            case REGULATOR_CMD_INIT: {
                // Soft start delay
                osDelay(500);

#ifdef Q10_COMMISSIONING
                // Never recall an unknown high voltage/current during repair.
                Preset_t preset = {0};
                preset.cell.v_out = 5000;
                preset.cell.i_out = 500;
#else
                // Recall preset upfront so setup can soft-start straight to
                // its targets instead of DVS-ramping to them right after the
                // power stage is enabled
                Preset_t preset;
                preset_read(&preset, REGULATOR_DEFAULT_MEM_CELL_RECALL);

#endif
                // Default setup of DC-DC regulator
                if (regulator_drv_setup(preset.cell.v_out, preset.cell.i_out) ==
                    osOK) {
                    // Drop own queue
#ifdef Q10_CONTINUOUS
                    // Fail a pending reset before discarding its queue entry.
                    // No new submission may race the flush.
#ifndef BENCH_HOST
                    int32_t lock = osKernelLock();
#endif
                    if (reset_status() == RESET_PENDING) reset_finish(false);
#endif
                    osMessageQueueReset(regulator_q);
#if defined(Q10_CONTINUOUS) && !defined(BENCH_HOST)
                    if (lock >= 0) osKernelRestoreLock(lock);
#endif
                    sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_OK);
                }
                break;
            }
            case REGULATOR_CMD_DEINIT: {
                // Drop instance
                regulator_drv_reset();
                // Status update
                sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_OFF);
                break;
            }
#ifdef BENCH_80R
            case REGULATOR_CMD_BENCH:
#ifdef BENCH_30R_SCPI
                if (msg.output_generation == lm51772_output_generation())
                    regulator_bench_run(msg.output_generation, msg.value.cc.mv, msg.value.cc.ma);
                __atomic_store_n(&bench_busy, false, __ATOMIC_RELEASE);
#else
                if (msg.output_generation == lm51772_output_generation())
                    regulator_bench_run(msg.output_generation);
#endif
                break;
#endif
#ifdef Q10_CONTINUOUS
            case REGULATOR_CMD_SCPI_RESET: {
                if (reset_status() != RESET_PENDING) break;
                bool ok = apply_reset();
                sys_status_set(SYS_STATUS_SRC_REGULATOR,
                               ok ? SYS_STATUS_OFF : SYS_STATUS_FAULT);
                reset_finish(ok);
                break;
            }
#endif
            case REGULATOR_CMD_SET_OUT_EN: {
                // Faults inhibit ON only. OFF must always reach PB14.
#ifdef Q10_CONTINUOUS
                if (msg.value.u && reset_status() != RESET_OK) break;
#endif
                if (!msg.value.u ||
                    (msg.output_generation == lm51772_output_generation() &&
                     sys_status_get(SYS_STATUS_SRC_MONITOR) != SYS_STATUS_FAULT)) {
                    if (regulator_drv_output_set_generation((bool)msg.value.u,msg.output_generation) == osOK &&
                        !msg.value.u) {
                        sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_OFF);
                    }
                }
                break;
            };
            case REGULATOR_CMD_SET_V: {
                if (regulator_drv_vout_set(msg.value.u) != osOK) {
                    sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_FAULT);
                }
                break;
            }
            case REGULATOR_CMD_SET_I: {
                regulator_drv_ilim_set(msg.value.u);
                break;
            }
            case REGULATOR_CMD_PRESET_RECALL: {
                Preset_t preset;
                preset_read(&preset, msg.value.u);
                // Update regulator
#ifdef Q10_CONTINUOUS
                // Finish here: expanding an earlier recall into two new
                // messages could place them after a queued *RST.
                if (regulator_drv_vout_set(preset.cell.v_out) != osOK ||
                    regulator_drv_ilim_set(preset.cell.i_out) != osOK)
                    sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_FAULT);
#else
                regulator_v_set(preset.cell.v_out);
                regulator_i_set(preset.cell.i_out);
#endif
                break;
            }
            case REGULATOR_CMD_PRESET_STORE: {
                Preset_t preset;
                preset.cell.v_out = regulator_drv_vout_get();
                preset.cell.i_out = regulator_drv_ilim_get();
                preset_write(&preset, msg.value.u);
                break;
            }
            case REGULATOR_CMD_V_SLOPE_SET: {
                regulator_drv_calib_v_slope_set(msg.value.f);
                break;
            }
            case REGULATOR_CMD_V_OFFSET_SET: {
                regulator_drv_calib_v_offset_set(msg.value.f);
                break;
            }
            case REGULATOR_CMD_LOW_SLOPE_SET:
            case REGULATOR_CMD_LOW_OFFSET_SET:
                regulator_drv_calib_low_set(msg.cmd == REGULATOR_CMD_LOW_SLOPE_SET,
                                            msg.value.f);
                break;
            case REGULATOR_CMD_I_SLOPE_SET: {
                regulator_drv_calib_i_slope_set(msg.value.f);
                break;
            }
            case REGULATOR_CMD_I_OFFSET_SET: {
                regulator_drv_calib_i_offset_set(msg.value.f);
                break;
            }
            case REGULATOR_CMD_CALIB_CONST_STORE: {
                calibration_stored = regulator_drv_calib_store() == osOK;
                break;
            }
            case REGULATOR_CMD_CALIB_CONST_WP_SET: {
                if (!msg.value.u) calibration_stored = false;
                regulator_drv_calib_is_write_prot_set((bool)msg.value.u);
                break;
            }
            default: break;
        }

        fsm_state = REGULATOR_STATE_POLL_DRV;
    }
    else if (status == osErrorTimeout) {
        // Empty queue
        fsm_state = REGULATOR_STATE_POLL_DRV;
    }
    else {
        // Any error
        fsm_state = REGULATOR_STATE_ERR;
    }
}

static void regulator_fsm_poll_drv(void)
{
#ifdef Q10_COMMISSIONING
    // Also cover a hardware ALERT or an OFF dropped by a full queue.
    regulator_start_poll();
#endif
    // No power-off flag
    // Poll status register from DC-DC driver
    if (regulator_drv_mode_poll() == osError) {
        fsm_state = REGULATOR_STATE_ERR;
        return;
    }

    fsm_state = REGULATOR_STATE_CHECK_QUEUE;
}

static void regulator_fsm_err(void)
{
    regulator_drv_output_set(false);
    sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_FAULT);
    fsm_state = REGULATOR_STATE_CHECK_QUEUE;
}

// Callbacks
#ifdef Q10_CONTINUOUS
// Keep libscpi confined to the USB task. Accumulate edges observed by the
// regulator even if the host never reads COND between mode changes.
static uint32_t question_state(uint32_t next, uint32_t *rising)
{
    static uint32_t current = 3, events;
#ifndef BENCH_HOST
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
#endif
    // On a query use the last mode reported by the worker, unless PB14
    // has already been deasserted by an asynchronous OFF or protection.
    if (rising) next = current;
    if (!lm51772_output_get()) next = 3U;
    events |= next & ~current;
    current = next;
    if (rising) {
        *rising = events;
        events = 0;
    }
    const uint32_t result = current;
#ifndef BENCH_HOST
    __set_PRIMASK(mask);
#endif
    return result;
}

uint32_t regulator_questionable(uint32_t *rising)
{
    return question_state(3U, rising);
}
#endif

static void regulator_on_mode_change_cb(void)
{
    // Update system status state
    RegulatorDrvOutMode mode = regulator_drv_mode_get();
#ifdef Q10_CONTINUOUS
    question_state(mode == REGULATOR_DRV_OUT_MODE_CC ? 1U :
                   mode == REGULATOR_DRV_OUT_MODE_CV ? 2U : 3U, NULL);
#endif
    switch (mode) {
        case REGULATOR_DRV_OUT_MODE_OFF: {
            sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_OFF);
            break;
        }
        case REGULATOR_DRV_OUT_MODE_CC: {
            sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_CC);
            break;
        }
        case REGULATOR_DRV_OUT_MODE_CV: {
            sys_status_set(SYS_STATUS_SRC_REGULATOR, SYS_STATUS_CV);
            break;
        }
        default: break;
    }
}
