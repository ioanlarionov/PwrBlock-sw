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

#include "monitor_task.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "protection.h"

#include "regulator/regulator_task.h"

#include "bsp/drivers/exti/exti.h"
#include "bsp/drivers/ina229/ina229.h"

#include "sys_status/sys_status.h"

#include <cmsis_os2.h>

#define MONITOR_SHUNT_OHM         (0.030F)
#define MONITOR_SHUNT_MAX_CURRENT (5.0F)

#define MONITOR_SPI_TIMEOUT_MS   (100)
#define MONITOR_MUTEX_TIMEOUT_MS (5)
#define MONITOR_MEASURE_DELAY_MS (60)

typedef enum
{
    MONITOR_STATE_CHECK_ALERT,
    MONITOR_STATE_MEASURE,
} MonitorState;

typedef struct
{
    uint32_t vbus_mv;
    uint32_t vshunt_mv;
    int32_t  current_ma;
    uint32_t power_mw;
    uint32_t dietemp_mc;
} Monitor;

static Monitor      mon;
static MonitorState fsm_state;

static osMutexId_t monitor_io_mtx;
static void        sync_protection_status(void);

static void wait_conversion(void)
{
    /* The free-running ADC may be midway through an averaging window.
     * Two windows guarantee one entirely fresh result after threshold/clear:
     * 2 * 16 * (1052 + 1052 + 1052) us = 100.992 ms.
     * 110 ms includes the INA229 +/-1% oscillator tolerance and RTOS rounding.
     * This is recheck waiting, not an added delay in the ALERT interrupt path.
     */
    osDelay(110);
}

static osSemaphoreId_t monitor_sem;
static osMutexId_t     monitor_mtx;

// Private prototypes
static void fsm_check_alert(void);
static void fsm_measure(void);

static bool init(void);
static bool read(Ina229RegisterName reg, uint8_t* rx_data);
static bool write(Ina229RegisterName reg, uint8_t* tx_data);

static void spi_txrx_cplt_cb(void);

static void alert_set_cb(void);

void monitor_app_task(void* argument)
{
    (void)argument;

    monitor_sem = osSemaphoreNew(1, 0, NULL);
    monitor_mtx = osMutexNew(NULL);

    monitor_io_mtx = osMutexNew(NULL);
    exti_register_cb(EXTI_CONSUMER_INA229, NULL, alert_set_cb);
    lm51772_output_trip();
    osMutexAcquire(monitor_io_mtx, osWaitForever);
    if (!init())
        protection_io_fault();
    else {
        const ProtectionIo io = {read, write, wait_conversion};
        protection_init(&io);
    }
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);

    // Init FSM
    fsm_state = MONITOR_STATE_CHECK_ALERT;

    while (true) {
        switch (fsm_state) {
            case MONITOR_STATE_CHECK_ALERT: {
                fsm_check_alert();
                break;
            }
            case MONITOR_STATE_MEASURE: {
                fsm_measure();
                osDelay(MONITOR_MEASURE_DELAY_MS);
                break;
            }
            default: break;
        }
    }
}

uint32_t monitor_vsbus_get(void)
{
    uint32_t val = 0;
    if (osMutexAcquire(monitor_mtx, MONITOR_MUTEX_TIMEOUT_MS) == osOK) {
        val = mon.vbus_mv;
        osMutexRelease(monitor_mtx);
    }
    return val;
}

int32_t monitor_current_get(void)
{
    int32_t val = 0;
    if (osMutexAcquire(monitor_mtx, MONITOR_MUTEX_TIMEOUT_MS) == osOK) {
        val = mon.current_ma;
        osMutexRelease(monitor_mtx);
    }
    return val;
}

uint32_t monitor_vshunt_get(void)
{
    uint32_t val = 0;
    if (osMutexAcquire(monitor_mtx, MONITOR_MUTEX_TIMEOUT_MS) == osOK) {
        val = mon.vshunt_mv;
        osMutexRelease(monitor_mtx);
    }
    return val;
}

uint32_t monitor_power_get(void)
{
    uint32_t val = 0;
    if (osMutexAcquire(monitor_mtx, MONITOR_MUTEX_TIMEOUT_MS) == osOK) {
        val = mon.power_mw;
        osMutexRelease(monitor_mtx);
    }
    return val;
}

uint32_t monitor_dietemp_get(void)
{
    uint32_t val = 0;
    if (osMutexAcquire(monitor_mtx, MONITOR_MUTEX_TIMEOUT_MS) == osOK) {
        val = mon.dietemp_mc;
        osMutexRelease(monitor_mtx);
    }
    return val;
}

static bool lock_io(void)
{
    return monitor_io_mtx &&
           osMutexAcquire(monitor_io_mtx, osWaitForever) == osOK;
}

static void sync_protection_status(void)
{
    sys_status_set(
        SYS_STATUS_SRC_MONITOR,
        protection_faults() ? SYS_STATUS_FAULT : SYS_STATUS_OK
    );
}

bool monitor_start_vbus(int32_t *mv)
{
    uint8_t raw[3];
    if (!mv || !lock_io()) return false;
    protection_poll();
    bool ok = !protection_faults() && read(INA229_REG_VBUS, raw);
    if (ok) *mv = (int32_t)ina229_deserialize_vbus(raw);
    else if (!protection_faults()) protection_io_fault();
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    return ok;
}

#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
// Read VBUS immediately after enabling LM. The full comparator/config
// readback runs before conversion, again before PC13, and during the ramp.
bool monitor_bench_rise(int32_t *mv)
{
    uint8_t raw[3];
    if (!lock_io()) return false;
    bool ok = !protection_faults() && read(INA229_REG_VBUS, raw);
    if (ok) *mv = (int32_t)ina229_deserialize_vbus(raw);
    else if (!protection_faults()) protection_io_fault();
    osMutexRelease(monitor_io_mtx);
    return ok;
}

// Use fresh register reads under the protection lock, not the cached telemetry.
// protection_poll checks both signed limits and never acknowledges an active trip.
bool monitor_bench_pair(int32_t *mv, int32_t *ma, uint32_t expected_ocp_ma,
                        uint32_t expected_ovp_mv)
{
    uint8_t v[3], i[3];
    if (!lock_io()) return false;
    protection_poll();
    bool ok = !protection_faults() && protection_get(PROT_CURRENT) == expected_ocp_ma &&
              protection_get(PROT_VOLTAGE) == expected_ovp_mv;
    if (ok && (!read(INA229_REG_VBUS, v) || !read(INA229_REG_CURRENT, i))) {
        protection_io_fault();
        ok = false;
    }
    if (ok) {
        *mv = (int32_t)ina229_deserialize_vbus(v);
        *ma = (int32_t)(ina229_deserialize_current(i) * 1000.0F);
    }
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    return ok;
}
#endif

bool monitor_protection_set(ProtectionKind kind, uint32_t value)
{
    if (!lock_io()) return false;
    bool result = protection_set(kind, value);
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    return result;
}

uint32_t monitor_protection_get(ProtectionKind kind)
{
    if (!lock_io()) return 0;
    uint32_t result = protection_get(kind);
    osMutexRelease(monitor_io_mtx);
    return result;
}

double monitor_protection_effective(ProtectionKind kind)
{
    if (!lock_io()) return 0;
    double result = protection_effective(kind);
    osMutexRelease(monitor_io_mtx);
    return result;
}

uint32_t monitor_protection_faults(void)
{
    if (!lock_io()) return PROT_MONITOR;
    protection_poll();
    uint32_t result = protection_faults();
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    return result;
}

bool monitor_protection_clear(void)
{
    if (!lock_io()) return false;
    bool result = protection_clear();
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    return result;
}

static bool init(void)
{
    // Config internals of driver for correct calculation
    ina229_init(MONITOR_SHUNT_MAX_CURRENT, spi_txrx_cplt_cb);

    uint8_t ctrl[2];

    // Send soft-reset command
    ina229_serialize_rst(ctrl);
    if (write(INA229_REG_CONFIG, ctrl) == false) {
        return false;
    }

    // Wait for driver reset
    osDelay(20);

    // Adc config
    Ina229ADCcfg adc_cfg = {
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
        .avg    = INA229_ADC_AVG_1,
        .mode   = INA229_ADC_MODE_CONT_VBUS_VSUNT_DIETEMP,
        .vbusct = INA229_ADC_CONV_T_50_US,
        // VBUS 50 us, VSHUNT 1052 us, temperature 50 us, one sample.
        // The next VBUS conversion is about 1.152 ms later.
        .vshct  = INA229_ADC_CONV_T_1052_US,
        .vtct   = INA229_ADC_CONV_T_50_US,
#else
        .avg    = INA229_ADC_AVG_16,
        .mode   = INA229_ADC_MODE_CONT_VBUS_VSUNT_DIETEMP,
        .vbusct = INA229_ADC_CONV_T_1052_US,
        .vshct  = INA229_ADC_CONV_T_1052_US,
        .vtct   = INA229_ADC_CONV_T_1052_US,
#endif
    };
    ina229_serialize_adc_cfg(adc_cfg, ctrl);
    if (write(INA229_REG_ADC_CONFIG, ctrl) == false) {
        return false;
    }

    // Send SHUNT_CAL value
    ina229_serialize_shunt_cal(MONITOR_SHUNT_OHM, ctrl);
    if (write(INA229_REG_SHUNT_CAL, ctrl) == false) {
        return false;
    }

    return true;
}

static bool read(Ina229RegisterName reg, uint8_t* rx_data)
{
    while (osSemaphoreAcquire(monitor_sem, 0) == osOK) {}
    if (ina229_reg_read(reg, rx_data) == false) {
        // Fail on communication transaction start
        return false;
    }

    // Suspen current thread until semaphore ready: waiting spi transaction done
    if (osSemaphoreAcquire(monitor_sem, MONITOR_SPI_TIMEOUT_MS) != osOK) {
        // Fail on timeout
        ina229_abort();
        return false;
    }

    // If spi transaction done -> data ready at rx_data
    return true;
}

static bool write(Ina229RegisterName reg, uint8_t* tx_data)
{
    while (osSemaphoreAcquire(monitor_sem, 0) == osOK) {}
    if (ina229_reg_write(reg, tx_data) == false) {
        // Fail on communication transaction start
        return false;
    }

    if (osSemaphoreAcquire(monitor_sem, MONITOR_SPI_TIMEOUT_MS) != osOK) {
        // Fail on timeout
        ina229_abort();
        return false;
    }

    return true;
}

static void spi_txrx_cplt_cb(void)
{
    osSemaphoreRelease(monitor_sem);
}

static void fsm_check_alert(void)
{
    if (lock_io()) {
        protection_poll();
        sync_protection_status();
        osMutexRelease(monitor_io_mtx);
    }
    fsm_state = MONITOR_STATE_MEASURE;
}

static void fsm_measure(void)
{
    uint8_t raw_vshunt[3];
    uint8_t raw_vbus[3];
    uint8_t raw_curr[3];
    uint8_t raw_power[3];
    uint8_t raw_dietemp[2];

    if (!lock_io()) return;
    bool read_complete = true;
    read_complete &= read(INA229_REG_VBUS, raw_vbus);
    read_complete &= read(INA229_REG_VSHUNT, raw_vshunt);
    read_complete &= read(INA229_REG_CURRENT, raw_curr);
    read_complete &= read(INA229_REG_POWER, raw_power);
    read_complete &= read(INA229_REG_DIETEMP, raw_dietemp);

    if (read_complete) {
        osMutexAcquire(monitor_mtx, osWaitForever);

        mon.vbus_mv    = (uint32_t)ina229_deserialize_vbus(raw_vbus);
        mon.vshunt_mv  = (uint32_t)ina229_deserialize_vshunt(raw_vshunt);
        mon.current_ma = (int32_t)(ina229_deserialize_current(raw_curr) * 1000);
        mon.power_mw   = (uint32_t)(ina229_deserialize_power(raw_power) * 1000);
        mon.dietemp_mc = (uint32_t)(ina229_deserialize_dietemp(raw_dietemp));

        osMutexRelease(monitor_mtx);
    }

    if (!read_complete) protection_io_fault();
    sync_protection_status();
    osMutexRelease(monitor_io_mtx);
    fsm_state = MONITOR_STATE_CHECK_ALERT;
}

static void alert_set_cb(void)
{
    lm51772_output_trip(
    );  // ISR: no queues, locks or SPI; hold PB14 LOW immediately
}
