/* Exercise real acquisition cache/getter and SCPI callback with signed samples. */
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "monitor/monitor_task.c"
#include "control/control.h"
#include "current_callback.h"

static float reference_current, scpi_current, direct_mv = 1000;
static bool allow_wait;
static uint32_t waited_ms;
osStatus_t osMutexAcquire(osMutexId_t m, uint32_t t) { (void)m; (void)t; return osOK; }
osStatus_t osMutexRelease(osMutexId_t m) { (void)m; return osOK; }
osStatus_t osSemaphoreAcquire(osSemaphoreId_t s, uint32_t t) { (void)s; return t==0 ? osErrorResource : osOK; }
osSemaphoreId_t osSemaphoreNew(uint32_t a, uint32_t b, const osSemaphoreAttr_t *c) { (void)a; (void)b; (void)c; abort(); }
osMutexId_t osMutexNew(const osMutexAttr_t *a) { (void)a; abort(); }
osStatus_t osSemaphoreRelease(osSemaphoreId_t a) { (void)a; abort(); }
osStatus_t osDelay(uint32_t a) { assert(allow_wait); waited_ms=a; return osOK; }
void exti_register_cb(ExtiConsumer a, ExtiCallback b, ExtiCallback c) { (void)a; (void)b; (void)c; abort(); }
void sys_status_set(SysStatusEventSource a, SysStatus b) { (void)a; (void)b; }
void ina229_init(float a, Callback b) { (void)a; (void)b; abort(); }
void ina229_serialize_rst(uint8_t *a) { (void)a; abort(); }
void ina229_serialize_shunt_cal(float a, uint8_t *b) { (void)a; (void)b; abort(); }
void ina229_serialize_sovl(float a, uint8_t *b) { (void)a; (void)b; abort(); }
void ina229_serialize_adc_cfg(Ina229ADCcfg a, uint8_t *b) { (void)a; (void)b; abort(); }
bool ina229_diag_check(const uint8_t *a, Ina229DiagFlag b) { (void)a; (void)b; abort(); }
bool ina229_reg_write(Ina229RegisterName a, uint8_t *b) { (void)a; (void)b; abort(); }
bool ina229_reg_read(Ina229RegisterName r, uint8_t *d) {
    (void)r; (void)d; return true;
}
void ina229_abort(void) { assert(!"unexpected read failure"); }
float ina229_deserialize_vbus(const uint8_t *d) { (void)d; return direct_mv; }
float ina229_deserialize_vshunt(const uint8_t *d) { (void)d; return 0; }
float ina229_deserialize_current(const uint8_t *d) { (void)d; return reference_current; }
float ina229_deserialize_power(const uint8_t *d) { (void)d; return 0; }
float ina229_deserialize_dietemp(const uint8_t *d) { (void)d; return 25000; }
size_t SCPI_ResultFloat(scpi_t *context, float val) { (void)context; scpi_current=val; return 1; }

void lm51772_output_trip(void) {}
void protection_io_fault(void) { abort(); }
uint32_t protection_faults(void) { return 0; }
void protection_poll(void) {}
void protection_init(const ProtectionIo *io) { (void)io; abort(); }
bool protection_clear(void) { abort(); }
bool protection_set(ProtectionKind k,uint32_t v) { (void)k; (void)v; abort(); }
uint32_t protection_get(ProtectionKind k) { (void)k; abort(); }
uint32_t protection_min(ProtectionKind k) { (void)k; abort(); }
uint32_t protection_max(ProtectionKind k) { (void)k; abort(); }
double protection_effective(ProtectionKind k) { (void)k; abort(); }
int main(int argc, char **argv) {
    assert(argc==2);
    if (!strcmp(argv[1], "averaged_wait")) {
        allow_wait=true;
        wait_conversion();
        /* Worst-case two windows with -1% oscillator frequency. */
        assert(waited_ms * 1000.0 >= 2.0 * 16 * 3 * 1052 / .99);
        assert(waited_ms <= 150);
        return 0;
    }
    if (!strcmp(argv[1], "start_vbus")) {
        int32_t mv = 222;
        assert(!monitor_start_vbus(&mv) && mv == 222);
        monitor_io_mtx = (void *)1;
        direct_mv = -74;
        assert(monitor_start_vbus(&mv) && mv == -74);
        direct_mv = 4901;
        assert(monitor_start_vbus(&mv) && mv == 4901);
        return 0;
    }
    int32_t ma=atoi(argv[1]);
    reference_current=(float)ma/1000.0f;
    monitor_io_mtx=(void *)1;
    fsm_measure();
    assert(monitor_current_get()==ma);
    assert(SCPI_MeasureCurrentQ(NULL)==SCPI_RES_OK);
    assert(fabsf(scpi_current-reference_current)<0.000001f);
    return 0;
}
