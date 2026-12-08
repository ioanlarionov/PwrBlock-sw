/* Exercise real acquisition cache/getter and SCPI callback with signed samples. */
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "monitor/monitor_task.c"
#include "control/control.h"
#include "current_callback.h"

static float reference_current, scpi_current;
osStatus_t osMutexAcquire(osMutexId_t m, uint32_t t) { (void)m; (void)t; return osOK; }
osStatus_t osMutexRelease(osMutexId_t m) { (void)m; return osOK; }
osStatus_t osSemaphoreAcquire(osSemaphoreId_t s, uint32_t t) { (void)s; (void)t; return osOK; }
osSemaphoreId_t osSemaphoreNew(uint32_t a, uint32_t b, const osSemaphoreAttr_t *c) { (void)a; (void)b; (void)c; abort(); }
osMutexId_t osMutexNew(const osMutexAttr_t *a) { (void)a; abort(); }
osStatus_t osSemaphoreRelease(osSemaphoreId_t a) { (void)a; abort(); }
osStatus_t osDelay(uint32_t a) { (void)a; abort(); }
void exti_register_cb(ExtiConsumer a, ExtiCallback b, ExtiCallback c) { (void)a; (void)b; (void)c; abort(); }
void sys_status_set(SysStatusEventSource a, SysStatus b) { (void)a; (void)b; abort(); }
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
float ina229_deserialize_vbus(const uint8_t *d) { (void)d; return 1000; }
float ina229_deserialize_vshunt(const uint8_t *d) { (void)d; return 0; }
float ina229_deserialize_current(const uint8_t *d) { (void)d; return reference_current; }
float ina229_deserialize_power(const uint8_t *d) { (void)d; return 0; }
float ina229_deserialize_dietemp(const uint8_t *d) { (void)d; return 25000; }
size_t SCPI_ResultFloat(scpi_t *context, float val) { (void)context; scpi_current=val; return 1; }

int main(int argc, char **argv) {
    assert(argc==2);
    int32_t ma=atoi(argv[1]);
    reference_current=(float)ma/1000.0f;
    fsm_measure();
    assert(monitor_current_get()==ma);
    assert(SCPI_MeasureCurrentQ(NULL)==SCPI_RES_OK);
    assert(fabsf(scpi_current-reference_current)<0.000001f);
    return 0;
}
