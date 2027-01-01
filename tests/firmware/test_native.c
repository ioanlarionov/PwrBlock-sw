/* Exercise the production driver and queue handler, with register-level faults. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "regulator/regulator.c"
#include "regulator/regulator_task.c"
#ifdef Q10_COMMISSIONING
#include "button/button_action.h"
#endif

static uint8_t regs[256];
static bool output, lm_en;
#ifdef Q10_COMMISSIONING
static unsigned boot_flags, ack_count;
static bool sticky_uv, stuck_en2;
#endif
static unsigned shunt_init_calls;
static float dac_voltage;
static unsigned reads, writes, fail_read, fail_write, corrupt_read;
static unsigned event_count, events[8192], gpio_on;
static SysStatus states[SYS_STATUS_SRC_NUM];
static RegulatorQueueMessage queued;
static bool have_message;
#ifdef Q10_CONTINUOUS
static bool queue_full, worker_on_delay;
#endif
I2CBusHandle i2c_bus1;

static void event(unsigned code) { assert(event_count < sizeof(events)/sizeof(*events)); events[event_count++] = code; }
osMutexId_t osMutexNew(const osMutexAttr_t *a) { (void)a; return (void *)1; }
osStatus_t osMutexAcquire(osMutexId_t m, uint32_t t) { (void)m; (void)t; event(10); return osOK; }
osStatus_t osMutexRelease(osMutexId_t m) { (void)m; return osOK; }
osStatus_t osSemaphoreAcquire(osSemaphoreId_t s, uint32_t t) { (void)s; (void)t; return osOK; }
volatile uint32_t diagnostic_pd_contracts = 1, diagnostic_pd_losses;
static unsigned ticks, inject_at, action;
uint32_t osKernelGetTickFreq(void) { return 1000; }
uint32_t osKernelGetTickCount(void) { return ticks; }
bool lm51772_alert_active(void) { return false; }
osStatus_t osDelay(uint32_t t) {
#ifdef BENCH_10R_SCPI
    for (uint32_t i = 0; i < t; ++i) regulator_bench_tick();
#endif
    ticks += t;
#ifdef Q10_CONTINUOUS
    if (worker_on_delay && have_message) {
        worker_on_delay = false;
        regulator_fsm_check_queue();
    }
#endif
#ifndef Q10_CONTINUOUS
    if (changing_divider) assert(!output);
#endif
    if (ticks == inject_at) {
        if (action == 1) regulator_output_set(false);
        if (action == 2) diagnostic_pd_losses++;
        if (action == 3) states[SYS_STATUS_SRC_MONITOR] = SYS_STATUS_FAULT;
        if (action == 4) regs[LM51772_REG_STATUS_BYTE] = 0x08;
#ifdef BENCH_80R
        if (action == 8) lm51772_output_trip();
#endif
        if (action == 6) regs[LM51772_REG_STATUS_BYTE] = 0;
#ifdef Q10_COMMISSIONING
        if (action == 7) button_short_press();
#endif
        if (action == 5) regs[0xDA] = 0;
    }
    return osOK;
}
osMessageQueueId_t osMessageQueueNew(uint32_t n, uint32_t s, const osMessageQueueAttr_t *a) {
    (void)n; (void)s; (void)a; return (void *)2;
}
osStatus_t osMessageQueuePut(osMessageQueueId_t q, const void *m, uint8_t p, uint32_t t) {
#ifdef Q10_CONTINUOUS
    if (queue_full) return osErrorResource;
#endif
    (void)q; (void)p; (void)t; queued = *(const RegulatorQueueMessage *)m; have_message = true; return osOK;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t q, void *m, uint8_t *p, uint32_t t) {
    (void)q; (void)p; (void)t;
    if (!have_message) return osErrorTimeout;
    *(RegulatorQueueMessage *)m = queued; have_message = false; return osOK;
}
osStatus_t osMessageQueueReset(osMessageQueueId_t q) { (void)q; have_message = false; return osOK; }
void sys_status_set(SysStatusEventSource s, SysStatus v) { states[s] = v; }
SysStatus sys_status_get(SysStatusEventSource s) { return states[s]; }
osStatus_t calib_const_init(CalibConst_t *c) {
    c->val = (CalibConstProperties_t){.v_slope=1, .i_slope=1, .low_slope=1}; return osOK;
}
osStatus_t calib_const_store(CalibConst_t *c) { (void)c; return osOK; }
osStatus_t preset_init(void) { return osOK; }
osStatus_t preset_read(Preset_t *p, uint8_t n) { (void)n; p->cell=(PresetProperties_t){3300,500}; return osOK; }
osStatus_t preset_write(Preset_t *p, uint8_t n) { (void)p; (void)n; return osOK; }
#ifdef BENCH_80R
static uint32_t dac_output;
#endif
void dac_write(float v) {
    dac_voltage=v;
#ifdef BENCH_80R
    dac_output=(uint32_t)(v * (4095.0F / 2.5F) + 0.5F);
#endif
}
void lm51772_shunt_fixed_20mohm_init(void) { assert(!lm_en); shunt_init_calls++; event(30); }
void lm51772_on(void) {
    assert(regs[LM51772_REG_IVP_VOLTAGE]==126);
    assert((regs[LM51772_REG_MFR_SPECIFIC_D3]&0xC0)==0x80);
    uint8_t d8 = regs[LM51772_REG_MFR_SPECIFIC_D8];
#ifdef BENCH_80R
    assert(!(d8 & LM51772_MFR_SPECIFIC_D8_EN_CDC));
#else
    assert(d8 & LM51772_MFR_SPECIFIC_D8_EN_CDC);
#endif
    assert((d8 & LM51772_MFR_SPECIFIC_D8_CDC_GAIN_Msk) == LM51772_MFR_D8_CDC_GAIN_2000mv);
    lm_en=true; event(21);
}
void lm51772_off(void) { lm_en=false; event(20); }
void lm51772_output_set(bool enabled) { output=enabled; if(enabled) gpio_on++; event(enabled ? 1 : 0); }
static uint32_t output_epoch;
void lm51772_output_cancel(void) { output_epoch++; lm51772_output_set(false); }
bool lm51772_output_get(void) { return output; }
uint32_t lm51772_output_generation(void) { return output_epoch; }
void lm51772_output_set_guarded(bool enabled,uint32_t epoch) {
#ifdef Q10_COMMISSIONING
    if (enabled && epoch == output_epoch) {
        assert(!(regs[0xd0] & 1) && !(regs[0x81] & 3) && ticks >= 2710);
        assert(regs[0x78] == 0x40);
        assert(((regs[0x0d]&15)*256U+regs[0x0c]) * (regs[0xd8]&128 ? 20U : 10U) <= 3300);
    }
#endif
    lm51772_output_set(enabled && epoch==output_epoch);
}
bool lm51772_read(void *b, uint8_t reg, uint8_t *val) {
    (void)b; reads++; event(100+reg);
    if (reads==fail_read) return false;
#ifdef Q10_COMMISSIONING
    if (reg == 3) {
        assert(lm_en && !output && !(regs[0xd0]&1) && !(regs[0x81]&3));
        ++ack_count;
        if (!sticky_uv) regs[0x78] = 0x40;
    }
#endif
    *val=regs[reg];
    if (reads==corrupt_read) *val ^= 0x80;
    return true;
}
bool lm51772_write(void *b, uint8_t reg, uint8_t *val) {
#ifdef BENCH_HOST
    if (output && (regs[0xd0] & 1)) assert(reg != 0x0c && reg != 0x0d);
#endif
    (void)b; writes++; event(400+reg);
    // At every divider change the actual modeled power stage must be stopped.
    if (reg==LM51772_REG_MFR_SPECIFIC_D8 && ((regs[reg]^*val)&0x80)) {
        assert(!(regs[LM51772_REG_MFR_SPECIFIC_D0]&1));
#ifdef Q10_CONTINUOUS
        if (output) {
            assert(changing_divider && !(regs[0x81] & 3) && !(regs[0xd2] & 0x43));
            assert(regs[0x78]==0x40 && regs[0x0C]==200 && !regs[0x0D]);
        }
#else
        assert(!output);
#endif
        // Initial setup keeps EN low. Runtime selection must keep EN released.
        assert(lm_en == changing_divider);
        if (changing_divider && !output && (*val & 0x80))
            assert(regs[0x0C] == 165 && !regs[0x0D]);
    }
    // Simulate an ambiguous failed write: hardware accepted it, caller saw failure.
#ifdef Q10_COMMISSIONING
    if (reg == 0x81 && stuck_en2) *val |= 1;
    if (reg == 0xd0 || reg == 0x81) {
        uint8_t other = regs[reg == 0xd0 ? 0x81 : 0xd0];
        if ((*val | other) & 1) regs[0x78] &= ~0x40;
        else regs[0x78] |= 0x40;
    }
#endif
    regs[reg]=*val;
    return writes!=fail_write;
}
static void clear_trace(void) { reads=writes=event_count=gpio_on=0; fail_read=fail_write=corrupt_read=0; }
static void fresh(void) {
    memset(regs,0,sizeof(regs)); memset(states,0,sizeof(states));
    states[SYS_STATUS_SRC_PWR_IN] = states[SYS_STATUS_SRC_MONITOR] = SYS_STATUS_OK;
    action = inject_at = ticks = 0;
    memset(&lm_drv,0,sizeof(lm_drv)); clear_trace(); output=lm_en=false;
    regs[LM51772_REG_MFR_SPECIFIC_D8]=0x84;
#ifdef Q10_COMMISSIONING
    regs[0x81] = 1; // CONV_EN2 reset state observed on 1126002
    regs[0x78] = 0x40 | boot_flags;
    ack_count = 0;
#endif
    RegulatorCallbacks cb={.on_mode_change=regulator_on_mode_change_cb};
    assert(regulator_drv_init(&cb)==osOK);
    assert(regulator_drv_setup(5000,500)==osOK);
    clear_trace();
}
static unsigned voltage_code(void) { return ((regs[0x0D]&15)<<8)|regs[0x0C]; }
static void expect_voltage(unsigned mv) {
    assert(regulator_drv_vout_set(mv)==osOK);
    assert(!!(regs[0xD8]&0x80) == (mv > 4000));
    assert(regulator_drv_divider() == (mv > 4000 ? 20 : 10));
    assert(voltage_code()==mv/(mv > 4000 ? 20 : 10));
    assert(regulator_drv_vout_get()==mv);
    assert(gpio_on==0);
    clear_trace();
}
static void test_off(void) {
    assert(regulator_drv_output_set(true)==osOK); clear_trace(); fail_read=fail_write=1;
    assert(regulator_drv_output_set(false)==osOK);
    assert(!output && !regulator_drv_output_get());
    assert(events[0]==0 && reads==0 && writes==0 && gpio_on==0);
    assert(lm_en);
}
static void test_fault_off(void) {
    assert(regulator_drv_output_set(true)==osOK);
    assert(regulator_drv_mode_poll()==osOK);
    assert(states[SYS_STATUS_SRC_REGULATOR]==SYS_STATUS_CV);
    states[SYS_STATUS_SRC_MONITOR]=SYS_STATUS_FAULT; clear_trace();
    regulator_output_set(false); regulator_fsm_check_queue();
    assert(!output && !regulator_drv_output_get() && reads==0 && writes==0);
    regulator_output_set(true); regulator_fsm_check_queue(); assert(!output);
    // OFF updates the cached mode too: a quick following ON must notify CV.
    states[SYS_STATUS_SRC_MONITOR]=SYS_STATUS_OK;
    regulator_output_set(true); regulator_fsm_check_queue();
    assert(regulator_drv_mode_poll()==osOK);
    assert(states[SYS_STATUS_SRC_REGULATOR]==SYS_STATUS_CV);
}
static void test_range(bool enabled) {
    assert(regulator_drv_output_set(enabled)==osOK); clear_trace();
    unsigned unrelated=regs[0xD8]&0x7F;
    expect_voltage(30000); assert(output==enabled && lm_en && gpio_on==0);
    assert((regs[0xD8]&0x7F)==unrelated);
    expect_voltage(5000); assert(output==enabled && lm_en && gpio_on==0);
    assert((regs[0xD8]&0x7F)==unrelated);
}
static void assert_failed(void) {
    assert(!output && !lm_en && !regulator_drv_output_get());
    assert(regulator_drv_output_set(true)==osErrorResource);
    assert(regulator_drv_vout_get()==5000);
}
static void test_fixed_current(bool enabled, bool calibrated) {
    assert(regulator_drv_output_set(enabled)==osOK);
    if (calibrated) {
        lm_drv.calib_const.val.i_slope=1.033f;
        lm_drv.calib_const.val.i_offset=33;
    }
    unsigned initial_shunt_calls=shunt_init_calls;
    uint8_t d8=regs[0xD8];
    const unsigned points[]={50,200,280,281,300,500,1500,3000,3200,3000,500,300,200};
    for (unsigned n=0;n<sizeof(points)/sizeof(points[0]);n++) {
        clear_trace();
        assert(regulator_drv_ilim_set(points[n])==osOK);
        unsigned ma=calibrated ? (unsigned)((float)points[n]*1.033f+33) : points[n];
        if(ma>3200) ma=3200;
        // Independent expected voltage from 20mOhm, 1mS, 10k, 15k/6k8.
        float expected=(float)ma/1000.0f*.020f*.001f*10000.0f*(21800.0f/6800.0f);
        assert(fabsf(dac_voltage-expected)<.00001f);
        assert(lm_drv.i_target_ma==points[n]);
        assert(fabsf(lm_drv.sns_shunt_r-.020f)<.000001f);
        assert(reads==0 && writes==0 && shunt_init_calls==initial_shunt_calls);
        assert(regs[0xD8]==d8 && (d8&0x80));
        assert(regs[0xDA]==126 && (regs[0xD3]&0xC0)==0x80);
        assert(output==enabled && lm_en);
        for(unsigned i=0;i<event_count;i++) assert(events[i]==10);
    }
}
static void test_fixed_shunt_startup(void) {
    regulator_drv_reset(); clear_trace();
    unsigned previous=shunt_init_calls;
    assert(regulator_drv_setup(5000,200)==osOK);
    assert(shunt_init_calls==previous+1 && !output && lm_en);
    unsigned init=256, on=256;
    for(unsigned i=0;i<event_count;i++) {
        if(events[i]==30) init=i;
        if(events[i]==21) on=i;
    }
    assert(init<on);
    assert(fabsf(lm_drv.sns_shunt_r-.020f)<.000001f);
}
int main(int argc, char **argv) {
    assert(argc==2); fresh(); const char *c=argv[1];
    if (!strcmp(c,"current_off")) test_fixed_current(false, false);
    else if (!strcmp(c,"current_on")) test_fixed_current(true, false);
    else if (!strcmp(c,"current_calibration")) test_fixed_current(true, true);
    else if (!strcmp(c,"fixed_shunt_startup")) test_fixed_shunt_startup();
    else if (!strcmp(c,"off")) test_off();
    else if (!strcmp(c,"fault_off")) test_fault_off();
    else if (!strcmp(c,"uninitialized_on")) {
        assert(regulator_drv_reset()==osOK); clear_trace();
        assert(regulator_drv_output_set(true)==osErrorResource); assert(!output && !gpio_on);
    }
    else if (!strcmp(c,"reset")) {
        assert(regulator_drv_output_set(true)==osOK); clear_trace();
        assert(regulator_drv_reset()==osOK); assert(events[0]==0 && !output && !lm_en);
    }
    else if (!strcmp(c,"poll_error")) {
        regulator_drv_output_set(true); fail_read=1;
        regulator_fsm_poll_drv(); assert(fsm_state==REGULATOR_STATE_ERR);
        regulator_fsm_err(); assert(!output && states[SYS_STATUS_SRC_REGULATOR]==SYS_STATUS_FAULT);
        assert(fsm_state==REGULATOR_STATE_CHECK_QUEUE);
    }
    else if (!strcmp(c,"switch_on") || !strcmp(c,"switch_off")) {
        bool on = !strcmp(c,"switch_on");
        assert(regulator_drv_output_set(on)==osOK);
        const unsigned setpoints[] = {4000, 1000, 4020, 32000, 1000, 4000, 4001};
        for(unsigned i=0;i<sizeof(setpoints)/sizeof(*setpoints);i++) {
            bool crossing = (setpoints[i]>4000) != lm_drv.is_hiv_mode;
            unsigned start = ticks;
            clear_trace();
            assert(regulator_drv_vout_set(setpoints[i])==osOK);
            assert(output==on && lm_en && gpio_on==(unsigned)(on && crossing));
            for(unsigned j=0;j<event_count;j++) assert(events[j]!=20 && events[j]!=21);
            assert(ticks-start==(crossing ? 330U : 0U));
            assert(regulator_drv_divider()==(setpoints[i]>4000 ? 20 : 10));
            assert(voltage_code()==setpoints[i]/regulator_drv_divider());
            assert(last_stop_ms==5 && last_select_ms==5);
        }
    }
    else if (!strcmp(c,"cancel") || !strcmp(c,"switch_fault")) {
        for (unsigned at=5; at<=330; at+=5) {
            for (unsigned fault=1;fault<=5;fault++) {
                if ((fault==1) != !strcmp(c,"cancel")) continue;
                fresh(); regulator_drv_output_set(true); clear_trace();
                inject_at = at; action = fault;
                osStatus_t status=regulator_drv_vout_set(4000);
                assert(!gpio_on && !output);
                if(fault==1) assert(status==osOK && lm_en);
                else { assert(status!=osOK); assert_failed(); }
            }
        }
    }
    else if (!strcmp(c,"switch_i2c")) {
        for (unsigned dir=0;dir<2;dir++) {
            unsigned next=dir?5000:4000;
            fresh(); if(dir) expect_voltage(4000);
            regulator_drv_output_set(true); clear_trace();
            assert(regulator_drv_vout_set(next)==osOK);
            unsigned nr=reads, nw=writes;
            for(unsigned i=1;i<=nr+nw;i++) {
                fresh(); if(dir) expect_voltage(4000);
                regulator_drv_output_set(true); clear_trace();
                if(i<=nr) fail_read=i; else fail_write=i-nr;
                assert(regulator_drv_vout_set(next)!=osOK);
                assert(!gpio_on && !output && !lm_en && !lm_drv.is_init);
            }
        }
    }
    else if (!strcmp(c,"low_start")) {
        assert(regulator_drv_setup(1000,500)==osOK);
        assert(!output && lm_en && voltage_code()==100 && regulator_drv_divider()==10);
        lm_drv.calib_const.val.v_slope=1.0068f; lm_drv.calib_const.val.v_offset=-64;
        assert(regulator_drv_vout_set(4000)==osOK);
        assert(voltage_code()==400 && regulator_drv_divider()==10);
        assert(regulator_drv_calib_low_set(false,-25.f)!=osOK);
        assert(regulator_drv_calib_is_write_prot_set(false)==osOK);
        assert(regulator_drv_calib_low_set(true,1.006f)==osOK);
        assert(regulator_drv_calib_low_set(false,-25.f)==osOK);
        assert(regulator_drv_calib_low_set(false,501.f)!=osOK);
        assert(regulator_drv_calib_low_set(true,0.f)!=osOK);
        assert(regulator_drv_vout_set(4000)==osOK && voltage_code()==399);
        assert(regulator_drv_vout_set(1000)==osOK && voltage_code()==100);
        assert(regulator_drv_vout_set(4020)==osOK);
        assert(voltage_code()==199 && regulator_drv_divider()==20);
    }
    else if (!strcmp(c,"conv_en_only")) {
        const unsigned targets[] = {4020,4000,4020};
        regs[0xD0] |= 0x22;
        for (unsigned i=0; i<3; i++) {
            clear_trace();
            uint8_t d0 = regs[0xD0];
            assert(lm_en && (d0 & 1) && !output);
            assert(regulator_drv_vout_set(targets[i])==osOK);
            assert(lm_en && regs[0xD0] == d0 && !gpio_on && !output);
            unsigned n = 0;
            const unsigned order[] = {400+0xD0,400+0xD8,400+0xD0};
            for (unsigned j=0; j<event_count; j++) {
                assert(events[j]!=20 && events[j]!=21);
                if (events[j]==400+0xD0 || events[j]==400+0xD8) {
                    assert(n<3 && events[j]==order[n]);
                    n++;
                }
            }
            assert(n==(i ? 3U : 0U));
            if (i) {
                DividerTrace t = regulator_drv_trace();
                assert(t.stage==10 && !t.fault && t.status_before==0 && t.status_final==0);
                assert(t.elapsed_ms==330 && last_stop_ms==5 && last_select_ms==5);
            }
        }
    }
    else if (!strcmp(c,"divider_trace")) {
        assert(regulator_drv_vout_set(4020)==osOK);
        assert(regulator_drv_output_set(true)==osOK);
        regs[LM51772_REG_STATUS_BYTE] = 8;
        assert(regulator_drv_vout_set(4000)!=osOK);
        assert(!output && !lm_en);
        assert(regulator_drv_vout_set(5000)==osOK);
        DividerTrace t = regulator_drv_trace();
        assert(t.stage == 8 && t.fault == 3 && t.reg == 0x78 && t.mask == 255);
        assert(t.expected == 0 && t.actual == 8 && t.status_before == 0);
        assert(t.status_final == 8 && t.elapsed_ms == 330);
        fresh();
        fail_read = 1;
        assert(regulator_drv_vout_set(4000)!=osOK);
        t = regulator_drv_trace();
        assert(t.stage == 1 && t.fault == 1 && t.reg == 0xD0 && t.status_final == 256);
        fresh();
        assert(regulator_drv_vout_set(4000)==osOK);
        t = regulator_drv_trace();
        assert(t.stage == 10 && t.fault == 0 && t.status_final == 0 && !output);
    }
    else if (!strcmp(c,"threshold")) {
        expect_voltage(23490); expect_voltage(23500); expect_voltage(23520);
        assert(regulator_drv_vout_set(23501)==osOK); assert(regs[0xD8]&0x80);
        assert(voltage_code()==1175); clear_trace();
        expect_voltage(23500); expect_voltage(3300); expect_voltage(32000); expect_voltage(3300);
    }
    else if (!strcmp(c,"range_off")) test_range(false);
    else if (!strcmp(c,"range_on")) test_range(true);
    else if (!strcmp(c,"calibration")) {
        lm_drv.calib_const.val.v_slope=1.0068f; lm_drv.calib_const.val.v_offset=-64;
        for(unsigned v=23500;v<=23600;v+=100) {
            clear_trace(); assert(regulator_drv_vout_set(v)==osOK);
            assert(voltage_code()==(unsigned)((float)v*1.0068f-64)/20);
            assert(regs[0xD8]&0x80);
        }
    }
    else if (!strcmp(c,"limits")) {
        expect_voltage(3300); assert(regulator_drv_v_min_get()==1000 && regulator_drv_v_max_get()==32000);
        expect_voltage(32000); assert(regulator_drv_v_min_get()==1000 && regulator_drv_v_max_get()==32000);
        assert(regulator_drv_vout_set(1000)==osOK);
        assert(regulator_drv_vout_get()==1000 && voltage_code()==100);
        const unsigned excessive[] = {32001, 48000, UINT32_MAX};
        for (unsigned i=0;i<sizeof(excessive)/sizeof(excessive[0]);i++) {
            // Clamp at board limit, regardless of the previous divider.
            expect_voltage(5000);
            assert(regulator_drv_vout_set(excessive[i])==osOK);
            assert(regulator_drv_vout_get()==32000 && voltage_code()==1600);
            assert(regs[0xD8]&0x80);
            assert(regulator_drv_vout_set(excessive[i])==osOK);
            assert(regulator_drv_vout_get()==32000 && voltage_code()==1600);
            clear_trace();
        }
    }
    else if (!strcmp(c,"same_range")) {
        assert(regulator_drv_vout_set(10000)==osOK);
        for(unsigned i=0;i<event_count;i++) assert(events[i]!=400+0xD0 && events[i]!=400+0xD8);
    }
    else if (!strcmp(c,"fail_reads") || !strcmp(c,"fail_writes")) {
        assert(regulator_drv_vout_set(30000)==osOK);
        unsigned count=!strcmp(c,"fail_reads") ? reads : writes;
        for(unsigned i=1;i<=count;i++) {
            fresh(); regulator_drv_output_set(true); clear_trace();
            if(!strcmp(c,"fail_reads")) fail_read=i; else fail_write=i;
            assert(regulator_drv_vout_set(30000)!=osOK); assert_failed();
        }
    }
    else if (!strcmp(c,"bad_readback")) {
        // Third read is VOUT LSB verification in the fixed DIV20 path.
        regulator_drv_output_set(true); clear_trace(); corrupt_read=3;
        assert(regulator_drv_vout_set(30000)!=osOK); assert_failed();
    }
    else if (!strcmp(c,"32_to_20")) {
        regulator_drv_output_set(true); clear_trace();
        assert(regulator_drv_vout_set(32000)==osOK); clear_trace();
        assert(regulator_drv_vout_set(20000)==osOK);
        assert(output && lm_en && regulator_drv_output_get());
        assert(voltage_code()==1000 && (regs[0xD8]&0x80));
        for(unsigned i=0;i<event_count;i++) {
            assert(events[i]!=400+0xD0 && events[i]!=400+0xD8);
            assert(events[i]!=0 && events[i]!=1 && events[i]!=20 && events[i]!=21);
        }
    }
    else if (!strcmp(c,"unexpected_divider")) {
        regulator_drv_output_set(true); clear_trace(); regs[0xD8]&=~0x80;
        assert(regulator_drv_vout_set(20000)!=osOK);
        assert_failed(); assert(writes==0);
    }
    else if (!strcmp(c,"ivp")) {
        regulator_drv_reset(); clear_trace();
        regs[LM51772_REG_MFR_SPECIFIC_D3]=0x65;
        assert(regulator_drv_setup(5000,300)==osOK);
        assert(regs[LM51772_REG_MFR_SPECIFIC_D3]==0xA5);
        assert(regs[LM51772_REG_IVP_VOLTAGE]==126);
    }
    else if (!strcmp(c,"ivp_write_failure") || !strcmp(c,"ivp_bad_readback") ||
             !strcmp(c,"ivp_d3_write_failure") || !strcmp(c,"ivp_d3_bad_readback")) {
        regulator_drv_reset(); clear_trace();
        if (!strcmp(c,"ivp_write_failure")) fail_write=1;
        else if (!strcmp(c,"ivp_d3_write_failure")) fail_write=2;
        else if (!strcmp(c,"ivp_d3_bad_readback")) corrupt_read=3;
        else corrupt_read=1;
        assert(regulator_drv_setup(5000,300)!=osOK);
        assert(!output && !lm_en && !lm_drv.is_init && !lm_drv.voltage_config_valid);
        assert(!regulator_drv_output_get());
        assert(regulator_drv_output_set(true)!=osOK && !output);
    }
    else if (!strcmp(c,"stale_on")) {
        regulator_output_set(true);
        output_epoch++; /* fault + explicit reset happened while this ON was queued */
        regulator_fsm_check_queue(); assert(!output);
        regulator_output_set(true); regulator_fsm_check_queue(); assert(output);
    }
    else assert(!"unknown test case");
    puts(c); return 0;
}
