/* Continuous Q10 profile against register and RTOS fakes. */
#define Q10_COMMISSIONING
#define Q10_CONTINUOUS
#define BENCH_HOST
#define main unused_legacy_main
#include "test_native.c"
#undef main
#include "button/button_action.c"

static uint32_t dac, subticks, targets;
static bool broken, bad_pins, cancel_at_commit, drop, overload, bad_dac;
static int32_t residual;
static unsigned zero_count, zero_ticks[3];
static bool droop, park_timeout;
static const char *ramp;
static unsigned samples;
static unsigned latched, clears;
uint32_t monitor_protection_faults(void) { return latched; }
bool monitor_protection_clear(void) {
    assert(latched==PROT_OCP && !output);
    // The real protection_clear trips PB14 again before rearming.
    lm51772_output_cancel();
    ++clears;
    states[SYS_STATUS_SRC_MONITOR]=SYS_STATUS_OK;
    latched=0;
    return true;
}
static uint32_t ovp_mv = 21200;
uint32_t monitor_protection_get(ProtectionKind k) { return k == PROT_CURRENT ? 3500 : ovp_mv; }
bool lm51772_shunt_20mohm_selected(void) { return !bad_pins; }
bool monitor_start_vbus(int32_t *mv) {
    if (zero_count < 3) zero_ticks[zero_count++] = ticks;
    *mv=residual;
    return true;
}
bool monitor_bench_rise(int32_t *mv) { *mv=350; return true; }
bool monitor_bench_pair(int32_t *mv,int32_t *ma,uint32_t ocp,uint32_t ovp) {
    assert(ocp==3500 && ovp==ovp_mv);
    *mv=output ? voltage_code()*(regs[0xd8]&128 ? 20 : 10) : 0;
    if (changing_divider) {
        assert(*mv==4000);
        if (park_timeout) *mv=3300;
        if (droop && !(regs[0xd0]&1)) *mv=3700;
    }
    *ma=output ? (overload ? 3510 : 0) : 0;
    if (ramp && output) {
        ++samples;
        const bool at33 = !strcmp(ramp, "ramp_33");
        const bool ready = (at33 || !strcmp(ramp, "ramp_4")) && samples >= 5;
        if (!ready) *mv = at33 ? 2945 : 2899;
        regs[0x78] = ready || at33 ? 0 : 0x40;
        if (!strcmp(ramp, "ramp_status")) regs[0x78] |= 8;
        if (!strcmp(ramp, "ramp_ocp")) *ma = -3500;
        if (!strcmp(ramp, "ramp_high")) *mv = 3501;
        if (!strcmp(ramp, "ramp_corrupt")) regs[0x0c] = 77;
        if (!strcmp(ramp, "ramp_cancel")) { inject_at = ticks + 1; action = 1; }
    }
    return true;
}
static bool bench_pins(bool gate,bool fixed) { return gate==output && fixed && !bad_pins; }
static uint32_t bench_dac(void) { return dac; }
static void bench_set_code(uint32_t v) { dac=v; }
static bool bench_clock(uint32_t *v) { *v=ticks*1000u+subticks++; return true; }
static bool bench_edge(const DividerTransition *t,uint32_t *start) {
    assert(dac==bench_start_code && voltage_code()*(regs[0xd8]&128?20:10)<=3300);
    return bench_live(t,true) && bench_clock(start);
}
static bool bench_commit(const DividerTransition *t,uint32_t start,uint32_t *elapsed,uint32_t v) {
    assert(*elapsed>=5001 && *elapsed<=5500 && start-bench_rise_us>=15000);
    if(cancel_at_commit)lm51772_output_cancel();
    if(drop)++diagnostic_pd_losses;
    if(!bench_live(t,true))return false;
    bench_set_code(v+bad_dac); return true;
}
bool lm51772_write_target_pair(void *b,uint8_t a[2]) {
    (void)b;
    assert(output && (regs[0xd0]&1) && !(regs[0x81]&3));
    ++targets;
    regs[0x0c]=a[0]; regs[0x0d]=a[1]^broken;
    return true;
}
static void stopped(void) {
    assert(!output && (!(regs[0xd0]&1) || !lm_en) && !(regs[0x81]&3) && !ack_count);
}
#ifndef TEST_SCPI_MAIN
static void check_restart(const char *scenario) {
    // Measure the first actual VBUS check and both subsequent 110 ms gaps.
    unsigned begin = ticks;
    assert(regulator_drv_output_set(true)==osOK);
    assert(zero_count==3 && zero_ticks[0]-begin==2600);
    bool button=!strcmp(scenario,"button");
    if (!strcmp(scenario,"wrap")) ticks=UINT32_MAX-400;
    if (!strcmp(scenario,"bad_stop")) regs[0xd2]^=2;
    if (button) button_short_press();
    else regulator_output_set(false);
    assert(!output);
    regulator_fsm_check_queue();
    regulator_fsm_poll_drv();
    stopped();
    unsigned idle=4000, wait=0;
    if (!strcmp(scenario,"immediate")) { idle=0; wait=2600; }
    if (!strcmp(scenario,"partial")) { idle=1000; wait=1600; }
    if (!strcmp(scenario,"edge")) idle=2600;
    if (!strcmp(scenario,"round")) { idle=2599; wait=5; }
    if (!strcmp(scenario,"bad_stop")) { regs[0xd2]^=2; wait=2600; }
    osDelay(idle);
    if (!strcmp(scenario,"reset")) {
        assert(regulator_drv_reset()==osOK && regulator_drv_setup(5000,500)==osOK);
        wait=2600;
    }
    if (!strcmp(scenario,"generation")) lm51772_output_cancel();
    if (!strcmp(scenario,"poll")) {
        regs[0x78]=0;
        regulator_fsm_poll_drv();
        regs[0x78]=0x40;
        wait=2600;
    }
    if (!strcmp(scenario,"d0")) { regs[0xd0]|=1; wait=2600; }
    if (!strcmp(scenario,"en2")) { regs[0x81]|=1; wait=2600; }
    if (!strcmp(scenario,"read")) { fail_read=reads+1; wait=2600; }
    const bool loss=!strcmp(scenario,"loss"), cancel=!strcmp(scenario,"cancel");
    const bool gate_cancel=!strcmp(scenario,"gate_cancel");
    const bool stale=!strcmp(scenario,"residual"), config=!strcmp(scenario,"config");
    if (loss) ++diagnostic_pd_losses;
    if (cancel) { inject_at=ticks+30; action=7; }
    if (gate_cancel) { inject_at=ticks+150; action=7; }
    if (stale) residual=80;
    if (config) regs[0xd2]^=2;
    if (!strcmp(scenario,"div10")) {
        assert(regulator_drv_vout_set(4000)==osOK && regulator_drv_divider()==10);
    }
    begin=ticks;
    zero_count=0;
    if (button) button_short_press();
    else assert(regulator_scpi_enable());
    regulator_fsm_check_queue();
    if (loss || cancel || gate_cancel || stale || config) {
        stopped();
        assert(gpio_on==(gate_cancel ? 2 : 1) && targets==1);
        if (cancel || gate_cancel) assert(regulator_start_trace().phase==START_CANCELLED);
        if (stale) {
            assert(zero_count==1 && regulator_start_trace().phase==START_RESIDUAL);
            residual=0;
            zero_count=0;
            begin=ticks;
            assert(regulator_drv_output_set(true)==osOK);
            assert(zero_ticks[0]-begin==2600);
        }
        return;
    }
    assert(output && gpio_on==2 && targets==2);
    assert(zero_count==3 && zero_ticks[0]-begin==wait);
    assert(zero_ticks[1]-zero_ticks[0]==110 && zero_ticks[2]-zero_ticks[1]==110);
    assert(regulator_start_trace().phase==START_RUNNING);
}

static void check_background(const char *scenario) {
    #define CASE(name) (!strcmp(scenario,name))
    unsigned wait=0;
    if (CASE("cancel")) {
        inject_at=ticks+100;
        action=7; // OFF from button while waiting for discharge
        assert(regulator_drv_output_set(true)!=osOK);
        assert(have_message && !output && !discharge.valid);
        regulator_fsm_check_queue();
        regulator_fsm_poll_drv();
        assert(discharge.valid && !output && !gpio_on);
        osDelay(3000);
    } else if (CASE("boot")) {
        // No stop command from the host. A cold boot has no prior credit.
        assert(!discharge.valid);
        osDelay(1000);
        regulator_fsm_poll_drv();
        osDelay(2000);
        wait=600;
    } else {
        assert(regulator_drv_output_set(true)==osOK && !discharge.valid);
        if (CASE("stale_on")) assert(regulator_scpi_enable());
        // Simulate ALERT taking PB14 down before the worker gets CPU time.
        latched=PROT_OCP;
        states[SYS_STATUS_SRC_MONITOR]=SYS_STATUS_FAULT;
        lm51772_output_cancel();
        osDelay(700);
        assert(!discharge.valid && (regs[0xd0]&1));
        if (CASE("failed_stop")) fail_write=writes+1;
        regulator_fsm_poll_drv();
        if (CASE("failed_stop")) {
            assert(!discharge.valid && !lm_en && !lm_drv.is_init);
            return;
        }
        stopped();
        assert(discharge.valid && discharge.tick==ticks);
        unsigned off=ticks;
        unsigned idle=CASE("early") ? 1000 : CASE("immediate") ? 0 : 3000;
        for (unsigned i=0; i<idle; i+=100) {
            osDelay(100);
            regulator_fsm_poll_drv();
            assert(discharge.valid && discharge.tick==off && !output);
        }
        wait=idle>=2600 ? 0 : 2600-idle;
        assert(latched==PROT_OCP && !clears);
        if (CASE("blocked")) {
            assert(regulator_scpi_enable());
            regulator_fsm_check_queue();
            assert(!output && gpio_on==1 && discharge.valid && latched==PROT_OCP);
        }
        if (CASE("retry_off")) {
            regulator_output_set(false);
            regulator_fsm_check_queue();
            assert(discharge.tick==off);
        }
        if (CASE("d2") || CASE("d0") || CASE("en2") || CASE("force") ||
            CASE("pins") || CASE("io") || CASE("status")) {
            unsigned reg=CASE("d2") ? 0xd2 : CASE("d0") ? 0xd0 :
                         CASE("status") ? 0x78 : 0x81;
            uint8_t old=regs[reg];
            if (CASE("pins")) bad_pins=true;
            else if (CASE("io")) fail_read=reads+2;
            else regs[reg]^=CASE("force") ? 2 : 1;
            regulator_fsm_poll_drv();
            assert(!discharge.valid);
            bad_pins=false;
            regs[reg]=old;
            regulator_fsm_poll_drv();
            assert(discharge.valid && discharge.tick==ticks);
            osDelay(500);
            wait=2100;
        }
        button_short_press();
        assert(!latched && clears==1 && !output);
        if (CASE("stale_on")) regulator_fsm_check_queue();
        assert(!output && !have_message && gpio_on==1);
        if (CASE("loss")) ++diagnostic_pd_losses;
        if (CASE("residual")) residual=85;
    }

    unsigned begin=ticks, prior=gpio_on;
    zero_count=0;
    button_short_press();
    assert(have_message);
    regulator_fsm_check_queue();
    if (CASE("loss") || CASE("residual")) {
        assert(!output && gpio_on==prior && !discharge.valid);
        return;
    }
    assert(output && gpio_on==prior+1 && !discharge.valid);
    assert(zero_count==3 && zero_ticks[0]-begin==wait);
    assert(zero_ticks[1]-zero_ticks[0]==110 && zero_ticks[2]-zero_ticks[1]==110);
    assert(regulator_start_trace().phase==START_RUNNING);
    #undef CASE
}

int main(int argc,char **argv) {
    assert(argc==2);
    const char *test=argv[1];
#define IS(s) (!strcmp(test,s))
    if(IS("uv"))boot_flags=8;
    fresh(); stopped();
    if (!strncmp(test, "background_", 11)) {
        regulator_q=(void *)2;
        check_background(test+11);
        return 0;
    }
    if (!strncmp(test, "restart_", 8)) {
        regulator_q=(void *)2;
        check_restart(test+8);
        return 0;
    }
    lm_drv.calib_const.val.i_slope=.988754094F;
    lm_drv.calib_const.val.i_offset=-8.3246212F;
    assert(regulator_drv_ilim_set(IS("low")?400:3200)==osOK);
    assert(dac==(IS("low")?406U:3314U));
    if (!strncmp(test, "ramp_", 5)) {
        ramp = test;
        const unsigned set = IS("ramp_33") ? 3300 : 4000;
        lm_drv.calib_const.val.low_slope = 1.00613F;
        lm_drv.calib_const.val.low_offset = -22.2243F;
        assert(regulator_drv_ilim_set(500)==osOK);
        assert(regulator_drv_vout_set(set)==osOK && regulator_drv_divider()==10);
        unsigned expected = voltage_code();
        assert(expected == (set==3300 ? 329U : 400U));
        osStatus_t start = regulator_drv_output_set(true);
        StartTrace trace = regulator_start_trace();
        if (IS("ramp_33") || IS("ramp_4")) {
            assert(start==osOK && samples==5 && output && targets==1);
            assert(trace.phase==START_RUNNING && trace.command_mv==expected*10);
        } else {
            assert(start!=osOK && !targets);
            stopped();
            if (IS("ramp_corrupt") || IS("ramp_status")) {
                assert(!lm_en && trace.phase==START_IO);
                return 0;
            }
            if (IS("ramp_cancel")) {
                assert(samples==1 && trace.phase==START_CANCELLED);
                return 0;
            }
            assert(trace.phase==START_TRACKING);
            if (IS("ramp_timeout")) {
                assert(samples>=17 && samples<=19 && trace.terminal_mv==2899);
                assert(trace.command_mv==3300 && trace.lm_status==64);
            } else assert(samples==1);
        }
        assert(regulator_drv_output_set(false)==osOK);
        stopped();
        assert(voltage_code()==expected && regulator_drv_divider()==10);
        assert(regulator_drv_vout_set(5000)==osOK && regulator_drv_divider()==20);
        assert(voltage_code()==250 && regulator_drv_vout_get()==5000 && gpio_on==1);
        stopped();
        return 0;
    }
    if (!strncmp(test, "max_", 4)) {
        ovp_mv = 32500;
        lm_drv.calib_const.val.v_slope = IS("max_old") ? 1.00586F : 1.00359F;
        lm_drv.calib_const.val.v_offset = IS("max_old") ? -33.3986F : -17.7168F;
        if (IS("max_edge") || IS("max_invalid")) {
            lm_drv.calib_const.val.v_slope = 1.F;
            lm_drv.calib_const.val.v_offset = IS("max_edge") ? 500.F : 501.F;
        }
        assert(regulator_drv_vout_set(32000)==osOK && regulator_drv_vout_get()==32000);
        assert(regulator_drv_ilim_set(500)==osOK);
        if (IS("max_bad_target")) lm_drv.v_target_mv = 32001;
        if (IS("max_invalid") || IS("max_bad_target")) {
            assert(regulator_drv_output_set(true)!=osOK);
            assert(regulator_start_trace().phase==START_INTERLOCK && !gpio_on && !targets);
            stopped();
            return 0;
        }
        const uint32_t mv = IS("max_old") ? 32140U : IS("max_edge") ? 32500U : 32080U;
        assert(regulator_drv_output_set(true)==osOK && output && targets==1);
        assert(voltage_code()*20U==mv && regulator_start_trace().command_mv==mv);
        assert(regulator_drv_vout_get()==32000 && bench_run_ovp_mv==32500);
        assert(regulator_drv_output_set(false)==osOK);
        stopped();
        return 0;
    }
    if(IS("residual"))residual=80;
    bad_pins=IS("shunt");
    broken=IS("readback");
    cancel_at_commit=IS("cancel");
    drop=IS("loss");
    overload=IS("ocp");
    bad_dac=IS("dac");
    if(IS("button_stop")) {inject_at=30;action=7;}
    osStatus_t rc=regulator_drv_output_set(true);
    if(IS("uv")||residual||bad_pins||broken||cancel_at_commit||drop||overload||bad_dac||inject_at) {
        assert(rc!=osOK); stopped(); return 0;
    }
    assert(rc==osOK && targets==1 && gpio_on==1 && voltage_code()==250);
    assert(dac==(IS("low")?406U:3314U) && bench_start_code==(IS("low")?406U:717U));
    for(unsigned i=0;i<120;i++) {
        osDelay(1000);
        regulator_fsm_poll_drv();
        assert(output && regulator_drv_mode_get()==REGULATOR_DRV_OUT_MODE_CV);
    }
    assert(regulator_drv_output_set(true)==osOK && targets==1 && gpio_on==1);
    if (!strncmp(test, "live_", 5)) {
        regs[0xd2] |= 0x40;
        uint32_t before = ticks;
        if (IS("live_ok")) {
            assert(regulator_drv_vout_set(4000)==osOK);
            assert(voltage_code()==400 && regulator_drv_divider()==10);
            assert(targets==3 && output && gpio_on==1 && regs[0xd2]==0x72);
            assert(regulator_drv_vout_set(5000)==osOK);
            assert(voltage_code()==250 && regulator_drv_divider()==20);
            assert(targets==5 && output && gpio_on==1 && regs[0xd2]==0x72);
            assert(dac==3314 && ticks-before<200 && completed_changes==2);
            assert(trace_last.stage==10 && !trace_last.fault && !ack_count);
            return 0;
        }
        droop = IS("live_droop");
        park_timeout = IS("live_timeout");
        if (IS("live_cancel")) {inject_at=ticks+2;action=1;}
        if (IS("live_loss")) {inject_at=ticks+6;action=2;}
        if (IS("live_fault")) {inject_at=ticks+6;action=3;}
        if (IS("live_cc")) regs[0x21]=0x40;
        if (IS("live_write")) fail_write=writes+4;
        if (IS("live_restore")) fail_write=writes+8;
        if (IS("live_readback")) broken=true;
        assert(regulator_drv_vout_set(4000)!=osOK);
        assert(regs[0xd2]==0x72 && gpio_on==1 && trace_last.fault);
        stopped();
        return 0;
    }
    regs[0x21]=0x40; // STATUS_BYTE.OFF stays clear
    regulator_fsm_poll_drv();
    assert(output && regulator_drv_mode_get()==REGULATOR_DRV_OUT_MODE_CC);
    regs[0x21]=0; regulator_fsm_poll_drv();
    assert(output && regulator_drv_mode_get()==REGULATOR_DRV_OUT_MODE_CV);
    if(IS("error")) {
        regs[0x78]=8; regulator_fsm_poll_drv(); assert(!output); regulator_fsm_err();
    } else if(IS("trip")) {
        lm51772_output_cancel(); regulator_start_poll();
    } else if(IS("button")) {
        button_short_press(); assert(!output); regulator_fsm_check_queue();
    } else {
        assert(regulator_drv_ilim_set(500)==osOK && dac==510U);
        assert(regulator_drv_vout_set(10000)==osOK && voltage_code()==500 && targets==2);
        if(IS("divider")) assert(regulator_drv_vout_set(3000)==osOK && voltage_code()==300 && output);
        regulator_output_set(false); assert(!output); regulator_fsm_check_queue();
        stopped();
        assert(regulator_drv_output_set(true)==osOK && output);
        assert(regulator_drv_output_set(false)==osOK);
    }
    stopped();
    return 0;
}
#endif
