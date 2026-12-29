/* Run the real commissioning code against the existing register/RTOS fake. */
#define Q10_COMMISSIONING
#define main legacy_cases
#include "test_native.c"
#undef main
#include "button/button_action.c"

uint32_t monitor_protection_faults(void) { return 0; }
bool monitor_protection_clear(void) { assert(0); return false; }

static unsigned samples, bad_sample;
static int32_t residual;
static bool wrong_path, bad_spi;
bool lm51772_shunt_20mohm_selected(void) { return !wrong_path; }

bool monitor_start_vbus(int32_t *mv)
{
    if (bad_spi) return false;
    ++samples;
    bool running = (regs[0xd0] & 1) != 0;
    *mv = running ? (int32_t)voltage_code() * (regs[0xd8] & 128 ? 20 : 10) : residual;
    if (samples == bad_sample) *mv = running ? 0 : 5000;
    return true;
}

static void start(void)
{
    assert(regulator_drv_output_set(true) == osOK);
    assert(output && regulator_start_trace().phase == START_RUNNING && (regs[0xd0] & 1));
}

static void off(void)
{
    assert(!output && (!(regs[0xd0] & 1) || !lm_en));
}

static void rejected(void)
{
    assert(regulator_drv_output_set(true) != osOK);
    off();
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *name = argv[1];
    if (!strncmp(name, "uv_", 3)) boot_flags = 8;
    if (!strcmp(name, "uv_mixed")) boot_flags |= 0x10;
    fresh();
    off();
    assert((regs[0xd2] & 0x3f) == 0x32);
    assert(regs[0x81] == 0 && !ack_count);
    if (!strcmp(name, "dual_off")) {
        regs[0x81] = 0x81;
        regs[0xd0] = 0x33;
        assert(regulator_drv_output_set(false) == osOK);
        assert(regs[0x81] == 0x80 && regs[0xd0] == 0x32 && !gpio_on);
        regs[0x81] = 1;
        fail_write = writes + 1;
        assert(regulator_drv_output_set(false) != osOK);
        assert(!lm_en && !regs[0x81]);
    } else if (!strcmp(name, "stuck_second")) {
        stuck_en2 = true;
        rejected();
        assert(!lm_en && !gpio_on);
    } else if (!strcmp(name, "forced")) {
        regs[0x81] = 2;
        rejected();
        assert(regs[0x81] == 0 && !gpio_on && !lm_en);
    } else if (!strncmp(name, "uv_", 3)) {
        uint32_t uv[6];
        assert(regulator_uv_snapshot(uv) && uv[0] == (0x40|boot_flags) && !uv[1]);
        assert(uv[3] == uv[0] && uv[4] == uv[0] && !uv[5]);
        if (!strcmp(name, "uv_clean")) {
            assert(regulator_drv_clear_faults() == osOK && ack_count == 1);
            assert(regs[0x78] == 0x40 && !output);
            assert(regulator_drv_clear_faults() != osOK && ack_count == 1);
            start();
        } else {
            if (!strcmp(name, "uv_sticky")) sticky_uv = true;
            if (!strcmp(name, "uv_residual")) residual = 51;
            if (!strcmp(name, "uv_no_pd")) states[SYS_STATUS_SRC_PWR_IN] = SYS_STATUS_OFF;
            if (!strcmp(name, "uv_late")) { inject_at=150; action=4; }
            if (!strcmp(name, "uv_during")) { inject_at=40; action=2; }
            if (!strcmp(name, "uv_en2")) regs[0x81] = 1;
            assert(regulator_drv_clear_faults() != osOK);
            assert(ack_count == (unsigned)(sticky_uv || !strcmp(name, "uv_late")));
            assert(regulator_drv_clear_faults() != osOK);
            rejected();
            assert(!gpio_on);
        }
    } else if (!strcmp(name, "cold_boot")) {
        assert(lm_en && shunt_init_calls == 1 && gpio_on == 0 && !ticks);
    } else if (!strcmp(name, "order")) {
        start();
        assert(samples == 6 && voltage_code() == 250 && gpio_on == 1);
        assert(ticks >= 2600 + 5 * 110 + 17 * 5);
        assert(regulator_start_trace().terminal_mv == 5000);
        unsigned gate = event_count, enable = 0, code_writes = 0;
        for (unsigned j = 0; j < event_count; ++j) {
            if (events[j] == 1) gate = j;
            if (events[j] == 400 + 0xd0) enable = j;
            if (events[j] == 400 + 0x0c) ++code_writes;
        }
        assert(gate < enable && code_writes == 18);
        start();
        assert(gpio_on == 1);
        regulator_output_set(false);
        assert(!output);
        regulator_fsm_check_queue();
        off();
    } else if (!strcmp(name, "button")) {
        button_short_press();
        inject_at = 110; action = 7;
        regulator_fsm_check_queue();
        assert(!gpio_on && regulator_start_trace().phase == START_CANCELLED);
        regulator_fsm_check_queue();
        off();
    } else if (!strcmp(name, "restart")) {
        start();
        regulator_output_set(false);
        regulator_fsm_check_queue();
        off();
        clear_trace();
        residual = 4900;
        rejected();
        assert(!gpio_on);
        residual = 0;
        start();
    } else if (!strcmp(name, "range")) {
        start();
        const unsigned targets[] = {4000, 4020, 3300, 5000};
        for (unsigned i = 0; i < 4; ++i) {
            clear_trace();
            unsigned old_ticks = ticks;
            assert(regulator_drv_vout_set(targets[i]) == osOK);
            assert(output && gpio_on == 1 && ticks-old_ticks >= 2600);
            assert(voltage_code() * regulator_drv_divider() == targets[i]);
        }
    } else if (!strcmp(name, "residual") || !strcmp(name, "negative")) {
        residual = *name == 'r' ? 51 : -51;
        rejected();
        assert(!gpio_on && regulator_start_trace().phase == START_RESIDUAL);
    } else if (!strcmp(name, "spi")) {
        bad_spi = true;
        rejected();
        assert(!gpio_on);
    } else if (!strcmp(name, "tracking")) {
        for (bad_sample = 1; bad_sample <= 6; ++bad_sample) {
            fresh(); samples = 0;
            rejected();
            if (bad_sample <= 2) assert(!gpio_on);
            if (bad_sample <= 3) assert(!(regs[0xd0]&1) && voltage_code() == 165);
        }
    } else if (!strcmp(name, "inhibit")) {
        wrong_path = true;
        rejected();
        wrong_path = false;
        regs[0x78] = 8; rejected();
        assert((regs[0x78] & 8) != 0);
        regs[0x78] = 0;
        states[SYS_STATUS_SRC_PWR_IN] = SYS_STATUS_OFF;
        rejected();
        assert(!gpio_on);
    } else if (!strcmp(name, "missing_off")) {
        action = 6; inject_at = 2600;
        rejected();
        assert(!gpio_on && regulator_start_trace().lm_status == 0);
    } else if (!strcmp(name, "faults")) {
        const unsigned times[] = {5,2600,2710,2715,2820,2825,2935,3070};
        for (unsigned n = 0; n < sizeof(times)/sizeof(*times); ++n) {
            for (unsigned fault = 1; fault <= 5; ++fault) {
                fresh(); inject_at = times[n]; action = fault;
                rejected();
                if (inject_at <= 2710) assert(!gpio_on);
            }
        }
    } else if (!strcmp(name, "cancel_queue")) {
        regulator_output_set(true);
        lm51772_output_cancel();
        regulator_fsm_check_queue();
        assert(!gpio_on);
        off();
        start();
        lm51772_output_cancel();
        regulator_start_poll();
        off();
    } else if (!strcmp(name, "bus")) {
        start();
        const unsigned nr = reads, nw = writes;
        for (unsigned n = 1; n <= nr + nw; ++n) {
            fresh();
            if (n <= nr) fail_read = n;
            else fail_write = n - nr;
            rejected();
        }
    } else if (!strcmp(name, "off_bus")) {
        start();
        clear_trace();
        fail_read = 1;
        assert(regulator_drv_output_set(false) != osOK);
        assert(events[0] == 0 && !lm_en);
        off();
    } else assert(!"unknown case");
    return 0;
}
