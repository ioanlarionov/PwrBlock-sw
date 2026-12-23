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
    fresh();
    off();
    assert((regs[0xd2] & 0x3f) == 0x32);
    if (!strcmp(name, "cold_boot")) {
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
