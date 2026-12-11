#include "control/protection_control.c"
#include "monitor/protection.c"
#include "button/button_action.c"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint16_t regs[64], physical_flags, delayed_flags;
static bool     gate, inhibited = true, line_low, fail_writes, bad_readback,
                  rearm_race;
static unsigned generation, transactions, fail_at;
static char     response[256];
static size_t   response_len;
static unsigned button_clear_calls, queued_commands, queued_generation;
static bool queued_enable, trip_during_get, clear_during_get;

static uint16_t flags_for(unsigned mask)
{
    return ((mask & 1) ? 16 : 0) | ((mask & 2) ? 64 : 0) |
           ((mask & 4) ? 4 : 0) | ((mask & 8) ? 128 : 0);
}

void lm51772_output_trip(void)
{
    inhibited = true;
    gate      = false;
    generation++;
}

uint32_t lm51772_output_generation(void)
{
    return generation;
}

bool lm51772_alert_active(void)
{
    return line_low;
}

bool lm51772_output_rearm(uint32_t n)
{
    if (rearm_race) {
        lm51772_output_trip();
        line_low = true;
        regs[11] |= 64;
        rearm_race = false;
    }
    if (n != generation || line_low) return false;
    inhibited = false;
    return true;
}

static void try_on(void)
{
    if (!inhibited && !line_low) gate = true;
}

static bool read_reg(Ina229RegisterName reg, uint8_t* b)
{
    if (++transactions == fail_at) return false;
    if (reg == 11)
        assert(!gate); /* ALATCH must NEVER be cleared with PB14 high. */
    uint16_t val = regs[reg];
    if (bad_readback && reg == 14) val ^= 1;
    b[0] = (uint8_t)(val >> 8);
    b[1] = (uint8_t)val;
    if (reg == 11) {
        regs[11] &= 0xF001;
        line_low = false;
    }
    return true;
}

static bool write_reg(Ina229RegisterName reg, uint8_t* b)
{
    if (++transactions == fail_at || fail_writes) return false;
    regs[reg] = ((uint16_t)b[0] << 8) | b[1];
    if (reg == 11) regs[reg] |= 1;
    return true;
}

static void conversion(void)
{
    physical_flags |= delayed_flags;
    delayed_flags = 0;
    regs[11] |= physical_flags;
    if ((int16_t)regs[6] > 10240) regs[11] |= 128;
    if (regs[11] & 0xFC) {
        line_low = true;
        lm51772_output_trip();
    }
}

static void fresh(int temp)
{
    memset(regs, 0, sizeof(regs));
    regs[1]        = 0xFB6A;
    regs[2]        = 3750;
    regs[6]        = (uint16_t)temp;
    physical_flags = 0;
    line_low = gate = false;
    inhibited       = true;
    transactions    = 0;
    ProtectionIo io = {read_reg, write_reg, conversion};
    protection_init(&io);
}

/* Production SCPI adapters use the same core (the monitor wrapper only locks
 * SPI). */
bool monitor_protection_set(ProtectionKind k, uint32_t v)
{
    return protection_set(k, v);
}

uint32_t monitor_protection_get(ProtectionKind k)
{
    return protection_get(k);
}

double monitor_protection_effective(ProtectionKind k)
{
    return protection_effective(k);
}

uint32_t monitor_protection_faults(void)
{
    protection_poll();
    return protection_faults();
}

bool monitor_protection_clear(void)
{
    button_clear_calls++;
    return protection_clear();
}

bool regulator_output_get(void)
{
    if (trip_during_get) {
        physical_flags = 64;
        conversion();
        protection_poll();
        physical_flags = 0;
        if (clear_during_get) assert(protection_clear());
    }
    return gate;
}

void regulator_output_set_generation(bool enabled, uint32_t n)
{
    queued_commands++;
    queued_enable = enabled;
    queued_generation = n;
}

static void dispatch_button_command(void)
{
    /* Same generation/inhibit contract exercised on the real GPIO driver by
     * drivers_native.c; model the delayed RTOS queue consumption here. */
    if (!queued_commands) return;
    gate = queued_enable && queued_generation == generation &&
           !inhibited && !line_low;
    queued_commands = 0;
}

static void check_button(const char* scenario, unsigned mask)
{
    if (!strcmp(scenario, "button_normal")) {
        button_short_press();
        dispatch_button_command();
        assert(gate && !button_clear_calls);
        button_short_press();
        dispatch_button_command();
        assert(!gate && !button_clear_calls);
        return;
    }
    if (!strcmp(scenario, "button_race")) {
        trip_during_get = true;
        clear_during_get = mask != 0;
        button_short_press();
        dispatch_button_command();
        assert(!gate && !button_clear_calls);
        return;
    }
    if (!strcmp(scenario, "button_queued_race")) {
        button_short_press();
        physical_flags = 64;
        conversion();
        protection_poll();
        physical_flags = 0;
        assert(protection_clear());
        dispatch_button_command();
        assert(!gate);
        return;
    }
    if (!strcmp(scenario, "button_hot")) {
        regs[6] = (uint16_t)mask;
        protection_poll();
    }
    else if (!strcmp(scenario, "button_monitor")) {
        protection_io_fault();
    }
    else {
        physical_flags = flags_for(mask);
        conversion();
        protection_poll();
        if (!strcmp(scenario, "button_cleared")) physical_flags = 0;
    }
    assert(faults && !gate);
    button_short_press();
    assert(button_clear_calls == 1 && !queued_commands && !gate);
    if (!strcmp(scenario, "button_cleared")) {
        assert(!faults);
        button_short_press();
        assert(button_clear_calls == 1 && queued_commands == 1);
        dispatch_button_command();
        assert(gate);
    }
    else {
        assert(faults);
        button_short_press();
        assert(button_clear_calls == 2 && !queued_commands && !gate);
    }
}

static size_t scpi_write(scpi_t* c, const char* s, size_t n)
{
    (void)c;
    assert(response_len + n < sizeof(response));
    memcpy(response + response_len, s, n);
    response_len += n;
    response[response_len] = 0;
    return n;
}

static scpi_result_t scpi_flush(scpi_t* c)
{
    (void)c;
    return SCPI_RES_OK;
}

static scpi_interface_t interface = {.write = scpi_write, .flush = scpi_flush};
static const scpi_command_t commands[] = {
    {.pattern  = "CURRent:PROTection:LEVel",
     .callback = SCPI_CurrentProtectionLevel                                        },
    {.pattern  = "CURRent:PROTection:LEVel?",
     .callback = SCPI_CurrentProtectionLevelQ                                       },
    {.pattern  = "CURRent:PROTection:STATe",
     .callback = SCPI_CurrentProtectionState                                        },
    {.pattern  = "CURRent:PROTection:STATe?",
     .callback = SCPI_CurrentProtectionStateQ                                       },
    {.pattern  = "VOLTage:PROTection:LEVel",
     .callback = SCPI_VoltageProtectionLevel                                        },
    {.pattern = "POWer:PROTection:LEVel",      .callback = SCPI_PowerProtectionLevel
    },
    {.pattern  = "POWer:PROTection:LEVel?",
     .callback = SCPI_PowerProtectionLevelQ                                         },
    {.pattern = "OUTPut:PROTection:REASon?",   .callback = SCPI_ProtectionReasonQ
    },
    {.pattern  = "OUTPut:PROTection:TRIPped?",
     .callback = SCPI_ProtectionTrippedQ                                            },
    {.pattern = "OUTPut:PROTection:CLEar",     .callback = SCPI_ProtectionClear     },
    SCPI_CMD_LIST_END
};
static scpi_t       context;
static char         input[256];
static scpi_error_t errors[16];

static void scpi_start(void)
{
    SCPI_Init(
        &context,
        commands,
        &interface,
        scpi_units_def,
        "Everypin",
        "PwrBlock",
        "1126002",
        "test",
        input,
        sizeof(input),
        errors,
        16
    );
}

static bool send(const char* text)
{
    response_len = 0;
    response[0]  = 0;
    SCPI_ErrorClear(&context);
    SCPI_Input(&context, text, strlen(text));
    return SCPI_ErrorCount(&context) == 0;
}

int main(int argc, char** argv)
{
    assert(argc == 3);
    const char* s = argv[1];
    unsigned    n = (unsigned)atoi(argv[2]);
    if (!strcmp(s, "init_failure")) fail_at = n;
    fresh(!strcmp(s, "hot_boot") ? 10240 : 3200);
    if (!strncmp(s, "button_", 7)) {
        check_button(s, n);
    }
    else if (!strcmp(s, "defaults")) {
        assert(!faults && !inhibited && !gate);
        assert(
            regs[12] == 30000 && regs[14] == 10560 && regs[17] == 14080 &&
            regs[16] == 10240
        );
        assert((regs[11] & 0xF000) == 0xA000);
        assert(regs[1] == 0xFB6A); /*16 averages,1052 us V/I/T unchanged.*/
        try_on();
        assert(gate);
    }
    else if (!strcmp(s, "trip")) {
        try_on();
        assert(gate);
        physical_flags = flags_for(n);
        conversion();
        assert(!gate);
        protection_poll();
        assert(faults == n);
        try_on();
        assert(!gate);
        physical_flags = 0;
        conversion();
        protection_poll();
        assert(faults == n);
        assert(protection_clear());
        assert(!gate && !faults);
        try_on();
        assert(gate);
    }
    else if (!strcmp(s, "clear_averaged_fault")) {
        physical_flags = flags_for(n);
        conversion();
        protection_poll();
        physical_flags = 0;
        delayed_flags = flags_for(n); /* New averaged fault arrives during recheck. */
        assert(!protection_clear());
        assert((faults & n) == n && !gate && inhibited);
        physical_flags = 0;
        assert(protection_clear());
        assert(!faults && !gate); /* Clearing still never enables output. */
    }
    else if (!strcmp(s, "lost_slowalert")) {
        regs[11] &= ~(1U << 13);
        assert(!protection_clear());
        assert(faults & PROT_MONITOR);
        try_on();
        assert(!gate);
    }
    else if (!strcmp(s, "hot_boot")) {
        assert(faults & PROT_OTP);
        try_on();
        assert(!gate);
        assert(!protection_clear());
    }
    else if (!strcmp(s, "hot_clear") || !strcmp(s, "cool_no_clear")) {
        regs[6] = 10240;
        protection_poll();
        assert(faults & PROT_OTP);
        assert(!protection_clear());
        regs[6] = 10239;
        protection_poll();
        try_on();
        assert(!gate && faults);
        assert(protection_clear());
        assert(!gate && !faults);
    }
    else if (!strcmp(s, "negative_temperature")) {
        regs[6] = (uint16_t)-1280;
        protection_poll();
        assert(!faults);
        try_on();
        assert(gate);
    }
    else if (!strcmp(s, "limits")) {
        ProtectionKind k = (ProtectionKind)n;
        assert(!protection_set(k, minimum[k] - 1));
        assert(!protection_set(k, maximum[k] + 1));
        assert(!protection_set(k, minimum[k] + 1));
        assert(!protection_set(PROT_TEMPERATURE, 80000));
        for (unsigned v = minimum[k]; v <= maximum[k]; v += 10) {
            assert(protection_set(k, v));
            assert(requested[k] == v);
            double actual = protection_effective(k), target = v / 1000.0;
            double tolerance = k == PROT_POWER   ? 1.0 / 256 :
                               k == PROT_VOLTAGE ? .003125 / 2 :
                                                   .000001;
            assert(fabs(actual - target) <= tolerance + 1e-10);
            for (unsigned j = 0; j < 4; j++)
                if (j != n) assert(requested[j] == defaults[j]);
        }
        assert(!gate);
    }
    else if (!strcmp(s, "init_failure")) {
        assert(faults & PROT_MONITOR);
        try_on();
        assert(!gate);
    }
    else if (!strcmp(s, "read_failure")) {
        try_on();
        fail_at = transactions + 1;
        protection_poll();
        assert(faults & PROT_MONITOR);
        assert(!gate);
    }
    else if (!strcmp(s, "write_failure") || !strcmp(s, "bad_readback")) {
        try_on();
        fail_writes  = !strcmp(s, "write_failure");
        bad_readback = !strcmp(s, "bad_readback");
        assert(!protection_set(PROT_VOLTAGE, 10000));
        assert(faults & PROT_MONITOR && !gate);
    }
    else if (!strcmp(s, "set_poll_failure")) {
        fail_at = transactions + 4; /* capture, write, readback, then config poll */
        assert(!protection_set(PROT_VOLTAGE, 10000));
        assert(faults & PROT_MONITOR);
        assert(!gate);
    }
    else if (!strcmp(s, "monitor_reset") || !strcmp(s, "threshold_drift")) {
        try_on();
        regs[!strcmp(s, "monitor_reset") ? 1 : 14] = 0;
        protection_poll();
        assert(faults & PROT_MONITOR && !gate);
        assert(!protection_clear());
    }
    else if (!strcmp(s, "edit_latched")) {
        physical_flags = 64;
        conversion();
        protection_poll();
        physical_flags = 0;
        assert(protection_set(PROT_CURRENT, 2000));
        assert(faults & PROT_OCP);
        try_on();
        assert(!gate);
    }
    else if (!strcmp(s, "clear_race")) {
        physical_flags = 64;
        conversion();
        protection_poll();
        physical_flags = 0;
        rearm_race     = true;
        assert(!protection_clear());
        try_on();
        assert(!gate && faults);
    }
    else if (!strcmp(s, "scpi_valid")) {
        scpi_start();
        assert(send("CURR:PROT:LEV 0.01\n"));
        assert(requested[1] == 10);
        assert(send("VOLT:PROT:LEV 23.50\n"));
        assert(requested[0] == 23500);
        assert(send("POW:PROT:LEV 0.01\n"));
        assert(regs[17] == 1);
        assert(send("POW:PROT:LEV?\n"));
        assert(fabs(atof(response) - .0078125) < 1e-8);
        assert(send("CURR:PROT:LEV? MIN\n"));
        assert(fabs(atof(response) - .01) < 1e-8);
    }
    else if (!strcmp(s, "scpi_opp_110")) {
        scpi_start();
        assert(send("POW:PROT:LEV? MAX\n"));
        assert(fabs(atof(response) - 110.0) < 1e-8);
        assert(send("POW:PROT:LEV 96\n"));
        assert(regs[17] == 12288);
        assert(send("POW:PROT:LEV 110\n"));
        assert(regs[17] == 14080);
        assert(send("POW:PROT:LEV?\n"));
        assert(fabs(atof(response) - 110.0) < 1e-8);
        assert(!send("POW:PROT:LEV 110.01\n"));
        assert(regs[17] == 14080 && requested[2] == 110000);
        assert(requested[0] == 33000 && requested[1] == 5000);
        assert(!gate && !faults);
    }
    else if (!strcmp(s, "scpi_invalid")) {
        scpi_start();
        const char* invalid[] = {
            "CURR:PROT:STAT OFF\n",
            "CURR:PROT:LEV -1\n",
            "CURR:PROT:LEV NAN\n",
            "CURR:PROT:LEV INF\n",
            "CURR:PROT:LEV MAX\n",
            "CURR:PROT:LEV 0.015\n",
            "CURR:PROT:LEV 6\n",
            "VOLT:PROT:LEV 34\n",
            "POW:PROT:LEV 110.01\n",
            "CURR:PROT:LEV 1V\n"
        };
        for (unsigned j = 0; j < sizeof(invalid) / sizeof(*invalid); j++)
            assert(!send(invalid[j]));
        assert(
            requested[0] == 33000 && requested[1] == 5000 &&
            requested[2] == 110000
        );
    }
    else if (!strcmp(s, "scpi_faults")) {
        scpi_start();
        physical_flags = flags_for(15);
        conversion();
        assert(send("OUTP:PROT:REAS?\n"));
        assert(strstr(response, "OVP|OCP|OPP|OTP"));
        assert(send("OUTP:PROT:TRIP?\n"));
        assert(atoi(response) == 15);
        assert(!send("OUTP:PROT:CLE\n"));
        physical_flags = 0;
        assert(send("OUTP:PROT:CLE\n"));
        assert(!gate && !faults);
    }
    else
        assert(!"unknown scenario");
    return 0;
}
