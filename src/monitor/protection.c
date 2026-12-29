/* INA229 hardware comparators + MCU-held output interlock.
 * TI INA229 Rev.A: SOVL 5uV, BOVL 3.125mV, TEMP 7.8125mC,
 * POWER limit = 256 * 3.2 * (5 / 2^19) = 1/128 W.
 * Measuring shunt is 30mOhm, independent of LM51772 current limiting.
 */
#include "protection.h"
#include "config/protection_limits.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include <stddef.h>

#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
// Compare each conversion, not the 16-sample average. Keep ALERT latched.
#define ALERT_CONFIG      0x8000U
#ifdef Q10_CONTINUOUS
// Preserve the last commissioning image's power-up thresholds. The host
// sets operating thresholds with the usual protection commands at OFF.
#define CURRENT_LIMIT_MA 400U
#define BUS_LIMIT_MV 9000U
#define BENCH_OCP_MAX_MA PWRBLOCK_OCP_MAX_MA
#define BENCH_OVP_MAX_MV PWRBLOCK_OVP_MAX_MV
#else
#include "config/bench_limits.h"
#define CURRENT_LIMIT_MA  BENCH_OCP_MA
#define BUS_LIMIT_MV      BENCH_OVP_MV
#endif
#define ADC_READBACK      0xF140U
#else
#define ALERT_CONFIG      0xA000U /* ALATCH=1, SLOWALERT=1, active-low */
#define CURRENT_LIMIT_MA  PWRBLOCK_OCP_MAX_MA
#define BUS_LIMIT_MV      PWRBLOCK_OVP_MAX_MV
#define ADC_READBACK      0xFB6AU
#endif
#define ALERT_CONFIG_MASK 0xF000U
#define TEMP_80C          10240
static const uint32_t           minimum[]   = {1000, 10, 10, 80000};
/* Owner-authorized 1126002 diagnostic threshold (2026-12-11).
 * OPP margin only: CV/CC limits and PD working-power budget are unchanged. */
#ifndef BENCH_OCP_MAX_MA
#define BENCH_OCP_MAX_MA CURRENT_LIMIT_MA
#endif
#ifndef BENCH_OVP_MAX_MV
#define BENCH_OVP_MAX_MV BUS_LIMIT_MV
#endif
static const uint32_t           maximum[]   = {BENCH_OVP_MAX_MV, BENCH_OCP_MAX_MA, 110000, 80000};
static const uint32_t           defaults[]  = {BUS_LIMIT_MV, CURRENT_LIMIT_MA, 110000, 80000};
static const Ina229RegisterName registers[] = {
    INA229_REG_BOVL,
    INA229_REG_SOVL,
    INA229_REG_PWR_LIMIT,
    INA229_REG_TEMP_LIMIT
};
static uint32_t     requested[4], faults;
static uint16_t     thresholds[4];
static bool         ready;
static ProtectionIo bus;

static uint16_t encode(ProtectionKind kind, uint32_t m)
{
    switch (kind) {
        case PROT_VOLTAGE: return (uint16_t)((m * 8U + 12U) / 25U);
        case PROT_CURRENT: return (uint16_t)(m * 6U);
        case PROT_POWER: return (uint16_t)((m * 128U + 500U) / 1000U);
        case PROT_TEMPERATURE: return TEMP_80C;
        default: return 0;
    }
}

static bool read16(Ina229RegisterName reg, uint16_t* value)
{
    uint8_t b[2];
    if (!bus.read(reg, b)) return false;
    *value = ((uint16_t)b[0] << 8) | b[1];
    return true;
}

static bool write16(Ina229RegisterName reg, uint16_t value)
{
    uint8_t b[2] = {(uint8_t)(value >> 8), (uint8_t)value};
    return bus.write(reg, b);
}

static bool verified(Ina229RegisterName reg, uint16_t value)
{
    uint16_t actual;
    if (!write16(reg, value) || !read16(reg, &actual) || actual != value)
        return false;
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
    if (reg == INA229_REG_SOVL) {
        uint16_t negative = (uint16_t)(0U - value);
        return write16(INA229_REG_SUVL, negative) &&
               read16(INA229_REG_SUVL, &actual) && actual == negative;
    }
#endif
    return true;
}

static void trip(uint32_t reason)
{
    lm51772_output_trip();
    faults |= reason;
}

void protection_io_fault(void)
{
    trip(PROT_MONITOR);
}

uint32_t protection_faults(void)
{
    return faults;
}

static uint32_t decode(uint16_t diag)
{
    uint32_t result = 0;
    if (diag & (1U << 4)) result |= PROT_OVP;
    if (diag & (1U << 6)) result |= PROT_OCP;
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
    if (diag & (1U << 5)) result |= PROT_OCP;
#else
    if (diag & (1U << 5)) result |= PROT_MONITOR;
#endif
    if (diag & (1U << 2)) result |= PROT_OPP;
    if (diag & (1U << 7)) result |= PROT_OTP;
    if (!(diag & 1U) || (diag & ((1U << 9) | (1U << 3))))
        result |= PROT_MONITOR;
    return result;
}

/* Caller has already forced PB14 LOW before this read clears ALATCH. */
static bool capture(void)
{
    uint16_t diag;
    if (!read16(INA229_REG_DIAG_ALRT, &diag)) {
        protection_io_fault();
        return false;
    }
    faults |= decode(diag);
    if ((diag & ALERT_CONFIG_MASK) != ALERT_CONFIG) {
        protection_io_fault();
        return false;
    }
    return true;
}

static bool check_configuration(void)
{
    uint16_t value;
    /* Detect monitor resets, range changes and lost threshold writes. */
    if (!read16(INA229_REG_CONFIG, &value) || (value & 0x0010U) ||
        !read16(INA229_REG_ADC_CONFIG, &value) || value != ADC_READBACK ||
        !read16(INA229_REG_SHUNT_CAL, &value) || value != 3750U)
        return false;
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
    if (!read16(INA229_REG_SUVL, &value) ||
        value != (uint16_t)(0U - thresholds[PROT_CURRENT])) return false;
#endif
    for (unsigned i = 0; i < 4; i++)
        if (!read16(registers[i], &value) || value != thresholds[i])
            return false;
    return true;
}

static bool temperature(int16_t* temp)
{
    uint16_t raw;
    if (!read16(INA229_REG_DIETEMP, &raw)) {
        protection_io_fault();
        return false;
    }
    *temp = (int16_t)raw;
    return true;
}

void protection_init(const ProtectionIo* io)
{
    bus    = *io;
    ready  = false;
    faults = 0;
    lm51772_output_trip();
    for (unsigned i = 0; i < 4; i++) {
        requested[i]  = defaults[i];
        thresholds[i] = encode((ProtectionKind)i, defaults[i]);
        if (!verified(registers[i], thresholds[i])) {
            protection_io_fault();
            return;
        }
    }
    /* Never read a latched diagnostic register with the output enabled. */
    if (!write16(INA229_REG_DIAG_ALRT, ALERT_CONFIG) || !capture()) {
        protection_io_fault();
        return;
    }
    /* Wait for a fresh complete averaged V/I/T window, including hot boot. */
    bus.wait_conversion();
    if (!check_configuration()) {
        protection_io_fault();
        return;
    }
    ready = true;
    protection_poll();
    if (!faults) lm51772_output_rearm(lm51772_output_generation());
}

void protection_poll(void)
{
    if (!ready) return;
    if (!check_configuration()) {
        protection_io_fault();
        return;
    }
    int16_t temp;
    if (!temperature(&temp)) return;
    if (temp >= TEMP_80C)
        trip(PROT_OTP); /* equality must also inhibit reset/ON */
    if (lm51772_alert_active()) {
        lm51772_output_trip();
        uint32_t previous = faults;
        if (capture() && faults == previous && !faults) protection_io_fault();
    }
    /* Faults and GPIO inhibit never clear here, even after cooling/unloading.
     */
}

bool protection_set(ProtectionKind kind, uint32_t value)
{
    if (!ready || (unsigned)kind >= PROT_TEMPERATURE || value < minimum[kind] ||
        value > maximum[kind] || value % 10U)
        return false;
    /* Configuration leaves output OFF and requires a new ON. */
    lm51772_output_trip();
    if (!capture()) return false;
    uint16_t threshold = encode(kind, value);
    if (!verified(registers[kind], threshold)) {
        protection_io_fault();
        return false;
    }
    thresholds[kind] = threshold;
    requested[kind]  = value;
    bus.wait_conversion();
    protection_poll();
    if (!faults) lm51772_output_rearm(lm51772_output_generation());
    return !(faults & PROT_MONITOR);
}

bool protection_clear(void)
{
    /* Also invalidate ON commands queued before reset. */
    lm51772_output_trip();
    if (!ready || !capture()) return false;
    bus.wait_conversion();
    if (!check_configuration()) {
        protection_io_fault();
        return false;
    }
    int16_t temp;
    if (!temperature(&temp)) return false;
    /* Latch captures any still-present comparator condition during this full
     * cycle. */
    uint16_t diag;
    if (!read16(INA229_REG_DIAG_ALRT, &diag)) {
        protection_io_fault();
        return false;
    }
    uint32_t active = decode(diag);
    if ((diag & ALERT_CONFIG_MASK) != ALERT_CONFIG) active |= PROT_MONITOR;
    if (temp >= TEMP_80C) active |= PROT_OTP;
    faults |= active;
    /* Communication/configuration failure requires restart; don't silently
     * trust it. */
    if (active || (faults & PROT_MONITOR)) return false;
    uint32_t generation = lm51772_output_generation();
    if (!lm51772_output_rearm(generation)) return false;
    faults = 0; /* rearm never raises PB14 */
    return true;
}

uint32_t protection_get(ProtectionKind kind)
{
    return (unsigned)kind <= PROT_TEMPERATURE ? requested[kind] : 0;
}

uint32_t protection_min(ProtectionKind kind)
{
    return (unsigned)kind <= PROT_TEMPERATURE ? minimum[kind] : 0;
}

uint32_t protection_max(ProtectionKind kind)
{
    return (unsigned)kind <= PROT_TEMPERATURE ? maximum[kind] : 0;
}

double protection_effective(ProtectionKind kind)
{
    switch (kind) {
        case PROT_VOLTAGE: return thresholds[kind] * 0.003125;
        case PROT_CURRENT: return thresholds[kind] / 6000.0;
        case PROT_POWER: return thresholds[kind] / 128.0;
        case PROT_TEMPERATURE: return 80.0;
        default: return 0;
    }
}
