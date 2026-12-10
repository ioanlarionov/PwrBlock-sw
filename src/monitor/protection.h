#pragma once
#include "bsp/drivers/ina229/ina229.h"
#include <stdbool.h>
#include <stdint.h>

/* Public fault bitmap; combinations are retained until explicit clear. */
enum
{
    PROT_OVP     = 1,
    PROT_OCP     = 2,
    PROT_OPP     = 4,
    PROT_OTP     = 8,
    PROT_MONITOR = 16
};

typedef enum
{
    PROT_VOLTAGE,
    PROT_CURRENT,
    PROT_POWER,
    PROT_TEMPERATURE
} ProtectionKind;

typedef struct
{
    bool (*read)(Ina229RegisterName reg, uint8_t* data);
    bool (*write)(Ina229RegisterName reg, uint8_t* data);
    void (*wait_conversion)(void);
} ProtectionIo;

/* All functions serialized by the monitor I/O mutex. No SPI from ISR. */
void     protection_init(const ProtectionIo* io);
void     protection_poll(void);
void     protection_io_fault(void);
uint32_t protection_faults(void);
bool     protection_clear(void);
bool     protection_set(ProtectionKind kind, uint32_t milliunits);
uint32_t protection_get(ProtectionKind kind);
uint32_t protection_min(ProtectionKind kind);
uint32_t protection_max(ProtectionKind kind);
double   protection_effective(ProtectionKind kind);
