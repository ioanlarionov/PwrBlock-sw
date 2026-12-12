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

#include "calib_const.h"

#include "storage.h"
#include "storage_def.h"
#include <stddef.h>
#include <string.h>

enum {
    BASE = STORAGE_CALIB_CONST_START + STORAGE_IS_INIT_FLAG_SIZE,
    LEGACY_SIZE = offsetof(CalibConstProperties_t, low_slope),
    LOW_SIZE = sizeof(CalibConstProperties_t) - LEGACY_SIZE
};
_Static_assert(LEGACY_SIZE == 16 && LOW_SIZE == 12, "calibration EEPROM layout");
_Static_assert(STORAGE_TOTAL_SIZE <= 128, "stay within writable EEPROM");

// Domain-separated CRC32 covers only the additional DIV10 record.
static uint32_t low_crc(const CalibConst_t* c)
{
    uint32_t crc = 0x44495631U;
    for (unsigned i = LEGACY_SIZE; i < offsetof(CalibConstProperties_t, low_crc); i++) {
        crc ^= c->raw[i];
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
    return ~crc;
}

static bool low_valid(const CalibConst_t* c)
{
    return c->val.low_slope >= 0.8F && c->val.low_slope <= 1.2F &&
           c->val.low_offset >= -500.F && c->val.low_offset <= 500.F;
}


const float CALIB_CONST_DEFAULT_SLOPE  = 1.0F;
const float CALIB_CONST_DEFAULT_OFFSET = 0.0F;

static void calib_const_set_defaults(CalibConst_t* instance)
{
    instance->val.v_slope  = CALIB_CONST_DEFAULT_SLOPE;
    instance->val.v_offset = CALIB_CONST_DEFAULT_OFFSET;
    instance->val.low_slope = CALIB_CONST_DEFAULT_SLOPE;
    instance->val.low_offset = CALIB_CONST_DEFAULT_OFFSET;
    instance->val.i_slope  = CALIB_CONST_DEFAULT_SLOPE;
    instance->val.i_offset = CALIB_CONST_DEFAULT_OFFSET;
}

osStatus_t calib_const_init(CalibConst_t* instance)
{
    uint8_t addr = STORAGE_CALIB_CONST_START;
    uint8_t cfg;
    if (storage_read(addr, &cfg, STORAGE_IS_INIT_FLAG_SIZE) != osOK) {
        // EEPROM read failed: fall back to neutral coeffs so calibration
        // does not scale by stale/uninitialized values
        calib_const_set_defaults(instance);
        return osError;
    };

    if (cfg == STORAGE_IS_INIT_FALSE) {
        // In case of empty (not inited) EEPROM
        calib_const_set_defaults(instance);

        if (calib_const_store(instance) != osOK) {
            return osError;
        };

        cfg = STORAGE_IS_INIT_TRUE;
        if (storage_write(addr, &cfg, STORAGE_IS_INIT_FLAG_SIZE) != osOK) {
            return osError;
        }
    }
    else {
        if (calib_const_recall(instance) != osOK) {
            // EEPROM read failed: fall back to neutral coeffs so
            // calibration does not scale by stale/uninitialized values
            calib_const_set_defaults(instance);
            return osError;
        };
    }

    return osOK;
}

osStatus_t calib_const_store(CalibConst_t* src)
{
    if (!low_valid(src)) return osError;
    CalibConst_t previous;
    if (storage_read(BASE, previous.raw, sizeof previous.raw) != osOK) return osError;
    src->val.low_crc = low_crc(src);
    // DIV10-only calibration must not rewrite voltage DIV20 or current data.
    if (memcmp(previous.raw, src->raw, LEGACY_SIZE) &&
        storage_write(BASE, src->raw, LEGACY_SIZE) != osOK) return osError;
    if (memcmp(previous.raw + LEGACY_SIZE, src->raw + LEGACY_SIZE, LOW_SIZE) &&
        storage_write(BASE + LEGACY_SIZE, src->raw + LEGACY_SIZE, LOW_SIZE) != osOK)
        return osError;
    if (storage_read(BASE, previous.raw, sizeof previous.raw) != osOK) return osError;
    return memcmp(previous.raw, src->raw, sizeof previous.raw) ? osError : osOK;
}

osStatus_t calib_const_recall(CalibConst_t* dst)
{
    if (storage_read(BASE, dst->raw, sizeof dst->raw) != osOK) return osError;
    if (dst->val.low_crc != low_crc(dst) || !low_valid(dst)) {
        // Old firmware only stored DIV20 and current. Migrate in RAM.
        dst->val.low_slope = dst->val.v_slope;
        dst->val.low_offset = dst->val.v_offset;
    }
    return osOK;
}
