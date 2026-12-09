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

#include "ntc.h"

#include "middleware/adc_mgr/adc_mgr.h"

// CMFX 103F3435 approval sheet, 2020-11-12, R/T table pp. 10-13.
// Nominal resistance in ohms at each integer degree from -40 to +125 C.
// Source and independent regression data: tests/ntc/README.md.
static const float CMFX_R_OHM[] = {
    200225.0F, 189524.0F, 179449.0F, 169961.0F, 161022.0F, 152600.0F,
    144661.0F, 137176.0F, 130117.0F, 123457.0F, 117173.0F, 111241.0F,
    105640.0F, 100351.0F, 95354.0F, 90632.0F, 86168.0F, 81948.0F,
    77956.0F, 74180.0F, 70607.0F, 67225.0F, 64022.0F, 60989.0F,
    58116.0F, 55393.0F, 52812.0F, 50366.0F, 48045.0F, 45844.0F,
    43755.0F, 41772.0F, 39890.0F, 38103.0F, 36405.0F, 34792.0F,
    33259.0F, 31802.0F, 30416.0F, 29098.0F, 27844.0F, 26651.0F,
    25515.0F, 24434.0F, 23404.0F, 22423.0F, 21488.0F, 20598.0F,
    19749.0F, 18939.0F, 18167.0F, 17431.0F, 16728.0F, 16057.0F,
    15417.0F, 14806.0F, 14222.0F, 13664.0F, 13131.0F, 12621.0F,
    12134.0F, 11669.0F, 11224.0F, 10798.0F, 10390.0F, 10000.0F,
    9627.0F, 9269.0F, 8927.0F, 8599.0F, 8285.0F, 7984.0F,
    7695.0F, 7419.0F, 7153.0F, 6899.0F, 6655.0F, 6421.0F,
    6196.0F, 5980.0F, 5773.0F, 5575.0F, 5384.0F, 5200.0F,
    5024.0F, 4855.0F, 4692.0F, 4535.0F, 4385.0F, 4240.0F,
    4101.0F, 3967.0F, 3838.0F, 3714.0F, 3595.0F, 3480.0F,
    3369.0F, 3262.0F, 3160.0F, 3061.0F, 2965.0F, 2873.0F,
    2785.0F, 2699.0F, 2617.0F, 2537.0F, 2461.0F, 2387.0F,
    2315.0F, 2246.0F, 2180.0F, 2116.0F, 2054.0F, 1994.0F,
    1936.0F, 1880.0F, 1826.0F, 1774.0F, 1724.0F, 1675.0F,
    1628.0F, 1582.0F, 1538.0F, 1495.0F, 1454.0F, 1414.0F,
    1375.0F, 1338.0F, 1302.0F, 1267.0F, 1233.0F, 1200.0F,
    1168.0F, 1137.0F, 1108.0F, 1079.0F, 1051.0F, 1023.0F,
    997.0F, 971.0F, 947.0F, 923.0F, 899.0F, 877.0F,
    855.0F, 833.0F, 813.0F, 793.0F, 773.0F, 754.0F,
    736.0F, 718.0F, 701.0F, 684.0F, 668.0F, 652.0F,
    637.0F, 622.0F, 607.0F, 593.0F, 579.0F, 566.0F,
    553.0F, 540.0F, 528.0F, 516.0F,
};

static const float NTC_VREF = 2.5F;
static const float NTC_R_BALANCE = 10000.0F;
static const float NTC_V_TOLERANCE = 0.0001F;

int32_t ntc_temp_from_resistance(float resistance_ohm)
{
    const uint32_t last = sizeof(CMFX_R_OHM) / sizeof(CMFX_R_OHM[0]) - 1U;
    // Do not extrapolate beyond the sensor's rated range. Invalid/shorted
    // resistance is represented at the hot endpoint, not as a valid cold value.
    if (!(resistance_ohm > CMFX_R_OHM[last])) {
        return 125000;
    }
    if (resistance_ohm >= CMFX_R_OHM[0]) {
        return -40000;
    }
    uint32_t low = 0U;
    uint32_t high = last;
    while (high - low > 1U) {
        uint32_t mid = low + (high - low) / 2U;
        if (resistance_ohm > CMFX_R_OHM[mid]) {
            high = mid;
        }
        else {
            low = mid;
        }
    }
    float fraction = (CMFX_R_OHM[low] - resistance_ohm) /
                     (CMFX_R_OHM[low] - CMFX_R_OHM[high]);
    return (int32_t)(((float)low - 40.0F + fraction) * 1000.0F);
}

int32_t ntc_temp_get(void)
{
    float ntc_v = adc_manager_read(ADC_MNG_CH_VUSB_NTC_IN);
    // Preserve the existing voltage guard; ADC/open/short diagnosis is separate
    // from this nominal curve correction. Endpoint values are not fault codes.
    if (ntc_v <= NTC_V_TOLERANCE) {
        ntc_v = NTC_V_TOLERANCE;
    }
    if (ntc_v >= NTC_VREF - NTC_V_TOLERANCE) {
        ntc_v = NTC_VREF - NTC_V_TOLERANCE;
    }
    float ntc_r = NTC_R_BALANCE * ((NTC_VREF / ntc_v) - 1.0F);
    return ntc_temp_from_resistance(ntc_r);
}
