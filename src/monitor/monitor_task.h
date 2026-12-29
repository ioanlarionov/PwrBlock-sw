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

#pragma once

#include <stdbool.h>
#include <stdint.h>

void monitor_app_task(void* argument);

/**
 * @brief Safe getter of Vbus voltage (output).
 *
 * @return uint32_t Value in millivolts.
 */
uint32_t monitor_vsbus_get(void);

// Direct signed VBUS read, with monitor configuration and faults checked.
// The caller must allow for the INA229 averaging window after a change.
bool monitor_start_vbus(int32_t *mv);
#if defined(BENCH_80R) || defined(Q10_CONTINUOUS)
bool monitor_bench_rise(int32_t *mv);
bool monitor_bench_pair(int32_t *mv, int32_t *ma, uint32_t expected_ocp_ma,
                        uint32_t expected_ovp_mv);
#endif

/**
 * @brief Safe getter of current flowing via shunt (output).
 *
 * @return int32_t Signed value in milliamperes.
 */
int32_t monitor_current_get(void);

/**
 * @brief Safe getter of Vshunt voltage (voltage drop on Rshunt).
 *
 * @return uint32_t Value in millivolts.
 */
uint32_t monitor_vshunt_get(void);

/**
 * @brief Safe getter of calculated power output.
 *
 * @return uint32_t Value in milliwatts.
 */
uint32_t monitor_power_get(void);

/**
 * @brief Safe getter of calclulated temperature of die.
 *
 * @return uint32_t Value in millidegrees Celsius.
 */
uint32_t monitor_dietemp_get(void);

#include "protection.h"
bool     monitor_protection_set(ProtectionKind kind, uint32_t value);
uint32_t monitor_protection_get(ProtectionKind kind);
double   monitor_protection_effective(ProtectionKind kind);
uint32_t monitor_protection_faults(void);
bool     monitor_protection_clear(void);
