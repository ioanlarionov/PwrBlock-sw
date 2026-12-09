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

#include <stdint.h>

/**
 * @brief Getter of temperature on NTC sensor.
 *
 * @return int32_t Temperature in millidegrees Celsius.
 */
int32_t ntc_temp_get(void);

/**
 * @brief CMFX 103F3435 nominal R/T conversion, millidegrees Celsius.
 * Linear interpolation of the manufacturer's 1 C table; saturates at
 * -40/+125 C outside its range. This is not a sensor fault diagnostic.
 */
int32_t ntc_temp_from_resistance(float resistance_ohm);
