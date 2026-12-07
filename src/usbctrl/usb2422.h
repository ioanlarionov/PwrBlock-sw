/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Everypin
 */
#pragma once

#include <stdbool.h>

/* Call once after GPIO/I2C1 setup, before starting any RTOS tasks.
 * Uses blocking I2C without the runtime bus mutex. On failure holds the hub
 * in reset; direct USB through IC6/IC7 can still operate.
 */
void usb2422_init(void);

/* True when all configuration writes and USB_ATTACH have been acknowledged.
 * This does not imply USB enumeration or an upstream cable connection.
 */
bool usb2422_is_ready(void);
