/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_ALLWINNER_AXP717_H_
#define _IOKIT_ALLWINNER_AXP717_H_

#include <IOKit/IOReturn.h>

/*
 * Switch the DT's vcc-wifi CLDO4. Enabling sets and checks 3.3 V first.
 * Thread context only. NoDevice until the PMIC has published its service;
 * Offline once shutdown begins. Does not claim or configure SDIO pins.
 */
IOReturn AXP717WiFiPower(bool on);

/* Read-only check of the shared ALDO4: success only when enabled at 1.8 V. Thread context only. */
IOReturn AXP717WiFiIOReady(void);

#endif
