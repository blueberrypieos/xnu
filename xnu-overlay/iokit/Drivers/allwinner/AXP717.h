/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_ALLWINNER_AXP717_H_
#define _IOKIT_ALLWINNER_AXP717_H_

#include <IOKit/IOReturn.h>

class IOService;

/* Switch CLDO4 in thread context before shutdown. */
IOReturn AXP717WiFiPower(IOService *service, bool on, bool *changed = nullptr);

/* Read-only check of the shared ALDO4: success only when enabled at 1.8 V. Thread context only. */
IOReturn AXP717WiFiIOReady(IOService *service);

#endif
