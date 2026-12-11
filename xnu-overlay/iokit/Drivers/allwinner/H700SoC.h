/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_ALLWINNER_H700SOC_H_
#define _IOKIT_ALLWINNER_H700SOC_H_

#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include "../../pie/sunxi.h"

IOMemoryMap *H700MapNode(IORegistryEntry *node);
IORegistryEntry *H700FindPHandle(uint32_t handle);
IOReturn H700PinOutput(unsigned bank, unsigned pin, bool high);
/* Cached mappings only. Return Busy if a register lock stays held for about 100 us. Thread context only. */
IOReturn H700TryPinOutput(unsigned bank, unsigned pin, bool high);
IOReturn H700TryUpdate(unsigned unit, uint32_t off, uint32_t mask, uint32_t value);
IOReturn H700PinInput(unsigned bank, unsigned pin);
/* Returns false if the pin cannot be read. Check a configuration call first when errors matter. */
bool H700PinRead(unsigned bank, unsigned pin);
IOReturn H700PinFunction(unsigned bank, unsigned pin, unsigned function);
/* pull: 0 none, 1 up, 2 down. PinOutput sets the latch before the function under one lock. */
IOReturn H700PinPull(unsigned bank, unsigned pin, unsigned pull);

#endif
