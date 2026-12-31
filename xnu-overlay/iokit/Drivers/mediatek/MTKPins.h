/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_PINS_H
#define _IOKIT_MTK_PINS_H

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>

#include "MTKPinsCore.h"

bool MTKCells(IORegistryEntry *node, const char *name, uint32_t *values, unsigned count);
bool MTKWorker(IOService *owner, void (*action)(void *, wait_result_t));

class MTKPins : public IOService
{
	OSDeclareDefaultStructors(MTKPins);

	IOMemoryMap *pins, *events;
	IOSimpleLock *lock;
	uint32_t handle;
	bool irq, polling;
	int claimed[mtkpins::Groups];
	mtkpins::Changes changes[mtkpins::Groups];

	bool available(mtkpins::Group group);
	static void interrupt(OSObject *target, void *, IOService *nub, int source);
	bool low(unsigned pin);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;

	static MTKPins *get();
	bool claim(mtkpins::Group group, IOService *child);
	void finish(mtkpins::Group group, bool success);
	bool ecPending() { return low(mtkpins::ECIRQ); }
	bool waitPad(unsigned milliseconds);

	uint32_t read(uint32_t offset);
	void write(uint32_t offset, uint32_t value);
	void delay(uint32_t us) { IODelay(us); }
};

#endif
