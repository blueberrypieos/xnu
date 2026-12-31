/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_BUS_H
#define _IOKIT_MTK_BUS_H

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>

#include "../serialbus/PIESerialBus.h"

bool MTKInterruptReady(IOService *provider);

struct MTKRange {
	IOPhysicalAddress base;
	IOPhysicalLength size;
};

struct MTKBus {
	IOMemoryMap *maps[5] = {};
	IOService *nub = nullptr;
	IOLock *lock = nullptr;
	IOSimpleLock *irqLock = nullptr;
	uint32_t pending = 0;
	uint32_t offset = 0, mask = 0;
	bool clear = false;

	bool init(const MTKRange *ranges, unsigned count);
	void listen(IOService *owner, IOService *provider, uint32_t status, uint32_t bits, bool writeToClear);
	void stopListening();
	void release();
	bool acquire();
	static void interrupt(OSObject *, void *, IOService *, int);
	uint32_t sample();
	void arm();
	uint32_t status();
	uint32_t wait(uint32_t us);

	uint32_t
	read(unsigned block, uint32_t reg)
	{
		return *(volatile uint32_t *)(maps[block]->getVirtualAddress() + reg);
	}

	void
	write(unsigned block, uint32_t reg, uint32_t value)
	{
		*(volatile uint32_t *)(maps[block]->getVirtualAddress() + reg) = value;
	}

	void delay(uint32_t us) { IODelay(us); }
	void barrier() { __asm__ volatile ("dsb sy" ::: "memory"); }
};

#endif
