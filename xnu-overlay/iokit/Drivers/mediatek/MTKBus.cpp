/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/OSByteOrder.h>
#include "MTKBus.h"
#include <pexpert/arm64/pie_gic.h>

bool
MTKInterruptReady(IOService *provider)
{
	OSArray *controllers = OSDynamicCast(OSArray, provider->getProperty(gIOInterruptControllersKey));
	OSArray *vectors = OSDynamicCast(OSArray, provider->getProperty(gIOInterruptSpecifiersKey));
	OSSymbol *name = controllers != NULL ? OSDynamicCast(OSSymbol, controllers->getObject(0)) : NULL;
	OSData *vector = vectors != NULL ? OSDynamicCast(OSData, vectors->getObject(0)) : NULL;
	if (name == NULL || vector == NULL || vector->getLength() < sizeof(uint32_t)) {
		return false;
	}
	uint32_t number = OSReadLittleInt32(vector->getBytesNoCopy(), 0);
	if (number < 32 || number >= pe_gic_num_irqs()) {
		return false;
	}
	OSDictionary *match = IOService::serviceMatching("RPiGICInterruptController");
	IOService *gic = match != NULL ? IOService::waitForMatchingService(match, 100000000ULL) : NULL;
	OSSafeReleaseNULL(match);
	bool ready = gic != NULL && gic->getProperty("InterruptControllerName") == name;
	OSSafeReleaseNULL(gic);
	return ready;
}

bool
MTKBus::init(const MTKRange *ranges, unsigned count)
{
	if (count > sizeof(maps) / sizeof(maps[0])) {
		return false;
	}
	for (unsigned i = 0; i < count; i++) {
		IODeviceMemory *range = IODeviceMemory::withRange(ranges[i].base, ranges[i].size);
		maps[i] = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(range);
		if (maps[i] == NULL) {
			return false;
		}
	}
	lock = IOLockAlloc();
	irqLock = IOSimpleLockAlloc();
	return lock != NULL && irqLock != NULL;
}

void
MTKBus::listen(IOService *owner, IOService *provider, uint32_t statusReg, uint32_t bits, bool writeToClear)
{
	offset = statusReg;
	mask = bits;
	clear = writeToClear;
	if (MTKInterruptReady(provider) &&
	    provider->registerInterrupt(0, owner, &MTKBus::interrupt, this) == kIOReturnSuccess) {
		if (provider->enableInterrupt(0) == kIOReturnSuccess) {
			nub = provider;
			nub->retain();
			return;
		}
		provider->unregisterInterrupt(0);
	}
	IOLog("%.48s: no interrupt, polling\n", owner->getName());
}

void
MTKBus::stopListening()
{
	if (nub != NULL) {
		nub->disableInterrupt(0);
		nub->unregisterInterrupt(0);
		OSSafeReleaseNULL(nub);
	}
}

void
MTKBus::release()
{
	stopListening();
	if (irqLock != NULL) {
		IOSimpleLockFree(irqLock);
	}
	if (lock != NULL) {
		IOLockFree(lock);
	}
	for (IOMemoryMap *&map : maps) {
		OSSafeReleaseNULL(map);
	}
}

bool
MTKBus::acquire()
{
	uint64_t deadline;
	clock_interval_to_deadline(500, kMillisecondScale, &deadline);
	while (!IOLockTryLock(lock)) {
		if (mach_absolute_time() >= deadline) {
			return false;
		}
		IOSleep(1);
	}
	return true;
}

uint32_t
MTKBus::sample()
{
	uint32_t bits = read(0, offset) & mask;
	if (clear && bits) {
		write(0, offset, bits);
	}
	barrier();
	return bits;
}

void
MTKBus::interrupt(OSObject *, void *ref, IOService *, int)
{
	MTKBus *bus = (MTKBus *)ref;
	IOSimpleLockLock(bus->irqLock);
	bus->pending |= bus->sample();
	if (bus->pending) {
		thread_wakeup((event_t)bus);
	}
	IOSimpleLockUnlock(bus->irqLock);
}

void
MTKBus::arm()
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
	(void)sample();
	pending = 0;
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
}

uint32_t
MTKBus::status()
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
	uint32_t result = pending | sample();
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
	return result;
}

uint32_t
MTKBus::wait(uint32_t us)
{
	uint64_t deadline;
	clock_interval_to_deadline(us, kMicrosecondScale, &deadline);
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
	wait_result_t result = pending ? THREAD_AWAKENED :
	    assert_wait_deadline((event_t)this, THREAD_UNINT, deadline);
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
	if (result == THREAD_WAITING) {
		thread_block(THREAD_CONTINUE_NULL);
	}
	return status();
}
