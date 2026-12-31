/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>

#include "MTKPins.h"
#include "MTKPinReservations.h"
#include "MTKBus.h"
#include "../rpi/RPiPlatform.h"

using namespace mtkpins;

OSDefineMetaClassAndStructors(MTKPins, IOService);

bool
MTKCells(IORegistryEntry *node, const char *name, uint32_t *values, unsigned count)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(name));
	if (data == NULL || data->getLength() != count * 4) {
		return false;
	}
	for (unsigned i = 0; i < count; i++) {
		values[i] = OSReadBigInt32(data->getBytesNoCopy(), i * 4);
	}
	return true;
}

bool
MTKWorker(IOService *owner, void (*action)(void *, wait_result_t))
{
	thread_t worker;
	owner->retain();
	if (kernel_thread_start(action, owner, &worker) != KERN_SUCCESS) {
		IOLog("%.48s: cannot start worker\n", owner->getName());
		owner->release();
		return false;
	}
	thread_deallocate(worker);
	return true;
}

static uint32_t
loadReg(IOMemoryMap *map, uint32_t offset)
{
	return *(volatile uint32_t *)(map->getVirtualAddress() + offset);
}

static void
storeReg(IOMemoryMap *map, uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(map->getVirtualAddress() + offset) = value;
}

uint32_t MTKPins::read(uint32_t offset) { return loadReg(pins, offset); }
void MTKPins::write(uint32_t offset, uint32_t value) { storeReg(pins, offset, value); }

bool
MTKPins::low(unsigned pin)
{
	return !(read(0x200 + pin / 32 * 16) & (1U << (pin % 32)));
}

bool
MTKPins::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	pins = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (pins == NULL || pins->getPhysicalAddress() != 0x10005000 || pins->getLength() < 0x1000) {
		IOLog("MTKPins: no pin registers\n");
		return false;
	}
	OSData *ph = OSDynamicCast(OSData, provider->getProperty("AAPL,phandle"));
	if (ph != NULL && ph->getLength() == 4) {
		handle = OSReadLittleInt32(ph->getBytesNoCopy(), 0);
	} else {
		(void)MTKCells(provider, "phandle", &handle, 1);
	}
	registerService();
	return true;
}

MTKPins *
MTKPins::get()
{
	OSDictionary *match = serviceMatching("MTKPins");
	IOService *found = match != NULL ? waitForMatchingService(match, 3000000000ULL) : NULL;
	OSSafeReleaseNULL(match);
	MTKPins *it = OSDynamicCast(MTKPins, found);
	if (it == NULL) {
		OSSafeReleaseNULL(found);
	}
	return it;
}

bool
MTKPins::available(Group group)
{
	return availablePins(getProvider(), lines[group].pin, lines[group].count);
}

bool
MTKPins::claim(Group group, IOService *child)
{
	if ((unsigned)group >= Groups) {
		return false;
	}
	if (group != Display) {
		uint32_t irqLine[3], power[3];
		if (handle == 0 || !MTKCells(child, "interrupts-extended", irqLine, 3) ||
		    irqLine[0] != handle || irqLine[1] != lines[group].pin[0] || irqLine[2] != 8) {
			return false;
		}
		if (group == Touchpad && (!MTKCells(child, "power-gpios", power, 3) ||
		    power[0] != handle || power[1] != PadPower || power[2] != 0)) {
			return false;
		}
	}
	uint64_t deadline;
	clock_interval_to_deadline(5000, kMillisecondScale, &deadline);
	for (;;) {
		int idle = 0;
		if (__atomic_compare_exchange_n(&claimed[group], &idle, 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
			break;
		}
		if (idle == 2 || mach_absolute_time() >= deadline) {
			return false;
		}
		IOSleep(10);
	}
	if (!available(group) || (group != Display && !changes[group].apply(*this, group))) {
		finish(group, false);
		return false;
	}
	return true;
}

enum {
	PadWord = (PadIRQ - 74) / 32 * 4, PadBit = 1U << ((PadIRQ - 74) % 32),
	Status = PadWord, Ack = 0x040 + PadWord, Mask = 0x0C0 + PadWord, Unmask = 0x100 + PadWord,
	Level = 0x180 + PadWord, ActiveLow = 0x380 + PadWord, Enable = 0x400 + PadWord,
};

void
MTKPins::finish(Group group, bool success)
{
	if (!success) {
		if (!changes[group].restore(*this)) {
			IOLog("MTKPins: failed to restore group %u\n", (unsigned)group);
		}
		__atomic_store_n(&claimed[group], 0, __ATOMIC_RELEASE);
		return;
	}
	__atomic_store_n(&claimed[group], 2, __ATOMIC_RELEASE);
	const Lines &used = lines[group];
	for (unsigned i = 0; i < used.count; i++) {
		RPiReserveGPIOLine(getProvider(), used.pin[i], group == Touchpad ? "touchpad" :
		    group == Keyboard ? "cros-ec" : "backlight");
	}
	if (group != Touchpad) {
		return;
	}
	IOService *nub = getProvider();
	events = nub->mapDeviceMemoryWithIndex(11, kIOMapInhibitCache);
	lock = IOSimpleLockAlloc();
	if (events != NULL && events->getPhysicalAddress() == 0x11DE0000 && events->getLength() >= 0x1000 &&
	    lock != NULL && MTKInterruptReady(nub) &&
	    nub->registerInterrupt(0, this, &MTKPins::interrupt, NULL) == kIOReturnSuccess) {
		storeReg(events, Mask, PadBit);
		storeReg(events, Level, PadBit);
		storeReg(events, ActiveLow, PadBit);
		storeReg(events, Enable, loadReg(events, Enable) | PadBit);
		irq = nub->enableInterrupt(0) == kIOReturnSuccess;
		if (!irq) {
			nub->unregisterInterrupt(0);
		}
	}
	if (!irq) {
		IOLog("MTKPins: no pad interrupt, polling\n");
	}
}

void
MTKPins::interrupt(OSObject *target, void *, IOService *nub, int source)
{
	MTKPins *me = (MTKPins *)target;
	IOSimpleLockLock(me->lock);
	if (loadReg(me->events, Status) & PadBit) {
		storeReg(me->events, Mask, PadBit);
		storeReg(me->events, Ack, PadBit);
		(void)loadReg(me->events, Status);
	} else {
		nub->disableInterrupt(source);
		me->polling = true;
	}
	thread_wakeup((event_t)me);
	IOSimpleLockUnlock(me->lock);
}

bool
MTKPins::waitPad(unsigned milliseconds)
{
	uint64_t deadline;
	clock_interval_to_deadline(milliseconds, kMillisecondScale, &deadline);
	while (!low(PadIRQ) && mach_absolute_time() < deadline) {
		if (!irq) {
			IOSleep(4);
			continue;
		}
		IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
		if (polling) {
			storeReg(events, Mask, PadBit);
			IOSimpleLockUnlockEnableInterrupt(lock, state);
			IOLog("MTKPins: unrelated interrupt, polling\n");
			getProvider()->unregisterInterrupt(0);
			irq = false;
			continue;
		}
		storeReg(events, Ack, PadBit);
		storeReg(events, Unmask, PadBit);
		wait_result_t result = assert_wait_deadline((event_t)this, THREAD_UNINT, deadline);
		IOSimpleLockUnlockEnableInterrupt(lock, state);
		if (result == THREAD_WAITING) {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	return low(PadIRQ);
}

void
MTKPins::free()
{
	if (irq) {
		getProvider()->disableInterrupt(0);
		getProvider()->unregisterInterrupt(0);
	}
	if (lock != NULL) {
		IOSimpleLockFree(lock);
	}
	OSSafeReleaseNULL(pins);
	OSSafeReleaseNULL(events);
	IOService::free();
}
