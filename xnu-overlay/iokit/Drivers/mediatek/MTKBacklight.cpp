/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "MTKBacklightCore.h"
#include "MTKPins.h"

static const struct {
	IOPhysicalAddress base;
	IOPhysicalLength size;
} kBlocks[kMTKBacklightBlocks] = {
	{ 0x1100E000, 0x1000 },
	{ 0x10005000, 0x1000 },
	{ 0x10000000, 0x1000 },
	{ 0x11036000, 0x1000 },
};

struct MTKBacklightRegs {
	IOMemoryMap *maps[kMTKBacklightBlocks];

	uint32_t
	read(MTKBacklightBlock block, uint32_t offset)
	{
		return *(volatile uint32_t *)(maps[block]->getVirtualAddress() + offset);
	}

	void
	write(MTKBacklightBlock block, uint32_t offset, uint32_t value)
	{
		*(volatile uint32_t *)(maps[block]->getVirtualAddress() + offset) = value;
		if (block == kMTKBacklightPWM || block == kMTKBacklightPins) {
			(void)read(block, offset);
		}
	}

	void
	delay(uint32_t microseconds)
	{
		IODelay(microseconds);
	}
};

static struct MTKBacklightRegs sRegs;
static MTKBacklightCore<MTKBacklightRegs> sCore(sRegs);
static IOLock *sLock;
static int sPercent, sBlank;

static int
sysctl_brightness SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	IOLockLock(sLock);
	int value = sPercent, changed = 0;
	IOLockUnlock(sLock);
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (value < 0 || value > 100) {
		return EINVAL;
	}
	IOLockLock(sLock);
	if (sCore.set((uint32_t)value)) {
		sPercent = value;
	} else {
		IOLog("MTKBacklight: brightness write failed\n");
		err = EIO;
	}
	IOLockUnlock(sLock);
	return err;
}

static int
sysctl_blank SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	IOLockLock(sLock);
	int value = sBlank, changed = 0;
	IOLockUnlock(sLock);
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (value != 0 && value != 1) {
		return EINVAL;
	}
	IOLockLock(sLock);
	if (sCore.blank(value != 0)) {
		sBlank = value;
	} else {
		IOLog("MTKBacklight: blank write failed\n");
		err = EIO;
	}
	IOLockUnlock(sLock);
	return err;
}

static struct sysctl_oid_list sysctl__mtk_display_children;
static struct sysctl_oid sDisplayNode = SYSCTL_STRUCT_INIT(_hw, OID_AUTO, display,
    CTLTYPE_NODE | CTLFLAG_RW | CTLFLAG_LOCKED, &sysctl__mtk_display_children, 0, NULL, "N", "the built-in screen");
static struct sysctl_oid sDisplayOIDs[] = {
	SYSCTL_STRUCT_INIT(_mtk_display, OID_AUTO, brightness, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
	    sysctl_brightness, "I", "percent, 0-100"),
	SYSCTL_STRUCT_INIT(_mtk_display, OID_AUTO, blank, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
	    sysctl_blank, "I", "1: the backlight is off"),
};

class MTKBacklight : public IOService
{
	OSDeclareDefaultStructors(MTKBacklight);

	static void thread(void *arg, wait_result_t);
	bool setUp();

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

#define super IOService
OSDefineMetaClassAndStructors(MTKBacklight, IOService);

bool
MTKBacklight::start(IOService *provider)
{
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	return memory != NULL && memory->getPhysicalAddress() == kBlocks[0].base &&
	       memory->getLength() >= kBlocks[0].size && super::start(provider) &&
	       MTKWorker(this, &MTKBacklight::thread);
}

void
MTKBacklight::thread(void *arg, wait_result_t)
{
	MTKBacklight *me = (MTKBacklight *)arg;
	MTKPins *pins = MTKPins::get();
	if (pins == NULL || !pins->claim(mtkpins::Display, me->getProvider())) {
		IOLog("MTKBacklight: pins unavailable\n");
	} else {
		bool ok = me->setUp();
		pins->finish(mtkpins::Display, ok);
		if (!ok) {
			for (IOMemoryMap *&map : sRegs.maps) {
				OSSafeReleaseNULL(map);
			}
		}
	}
	OSSafeReleaseNULL(pins);
	me->release();
	thread_terminate(current_thread());
}

bool
MTKBacklight::setUp()
{
	for (unsigned i = 0; i < kMTKBacklightBlocks; i++) {
		IODeviceMemory *range = IODeviceMemory::withRange(kBlocks[i].base, kBlocks[i].size);
		sRegs.maps[i] = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(range);
		if (sRegs.maps[i] == NULL) {
			IOLog("MTKBacklight: cannot map the registers\n");
			return false;
		}
	}
	MTKClocks clocks;
	const char *problem = sCore.setUp(clocks);
	if (problem != NULL) {
		IOLog("MTKBacklight: %s%s\n", problem, clocks.notice());
		return false;
	}
	sPercent = 100;
	sLock = IOLockAlloc();
	if (sLock == NULL) {
		IOLog("MTKBacklight: no lock%s\n", clocks.notice());
		return false;
	}
	sysctl_register_oid(&sDisplayNode);
	for (unsigned i = 0; i < sizeof(sDisplayOIDs) / sizeof(sDisplayOIDs[0]); i++) {
		sysctl_register_oid(&sDisplayOIDs[i]);
	}
	registerService();
	return true;
}
