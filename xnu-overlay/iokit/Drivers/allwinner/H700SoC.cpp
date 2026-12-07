/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/OSByteOrder.h>
#include <sys/errno.h>

#include "H700SoC.h"
#include "../rpi/BootDisplayInternal.h"
#include "../rpi/RPiPlatform.h"
#include "../../pie/rockchip.h"

struct H700Unit {
	IOMemoryMap *map;
	IOSimpleLock *lock;
};

static H700Unit *sUnits[PIE_SUNXI_UNITS];
static const char *const sCompat[PIE_SUNXI_UNITS] = {
	"allwinner,sun50i-h616-ccu", "allwinner,sun50i-h616-r-ccu",
	"allwinner,sun50i-h616-pinctrl", "allwinner,sun50i-h616-r-pinctrl",
};

IOMemoryMap *
H700MapNode(IORegistryEntry *node)
{
	if (node == NULL) { return NULL; }
	OSObject *property = node->copyProperty(gIODeviceMemoryKey);
	OSArray *ranges = OSDynamicCast(OSArray, property);
	IOMemoryDescriptor *range = ranges != NULL ? OSDynamicCast(IOMemoryDescriptor, ranges->getObject(0)) : NULL;
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	if (property == NULL) {
		IORegistryEntry *parent = node->copyParentEntry(gIODTPlane);
		OSObject *raw = node->copyProperty("reg");
		OSData *reg = OSDynamicCast(OSData, raw);
		UInt32 sizes = 0, addresses = 0;
		IOPhysicalAddress phys = 0;
		IOPhysicalLength length = 0;
		if (parent != NULL) { IODTGetCellCounts(parent, &sizes, &addresses); }
		if (parent != NULL && reg != NULL && sizes > 0 && sizes <= 2 && addresses > 0 && addresses <= 2 &&
		    reg->getLength() >= 4 * (sizes + addresses) &&
		    IODTResolveAddressCell(parent, (UInt32 *)(uintptr_t)reg->getBytesNoCopy(), &phys, &length)) {
			IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
			map = memory != NULL ? memory->map(kIOMapInhibitCache) : NULL;
			OSSafeReleaseNULL(memory);
		}
		OSSafeReleaseNULL(raw);
		OSSafeReleaseNULL(parent);
	}
	OSSafeReleaseNULL(property);
	return map;
}

IORegistryEntry *
H700FindPHandle(uint32_t handle)
{
	IORegistryIterator *it = IORegistryIterator::iterateOver(IORegistryEntry::getRegistryRoot(),
	    gIODTPlane, kIORegistryIterateRecursively);
	IORegistryEntry *found = NULL;
	for (unsigned pass = 0; it != NULL && found == NULL && pass < 50; pass++) {
		if (pass != 0) { IOSleep(2); }
		it->reset();
		for (IORegistryEntry *node; (node = it->getNextObject()) != NULL;) {
			OSData *ph = OSDynamicCast(OSData, node->getProperty("AAPL,phandle"));
			bool match = ph != NULL && ph->getLength() == 4 && OSReadLittleInt32(ph->getBytesNoCopy(), 0) == handle;
			if (!match) {
				ph = OSDynamicCast(OSData, node->getProperty("phandle"));
				match = ph != NULL && ph->getLength() == 4 && OSReadBigInt32(ph->getBytesNoCopy(), 0) == handle;
			}
			if (handle != 0 && match) { found = node; found->retain(); break; }
		}
		if (it->isValid()) { break; }
	}
	OSSafeReleaseNULL(it);
	return found;
}

static H700Unit *
unitMap(unsigned unit)
{
	H700Unit *mapped = __atomic_load_n(&sUnits[unit], __ATOMIC_ACQUIRE);
	if (mapped != NULL) { return mapped; }
	IOMemoryMap *map = NULL;
	for (unsigned pass = 0; map == NULL && pass < 2; pass++) {
		OSArray *nodes = RPiDTFindCompatible(sCompat[unit]);
		IORegistryEntry *node = nodes != NULL ? OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
		map = H700MapNode(node);
		OSSafeReleaseNULL(nodes);
	}
	if (map == NULL) { return NULL; }
	H700Unit *fresh = IONewZero(H700Unit, 1);
	IOSimpleLock *lock = IOSimpleLockAlloc();
	if (fresh == NULL || lock == NULL) {
		if (fresh != NULL) { IODelete(fresh, H700Unit, 1); }
		if (lock != NULL) { IOSimpleLockFree(lock); }
		map->release();
		return NULL;
	}
	fresh->map = map;
	fresh->lock = lock;
	H700Unit *expected = NULL;
	if (!__atomic_compare_exchange_n(&sUnits[unit], &expected, fresh, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		map->release();
		IOSimpleLockFree(lock);
		IODelete(fresh, H700Unit, 1);
		return expected;
	}
	return fresh;
}

static IOReturn
unitCheck(unsigned unit, uint32_t off, H700Unit **out)
{
	if (unit >= PIE_SUNXI_UNITS || (off & 3) != 0) { return kIOReturnBadArgument; }
	*out = unitMap(unit);
	if (*out == NULL) { return kIOReturnNoDevice; }
	return (uint64_t)off + 4 <= (*out)->map->getLength() ? kIOReturnSuccess : kIOReturnBadArgument;
}

static volatile uint32_t *
regAt(H700Unit *unit, uint32_t off)
{
	return (volatile uint32_t *)(unit->map->getVirtualAddress() + off);
}

IOReturn
pie_sunxi_read(unsigned unit, uint32_t off, uint32_t *value)
{
	H700Unit *mapped = NULL;
	IOReturn ret = value != NULL ? unitCheck(unit, off, &mapped) : kIOReturnBadArgument;
	if (ret == kIOReturnSuccess) {
		IOInterruptState state = IOSimpleLockLockDisableInterrupt(mapped->lock);
		*value = *regAt(mapped, off);
		IOSimpleLockUnlockEnableInterrupt(mapped->lock, state);
	}
	return ret;
}

IOReturn
pie_sunxi_update(unsigned unit, uint32_t off, uint32_t mask, uint32_t value)
{
	H700Unit *mapped = NULL;
	IOReturn ret = unitCheck(unit, off, &mapped);
	if (ret == kIOReturnSuccess && mask != 0) {
		IOInterruptState state = IOSimpleLockLockDisableInterrupt(mapped->lock);
		volatile uint32_t *reg = regAt(mapped, off);
		*reg = (*reg & ~mask) | (value & mask);
		OSSynchronizeIO();
		IOSimpleLockUnlockEnableInterrupt(mapped->lock, state);
	}
	return ret;
}

static bool
pinRange(unsigned bank, unsigned pin, unsigned *unit, uint32_t *base)
{
	if (pin >= pie_sunxi_pin_count(bank)) { return false; }
	*unit = bank == 11 ? PIE_SUNXI_R_PIO : PIE_SUNXI_PIO;
	*base = bank == 11 ? 0 : bank * 0x24;
	return true;
}

IOReturn
H700TryUpdate(unsigned unit, uint32_t off, uint32_t mask, uint32_t value)
{
	if (unit >= PIE_SUNXI_UNITS || (off & 3) != 0) { return kIOReturnBadArgument; }
	H700Unit *mapped = __atomic_load_n(&sUnits[unit], __ATOMIC_ACQUIRE);
	if (mapped == NULL) { return kIOReturnNoDevice; }
	if ((uint64_t)off + 4 > mapped->map->getLength()) { return kIOReturnBadArgument; }
	if (!IOSimpleLockTryLock(mapped->lock)) { return kIOReturnBusy; }
	volatile uint32_t *reg = regAt(mapped, off);
	*reg = (*reg & ~mask) | (value & mask);
	OSSynchronizeIO();
	bool matches = (*reg & mask) == (value & mask);
	IOSimpleLockUnlock(mapped->lock);
	return matches ? kIOReturnSuccess : kIOReturnIOError;
}

IOReturn
H700TryPinOutput(unsigned bank, unsigned pin, bool high)
{
	unsigned unit;
	uint32_t base;
	if (!pinRange(bank, pin, &unit, &base)) { return kIOReturnBadArgument; }
	H700Unit *mapped = __atomic_load_n(&sUnits[unit], __ATOMIC_ACQUIRE);
	if (mapped == NULL) { return kIOReturnNoDevice; }
	if (base + 0x14 > mapped->map->getLength()) { return kIOReturnBadArgument; }
	if (!IOSimpleLockTryLock(mapped->lock)) { return kIOReturnBusy; }
	volatile uint32_t *data = regAt(mapped, base + 0x10);
	volatile uint32_t *config = regAt(mapped, base + 4 * (pin / 8));
	*data = (*data & ~(1U << pin)) | (high ? 1U << pin : 0);
	OSSynchronizeIO();
	unsigned shift = (pin % 8) * 4;
	*config = (*config & ~(0xfU << shift)) | (1U << shift);
	OSSynchronizeIO();
	bool matches = (*data & (1U << pin)) == (high ? 1U << pin : 0) &&
	    (*config & (0xfU << shift)) == (1U << shift);
	IOSimpleLockUnlock(mapped->lock);
	return matches ? kIOReturnSuccess : kIOReturnIOError;
}

IOReturn
H700PinOutput(unsigned bank, unsigned pin, bool high)
{
	unsigned unit;
	uint32_t base;
	H700Unit *mapped = NULL;
	if (!pinRange(bank, pin, &unit, &base)) { return kIOReturnBadArgument; }
	IOReturn ret = unitCheck(unit, base + 0x10, &mapped);
	if (ret != kIOReturnSuccess) { return ret; }
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(mapped->lock);
	volatile uint32_t *data = regAt(mapped, base + 0x10);
	volatile uint32_t *config = regAt(mapped, base + 4 * (pin / 8));
	*data = (*data & ~(1U << pin)) | (high ? 1U << pin : 0);
	OSSynchronizeIO();
	unsigned shift = (pin % 8) * 4;
	*config = (*config & ~(0xfU << shift)) | (1U << shift);
	OSSynchronizeIO();
	IOSimpleLockUnlockEnableInterrupt(mapped->lock, state);
	return kIOReturnSuccess;
}

IOReturn
H700PinFunction(unsigned bank, unsigned pin, unsigned function)
{
	unsigned unit;
	uint32_t base;
	if (function > 15 || !pinRange(bank, pin, &unit, &base)) { return kIOReturnBadArgument; }
	unsigned shift = (pin % 8) * 4;
	return pie_sunxi_update(unit, base + 4 * (pin / 8), 0xfU << shift, function << shift);
}

IOReturn H700PinInput(unsigned bank, unsigned pin) { return H700PinFunction(bank, pin, 0); }

bool
H700PinRead(unsigned bank, unsigned pin)
{
	unsigned unit;
	uint32_t base, value;
	return pinRange(bank, pin, &unit, &base) &&
	       pie_sunxi_read(unit, base + 0x10, &value) == kIOReturnSuccess && (value & (1U << pin)) != 0;
}

IOReturn
H700PinPull(unsigned bank, unsigned pin, unsigned pull)
{
	unsigned unit;
	uint32_t base;
	if (pull > 2 || !pinRange(bank, pin, &unit, &base)) { return kIOReturnBadArgument; }
	unsigned shift = (pin % 16) * 2;
	return pie_sunxi_update(unit, base + 0x1c + 4 * (pin / 16), 3U << shift, pull << shift);
}

IOReturn pie_rk_read(unsigned, uint32_t, uint32_t *) { return kIOReturnNoDevice; }
IOReturn pie_rk_update(unsigned, uint32_t, uint32_t, uint32_t) { return kIOReturnNoDevice; }

template <typename T>
static IOReturn
noGraphics(T *info)
{
	if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
	bzero(info, sizeof(*info));
	return kIOReturnNoDevice;
}

IOReturn pie_rk_power_domain_on(unsigned, IOService *) { return kIOReturnNoDevice; }
IOReturn pie_rk_power_domain_off(unsigned, IOService *, uint32_t) { return kIOReturnNoDevice; }
IOReturn pie_rk_power_domain_state(unsigned, pie_rk_power_domain_info_t *info) { return noGraphics(info); }
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info) { return noGraphics(info); }
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz) { return client && hz ? kIOReturnNoDevice : kIOReturnBadArgument; }
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info) { return noGraphics(info); }
IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info) { return noGraphics(info); }
IOReturn pie_rk_graphics_suspend_begin(IOService *client) { return client ? kIOReturnNoDevice : kIOReturnBadArgument; }
IOReturn pie_rk_graphics_suspend_end(IOService *client) { return client ? kIOReturnNoDevice : kIOReturnBadArgument; }

int
RKBootDisplayCapture(const PE_Video *, pie_boot_display_t *, pie_boot_display_recovery_t *, uint32_t *)
{
	return ENODEV;
}
