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
#include "H700BootDisplay.h"
#include "../rpi/BootDisplayInternal.h"
#include "../rpi/RPiPlatform.h"
#include "../../pie/rockchip.h"

struct H700Unit {
	IOMemoryMap *map;
	IOSimpleLock *lock;
};

static H700Unit *sUnits[PIE_SUNXI_UNITS];
static bool sBootDisplayHeld;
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

static const struct { uint32_t offset, held; bool display; } sManaged[] = {
	{ 0x030, UINT32_MAX, false }, { 0x670, UINT32_MAX, false }, { 0x67c, UINT32_MAX, false },
	{ 0x040, 0xa900ff03U, true }, { 0x060, 0xa900ff03U, true }, { 0x600, 0x8100000fU, true },
	{ 0x60c, 0x00010001U, true }, { 0x7bc, 0x00010001U, true }, { 0xb5c, 0x00010001U, true },
	{ 0xb60, 0x87000000U, true }, { 0xb7c, 0x00010001U, true },
};

static bool
gpuManaged(unsigned unit, uint32_t off, uint32_t mask)
{
	if (unit != PIE_SUNXI_CCU || mask == 0) { return false; }
	for (unsigned i = 0; i < sizeof(sManaged) / sizeof(sManaged[0]); i++) {
		if (sManaged[i].offset == off) { return !sManaged[i].display; }
	}
	return false;
}

static bool
managedRefuses(unsigned unit, uint32_t off, uint32_t mask, uint32_t value, volatile uint32_t *reg)
{
	if (unit != PIE_SUNXI_CCU || mask == 0) { return false; }
	for (unsigned i = 0; i < sizeof(sManaged) / sizeof(sManaged[0]); i++) {
		if (sManaged[i].offset != off || !sManaged[i].display) { continue; }
		if (!__atomic_load_n(&sBootDisplayHeld, __ATOMIC_ACQUIRE)) { return false; }
		uint32_t old = *reg;
		return ((((old & ~mask) | (value & mask)) ^ old) & sManaged[i].held) != 0;
	}
	return false;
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
pie_sunxi_register(unsigned unit, uint32_t off, pie_sunxi_register_t *out)
{
	H700Unit *mapped = NULL;
	IOReturn ret = out != NULL ? unitCheck(unit, off, &mapped) : kIOReturnBadArgument;
	if (ret == kIOReturnSuccess && unit != PIE_SUNXI_PIO && unit != PIE_SUNXI_R_PIO) { ret = kIOReturnNotPermitted; }
	if (ret == kIOReturnSuccess) {
		out->reg = regAt(mapped, off);
		out->lock = mapped->lock;
	}
	return ret;
}

IOReturn
pie_sunxi_update(unsigned unit, uint32_t off, uint32_t mask, uint32_t value)
{
	if (gpuManaged(unit, off, mask)) { return kIOReturnNotPermitted; }
	H700Unit *mapped = NULL;
	IOReturn ret = unitCheck(unit, off, &mapped);
	if (ret == kIOReturnSuccess && mask != 0) {
		IOInterruptState state = IOSimpleLockLockDisableInterrupt(mapped->lock);
		volatile uint32_t *reg = regAt(mapped, off);
		if (managedRefuses(unit, off, mask, value, reg)) {
			ret = kIOReturnNotPermitted;
		} else {
			*reg = (*reg & ~mask) | (value & mask);
			OSSynchronizeIO();
		}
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

static bool
tryUnitLock(H700Unit *mapped, boolean_t *enabled)
{
	for (unsigned tries = 0;; tries++) {
		*enabled = ml_set_interrupts_enabled(FALSE);
		if (IOSimpleLockTryLock(mapped->lock)) { return true; }
		ml_set_interrupts_enabled(*enabled);
		if (tries == 100) { return false; }
		IODelay(1);
	}
}

IOReturn
H700TryUpdate(unsigned unit, uint32_t off, uint32_t mask, uint32_t value)
{
	if (unit >= PIE_SUNXI_UNITS || (off & 3) != 0) { return kIOReturnBadArgument; }
	if (gpuManaged(unit, off, mask)) { return kIOReturnNotPermitted; }
	H700Unit *mapped = __atomic_load_n(&sUnits[unit], __ATOMIC_ACQUIRE);
	if (mapped == NULL) { return kIOReturnNoDevice; }
	if ((uint64_t)off + 4 > mapped->map->getLength()) { return kIOReturnBadArgument; }
	if (mask == 0) { return kIOReturnSuccess; }
	boolean_t enabled;
	if (!tryUnitLock(mapped, &enabled)) { return kIOReturnBusy; }
	volatile uint32_t *reg = regAt(mapped, off);
	if (managedRefuses(unit, off, mask, value, reg)) {
		IOSimpleLockUnlock(mapped->lock);
		ml_set_interrupts_enabled(enabled);
		return kIOReturnNotPermitted;
	}
	*reg = (*reg & ~mask) | (value & mask);
	OSSynchronizeIO();
	bool matches = (*reg & mask) == (value & mask);
	IOSimpleLockUnlock(mapped->lock);
	ml_set_interrupts_enabled(enabled);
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
	boolean_t enabled;
	if (!tryUnitLock(mapped, &enabled)) { return kIOReturnBusy; }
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
	ml_set_interrupts_enabled(enabled);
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

static const struct { uint32_t offset, mask; } sBootRecovery[] = {
#define H700_BOOT_RECOVERY(name, offset, mask) {offset, mask},
	PIE_BOOT_DE33_RECOVERY_REGISTERS(H700_BOOT_RECOVERY)
#undef H700_BOOT_RECOVERY
};

static const uint32_t sBootAddresses[] = {
#define H700_BOOT_ADDRESS(name, address) address,
	H700_BOOT_REGISTERS(H700_BOOT_ADDRESS)
#undef H700_BOOT_ADDRESS
};

struct H700BootMaps {
	IOMemoryMap *de, *tcon, *syscon, *iommu;
};

static IOMemoryMap *
bootMap(uint64_t base, uint64_t length)
{
	IODeviceMemory *memory = IODeviceMemory::withRange(base, length);
	IOMemoryMap *map = memory != NULL ? memory->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(memory);
	return map;
}

static uint32_t
bootRead(const H700BootMaps &maps, uint64_t address)
{
	const struct { IOMemoryMap *map; uint64_t base, length; } windows[] = {
		{ maps.de, H700_BOOT_DE_BASE, H700_BOOT_DE_LENGTH }, { maps.tcon, H700_BOOT_TCON_BASE, H700_BOOT_TCON_LENGTH },
		{ maps.syscon, H700_BOOT_SYSCON_BASE, 0x1000 }, { maps.iommu, H700_BOOT_IOMMU_BASE, 0x1000 },
	};
	if (address >= H700_BOOT_CCU_BASE && address < H700_BOOT_CCU_BASE + 0x1000) {
		uint32_t value = 0;
		return pie_sunxi_read(PIE_SUNXI_CCU, (uint32_t)(address - H700_BOOT_CCU_BASE), &value) == kIOReturnSuccess ?
		       value : 0;
	}
	for (unsigned i = 0; i < sizeof(windows) / sizeof(windows[0]); i++) {
		if (windows[i].map != NULL && address >= windows[i].base && address < windows[i].base + windows[i].length) {
			OSSynchronizeIO();
			uint32_t value = *(volatile uint32_t *)(windows[i].map->getVirtualAddress() + (address - windows[i].base));
			OSSynchronizeIO();
			return value;
		}
	}
	return 0;
}

static bool
bootLCDOn(const H700BootMaps &maps)
{
	return H700BootLCDOn(bootRead(maps, sBootAddresses[H700_BOOT_TOP_BUS]),
	           bootRead(maps, sBootAddresses[H700_BOOT_LCD0_CLOCK]), bootRead(maps, sBootAddresses[H700_BOOT_LCD0_BUS]));
}

static bool
bootAccessible(const H700BootMaps &maps)
{
	return bootLCDOn(maps) &&
	       H700BootDEClocksOn(bootRead(maps, sBootAddresses[H700_BOOT_SRAM_C]),
	           bootRead(maps, sBootAddresses[H700_BOOT_DE_PLL]), bootRead(maps, sBootAddresses[H700_BOOT_DE_CLOCK]),
	           bootRead(maps, sBootAddresses[H700_BOOT_DE_BUS])) &&
	       H700BootEngineOn(bootRead(maps, sBootAddresses[H700_BOOT_DE_GATE]),
	           bootRead(maps, sBootAddresses[H700_BOOT_DE_RESET]), bootRead(maps, sBootAddresses[H700_BOOT_DE_MBUS]));
}

static void
bootRegisters(H700BootMaps *maps, H700BootDisplayRegisters *regs)
{
	for (unsigned i = 0; i < H700_BOOT_REGISTER_COUNT; i++) {
		regs->values[i] = bootRead(*maps, sBootAddresses[i]);
	}
	for (unsigned i = 0; i < H700_BOOT_QUIET_LAYERS; i++) {
		regs->layers[i] = bootRead(*maps, H700BootQuietLayers[i]);
	}
	for (unsigned i = 0; i < H700_BOOT_CCSC_WORDS; i++) {
		regs->ccsc[i] = bootRead(*maps, H700_BOOT_CCSC + 4 * i);
	}
	for (unsigned i = 0; i < PIE_BOOT_DE33_RECOVERY_REGISTER_COUNT; i++) {
		regs->recovery_values[i] = bootRead(*maps, H700_BOOT_DE_BASE + sBootRecovery[i].offset);
	}
	regs->iommu_enable = 0;
	if (H700BootIOMMUReadable(regs->values[H700_BOOT_IOMMU_BUS])) {
		if (maps->iommu == NULL) { maps->iommu = bootMap(H700_BOOT_IOMMU_BASE, 0x1000); }
		regs->iommu_enable = maps->iommu != NULL ? bootRead(*maps, H700_BOOT_IOMMU_BASE + 0x20) : 1;
	}
}

static bool
bootFlag(IORegistryEntry *node, const char *name, bool *present)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty("pie,mode-flags"));
	if (data == NULL) {
		*present = false;
		return true;
	}
	return RKBootModeFlag((const char *)data->getBytesNoCopy(), data->getLength(), name, present);
}

static bool
bootInDRAM(IORegistryEntry *chosen, uint64_t framebuffer, uint64_t length)
{
	OSData *base = OSDynamicCast(OSData, chosen->getProperty("dram-base"));
	OSData *size = OSDynamicCast(OSData, chosen->getProperty("dram-size"));
	OSData *holes = OSDynamicCast(OSData, chosen->getProperty("dram-holes"));
	return base != NULL && base->getLength() == 8 && size != NULL && size->getLength() == 8 &&
	       H700BootFramebufferInDRAM(framebuffer, length, OSReadLittleInt64(base->getBytesNoCopy(), 0),
	           OSReadLittleInt64(size->getBytesNoCopy(), 0),
	           holes != NULL ? (const uint8_t *)holes->getBytesNoCopy() : NULL, holes != NULL ? holes->getLength() : 0);
}

static void
bootPanel(const H700BootRecord &record, pie_boot_display_t *out)
{
	if (record.panel[0] == 0) { return; }
	OSArray *panels = RPiDTFindCompatible("pie,spi9-rgb-panel");
	IORegistryEntry *panel = panels != NULL && panels->getCount() == 1 ?
	    OSDynamicCast(IORegistryEntry, panels->getObject(0)) : NULL;
	OSIterator *children = panel != NULL ? panel->getChildIterator(gIODTPlane) : NULL;
	bool found = false;
	for (IORegistryEntry *node; children != NULL && (node = OSDynamicCast(IORegistryEntry, children->getNextObject()));) {
		const char *name = node->getName(gIODTPlane);
		OSData *modes = OSDynamicCast(OSData, node->getProperty("pie,modes"));
		bool hl, hh, vl, vh;
		if (name == NULL || strcmp(name, record.panel) != 0 || modes == NULL ||
		    !bootFlag(node, "hsync-low", &hl) || !bootFlag(node, "hsync-high", &hh) ||
		    !bootFlag(node, "vsync-low", &vl) || !bootFlag(node, "vsync-high", &vh)) { continue; }
		found = H700BootPanelMode((const uint8_t *)modes->getBytesNoCopy(), modes->getLength(), hl, hh, vl, vh, *out);
		break;
	}
	OSSafeReleaseNULL(children);
	OSSafeReleaseNULL(panels);
	if (found) {
		memcpy(out->panel, record.panel, sizeof(out->panel));
		out->panel_type = PIE_DISPLAY_PANEL_FIXED;
		out->known |= PIE_DISPLAY_KNOWN_PANEL;
	}
}

static const char *
bootCapture(const PE_Video *video, H700BootMaps *maps, pie_boot_display_t *outputs,
    pie_boot_display_recovery_t *recoveries, uint32_t *count)
{
	if (!bootLCDOn(*maps)) { return "LCD0 clocks off"; }
	uint32_t control = bootRead(*maps, sBootAddresses[H700_BOOT_TCON_CONTROL]);
	uint32_t lcd = bootRead(*maps, sBootAddresses[H700_BOOT_TCON_LCD]);
	if (!(control & lcd & H700_BOOT_ENABLE)) { return "LCD0 off"; }
	pie_boot_display_t &out = outputs[(*count)++];
	out = {};
	out.version = PIE_BOOT_DISPLAY_VERSION;
	out.size = sizeof(out);
	out.generation = 1;
	out.controller = PIE_DISPLAY_CONTROLLER_DE33;
	out.controller_index = 0;
	out.port = 0;
	out.known = PIE_DISPLAY_KNOWN_CONTROLLER | PIE_DISPLAY_KNOWN_PORT;
	IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
	OSData *data = chosen != NULL ? OSDynamicCast(OSData, chosen->getProperty("pieboot,display-mode")) : NULL;
	H700BootRecord record = {};
	pie_boot_display_t candidate = {};
	bool described = data != NULL && H700BootRecordRead(data->getBytesNoCopy(), data->getLength(), &record) &&
	    H700BootRecordDisplay(record, &candidate);
	bool inDRAM = described && bootInDRAM(chosen, candidate.framebuffer_bus, candidate.framebuffer_length);
	OSSafeReleaseNULL(chosen);
	if (data == NULL) { return "no pieboot,display-mode"; }
	if (!described) { return "mode record refused"; }
	uint64_t base = video->v_baseAddr & ~3ULL, length = (uint64_t)video->v_height * video->v_rowBytes;
	if (video->v_depth != 32 || video->v_width != candidate.horizontal.active ||
	    video->v_height != candidate.vertical.active || video->v_rowBytes != candidate.stride || base == 0 ||
	    video->v_offset > UINT64_MAX - base || base + video->v_offset != candidate.framebuffer_bus ||
	    length != candidate.framebuffer_length ||
	    (video->v_length != 0 && (video->v_offset > video->v_length || length > video->v_length - video->v_offset))) {
		return "boot video differs";
	}
	if (!inDRAM) { return "framebuffer outside DRAM"; }
	H700BootDisplayRegisters before = {}, after = {};
	if (!bootAccessible(*maps)) { return "display engine off"; }
	bootRegisters(maps, &before);
	IOSleep(20);
	if (!bootAccessible(*maps)) { return "display engine off"; }
	bootRegisters(maps, &after);
	if (memcmp(&before, &after, sizeof(before)) != 0) { return "display state changed"; }
	if (!H700BootDisplayMatches(candidate, record, before)) { return "hardware differs"; }
	candidate.known |= PIE_DISPLAY_KNOWN_CONTROLLER | PIE_DISPLAY_KNOWN_PORT | PIE_DISPLAY_KNOWN_CONNECTOR |
	    PIE_DISPLAY_KNOWN_ACTIVE | PIE_DISPLAY_KNOWN_TIMING | PIE_DISPLAY_KNOWN_CLOCK | PIE_DISPLAY_KNOWN_POLARITY |
	    PIE_DISPLAY_KNOWN_FORMAT | PIE_DISPLAY_KNOWN_FRAMEBUFFER | PIE_DISPLAY_CHECKED_REGISTERS;
	bootPanel(record, &candidate);
	out = candidate;
	pie_boot_display_recovery_t &image = recoveries[*count - 1];
	image.version = PIE_BOOT_DISPLAY_RECOVERY_VERSION;
	image.size = sizeof(image);
	image.generation = out.generation;
	image.controller = out.controller;
	image.controller_index = out.controller_index;
	image.port = out.port;
	image.coverage = PIE_DISPLAY_RECOVERY_DE33_FULL;
	image.register_count = PIE_BOOT_DE33_RECOVERY_REGISTER_COUNT;
	for (unsigned i = 0; i < image.register_count; i++) {
		image.registers[i] = { sBootRecovery[i].offset, before.recovery_values[i] & sBootRecovery[i].mask };
	}
	__atomic_store_n(&sBootDisplayHeld, true, __ATOMIC_RELEASE);
	return NULL;
}

int
RKBootDisplayCapture(const PE_Video *video, pie_boot_display_t *outputs,
    pie_boot_display_recovery_t *recoveries, uint32_t *count)
{
	*count = 0;
	bzero(recoveries, sizeof(*recoveries) * PIE_BOOT_DISPLAY_MAX_OUTPUTS);
	H700BootMaps maps = { bootMap(H700_BOOT_DE_BASE, H700_BOOT_DE_LENGTH),
		              bootMap(H700_BOOT_TCON_BASE, H700_BOOT_TCON_LENGTH), bootMap(H700_BOOT_SYSCON_BASE, 0x1000), NULL };
	int error = maps.de != NULL && maps.tcon != NULL && maps.syscon != NULL ? 0 : ENXIO;
	const char *why = error == 0 ? bootCapture(video, &maps, outputs, recoveries, count) : "no mappings";
	OSSafeReleaseNULL(maps.de);
	OSSafeReleaseNULL(maps.tcon);
	OSSafeReleaseNULL(maps.syscon);
	OSSafeReleaseNULL(maps.iommu);
	IOLog("H700 boot display: %s\n", why != NULL ? why : "LCD0 checked");
	return error;
}
