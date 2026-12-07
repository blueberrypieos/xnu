/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>

#include "../rpi/RPiPlatform.h"
#include "../usb/EHCIController.h"

enum {
	EHCI0_BASE = 0x05101000,
	CCU_PHY0 = 0xa70, CCU_PHY2 = 0xa78, CCU_USB_BUS = 0xa8c,
	PHY_GATE = 1U << 29, PHY_RELEASE = 1U << 30, OHCI_MODULE = 1U << 31,
	HOST_GATES = (1U << 0) | (1U << 4), HOST_RELEASE = (1U << 16) | (1U << 20),
	PMU2_GATE = 1U << 6, PMU_CONTROL = 0x10, PMU_SIDDQ = 1U << 3,
	PMU_PASSBY = (1U << 10) | (1U << 9) | (1U << 8) | 1U,
	PHY_CONTROL = 0x10, PHY_ROUTE = 0x20,
	PHY_VBUS_VALID = 1U << 5, PHY_SIDDQ = 1U << 3, PHY_ROUTE_MUSB = 1U << 0,
};

class H700EHCI : public EHCIController
{
	OSDeclareDefaultStructors(H700EHCI);

	IOMemoryMap *ccuMap, *phyMap, *pmu0Map, *pmu2Map;
	volatile uint32_t *ccu, *phy, *pmu0, *pmu2;

	bool setupDT(IOService *provider);
	bool initPHY(void);
	bool waitMS(uint32_t ms);
	bool update(volatile uint32_t *regs, uint32_t offset, uint32_t clear, uint32_t set, const char *name);

protected:
	virtual bool platformStart(IOService *provider) APPLE_KEXT_OVERRIDE;

public:
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super EHCIController
OSDefineMetaClassAndStructors(H700EHCI, EHCIController);

static bool
cells(IORegistryEntry *node, const char *key, uint32_t *out, unsigned count)
{
	OSData *data = node != NULL ? OSDynamicCast(OSData, node->getProperty(key)) : NULL;
	if (data == NULL || data->getLength() != count * sizeof(uint32_t)) {
		return false;
	}
	const uint32_t *raw = (const uint32_t *)data->getBytesNoCopy();
	for (unsigned i = 0; i < count; i++) {
		out[i] = OSSwapBigToHostInt32(raw[i]);
	}
	return true;
}

static bool
isCell(IORegistryEntry *node, const char *key, uint32_t value)
{
	uint32_t found;
	return cells(node, key, &found, 1) && found == value;
}

static bool
isText(IORegistryEntry *node, const char *key, const char *text, unsigned bytes)
{
	OSData *data = node != NULL ? OSDynamicCast(OSData, node->getProperty(key)) : NULL;
	return data != NULL && data->getLength() == bytes && bcmp(data->getBytesNoCopy(), text, bytes) == 0;
}

static bool
enabled(IORegistryEntry *node)
{
	return node != NULL && (node->getProperty("status") == NULL || isText(node, "status", "okay", 5) ||
	       isText(node, "status", "ok", 3));
}

static IORegistryEntry *
findNode(const char *compatible, uint32_t handle)
{
	OSArray *nodes = RPiDTFindCompatible(compatible);
	IORegistryEntry *found = NULL;
	for (unsigned i = 0; nodes != NULL && i < nodes->getCount(); i++) {
		IORegistryEntry *node = OSDynamicCast(IORegistryEntry, nodes->getObject(i));
		OSData *ph = node != NULL ? OSDynamicCast(OSData, node->getProperty("AAPL,phandle")) : NULL;
		if (handle != 0 && ph != NULL && ph->getLength() == 4 &&
		    *(const uint32_t *)ph->getBytesNoCopy() == handle) {
			if (found != NULL) {
				OSSafeReleaseNULL(found);
				break;
			}
			found = node;
			found->retain();
		}
	}
	OSSafeReleaseNULL(nodes);
	return found;
}

static bool
rangeAt(IORegistryEntry *node, unsigned index, unsigned count, IOPhysicalAddress want, IOPhysicalLength bytes)
{
	IORegistryEntry *parent = node->copyParentEntry(gIODTPlane);
	OSObject *property = node->copyProperty("reg");
	OSData *reg = OSDynamicCast(OSData, property);
	UInt32 sizeCells = 0, addressCells = 0;
	IOPhysicalAddress address = 0;
	IOPhysicalLength length = 0;
	if (parent != NULL) {
		IODTGetCellCounts(parent, &sizeCells, &addressCells);
	}
	unsigned stride = sizeCells + addressCells;
	bool valid = parent != NULL && reg != NULL && addressCells != 0 && addressCells <= 2 &&
	    sizeCells != 0 && sizeCells <= 2 && index < count && reg->getLength() == count * stride * 4 &&
	    IODTResolveAddressCell(parent, (UInt32 *)(uintptr_t)reg->getBytesNoCopy() + index * stride,
	    &address, &length) && address == want && length == bytes;
	OSSafeReleaseNULL(property);
	OSSafeReleaseNULL(parent);
	return valid;
}

static IOMemoryMap *
mapRange(IOPhysicalAddress address, IOPhysicalLength bytes)
{
	IODeviceMemory *memory = IODeviceMemory::withRange(address, bytes);
	IOMemoryMap *map = memory != NULL ? memory->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(memory);
	return map;
}

bool
H700EHCI::setupDT(IOService *provider)
{
	uint32_t clk[6], rst[4], phys[2];
	OSData *irq = OSDynamicCast(OSData, provider->getProperty("interrupts"));
	if (!enabled(provider) || !cells(provider, "clocks", clk, 6) || !cells(provider, "resets", rst, 4) ||
	    !cells(provider, "phys", phys, 2) || phys[1] != 0 || !isText(provider, "phy-names", "usb", 4) ||
	    irq == NULL || irq->getLength() != 4 || *(const uint32_t *)irq->getBytesNoCopy() != 58 ||
	    !rangeAt(provider, 0, 1, EHCI0_BASE, 0x100)) {
		IOLog("H700: EHCI refuses host DT wiring\n");
		return false;
	}
	uint32_t handle = clk[0];
	const uint32_t hostClocks[] = { handle, 104, handle, 108, handle, 96 };
	const uint32_t hostResets[] = { handle, 42, handle, 46 };
	if (bcmp(clk, hostClocks, sizeof(clk)) != 0 || bcmp(rst, hostResets, sizeof(rst)) != 0) {
		IOLog("H700: EHCI refuses host clock or reset IDs\n");
		return false;
	}
	IORegistryEntry *ccuNode = findNode("allwinner,sun50i-h616-ccu", handle);
	IORegistryEntry *phyNode = findNode("allwinner,sun50i-h616-usb-phy", phys[0]);
	const char *failure = "CCU DT";
	bool valid = false;
	do {
		if (!enabled(ccuNode) || !isCell(ccuNode, "#clock-cells", 1) ||
		    !isCell(ccuNode, "#reset-cells", 1) || !rangeAt(ccuNode, 0, 1, 0x03001000, 0x1000)) {
			break;
		}
		failure = "PHY DT";
		uint32_t phyClocks[10], phyResets[8];
		const uint32_t wantClocks[] = { handle, 97, handle, 99, handle, 101, handle, 103, handle, 110 };
		const uint32_t wantResets[] = { handle, 38, handle, 39, handle, 40, handle, 41 };
		static const char clockNames[] = "usb0_phy\0usb1_phy\0usb2_phy\0usb3_phy\0pmu2_clk";
		static const char resetNames[] = "usb0_reset\0usb1_reset\0usb2_reset\0usb3_reset";
		static const char regNames[] = "phy_ctrl\0pmu0\0pmu1\0pmu2\0pmu3";
		if (!enabled(phyNode) || !isCell(phyNode, "#phy-cells", 1) ||
		    !cells(phyNode, "clocks", phyClocks, 10) || !cells(phyNode, "resets", phyResets, 8) ||
		    bcmp(phyClocks, wantClocks, sizeof(phyClocks)) != 0 ||
		    bcmp(phyResets, wantResets, sizeof(phyResets)) != 0 ||
		    !isText(phyNode, "clock-names", clockNames, sizeof(clockNames)) ||
		    !isText(phyNode, "reset-names", resetNames, sizeof(resetNames)) ||
		    !isText(phyNode, "reg-names", regNames, sizeof(regNames)) ||
		    !rangeAt(phyNode, 0, 5, 0x05100400, 0x24) || !rangeAt(phyNode, 1, 5, 0x05101800, 0x14) ||
		    !rangeAt(phyNode, 2, 5, 0x05200800, 0x14) || !rangeAt(phyNode, 3, 5, 0x05310800, 0x14) ||
		    !rangeAt(phyNode, 4, 5, 0x05311800, 0x14)) {
			break;
		}
		failure = "register maps";
		ccuMap = mapRange(0x03001000, 0x1000);
		phyMap = mapRange(0x05100400, 0x24);
		pmu0Map = mapRange(0x05101800, 0x14);
		pmu2Map = mapRange(0x05310800, 0x14);
		valid = ccuMap != NULL && phyMap != NULL && pmu0Map != NULL && pmu2Map != NULL;
	} while (false);
	OSSafeReleaseNULL(phyNode);
	OSSafeReleaseNULL(ccuNode);
	if (!valid) {
		IOLog("H700: EHCI refuses %s\n", failure);
		return false;
	}
	ccu = (volatile uint32_t *)ccuMap->getVirtualAddress();
	phy = (volatile uint32_t *)phyMap->getVirtualAddress();
	pmu0 = (volatile uint32_t *)pmu0Map->getVirtualAddress();
	pmu2 = (volatile uint32_t *)pmu2Map->getVirtualAddress();
	return true;
}

bool
H700EHCI::update(volatile uint32_t *regs, uint32_t offset, uint32_t clear, uint32_t set, const char *name)
{
	uint32_t before = regs[offset / 4];
	uint32_t value = (before & ~clear) | set;
	regs[offset / 4] = value;
	__builtin_arm_dsb(0xf);
	uint32_t found = regs[offset / 4];
	if ((found & (clear | set)) != set) {
		IOLog("H700: EHCI refuses %s readback\n", name);
		IOLog("H700: expected %08x got %08x\n", value, found);
		return false;
	}
	return true;
}

bool
H700EHCI::waitMS(uint32_t ms)
{
	for (uint32_t elapsed = 0; elapsed < ms;) {
		if (stopRequested()) {
			IOLog("H700: EHCI cancelled during settle\n");
			return false;
		}
		uint32_t step = ms - elapsed < 10 ? ms - elapsed : 10;
		IOSleep(step);
		elapsed += step;
	}
	return !stopRequested();
}

bool
H700EHCI::initPHY(void)
{
	if (!update(ccu, CCU_PHY0, 0, OHCI_MODULE, "OHCI0 module") ||
	    !update(ccu, CCU_USB_BUS, 0, HOST_GATES, "USB0 gates") ||
	    !update(ccu, CCU_USB_BUS, 0, HOST_RELEASE, "USB0 resets") ||
	    !update(ccu, CCU_PHY0, 0, PHY_GATE, "PHY0 gate") ||
	    !update(ccu, CCU_PHY0, 0, PHY_RELEASE, "PHY0 reset") ||
	    !update(ccu, CCU_PHY2, 0, PHY_GATE, "PHY2 gate") ||
	    !update(ccu, CCU_PHY2, 0, PHY_RELEASE, "PHY2 reset")) {
		return false;
	}
	bool helperWasOn = (ccu[CCU_USB_BUS / 4] & PMU2_GATE) != 0;
	if (!update(ccu, CCU_USB_BUS, 0, PMU2_GATE, "PMU2 gate")) {
		return false;
	}
	IODelay(10);
	bool helperOK = update(pmu2, PMU_CONTROL, PMU_SIDDQ, 0, "PMU2 control");
	bool restored = update(ccu, CCU_USB_BUS, PMU2_GATE, helperWasOn ? PMU2_GATE : 0, "PMU2 gate restore");
	if (!helperOK || !restored || stopRequested()) {
		return false;
	}
	if (!update(pmu0, PMU_CONTROL, PMU_SIDDQ, 0, "PMU0 control") ||
	    !update(phy, PHY_CONTROL, PHY_SIDDQ, PHY_VBUS_VALID, "PHY0 control") ||
	    !update(pmu0, 0, 0, PMU_PASSBY, "PMU0 passby") ||
	    !update(phy, PHY_ROUTE, PHY_ROUTE_MUSB, 0, "PHY0 route")) {
		return false;
	}
	return !stopRequested();
}

bool
H700EHCI::platformStart(IOService *provider)
{
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	uint64_t base = memory != NULL ? memory->getPhysicalAddress() : 0;
	if (memory == NULL || base != EHCI0_BASE || memory->getLength() != 0x100) {
		IOLog("H700: EHCI refuses controller %llx\n", base);
		return false;
	}
	if (stopRequested() || !setupDT(provider)) {
		return false;
	}
	setProperty("pie,short-usb-log", kOSBooleanTrue);
	return initPHY() && waitMS(100);
}

void
H700EHCI::free(void)
{
	OSSafeReleaseNULL(pmu2Map);
	OSSafeReleaseNULL(pmu0Map);
	OSSafeReleaseNULL(phyMap);
	OSSafeReleaseNULL(ccuMap);
	super::free();
}
