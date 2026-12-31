/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>

#include "../rpi/RPiPlatform.h"
#include "MTKPinReservations.h"
#include "MTKUSB.h"

MTKUSBStart::Registers::~Registers()
{
	OSSafeReleaseNULL(map);
}

uint32_t
MTKUSBStart::Registers::read(uint32_t offset)
{
	return *(volatile uint32_t *)(map->getVirtualAddress() + offset);
}

void
MTKUSBStart::Registers::write(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(map->getVirtualAddress() + offset) = value;
}

void
MTKUSBStart::Registers::delay(uint32_t us)
{
	IODelay(us);
}

MTKUSBStart::~MTKUSBStart()
{
	if (name != nullptr) {
		IOLog("MTKUSB: %s: %s%s\n", name, problem != nullptr ? problem : "xHCI start failed",
		    setup.enabledClocks() ? ", clocks left on" : "");
	}
}

bool
MTKUSBStart::prepare(IOService *provider)
{
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	const mtkusb::Controller *c = memory != nullptr ? mtkusb::find(memory->getPhysicalAddress()) : nullptr;
	if (c == nullptr) {
		IOLog("MTKUSB: unknown controller\n");
		return false;
	}
	if (c->pinCount()) {
		OSArray *nodes = RPiDTFindCompatible("mediatek,mt8189-pinctrl");
		IORegistryEntry *node = nodes && nodes->getCount() == 1 ?
		    OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : nullptr;
		bool available = node && mtkpins::availablePins(node, c->pins, c->pinCount());
		OSSafeReleaseNULL(nodes);
		if (!available) {
			IOLog("MTKUSB: %s: pins unavailable\n", c->name);
			return false;
		}
	}
	const struct {
		IOPhysicalAddress base;
		IOPhysicalLength size;
	} ranges[mtkusb::Blocks] = {
		{ 0x1C001000, 0x1000 },
		{ 0x10000000, 0x1000 },
		{ 0x11036000, 0x1000 },
		{ 0x10005000, 0x1000 },
		{ c->base + 0x3E00, 0x0100 },
		{ c->phy, 0x1000 },
	};
	for (unsigned i = 0; i < mtkusb::Blocks; i++) {
		IODeviceMemory *range = IODeviceMemory::withRange(ranges[i].base, ranges[i].size);
		regs[i].map = range != nullptr ? range->map(kIOMapInhibitCache) : nullptr;
		OSSafeReleaseNULL(range);
		if (regs[i].map == nullptr) {
			IOLog("MTKUSB: %s: cannot map block %u\n", c->name, i);
			return false;
		}
	}
	uint32_t usb3 = 1;
	(void)PE_parse_boot_argn("pie_usb3", &usb3, sizeof(usb3));
	name = c->name;
	problem = setup.start(*c, usb3 != 0);
	if (problem != nullptr) {
		return false;
	}
	uint32_t edge = regs[mtkusb::PHY].read(MTKUSBPHY::Transmitter) & MTKUSBPHY::TransmitterEdge;
	IOLog("MTKUSB: %s: set up%s, edges %u\n", c->name, c->usb3 && !usb3 ? ", USB 3 off" : "", edge >> 12);
	return true;
}
