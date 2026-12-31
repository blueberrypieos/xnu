/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <sys/sysctl.h>

extern "C" {
#include <pexpert/pexpert.h>
}

#include "QcomDump.h"
#include "QcomSecureCall.h"

enum {
	DUMP_MODE        = 0x01FD3000,
	DUMP_MODE_MASK   = 3U << 4,
	DUMP_TARGET      = 0x146BF01C,
	DUMP_TARGET_USB  = 0,

	WDT_BASE         = 0x17C10000,
	WDT_ENABLE       = 0x08,
	WDT_BITE         = 0x14,
	WDT_SIZE         = 0x18,
	WDT_ENABLE_MASK  = 3,
	WDT_COUNT_MAX    = 0xFFFFF,
};

struct SecureMonitor {
	QcomSecureCall::Registers
	call(QcomSecureCall::Registers x)
	{
		register uint64_t x0 asm("x0") = x.x[0];
		register uint64_t x1 asm("x1") = x.x[1];
		register uint64_t x2 asm("x2") = x.x[2];
		register uint64_t x3 asm("x3") = x.x[3];
		register uint64_t x4 asm("x4") = 0;
		register uint64_t x5 asm("x5") = 0;
		register uint64_t x6 asm("x6") = 0;
		register uint64_t x7 asm("x7") = 0;
		asm volatile ("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		return { { x0, x1, x2, x3 } };
	}
};

static char sResult[96] = "not looked at";
static bool sModeWritten;

SYSCTL_STRING(_hw, OID_AUTO, firmware_dump, CTLFLAG_RD | CTLFLAG_LOCKED, sResult, 0,
    "the firmware's memory dump after a crash: off, or on or unknown, with what reads back");

static bool
targetIsUSB(uint32_t *before)
{
	IODeviceMemory *range = IODeviceMemory::withRange(DUMP_TARGET, sizeof(uint32_t));
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	bool usb = false;
	if (map != NULL) {
		volatile uint32_t *target = (volatile uint32_t *)map->getVirtualAddress();
		*before = *target;
		*target = DUMP_TARGET_USB;
		usb = *target == DUMP_TARGET_USB;
	}
	OSSafeReleaseNULL(map);
	OSSafeReleaseNULL(range);
	return usb;
}

void
QcomDumpOff(void)
{
	uint32_t keep = 0;
	PE_parse_boot_argn("pie_firmware_dump", &keep, sizeof(keep));
	if (keep == 1) {
		strlcpy(sResult, "left as the firmware set it", sizeof(sResult));
		IOLog("QcomDump: pie_firmware_dump=1: left as it is\n");
		return;
	}

	SecureMonitor monitor;
	QcomSecureCall::Firmware<SecureMonitor> firmware(monitor);
	uint32_t before = 0, after = 0, target = 0;
	bool known = firmware.find();
	bool image = known && firmware.debugImageOff();
	bool usb = targetIsUSB(&target);
	bool read = known && firmware.read(DUMP_MODE, &before);
	sModeWritten = read && firmware.write(DUMP_MODE, before & ~DUMP_MODE_MASK);
	bool readBack = sModeWritten && firmware.read(DUMP_MODE, &after);
	bool mode = readBack && (after & DUMP_MODE_MASK) == 0;

	snprintf(sResult, sizeof(sResult), "%s: mode %s, target %s, debug image %s",
	    mode && usb && image ? "off" : "on or unknown", !readBack ? "unknown" : mode ? "0" : "not 0",
	    usb ? "USB" : "unknown", image ? "off" : "unknown");
	IOLog("QcomDump: %s\n", sResult);
	IOLog("QcomDump: mode %08x, now %08x; target %x; calls %s\n", before, after, target, firmware.name());
}

void
QcomDumpOffAgain(void)
{
	if (!sModeWritten) {
		return;
	}
	SecureMonitor monitor;
	QcomSecureCall::Firmware<SecureMonitor> firmware(monitor);
	uint32_t value = 0;
	if (firmware.find() && firmware.read(DUMP_MODE, &value)) {
		firmware.write(DUMP_MODE, value & ~DUMP_MODE_MASK);
	}
}

void
QcomWatchdogOff(void)
{
	IODeviceMemory *range = IODeviceMemory::withRange(WDT_BASE, WDT_SIZE);
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(range);
	if (map == NULL || map->getLength() < WDT_SIZE) {
		IOLog("QcomDump: the watchdog's registers do not map\n");
		OSSafeReleaseNULL(map);
		return;
	}
	volatile uint32_t *regs = (volatile uint32_t *)map->getVirtualAddress();
	uint32_t enable = regs[WDT_ENABLE / 4], bite = regs[WDT_BITE / 4];
	if ((enable & ~(uint32_t)WDT_ENABLE_MASK) != 0 || bite > WDT_COUNT_MAX) {
		IOLog("QcomDump: no watchdog there (%08x, %08x)\n", enable, bite);
	} else {
		if (enable != 0) {
			regs[WDT_ENABLE / 4] = 0;
		}
		IOLog("QcomDump: the watchdog was %s and is %s; this kernel does not use it\n", (enable & 1) ? "on" : "off",
		    (regs[WDT_ENABLE / 4] & 1) ? "on" : "off");
	}
	OSSafeReleaseNULL(map);
}
