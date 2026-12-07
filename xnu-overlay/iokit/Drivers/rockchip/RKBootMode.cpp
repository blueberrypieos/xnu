/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>

#include "RKSoC.h"

enum {
	PMUGRF_OS_REG0 = 0x200,
	BOOT_NORMAL = 0x5242c300,
};

class RKBootMode : public IOService
{
	OSDeclareDefaultStructors(RKBootMode);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(RKBootMode, IOService);
#define super IOService

/* Marks the next reset a normal boot for the boot loader; the value found is kept as "boot-mode-found". */
bool
RKBootMode::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	IOMemoryMap *map = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (map == NULL || map->getLength() < PMUGRF_OS_REG0 + 4) {
		IOLog("RKBootMode: no PMU GRF registers; a restart on the charger stops at the charging screen\n");
		OSSafeReleaseNULL(map);
		super::stop(provider);
		return false;
	}
	uint32_t found = RKRead(map, PMUGRF_OS_REG0);
	*(volatile uint32_t *)(map->getVirtualAddress() + PMUGRF_OS_REG0) = BOOT_NORMAL;
	uint32_t now = RKRead(map, PMUGRF_OS_REG0);
	map->release();
	setProperty("boot-mode-found", found, 32);
	if (now != BOOT_NORMAL) {
		IOLog("RKBootMode: the boot mode reads 0x%x, not 0x%x\n", now, (unsigned)BOOT_NORMAL);
	}
	registerService();
	return true;
}
