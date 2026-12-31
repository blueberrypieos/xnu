/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <os/atomic_private.h>

#include "../rpi/RPiPlatform.h"
#include "QcomRPMh.h"

enum {
	/* The application processors' third DRV, which belongs to the OS. */
	RSC_BASE          = 0x18220000,
	RSC_SIZE          = 0x10000,
	RSC_ID            = 0x000,
	RSC_TCS           = 0xD00,
	/* The first command set, one of the two for requests that act at once. */
	TCS_IRQ_CLEAR     = RSC_TCS + 0x08,
	TCS_WAIT          = RSC_TCS + 0x10,
	TCS_CONTROL       = RSC_TCS + 0x14,
	TCS_STATUS        = RSC_TCS + 0x18,
	TCS_ENABLE        = RSC_TCS + 0x1C,
	TCS_MSGID         = RSC_TCS + 0x30,
	TCS_ADDR          = RSC_TCS + 0x34,
	TCS_DATA          = RSC_TCS + 0x38,
	TCS_CMD_STATUS    = RSC_TCS + 0x3C,
	TCS_CMD_STRIDE    = 20,

	CONTROL_AMC       = 1U << 16,
	CONTROL_TRIGGER   = 1U << 24,
	MSGID_WRITE_REPLY = 8 | 1U << 8 | 1U << 16,
	CMD_COMPLETE      = 1U << 16,

	VRM_VOLTAGE       = 0x0,
	VRM_ENABLE        = 0x4,
	VRM_MODE          = 0x8,
	VRM_MODE_HIGH     = 7,
	VRM_SLAVE         = 4,

	DB_BASE           = 0x80860000,
	DB_SIZE           = 0x20000,
	DB_MAGIC          = 0x0C0330DB,
	DB_SLAVES         = 8,
	DB_HEADER         = 8 + DB_SLAVES * 16 + 8,
	DB_ENTRY          = 24,
};

struct RPMhCommand {
	uint32_t addr, data;
};

/* The regulators that this kernel may set, with the limits of the boards. */
static const struct {
	const char *name;
	uint32_t lowest, highest;
} kRegulators[] = {
	{ "ldoc6", 1800, 2960 },                /* the SD card's signals */
	{ "ldoc9", 2704, 2960 },                /* the SD card */
};

static volatile uint32_t *sRSC;
static volatile uint32_t *sDB;
static uint32_t sBusy;

static volatile uint32_t *
mapRegisters(IOPhysicalAddress base, IOPhysicalLength size)
{
	IODeviceMemory *range = IODeviceMemory::withRange(base, size);
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(range);
	return map != NULL ? (volatile uint32_t *)map->getVirtualAddress() : NULL;
}

/* Called with sBusy held. */
static bool
setUp(void)
{
	if (sRSC != NULL && sDB != NULL) {
		return true;
	}
	/*
	 * The database's node is under /reserved-memory, which pieboot leaves
	 * out. Its address is this SoC's, and its magic number is checked.
	 */
	OSArray *rsc = RPiDTFindCompatible("qcom,rpmh-rsc");
	if (rsc == NULL) {
		IOLog("QcomRPMh: none in the device tree\n");
		return false;
	}
	OSSafeReleaseNULL(rsc);
	volatile uint32_t *regs = sRSC != NULL ? sRSC : mapRegisters(RSC_BASE, RSC_SIZE);
	volatile uint32_t *data = mapRegisters(DB_BASE, DB_SIZE);
	if (regs == NULL || data == NULL) {
		IOLog("QcomRPMh: cannot map the registers\n");
		return false;
	}
	uint32_t id = regs[RSC_ID / 4];
	if (((id >> 16) & 0xFF) != 2 || data[1] != DB_MAGIC) {
		IOLog("QcomRPMh: controller %08x or its database %08x is unknown\n", id, data[1]);
		return false;
	}
	sRSC = regs;
	sDB = data;
	return true;
}

/* The address of a resource; 0 if that kind has none of that name. */
static uint32_t
findResource(uint32_t slaveKind, const char *name)
{
	uint32_t want[2] = {};
	strlcpy((char *)want, name, sizeof(want));
	for (unsigned s = 0; s < DB_SLAVES; s++) {
		volatile uint32_t *slave = &sDB[(8 + 16 * s) / 4];
		uint32_t kind = slave[0] & 0xFFFF, count = slave[1] >> 16;
		uint32_t at = DB_HEADER + (slave[0] >> 16);
		if (kind == 0) {
			break;
		}
		if (kind != slaveKind || (at & 3) != 0) {
			continue;
		}
		for (uint32_t i = 0; i < count && at + DB_ENTRY <= DB_SIZE; i++, at += DB_ENTRY) {
			volatile uint32_t *entry = &sDB[at / 4];
			if (entry[0] == want[0] && entry[1] == want[1]) {
				return entry[4];
			}
		}
	}
	return 0;
}

static bool
send(const RPMhCommand *cmds, unsigned count)
{
	for (unsigned t = 0; !(sRSC[TCS_STATUS / 4] & 1); t++) {
		if (t == 1000) {
			IOLog("QcomRPMh: the command set stays busy\n");
			return false;
		}
		IODelay(10);
	}
	/* The trigger goes off before the mode does. */
	uint32_t control = sRSC[TCS_CONTROL / 4] & ~(uint32_t)CONTROL_TRIGGER;
	sRSC[TCS_CONTROL / 4] = control;
	(void)sRSC[TCS_CONTROL / 4];
	sRSC[TCS_CONTROL / 4] = control & ~(uint32_t)CONTROL_AMC;
	(void)sRSC[TCS_CONTROL / 4];

	sRSC[TCS_ENABLE / 4] = 0;
	sRSC[TCS_WAIT / 4] = 0;
	for (unsigned i = 0; i < count; i++) {
		uint32_t at = TCS_CMD_STRIDE * i;
		sRSC[(TCS_MSGID + at) / 4] = MSGID_WRITE_REPLY;
		sRSC[(TCS_ADDR + at) / 4] = cmds[i].addr;
		sRSC[(TCS_DATA + at) / 4] = cmds[i].data;
	}
	sRSC[TCS_ENABLE / 4] = (1U << count) - 1;
	sRSC[TCS_CONTROL / 4] = CONTROL_AMC;
	(void)sRSC[TCS_CONTROL / 4];
	sRSC[TCS_CONTROL / 4] = CONTROL_AMC | CONTROL_TRIGGER;

	bool done = false;
	for (unsigned t = 0; !done && t < 2000; t++) {
		IODelay(10);
		done = true;
		for (unsigned i = 0; i < count; i++) {
			done = done && (sRSC[(TCS_CMD_STATUS + TCS_CMD_STRIDE * i) / 4] & CMD_COMPLETE);
		}
	}
	if (done) {
		sRSC[TCS_ENABLE / 4] = 0;
	}
	sRSC[TCS_IRQ_CLEAR / 4] = 1;
	return done;
}

static void
take(void)
{
	while (!os_atomic_cmpxchg(&sBusy, 0, 1, acquire)) {
		IOSleep(1);
	}
}

static bool
allowed(const char *name, uint32_t millivolts)
{
	for (unsigned i = 0; i < sizeof(kRegulators) / sizeof(kRegulators[0]); i++) {
		if (strcmp(name, kRegulators[i].name) == 0) {
			return millivolts == 0 || (millivolts >= kRegulators[i].lowest && millivolts <= kRegulators[i].highest);
		}
	}
	return false;
}

bool
QcomRPMhSetRegulator(const char *name, uint32_t millivolts)
{
	if (!allowed(name, millivolts)) {
		IOLog("QcomRPMh: %s: %u mV refused\n", name, millivolts);
		return false;
	}
	take();
	bool ok = false;
	if (setUp()) {
		uint32_t addr = findResource(VRM_SLAVE, name);
		if (addr == 0) {
			IOLog("QcomRPMh: no regulator %s\n", name);
		} else if (millivolts != 0) {
			const RPMhCommand on[] = {
				{ addr + VRM_VOLTAGE, millivolts },
				{ addr + VRM_MODE, VRM_MODE_HIGH },
				{ addr + VRM_ENABLE, 1 },
			};
			ok = send(on, 3);
		} else {
			const RPMhCommand off = { addr + VRM_ENABLE, 0 };
			ok = send(&off, 1);
		}
		if (addr != 0 && !ok) {
			IOLog("QcomRPMh: %s: no answer to %u mV\n", name, millivolts);
		}
	}
	os_atomic_store(&sBusy, 0, release);
	return ok;
}
