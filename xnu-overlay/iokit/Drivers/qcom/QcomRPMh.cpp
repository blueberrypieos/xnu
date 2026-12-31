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
	VRM_MODE_AUTO     = 6,
	VRM_MODE_HIGH     = 7,
	VRM_SLAVE         = 4,

	BCM_SLAVE         = 5,
	BCM_LOWEST        = 1U << 14 | 1U << 0,
	BCM_VALID         = 1U << 29,
	BCM_COMMIT        = 1U << 30,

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
	bool counted;
} kRegulators[] = {
	{ "ldoa2", 3072, 3072, true },
	{ "ldoa5", 880, 880, true },
	{ "ldoa9", 1200, 1200, true },
	{ "ldoa12", 1800, 1800, true },
	{ "ldoc1", 1800, 1800, true },
	{ "ldoc5", 1800, 1800, true },
	{ "smpa4", 1800, 1800, true },
	{ "smpa5", 1900, 1900, true },
	{ "smpa6", 950, 950, true },
	{ "smpc8", 1350, 1350, true },
	{ "ldoc6", 1800, 2960, false },                /* the SD card's signals */
	{ "ldoc9", 2704, 2960, false },                /* the SD card */
};

static volatile uint32_t *sRSC;
static volatile uint32_t *sDB;
static uint32_t sBusy;
static unsigned sUsers[sizeof(kRegulators) / sizeof(kRegulators[0])];

static IOMemoryMap *
mapRegisters(IOPhysicalAddress base, IOPhysicalLength size)
{
	IODeviceMemory *range = IODeviceMemory::withRange(base, size);
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(range);
	return map;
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
	IOMemoryMap *control = mapRegisters(RSC_BASE, RSC_SIZE);
	IOMemoryMap *db = mapRegisters(DB_BASE, DB_SIZE);
	if (control == NULL || db == NULL) {
		OSSafeReleaseNULL(control);
		OSSafeReleaseNULL(db);
		IOLog("QcomRPMh: cannot map the registers\n");
		return false;
	}
	volatile uint32_t *regs = (volatile uint32_t *)control->getVirtualAddress();
	volatile uint32_t *data = (volatile uint32_t *)db->getVirtualAddress();
	uint32_t id = regs[RSC_ID / 4];
	if (((id >> 16) & 0xFF) != 2 || data[1] != DB_MAGIC) {
		IOLog("QcomRPMh: controller %08x or its database %08x is unknown\n", id, data[1]);
		control->release();
		db->release();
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
send(const RPMhCommand *cmds, unsigned count, bool *sent = NULL)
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

	if (sent != NULL) {
		*sent = true;
	}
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

static bool
take(void)
{
	for (unsigned t = 0; !os_atomic_cmpxchg(&sBusy, 0, 1, acquire); t++) {
		if (t == 200) {
			IOLog("QcomRPMh: controller busy\n");
			return false;
		}
		IOSleep(1);
	}
	return true;
}

static bool
regulator(unsigned index, uint32_t mv)
{
	const char *name = kRegulators[index].name;
	bool smp = name[0] == 's';
	bool keep = QcomRPMhKeepSupply(name);
	bool shared = kRegulators[index].counted;
	unsigned &users = sUsers[index];
	if (keep && mv == 0) {
		IOLog("QcomRPMh: refusing to switch off %s\n", name);
		return false;
	}
	if (shared && mv != 0 && users != 0) {
		if (!keep) {
			users++;
		}
		return true;
	}
	if (shared && mv == 0 && users != 1) {
		if (users == 0) {
			return false;
		}
		users--;
		return true;
	}
	if (!setUp()) {
		return false;
	}
	uint32_t addr = findResource(VRM_SLAVE, name);
	if (addr == 0) {
		IOLog("QcomRPMh: no regulator %s\n", name);
		return false;
	}
	const RPMhCommand on[] = {
		{ addr + VRM_VOLTAGE, mv },
		{ addr + VRM_MODE, smp ? VRM_MODE_AUTO : VRM_MODE_HIGH },
		{ addr + VRM_ENABLE, 1 },
	};
	const RPMhCommand off = { addr + VRM_ENABLE, 0 };
	bool sent = false;
	bool ok = mv != 0 ? send(on, 3, &sent) : send(&off, 1, &sent);
	if (shared && sent) {
		users = ok && mv != 0 ? 1 : 0;
		if (!ok && mv != 0 && !keep && !send(&off, 1)) {
			IOLog("QcomRPMh: cannot withdraw %s\n", name);
		}
	}
	if (!ok) {
		IOLog("QcomRPMh: %s: no answer to %u mV\n", name, mv);
	}
	return ok;
}

bool
QcomRPMhSetRegulator(const char *name, uint32_t millivolts)
{
	for (unsigned i = 0; i < sizeof(kRegulators) / sizeof(kRegulators[0]); i++) {
		if (strcmp(name, kRegulators[i].name) != 0) {
			continue;
		}
		if (millivolts != 0 && (millivolts < kRegulators[i].lowest || millivolts > kRegulators[i].highest)) {
			break;
		}
		if (!take()) {
			return false;
		}
		bool ok = regulator(i, millivolts);
		os_atomic_store(&sBusy, 0, release);
		return ok;
	}
	IOLog("QcomRPMh: %s: %u mV refused\n", name, millivolts);
	return false;
}

bool
QcomRPMhBus(const char *name, bool on)
{
	static unsigned qupUsers;
	bool keep = !strcmp(name, "CN0");
	if (keep && !on) {
		return false;
	}
	bool qup = !strcmp(name, "QUP0");
	if (!qup && strcmp(name, "SN6") && strcmp(name, "SN9") && strcmp(name, "SN12") && !keep) {
		return false;
	}
	if (!take()) {
		return false;
	}
	if (qup && (on ? qupUsers != 0 : qupUsers != 1)) {
		bool valid = qupUsers != 0;
		if (valid) {
			qupUsers = on ? qupUsers + 1 : qupUsers - 1;
		}
		os_atomic_store(&sBusy, 0, release);
		return valid;
	}
	uint32_t addr = setUp() ? findResource(BCM_SLAVE, name) : 0;
	const RPMhCommand vote = { addr, BCM_COMMIT | (on ? BCM_VALID | BCM_LOWEST : 0U) };
	bool sent = false;
	bool ok = addr != 0 && send(&vote, 1, &sent);
	if (qup && sent) {
		qupUsers = on && ok ? 1 : 0;
	}
	if (!ok) {
		IOLog("QcomRPMh: bus %s: %s\n", name, addr != 0 ? "no answer" : "unknown");
		const RPMhCommand drop = { addr, BCM_COMMIT };
		if (on && sent && !keep && !send(&drop, 1)) {
			IOLog("QcomRPMh: cannot withdraw %s\n", name);
		}
	}
	os_atomic_store(&sBusy, 0, release);
	return ok;
}
