/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The GICv3 ITS. See SBSAITS.h. Register and command layouts are from the
 * Arm GIC architecture specification (IHI 0069), chapters 5 and 12.
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <sys/errno.h>

#include "SBSAITS.h"
#include "../../pie/rpi.h"

extern "C" {
#include <pexpert/arm64/board_config.h>
#include <pexpert/arm64/pie_gic.h>
void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
}

enum {
	GITS_CTLR = 0x0000, GITS_TYPER = 0x0008, GITS_CBASER = 0x0080, GITS_CWRITER = 0x0088, GITS_CREADR = 0x0090,
	GITS_BASER = 0x0100, GITS_TRANSLATER = 0x10040,
	GICR_CTLR = 0x0000, GICR_TYPER = 0x0008, GICR_PROPBASER = 0x0070, GICR_PENDBASER = 0x0078,

	CMD_SYNC = 0x05, CMD_MAPD = 0x08, CMD_MAPC = 0x09, CMD_MAPTI = 0x0a, CMD_INV = 0x0c, CMD_INVALL = 0x0d,
	CMD_DISCARD = 0x0f,
};

#define GITS_CTLR_ENABLED       (1U << 0)
#define GITS_CTLR_QUIESCENT     (1U << 31)
#define GICR_CTLR_ENABLE_LPIS   (1U << 0)
#define GICR_CTLR_RWP           (1U << 3)

#define VALID                   (1ULL << 63)
#define SHARE_MASK              (3ULL << 10)
#define SHARE_INNER             (1ULL << 10)
#define CACHE_BASER             (7ULL << 59)
#define CACHE_BASER_NC          (1ULL << 59)
#define CACHE_BASER_MASK        (7ULL << 59)
#define CACHE_GICR              (7ULL << 7)
#define CACHE_GICR_NC           (1ULL << 7)
#define CACHE_GICR_MASK         (7ULL << 7)

#define BASER_TYPE(b)           (((b) >> 56) & 7)
#define BASER_DEVICES           1
#define BASER_COLLECTIONS       4
#define BASER_ENTRY(b)          ((((b) >> 48) & 0x1f) + 1)
#define BASER_PAGE_MASK         (3ULL << 8)

#define LPI_ID_BITS             14
#define LPI_PRIORITY            0xa0
#define LPI_ENABLED             1

#define QUEUE_SIZE              0x10000
#define COMMAND_SIZE            32
#define DEVICE_BITS_MIN         16
#define DEVICE_BITS_MAX         20
#define SPINS                   1000000
#define COMMAND_TIMEOUT_MS      1000
#define EVENT_BITS              5

struct Device {
	struct Device *next;
	uint32_t id;
};

static struct {
	volatile uint8_t *regs;
	uint64_t doorbell;
	uint64_t target;
	IOSimpleLock *lock;
	uint8_t *queue;
	uint32_t write;
	bool queueCoherent, tablesCoherent, propertiesCoherent;
	uint8_t *properties;
	uint32_t count;
	unsigned ittEntry, deviceBits, eventBits;
	struct {
		uint32_t device, event;
		bool used;
	} *owner;
	struct Device *devices;
	thread_call_t report;
	bool stuck;
} its;

static uint32_t rd32(volatile uint8_t *b, uint32_t off) { return *(volatile uint32_t *)(void *)(uintptr_t)(b + off); }
static uint64_t rd64(volatile uint8_t *b, uint32_t off) { return *(volatile uint64_t *)(void *)(uintptr_t)(b + off); }
static void wr32(volatile uint8_t *b, uint32_t off, uint32_t v) { *(volatile uint32_t *)(void *)(uintptr_t)(b + off) = v; }
static void wr64(volatile uint8_t *b, uint32_t off, uint64_t v) { *(volatile uint64_t *)(void *)(uintptr_t)(b + off) = v; }

static uint8_t *
table(size_t size, uint64_t align, uint64_t *pa)
{
	size = (size + 0xfff) & ~(size_t)0xfff;
	IOBufferMemoryDescriptor *m = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous, size, 0x0000ffffffffffffULL & ~(align - 1));
	if (m == NULL) {
		return NULL;
	}
	uint8_t *va = (uint8_t *)m->getBytesNoCopy();
	*pa = m->getPhysicalSegment(0, NULL, kIOMemoryMapperNone);
	bzero(va, size);
	CleanPoC_DcacheRegion((vm_offset_t)va, size);
	return va;
}

#pragma mark Commands

static void
stop(void)
{
	its.stuck = true;
	thread_call_enter(its.report);
}

static void
reportStop(thread_call_param_t, thread_call_param_t)
{
	IOLog("SBSAITS: the ITS stopped taking commands (CREADR 0x%llx, CWRITER 0x%llx); message interrupts stay as they are\n",
	    rd64(its.regs, GITS_CREADR), rd64(its.regs, GITS_CWRITER));
}

static bool
waitForRead(bool (*done)(uint64_t read, uint32_t offset), uint32_t offset)
{
	uint64_t deadline = 0;
	while (!its.stuck) {
		uint64_t read = rd64(its.regs, GITS_CREADR);
		if (done(read & 0xfffe0, offset)) {
			return true;
		}
		if (deadline == 0) {
			clock_interval_to_deadline(COMMAND_TIMEOUT_MS, kMillisecondScale, &deadline);
		}
		if ((read & 1) || mach_absolute_time() > deadline) {
			stop();
		}
	}
	return false;
}

static bool isAt(uint64_t read, uint32_t offset) { return read == offset; }
static bool isNotAt(uint64_t read, uint32_t offset) { return read != offset; }

static void
command(uint64_t a, uint64_t b, uint64_t c)
{
	uint32_t next = (its.write + COMMAND_SIZE) % QUEUE_SIZE;
	if (!waitForRead(isNotAt, next)) {
		return;
	}
	uint64_t *slot = (uint64_t *)(void *)(its.queue + its.write);
	slot[0] = a;
	slot[1] = b;
	slot[2] = c;
	slot[3] = 0;
	if (!its.queueCoherent) {
		CleanPoC_DcacheRegion((vm_offset_t)slot, COMMAND_SIZE);
	}
	its.write = next;
}

static bool
run(void)
{
	command(CMD_SYNC, 0, its.target << 16);
	if (its.stuck) {
		return false;
	}
	__builtin_arm_dsb(0xf);
	wr64(its.regs, GITS_CWRITER, its.write);
	return waitForRead(isAt, its.write);
}

static void
setProperty(uint32_t lpi, bool on)
{
	its.properties[lpi] = LPI_PRIORITY | (on ? LPI_ENABLED : 0);
	if (!its.propertiesCoherent) {
		CleanPoC_DcacheRegion((vm_offset_t)&its.properties[lpi], 1);
	}
	__builtin_arm_dsb(0xf);
}

static void
enable(uint32_t lpi, bool on)
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(its.lock);
	if (lpi < its.count && its.owner[lpi].used) {
		setProperty(lpi, on);
		command(CMD_INV | (uint64_t)its.owner[lpi].device << 32, its.owner[lpi].event, 0);
		run();
	}
	IOSimpleLockUnlockEnableInterrupt(its.lock, state);
}

#pragma mark Start

static bool
setBase(uint32_t off, uint64_t entries)
{
	uint64_t was = rd64(its.regs, off), pa;
	uint64_t entry = BASER_ENTRY(was), bytes = entries * entry;
	static const uint32_t sizes[] = { 0x10000, 0x4000, 0x1000 };
	static const uint64_t codes[] = { 2ULL << 8, 1ULL << 8, 0 };
	for (unsigned i = 0; i < 3; i++) {
		uint64_t pages = (bytes + sizes[i] - 1) / sizes[i];
		uint64_t want = VALID | CACHE_BASER | SHARE_INNER | codes[i] | (pages - 1);
		wr64(its.regs, off, (want & ~VALID));
		if (pages > 256 || (rd64(its.regs, off) & BASER_PAGE_MASK) != codes[i]) {
			continue;
		}
		uint8_t *va = table((size_t)(pages * sizes[i]), sizes[i], &pa);
		if (va == NULL || pa >> 48) {
			return false;
		}
		wr64(its.regs, off, want | pa);
		uint64_t got = rd64(its.regs, off);
		if (!(got & SHARE_MASK)) {
			its.tablesCoherent = false;
			wr64(its.regs, off, (want & ~(CACHE_BASER_MASK | SHARE_MASK)) | CACHE_BASER_NC | pa);
		}
		return true;
	}
	return false;
}

static const char *
startLPIs(void)
{
	volatile uint8_t *gicr = (volatile uint8_t *)pe_gic_boot_redistributor();
	if (gicr == NULL) {
		return "no redistributor";
	}
	if (rd32(gicr, GICR_CTLR) & GICR_CTLR_ENABLE_LPIS) {
		wr32(gicr, GICR_CTLR, rd32(gicr, GICR_CTLR) & ~GICR_CTLR_ENABLE_LPIS);
		for (int i = 0; i < SPINS && (rd32(gicr, GICR_CTLR) & GICR_CTLR_RWP); i++) {
		}
		uint32_t control = rd32(gicr, GICR_CTLR);
		if (control & GICR_CTLR_ENABLE_LPIS) {
			return "the firmware left its message interrupts on";
		}
		if (control & GICR_CTLR_RWP) {
			return "the redistributor does not finish switching them off";
		}
	}
	uint64_t propertiesPA, pendingPA;
	its.properties = table((1U << LPI_ID_BITS) - PIE_GIC_LPI_MIN, 0x1000, &propertiesPA);
	uint8_t *pending = table(0x10000, 0x10000, &pendingPA);
	if (its.properties == NULL || pending == NULL) {
		return "no memory";
	}
	memset(its.properties, LPI_PRIORITY, (1U << LPI_ID_BITS) - PIE_GIC_LPI_MIN);
	CleanPoC_DcacheRegion((vm_offset_t)its.properties, (1U << LPI_ID_BITS) - PIE_GIC_LPI_MIN);

	uint64_t v = propertiesPA | CACHE_GICR | SHARE_INNER | (LPI_ID_BITS - 1);
	wr64(gicr, GICR_PROPBASER, v);
	its.propertiesCoherent = (rd64(gicr, GICR_PROPBASER) & SHARE_MASK) != 0;
	if (!its.propertiesCoherent) {
		wr64(gicr, GICR_PROPBASER, (v & ~(CACHE_GICR_MASK | SHARE_MASK)) | CACHE_GICR_NC);
	}
	v = pendingPA | CACHE_GICR | SHARE_INNER | 1ULL << 62;
	wr64(gicr, GICR_PENDBASER, v);
	if (!(rd64(gicr, GICR_PENDBASER) & SHARE_MASK)) {
		wr64(gicr, GICR_PENDBASER, (v & ~(CACHE_GICR_MASK | SHARE_MASK)) | CACHE_GICR_NC);
	}
	__builtin_arm_dsb(0xf);
	wr32(gicr, GICR_CTLR, rd32(gicr, GICR_CTLR) | GICR_CTLR_ENABLE_LPIS);
	__builtin_arm_dsb(0xf);
	return NULL;
}

static const char *
start(IORegistryEntry *node, uint32_t lastID)
{
	OSArray *mem = IODTResolveAddressing(node, "reg", NULL);
	IOMemoryDescriptor *range = mem != NULL ? OSDynamicCast(IOMemoryDescriptor, mem->getObject(0)) : NULL;
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	its.count = pe_gic_num_lpis();
	its.lock = IOSimpleLockAlloc();
	its.owner = IONewZero(__typeof__(*its.owner), its.count);
	its.report = thread_call_allocate(&reportStop, NULL);
	if (map == NULL || its.count == 0 || its.lock == NULL || its.owner == NULL || its.report == NULL) {
		return "no registers or memory";
	}
	its.regs = (volatile uint8_t *)map->getVirtualAddress();
	its.doorbell = map->getPhysicalAddress() + GITS_TRANSLATER;

	wr32(its.regs, GITS_CTLR, rd32(its.regs, GITS_CTLR) & ~GITS_CTLR_ENABLED);
	for (int i = 0; !(rd32(its.regs, GITS_CTLR) & GITS_CTLR_QUIESCENT); i++) {
		if (i > SPINS) {
			return "it does not stop";
		}
	}
	uint64_t typer = rd64(its.regs, GITS_TYPER);
	its.ittEntry = (unsigned)((typer >> 4) & 0xf) + 1;
	its.eventBits = (unsigned)((typer >> 8) & 0x1f) + 1;
	its.deviceBits = (unsigned)((typer >> 13) & 0x1f) + 1;
	unsigned bits = DEVICE_BITS_MIN;
	while (bits < DEVICE_BITS_MAX && lastID >> bits) {
		bits++;
	}
	if (its.deviceBits > bits) {
		its.deviceBits = bits;
	}

	const char *problem = startLPIs();
	if (problem != NULL) {
		return problem;
	}
	volatile uint8_t *gicr = (volatile uint8_t *)pe_gic_boot_redistributor();
	its.target = typer & (1ULL << 19) ? ml_vtophys((vm_offset_t)gicr) >> 16 : (rd64(gicr, GICR_TYPER) >> 8) & 0xffff;

	its.tablesCoherent = true;
	for (uint32_t i = 0; i < 8; i++) {
		uint32_t off = GITS_BASER + 8 * i;
		uint64_t type = BASER_TYPE(rd64(its.regs, off));
		if (type == BASER_DEVICES && !setBase(off, 1ULL << its.deviceBits)) {
			return "no device table";
		} else if (type == BASER_COLLECTIONS && !setBase(off, 1)) {
			return "no collection table";
		}
	}
	uint64_t pa;
	its.queue = table(QUEUE_SIZE, 0x10000, &pa);
	if (its.queue == NULL) {
		return "no command queue";
	}
	uint64_t v = VALID | CACHE_BASER | SHARE_INNER | pa | (QUEUE_SIZE / 0x1000 - 1);
	wr64(its.regs, GITS_CBASER, v);
	its.queueCoherent = (rd64(its.regs, GITS_CBASER) & SHARE_MASK) != 0;
	if (!its.queueCoherent) {
		wr64(its.regs, GITS_CBASER, (v & ~(CACHE_BASER_MASK | SHARE_MASK)) | CACHE_BASER_NC);
	}
	wr64(its.regs, GITS_CWRITER, 0);
	wr32(its.regs, GITS_CTLR, rd32(its.regs, GITS_CTLR) | GITS_CTLR_ENABLED);

	IOInterruptState state = IOSimpleLockLockDisableInterrupt(its.lock);
	command(CMD_MAPC, 0, VALID | its.target << 16);
	command(CMD_INVALL, 0, 0);
	bool ok = run();
	IOSimpleLockUnlockEnableInterrupt(its.lock, state);
	if (!ok) {
		return "it does not take commands";
	}
	pe_gic_set_lpi_enable(enable);
	IOLog("SBSAITS: %u message interrupts, device IDs of %u bits, event IDs of %u, %s\n", its.count, its.deviceBits,
	    its.eventBits, its.queueCoherent && its.tablesCoherent && its.propertiesCoherent ? "coherent" : "not coherent");
	return NULL;
}

static LCK_GRP_DECLARE(startGroup, "SBSAITS");
static LCK_MTX_DECLARE(startLock, &startGroup);

bool
SBSAITSStart(IORegistryEntry *node, uint32_t lastID)
{
	static bool started, works;
	lck_mtx_lock(&startLock);
	if (!started) {
		const char *problem = start(node, lastID);
		if (problem != NULL) {
			IOLog("SBSAITS: no message interrupts: %s\n", problem);
			its.count = 0;
		}
		started = true;
		works = problem == NULL;
	}
	lck_mtx_unlock(&startLock);
	return works;
}

static bool
known(uint32_t deviceID)
{
	for (struct Device *d = its.devices; d != NULL; d = d->next) {
		if (d->id == deviceID) {
			return true;
		}
	}
	return false;
}

int
SBSAITSReserve(uint32_t deviceID, unsigned count, uint32_t *irqs, uint64_t *doorbell)
{
	unsigned bits = its.eventBits < EVENT_BITS ? its.eventBits : EVENT_BITS;
	if (its.count == 0 || deviceID >> its.deviceBits || count > 1U << bits) {
		return ENOTSUP;
	}
	lck_mtx_lock(&startLock);
	uint64_t table_pa = 0;
	struct Device *device = NULL;
	if (!known(deviceID)) {
		size_t size = (size_t)its.ittEntry << bits;
		device = IOMallocType(struct Device);
		if (table(size < 256 ? 256 : size, 0x1000, &table_pa) == NULL) {
			IOFreeType(device, struct Device);
			lck_mtx_unlock(&startLock);
			return ENOSPC;
		}
		device->id = deviceID;
		device->next = its.devices;
		its.devices = device;
	}
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(its.lock);
	uint64_t name = (uint64_t)deviceID << 32;
	if (device != NULL) {
		command(CMD_MAPD | name, bits - 1, VALID | table_pa);
	}
	unsigned found = 0;
	for (uint32_t lpi = 0; lpi < its.count && found < count; lpi++) {
		if (!its.owner[lpi].used) {
			irqs[found++] = PIE_GIC_LPI_IRQ + lpi;
		}
	}
	int error = found < count ? ENOSPC : 0;
	for (uint32_t lpi = 0; lpi < its.count; lpi++) {
		if (its.owner[lpi].used && its.owner[lpi].device == deviceID) {
			error = ENOTSUP;
		}
	}
	for (uint32_t i = 0; error == 0 && i < count; i++) {
		uint32_t lpi = irqs[i] - PIE_GIC_LPI_IRQ;
		its.owner[lpi].device = deviceID;
		its.owner[lpi].event = i;
		its.owner[lpi].used = true;
		setProperty(lpi, false);
		command(CMD_MAPTI | name, i | (uint64_t)(PIE_GIC_LPI_MIN + lpi) << 32, 0);
	}
	if (!run()) {
		error = EIO;
	}
	IOSimpleLockUnlockEnableInterrupt(its.lock, state);
	lck_mtx_unlock(&startLock);
	*doorbell = its.doorbell;
	return error;
}

void
SBSAITSRelease(uint32_t deviceID, unsigned count, const uint32_t *irqs)
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(its.lock);
	for (unsigned i = 0; i < count; i++) {
		uint32_t lpi = irqs[i] - PIE_GIC_LPI_IRQ;
		setProperty(lpi, false);
		command(CMD_DISCARD | (uint64_t)deviceID << 32, its.owner[lpi].event, 0);
	}
	if (run()) {
		for (unsigned i = 0; i < count; i++) {
			its.owner[irqs[i] - PIE_GIC_LPI_IRQ].used = false;
		}
	}
	IOSimpleLockUnlockEnableInterrupt(its.lock, state);
}
