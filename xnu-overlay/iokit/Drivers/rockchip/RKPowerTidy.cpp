/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>
#include <pexpert/pexpert.h>

#include "../../pie/rockchip.h"
#include "../rpi/RPiPlatform.h"
#include "RKSoC.h"

/*
 * Boot argument: pie_rkpower=0 leaves every domain and clock on.
 */
enum {
	PMU_BUS_IDLE_REQ = 0x50, PMU_BUS_IDLE_ACK = 0x60, PMU_BUS_IDLE_ST = 0x68,
	PMU_PWR_DWN_ST = 0x98, PMU_PWR_GATE = 0xa0,
	SETTLE_MS = 10000, WAIT_US = 10000, MAX_USERS = 8, MAX_BASES = 512,
	PD_NPU = 6, PD_GPU = 7, PD_VI = 8, PD_VO = 9, PD_RGA = 10, PD_VPU = 11, PD_RKVDEC = 13, PD_RKVENC = 14,
};
#define USER_ALWAYS 0xffffffffU

struct rk_domain {
	uint8_t id, pwr, req;
	bool noDriver;
	int graphics;
};

static const struct rk_domain kDomains[] = {
	{ PD_GPU, 0, 1, false, PIE_RK_PD_GPU },
	{ PD_VI, 6, 3, true, -1 },
	{ PD_VO, 7, 4, false, PIE_RK_PD_VO },
	{ PD_RGA, 5, 5, true, PIE_RK_PD_RGA },
	{ PD_VPU, 2, 6, true, PIE_RK_PD_VPU },
	{ PD_RKVDEC, 4, 8, true, PIE_RK_PD_RKVDEC },
	{ PD_RKVENC, 3, 7, true, -1 },
};

struct rk_gate {
	uint8_t pmu, reg;
	uint16_t mask;
	uint32_t users[MAX_USERS];
};

static const struct rk_gate kGates[] = {
	{ 0,  5, 0x0400, { 0xfe400000 } },
	{ 0,  5, 0x0800, { 0xfe410000 } },
	{ 0,  5, 0x1000, { 0xfe420000 } },
	{ 0,  5, 0x2000, { 0xfe430000 } },
	{ 0,  5, 0xc000, { 0xfe440000 } },
	{ 0,  6, 0x8088, {  } },
	{ 0,  6, 0x0055, { 0xfe400000 } },
	{ 0,  6, 0x5400, { 0xfe410000 } },
	{ 0,  6, 0x0100, { 0xfe410000, USER_ALWAYS } },
	{ 0,  6, 0x0800, { USER_ALWAYS } },
	{ 0,  7, 0x1888, {  } },
	{ 0,  7, 0x0005, { 0xfe420000 } },
	{ 0,  7, 0x0550, { 0xfe430000 } },
	{ 0,  7, 0x6000, { 0xfe460000 } },
	{ 0,  8, 0xf87b, {  } },
	{ 0,  9, 0x000b, {  } },
	{ 0,  9, 0x0014, { 0xfe300000 } },
	{ 0,  9, 0x03e0, { 0xfe310000 } },
	{ 0, 10, 0x0010, {  } },
	{ 0, 10, 0x0001, { 0xf, 0xfc400000, 0xfc800000, 0xfcc00000, 0xfd000000, 0xfe830000, 0xfe840000, USER_ALWAYS } },
	{ 0, 10, 0x0700, { 0xfcc00000 } },
	{ 0, 10, 0x7000, { 0xfd000000 } },
	{ 0, 11, 0x0007, {  } },
	{ 0, 11, 0x0070, { 0xfc400000 } },
	{ 0, 11, 0x0700, { 0xfc800000 } },
	{ 0, 12, 0x1f00, {  } },
	{ 0, 12, 0x001f, { USER_ALWAYS } },
	{ 0, 13, 0x005f, {  } },
	{ 0, 15, 0x11d0, {  } },
	{ 0, 17, 0x0040, {  } },
	{ 0, 17, 0x0003, { 0xfe000000 } },
	{ 0, 17, 0x043c, { 0xfe010000 } },
	{ 0, 18, 0x0004, { 0x8 } },
	{ 0, 18, 0x2800, { 0x8, 0xfdfe0000 } },
	{ 0, 18, 0x0601, { 0x8, 0xfdfe0000, 0xfdfe0800 } },
	{ 0, 19, 0x0717, { 0x8 } },
	{ 0, 21, 0x0307, { 0x9 } },
	{ 0, 21, 0x0080, { 0x9, 0xfe070000 } },
	{ 0, 21, 0x0038, { 0x9, 0xfe0a0000 } },
	{ 0, 22, 0xd000, { 0xa } },
	{ 0, 22, 0x0033, { 0xb, 0xfdea0000, 0xfdea0800 } },
	{ 0, 23, 0x3f80, { 0xa } },
	{ 0, 23, 0x0070, { 0xa, 0xfdeb0000 } },
	{ 0, 23, 0x0003, { 0xa, 0xfdeb0000, 0xfdee0000, 0xfdee0800 } },
	{ 0, 23, 0xc000, { 0xa, 0xfdee0000, 0xfdee0800 } },
	{ 0, 24, 0x01c3, { 0xe } },
	{ 0, 25, 0x01f3, { 0xd } },
	{ 0, 26, 0x0070, { 0xfe710000 } },
	{ 0, 26, 0x0180, { 0xfe720000 } },
	{ 0, 27, 0x07e0, {  } },
	{ 0, 28, 0x00b0, { 0xfe670000 } },
	{ 0, 28, 0x0b00, { 0xfe680000 } },
	{ 0, 28, 0xb000, { 0xfe690000 } },
	{ 0, 29, 0x000b, { 0xfe6a0000 } },
	{ 0, 29, 0x00b0, { 0xfe6b0000 } },
	{ 0, 29, 0x0b00, { 0xfe6c0000 } },
	{ 0, 29, 0xb000, { 0xfe6d0000 } },
	{ 0, 30, 0x0003, { 0xfe5a0000 } },
	{ 0, 30, 0x000c, { 0xfe5b0000 } },
	{ 0, 30, 0x0030, { 0xfe5c0000 } },
	{ 0, 30, 0x00c0, { 0xfe5d0000 } },
	{ 0, 30, 0x0300, { 0xfe5e0000 } },
	{ 0, 30, 0x0c00, { 0xfe610000 } },
	{ 0, 30, 0x3000, { 0xfe620000 } },
	{ 0, 30, 0xc000, { 0xfe630000 } },
	{ 0, 31, 0x8000, {  } },
	{ 0, 31, 0x0003, { 0xfe640000 } },
	{ 0, 31, 0x6000, { 0xfe6f0000, 0xfe6f0010, 0xfe6f0020, 0xfe6f0030 } },
	{ 0, 32, 0x0004, {  } },
	{ 0, 32, 0x0003, { 0xfe700000, 0xfe700010, 0xfe700020, 0xfe700030 } },
	{ 0, 33, 0x0100, {  } },
	{ 0, 33, 0x8000, { 0xfe860000 } },
	{ 0, 33, 0x2000, { 0xfe870000 } },
	{ 0, 34, 0x4010, {  } },
	{ 0, 34, 0x0020, { 0xfe830000 } },
	{ 0, 34, 0x0040, { 0xfe840000 } },
	{ 1,  1, 0x002c, { 0xfdd50000 } },
	{ 1,  2, 0xe100, {  } },
	{ 1,  2, 0x0600, { 0xfe830000 } },
	{ 1,  2, 0x1800, { 0xfe840000 } },
};

class RKPowerTidy : public IOService
{
	OSDeclareDefaultStructors(RKPowerTidy);

	IOMemoryMap *cru, *pmucru, *pmu;
	uint32_t controller;
	uint32_t bases[MAX_BASES];
	unsigned nbases;
	uint32_t keptDomains, offDomains;

	static void run(void *arg, wait_result_t);
	void tidy(void);
	bool scan(void);
	bool baseInUse(uint32_t base);
	bool userInUse(uint32_t user);
	int managedUser(const struct rk_gate *g);
	bool waitBits(uint32_t off, uint32_t mask, uint32_t want);
	bool domainOff(const struct rk_domain *d);
	void busBack(const struct rk_domain *d);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(RKPowerTidy, IOService);
#define super IOService

static bool
cell(IORegistryEntry *node, const char *name, unsigned index, uint32_t *value)
{
	OSData *d = OSDynamicCast(OSData, node->getProperty(name));
	if (d == NULL || d->getLength() < (index + 1) * 4) {
		return false;
	}
	*value = OSSwapBigToHostInt32(((const uint32_t *)d->getBytesNoCopy())[index]);
	return true;
}

/* Whether the node is enabled: no status, or "okay" or "ok". */
static bool
enabled(IORegistryEntry *node)
{
	OSData *d = OSDynamicCast(OSData, node->getProperty("status"));
	if (d == NULL) {
		return true;
	}
	const char *s = (const char *)d->getBytesNoCopy();
	size_t n = strnlen(s, d->getLength());
	return (n == 4 && strncmp(s, "okay", 4) == 0) || (n == 2 && strncmp(s, "ok", 2) == 0);
}

/* Whether IODTResolveAddressCell() can resolve an address under the entry without a panic. */
static bool
resolvable(IORegistryEntry *entry)
{
	IORegistryEntry *e = entry;
	e->retain();
	bool ok = true;
	while (ok) {
		UInt32 sizeCells = 0, addressCells = 0, parentSize = 0, parentAddress = 0;
		IODTGetCellCounts(e, &sizeCells, &addressCells);
		if (addressCells == 0 || sizeCells + addressCells > 8) {
			ok = false;
			break;
		}
		OSData *ranges = OSDynamicCast(OSData, e->getProperty("ranges"));
		if (ranges == NULL) {
			break;
		}
		IORegistryEntry *parent = e->copyParentEntry(gIODTPlane);
		if (parent == NULL) {
			ok = false;
			break;
		}
		IODTGetCellCounts(parent, &parentSize, &parentAddress);
		if (ranges->getLength() != 0 && (sizeCells == 0 || addressCells != parentAddress ||
		    (addressCells != 1 && addressCells != 2))) {
			ok = false;
		}
		e->release();
		e = parent;
	}
	e->release();
	return ok;
}

/* The node's first register base, 0 if it has none. */
static uint32_t
baseOf(IORegistryEntry *node)
{
	OSData *reg = OSDynamicCast(OSData, node->getProperty("reg"));
	IORegistryEntry *parent = reg != NULL ? node->copyParentEntry(gIODTPlane) : NULL;
	UInt32 sizeCells = 0, addressCells = 0;
	IOPhysicalAddress phys = 0;
	IOPhysicalLength len = 0;
	if (parent != NULL) {
		IODTGetCellCounts(parent, &sizeCells, &addressCells);
		if (sizeCells == 0 || reg->getLength() < 4 * (sizeCells + addressCells) || !resolvable(parent) ||
		    !IODTResolveAddressCell(parent, (UInt32 *)(uintptr_t)reg->getBytesNoCopy(), &phys, &len) ||
		    phys > 0xffffffffULL) {
			phys = 0;
		}
	}
	OSSafeReleaseNULL(parent);
	return (uint32_t)phys;
}

static const struct rk_domain *
findDomain(uint32_t id)
{
	for (size_t i = 0; i < sizeof(kDomains) / sizeof(kDomains[0]); i++) {
		if (kDomains[i].id == id) {
			return &kDomains[i];
		}
	}
	return NULL;
}

bool
RKPowerTidy::start(IOService *provider)
{
	uint32_t on = 1;
	if (PE_parse_boot_argn("pie_rkpower", &on, sizeof(on)) && on == 0) {
		IOLog("RKPowerTidy: pie_rkpower=0: nothing turned off\n");
		return false;
	}
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	bool known = root != NULL && IODTMatchNubWithKeys(root, "('anbernic,rg353v', 'miyoo,flip-v2')");
	OSSafeReleaseNULL(root);
	if (!known) {
		IOLog("RKPowerTidy: no gate table for this board; nothing turned off\n");
		return false;
	}
	if (!super::start(provider)) {
		return false;
	}
	cru = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	pmucru = RKMapCompatible("rockchip,rk3568-pmucru");
	pmu = RKMapCompatible("rockchip,rk3568-pmu");
	if (cru == NULL || pmucru == NULL || pmu == NULL || !RKStartThread(this, run, "RKPowerTidy")) {
		IOLog("RKPowerTidy: no CRU, PMU CRU or PMU registers; nothing turned off\n");
		super::stop(provider);
		return false;
	}
	registerService();
	return true;
}

void
RKPowerTidy::free(void)
{
	OSSafeReleaseNULL(cru);
	OSSafeReleaseNULL(pmucru);
	OSSafeReleaseNULL(pmu);
	super::free();
}

/* Waits for the boot volume, for IOKit to settle and then SETTLE_MS more, and turns the unused blocks off. */
void
RKPowerTidy::run(void *arg, wait_result_t)
{
	RKPowerTidy *me = (RKPowerTidy *)arg;
	RKWaitForBootVolume(60);
	IOService::getServiceRoot()->waitQuiet(60ULL * NSEC_PER_SEC);
	IOSleep(SETTLE_MS);
	me->tidy();
	me->release();
}

/* The power controller's phandle and the register bases of the nodes in use; false if the walk failed. */
bool
RKPowerTidy::scan(void)
{
	controller = 0;
	nbases = 0;
	OSArray *pcs = RPiDTFindCompatible("rockchip,rk3568-power-controller");
	IORegistryEntry *pc = pcs != NULL ? OSDynamicCast(IORegistryEntry, pcs->getObject(0)) : NULL;
	OSData *ph = pc != NULL ? OSDynamicCast(OSData, pc->getProperty("AAPL,phandle")) : NULL;
	if (ph != NULL && ph->getLength() == 4) {
		controller = *(const uint32_t *)ph->getBytesNoCopy();
	}
	OSSafeReleaseNULL(pcs);
	keptDomains = 0;
	IORegistryIterator *it = IORegistryIterator::iterateOver(IORegistryEntry::getRegistryRoot(), gIODTPlane,
	    kIORegistryIterateRecursively);
	if (it == NULL) {
		return false;
	}
	do {
		it->reset();
		nbases = 0;
		keptDomains = 0;
		for (IORegistryEntry *e; (e = it->getNextObject()) != NULL;) {
			if (!enabled(e)) {
				continue;
			}
			uint32_t p, id;
			const struct rk_domain *d = NULL;
			if (controller != 0 && cell(e, "power-domains", 0, &p) && p == controller &&
			    cell(e, "power-domains", 1, &id)) {
				d = findDomain(id);
				if (d != NULL && d->noDriver) {
					continue;
				}
				if (d != NULL) {
					keptDomains |= 1U << d->id;
				}
			}
			uint32_t base = baseOf(e);
			if (base >= 0x100 && nbases < MAX_BASES) {
				bases[nbases++] = base;
			}
		}
	} while (!it->isValid());
	it->release();
	return true;
}

bool
RKPowerTidy::baseInUse(uint32_t base)
{
	if (nbases == MAX_BASES) {
		return true;
	}
	for (unsigned i = 0; i < nbases; i++) {
		if (bases[i] == base) {
			return true;
		}
	}
	return false;
}

/* A user is in use when its block is, or for a domain, when the domain stays on. */
bool
RKPowerTidy::userInUse(uint32_t user)
{
	if (user == USER_ALWAYS) {
		return true;
	}
	if (user >= 0x100) {
		return baseInUse(user);
	}
	return findDomain(user) == NULL || (offDomains & (1U << user)) == 0;
}

/* The domain of a gate row that a driver may turn on at any time, or -1. */
int
RKPowerTidy::managedUser(const struct rk_gate *g)
{
	const struct rk_domain *d = g->users[0] < 0x100 ? findDomain(g->users[0]) : NULL;
	return d != NULL && d->noDriver ? d->graphics : -1;
}

bool
RKPowerTidy::waitBits(uint32_t off, uint32_t mask, uint32_t want)
{
	for (unsigned us = 0; us < WAIT_US; us += 10) {
		if ((RKRead(pmu, off) & mask) == want) {
			return true;
		}
		IODelay(10);
	}
	return false;
}

/*
 * The domain off: its bus idle first, then its power. Undone if a step does
 * not finish; if the power does not come back either, the bus stays idle.
 */
bool
RKPowerTidy::domainOff(const struct rk_domain *d)
{
	uint32_t pwr = 1U << d->pwr, req = 1U << d->req;
	RKWriteMasked(pmu, PMU_BUS_IDLE_REQ, req, req);
	if (!waitBits(PMU_BUS_IDLE_ACK, req, req) || !waitBits(PMU_BUS_IDLE_ST, req, req)) {
		RKWriteMasked(pmu, PMU_BUS_IDLE_REQ, req, 0);
		busBack(d);
		IOLog("RKPowerTidy: domain %u stays on: its bus does not go idle\n", d->id);
		return false;
	}
	RKWriteMasked(pmu, PMU_PWR_GATE, pwr, pwr);
	if (!waitBits(PMU_PWR_DWN_ST, pwr, pwr)) {
		RKWriteMasked(pmu, PMU_PWR_GATE, pwr, 0);
		if (!waitBits(PMU_PWR_DWN_ST, pwr, 0)) {
			IOLog("RKPowerTidy: domain %u is in an unknown state; its bus stays idle\n", d->id);
			return false;
		}
		RKWriteMasked(pmu, PMU_BUS_IDLE_REQ, req, 0);
		busBack(d);
		IOLog("RKPowerTidy: domain %u stays on: it does not power down\n", d->id);
		return false;
	}
	return true;
}

/* After an idle request is withdrawn: logs if the bus does not leave idle. */
void
RKPowerTidy::busBack(const struct rk_domain *d)
{
	uint32_t req = 1U << d->req;
	if (!waitBits(PMU_BUS_IDLE_ACK, req, 0) || !waitBits(PMU_BUS_IDLE_ST, req, 0)) {
		IOLog("RKPowerTidy: domain %u: its bus stays idle\n", d->id);
	}
}

void
RKPowerTidy::tidy(void)
{
	if (!scan()) {
		IOLog("RKPowerTidy: the device tree could not be read; nothing turned off\n");
		return;
	}
	if (controller == 0) {
		IOLog("RKPowerTidy: no power controller in the device tree; nothing turned off\n");
		return;
	}
	offDomains = 0;
	uint32_t failed = 0;
	for (size_t i = 0; i < sizeof(kDomains) / sizeof(kDomains[0]); i++) {
		const struct rk_domain *d = &kDomains[i];
		uint32_t bit = 1U << d->id;
		if (keptDomains & bit) {
			continue;
		}
		if (d->graphics >= 0) {
			IOReturn r = RKGraphicsReleaseBoot((unsigned)d->graphics);
			if (r == kIOReturnSuccess) {
				offDomains |= bit;
			} else {
				IOLog("RKPowerTidy: domain %u stays on: graphics power answers 0x%x\n", d->id, r);
				failed |= bit;
			}
			continue;
		}
		if (RKRead(pmu, PMU_PWR_DWN_ST) & (1U << d->pwr)) {
			offDomains |= bit;
			continue;
		}
		if (domainOff(d)) {
			offDomains |= bit;
		} else {
			failed |= bit;
		}
	}
	unsigned closed = 0;
	for (size_t i = 0; i < sizeof(kGates) / sizeof(kGates[0]); i++) {
		const struct rk_gate *g = &kGates[i];
		bool used = false;
		for (unsigned u = 0; u < MAX_USERS && g->users[u] != 0 && !used; u++) {
			used = userInUse(g->users[u]);
		}
		int managed = managedUser(g);
		if (!used && managed >= 0) {
			closed += RKGraphicsCloseGates((unsigned)managed, RK_CRU_GATE(g->reg), g->mask);
		} else if (!used) {
			RKWriteMasked(g->pmu ? pmucru : cru, g->pmu ? RK_PMUCRU_GATE(g->reg) : RK_CRU_GATE(g->reg), g->mask, g->mask);
			closed++;
		}
	}
	setProperty("domains-off", offDomains, 32);
	setProperty("gate-rows-closed", closed, 32);
	IOLog("RKPowerTidy: domains off 0x%x, failed 0x%x; %u of %u gate rows closed\n", offDomains, failed, closed,
	    (unsigned)(sizeof(kGates) / sizeof(kGates[0])));
}
