/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <arm/machine_routines.h>
#include <kern/processor.h>
#include <kern/thread.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../../pie/cpu.h"
#include "../PIECPUFreqPolicy.h"
#include "../rockchip/RKSoC.h"
#include "QcomTSENS.h"

enum {
	ENABLE          = 0x000,
	DOMAIN_STATE    = 0x020,
	STATE_LVAL      = 0xFF,
	DVCS_CTRL       = 0x0B0,
	CTRL_PER_CORE   = 1U << 0,
	FREQ_LUT        = 0x100,
	PERF_STATE      = 0x320,

	CLUSTERS        = 3,
	SAMPLE_MS       = 100,
	COOL_MS         = 500,
	CPUFREQ_ROWS    = 40,
	CPUFREQ_XO_HZ   = 19200000,
	CPUFREQ_GPLL_HZ = 300000000,
	CPUFREQ_CPUS    = 8,
	START_WAIT_MS   = 5000,
	START_POLL_MS   = 5,
};

static const PIECPUFreqPolicy kPolicy = {
	.hot = 85000, .cool = 80000, .upPercent = 80, .aimPercent = 60,
	.cpus = CPUFREQ_CPUS, .slow = 0x0F,
	.fullPercent = 85, .roomPercent = 50, .lightPercent = 20, .calmSamples = 5,
};
using QcomCPUFreqTable = PIECPUFreqTable<CPUFREQ_ROWS>;

static inline void
QcomCPUFreqParse(const uint32_t lut[CPUFREQ_ROWS], QcomCPUFreqTable *t)
{
	t->count = 0;
	if (((lut[0] >> 16) & 7) == 0) {
		return;
	}
	for (unsigned i = 0; i < CPUFREQ_ROWS && (i == 0 || lut[i] != lut[i - 1]); i++) {
		uint64_t hz = (lut[i] >> 30) != 0 ? (uint64_t)(lut[i] & 0xff) * CPUFREQ_XO_HZ : CPUFREQ_GPLL_HZ;
		if (((lut[i] >> 16) & 7) < ((lut[0] >> 16) & 7) || hz == 0 || hz > UINT32_MAX ||
		    (t->count != 0 && hz <= t->hz[t->count - 1])) {
			if (i == 0) {
				return;
			}
			continue;
		}
		t->hz[t->count] = (uint32_t)hz;
		t->row[t->count++] = (uint8_t)i;
	}
}

static const char *const kGovernors[CPUFREQ_GOVERNORS] = { "ondemand", "performance", "powersave" };

static struct Cluster {
	const IOPhysicalAddress base;
	const unsigned first, count;
	volatile uint32_t *regs;
	QcomCPUFreqTable table;
	unsigned now, allowed, load;
	bool set;
} sClusters[CLUSTERS] = {
	{ .base = 0x18591000, .first = 0, .count = 4 },
	{ .base = 0x18592000, .first = 4, .count = 3 },
	{ .base = 0x18593000, .first = 7, .count = 1 },
};

static IOLock *sLock;
static IOMemoryMap *sMaps[CLUSTERS];
static bool sSteer;
static int sGovernor = CPUFREQ_ONDEMAND;
static unsigned sSampleMs = SAMPLE_MS;
static uint32_t sLimit;
static uint64_t sTransitions;
static uint64_t sOff;

static uint32_t
measured(const Cluster *c)
{
	uint64_t hz = (uint64_t)(c->regs[DOMAIN_STATE / 4] & STATE_LVAL) * CPUFREQ_XO_HZ;
	return hz <= UINT32_MAX ? (uint32_t)hz : 0;
}

static void
setSpeed(Cluster *c, unsigned entry)
{
	if (entry >= c->table.count || (c->set && entry == c->now)) {
		return;
	}
	unsigned cores = (c->regs[DVCS_CTRL / 4] & CTRL_PER_CORE) ? c->count : 1;
	for (unsigned i = 0; i < cores; i++) {
		c->regs[PERF_STATE / 4 + i] = c->table.row[entry];
	}
	c->now = entry;
	c->set = true;
	sTransitions++;
}

static unsigned
topOf(const Cluster *c)
{
	return sLimit != 0 ? MIN(c->allowed, c->table.atMost(sLimit)) : c->allowed;
}

static void
govern(Cluster *c)
{
	unsigned top = QcomTSENSHottest() == kQcomTSENSUnknown ? 0 : topOf(c);
	setSpeed(c, kPolicy.next(c->table, sGovernor, c->now, top, c->load));
}

static void
governAll(void)
{
	for (unsigned i = 0; i < CLUSTERS; i++) {
		govern(&sClusters[i]);
	}
	uint32_t most = 0;
	for (unsigned i = 0; i < CLUSTERS; i++) {
		most = MAX(most, sClusters[i].table.hz[sClusters[i].now]);
	}
	gPEClockFrequencyInfo.cpu_frequency_hz = most;
	gPEClockFrequencyInfo.cpu_clock_rate_hz = most;
}

enum { CF_CURRENT, CF_MIN, CF_MAX, CF_LIMIT, CF_TRANSITIONS, CF_LOAD, CF_SAMPLE_MS };

static int
sysctl_number SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	int64_t value = 0, wanted = 0;
	int changed = 0;
	IOLockLock(sLock);
	for (unsigned i = 0; i < CLUSTERS; i++) {
		const Cluster *c = &sClusters[i];
		if (c->table.count == 0) {
			continue;
		}
		int64_t one = arg2 == CF_CURRENT ? measured(c) : arg2 == CF_LOAD ? c->load :
		    arg2 == CF_MAX ? c->table.hz[c->table.count - 1] : 0;
		value = MAX(value, one);
	}
	switch (arg2) {
	case CF_MIN: value = sClusters[0].table.hz[0]; break;
	case CF_LIMIT: value = sLimit; break;
	case CF_TRANSITIONS: value = (int64_t)sTransitions; break;
	case CF_SAMPLE_MS: value = sSampleMs; break;
	}
	IOLockUnlock(sLock);
	bool is_int = arg2 == CF_LOAD || arg2 == CF_SAMPLE_MS;
	int small = (int)value, small_wanted = 0;
	int err = is_int ? sysctl_io_number(req, small, sizeof(small), &small_wanted, &changed) :
	    sysctl_io_number(req, value, sizeof(value), &wanted, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (arg2 == CF_SAMPLE_MS) {
		if (small_wanted < 10 || small_wanted > 1000) {
			return EINVAL;
		}
		IOLockLock(sLock);
		sSampleMs = (unsigned)small_wanted;
		IOLockUnlock(sLock);
		return 0;
	}
	if (arg2 != CF_LIMIT) {
		return EPERM;
	}
	if (wanted < 0 || wanted > UINT32_MAX) {
		return EINVAL;
	}
	IOLockLock(sLock);
	sLimit = (uint32_t)wanted;
	governAll();
	IOLockUnlock(sLock);
	return 0;
}

static int
sysctl_governor SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char name[16];
	int changed = 0;
	IOLockLock(sLock);
	strlcpy(name, kGovernors[sGovernor], sizeof(name));
	IOLockUnlock(sLock);
	int err = sysctl_io_string(req, name, sizeof(name), 0, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	for (int g = 0; g < CPUFREQ_GOVERNORS; g++) {
		if (strcmp(name, kGovernors[g]) == 0) {
			IOLockLock(sLock);
			sGovernor = g;
			governAll();
			IOLockUnlock(sLock);
			return 0;
		}
	}
	return EINVAL;
}

static int
sysctl_clusters SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	char text[1024];
	size_t used = 0;
	text[0] = '\0';
	IOLockLock(sLock);
	for (unsigned i = 0; i < CLUSTERS; i++) {
		const Cluster *c = &sClusters[i];
		if (c->table.count == 0) {
			continue;
		}
		used += (size_t)scnprintf(text + used, sizeof(text) - used, "%scpu%u", i != 0 ? " " : "", c->first);
		if (arg2 == 0) {
			used += (size_t)scnprintf(text + used, sizeof(text) - used, ":%u/%u/%u,%u%%", measured(c) / 1000000,
			    c->table.hz[c->now] / 1000000, c->table.hz[c->allowed] / 1000000, c->load);
			continue;
		}
		for (unsigned e = 0; e < c->table.count; e++) {
			used += (size_t)scnprintf(text + used, sizeof(text) - used, "%c%u", e != 0 ? ',' : ':',
			    c->table.hz[e] / 1000000);
		}
	}
	IOLockUnlock(sLock);
	return sysctl_io_string(req, text, sizeof(text), 0, NULL);
}

#define NUMBER(name, type, format, access, which, description) \
	SYSCTL_OID_MANUAL(_hw_cpufreq, OID_AUTO, name, type | access | CTLFLAG_LOCKED, NULL, which, \
	    sysctl_number, format, description)

SYSCTL_NODE_MANUAL(_hw, OID_AUTO, cpufreq, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "CPU clocks");
NUMBER(current, CTLTYPE_QUAD, "Q", CTLFLAG_RD, CF_CURRENT, "the fastest cluster's clock now, Hz");
NUMBER(min, CTLTYPE_QUAD, "Q", CTLFLAG_RD, CF_MIN, "the slowest speed, Hz");
NUMBER(max, CTLTYPE_QUAD, "Q", CTLFLAG_RD, CF_MAX, "the fastest speed, Hz");
NUMBER(max_limit, CTLTYPE_QUAD, "Q", CTLFLAG_RW, CF_LIMIT, "the governor's highest speed, Hz; 0: max");
NUMBER(transitions, CTLTYPE_QUAD, "Q", CTLFLAG_RD, CF_TRANSITIONS, "changes of speed since boot");
NUMBER(load, CTLTYPE_INT, "I", CTLFLAG_RD, CF_LOAD, "the busiest CPU's load over the last sample, percent");
NUMBER(sample_ms, CTLTYPE_INT, "I", CTLFLAG_RW, CF_SAMPLE_MS, "the governor's interval, 10-1000 ms");
SYSCTL_OID_MANUAL(_hw_cpufreq, OID_AUTO, governor, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_governor, "A", "ondemand, performance or powersave");
SYSCTL_OID_MANUAL(_hw_cpufreq, OID_AUTO, clusters, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_clusters, "A", "each cluster's first CPU:measured/asked for/allowed by the temperature in MHz,load");
SYSCTL_OID_MANUAL(_hw_cpufreq, OID_AUTO, speeds, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 1,
    sysctl_clusters, "A", "each cluster's first CPU:its speeds in MHz");

static struct sysctl_oid *const sOIDs[] = {
	&sysctl__hw_cpufreq, &sysctl__hw_cpufreq_current, &sysctl__hw_cpufreq_min, &sysctl__hw_cpufreq_max,
	&sysctl__hw_cpufreq_max_limit, &sysctl__hw_cpufreq_transitions, &sysctl__hw_cpufreq_load,
	&sysctl__hw_cpufreq_sample_ms, &sysctl__hw_cpufreq_governor, &sysctl__hw_cpufreq_clusters,
	&sysctl__hw_cpufreq_speeds,
};

class QcomCPUFreq : public IOService
{
	OSDeclareDefaultStructors(QcomCPUFreq);

	static void governorThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomCPUFreq, IOService);

static bool
isOn(const Cluster *c)
{
	return (c->regs[ENABLE / 4] & 1) != 0 && measured(c) != 0;
}

static uint32_t
readCluster(Cluster *c, uint32_t *firstRow, bool *haveRow)
{
	if (!isOn(c)) {
		return 0;
	}
	uint32_t lut[CPUFREQ_ROWS];
	for (unsigned e = 0; e < CPUFREQ_ROWS; e++) {
		lut[e] = c->regs[FREQ_LUT / 4 + e];
	}
	*firstRow = lut[0];
	*haveRow = true;
	QcomCPUFreqParse(lut, &c->table);
	return c->table.count && (c->regs[ENABLE / 4] & 1) ? measured(c) : 0;
}

static bool
setUpClusters(void)
{
	for (unsigned waited = 0; waited < START_WAIT_MS; waited += START_POLL_MS) {
		bool on = true;
		for (unsigned i = 0; i < CLUSTERS; i++) {
			on = on && isOn(&sClusters[i]);
		}
		if (on) {
			break;
		}
		IOSleep(START_POLL_MS);
	}
	unsigned off = 0;
	uint32_t max = 0;
	for (unsigned i = 0; i < CLUSTERS; i++) {
		Cluster *c = &sClusters[i];
		uint32_t firstRow = 0;
		bool haveRow = false;
		uint32_t hz = readCluster(c, &firstRow, &haveRow);
		if (!hz) {
			IOSleep(START_POLL_MS);
			hz = readCluster(c, &firstRow, &haveRow);
		}
		if (!hz) {
			if (haveRow && !c->table.count) {
				IOLog("QcomCPUFreq: cpu%u-%u: rejected speed table, first row 0x%08x\n",
				    c->first, c->first + c->count - 1, firstRow);
			} else {
				IOLog("QcomCPUFreq: cpu%u-%u: the clock block is off (%08x, %08x, %u speeds)\n", c->first,
				    c->first + c->count - 1, c->regs[ENABLE / 4], c->regs[DOMAIN_STATE / 4], c->table.count);
			}
			c->table.count = 0;
			c->table.hz[0] = 0;
			sOff |= ((1ULL << c->count) - 1) << c->first;
			off++;
			continue;
		}
		c->now = c->allowed = c->table.atMost(hz);
		max = MAX(max, c->table.hz[c->table.count - 1]);
		IOLog("QcomCPUFreq: cpu%u-%u: %u speeds, %u-%u MHz, now %u\n", c->first, c->first + c->count - 1,
		    c->table.count, c->table.hz[0] / 1000000, c->table.hz[c->table.count - 1] / 1000000, hz / 1000000);
	}
	if (off == CLUSTERS) {
		return false;
	}
	gPEClockFrequencyInfo.cpu_frequency_min_hz = sClusters[0].table.hz[0];
	gPEClockFrequencyInfo.cpu_frequency_max_hz = max;
	return true;
}

void
QcomCPUFreq::governorThread(void *arg, wait_result_t wr)
{
	(void)wr;
	QcomCPUFreq *self = (QcomCPUFreq *)arg;
	if (!setUpClusters()) {
		for (IOMemoryMap *&map : sMaps) {
			OSSafeReleaseNULL(map);
		}
		IOLockFree(sLock);
		self->release();
		thread_terminate(current_thread());
		return;
	}
	for (unsigned i = 0; i < sizeof(sOIDs) / sizeof(sOIDs[0]); i++) {
		sysctl_register_oid(sOIDs[i]);
	}
	static uint64_t busy[CPUFREQ_CPUS], idle[CPUFREQ_CPUS];
	unsigned loads[CPUFREQ_CPUS] = {}, calm[CPUFREQ_CPUS] = {};
	unsigned since = COOL_MS;
	bool hot = false, known = false;
	while (!self->isInactive()) {
		int mc = QcomTSENSHottest();
		bool check = since >= COOL_MS || mc == kQcomTSENSUnknown;
		if (check) {
			since = 0;
		}
		IOLockLock(sLock);
		for (unsigned i = 0; i < CLUSTERS; i++) {
			Cluster *c = &sClusters[i];
			if (c->table.count == 0) {
				continue;
			}
			c->load = 0;
			for (unsigned cpu = c->first; cpu < c->first + c->count; cpu++) {
				uint64_t t[3];
				loads[cpu] = 0;
				if (pie_cpu_times(cpu, t) != KERN_SUCCESS) {
					continue;
				}
				uint64_t b = t[PIE_CPU_USER] + t[PIE_CPU_SYSTEM], n = t[PIE_CPU_IDLE];
				if (b >= busy[cpu] && n >= idle[cpu] && b + n > busy[cpu] + idle[cpu]) {
					loads[cpu] = (unsigned)((b - busy[cpu]) * 100 / (b + n - busy[cpu] - idle[cpu]));
					c->load = MAX(c->load, loads[cpu]);
				}
				busy[cpu] = b;
				idle[cpu] = n;
			}
			if (check) {
				c->allowed = !known && mc != kQcomTSENSUnknown && mc < kPolicy.cool ? c->table.count - 1 :
				    kPolicy.ceiling(c->table.count, c->allowed, mc);
			}
		}
		if (check) {
			known = mc != kQcomTSENSUnknown;
		}
		if (sSteer) {
			uint64_t prefer, leave;
			bool top = sClusters[0].now == topOf(&sClusters[0]);
			kPolicy.steer(loads, calm, top, sOff, &prefer, &leave);
			sched_perfcontrol_edge_cpu_rotation_bitmasks_set(0, prefer, leave);
		}
		governAll();
		unsigned wait = sSampleMs;
		IOLockUnlock(sLock);
		if (check && mc != kQcomTSENSUnknown && hot != (mc >= (hot ? kPolicy.cool : kPolicy.hot))) {
			hot = !hot;
			IOLog("QcomCPUFreq: %d mC: %s\n", mc, hot ? "slowing down" : "cool again");
		}
		IOSleep(wait);
		since += wait;
	}
	IOLockLock(sLock);
	for (Cluster &c : sClusters) {
		c.allowed = 0;
	}
	governAll();
	IOLockUnlock(sLock);
	if (sSteer) {
		sched_perfcontrol_edge_cpu_rotation_bitmasks_set(0, 0, 0);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomCPUFreq::start(IOService *provider)
{
	static uint32_t started;
	if (!super::start(provider)) {
		return false;
	}
	for (unsigned i = 0; i < CLUSTERS; i++) {
		IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(i);
		if (memory == NULL || memory->getPhysicalAddress() != sClusters[i].base || memory->getLength() < 0x1000) {
			IOLog("QcomCPUFreq: cluster %u is not where it should be\n", i);
			return false;
		}
	}
	if (!os_atomic_cmpxchg(&started, 0, 1, acq_rel)) {
		return false;
	}

	sLock = IOLockAlloc();
	uint32_t on = 1;
	PE_parse_boot_argn("pie_cpusteer", &on, sizeof(on));
	sSteer = on != 0;
	for (unsigned i = 0; i < CLUSTERS && sLock != NULL; i++) {
		sMaps[i] = provider->mapDeviceMemoryWithIndex(i, kIOMapInhibitCache);
		if (sMaps[i] == NULL) {
			break;
		}
		sClusters[i].regs = (volatile uint32_t *)sMaps[i]->getVirtualAddress();
	}
	if (sMaps[CLUSTERS - 1] == NULL || !RKStartThread(this, &QcomCPUFreq::governorThread, "QcomCPUFreq")) {
		for (IOMemoryMap *&map : sMaps) {
			OSSafeReleaseNULL(map);
		}
		if (sLock != NULL) {
			IOLockFree(sLock);
		}
		IOLog("QcomCPUFreq: cannot start governor\n");
		return false;
	}
	return true;
}
