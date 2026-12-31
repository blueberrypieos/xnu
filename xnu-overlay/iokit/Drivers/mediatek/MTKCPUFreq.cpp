/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <arm/machine_routines.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../../pie/cpu.h"
#include "../PIECPUFreqPolicy.h"
#include "MTKPins.h"
#include "MTKThermal.h"

enum {
	FREQ_ENABLE = 0x84, FREQ_ROW = 0x88, FREQ_STATE = 0x8C, STATE_READY = 3, READY_MS = 300, ENABLE_RETRY_MS = 3000,
	PLL_BASE = 0x1000C000, PLL_SMALL = 0x208, PLL_FAST = 0x218,
	ROWS = 32, ROW_MHZ = 0xFFF, MHZ = 1000000, CPUS = 8,
	SAMPLE_MS = 100, COOL_MS = 200, UP_CHECKS = 5,
};

static const PIECPUFreqPolicy kPolicy = {
	.hot = kMTKHot, .cool = kMTKHot - 3000, .upPercent = 80, .aimPercent = 60,
	.cpus = CPUS, .slow = 0x3F,
	.fullPercent = 85, .roomPercent = 50, .lightPercent = 20, .calmSamples = 5,
};

static const char *const kGovernors[CPUFREQ_GOVERNORS] = { "ondemand", "performance", "powersave" };
static int sGovernor = CPUFREQ_ONDEMAND;
static unsigned sSampleMs = SAMPLE_MS;
static uint32_t sLimit;
static uint64_t sTransitions;

using Table = PIECPUFreqTable<ROWS>;

static bool
parseTable(const volatile uint32_t *rows, Table &table)
{
	table.count = 0;
	uint32_t speed[ROWS];
	unsigned count = 0;
	for (; count < ROWS; count++) {
		uint32_t mhz = rows[count] & ROW_MHZ;
		if (count && mhz == speed[count - 1]) {
			break;
		}
		if (mhz < 100 || mhz > 3000 || (count && mhz > speed[count - 1])) {
			return false;
		}
		speed[count] = mhz;
	}
	for (unsigned i = 0; i < count; i++) {
		unsigned row = count - 1 - i;
		table.hz[i] = speed[row] * MHZ;
		table.row[i] = (uint8_t)row;
	}
	table.count = count;
	return true;
}

static struct Cluster {
	IOPhysicalAddress base;
	unsigned first, count, pll;
	IOMemoryMap *map = nullptr;
	volatile uint32_t *regs = nullptr;
	Table table = {};
	bool running = false, ready = false, refused = false;
	unsigned now = 0, allowed = 0, load = 0;
	uint32_t measured = 0;
	uint64_t retryAt = 0;

	unsigned top(uint32_t limit) const
	{
		return limit != 0 ? MIN(allowed, table.atMost(limit)) : allowed;
	}

	bool controllerReady() const
	{
		return (regs[FREQ_ENABLE / 4] & 1) && (regs[FREQ_STATE / 4] & STATE_READY) == STATE_READY;
	}

	void retryLater()
	{
		if (!retryAt) {
			IOLog("MTKCPUFreq: cpu%u controller not ready\n", first);
		}
		ready = false;
		clock_interval_to_deadline(ENABLE_RETRY_MS, kMillisecondScale, &retryAt);
	}

	void enable()
	{
		if (!running || refused || ready || (retryAt && mach_absolute_time() < retryAt)) {
			return;
		}
		uint32_t before = regs[FREQ_ENABLE / 4];
		if (!before) {
			regs[FREQ_ENABLE / 4] = 1;
		}
		for (unsigned ms = 0; ms < READY_MS && (regs[FREQ_STATE / 4] & STATE_READY) != STATE_READY; ms++) {
			IOSleep(1);
		}
		if (controllerReady()) {
			retryAt = 0;
			ready = true;
			return;
		}
		if (!before) {
			regs[FREQ_ENABLE / 4] = before;
		}
		retryLater();
	}

	void set(unsigned entry)
	{
		if (!ready || entry >= table.count) {
			return;
		}
		uint32_t row = table.row[entry];
		if (!controllerReady()) {
			IOSleep(1);
			if (!controllerReady()) {
				retryLater();
				return;
			}
		}
		if ((regs[row] & ROW_MHZ) * MHZ != table.hz[entry]) {
			IOLog("MTKCPUFreq: cpu%u table changed\n", first);
			ready = false;
			refused = true;
			return;
		}
		if (regs[FREQ_ROW / 4] != row) {
			regs[FREQ_ROW / 4] = row;
			os_atomic_inc(&sTransitions, relaxed);
		}
		os_atomic_store(&now, entry, relaxed);
	}
} sClusters[] = {
	{ .base = 0x108D78, .first = 0, .count = 6, .pll = PLL_SMALL },
	{ .base = 0x108E98, .first = 6, .count = 2, .pll = PLL_FAST },
};

enum { CF_CURRENT, CF_MIN, CF_MAX, CF_LIMIT, CF_TRANSITIONS, CF_LOAD, CF_SAMPLE_MS };

static int
sysctl_number SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	int64_t value = 0, wanted = 0;
	int changed = 0;
	switch (arg2) {
	case CF_MIN: value = gPEClockFrequencyInfo.cpu_frequency_min_hz; break;
	case CF_MAX: value = gPEClockFrequencyInfo.cpu_frequency_max_hz; break;
	case CF_LIMIT: value = os_atomic_load(&sLimit, relaxed); break;
	case CF_TRANSITIONS: value = (int64_t)os_atomic_load(&sTransitions, relaxed); break;
	case CF_SAMPLE_MS: value = os_atomic_load(&sSampleMs, relaxed); break;
	default:
		for (Cluster &c : sClusters) {
			uint32_t one = arg2 == CF_CURRENT ? os_atomic_load(&c.measured, relaxed) : os_atomic_load(&c.load, relaxed);
			value = MAX(value, one);
		}
	}
	if (arg2 == CF_CURRENT && !value) {
		return EIO;
	}
	bool small = arg2 == CF_LOAD || arg2 == CF_SAMPLE_MS;
	int number = 0;
	int err = small ? sysctl_io_number(req, value, sizeof(number), &number, &changed) :
	    sysctl_io_number(req, value, sizeof(wanted), &wanted, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (arg2 == CF_SAMPLE_MS) {
		if (number < 10 || number > 1000) {
			return EINVAL;
		}
		os_atomic_store(&sSampleMs, (unsigned)number, relaxed);
	} else if (arg2 == CF_LIMIT) {
		if (wanted < 0 || wanted > UINT32_MAX) {
			return EINVAL;
		}
		os_atomic_store(&sLimit, (uint32_t)wanted, relaxed);
	} else {
		return EPERM;
	}
	return 0;
}

static int
sysctl_governor SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char name[16];
	int changed = 0;
	strlcpy(name, kGovernors[os_atomic_load(&sGovernor, relaxed)], sizeof(name));
	int err = sysctl_io_string(req, name, sizeof(name), 0, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	for (int g = 0; g < CPUFREQ_GOVERNORS; g++) {
		if (strcmp(name, kGovernors[g]) == 0) {
			os_atomic_store(&sGovernor, g, relaxed);
			return 0;
		}
	}
	return EINVAL;
}

static int
sysctl_clusters SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	char text[512];
	size_t used = 0;
	for (Cluster &c : sClusters) {
		if (!c.table.count) {
			continue;
		}
		used += (size_t)scnprintf(text + used, sizeof(text) - used, "%scpu%u", used ? " " : "", c.first);
		if (!arg2) {
			used += (size_t)scnprintf(text + used, sizeof(text) - used, ":%u/%u/%u,%u%%",
			    os_atomic_load(&c.measured, relaxed) / MHZ, c.table.hz[os_atomic_load(&c.now, relaxed)] / MHZ,
			    c.table.hz[os_atomic_load(&c.allowed, relaxed)] / MHZ, os_atomic_load(&c.load, relaxed));
		} else {
			for (unsigned i = 0; i < c.table.count; i++) {
				used += (size_t)scnprintf(text + used, sizeof(text) - used, "%c%u", i ? ',' : ':', c.table.hz[i] / MHZ);
			}
		}
	}
	return sysctl_io_string(req, text, sizeof(text), 0, NULL);
}

static struct sysctl_oid_list sysctl__mtk_cpufreq_children;
#define FREQ_OID(name, access, which, handler, format, descr) \
	SYSCTL_STRUCT_INIT(_mtk_cpufreq, OID_AUTO, name, access | CTLFLAG_LOCKED, NULL, which, handler, format, descr)
static struct sysctl_oid sOIDs[] = {
	SYSCTL_STRUCT_INIT(_hw, OID_AUTO, cpufreq, CTLTYPE_NODE | CTLFLAG_RW | CTLFLAG_LOCKED,
	    &sysctl__mtk_cpufreq_children, 0, NULL, "N", "CPU clocks"),
	FREQ_OID(current, CTLTYPE_QUAD | CTLFLAG_RD, CF_CURRENT, sysctl_number, "Q", "fastest measured clock in Hz"),
	FREQ_OID(min, CTLTYPE_QUAD | CTLFLAG_RD, CF_MIN, sysctl_number, "Q", "slowest speed in Hz"),
	FREQ_OID(max, CTLTYPE_QUAD | CTLFLAG_RD, CF_MAX, sysctl_number, "Q", "fastest speed in Hz"),
	FREQ_OID(max_limit, CTLTYPE_QUAD | CTLFLAG_RW, CF_LIMIT, sysctl_number, "Q", "speed limit in Hz, zero for none"),
	FREQ_OID(transitions, CTLTYPE_QUAD | CTLFLAG_RD, CF_TRANSITIONS, sysctl_number, "Q", "changes since boot"),
	FREQ_OID(load, CTLTYPE_INT | CTLFLAG_RD, CF_LOAD, sysctl_number, "I", "busiest CPU in percent"),
	FREQ_OID(sample_ms, CTLTYPE_INT | CTLFLAG_RW, CF_SAMPLE_MS, sysctl_number, "I", "load interval in ms, 10-1000"),
	FREQ_OID(governor, CTLTYPE_STRING | CTLFLAG_RW, 0, sysctl_governor, "A", "ondemand, performance or powersave"),
	FREQ_OID(clusters, CTLTYPE_STRING | CTLFLAG_RD, 0, sysctl_clusters, "A",
	    "first CPU:measured/requested/thermal limit in MHz,load"),
	FREQ_OID(speeds, CTLTYPE_STRING | CTLFLAG_RD, 1, sysctl_clusters, "A", "each cluster's speeds in MHz"),
};

static bool
setUp(IOService *provider)
{
	uint32_t slowest = UINT32_MAX, fastest = 0;
	for (unsigned i = 0; i < sizeof(sClusters) / sizeof(sClusters[0]); i++) {
		Cluster &c = sClusters[i];
		IODeviceMemory *mem = provider->getDeviceMemoryWithIndex(i);
		if (mem && mem->getPhysicalAddress() == c.base && mem->getLength() >= 0x120) {
			c.map = provider->mapDeviceMemoryWithIndex(i, kIOMapInhibitCache);
		}
		if (!c.map) {
			IOLog("MTKCPUFreq: cannot map cpu%u registers\n", c.first);
			continue;
		}
		c.regs = (volatile uint32_t *)c.map->getVirtualAddress();
		uint32_t row = c.regs[FREQ_ROW / 4];
		if (!parseTable(c.regs, c.table) || row >= c.table.count) {
			IOLog("MTKCPUFreq: cpu%u invalid table or row %u\n", c.first, row);
			c.table.count = 0;
			continue;
		}
		c.now = c.table.count - 1 - row;
		slowest = MIN(slowest, c.table.hz[0]);
		fastest = MAX(fastest, c.table.hz[c.table.count - 1]);
		IOLog("MTKCPUFreq: cpu%u-%u: %u speeds, %u-%u MHz\n", c.first, c.first + c.count - 1, c.table.count,
		    c.table.hz[0] / MHZ, c.table.hz[c.table.count - 1] / MHZ);
	}
	if (!fastest) {
		return false;
	}
	gPEClockFrequencyInfo.cpu_frequency_min_hz = slowest;
	gPEClockFrequencyInfo.cpu_frequency_max_hz = fastest;
	return true;
}

struct Governor {
	uint64_t busy[CPUS], idle[CPUS];
	unsigned loads[CPUS], calm[CPUS];
	unsigned since, checks;
	bool known, steer;

	void sample(Cluster &c)
	{
		unsigned most = 0;
		for (unsigned cpu = c.first; cpu < c.first + c.count; cpu++) {
			uint64_t t[3];
			loads[cpu] = 0;
			if (pie_cpu_times(cpu, t) != KERN_SUCCESS) {
				continue;
			}
			uint64_t b = t[PIE_CPU_USER] + t[PIE_CPU_SYSTEM], n = t[PIE_CPU_IDLE];
			if (b >= busy[cpu] && n >= idle[cpu] && (b > busy[cpu] || n > idle[cpu])) {
				uint64_t used = b - busy[cpu];
				loads[cpu] = (unsigned)(used * 100 / (used + (n - idle[cpu])));
				most = MAX(most, loads[cpu]);
			}
			c.running = c.running || b != 0 || n != 0;
			busy[cpu] = b;
			idle[cpu] = n;
		}
		os_atomic_store(&c.load, most, relaxed);
	}

	unsigned ceiling(const Cluster &c, int mc) const
	{
		if (mc == kMTKUnknown) {
			return 0;
		}
		if (mc < kPolicy.cool) {
			if (!known) {
				return c.table.count - 1;
			}
			if (checks % UP_CHECKS != 0) {
				return c.allowed;
			}
		}
		const Cluster &fast = sClusters[1];
		if (&c != &fast && mc >= kPolicy.hot && fast.ready && fast.allowed) {
			return c.allowed;
		}
		unsigned allowed = kPolicy.ceiling(c.table.count, c.allowed, mc);
		unsigned extra = mc >= kPolicy.hot ? (unsigned)(mc - kPolicy.hot) / 1000 : 0;
		return allowed - MIN(allowed, extra);
	}

	void update(const volatile uint32_t *plls, bool sampleLoad)
	{
		Cluster &small = sClusters[0], &fast = sClusters[1];
		for (Cluster &c : sClusters) {
			if (sampleLoad && c.table.count) {
				sample(c);
				c.enable();
			}
		}
		int mc = MTKThermalHottest();
		bool check = since >= COOL_MS || mc == kMTKUnknown || !known;
		if (check) {
			since = 0;
			checks++;
		}
		int governor = os_atomic_load(&sGovernor, relaxed);
		uint32_t limit = os_atomic_load(&sLimit, relaxed);
		uint32_t most = 0;
		for (Cluster &c : sClusters) {
			if (!c.table.count) {
				continue;
			}
			if (check) {
				os_atomic_store(&c.allowed, ceiling(c, mc), relaxed);
			}
			if (c.ready) {
				unsigned top = c.top(limit);
				c.set(sampleLoad ? kPolicy.next(c.table, governor, c.now, top, c.load) : MIN(c.now, top));
			}
			if (plls) {
				uint32_t v = plls[c.pll / 4];
				uint32_t mhz = (uint32_t)(((uint64_t)(v & 0x3FFFFF) * 26 >> 14) >> ((v >> 24) & 7));
				os_atomic_store(&c.measured, mhz <= UINT32_MAX / MHZ ? mhz * MHZ : 0, relaxed);
			}
			most = MAX(most, c.table.hz[c.now]);
		}
		MTKThermalCPUsSlow(small.ready && fast.ready);
		known = mc != kMTKUnknown;
		gPEClockFrequencyInfo.cpu_frequency_hz = most;
		gPEClockFrequencyInfo.cpu_clock_rate_hz = most;
		if (steer && sampleLoad) {
			uint64_t prefer, leave;
			bool worth = fast.ready && governor != CPUFREQ_POWERSAVE && fast.table.hz[fast.top(limit)] > 1300U * MHZ;
			kPolicy.steer(loads, calm, small.ready && small.now >= small.top(limit), worth ? 0 : 0xC0, &prefer, &leave);
			sched_perfcontrol_edge_cpu_rotation_bitmasks_set(0, prefer, leave);
		}
	}
};

class MTKCPUFreq : public IOService
{
	OSDeclareDefaultStructors(MTKCPUFreq);

	static void thread(void *, wait_result_t);

public:
	virtual bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(MTKCPUFreq, IOService);

void
MTKCPUFreq::thread(void *arg, wait_result_t)
{
	MTKCPUFreq *self = (MTKCPUFreq *)arg;
	IODeviceMemory *range = IODeviceMemory::withRange(PLL_BASE, 0x1000);
	IOMemoryMap *plls = range ? range->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(range);
	IOService *provider = self->getProvider();
	const volatile uint32_t *values = plls ? (const volatile uint32_t *)plls->getVirtualAddress() : NULL;
	if (!values) {
		IOLog("MTKCPUFreq: cannot measure clocks\n");
	}
	if (!provider) {
		IOLog("MTKCPUFreq: no controller\n");
	} else if (setUp(provider)) {
		Governor g = {};
		uint32_t on = 1;
		(void)PE_parse_boot_argn("pie_cpusteer", &on, sizeof(on));
		g.steer = on != 0;
		unsigned left = 0;
		bool registered = false;
		while (!self->isInactive()) {
			g.update(values, !left);
			if (!registered) {
				for (sysctl_oid &oid : sOIDs) {
					sysctl_register_oid(&oid);
				}
				registered = true;
			}
			if (!left) {
				left = os_atomic_load(&sSampleMs, relaxed);
			}
			unsigned wait = MIN(left, (unsigned)SAMPLE_MS);
			IOSleep(wait);
			g.since += wait;
			left -= wait;
		}
		for (Cluster &c : sClusters) {
			c.set(0);
		}
		MTKThermalCPUsSlow(false);
		if (g.steer) {
			sched_perfcontrol_edge_cpu_rotation_bitmasks_set(0, 0, 0);
		}
	}
	for (Cluster &c : sClusters) {
		OSSafeReleaseNULL(c.map);
	}
	OSSafeReleaseNULL(plls);
	self->release();
	thread_terminate(current_thread());
}

bool
MTKCPUFreq::start(IOService *provider)
{
	static uint32_t started;
	if (!IOService::start(provider) || !os_atomic_cmpxchg(&started, 0, 1, acq_rel)) {
		return false;
	}
	if (!MTKWorker(this, &MTKCPUFreq::thread)) {
		os_atomic_store(&started, 0, release);
		return false;
	}
	return true;
}
