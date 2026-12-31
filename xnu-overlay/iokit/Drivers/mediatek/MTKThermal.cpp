/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/processor.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../../pie/sensor_watch.h"
#include "../PIEHalt.h"
#include "MTKPins.h"
#include "MTKThermal.h"

enum {
	LVTS_CONTROL = 0x00, LVTS_READING = 0x90, LVTS_NEW = 1U << 16, LVTS_CLOCK = 0xE4,
	THERMAL_FUSE = 0x1A4, THERMAL_GATES = 0x90, THERMAL_GATES_CLEAR = 0x84, THERMAL_GATE = 1U << 10,
	SENSORS = 18, ALL_SENSORS = (1U << SENSORS) - 1, GPU_FIRST = 16,
	POLL_MS = 250, RETRY_MS = 2000, STILL_MS = 30000,
	HOT_INTERVAL_MS = 1000, HOT_POLLS = 3, HALT_DEFAULT = 105000,
};

enum Block { Chip, CPU, Fuses, Clocks, Blocks };

static const IOPhysicalAddress kBases[Blocks] = { 0x10315000, 0x10316000, 0x11F10000, 0x10001000 };

static const struct Controller {
	Block block;
	unsigned offset, first, count;
} kControllers[] = {
	{ CPU,  0x000,  0, 4 },
	{ CPU,  0x100,  4, 4 },
	{ CPU,  0x200,  8, 4 },
	{ Chip, 0x000, 12, 4 },
	{ Chip, 0x100, GPU_FIRST, 2 },
};

static const char *const kNames[SENSORS] = {
	"big0", "big1", "big2", "big3", "big4", "big5", "big6", "big7",
	"little0", "little1", "little2", "little3", "soc0", "soc1", "soc2", "soc3", "gpu0", "gpu1",
};

static int sHalt = HALT_DEFAULT;
static int sValues[SENSORS], sHottest = kMTKUnknown, sGPU = kMTKUnknown;
static uint64_t sExpires;
static bool sCPUsSlow;

static uint64_t
milliseconds(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / kMillisecondScale;
}

static bool
fresh(void)
{
	uint64_t until = os_atomic_load(&sExpires, acquire);
	return milliseconds() < until;
}

int
MTKThermalHottest(void)
{
	return fresh() ? os_atomic_load(&sHottest, relaxed) : kMTKUnknown;
}

int
MTKThermalGPU(void)
{
	return fresh() ? os_atomic_load(&sGPU, relaxed) : kMTKUnknown;
}

int
MTKThermalRestAt(void)
{
	return kMTKHot + (os_atomic_load(&sCPUsSlow, relaxed) ? 5000 : 0);
}

void
MTKThermalCPUsSlow(bool can)
{
	os_atomic_store(&sCPUsSlow, can, relaxed);
}

static int
sysctl_temperature SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = MTKThermalHottest();
	return value == kMTKUnknown ? EIO : sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

static int
sysctl_sensors SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (!fresh()) {
		return EIO;
	}
	char text[384];
	size_t used = 0;
	for (unsigned i = 0; i < SENSORS; i++) {
		int value = os_atomic_load(&sValues[i], relaxed);
		if (value != kMTKUnknown) {
			used += (size_t)scnprintf(text + used, sizeof(text) - used, "%s%s:%d",
			    used != 0 ? " " : "", kNames[i], value);
		}
	}
	return used == 0 ? EIO : sysctl_io_string(req, text, sizeof(text), 0, NULL);
}

static int
sysctl_halt SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = os_atomic_load(&sHalt, relaxed), changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (value < 40000 || value > HALT_DEFAULT) {
		return EINVAL;
	}
	os_atomic_store(&sHalt, value, relaxed);
	return 0;
}

SYSCTL_NODE(_hw, OID_AUTO, thermal, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "temperatures");
SYSCTL_OID(_hw_thermal, OID_AUTO, temperature, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_temperature, "I", "the hottest sensor in millidegrees Celsius");
SYSCTL_OID(_hw_thermal, OID_AUTO, sensors, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sensors, "A", "each sensor by name in millidegrees Celsius");
SYSCTL_OID(_hw_thermal, OID_AUTO, halt, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_halt, "I", "emergency halt after three hot polls, 40000-105000 mC");

static int
temperature(uint32_t raw, uint32_t fuse)
{
	int calibration = (int)(fuse & 0xFF);
	int mc = 250460 + (calibration ? calibration : 50) * 500 - (int)((250460LL * raw) >> 14);
	return raw && mc >= -40000 && mc <= 200000 ? mc : kMTKUnknown;
}

struct Temperatures {
	IOMemoryMap *maps[Blocks];
	PIESensorWatch watch;
	uint32_t raw[SENSORS], missing, lost, still;
	uint64_t moved[sizeof(kControllers) / sizeof(kControllers[0])], retryAt, checkAt;
	int last[SENSORS];
	unsigned hot;
	bool resting;

	void start(uint64_t now)
	{
		watch.startAfterFirstReading(ALL_SENSORS, now);
		for (int &value : last) {
			value = kMTKUnknown;
		}
	}

	void map(IOService *provider, uint64_t now)
	{
		if (now < retryAt || provider == NULL) {
			return;
		}
		for (unsigned i = 0; i < Blocks; i++) {
			if (maps[i] != NULL) {
				continue;
			}
			if (i == Chip || i == CPU) {
				IODeviceMemory *mem = provider->getDeviceMemoryWithIndex(i);
				if (mem != NULL && mem->getPhysicalAddress() == kBases[i] && mem->getLength() >= 0x1000) {
					maps[i] = provider->mapDeviceMemoryWithIndex(i, kIOMapInhibitCache);
				}
			} else {
				IODeviceMemory *mem = IODeviceMemory::withRange(kBases[i], 0x1000);
				maps[i] = mem != NULL ? mem->map(kIOMapInhibitCache) : NULL;
				OSSafeReleaseNULL(mem);
			}
			if (!maps[i] && !retryAt) {
				IOLog("MTKThermal: cannot map block %u, retrying\n", i);
			}
		}
		if (maps[Clocks] && (read(Clocks, THERMAL_GATES) & THERMAL_GATE)) {
			*(volatile uint32_t *)(maps[Clocks]->getVirtualAddress() + THERMAL_GATES_CLEAR) = THERMAL_GATE;
			(void)read(Clocks, THERMAL_GATES);
			IODelay(10);
		}
		retryAt = now + RETRY_MS;
	}

	uint32_t read(Block block, unsigned offset) const
	{
		return *(const volatile uint32_t *)(maps[block]->getVirtualAddress() + offset);
	}

	void sample(uint64_t now)
	{
		bool gated = maps[Clocks] && (read(Clocks, THERMAL_GATES) & THERMAL_GATE);
		bool ready = maps[Clocks] && maps[Fuses] && !gated;
		uint32_t fuse = ready ? read(Fuses, THERMAL_FUSE) : 0;
		uint32_t stopped = 0;
		int highest = kMTKUnknown;
		for (unsigned i = 0; i < sizeof(kControllers) / sizeof(kControllers[0]); i++) {
			const Controller &c = kControllers[i];
			uint32_t mask = ((1U << c.count) - 1) << c.first;
			int hottest = kMTKUnknown;
			bool on = ready && maps[c.block] && (read(c.block, c.offset + LVTS_CLOCK) & 1);
			uint32_t enabled = on ? read(c.block, c.offset + LVTS_CONTROL) : 0;
			for (unsigned j = 0; j < c.count; j++) {
				unsigned n = c.first + j;
				uint32_t word = (enabled & (1U << j)) ? read(c.block, c.offset + LVTS_READING + 4 * j) : 0;
				uint32_t value = word & 0xFFFF;
				int mc = temperature(value, fuse);
				if (mc == kMTKUnknown) {
					if (!(still & mask)) {
						moved[i] = now;
					}
					continue;
				}
				if ((word & LVTS_NEW) || value != raw[n]) {
					moved[i] = now;
				}
				raw[n] = value;
				watch.reading(n, now);
				last[n] = mc;
				hottest = MAX(hottest, mc);
			}
			if (now - moved[i] >= STILL_MS) {
				stopped |= mask;
			} else {
				highest = MAX(highest, hottest);
			}
		}
		PIESensorAction action = watch.poll(now);
		if (action.missing != missing) {
			missing = action.missing;
			IOLog("MTKThermal: missing sensors %05x%s%s\n", missing,
			    gated ? ", clock off" : "", missing ? ", lowest speed" : "");
		}
		if (lost != action.lost) {
			lost = action.lost;
			IOLog("MTKThermal: lost sensors %05x\n", lost);
		}
		if (still != stopped) {
			still = stopped;
			IOLog("MTKThermal: stationary sensors %05x%s\n", still, still ? ", lowest speed" : "");
		}
		int most = kMTKUnknown, gpu = kMTKUnknown;
		for (unsigned i = 0; i < SENSORS; i++) {
			int mc = ((lost | still) & (1U << i)) ? kMTKUnknown : last[i];
			os_atomic_store(&sValues[i], mc, relaxed);
			most = MAX(most, mc);
			if (i >= GPU_FIRST) {
				gpu = MAX(gpu, mc);
			}
		}
		bool blind = action.lowestSpeed || still;
		os_atomic_store(&sHottest, blind ? kMTKUnknown : most, relaxed);
		os_atomic_store(&sGPU, blind ? kMTKUnknown : gpu, relaxed);
		os_atomic_store(&sExpires, now + kPIESensorLostMs, release);

		int restAt = MTKThermalRestAt();
		bool rest = blind || most >= restAt - (resting ? 10000 : 0);
		if (rest != resting) {
			resting = rest;
			sched_perfcontrol_update_recommended_cores(rest ? 0x3F : 0xFF);
		}
		if (now >= checkAt) {
			checkAt = now + HOT_INTERVAL_MS;
			hot = highest < os_atomic_load(&sHalt, relaxed) ? 0 : hot + (hot < HOT_POLLS);
			if (hot == HOT_POLLS) {
				PIEHalt(true, "temperature limit reached");
			}
		}
		if (action.halt) {
			PIEHalt(false, "temperature sensor lost");
		}
	}
};

class MTKThermal : public IOService
{
	OSDeclareDefaultStructors(MTKThermal);

	static void thread(void *, wait_result_t);

public:
	virtual bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(MTKThermal, IOService);

void
MTKThermal::thread(void *arg, wait_result_t)
{
	MTKThermal *self = (MTKThermal *)arg;
	Temperatures readings = {};
	readings.start(milliseconds());
	while (!self->isInactive()) {
		readings.map(self->getProvider(), milliseconds());
		readings.sample(milliseconds());
		IOSleep(readings.missing == ALL_SENSORS ? RETRY_MS : POLL_MS);
	}
	os_atomic_store(&sExpires, 0, release);
	for (IOMemoryMap *&map : readings.maps) {
		OSSafeReleaseNULL(map);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
MTKThermal::start(IOService *provider)
{
	static uint32_t started;
	if (!IOService::start(provider) || !os_atomic_cmpxchg(&started, 0, 1, acq_rel)) {
		return false;
	}
	if (!MTKWorker(this, &MTKThermal::thread)) {
		os_atomic_store(&started, 0, release);
		return false;
	}
	return true;
}
