/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/reboot.h>
#include <sys/signal.h>
#include <sys/sysctl.h>

#include "../../pie/sensor_watch.h"
#include "QcomGuard.h"
#include "QcomRegisters.h"
#include "QcomTSENS.h"

enum {
	SENSOR_STATUS   = 0xA0,
	STATUS_VALID    = 1U << 21,
	STATUS_MASK     = 0xFFF,
	STATUS_SIGN     = 0x800,
	TSENS_CONTROL   = 0x04,
	CONTROL_ENABLE  = 1U << 0,
	CONTROL_SENSORS = 3,

	SENSORS         = 25,
	POLL_MS         = 500,
	HOT_INTERVAL_MS = 2000,
	HOT_POLLS       = 3,
	HALT_DEFAULT    = 100000,
	ALL_SENSORS     = (1U << SENSORS) - 1,
	UNKNOWN         = kQcomTSENSUnknown,
};

static const char *const kNames[SENSORS] = {
	"aoss0", "cpu0", "cpu1", "cpu2", "cpu3", "cluster0", "cluster1", "cpu4-top", "cpu5-top", "cpu6-top", "cpu7-top",
	"cpu4-bottom", "cpu5-bottom", "cpu6-bottom", "cpu7-bottom", "gpu-top",
	"aoss1", "wlan", "video", "mem", "q6-hvx", "camera", "compute", "npu", "gpu-bottom",
};

static struct Block {
	IOPhysicalAddress base, control;
	unsigned first, count;
	IOMemoryMap *status, *settings;
} sBlocks[] = {
	{ 0x0C263000, 0x0C222000, 0, 16, NULL, NULL },
	{ 0x0C265000, 0x0C223000, 16, 9, NULL, NULL },
};

static int sHalt = HALT_DEFAULT;
static int sValues[SENSORS];
static int sTemperature = UNKNOWN;
static uint64_t sExpires;
static uint32_t sHalting[2];

void
QcomHalt(bool emergency, const char *reason)
{
	if ((!emergency && (get_system_inshutdown() || get_system_inuserspacereboot())) ||
	    !os_atomic_cmpxchg(&sHalting[emergency], 0, 1, acq_rel)) {
		return;
	}
	IOLog("SM8250: %s, %shalting\n", reason, emergency ? "emergency " : "");
	if (emergency) {
		int error = reboot_kernel(RB_HALT | RB_QUICK, NULL);
		IOLog("SM8250: emergency halt returned %d\n", error);
	} else {
		proc_signal(1, SIGUSR2);
	}
}

static uint64_t
milliseconds(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / kMillisecondScale;
}

int
QcomTSENSHottest(void)
{
	uint64_t expires = os_atomic_load(&sExpires, acquire);
	return milliseconds() < expires ? os_atomic_load(&sTemperature, relaxed) : UNKNOWN;
}

static int
readSensor(const Block &block, unsigned index)
{
	if (block.status == NULL) {
		return UNKNOWN;
	}
	volatile uint32_t *settings = (volatile uint32_t *)block.settings->getVirtualAddress();
	uint32_t mask = CONTROL_ENABLE | (1U << (CONTROL_SENSORS + index));
	if ((settings[TSENS_CONTROL / 4] & mask) != mask) {
		return UNKNOWN;
	}
	volatile uint32_t *status = (volatile uint32_t *)block.status->getVirtualAddress();
	for (unsigned tries = 0; tries < 3; tries++) {
		uint32_t value = status[SENSOR_STATUS / 4 + index];
		if (value & STATUS_VALID) {
			int mc = ((int)((value & STATUS_MASK) ^ STATUS_SIGN) - STATUS_SIGN) * 100;
			return mc >= -40000 ? mc : UNKNOWN;
		}
	}
	return UNKNOWN;
}

static int
sysctl_temperature SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = QcomTSENSHottest();
	return value == UNKNOWN ? EIO : sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

static int
sysctl_sensors SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (milliseconds() >= os_atomic_load(&sExpires, acquire)) {
		return EIO;
	}
	char text[640];
	size_t used = 0;
	text[0] = '\0';
	for (unsigned i = 0; i < SENSORS; i++) {
		int value = os_atomic_load(&sValues[i], relaxed);
		if (value != UNKNOWN) {
			used += (size_t)scnprintf(text + used, sizeof(text) - used, "%s%s:%d", used != 0 ? " " : "",
			    kNames[i], value);
		}
	}
	return sysctl_io_string(req, text, sizeof(text), 0, NULL);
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
	if (value < 40000 || value > 105000) {
		return EINVAL;
	}
	os_atomic_store(&sHalt, value, relaxed);
	return 0;
}

SYSCTL_NODE(_hw, OID_AUTO, thermal, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "temperatures");
SYSCTL_OID(_hw_thermal, OID_AUTO, temperature, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_temperature, "I", "the SoC's hottest sensor, millidegrees Celsius");
SYSCTL_OID(_hw_thermal, OID_AUTO, sensors, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sensors, "A", "each sensor of the SoC, name:millidegrees Celsius");
SYSCTL_OID(_hw_thermal, OID_AUTO, halt, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_halt, "I", "emergency halt after three hot polls, 40000-105000 mC");

class QcomTSENS : public IOService
{
	OSDeclareDefaultStructors(QcomTSENS);

	static void guardThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomTSENS, IOService);

static void
mapSensors(void)
{
	for (unsigned attempt = 0; attempt < 2; attempt++) {
		OSArray *nodes = RPiDTFindCompatible("qcom,sm8250-tsens");
		for (unsigned i = 0; nodes != NULL && i < nodes->getCount(); i++) {
			IORegistryEntry *node = OSDynamicCast(IORegistryEntry, nodes->getObject(i));
			if (node == NULL || !QcomNodeEnabled(node)) {
				continue;
			}
			IOMemoryMap *tm = RKMapNodeRange(node, 0);
			IOMemoryMap *control = RKMapNodeRange(node, 1);
			for (Block &b : sBlocks) {
				if (b.status == NULL && tm != NULL && control != NULL &&
				    tm->getPhysicalAddress() == b.base && tm->getLength() >= SENSOR_STATUS + 4 * b.count &&
				    control->getPhysicalAddress() == b.control && control->getLength() >= TSENS_CONTROL + 4) {
					b.status = tm;
					b.settings = control;
					tm = control = NULL;
					break;
				}
			}
			OSSafeReleaseNULL(tm);
			OSSafeReleaseNULL(control);
		}
		OSSafeReleaseNULL(nodes);
		if (sBlocks[0].status != NULL && sBlocks[1].status != NULL) {
			return;
		}
	}
}

struct Temperatures {
	PIESensorWatch watch;
	int last[SENSORS], highest;
	uint32_t lost;
	bool reportedMissing;
	uint64_t checkAt;
	unsigned hot;

	void start(uint64_t now)
	{
		watch.startAfterFirstReading(ALL_SENSORS, now);
		highest = UNKNOWN;
		for (unsigned i = 0; i < SENSORS; i++) {
			last[i] = UNKNOWN;
			os_atomic_store(&sValues[i], UNKNOWN, relaxed);
		}
	}

	void sample(uint64_t now)
	{
		for (const Block &b : sBlocks) {
			for (unsigned j = 0; j < b.count; j++) {
				unsigned i = b.first + j;
				int mc = readSensor(b, j);
				if (mc != UNKNOWN) {
					watch.reading(i, now);
					last[i] = mc;
				}
				highest = MAX(highest, mc);
			}
		}
		PIESensorAction action = watch.poll(now);
		if (action.missing && !reportedMissing) {
			reportedMissing = true;
			IOLog("QcomTSENS: waiting for sensors %08x, lowest speed and full fan\n", action.missing);
		}
		if (action.lost != lost) {
			lost = action.lost;
			IOLog("QcomTSENS: lost mask %08x\n", lost);
		}
		int most = UNKNOWN;
		for (unsigned i = 0; i < SENSORS; i++) {
			int mc = (lost & (1U << i)) ? UNKNOWN : last[i];
			os_atomic_store(&sValues[i], mc, relaxed);
			most = MAX(most, mc);
		}
		bool blind = action.lowestSpeed || action.fullFan;
		os_atomic_store(&sTemperature, blind ? UNKNOWN : most, relaxed);
		os_atomic_store(&sExpires, now + kPIESensorLostMs, release);
		if (now >= checkAt) {
			checkAt = now + HOT_INTERVAL_MS;
			highest = MAX(highest, most);
			hot = highest < os_atomic_load(&sHalt, relaxed) ? 0 : hot < HOT_POLLS ? hot + 1 : HOT_POLLS;
			highest = UNKNOWN;
			if (hot == HOT_POLLS) {
				QcomHalt(true, "temperature limit reached");
			}
		}
		if (action.halt) {
			QcomHalt(false, "temperature sensor lost");
		}
	}
};

void
QcomTSENS::guardThread(void *arg, wait_result_t wr)
{
	(void)wr;
	QcomTSENS *self = (QcomTSENS *)arg;
	Temperatures readings = {};
	readings.start(milliseconds());
	mapSensors();
	while (!self->isInactive()) {
		readings.sample(milliseconds());
		IOSleep(POLL_MS);
	}
	os_atomic_store(&sExpires, 0, release);
	for (Block &b : sBlocks) {
		OSSafeReleaseNULL(b.status);
		OSSafeReleaseNULL(b.settings);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomTSENS::start(IOService *provider)
{
	if (!super::start(provider) || !RKStartThread(this, &QcomTSENS::guardThread, "QcomTSENS")) {
		IOLog("QcomTSENS: no sensor thread\n");
		return false;
	}
	return true;
}
