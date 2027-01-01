/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../PIEHalt.h"
#include "../rockchip/RKSoC.h"
#include "../rpi/RPiPlatform.h"
#include "QcomGuard.h"
#include "QcomSPMI.h"

enum {
	PM8150B            = 2,

	CHARGER_STATUS     = 0x1006,
	CHARGER_STATE_MASK = 7,
	POWER_PATH         = 0x110B,
	PATH_VALID_INPUT   = 1U << 0,
	PATH_USB           = 1U << 4,
	USB_STATUS         = 0x1310,
	USB_PRESENT        = 1U << 4,

	GAUGE_CHARGE       = 0x4009,
	GAUGE_BATTERY      = 0x4107,
	BATTERY_MISSING    = 7U << 0,
	GAUGE_VOLTAGE      = 0x41A0,
	GAUGE_CURRENT      = 0x41A2,
	GAUGE_COPIES       = 6,

	VOLTAGE_NANOVOLT   = 122070,
	CURRENT_NANOAMPERE = 488281,

	READ_TRIES         = 5,
	POLL_MS            = 5000,

	HALT_PERCENT       = 5,
	HALT_PERCENT_MAX   = 50,
	LOW_POLLS          = 6,
	GUARD_FROM_MS      = 120000,
};

enum {
	STATE_INHIBITED, STATE_TRICKLE, STATE_PRECHARGE, STATE_FULL_ON, STATE_TAPER, STATE_DONE, STATE_PAUSED, STATE_OFF,
};

enum {
	BAT_PERCENT, BAT_CHARGING, BAT_EXTERNAL, BAT_INSTALLED, BAT_FULL, BAT_STATE, BAT_VOLTAGE, BAT_CURRENT,
	BAT_REMAINING, BAT_DESIGN, BAT_VALUES,
};

static IOLock *sBatteryLock;
static int sBattery[BAT_VALUES];
static int sHaltPercent = HALT_PERCENT;

static int
sysctl_battery SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	if (sBatteryLock == NULL || arg2 < 0 || arg2 >= BAT_VALUES) {
		return ENOENT;
	}
	IOLockLock(sBatteryLock);
	int value = sBattery[arg2];
	IOLockUnlock(sBatteryLock);
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

static int
sysctl_halt_percent SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = os_atomic_load(&sHaltPercent, relaxed), changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (value < 0 || value > HALT_PERCENT_MAX) {
		return EINVAL;
	}
	os_atomic_store(&sHaltPercent, value, relaxed);
	return 0;
}

namespace {

SYSCTL_NODE_MANUAL(_hw, OID_AUTO, battery, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "the battery, from the PM8150B");
#define BAT_OID(name, which, descr) \
	SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, name, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, which, \
	    sysctl_battery, "I", descr)
BAT_OID(percent, BAT_PERCENT, "charge, from the fuel gauge, 0-100; -1: unknown");
BAT_OID(charging, BAT_CHARGING, "1: charging; -1: unknown");
BAT_OID(external, BAT_EXTERNAL, "1: the charger has USB power; -1: unknown");
BAT_OID(installed, BAT_INSTALLED, "1: the gauge sees a battery; -1: unknown");
BAT_OID(full, BAT_FULL, "1: charging has ended, the battery is full; -1: unknown");
BAT_OID(charger_state, BAT_STATE, "0 inhibited, 1 trickle, 2 precharge, 3 full on, 4 taper, 5 done, 6 paused, 7 off; -1: unknown");
BAT_OID(voltage_mv, BAT_VOLTAGE, "battery voltage, mV; -1: unknown");
BAT_OID(current_ma, BAT_CURRENT, "battery current, mA, positive into the battery");
BAT_OID(time_remaining, BAT_REMAINING, "minutes to empty, or to full while charging, from the charge and the current; -1: unknown");
BAT_OID(design_mah, BAT_DESIGN, "the battery's design capacity, mAh, from the device tree; -1: unknown");
SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, halt_percent, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_halt_percent, "I", "low charge limit after two minutes and six low readings, 0-50 percent, 0 disables");

struct sysctl_oid *const sOIDs[] = {
	&sysctl__hw_battery, &sysctl__hw_battery_percent, &sysctl__hw_battery_charging, &sysctl__hw_battery_external,
	&sysctl__hw_battery_installed, &sysctl__hw_battery_full, &sysctl__hw_battery_charger_state,
	&sysctl__hw_battery_voltage_mv, &sysctl__hw_battery_current_ma, &sysctl__hw_battery_time_remaining,
	&sysctl__hw_battery_design_mah,
	&sysctl__hw_battery_halt_percent,
};

}

class QcomBattery : public IOPMPowerSource
{
	OSDeclareDefaultStructors(QcomBattery);

	int design;
	uint64_t guardFrom;
	unsigned low;
	bool haltDeferred;

	bool readPair(uint16_t address, uint16_t copy, uint16_t *value);
	bool poll(void);
	void guard(void);
	static void pollThread(void *arg, wait_result_t wr);

public:
	virtual bool init(OSDictionary *dictionary) override;
	virtual bool start(IOService *provider) override;
};

#define super IOPMPowerSource
OSDefineMetaClassAndStructors(QcomBattery, IOPMPowerSource);

bool
QcomBattery::init(OSDictionary *dictionary)
{
	OSDictionary *copy = dictionary != NULL ? OSDictionary::withDictionary(dictionary) : NULL;
	if (dictionary != NULL && copy == NULL) {
		return false;
	}
	bool ok = super::init();
	if (ok && copy != NULL) {
		setPropertyTable(copy);
	}
	OSSafeReleaseNULL(copy);
	return ok;
}

bool
QcomBattery::readPair(uint16_t address, uint16_t copy, uint16_t *value)
{
	for (unsigned i = 0; i < READ_TRIES; i++) {
		uint8_t a[2], b[2];
		if (QcomSPMIRead(PM8150B, address, a, 2, true) != kIOReturnSuccess ||
		    QcomSPMIRead(PM8150B, copy, b, 2, true) != kIOReturnSuccess) {
			return false;
		}
		if (a[0] == b[0] && a[1] == b[1]) {
			*value = (uint16_t)(a[1] << 8 | a[0]);
			return true;
		}
	}
	return false;
}

bool
QcomBattery::poll(void)
{
	int v[BAT_VALUES];
	for (unsigned i = 0; i < BAT_VALUES; i++) {
		v[i] = -1;
	}
	v[BAT_DESIGN] = design;
	v[BAT_CURRENT] = 0;

	uint8_t missing, charger, path, usb, charge[2];
	if (QcomSPMIRead(PM8150B, GAUGE_BATTERY, &missing, 1, true) == kIOReturnSuccess) {
		v[BAT_INSTALLED] = (missing & BATTERY_MISSING) == 0;
	}
	for (unsigned i = 0; i < READ_TRIES; i++) {
		if (QcomSPMIRead(PM8150B, GAUGE_CHARGE, charge, 2, true) == kIOReturnSuccess && charge[0] == charge[1]) {
			v[BAT_PERCENT] = (charge[0] * 100 + 127) / 255;
			break;
		}
	}
	uint16_t code;
	bool current = false;
	if (readPair(GAUGE_VOLTAGE, GAUGE_VOLTAGE + GAUGE_COPIES, &code)) {
		v[BAT_VOLTAGE] = (int)((uint64_t)code * VOLTAGE_NANOVOLT / 1000000);
	}
	if (readPair(GAUGE_CURRENT, GAUGE_CURRENT + GAUGE_COPIES, &code)) {
		v[BAT_CURRENT] = (int)(-(int64_t)(int16_t)code * CURRENT_NANOAMPERE / 1000000);
		current = true;
	}
	if (QcomSPMIRead(PM8150B, USB_STATUS, &usb, 1, true) == kIOReturnSuccess) {
		v[BAT_EXTERNAL] = (usb & USB_PRESENT) != 0;
		if (v[BAT_EXTERNAL] == 1) {
			haltDeferred = false;
		}
	}
	if (v[BAT_EXTERNAL] >= 0 && QcomSPMIRead(PM8150B, POWER_PATH, &path, 1, true) == kIOReturnSuccess &&
	    QcomSPMIRead(PM8150B, CHARGER_STATUS, &charger, 1, true) == kIOReturnSuccess) {
		int state = charger & CHARGER_STATE_MASK;
		bool powered = v[BAT_EXTERNAL] == 1 && (path & PATH_VALID_INPUT) && (path & PATH_USB);
		v[BAT_STATE] = state;
		v[BAT_CHARGING] = powered && state >= STATE_TRICKLE && state <= STATE_TAPER;
		v[BAT_FULL] = powered && (state == STATE_DONE || state == STATE_INHIBITED);
	}
	if (design > 0 && v[BAT_PERCENT] >= 0 && current) {
		int left = v[BAT_CURRENT] < 0 ? v[BAT_PERCENT] : 100 - v[BAT_PERCENT];
		int flow = v[BAT_CURRENT] < 0 ? -v[BAT_CURRENT] : v[BAT_CURRENT];
		if (flow >= 20) {
			v[BAT_REMAINING] = (int)((int64_t)design * left * 60 / (100 * flow));
		}
	}

	static bool failed;
	bool unknown = v[BAT_PERCENT] < 0 || !current || v[BAT_VOLTAGE] < 0 || v[BAT_STATE] < 0 || v[BAT_INSTALLED] < 0;
	if (unknown && !failed) {
		IOLog("QcomBattery: incomplete reading\n");
	}
	failed = unknown;
	IOLockLock(sBatteryLock);
	bcopy(v, sBattery, sizeof(v));
	IOLockUnlock(sBatteryLock);

	if (v[BAT_EXTERNAL] >= 0) {
		setExternalConnected(v[BAT_EXTERNAL] == 1);
		setExternalChargeCapable(v[BAT_EXTERNAL] == 1);
	}
	if (v[BAT_INSTALLED] >= 0) {
		setBatteryInstalled(v[BAT_INSTALLED] == 1);
	}
	if (v[BAT_CHARGING] >= 0) {
		setIsCharging(v[BAT_CHARGING] == 1);
	}
	if (design > 0 && v[BAT_PERCENT] >= 0) {
		setMaxCapacity((unsigned)design);
		setCurrentCapacity(((unsigned)design * (unsigned)v[BAT_PERCENT] + 50) / 100);
	}
	if (v[BAT_VOLTAGE] > 0) {
		setVoltage((unsigned)v[BAT_VOLTAGE]);
	}
	if (current) {
		setAmperage(v[BAT_CURRENT]);
	}
	setTimeRemaining(v[BAT_REMAINING]);
	const OSSymbol *full = OSSymbol::withCString(kIOPMFullyChargedKey);
	if (full != NULL && v[BAT_FULL] >= 0) {
		setPSProperty(full, v[BAT_FULL] == 1 ? kOSBooleanTrue : kOSBooleanFalse);
	}
	OSSafeReleaseNULL(full);
	updateStatus();
	if ((v[BAT_EXTERNAL] != 0 && v[BAT_CURRENT] > 0) || (!current && v[BAT_CHARGING] == 1)) {
		low = 0;
		return false;
	}
	if (v[BAT_INSTALLED] != 1) {
		return v[BAT_INSTALLED] == 0;
	}
	return v[BAT_EXTERNAL] == 0 || current;
}

void
QcomBattery::guard(void)
{
	IOLockLock(sBatteryLock);
	bool installed = sBattery[BAT_INSTALLED] == 1;
	QcomBatteryReading now = { sBattery[BAT_PERCENT], sBattery[BAT_VOLTAGE], sBattery[BAT_CURRENT],
		sBattery[BAT_EXTERNAL] };
	IOLockUnlock(sBatteryLock);
	int limit = os_atomic_load(&sHaltPercent, relaxed);
	bool weak = installed && QcomBatteryLow(now, limit);
	if (!weak && installed && now.external < 0) {
		now.external = 0;
		if (QcomBatteryLow(now, limit)) {
			return;
		}
	}
	if (!weak && installed && limit > 0 && (now.percent < 0 || now.millivolt < 0) &&
	    (now.external == 0 || now.milliampere <= -kQcomBatteryDrain)) {
		return;
	}
	low = !weak ? 0 : low < LOW_POLLS ? low + 1 : LOW_POLLS;
	if (low == LOW_POLLS && mach_absolute_time() >= guardFrom) {
		uint8_t usb;
		if (QcomSPMIRead(PM8150B, USB_STATUS, &usb, 1, true) == kIOReturnSuccess &&
		    (usb & USB_PRESENT) && now.external == 0 && !haltDeferred) {
			haltDeferred = true;
			low = 0;
			return;
		}
		PIEHalt(false, "low battery");
	}
}

void
QcomBattery::pollThread(void *arg, wait_result_t wr)
{
	(void)wr;
	QcomBattery *self = (QcomBattery *)arg;
	self->poll();
	for (unsigned i = 0; i < sizeof(sOIDs) / sizeof(sOIDs[0]); i++) {
		sysctl_register_oid(sOIDs[i]);
	}
	self->registerService();
	while (!self->isInactive()) {
		IOSleep(POLL_MS);
		if (self->poll()) {
			self->guard();
		}
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomBattery::start(IOService *provider)
{
	OSArray *gauges = RPiDTFindCompatible("qcom,pm8150b-fg");
	bool found = gauges != NULL && gauges->getCount() != 0;
	OSSafeReleaseNULL(gauges);
	if (!found || sBatteryLock != NULL) {
		IOLog("QcomBattery: missing or duplicate gauge\n");
		return false;
	}
	if (!super::start(provider)) {
		return false;
	}
	design = -1;
	OSArray *cells = RPiDTFindCompatible("simple-battery");
	IORegistryEntry *cell = cells != NULL ? OSDynamicCast(IORegistryEntry, cells->getObject(0)) : NULL;
	OSData *capacity = cell != NULL ?
	    OSDynamicCast(OSData, cell->getProperty("charge-full-design-microamp-hours")) : NULL;
	if (capacity != NULL && capacity->getLength() == 4) {
		uint32_t microAh = OSReadBigInt32(capacity->getBytesNoCopy(), 0);
		if (microAh >= 1000 && microAh <= 100000000) {
			design = (int)(microAh / 1000);
		}
	}
	OSSafeReleaseNULL(cells);
	sBatteryLock = IOLockAlloc();
	if (sBatteryLock == NULL) {
		IOLog("QcomBattery: no lock\n");
		return false;
	}
	low = 0;
	haltDeferred = false;
	clock_interval_to_deadline(GUARD_FROM_MS, kMillisecondScale, &guardFrom);
	if (!RKStartThread(this, &QcomBattery::pollThread, "QcomBattery")) {
		IOLog("QcomBattery: no thread\n");
		IOLockFree(sBatteryLock);
		sBatteryLock = NULL;
		return false;
	}
	return true;
}
