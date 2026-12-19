/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBSD.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/sysctl.h>

#include "AXP717.h"
#include "H700SoC.h"
#include "H700TWI.h"
#include "../rpi/RPiPlatform.h"
#include "../../../bsd/dev/evdev/evdev.h"

enum {
	POWER_STATUS = 0x00, BATTERY_STATUS = 0x01, MODULE_ENABLE = 0x19, BOOST_VOLTAGE = 0x1e,
	KEY_ENABLE = 0x41, KEY_STATUS = 0x49, LDO_ENABLE = 0x91, CLDO4_VOLTAGE = 0x9e,
	ALDO_ENABLE = 0x90, ALDO4_VOLTAGE = 0x96, ALDO4_ENABLE = 1U << 3, ALDO4_1800MV = 13,
	FUEL_PERCENT = 0xa4, ADC_ENABLE = 0xc0, BATTERY_VOLTAGE = 0xc4, BATTERY_CURRENT = 0xca,
	EXTERNAL_VBUS = 1U << 5, BATTERY_PRESENT = 1U << 3, BOOST_ENABLE = 1U << 4,
	KEY_RELEASE = 1U, KEY_PRESS = 2U, KEY_MASK = 3U,
	BOOST_5126MV = 9U << 4, CLDO4_ENABLE = 1U << 3, CLDO4_3300MV = 28,
	ADC_BATTERY_VOLTAGE = 1U << 0, ADC_CHARGE_CURRENT = 1U << 5, ADC_DATA_MASK = 0x3fff,
	TYPEC_CC_MODE = 0xe3, BOOST_HOLD_MS = 1500,
	HALT_LIMIT_MS = 100, BOOST_UPDATE_RESERVE_MS = 25,
	CHARGE_CURRENT = 0x62, CHARGE_CURRENT_MASK = 0x3f, CHARGE_1472MA = 23,
	CHARGE_VOLTAGE = 0x64, CHARGE_VOLTAGE_MASK = 0x07, CHARGE_4100MV = 1,
	CC_PORT_MASK = 3U, CC_PORT_SINK = 1U, CHARGE_ADC_OFFSET = 440,
};

enum {
	BAT_PERCENT, BAT_CHARGING, BAT_EXTERNAL, BAT_INSTALLED, BAT_FULL, BAT_STATE, BAT_VOLTAGE,
	BAT_CURRENT, BAT_REMAINING, BAT_DESIGN, BAT_GAUGE, BAT_RAW_VOLTAGE, BAT_RAW_CURRENT,
	BAT_RAW_CHARGE, BAT_VCALIB0, BAT_VCALIB1, BAT_IOFFSET, BAT_CAL_OFFSET, BAT_BOOST,
	BAT_CURRENT_VALID, BAT_AXP_STATE, BAT_VALUES,
};

static IOLock *sBatteryLock;
static int sBattery[BAT_VALUES];
static void *sOwner;

static int
sysctl_axp717 SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	if (sBatteryLock == NULL || arg2 < 0 || arg2 >= BAT_VALUES) { return ENOENT; }
	IOLockLock(sBatteryLock);
	int value = sBattery[arg2];
	IOLockUnlock(sBatteryLock);
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

SYSCTL_NODE_MANUAL(_hw, OID_AUTO, battery, CTLFLAG_RD | CTLFLAG_LOCKED, NULL, "battery readings from the PMIC");
#define BAT_OID(name, index, description) \
	SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, name, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, \
	    NULL, index, sysctl_axp717, "I", description)
BAT_OID(percent, BAT_PERCENT, "fuel gauge percent, 0-100; -1 unknown");
BAT_OID(charging, BAT_CHARGING, "1 charging; -1 unknown");
BAT_OID(external, BAT_EXTERNAL, "1 external VBUS present; -1 unknown");
BAT_OID(installed, BAT_INSTALLED, "1 battery present; -1 unknown");
BAT_OID(full, BAT_FULL, "1 full on external power; -1 unknown");
BAT_OID(charger_state, BAT_STATE, "0 trickle, 1 precharge, 2 CC, 3 CV, 4 done, 5 off; -1 unknown");
BAT_OID(voltage_mv, BAT_VOLTAGE, "battery voltage in mV; -1 unknown");
BAT_OID(current_ma, BAT_CURRENT, "charge current in mA, about 10% accurate; -1 unavailable, including discharge");
BAT_OID(time_remaining, BAT_REMAINING, "minutes to empty or full; -1 unknown");
BAT_OID(design_mah, BAT_DESIGN, "design capacity in mAh; -1 unknown");
BAT_OID(gauge, BAT_GAUGE, "1 battery voltage and current ADCs enabled, 0 disabled; -1 unknown");
BAT_OID(raw_voltage, BAT_RAW_VOLTAGE, "14-bit battery voltage ADC code; -1 unread or disabled");
BAT_OID(raw_current, BAT_RAW_CURRENT, "14-bit charge current ADC code; -1 unread or disabled");
BAT_OID(raw_charge, BAT_RAW_CHARGE, "coulomb count unavailable; -1 unknown");
BAT_OID(vcalib0, BAT_VCALIB0, "voltage reference unavailable; -1 unknown");
BAT_OID(vcalib1, BAT_VCALIB1, "voltage reference unavailable; -1 unknown");
BAT_OID(ioffset, BAT_IOFFSET, "current offset unavailable; -1 unknown");
BAT_OID(cal_offset, BAT_CAL_OFFSET, "charge current ADC code with no charge current, measured on the RG40XX H");
BAT_OID(boost, BAT_BOOST, "1 host VBUS boost and PI16 on, 0 both off; -1 unconfirmed");
BAT_OID(current_valid, BAT_CURRENT_VALID, "1 charge current available while charging, 0 unavailable");
BAT_OID(axp_state, BAT_AXP_STATE, "battery current direction: 0 standby, 1 charge, 2 discharge, 3 unknown; -1 unread");

static int sBoostAllowed;

static int
sysctl_boost_allowed SYSCTL_HANDLER_ARGS
{
	if (req->newptr != USER_ADDR_NULL) {
		if (req->p == NULL) { return EPERM; }
		if (proc_suser(req->p) != 0 && !IOCurrentTaskHasEntitlement("com.blueberrypieos.power.usb-host")) {
			return EPERM;
		}
		if (req->newlen != sizeof(int) && req->newlen != sizeof(long long)) { return EINVAL; }
	}
	int value = __atomic_load_n(&sBoostAllowed, __ATOMIC_RELAXED), changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err == ERANGE) { return EINVAL; }
	if (err != 0 || !changed) { return err; }
	if (value != 0 && value != 1) { return EINVAL; }
	__atomic_store_n(&sBoostAllowed, value, __ATOMIC_RELAXED);
	return 0;
}

SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, boost_allowed,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_boost_allowed, "I",
    "1 host VBUS boost on while there is no external VBUS, 0 off (default)");

static struct sysctl_oid *const sOIDs[] = {
	&sysctl__hw_battery, &sysctl__hw_battery_percent, &sysctl__hw_battery_charging,
	&sysctl__hw_battery_external, &sysctl__hw_battery_installed, &sysctl__hw_battery_full,
	&sysctl__hw_battery_charger_state, &sysctl__hw_battery_voltage_mv, &sysctl__hw_battery_current_ma,
	&sysctl__hw_battery_time_remaining, &sysctl__hw_battery_design_mah, &sysctl__hw_battery_gauge,
	&sysctl__hw_battery_raw_voltage, &sysctl__hw_battery_raw_current, &sysctl__hw_battery_raw_charge,
	&sysctl__hw_battery_vcalib0, &sysctl__hw_battery_vcalib1, &sysctl__hw_battery_ioffset,
	&sysctl__hw_battery_cal_offset, &sysctl__hw_battery_boost, &sysctl__hw_battery_current_valid,
	&sysctl__hw_battery_axp_state, &sysctl__hw_battery_boost_allowed,
};

class AXP717Battery : public IOPMPowerSource
{
	OSDeclareDefaultStructors(AXP717Battery);
	void forget(const OSSymbol *key);
	static bool publish(void *target, const OSSymbol *key, OSObject *value);

public:
	virtual void updateStatus(void) APPLE_KEXT_OVERRIDE;
	void report(const int *values);
};

OSDefineMetaClassAndStructors(AXP717Battery, IOPMPowerSource);

void
AXP717Battery::forget(const OSSymbol *key)
{
	if (properties->getObject(key) != NULL) {
		properties->removeObject(key);
		removeProperty(key);
		settingsChangedSinceUpdate = true;
	}
}

bool
AXP717Battery::publish(void *target, const OSSymbol *key, OSObject *value)
{
	((AXP717Battery *)target)->setProperty(key, value);
	return false;
}

void
AXP717Battery::updateStatus(void)
{
	if (settingsChangedSinceUpdate) {
		settingsChangedSinceUpdate = false;
		properties->iterateObjects(this, &AXP717Battery::publish);
		messageClients(kIOPMMessageBatteryStatusHasChanged);
	}
}

void
AXP717Battery::report(const int *v)
{
	if (v[BAT_EXTERNAL] >= 0) {
		setExternalConnected(v[BAT_EXTERNAL] != 0);
		setExternalChargeCapable(v[BAT_EXTERNAL] != 0);
	} else {
		forget(externalConnectedKey);
		forget(externalChargeCapableKey);
	}
	if (v[BAT_INSTALLED] >= 0) { setBatteryInstalled(v[BAT_INSTALLED] != 0); }
	else { forget(batteryInstalledKey); }
	if (v[BAT_CHARGING] >= 0) { setIsCharging(v[BAT_CHARGING] != 0); }
	else { forget(chargingKey); }
	if (v[BAT_DESIGN] > 0) {
		setMaxCapacity((unsigned)v[BAT_DESIGN]);
		if (v[BAT_PERCENT] >= 0) { setCurrentCapacity(((unsigned)v[BAT_DESIGN] * v[BAT_PERCENT] + 50) / 100); }
		else { forget(currentCapacityKey); }
	} else {
		forget(maxCapacityKey);
		forget(currentCapacityKey);
	}
	const OSSymbol *percent = OSSymbol::withCString("PercentRemaining");
	OSNumber *value = v[BAT_PERCENT] >= 0 ? OSNumber::withNumber((unsigned)v[BAT_PERCENT], 32) : NULL;
	if (percent != NULL) {
		if (value != NULL) { setPSProperty(percent, value); }
		else { forget(percent); }
	}
	OSSafeReleaseNULL(value);
	OSSafeReleaseNULL(percent);
	if (v[BAT_VOLTAGE] > 0) { setVoltage((unsigned)v[BAT_VOLTAGE]); }
	else { forget(voltageKey); }
	if (v[BAT_CURRENT_VALID] == 1) { setAmperage(v[BAT_CURRENT]); }
	else { forget(amperageKey); }
	setTimeRemaining(v[BAT_REMAINING]);
	const OSSymbol *full = OSSymbol::withCString(kIOPMFullyChargedKey);
	if (full != NULL) {
		if (v[BAT_FULL] >= 0) { setPSProperty(full, v[BAT_FULL] == 1 ? kOSBooleanTrue : kOSBooleanFalse); }
		else { forget(full); }
		full->release();
	}
	updateStatus();
}

class AXP717 : public IOService
{
	OSDeclareDefaultStructors(AXP717);
	H700TWI *fBus;
	IOLock *fLock, *fGate;
	AXP717Battery *fBattery;
	struct evdev_dev *fKey;
	IONotifier *fHalt;
	bool fStopping, fPowerOffSet, fOIDs, fKeyTouched, fKeyDown, fKeyError, fBoostError, fFollowError;
	bool fBatteryPublished, fHalting, fHalted, fHaltBusy, fOwner, fKeyEnableRead, fKeyReady;
	unsigned fHaltTries;
	enum { kNew, kStarting, kPublishing, kRunning, kStopping, kStopped } fState;
	unsigned fThreads;
	uint8_t fAddress, fKeyEnable, fKeyPending;
	int fBoost;
	uint64_t fBoostHold;
	bool fWifiValid;

	IOReturn read(uint8_t reg, uint8_t *value);
	IOReturn write(uint8_t reg, uint8_t value);
	IOReturn update(uint8_t reg, uint8_t mask, uint8_t value, bool *changed = nullptr);
	void setBoostState(int state);
	bool setChargeLimits();
	bool boostOff(const char *why, uint64_t deadline = 0);
	void boostFailure(const char *why);
	void boostPoll(void);
	const char *keyStart(void);
	const char *keyEnable(void);
	void keyStop(bool starting);
	void keyPoll(void);
	void keyReport(bool down);
	bool enableADC(void);
	void batteryPoll(bool unknown = false);
	void readWiFi(IOService *provider);
	bool startThread(void (*fn)(void *, wait_result_t), const char *name);
	bool pauseUntil(uint64_t deadline);
	void threadDone(void);
	void endThreads(const char *why);
	bool startSteps(IOService *provider, const char **ready);
	void finishStop(bool freeing = false);
	void teardown(bool freeing);
	void shutdown(const char *why, bool hold = true);
	bool halting(void) { return __atomic_load_n(&fHalting, __ATOMIC_ACQUIRE) || IOPMRootDomainGetWillShutdown(); }
	bool isStopping(void) { return __atomic_load_n(&fStopping, __ATOMIC_ACQUIRE) || halting(); }
	bool lockFor(uint32_t ms);
	bool lockUntil(uint64_t end)
	{
		while (!IOLockTryLock(fLock)) {
			if (mach_absolute_time() >= end) { return false; }
			IOSleep(1);
		}
		return true;
	}
	static void boostThread(void *arg, wait_result_t result);
	static void keyThread(void *arg, wait_result_t result);
	static void batteryThread(void *arg, wait_result_t result);
	static IOReturn haltRestart(void *target, void *refCon, UInt32 type, IOService *provider,
	    void *argument, vm_size_t size);
	static bool powerOff(void *arg);

public:
	virtual bool init(OSDictionary *dictionary = NULL) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	IOReturn wifiPower(bool on, bool *changed);
	IOReturn wifiIOReady(void);
};

OSDefineMetaClassAndStructors(AXP717, IOService);

IOReturn AXP717::read(uint8_t reg, uint8_t *value) { return fBus->readRegisters(fAddress, reg, value, 1); }
IOReturn AXP717::write(uint8_t reg, uint8_t value) { return fBus->writeRegisters(fAddress, reg, &value, 1); }

IOReturn
AXP717::update(uint8_t reg, uint8_t mask, uint8_t value, bool *changed)
{
	uint8_t before, after;
	IOReturn ret = read(reg, &before);
	if (ret != kIOReturnSuccess) { return ret; }
	uint8_t wanted = (uint8_t)((before & ~mask) | (value & mask));
	if (wanted != before && (ret = write(reg, wanted)) != kIOReturnSuccess) { return ret; }
	ret = read(reg, &after);
	if (ret != kIOReturnSuccess) { return ret; }
	if ((after & mask) != (wanted & mask)) { return kIOReturnIOError; }
	if (changed != nullptr) { *changed = wanted != before; }
	return kIOReturnSuccess;
}

void
AXP717::setBoostState(int state)
{
	fBoost = state;
	IOLockLock(sBatteryLock);
	sBattery[BAT_BOOST] = state;
	IOLockUnlock(sBatteryLock);
}

bool
AXP717::boostOff(const char *why, uint64_t deadline)
{
	if (!__atomic_load_n(&fOwner, __ATOMIC_ACQUIRE)) { return false; }
	bool ending = isStopping();
	auto retry = [&](unsigned ms) {
		if (mach_absolute_time() >= deadline) { return false; }
		IOSleep(ms);
		return mach_absolute_time() < deadline;
	};
	IOReturn result = ending ? H700TryPinOutput(8, 16, false) : H700PinOutput(8, 16, false);
	for (unsigned n = 1; deadline && result == kIOReturnBusy && n < 3; n++) {
		if (!retry(1)) { break; }
		result = H700TryPinOutput(8, 16, false);
	}
	bool pin = result == kIOReturnSuccess;
	uint8_t value = 0xff;
	bool off = false;
	for (unsigned n = 0; !off && n < 3; n++) {
		if (deadline && n != 0 && !retry(10)) { break; }
		off = update(MODULE_ENABLE, BOOST_ENABLE, 0) == kIOReturnSuccess &&
		    read(MODULE_ENABLE, &value) == kIOReturnSuccess && (value & BOOST_ENABLE) == 0;
	}
	if (!ending) { pin = pin && !H700PinRead(8, 16); }
	clock_interval_to_deadline(BOOST_HOLD_MS, kMillisecondScale, &fBoostHold);
	int next = off && pin ? 0 : -1;
	if (ending) {
		fBoost = next;
		if (sBatteryLock != NULL && IOLockTryLock(sBatteryLock)) { sBattery[BAT_BOOST] = next; IOLockUnlock(sBatteryLock); }
	} else { setBoostState(next); }
	if ((!off || !pin) && !fBoostError) { IOLog("AXP717: boost off not confirmed: %s\n", why); }
	fBoostError = !off || !pin;
	return off && pin;
}

void
AXP717::boostFailure(const char *why)
{
	if (!fFollowError) { IOLog("AXP717: VBUS control failed: %s\n", why); }
	fFollowError = true;
	boostOff(why);
}

void
AXP717::boostPoll(void)
{
	uint8_t status, enable, voltage;
	if (read(POWER_STATUS, &status) != kIOReturnSuccess) { boostFailure("VBUS unread"); return; }
	if (status & EXTERNAL_VBUS) {
		if (fBoost != 0 || fBoostError) { boostOff("external VBUS"); }
		clock_interval_to_deadline(BOOST_HOLD_MS, kMillisecondScale, &fBoostHold);
		fFollowError = false;
		return;
	}
	if (isStopping()) { boostOff("stopping"); return; }
	if (!__atomic_load_n(&sBoostAllowed, __ATOMIC_RELAXED)) {
		if (fBoost != 0) { boostOff("not requested"); }
		return;
	}
	if (mach_absolute_time() < fBoostHold) { return; }
	if (read(MODULE_ENABLE, &enable) != kIOReturnSuccess || read(BOOST_VOLTAGE, &voltage) != kIOReturnSuccess) {
		boostFailure("boost unread"); return;
	}
	if ((voltage & 0xf0) != BOOST_5126MV) {
		if (!boostOff("set voltage") || update(BOOST_VOLTAGE, 0xf0, BOOST_5126MV) != kIOReturnSuccess ||
		    read(MODULE_ENABLE, &enable) != kIOReturnSuccess) { boostFailure("voltage failed"); return; }
	}
	if (isStopping() || read(POWER_STATUS, &status) != kIOReturnSuccess || (status & EXTERNAL_VBUS) != 0 ||
	    H700PinOutput(8, 16, true) != kIOReturnSuccess) { boostFailure("VBUS check"); return; }
	if ((enable & BOOST_ENABLE) == 0) {
		if (isStopping() || read(POWER_STATUS, &status) != kIOReturnSuccess || (status & EXTERNAL_VBUS) != 0) {
			boostFailure("VBUS check"); return;
		}
		if (write(MODULE_ENABLE, (uint8_t)(enable | BOOST_ENABLE)) != kIOReturnSuccess) {
			boostFailure("enable failed"); return;
		}
	}
	if (isStopping() || read(POWER_STATUS, &status) != kIOReturnSuccess || (status & EXTERNAL_VBUS) != 0) {
		boostFailure("VBUS changed"); return;
	}
	if (read(MODULE_ENABLE, &enable) != kIOReturnSuccess || (enable & BOOST_ENABLE) == 0 || !H700PinRead(8, 16)) {
		boostFailure("readback failed"); return;
	}
	fBoostError = false;
	if (fFollowError) { IOLog("AXP717: VBUS control reads again\n"); fFollowError = false; }
	setBoostState(1);
}

const char *
AXP717::keyStart(void)
{
	if (fKey == NULL) {
		struct evdev_dev *key = evdev_alloc();
		if (key == NULL) { return "no memory"; }
		evdev_set_name(key, "AXP717 Power Key");
		evdev_set_phys(key, "axp717");
		evdev_set_id(key, BUS_I2C, 0, 0, 0);
		evdev_support_event(key, EV_SYN);
		evdev_support_event(key, EV_KEY);
		evdev_support_key(key, KEY_POWER);
		if (evdev_register(key) != 0) { evdev_free(key); return "evdev"; }
		IOLockLock(fLock);
		bool stopping = isStopping();
		if (!stopping) { fKey = key; }
		IOLockUnlock(fLock);
		if (stopping) { evdev_free(key); return "stopping"; }
	}
	IOLockLock(fLock);
	const char *failed = isStopping() ? "stopping" : keyEnable();
	IOLockUnlock(fLock);
	return failed;
}

const char *
AXP717::keyEnable(void)
{
	if (!fKeyEnableRead) {
		if (read(KEY_ENABLE, &fKeyEnable) != kIOReturnSuccess) { return "mask unread"; }
		fKeyEnableRead = true;
	}
	fKeyTouched = true;
	if (write(KEY_STATUS, KEY_MASK) != kIOReturnSuccess) { return "status clear"; }
	if (update(KEY_ENABLE, KEY_MASK, KEY_MASK) != kIOReturnSuccess) { return "mask write"; }
	fKeyReady = true;
	return NULL;
}

void
AXP717::keyStop(bool starting)
{
	if (fLock == NULL) { return; }
	auto ended = [&] { return starting ? isStopping() : halting(); };
	bool restored = false;
	for (unsigned n = 0; !restored && !ended() && n < 3; n++) {
		if (n != 0) {
			IOSleep(10);
			if (ended()) { break; }
		}
		IOLockLock(fLock);
		if (!ended()) {
			restored = !fKeyTouched || update(KEY_ENABLE, KEY_MASK, fKeyEnable) == kIOReturnSuccess;
			if (restored) { fKeyTouched = false; }
		}
		IOLockUnlock(fLock);
	}
	IOLockLock(fLock);
	struct evdev_dev *key = fKey;
	fKey = NULL;
	fKeyReady = false;
	IOLockUnlock(fLock);
	if (!restored && !ended()) { IOLog("AXP717: key mask restore failed\n"); }
	if (key != NULL) { evdev_free(key); }
}

void
AXP717::keyReport(bool down)
{
	if (fKey != NULL && down != fKeyDown) {
		evdev_push_key(fKey, KEY_POWER, down);
		evdev_sync(fKey);
		fKeyDown = down;
	}
}

void
AXP717::keyPoll(void)
{
	uint8_t status;
	if (read(KEY_STATUS, &status) != kIOReturnSuccess) {
		if (!fKeyError) { IOLog("AXP717: power key unread\n"); }
		keyReport(false);
		fKeyError = true;
		return;
	}
	fKeyPending |= status & KEY_MASK;
	if ((status & KEY_MASK) != 0 && write(KEY_STATUS, status & KEY_MASK) != kIOReturnSuccess) { return; }
	if (fKeyError) { IOLog("AXP717: power key reads again\n"); fKeyError = false; }
	uint8_t bits = fKeyPending;
	fKeyPending = 0;
	if (bits == KEY_MASK) { keyReport(!fKeyDown); keyReport(!fKeyDown); }
	else if (bits & KEY_PRESS) { keyReport(true); }
	else if (bits & KEY_RELEASE) { keyReport(false); }
}

static IORegistryEntry *
childNamed(IORegistryEntry *parent, const char *name)
{
	OSIterator *it = parent != NULL ? parent->getChildIterator(gIODTPlane) : NULL;
	IORegistryEntry *found = NULL;
	for (IORegistryEntry *node; it != NULL && (node = OSDynamicCast(IORegistryEntry, it->getNextObject())) != NULL;) {
		const char *nodeName = node->getName(gIODTPlane);
		if (nodeName != NULL && strcmp(nodeName, name) == 0) { found = node; found->retain(); break; }
	}
	OSSafeReleaseNULL(it);
	return found;
}

static bool
number(IORegistryEntry *node, const char *name, uint32_t *value)
{
	OSData *data = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	if (data == NULL || data->getLength() != 4) { return false; }
	*value = OSReadBigInt32(data->getBytesNoCopy(), 0);
	return true;
}

void
AXP717::readWiFi(IOService *provider)
{
	IORegistryEntry *regulators = childNamed(provider, "regulators");
	IORegistryEntry *wifi = childNamed(regulators, "cldo4");
	uint32_t low, high;
	OSData *name = wifi != NULL ? OSDynamicCast(OSData, wifi->getProperty("regulator-name")) : NULL;
	fWifiValid = number(wifi, "regulator-min-microvolt", &low) && number(wifi, "regulator-max-microvolt", &high) &&
	    low <= 3300000 && high >= 3300000 && name != NULL && name->getLength() == 9 &&
	    bcmp(name->getBytesNoCopy(), "vcc-wifi", 9) == 0;
	OSSafeReleaseNULL(wifi);
	OSSafeReleaseNULL(regulators);
}

bool
AXP717::enableADC(void)
{
	uint8_t before, after;
	if (read(ADC_ENABLE, &before) != kIOReturnSuccess) { return false; }
	uint8_t wanted = (uint8_t)(before | ADC_BATTERY_VOLTAGE | ADC_CHARGE_CURRENT);
	if ((wanted != before && write(ADC_ENABLE, wanted) != kIOReturnSuccess) ||
	    read(ADC_ENABLE, &after) != kIOReturnSuccess || after != wanted) { return false; }
	return true;
}

void
AXP717::batteryPoll(bool unknown)
{
	IOLockLock(fLock);
	if (isStopping()) { IOLockUnlock(fLock); return; }
	int values[BAT_VALUES];
	for (unsigned i = 0; i < BAT_VALUES; i++) { values[i] = -1; }
	values[BAT_BOOST] = fBoost;
	values[BAT_CURRENT_VALID] = 0;
	values[BAT_CAL_OFFSET] = CHARGE_ADC_OFFSET;
	uint8_t status[2], percent, adc, voltage[2], current[2];
	if (!unknown && fBus->readRegisters(fAddress, POWER_STATUS, status, 2) == kIOReturnSuccess) {
		int direction = (status[1] >> 5) & 3;
		int charger = status[1] & 7;
		values[BAT_AXP_STATE] = direction;
		values[BAT_INSTALLED] = (status[0] & BATTERY_PRESENT) != 0;
		values[BAT_EXTERNAL] = (status[0] & EXTERNAL_VBUS) != 0;
		if (charger <= 5) {
			values[BAT_STATE] = charger;
			values[BAT_CHARGING] = values[BAT_INSTALLED] && values[BAT_EXTERNAL] && charger < 4;
			values[BAT_FULL] = values[BAT_INSTALLED] && values[BAT_EXTERNAL] && charger == 4;
		}
		if (values[BAT_INSTALLED] && read(FUEL_PERCENT, &percent) == kIOReturnSuccess && (percent & 0x7f) <= 100) {
			values[BAT_PERCENT] = percent & 0x7f;
		}
		if (values[BAT_INSTALLED] && read(ADC_ENABLE, &adc) == kIOReturnSuccess) {
			values[BAT_GAUGE] = (adc & (ADC_BATTERY_VOLTAGE | ADC_CHARGE_CURRENT)) ==
			    (ADC_BATTERY_VOLTAGE | ADC_CHARGE_CURRENT);
			if ((adc & ADC_BATTERY_VOLTAGE) != 0 &&
			    fBus->readRegisters(fAddress, BATTERY_VOLTAGE, voltage, 2) == kIOReturnSuccess) {
				values[BAT_RAW_VOLTAGE] = OSReadBigInt16(voltage, 0) & ADC_DATA_MASK;
				values[BAT_VOLTAGE] = values[BAT_RAW_VOLTAGE];
			}
			if ((adc & ADC_CHARGE_CURRENT) != 0 &&
			    fBus->readRegisters(fAddress, BATTERY_CURRENT, current, 2) == kIOReturnSuccess) {
				values[BAT_RAW_CURRENT] = OSReadBigInt16(current, 0) & ADC_DATA_MASK;
				if (direction == 1) {
					values[BAT_CURRENT] = values[BAT_RAW_CURRENT] > CHARGE_ADC_OFFSET ?
					    values[BAT_RAW_CURRENT] - CHARGE_ADC_OFFSET : 0;
					values[BAT_CURRENT_VALID] = 1;
				}
			}
		}
	}
	IOLockLock(sBatteryLock);
	bcopy(values, sBattery, sizeof(values));
	IOLockUnlock(sBatteryLock);
	IOLockUnlock(fLock);
	if (!isStopping()) { fBattery->report(values); }
}

bool
AXP717::startThread(void (*fn)(void *, wait_result_t), const char *name)
{
	for (unsigned n = 0; n < 3; n++) {
		if (n != 0) { IOSleep(10); }
		IOLockLock(fLock);
		bool stopping = isStopping();
		if (!stopping) {
			fThreads++;
			retain();
		}
		IOLockUnlock(fLock);
		if (stopping) { return false; }
		thread_t thread;
		if (kernel_thread_start(fn, this, &thread) == KERN_SUCCESS) {
			thread_set_thread_name(thread, name);
			thread_deallocate(thread);
			return true;
		}
		threadDone();
	}
	IOLog("AXP717: no %s thread\n", name);
	return false;
}

bool
AXP717::pauseUntil(uint64_t deadline)
{
	IOLockLock(fLock);
	while (!isStopping() && mach_absolute_time() < deadline) {
		IOLockSleepDeadline(fLock, &fStopping, deadline, THREAD_UNINT);
	}
	bool go = !isStopping();
	IOLockUnlock(fLock);
	return go;
}

void
AXP717::threadDone(void)
{
	IOLockLock(fLock);
	fThreads--;
	IOLockWakeup(fLock, &fThreads, false);
	IOLockUnlock(fLock);
	release();
}

void
AXP717::boostThread(void *arg, wait_result_t)
{
	AXP717 *me = (AXP717 *)arg;
	uint64_t next = 0;
	while (me->pauseUntil(next)) {
		clock_interval_to_deadline(50, kMillisecondScale, &next);
		IOLockLock(me->fLock);
		if (!me->isStopping()) { me->boostPoll(); }
		IOLockUnlock(me->fLock);
	}
	me->threadDone();
}

void
AXP717::keyThread(void *arg, wait_result_t)
{
	AXP717 *me = (AXP717 *)arg;
	uint64_t next = 0;
	while (me->pauseUntil(next)) {
		bool ready = me->fKeyReady;
		if (ready) {
			IOLockLock(me->fLock);
			if (!me->isStopping()) { me->keyPoll(); }
			IOLockUnlock(me->fLock);
		} else if ((ready = me->keyStart() == NULL)) { IOLog("AXP717: power key ready\n"); }
		clock_interval_to_deadline(ready ? 20 : 1000, kMillisecondScale, &next);
	}
	me->threadDone();
}

void
AXP717::batteryThread(void *arg, wait_result_t)
{
	AXP717 *me = (AXP717 *)arg;
	uint64_t next;
	clock_interval_to_deadline(5000, kMillisecondScale, &next);
	while (me->pauseUntil(next)) {
		clock_interval_to_deadline(5000, kMillisecondScale, &next);
		me->batteryPoll();
	}
	me->threadDone();
}

bool
AXP717::lockFor(uint32_t ms)
{
	uint64_t end;
	clock_interval_to_deadline(ms, kMillisecondScale, &end);
	return lockUntil(end);
}

void
AXP717::endThreads(const char *why)
{
	if (fLock == NULL || fBus == NULL) { return; }
	__atomic_store_n(&fStopping, true, __ATOMIC_RELEASE);
	IOLockLock(fLock);
	IOLockWakeup(fLock, &fStopping, false);
	boostOff(why);
	while (fThreads != 0) { IOLockSleep(fLock, &fThreads, THREAD_UNINT); }
	keyReport(false);
	IOLockUnlock(fLock);
}

void
AXP717::shutdown(const char *why, bool hold)
{
	if (fGate == NULL) { return; }
	uint64_t end, deadline;
	clock_interval_to_deadline(HALT_LIMIT_MS - BOOST_UPDATE_RESERVE_MS, kMillisecondScale, &deadline);
	clock_interval_to_deadline(HALT_LIMIT_MS, kMillisecondScale, &end);
	IOLockLock(fGate);
	if (!fHalting) {
		if (hold) { retain(); }
		__atomic_store_n(&fHalting, true, __ATOMIC_RELEASE);
	}
	while (fHaltBusy && mach_absolute_time() < end) {
		IOLockSleepDeadline(fGate, &fHalted, end, THREAD_UNINT);
	}
	bool attempt = !fHaltBusy && !fHalted && fHaltTries < 4 && mach_absolute_time() < deadline;
	if (attempt) {
		fHaltBusy = true;
		fHaltTries++;
	}
	IOLockUnlock(fGate);
	if (!attempt) { return; }
	bool off = !__atomic_load_n(&fOwner, __ATOMIC_ACQUIRE);
	if (!off && fLock != NULL && fBus != NULL) {
		if (lockUntil(deadline)) {
			IOLockWakeup(fLock, &fStopping, false);
			off = boostOff(why, deadline);
			IOLockUnlock(fLock);
		} else { IOLog("AXP717: %s lock timeout\n", why); }
	}
	IOLockLock(fGate);
	fHalted = off;
	fHaltBusy = false;
	IOLockWakeup(fGate, &fHalted, false);
	IOLockUnlock(fGate);
}

IOReturn
AXP717::haltRestart(void *target, void *, UInt32 type, IOService *, void *, vm_size_t)
{
	if (type == kIOMessageSystemWillPowerOff || type == kIOMessageSystemWillRestart) {
		((AXP717 *)target)->shutdown(type == kIOMessageSystemWillPowerOff ? "halt" : "restart");
	}
	return kIOReturnSuccess;
}

bool
AXP717::powerOff(void *)
{
	return false;
}

bool
AXP717::setChargeLimits()
{
	for (unsigned n = 0; n < 3; n++) {
		if (n != 0) { IOSleep(10); }
		if (isStopping()) { return false; }
		IOReturn ret = update(CHARGE_VOLTAGE, CHARGE_VOLTAGE_MASK, CHARGE_4100MV);
		if (ret == kIOReturnSuccess) { ret = update(CHARGE_CURRENT, CHARGE_CURRENT_MASK, CHARGE_1472MA); }
		uint8_t voltage = 0, current = 0;
		IOReturn voltageRead = read(CHARGE_VOLTAGE, &voltage);
		IOReturn currentRead = read(CHARGE_CURRENT, &current);
		if (ret == kIOReturnSuccess && voltageRead == kIOReturnSuccess && currentRead == kIOReturnSuccess &&
		    (voltage & CHARGE_VOLTAGE_MASK) == CHARGE_4100MV &&
		    (current & CHARGE_CURRENT_MASK) == CHARGE_1472MA) { return true; }
	}
	return false;
}

bool
AXP717::init(OSDictionary *dictionary)
{
	if (!IOService::init(dictionary)) { return false; }
	fGate = IOLockAlloc();
	return fGate != NULL;
}

bool
AXP717::start(IOService *provider)
{
	if (fGate == NULL) { return false; }
	IOLockLock(fGate);
	bool fresh = fState == kNew;
	if (fresh) { fState = kStarting; }
	IOLockUnlock(fGate);
	if (!fresh) { return false; }
	const char *ready = NULL;
	bool ok = IOService::start(provider) && startSteps(provider, &ready);
	IOLockLock(fGate);
	bool late = ok && isStopping();
	fState = ok && !late ? kPublishing : kStopping;
	IOLockUnlock(fGate);
	if (late) { IOLog("AXP717: start stopped: commit\n"); }
	if (!ok || late) {
		finishStop();
		return false;
	}
	registerService(kIOServiceSynchronous);
	IOLog("AXP717: %s\n", ready);
	IOLockLock(fGate);
	fState = kRunning;
	ok = !__atomic_load_n(&fStopping, __ATOMIC_ACQUIRE);
	IOLockWakeup(fGate, &fState, false);
	IOLockUnlock(fGate);
	return ok;
}

bool
AXP717::startSteps(IOService *provider, const char **ready)
{
	fBoost = -1;
	fLock = IOLockAlloc();
	fBus = OSDynamicCast(H700TWI, provider->getProvider());
	OSData *reg = OSDynamicCast(OSData, provider->getProperty("pieboot,bus-reg"));
	uint64_t address = reg != NULL && reg->getLength() >= 16 ? OSReadLittleInt64(reg->getBytesNoCopy(), 0) : ~0ULL;
	if (fBus == NULL || address != 0x34 || fLock == NULL) { fBus = NULL; return false; }
	fBus->retain();
	fAddress = (uint8_t)address;
	if (__atomic_load_n(&sBatteryLock, __ATOMIC_ACQUIRE) == NULL) {
		IOLock *lock = IOLockAlloc(), *unset = NULL;
		if (lock != NULL &&
		    !__atomic_compare_exchange_n(&sBatteryLock, &unset, lock, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			IOLockFree(lock);
		}
	}
	if (__atomic_load_n(&sBatteryLock, __ATOMIC_ACQUIRE) == NULL) {
		IOLog("AXP717: start failed: no memory\n");
		return false;
	}
	void *none = NULL;
	if (!__atomic_compare_exchange_n(&sOwner, &none, this, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		IOLog("AXP717: start refused, PMIC busy\n");
		return false;
	}
	__atomic_store_n(&fOwner, true, __ATOMIC_RELEASE);
	auto failed = [&](const char *why) {
		IOLog("AXP717: start %s: %s\n", isStopping() ? "stopped" : "failed", why);
		return false;
	};
	IOLockLock(sBatteryLock);
	for (unsigned i = 0; i < BAT_VALUES; i++) { sBattery[i] = -1; }
	IOLockUnlock(sBatteryLock);
	auto retry = [&](auto step) {
		for (unsigned n = 0; n < 3; n++) {
			if (n != 0) { IOSleep(10); }
			if (isStopping()) { return false; }
			if (step()) { return true; }
		}
		return false;
	};
	uint8_t state;
	if (!retry([&] { return boostOff("takeover"); })) { return failed("boost off"); }
	if (!retry([&] { return read(POWER_STATUS, &state) == kIOReturnSuccess; })) { return failed("status unread"); }
	if (!setChargeLimits() && !isStopping()) { IOLog("AXP717: charge limits not confirmed\n"); }
	if (!retry([&] { return update(TYPEC_CC_MODE, CC_PORT_MASK, CC_PORT_SINK) == kIOReturnSuccess; }) &&
	    !isStopping()) {
		IOLog("AXP717: CC sink failed\n");
	}
	readWiFi(provider);
	if (!retry([&] { return enableADC(); }) && !isStopping()) { IOLog("AXP717: ADC enable failed\n"); }
	if (isStopping()) { return failed("setup"); }
	fBattery = OSTypeAlloc(AXP717Battery);
	if (fBattery == NULL || !fBattery->init() || !fBattery->attach(this)) { return failed("battery"); }
	batteryPoll();
	if (isStopping()) { return failed("battery"); }
	fBattery->registerService();
	fBatteryPublished = true;
	if (isStopping()) { return failed("battery"); }
	for (unsigned i = 0; i < sizeof(sOIDs) / sizeof(sOIDs[0]); i++) { sysctl_register_oid(sOIDs[i]); }
	fOIDs = true;
	retry([&] { return (fHalt = registerPrioritySleepWakeInterest(&AXP717::haltRestart, this)) != NULL; });
	if (isStopping()) { return failed("notice"); }
	if (fHalt == NULL) { IOLog("AXP717: no halt notice, host VBUS off\n"); }
	fPowerOffSet = rpi_set_power_off(&AXP717::powerOff, this);
	if (!fPowerOffSet) { IOLog("AXP717: no power-off hook\n"); }
	const char *key = NULL;
	retry([&] { return (key = keyStart()) == NULL; });
	if (isStopping()) { return failed("key"); }
	if (key != NULL) { IOLog("AXP717: power key failed: %s\n", key); }
	bool boost = fHalt != NULL && startThread(boostThread, "AXP717 boost");
	bool keyThreadRuns = !isStopping() && startThread(keyThread, "AXP717 key");
	bool battery = !isStopping() && startThread(batteryThread, "AXP717 battery");
	if (isStopping()) { return failed("threads"); }
	if (!keyThreadRuns) { keyStop(true); }
	if (!battery) { batteryPoll(true); }
	if (isStopping()) { return failed("publish"); }
	if (key == NULL && boost && keyThreadRuns && battery && fPowerOffSet) { *ready = "battery and power key ready"; }
	else { *ready = key != NULL && keyThreadRuns ? "ready, key pending" : "ready, degraded"; }
	return true;
}

void
AXP717::finishStop(bool freeing)
{
	teardown(freeing);
	IOLockLock(fGate);
	fState = kStopped;
	IOLockWakeup(fGate, &fState, false);
	IOLockUnlock(fGate);
}

void
AXP717::teardown(bool freeing)
{
	if (!__atomic_load_n(&fOwner, __ATOMIC_ACQUIRE)) { return; }
	if (halting()) { shutdown("stop", !freeing); return; }
	endThreads("stop");
	if (halting()) { shutdown("stop", !freeing); return; }
	if (fHalt != NULL) { fHalt->remove(); fHalt = NULL; }
	if (fPowerOffSet) { rpi_set_power_off(NULL, NULL); fPowerOffSet = false; }
	keyStop(false);
	if (fOIDs) {
		for (unsigned i = sizeof(sOIDs) / sizeof(sOIDs[0]); i > 0; i--) { sysctl_unregister_oid(sOIDs[i - 1]); }
		fOIDs = false;
	}
	if (fBattery != NULL && fBattery->getProvider() == this) {
		if (fBatteryPublished) { fBattery->terminate(kIOServiceRequired | kIOServiceSynchronous); }
		else { fBattery->detach(this); }
	}
	fBatteryPublished = false;
	__atomic_store_n(&fOwner, false, __ATOMIC_RELEASE);
	__atomic_store_n(&sOwner, NULL, __ATOMIC_RELEASE);
}

void
AXP717::stop(IOService *provider)
{
	if (fGate != NULL) {
		__atomic_store_n(&fStopping, true, __ATOMIC_RELEASE);
		IOLockLock(fGate);
		while (fState == kStarting || fState == kPublishing || fState == kStopping) {
			IOLockSleep(fGate, &fState, THREAD_UNINT);
		}
		if (fState == kNew) { fState = kStopped; }
		bool mine = fState == kRunning;
		bool retry = fState == kStopped && fHalting && __atomic_load_n(&fOwner, __ATOMIC_ACQUIRE);
		if (mine) { fState = kStopping; }
		IOLockUnlock(fGate);
		if (mine) { finishStop(); }
		else if (retry) { shutdown("stop"); }
	}
	IOService::stop(provider);
}

void
AXP717::free(void)
{
	bool mine = false;
	if (fGate != NULL) {
		IOLockLock(fGate);
		mine = fState == kRunning;
		if (mine) { fState = kStopping; }
		IOLockUnlock(fGate);
	}
	if (mine) { finishStop(true); }
	if (__atomic_load_n(&fOwner, __ATOMIC_ACQUIRE)) { return; }
	OSSafeReleaseNULL(fBattery);
	OSSafeReleaseNULL(fBus);
	if (fLock != NULL) { IOLockFree(fLock); }
	if (fGate != NULL) { IOLockFree(fGate); }
	IOService::free();
}

IOReturn
AXP717::wifiPower(bool on, bool *changed)
{
	if (isStopping()) { return kIOReturnOffline; }
	if (!lockFor(100)) { return kIOReturnBusy; }
	IOReturn ret = isStopping() ? kIOReturnOffline : !fWifiValid ? kIOReturnUnsupported : kIOReturnSuccess;
	bool voltage = false, enable = false;
	if (on && ret == kIOReturnSuccess) { ret = update(CLDO4_VOLTAGE, 0x1f, CLDO4_3300MV, &voltage); }
	if (ret == kIOReturnSuccess) { ret = update(LDO_ENABLE, CLDO4_ENABLE, on ? CLDO4_ENABLE : 0, &enable); }
	if (ret == kIOReturnSuccess && changed != nullptr) { *changed = voltage || enable; }
	IOLockUnlock(fLock);
	return ret;
}

IOReturn
AXP717WiFiPower(IOService *service, bool on, bool *changed)
{
	AXP717 *pmic = OSDynamicCast(AXP717, service);
	return pmic != NULL ? pmic->wifiPower(on, changed) : kIOReturnNoDevice;
}

IOReturn
AXP717::wifiIOReady(void)
{
	if (isStopping()) { return kIOReturnOffline; }
	if (!lockFor(100)) { return kIOReturnBusy; }
	uint8_t enable = 0, voltage = 0;
	IOReturn ret = isStopping() ? kIOReturnOffline : read(ALDO_ENABLE, &enable);
	if (ret == kIOReturnSuccess) { ret = read(ALDO4_VOLTAGE, &voltage); }
	if (ret == kIOReturnSuccess && (!(enable & ALDO4_ENABLE) || (voltage & 0x1f) != ALDO4_1800MV)) {
		ret = kIOReturnNotReady;
	}
	IOLockUnlock(fLock);
	return ret;
}

IOReturn
AXP717WiFiIOReady(IOService *service)
{
	AXP717 *pmic = OSDynamicCast(AXP717, service);
	return pmic != NULL ? pmic->wifiIOReady() : kIOReturnNoDevice;
}
