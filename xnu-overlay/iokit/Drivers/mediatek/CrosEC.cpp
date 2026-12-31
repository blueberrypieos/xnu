/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/OSByteOrder.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../../../bsd/dev/evdev/evdev.h"
#include "CrosECCore.h"
#include "MTKSPI.h"
#include "MTKPins.h"

enum {
	KEYS_MS = 8, BATTERY_POLLS = 5000 / KEYS_MS, EVENTS_AT_ONCE = 32,
	BATTERY_TRIES = 3, BATTERY_AGAIN_MS = 20, BATTERY_LOST_LOGGED = 5,
	FAILURES_MAX = 20, FAILED_MS = 1000,
	KEYMAP_MAX = 256,
};

static int sBattery[BAT_VALUES];
static int sLidOpened = -1;

static int
sysctl_battery SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	if (arg2 < 0 || arg2 >= BAT_VALUES) {
		return ENOENT;
	}
	int value = __atomic_load_n(&sBattery[arg2], __ATOMIC_RELAXED);
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

static int
sysctl_lid SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = __atomic_load_n(&sLidOpened, __ATOMIC_RELAXED);
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

static struct sysctl_oid sLid = SYSCTL_STRUCT_INIT(_hw, OID_AUTO, lid_opened,
    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_lid, "I", "1 open, 0 closed, -1 unknown");

static struct sysctl_oid_list sysctl__cros_ec_children;
static struct sysctl_oid sBatteryNode = SYSCTL_STRUCT_INIT(_hw, OID_AUTO, battery,
    CTLTYPE_NODE | CTLFLAG_RD | CTLFLAG_LOCKED, &sysctl__cros_ec_children, 0, NULL, "N", "the battery, from the EC");
#define BAT_OID(name, which, descr) \
	SYSCTL_STRUCT_INIT(_cros_ec, OID_AUTO, name, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, which, \
	    sysctl_battery, "I", descr)
static struct sysctl_oid sBatteryOIDs[] = {
	BAT_OID(percent, BAT_PERCENT, "charge in percent, -1 unknown"),
	BAT_OID(charging, BAT_CHARGING, "1 while charging"),
	BAT_OID(external, BAT_EXTERNAL, "1 with a charger connected"),
	BAT_OID(installed, BAT_INSTALLED, "1 with a battery installed"),
	BAT_OID(full, BAT_FULL, "1 when full on external power"),
	BAT_OID(voltage_mv, BAT_VOLTAGE, "battery voltage, mV, -1 unknown"),
	BAT_OID(current_ma, BAT_CURRENT, "battery current, mA, positive into the battery"),
	BAT_OID(time_remaining, BAT_REMAINING, "minutes to empty or full, -1 unknown"),
	BAT_OID(charge_mah, BAT_NOW, "charge, mAh, -1 unknown"),
	BAT_OID(capacity_mah, BAT_CAPACITY, "full capacity in mAh, -1 unknown"),
	BAT_OID(design_mah, BAT_DESIGN, "design capacity in mAh, -1 unknown"),
	BAT_OID(charger_state, BAT_STATE, "0 idle, 3 charging, 4 full, -1 unknown"),
};

class CrosECBattery : public IOPMPowerSource
{
	OSDeclareDefaultStructors(CrosECBattery);

	void forget(const OSSymbol *key);
	static bool publish(void *target, const OSSymbol *key, OSObject *value);

public:
	virtual void updateStatus(void) APPLE_KEXT_OVERRIDE;
	void report(const int *v);
};

OSDefineMetaClassAndStructors(CrosECBattery, IOPMPowerSource);

void
CrosECBattery::forget(const OSSymbol *key)
{
	if (properties->getObject(key) != NULL) {
		properties->removeObject(key);
		removeProperty(key);
		settingsChangedSinceUpdate = true;
	}
}

bool
CrosECBattery::publish(void *target, const OSSymbol *key, OSObject *value)
{
	((CrosECBattery *)target)->setProperty(key, value);
	return false;
}

void
CrosECBattery::updateStatus(void)
{
	if (settingsChangedSinceUpdate) {
		settingsChangedSinceUpdate = false;
		properties->iterateObjects(this, &CrosECBattery::publish);
		messageClients(kIOPMMessageBatteryStatusHasChanged);
	}
}

void
CrosECBattery::report(const int *v)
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
	if (v[BAT_PERCENT] >= 0) {
		setMaxCapacity((unsigned)v[BAT_CAPACITY]);
		setCurrentCapacity((unsigned)v[BAT_NOW]);
		setVoltage((unsigned)v[BAT_VOLTAGE]);
		setAmperage(v[BAT_CURRENT]);
	} else {
		forget(maxCapacityKey);
		forget(currentCapacityKey);
		forget(voltageKey);
		forget(amperageKey);
	}
	setTimeRemaining(v[BAT_REMAINING]);
	const OSSymbol *full = OSSymbol::withCString(kIOPMFullyChargedKey);
	if (full != NULL) {
		if (v[BAT_FULL] >= 0) { setPSProperty(full, v[BAT_FULL] == 1 ? kOSBooleanTrue : kOSBooleanFalse); }
		else { forget(full); }
		full->release();
	}
	updateStatus();
}

class CrosEC : public IOService
{
	OSDeclareDefaultStructors(CrosEC);

	MTKSPI *bus;
	MTKPins *pins;
	uint8_t eventVersion;
	bool haveKeys;
	unsigned batteryLost;
	unsigned failures;
	struct evdev_dev *keyboard, *buttons;
	CrosECBattery *battery;
	CrosECKeys keys;
	uint32_t keymap[KEYMAP_MAX];
	uint32_t keymapLength;

	int command(uint16_t number, uint8_t version, const void *out, uint32_t outLength, void *in, uint32_t inMax,
	    uint32_t *got, bool recovery = false);
	uint32_t eventVersions();
	bool findKeymap(IOService *provider);
	struct evdev_dev *makeDevice(const char *name, const char *phys, bool isKeyboard);
	void releaseKeys();
	void readButtons(bool recovery);
	void pushButtons(uint32_t state);
	void pushSwitches(uint32_t state);
	bool event(void);
	void batteryStart(void);
	void batteryPoll(void);
	void batteryUpdate(const uint8_t *data, unsigned got);
	void run(void);
	static void thread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;

	void push(uint16_t code, bool down) { evdev_push_key(keyboard, code, down); }
};

#define super IOService
OSDefineMetaClassAndStructors(CrosEC, IOService);

int
CrosEC::command(uint16_t number, uint8_t version, const void *out, uint32_t outLength, void *in, uint32_t inMax,
    uint32_t *got, bool recovery)
{
	int result = bus->command(number, version, out, outLength, in, inMax, got);
	if (result >= 0) {
		if (recovery) {
			return result;
		}
		if (failures >= FAILURES_MAX) {
			IOLog("CrosEC: responding again\n");
		}
		failures = 0;
	} else if (++failures == 1 || failures == FAILURES_MAX) {
		IOLog("CrosEC: command %04x failed, %d, count %u\n", number, result, failures);
		if (failures == FAILURES_MAX) {
			__atomic_store_n(&sLidOpened, -1, __ATOMIC_RELAXED);
			batteryUpdate(NULL, 0);
			releaseKeys();
			if (number != EC_NEXT_EVENT) {
				pushButtons(0);
			}
		}
	} else if (failures == FAILURES_MAX + 1 && !recovery) {
		pushButtons(0);
	}
	return result;
}

uint32_t
CrosEC::eventVersions()
{
	uint8_t which = EC_NEXT_EVENT, data[4] = {};
	uint32_t got = 0;
	int result = command(EC_COMMAND_VERSIONS, 0, &which, sizeof(which), data, sizeof(data), &got);
	if (result == EC_OK && got == 4) {
		return OSReadLittleInt32(data, 0);
	}
	IOLog("CrosEC: no event versions, trying version 0\n");
	return 1;
}

bool
CrosEC::findKeymap(IOService *provider)
{
	OSIterator *nodes = provider->getChildIterator(gIODTPlane);
	if (nodes == NULL) {
		return false;
	}
	IORegistryEntry *node;
	while (keymapLength == 0 && (node = OSDynamicCast(IORegistryEntry, nodes->getNextObject())) != NULL) {
		OSData *map = OSDynamicCast(OSData, node->getProperty("linux,keymap"));
		if (map == NULL || map->getLength() == 0 || map->getLength() % 4 ||
		    map->getLength() > sizeof(keymap)) {
			continue;
		}
		keymapLength = map->getLength() / 4;
		for (uint32_t i = 0; i < keymapLength; i++) {
			keymap[i] = OSReadBigInt32(map->getBytesNoCopy(), i * 4);
		}
		if (!keys.setMap(keymap, keymapLength, node->getProperty("google,needs-ghost-filter") != NULL, KEY_MAX)) {
			IOLog("CrosEC: skipped invalid keymap entries\n");
		}
	}
	nodes->release();
	return keymapLength != 0;
}

struct evdev_dev *
CrosEC::makeDevice(const char *name, const char *phys, bool isKeyboard)
{
	struct evdev_dev *device = evdev_alloc();
	if (device == NULL) {
		IOLog("CrosEC: cannot allocate %s\n", name);
		return NULL;
	}
	evdev_set_name(device, name);
	evdev_set_phys(device, phys);
	evdev_set_id(device, BUS_HOST, 0, 0, 1);
	evdev_support_event(device, EV_SYN);
	evdev_support_event(device, EV_KEY);
	if (isKeyboard) {
		for (unsigned c = 0; c < CrosECKeys::kColumns; c++) {
			for (unsigned r = 0; r < CrosECKeys::kRows; r++) {
				if (keys.keyAt(c, r) != 0) {
					evdev_support_key(device, keys.keyAt(c, r));
				}
			}
		}
		evdev_support_event(device, EV_REP);
		evdev_set_flag(device, EVDEV_FLAG_SOFTREPEAT);
	} else {
		evdev_support_key(device, KEY_POWER);
		evdev_support_key(device, KEY_VOLUMEUP);
		evdev_support_key(device, KEY_VOLUMEDOWN);
		evdev_support_event(device, EV_SW);
		evdev_support_sw(device, SW_LID);
	}
	if (evdev_register(device) != 0) {
		IOLog("CrosEC: cannot register %s\n", name);
		evdev_free(device);
		return NULL;
	}
	IOLog("CrosEC: %s, /dev/input/event%d\n", name, evdev_get_unit(device));
	return device;
}

void
CrosEC::releaseKeys()
{
	uint8_t up[CrosECKeys::kColumns] = {};
	if (keyboard != NULL && keys.update(up, sizeof(up), *this)) {
		evdev_sync(keyboard);
	}
}

void
CrosEC::readButtons(bool recovery)
{
	static const uint8_t nowButtons[] = { EC_INFO_CURRENT, EC_EVENT_BUTTONS };
	uint8_t data[ECP_DATA_MAX];
	uint32_t got = 0;
	int result = command(EC_KEYBOARD_INFO, 0, nowButtons, sizeof(nowButtons), data, sizeof(data), &got, recovery);
	pushButtons(result == EC_OK && got >= 4 ? OSReadLittleInt32(data, 0) : 0);
}

void
CrosEC::pushButtons(uint32_t state)
{
	if (buttons != NULL) {
		evdev_push_key(buttons, KEY_POWER, (state & EC_BUTTON_POWER) != 0);
		evdev_push_key(buttons, KEY_VOLUMEUP, (state & EC_BUTTON_VOLUME_UP) != 0);
		evdev_push_key(buttons, KEY_VOLUMEDOWN, (state & EC_BUTTON_VOLUME_DOWN) != 0);
		evdev_sync(buttons);
	}
}

void
CrosEC::pushSwitches(uint32_t state)
{
	__atomic_store_n(&sLidOpened, (state & EC_SWITCH_LID_OPEN) != 0, __ATOMIC_RELAXED);
	if (buttons != NULL) {
		evdev_push_sw(buttons, SW_LID, (state & EC_SWITCH_LID_OPEN) == 0);
		evdev_sync(buttons);
	}
}

bool
CrosEC::event(void)
{
	uint8_t data[64];
	uint32_t got = 0;
	int result = command(EC_NEXT_EVENT, eventVersion, NULL, 0, data, sizeof(data), &got);
	if (result == EC_UNAVAILABLE) {
		return false;
	}
	unsigned type = result == EC_OK && got ? data[0] & ~EC_EVENT_MORE : 0;
	if (result != EC_OK || got == 0 || (type == EC_EVENT_BUTTONS && got < 5) ||
	    (type == EC_EVENT_KEYS && (got == 1 || got > 1 + CrosECKeys::kColumns))) {
		releaseKeys();
		readButtons(true);
		return false;
	}
	switch (type) {
	case EC_EVENT_KEYS:
		if (keyboard != NULL && keys.update(data + 1, got - 1, *this)) {
			evdev_sync(keyboard);
		}
		break;
	case EC_EVENT_BUTTONS:
		pushButtons(OSReadLittleInt32(data, 1));
		break;
	case EC_EVENT_SWITCHES:
		if (got >= 5) {
			pushSwitches(OSReadLittleInt32(data, 1));
		}
		break;
	}

	return eventVersion < 2 || (data[0] & EC_EVENT_MORE);
}

void
CrosEC::batteryStart(void)
{
	uint8_t index = 0, data[ECP_DATA_MAX];
	uint32_t got = 0;
	for (unsigned i = 0; i < BAT_VALUES; i++) {
		sBattery[i] = -1;
	}
	int result = command(EC_BATTERY_STATIC, 0, &index, sizeof(index), data, sizeof(data), &got);
	if (result == EC_OK && got >= 4) {
		sBattery[BAT_DESIGN] = OSReadLittleInt16(data, 0);
	} else {
		IOLog("CrosEC: no battery design data, %d\n", result);
	}
	battery = OSTypeAlloc(CrosECBattery);
	if (battery == NULL || !battery->init() || !battery->attach(this)) {
		IOLog("CrosEC: no battery object\n");
		OSSafeReleaseNULL(battery);
	}
	batteryPoll();
	if (battery != NULL) {
		battery->registerService();
	}
	sysctl_register_oid(&sBatteryNode);
	for (unsigned i = 0; i < sizeof(sBatteryOIDs) / sizeof(sBatteryOIDs[0]); i++) {
		sysctl_register_oid(&sBatteryOIDs[i]);
	}
	IOLog("CrosEC: battery %d mAh, holds %d mAh; %d%%, %d mV, %d mA, charger %d\n", sBattery[BAT_DESIGN],
	    sBattery[BAT_CAPACITY], sBattery[BAT_PERCENT], sBattery[BAT_VOLTAGE], sBattery[BAT_CURRENT],
	    sBattery[BAT_EXTERNAL]);
}

void
CrosEC::batteryPoll(void)
{
	uint8_t index = 0, data[ECP_DATA_MAX];
	uint32_t got = 0;
	int result = EC_NO_ANSWER;
	for (unsigned i = 0; i < BATTERY_TRIES; i++) {
		if (i != 0) {
			IOSleep(BATTERY_AGAIN_MS);
		}
		result = command(EC_BATTERY_DYNAMIC, 0, &index, sizeof(index), data, sizeof(data), &got);
		if (result == EC_OK && got >= 10) {
			break;
		}
		if (batteryLost < BATTERY_LOST_LOGGED) {
			batteryLost++;
			IOLog("CrosEC: battery read failed, %d, %u bytes\n", result, got);
		}
	}
	batteryUpdate(data, result == EC_OK ? got : 0);
}

void
CrosEC::batteryUpdate(const uint8_t *data, unsigned got)
{
	int v[BAT_VALUES];
	CrosECReadBattery(data, got, v);
	v[BAT_DESIGN] = __atomic_load_n(&sBattery[BAT_DESIGN], __ATOMIC_RELAXED);
	for (unsigned i = 0; i < BAT_VALUES; i++) {
		__atomic_store_n(&sBattery[i], v[i], __ATOMIC_RELAXED);
	}
	if (battery != NULL) {
		battery->report(v);
	}
}

void
CrosEC::run(void)
{
	pins = MTKPins::get();
	if (pins == NULL || !pins->claim(mtkpins::Keyboard, getProvider())) {
		IOLog("CrosEC: pins unavailable\n");
		OSSafeReleaseNULL(pins);
		return;
	}
	bool ready = bus->prepare(getProvider());
	pins->finish(mtkpins::Keyboard, ready);
	if (!ready) {
		OSSafeReleaseNULL(pins);
		return;
	}
	uint8_t data[ECP_DATA_MAX];
	uint32_t got = 0, mask = eventVersions();
	registerService();
	for (eventVersion = 3; eventVersion > 0 && !(mask & 1U << eventVersion); eventVersion--) {
	}
	sysctl_register_oid(&sLid);
	if (haveKeys) {
		keyboard = makeDevice("Built-in Keyboard", "cros-ec/input0", true);
	}
	buttons = makeDevice("Built-in Buttons", "cros-ec/input1", false);
	static const uint8_t nowSwitches[2] = { EC_INFO_CURRENT, EC_EVENT_SWITCHES };
	readButtons(false);
	if (command(EC_KEYBOARD_INFO, 0, nowSwitches, 2, data, sizeof(data), &got) == EC_OK && got >= 4) {
		pushSwitches(OSReadLittleInt32(data, 0));
	}
	batteryStart();

	for (unsigned poll = 1;; poll++) {
		if (failures >= FAILURES_MAX) {
			IOSleep(FAILED_MS);
			if (command(EC_KEYBOARD_INFO, 0, nowSwitches, 2, data, sizeof(data), &got) == EC_OK && got >= 4) {
				pushSwitches(OSReadLittleInt32(data, 0));
				poll = BATTERY_POLLS - 1;
			}
			continue;
		}
		IOSleep(KEYS_MS);
		if (pins->ecPending()) {
			for (unsigned i = 0; i < EVENTS_AT_ONCE && event(); i++) {
			}
		}
		if (poll % BATTERY_POLLS == 0) {
			batteryPoll();
			if (command(EC_KEYBOARD_INFO, 0, nowSwitches, 2, data, sizeof(data), &got) == EC_OK && got >= 4) {
				pushSwitches(OSReadLittleInt32(data, 0));
			}
		}
	}
}

void
CrosEC::thread(void *arg, wait_result_t wr)
{
	(void)wr;
	CrosEC *me = (CrosEC *)arg;
	me->run();
	me->release();
	thread_terminate(current_thread());
}

bool
CrosEC::start(IOService *provider)
{
	bus = OSDynamicCast(MTKSPI, provider->getProvider());
	if (bus == NULL || !super::start(provider)) {
		return false;
	}
	haveKeys = findKeymap(provider);
	if (!haveKeys) {
		IOLog("CrosEC: no keys in the device tree\n");
	}
	return MTKWorker(this, &CrosEC::thread);
}

void
CrosEC::free(void)
{
	if (keyboard != NULL) {
		evdev_free(keyboard);
	}
	if (buttons != NULL) {
		evdev_free(buttons);
	}
	OSSafeReleaseNULL(battery);
	OSSafeReleaseNULL(pins);
	super::free();
}
