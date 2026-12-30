/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/signal.h>
#include <sys/sysctl.h>
#include <kern/thread_call.h>
#include <PieGPIOKernel.h>

#include "../rpi/RPiPlatform.h"
#include "RKI2C.h"
#include "RKSoC.h"
#include "../../../bsd/dev/evdev/evdev.h"
#include "PieRegulator.h"
#include "RK817Buck.h"
#include "RK817Codec.h"
#include "RK817Votes.h"

/* RK817 registers. */
enum {
	GG_ADC_CONFIG0 = 0x50, GG_Q_PRES = 0x74, GG_CAL_OFFSET = 0x91, GG_VOL_ADC_B = 0xa9,
	PMIC_POWER_EN3 = 0xb4, PMIC_CHRG_OUT = 0xe4, PMIC_CHRG_IN = 0xe5, PMIC_CHRG_STS = 0xeb, PMIC_CHIP_NAME = 0xed,
	PMIC_SYS_STS = 0xf0, PMIC_SYS_CFG3 = 0xf4,
	SYS_CFG3_KEEP = 0xf8, SYS_CFG3_DEV_OFF = 1U << 0,
	CHRG_IN_USB_ILIM = 0x0f, CHRG_IN_USB_ILIM_1500MA = 0x0b,
	CHIP_NAME_HIGH = 0x81, CHIP_NAME_LOW = 0x7,
	ADC_CONFIG0_GG_EN = 1U << 7, ADC_CONFIG0_BAT_VOL = 1U << 3, ADC_CONFIG0_BAT_CUR = 1U << 2,
	CHRG_STS_BAT_EXISTS = 1U << 7, CHRG_STS_USB_EXISTS = 1U << 1, SYS_STS_PLUG_IN = 1U << 6,
	EN3_BOOST = 1U << 1, EN3_OTG = 1U << 2, EN3_WRITE = 4,
	PMIC_POWER_EN0 = 0xb1, PMIC_BUCK2_ON_VSEL = 0xbe, BUCK2_ENABLED = 1U << 1,
	PMIC_POWER_EN1 = 0xb2, PMIC_LDO1_ON_VSEL = 0xcc, LDOS = 9, LDO_ALL = (1U << LDOS) - 1,
	PMIC_INT_STS0 = 0xf8, PMIC_INT_MSK0 = 0xf9, PMIC_INT_STS1 = 0xfa, PMIC_INT_MSK1 = 0xfb, PMIC_INT_STS2 = 0xfc,
	PMIC_INT_MSK2 = 0xfd, PMIC_GPIO_INT_CONFIG = 0xfe, INT_REGS = 7,
	INT_PWRON_FALL = 1U << 0, INT_PWRON_RISE = 1U << 1, INT_POL_HIGH = 1U << 1, SYS_STS_PWRON_UP = 1U << 7,
	LDO_VSEL = 0x7f, LDO_VSEL_MAX = 0x70, LDO_MIN_UV = 600000, LDO_STEP_UV = 25000,
	RTC_SECONDS = 0x00, RTC_ALARM_SECONDS = 0x07, RTC_CTRL = 0x0d, RTC_STATUS = 0x0e, RTC_INT = 0x0f,
	RTC_CTRL_READ_SEL = 1U << 7, RTC_CTRL_GET_TIME = 1U << 6, RTC_CTRL_AMPM = 1U << 3, RTC_CTRL_STOP = 1U << 0,
	RTC_STATUS_ALARM = 1U << 6, RTC_STATUS_RUN = 1U << 1, RTC_INT_ALARM_EN = 1U << 3, INT_RTC_ALARM = 1U << 5,
	RTC_RUN_MS = 5000,
	PMIC_POWER_SLP_EN0 = 0xb5, PMIC_POWER_SLP_EN1 = 0xb6, PMIC_BUCK1_ON_VSEL = 0xbb,
	SYS_CFG3_SLP_POL = 1U << 5, SYS_CFG3_SLP_FUN = 3U << 3, SYS_CFG3_SLP_FUN_SLEEP = 1U << 3,
	SLP_EN0_LDO9 = 1U << 4, SLP_EN0_BOOST = 1U << 5, SLEEP_RUN_MS = 20000, RAILS = 13,
};

/* The charger's state, CHRG_STS<6:4>. */
enum {
	CHARGE_OFF, CHARGE_DEAD, CHARGE_TRICKLE, CHARGE_CCCV, CHARGE_DONE, CHARGE_USB_OV, CHARGE_TEMP_ERROR,
	CHARGE_TIME_ERROR,
};

/*
 * BOOST feeds the host USB-C socket with 5 V, and the OTG switch passes it on
 * to the charger's USB pin. The RK817 datasheet, sections 1.2 and 4.7, forbids
 * both while the charger has USB power, and names no hardware rule that turns
 * them off. Their enables are in POWER_EN3, whose upper four bits are write
 * enables for the lower four. One write turns both off, and BOOST is taken as
 * off only once both read off.
 *
 * With a BOOST node in the device tree a follower runs from start to stop.
 * start does not end before it runs, and keeps BOOST off meanwhile. If the
 * node says regulator-always-on, the follower reads the charger's USB power
 * every 50 ms. It turns BOOST off when that comes or has not read for 50 ms,
 * and on while a check reads none, from the boot volume on or a minute after
 * start. It turns the OTG switch on only with BOOST, if it was on before it
 * was turned off for the charger, and leaves it off if USB power shows within
 * a second of that, which may be the switch's own 5 V. BOOST is kept off if
 * the node does not say so, if the device tree cannot be walked, or if no
 * notice of a halt or restart is to be had. It is off in a suspend, and is
 * turned off at stop, halt and restart.
 *
 * A check that is due goes before every other use of the bus. So while
 * POWER_EN3 reads and writes, a BOOST that must be off is off
 * - within 200 ms of USB power that comes after start, even if the status
 *   stops reading with it: two pauses, seven one-byte transfers, 48.16 ms at
 *   100 kHz, a battery read, 16.24 ms, and one of ldoSlot's slots, 13.76 ms.
 *   A codec burst adds nothing, as it ends before the next check is due;
 * - within a second if it came on by itself;
 * - within 0.3 s of POWER_EN3 working again, once a check has seen it fail.
 * A suspend and time that the CPU spends on other work are not counted.
 *
 * What remains: a chip that does not give its name within about a second of
 * start is not written to, and BOOST stays as the firmware left it. While
 * POWER_EN3 ignores writes BOOST stays on. From 2 s after a stop, halt or
 * restart on nothing tries again but powerOff.
 */
static int sBoost = -1;

enum { BOOST_NONE, BOOST_FOLLOWS, BOOST_KEPT_OFF };
enum { SUSPEND_NONE, SUSPEND_ASKED, SUSPEND_HELD, SUSPEND_REFUSED };
enum { FOLLOW_MS = 50, FOLLOW_TRIES = 3, BLIND_MS = 50, LOOK_MS = 700, UNFOLLOW_MS = 2000, PARK_MS = 2000 };
enum { LDO_SLOT_MS = 250, OTG_OWN_MS = 1000, CODEC_WAIT_MS = 1000 };
enum { NAME_TRIES = 20, NAME_RETRY_MS = 50, WALK_TRIES = 4, WALK_RETRY_MS = 10 };
enum { OFF_SETTLE_MS = 300, OFF_TRY_MS = 1000, OFF_RETRY_MS = 15, OFF_CHECK_MS = 100 };
enum { GUARD_GRACE_MS = 120000, GUARD_POLLS = 6, GUARD_AGAIN_MS = 300000, GAUGE_AGE_MS = 40000, HALT_PERCENT_MAX = 50 };
enum { REFUSED_BOOST = 1, REFUSED_UNREAD = 2 };
enum { SLOT_NONE, SLOT_OFF, SLOT_BOOST };
enum { LIMIT_TRIES = 3, LIMIT_RETRY_S = 60 };
#define OCV_POINTS      32

/*
 * The power key. The PMIC's INT pin is the device tree's interrupts line of
 * its interrupt-parent, a GPIO controller's line. Once piegpio publishes
 * that controller, every PMIC interrupt is masked and cleared, INT is set to
 * the polarity the device tree's interrupt type names, the "RK817 Power Key"
 * evdev device is registered, the line's assertion is requested from the
 * controller, and the power key's falling and rising interrupts alone are
 * unmasked. Each assertion is served on a thread call: the key's interrupt
 * bits are read and cleared, PWRON_STS is read after them, KEY_POWER goes
 * down and up as they say, and the line is read again, up to KEY_PASSES
 * times, until INT is released. Every key transfer is made under lock in a
 * slot that ldoSlot gives, as the LDOs' are, two one-byte transfers at most
 * in each; a run waits for slots and makes passes for KEY_RUN_MS at most,
 * KEY_ARM_MS while arming. When no slot comes, a
 * transfer fails or INT stays asserted, the work is tried again KEY_RETRY_MS
 * later, until KEY_BUDGET_MS have passed since the first such try; then the
 * key is masked, its line released and its device removed, and it is armed
 * again KEY_REARM_S later, twice as long each time up to KEY_REARM_MAX_S
 * until it has stayed armed for KEY_REARM_S. When the controller terminates,
 * the same is done without the controller, and a controller published with
 * the same handle is used. A key that is off and still unmasked is masked as
 * the work is tried again, or logged when it cannot be. A falling or rising
 * bit that differs from the key's reported state is reported, both bits
 * together only as a press and release that PWRON_STS missed, and then
 * KEY_POWER follows PWRON_STS, which reads set while the key is up; bits
 * read are kept until a PWRON_STS read reports them. When the key is armed,
 * PWRON_STS is read and STS0 cleared in one slot, and that state is taken
 * without a report. A state evdev already has is not sent again. Edges,
 * controller notices and retries reach the work through sKeySink, so no
 * later retry delays a run already asked for. At halt, restart and stop the
 * key work ends too; at stop the key is masked while BOOST reads off.
 * Without piegpio the PMIC's interrupts are left as they are. A long press
 * still switches the PMIC off by itself.
 */
#define KEY_CONSUMER    "rk817-int"
enum {
	KEY_PASSES = 8, KEY_RUN_MS = 2000, KEY_ARM_MS = 4000, KEY_RETRY_MS = 100, KEY_BUDGET_MS = 5000,
	KEY_REARM_S = 10, KEY_REARM_MAX_S = 600,
};

/*
 * Where edge callbacks go. It is never freed, so a callback that a stopping
 * controller still makes finds it; call is NULL once the key work's thread
 * call is gone, and now says a run was asked for since the work last began.
 * held says a suspend holds the work: an edge then stops the suspend.
 */
static struct {
	IOSimpleLock *lock;
	thread_call_t call;
	bool now, held;
} sKeySink;

struct RK817KeyOp {
	uint8_t reg;
	bool write;
	uint8_t value;
	uint8_t *out;
};

struct RK817Report {
	bool external, installed, charging, full;
	int percent, millivolt, milliamp, remaining;
};

/*
 * The battery as IOPMPowerSource shows it, from what RK817 reports. Its
 * capacities are in mAh, out of the design capacity. The current capacity
 * and the voltage are left out while they are unknown. Once one of its
 * values has changed, updateStatus copies them all to the registry and
 * tells the clients, as IOPMPowerSource's does, but writes no log line for
 * it: on a DEVELOPMENT kernel that line comes with every gauge reading.
 */
class RK817Battery : public IOPMPowerSource
{
	OSDeclareDefaultStructors(RK817Battery);

	unsigned int capacity;
	void forget(const OSSymbol *key);
	static bool publish(void *target, const OSSymbol *key, OSObject *value);

public:
	virtual void updateStatus(void) APPLE_KEXT_OVERRIDE;
	void setDesign(unsigned int milliampHours);
	void report(const struct RK817Report *r);
};

OSDefineMetaClassAndStructors(RK817Battery, IOPMPowerSource);

void
RK817Battery::setDesign(unsigned int milliampHours)
{
	const OSSymbol *key = OSSymbol::withCString(kIOPMPSDesignCapacityKey);
	OSNumber *value = OSNumber::withNumber(milliampHours, 32);
	if (key != NULL && value != NULL) {
		setPSProperty(key, value);
	}
	OSSafeReleaseNULL(key);
	OSSafeReleaseNULL(value);
	capacity = milliampHours;
	setMaxCapacity(milliampHours);
}

void
RK817Battery::forget(const OSSymbol *key)
{
	if (properties->getObject(key) != NULL) {
		properties->removeObject(key);
		removeProperty(key);
		settingsChangedSinceUpdate = true;
	}
}

bool
RK817Battery::publish(void *target, const OSSymbol *key, OSObject *value)
{
	((RK817Battery *)target)->setProperty(key, value);
	return false;
}

void
RK817Battery::updateStatus(void)
{
	if (settingsChangedSinceUpdate) {
		settingsChangedSinceUpdate = false;
		properties->iterateObjects(this, &RK817Battery::publish);
		messageClients(kIOPMMessageBatteryStatusHasChanged);
	}
}

void
RK817Battery::report(const struct RK817Report *r)
{
	setExternalConnected(r->external);
	setExternalChargeCapable(r->external);
	setBatteryInstalled(r->installed);
	setIsCharging(r->charging);
	if (r->percent >= 0) {
		setCurrentCapacity((capacity * (unsigned int)r->percent + 50) / 100);
	} else {
		forget(currentCapacityKey);
	}
	if (r->millivolt > 0) {
		setVoltage((unsigned int)r->millivolt);
	} else {
		forget(voltageKey);
	}
	setAmperage(r->milliamp);
	setTimeRemaining(r->remaining);
	const OSSymbol *key = OSSymbol::withCString(kIOPMFullyChargedKey);
	if (key != NULL) {
		setPSProperty(key, r->full ? kOSBooleanTrue : kOSBooleanFalse);
		key->release();
	}
	updateStatus();
}

class RK817 : public RKRegulators
{
	OSDeclareDefaultStructors(RK817);

	RKI2C *bus;
	uint8_t address;
	IOLock *lock;
	bool stopping;
	const char *ending;
	unsigned threads;
	IONotifier *haltNotifier;
	bool powerOffSet;
	/* BOOST. All but boostRule, which start sets before the follower runs, change under lock. */
	uint8_t boostRule, suspend;
	bool failing, charged, otgWasOn;
	uint64_t checkAt, lookAt, blindUntil, otgOwnUntil;
	int lastUsb;
	uint64_t ldoSlotNext;
	struct RK817CodecSlot codec;
	uint64_t codecBurst;
	struct RK817VoteTable buckVotes;
	IOService *buckClients[RK817_VOTES_MAX];
	uint64_t buckBaselineObserved;
    IORegistryEntry *buckVoteNode;

	bool limited, limitLogged;
	uint8_t limitTries;
	uint64_t limitAgain;

	RK817Battery *battery;
	uint32_t senseMicroOhm, resistanceMicroOhm, designMicroAh;
	uint32_t ocvPoints, ocvMicroVolt[OCV_POINTS], ocvPercent[OCV_POINTS];
	int smoothedCharge, smoothedCurrent;
	bool currentSeeded, gaugeLogged;
	uint64_t gaugeUntil, guardFrom, guardAgain;
	unsigned guardLow;
	uint8_t ldoVsel[LDOS];
	uint16_t ldoOn, ldoKnown;
	uint8_t ldoRefused[LDOS];

	IONotifier *keyNotifier, *keyGoneNotifier;
	IOService *keyController, *keyPending;
	thread_call_t keyCall;
	struct evdev_dev *keyDev;
	uint8_t keyCells[12];
	bool keyActiveLow, keyDetach, keyArmed, keyLine, keyTouched, keyFailed, keyDown;
	bool keyMaskGiven, keyFresh, keyShown;
	uint8_t keyBits;
	uint64_t keyGiveUp, keyRearmAt, keyRunEnd, keyArmedAt;
	unsigned keyRearmS;
	bool rtcSet;
	uint8_t rtcIntOff;
	bool sleepSet;
	uint16_t sleepOff;
	bool pmicArmed, pmicTouched, cpuCut, alarmOn;
	uint8_t cpuAddr, cpuSleepReg, sysCfg3Saved;
	int cpuVsel;
	IOLock *rtcLock;
	bool boostSuspend(bool entering);
	void keyHold(bool held);
	bool park(void);
	uint8_t intMask(void);

	IOReturn read(uint8_t reg, uint8_t *value);
	IOReturn write(uint8_t reg, uint8_t value);
	void keyStart(IOService *provider);
	void keyQuiesce(void);
	void keyFinish(void);
	int keyRun(const struct RK817KeyOp *ops, unsigned n);
	int runOps(const struct RK817KeyOp *ops, unsigned n, uint64_t end);
	int rtcService(void);
	static long rtcHandler(void *arg);
	void sleepPolicy(IORegistryEntry *regulators);
	bool pmicSleep(bool entering);
	void findCpuRegulator(IORegistryEntry *provider);
	int cpuSleepVsel(int value);
	static bool pmicSleepHandler(void *arg, bool entering);

public:
	bool rtcRead(uint64_t *secs);
	bool rtcAlarm(uint32_t in);

private:
	bool rtcReadLocked(uint64_t *secs);
	bool rtcAlarmLocked(uint32_t in);
	int keyArm(void);
	int keyService(void);
	void keyReport(bool down);
	void keyEvents(uint8_t key, bool pressed);
	void keyDrop(const char *why, bool gone);
	void keyMask(void);
	void keyLater(void);
	void keyKick(void);
	void keyAt(uint64_t deadline);
	bool keyEnding(void);
	bool keyExpired(void);
	static bool keyPublished(void *target, void *refCon, IOService *service, IONotifier *notifier);
	static bool keyTerminated(void *target, void *refCon, IOService *service, IONotifier *notifier);
	static void keyEdge(void *refcon, uint32_t line, bool rising);
	static void keyWork(thread_call_param_t p0, thread_call_param_t p1);
	unsigned ldo(IORegistryEntry *node);
	bool isBuck2(IORegistryEntry *node);
	IOReturn readBuck2(uint32_t *microvolt);
	IOReturn voteBuck2(IORegistryEntry *node, const struct PieRegulatorVoteRequest *request,
	    IOService *client, struct PieRegulatorVoteResult *result);
	bool boostOff(void) const;
	bool checkDue(void) const;
	int ldoSlot(uint64_t end = 0);
	bool readLDOs(void);
	bool readLDO(unsigned n);
	bool firstRefusal(unsigned n, uint8_t why);
	void logLDOs(bool tried);
	int readBoost(void);
	int usbPower(uint64_t until);
	int checkPower(void);
	bool turnOff(const char *why, bool charger = false);
	void turnOn(void);
	void check(bool booted);
	void unfollow(void);
	void startFollower(void);
	bool startThread(void (*fn)(void *, wait_result_t), const char *name);
	bool pause(uint32_t ms);
	void followPause(uint32_t ms);
	IOReturn pollRead(uint8_t reg, uint8_t *data, uint32_t length);
	IOReturn pollLimit(uint8_t *was, uint8_t *want);
	IOReturn codecRegisters(struct PieRK817CodecRequest *request);
	void threadDone(void);
	void endThreads(const char *why);
	static void follow(void *arg, wait_result_t wr);
	static IOReturn haltRestart(void *target, void *refCon, UInt32 messageType, IOService *provider, void *argument,
	    vm_size_t size);
	bool powerOff(void);
	static bool powerOffHandler(void *arg);

	void setInputLimit(void);
	IOReturn writeLimit(uint8_t *was, uint8_t *want);
	void keepInputLimit(bool external);
	bool batteryFound(IOService *provider);
	int ocvCharge(int millivolt);
	void batteryStart(void);
	bool batteryPoll(bool gauge);
	void guard(bool polled);
	static void batteryThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *node, void *microvolt,
	    void *reserved1, void *reserved2) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setVoltage(IORegistryEntry *node, uint32_t microvolt) APPLE_KEXT_OVERRIDE;
	virtual IOReturn getVoltage(IORegistryEntry *node, uint32_t *microvolt) APPLE_KEXT_OVERRIDE;
};

#define super RKRegulators
OSDefineMetaClassAndStructors(RK817, RKRegulators);

IOReturn
RK817::read(uint8_t reg, uint8_t *value)
{
	return bus->readRegisters(address, reg, value, 1);
}

IOReturn
RK817::write(uint8_t reg, uint8_t value)
{
	return bus->writeRegisters(address, reg, &value, 1);
}

void
RK817::keyStart(IOService *provider)
{
	OSData *parent = OSDynamicCast(OSData, provider->getProperty("interrupt-parent"));
	OSData *irq = OSDynamicCast(OSData, provider->getProperty("interrupts"));
	if (parent == NULL || parent->getLength() != 4 || irq == NULL || irq->getLength() < 8) {
		IOLog("RK817: no interrupt line; no power key\n");
		return;
	}
	uint32_t phandle = OSReadLittleInt32(parent->getBytesNoCopy(), 0);
	uint32_t line = OSReadLittleInt32(irq->getBytesNoCopy(), 0), type = OSReadLittleInt32(irq->getBytesNoCopy(), 4);
	keyActiveLow = type == 2 || type == 8;
	OSWriteBigInt32(keyCells, 0, phandle);
	OSWriteBigInt32(keyCells, 4, line);
	OSWriteBigInt32(keyCells, 8, keyActiveLow ? 1 : 0);
	thread_call_t call = thread_call_allocate_with_options(&RK817::keyWork, this, THREAD_CALL_PRIORITY_KERNEL,
	    THREAD_CALL_OPTIONS_ONCE);
	IOLockLock(lock);
	keyCall = call;
	IOLockUnlock(lock);
	if (sKeySink.lock == NULL) {
		sKeySink.lock = IOSimpleLockAlloc();
	}
	if (sKeySink.lock == NULL) {
		IOLog("RK817: no lock for the power key; no power key\n");
		return;
	}
	IOSimpleLockLock(sKeySink.lock);
	sKeySink.call = keyCall;
	IOSimpleLockUnlock(sKeySink.lock);
	const OSSymbol *key = OSSymbol::withCStringNoCopy(kPieGPIOPHandleKey);
	OSNumber *value = OSNumber::withNumber(phandle, 32);
	OSDictionary *match = key != NULL && value != NULL ? IOService::propertyMatching(key, value) : NULL;
	IONotifier *gone = NULL, *published = NULL;
	if (keyCall != NULL && match != NULL) {
		gone = addMatchingNotification(gIOTerminatedNotification, match, &RK817::keyTerminated, this);
		if (gone != NULL) {
			published = addMatchingNotification(gIOFirstPublishNotification, match, &RK817::keyPublished, this);
		}
	}
	IOLockLock(lock);
	keyGoneNotifier = gone;
	keyNotifier = published;
	IOLockUnlock(lock);
	OSSafeReleaseNULL(match);
	OSSafeReleaseNULL(value);
	OSSafeReleaseNULL(key);
	if (published == NULL) {
		IOLog("RK817: cannot wait for GPIO controller %u; no power key\n", phandle);
	}
}

bool
RK817::keyPublished(void *target, void *refCon, IOService *service, IONotifier *notifier)
{
	RK817 *me = (RK817 *)target;
	IOLockLock(me->lock);
	if (!me->stopping && !service->isInactive()) {
		if (me->keyController == NULL) {
			service->retain();
			me->keyController = service;
			me->keyFresh = true;
			me->keyKick();
		} else if (me->keyController != service && me->keyPending == NULL) {
			service->retain();
			me->keyPending = service;
		}
	}
	IOLockUnlock(me->lock);
	return true;
}

bool
RK817::keyTerminated(void *target, void *refCon, IOService *service, IONotifier *notifier)
{
	RK817 *me = (RK817 *)target;
	IOLockLock(me->lock);
	if (service == me->keyController) {
		me->keyDetach = true;
		me->keyKick();
	} else if (service == me->keyPending) {
		me->keyPending->release();
		me->keyPending = NULL;
	}
	IOLockUnlock(me->lock);
	return true;
}

void
RK817::keyEdge(void *refcon, uint32_t line, bool rising)
{
	if (rising) {
		IOSimpleLockLock(sKeySink.lock);
		if (sKeySink.held) {
			sKeySink.now = true;
			rpi_suspend_wake();
		} else if (sKeySink.call != NULL) {
			sKeySink.now = true;
			thread_call_enter(sKeySink.call);
		}
		IOSimpleLockUnlock(sKeySink.lock);
	}
}

/*
 * The ops in order, two at most in each of ldoSlot's slots. 1 when all were
 * made, 0 when no slot came or the driver is stopping, -1 when a transfer
 * failed.
 */
int
RK817::keyRun(const struct RK817KeyOp *ops, unsigned n)
{
	return runOps(ops, n, keyRunEnd);
}

int
RK817::runOps(const struct RK817KeyOp *ops, unsigned n, uint64_t end)
{
	unsigned i = 0;
	while (i < n) {
		IOLockLock(lock);
		if (ldoSlot(end) == SLOT_NONE) {
			IOLockUnlock(lock);
			return 0;
		}
		unsigned last = n - i < 2 ? n : i + 2;
		for (; i < last; i++) {
			IOReturn ret = ops[i].write ? write(ops[i].reg, ops[i].value) : read(ops[i].reg, ops[i].out);
			if (ret != kIOReturnSuccess) {
				IOLockUnlock(lock);
				return -1;
			}
		}
		IOLockUnlock(lock);
	}
	return 1;
}

void
RK817::keyWork(thread_call_param_t p0, thread_call_param_t p1)
{
	RK817 *me = (RK817 *)p0;
	IOSimpleLockLock(sKeySink.lock);
	bool held = sKeySink.held;
	if (!held) {
		sKeySink.now = false;
	}
	IOSimpleLockUnlock(sKeySink.lock);
	IOLockLock(me->lock);
	bool stop = me->stopping || held, detach = me->keyDetach, bound = me->keyController != NULL;
	if (me->keyFresh && !detach) {
		me->keyFresh = false;
		me->keyFailed = false;
		me->keyGiveUp = 0;
		me->keyRearmS = 0;
	}
	IOLockUnlock(me->lock);
	if (stop) {
		return;
	}
	clock_interval_to_deadline(me->keyArmed ? KEY_RUN_MS : KEY_ARM_MS, kMillisecondScale, &me->keyRunEnd);
	if (me->keyGiveUp != 0 && me->keyGiveUp < me->keyRunEnd) {
		me->keyRunEnd = me->keyGiveUp;
	}
	if (detach) {
		me->keyDrop("its GPIO controller has gone", true);
		return;
	}
	if (!bound) {
		if (me->keyTouched && !me->keyArmed && !me->keyMaskGiven) {
			me->keyMask();
		}
		return;
	}
	if (me->keyFailed) {
		if (me->keyTouched && !me->keyMaskGiven) {
			me->keyMask();
			if (me->keyTouched && !me->keyMaskGiven) {
				return;
			}
		}
		if (mach_absolute_time() < me->keyRearmAt) {
			me->keyAt(me->keyRearmAt);
			return;
		}
		me->keyFailed = false;
		me->keyMaskGiven = false;
		me->keyGiveUp = 0;
		IOLog("RK817: power key: arming again\n");
	}
	int r = me->keyArmed ? me->keyService() : me->keyArm();
	if (r == 1) {
		me->keyGiveUp = 0;
		if (me->keyRearmS != 0 && mach_absolute_time() >= me->keyArmedAt) {
			me->keyRearmS = 0;
		}
		return;
	}
	if (me->keyEnding()) {
		return;
	}
	if (me->keyExpired()) {
		me->keyDrop(r < 0 ? "a transfer or request failed" : "its interrupt was not served", false);
	} else {
		me->keyLater();
	}
}

bool
RK817::keyEnding(void)
{
	IOLockLock(lock);
	bool ending = stopping;
	IOLockUnlock(lock);
	return ending;
}

/* A run now, remembered until the work begins, so that keyAt cannot put it off. */
void
RK817::keyKick(void)
{
	IOSimpleLockLock(sKeySink.lock);
	sKeySink.now = true;
	thread_call_enter(keyCall);
	IOSimpleLockUnlock(sKeySink.lock);
}

/* A run at deadline, unless one has been asked for since the work began. */
void
RK817::keyAt(uint64_t deadline)
{
	IOSimpleLockLock(sKeySink.lock);
	if (!sKeySink.now) {
		thread_call_enter_delayed(keyCall, deadline);
	}
	IOSimpleLockUnlock(sKeySink.lock);
}

bool
RK817::keyExpired(void)
{
	if (keyGiveUp == 0) {
		clock_interval_to_deadline(KEY_BUDGET_MS, kMillisecondScale, &keyGiveUp);
		return false;
	}
	return mach_absolute_time() >= keyGiveUp;
}

void
RK817::keyLater(void)
{
	uint64_t deadline;
	clock_interval_to_deadline(KEY_RETRY_MS, kMillisecondScale, &deadline);
	keyAt(deadline);
}

/* The key's interrupts masked after the key has gone off, tried again as the work is, then given up and logged. */
void
RK817::keyMask(void)
{
	struct RK817KeyOp mask = { PMIC_INT_MSK0, true, 0xff, NULL };
	int r = keyRun(&mask, 1);
	if (r == 1) {
		keyTouched = false;
		keyGiveUp = 0;
		IOLog("RK817: power key masked\n");
	} else if (keyEnding()) {
		return;
	} else if (keyExpired()) {
		keyGiveUp = 0;
		keyMaskGiven = true;
		IOLog("RK817: cannot mask the power key\n");
	} else {
		keyLater();
	}
}

int
RK817::keyArm(void)
{
	if (keyController == NULL) {
		return 0;
	}
	uint8_t sts0 = 0, sts1 = 0, sts2 = 0, cfg = 0, sys = 0;
	struct RK817KeyOp quiet[] = {
		{ PMIC_INT_STS0, false, 0, &sts0 }, { PMIC_INT_STS1, false, 0, &sts1 },
		{ PMIC_INT_MSK0, true, 0xff, NULL }, { PMIC_INT_MSK1, true, 0xff, NULL },
		{ PMIC_INT_MSK2, true, 0xff, NULL }, { PMIC_INT_STS1, true, 0xff, NULL },
		{ PMIC_SYS_STS, false, 0, &sys }, { PMIC_INT_STS0, true, 0xff, NULL },
		{ PMIC_INT_STS2, true, 0xff, NULL }, { PMIC_INT_STS2, false, 0, &sts2 },
		{ PMIC_GPIO_INT_CONFIG, false, 0, &cfg },
	};
	keyTouched = true;
	int r = keyRun(quiet, 11);
	if (r != 1) {
		return r;
	}
	struct RK817KeyOp polarity = {
		PMIC_GPIO_INT_CONFIG, true, (uint8_t)(keyActiveLow ? cfg & ~INT_POL_HIGH : cfg | INT_POL_HIGH), NULL,
	};
	if ((r = keyRun(&polarity, 1)) != 1) {
		return r;
	}
	if (keyDev == NULL) {
		keyShown = false;
		keyDev = evdev_alloc();
		if (keyDev == NULL) {
			return -1;
		}
		evdev_set_name(keyDev, "RK817 Power Key");
		evdev_set_phys(keyDev, "rk817");
		evdev_set_id(keyDev, BUS_I2C, 0, 0, 0);
		evdev_support_event(keyDev, EV_SYN);
		evdev_support_event(keyDev, EV_KEY);
		evdev_support_key(keyDev, KEY_POWER);
		if (evdev_register(keyDev) != 0) {
			evdev_free(keyDev);
			keyDev = NULL;
			return -1;
		}
	}
	if (!keyLine) {
		PieGPIOKernelEdges e = {
			.line = OSReadBigInt32(keyCells, 4), .activeLow = keyActiveLow, .rising = true, .falling = false,
			.consumer = KEY_CONSUMER, .fn = &RK817::keyEdge, .refcon = this,
		};
		if (PieGPIOCall(keyController, kPieGPIORequestEdges, &e, NULL, NULL) != kIOReturnSuccess) {
			return -1;
		}
		keyLine = true;
	}
	IOLockLock(rtcLock);
	keyArmed = true;
	struct RK817KeyOp unmask = { PMIC_INT_MSK0, true, intMask(), NULL };
	if ((r = keyRun(&unmask, 1)) != 1) {
		keyArmed = false;
	}
	IOLockUnlock(rtcLock);
	if (r != 1) {
		return r;
	}
	clock_interval_to_deadline(KEY_REARM_S, kSecondScale, &keyArmedAt);
	keyBits = 0;
	keyDown = (sys & SYS_STS_PWRON_UP) == 0;
	IOLog("RK817: power key on GPIO line %u; INT_POL was %u, INT_STS 0x%02x 0x%02x\n", OSReadBigInt32(keyCells, 4),
	    (cfg & INT_POL_HIGH) != 0, sts0, sts1);
	return keyService();
}

void
RK817::keyReport(bool down)
{
	keyDown = down;
	if (down != keyShown) {
		evdev_push_key(keyDev, KEY_POWER, down);
		evdev_sync(keyDev);
		keyShown = down;
	}
}

void
RK817::keyEvents(uint8_t key, bool pressed)
{
	bool fall = (key & INT_PWRON_FALL) != 0, rise = (key & INT_PWRON_RISE) != 0;
	if (fall && rise) {
		if (keyDown == pressed) {
			keyReport(!keyDown);
			keyReport(!keyDown);
		}
	} else if (fall && !keyDown) {
		keyReport(true);
	} else if (rise && keyDown) {
		keyReport(false);
	}
	if (keyDown != pressed) {
		keyReport(pressed);
	}
}

int
RK817::keyService(void)
{
	for (unsigned pass = 0; pass < KEY_PASSES && mach_absolute_time() < keyRunEnd; pass++) {
		uint8_t sts = 0, sys = 0;
		struct RK817KeyOp status = { PMIC_INT_STS0, false, 0, &sts };
		int r = keyRun(&status, 1);
		if (r != 1) {
			return r;
		}
		if ((sts & INT_RTC_ALARM) && (r = rtcService()) != 1) {
			return r;
		}
		uint8_t key = sts & (INT_PWRON_FALL | INT_PWRON_RISE);
		keyBits |= key;
		struct RK817KeyOp after[] = { { PMIC_INT_STS0, true, key, NULL }, { PMIC_SYS_STS, false, 0, &sys } };
		if ((r = key != 0 ? keyRun(after, 2) : keyRun(&after[1], 1)) != 1) {
			return r;
		}
		keyEvents(keyBits, (sys & SYS_STS_PWRON_UP) == 0);
		keyBits = 0;
		uint32_t pin = 0;
		if (PieGPIOCall(keyController, kPieGPIOGetValue, (void *)(uintptr_t)OSReadBigInt32(keyCells, 4), &pin,
		    NULL) != kIOReturnSuccess) {
			return 0;
		}
		if ((pin != 0) == keyActiveLow) {
			return 1;
		}
	}
	return 0;
}

/*
 * The RTC, in 24-hour BCD from 2000. A read latches the time into the
 * shadowed registers with a rising GET_TIME and reads them there. The
 * alarm interrupt shares INT with the power key; it is served on the key
 * work, which clears it and turns the alarm off.
 */
static const uint8_t kMonthDays[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

static bool
leapYear(unsigned y)
{
	return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
}

static unsigned
monthDays(unsigned y, unsigned m)
{
	return kMonthDays[m - 1] + (m == 2 && leapYear(y) ? 1 : 0);
}

static unsigned
fromBCD(uint8_t v)
{
	return (v >> 4) * 10 + (v & 0xf);
}

static uint8_t
toBCD(unsigned v)
{
	return (uint8_t)((v / 10) << 4 | (v % 10));
}

/* PMIC_INT_MSK0 for the key and the RTC alarm, with rtcLock held: all masked while the key is off. */
uint8_t
RK817::intMask(void)
{
	if (!keyArmed) {
		return 0xff;
	}
	return (uint8_t)~(INT_PWRON_FALL | INT_PWRON_RISE | (alarmOn ? INT_RTC_ALARM : 0));
}

int
RK817::rtcService(void)
{
	IOLockLock(rtcLock);
	uint8_t status = 0;
	struct RK817KeyOp get = { RTC_STATUS, false, 0, &status };
	int r = keyRun(&get, 1);
	bool fired = r == 1 && (status & RTC_STATUS_ALARM);
	if (fired) {
		alarmOn = false;
		struct RK817KeyOp clear[] = {
			{ RTC_INT, true, rtcIntOff, NULL },
			{ PMIC_INT_MSK0, true, intMask(), NULL },
			{ PMIC_INT_STS0, true, INT_RTC_ALARM, NULL }, { RTC_STATUS, true, RTC_STATUS_ALARM, NULL },
		};
		r = keyRun(clear, 4);
	} else if (r == 1) {
		struct RK817KeyOp ack = { PMIC_INT_STS0, true, INT_RTC_ALARM, NULL };
		r = keyRun(&ack, 1);
	}
	IOLockUnlock(rtcLock);
	if (r == 1 && fired) {
		IOLog("RK817: RTC alarm\n");
	}
	return r;
}

bool
RK817::rtcRead(uint64_t *secs)
{
	IOLockLock(rtcLock);
	bool ok = rtcReadLocked(secs);
	IOLockUnlock(rtcLock);
	return ok;
}

bool
RK817::rtcReadLocked(uint64_t *secs)
{
	uint64_t end;
	clock_interval_to_deadline(RTC_RUN_MS, kMillisecondScale, &end);
	uint8_t ctrl = 0, status = 0;
	struct RK817KeyOp first[] = { { RTC_CTRL, false, 0, &ctrl }, { RTC_STATUS, false, 0, &status } };
	if (runOps(first, 2, end) != 1) {
		return false;
	}
	if ((ctrl & (RTC_CTRL_STOP | RTC_CTRL_AMPM)) != 0 || (status & RTC_STATUS_RUN) == 0) {
		IOLog("RK817: RTC not running in 24-hour mode, control 0x%02x status 0x%02x\n", ctrl, status);
		return false;
	}
	uint8_t t[6] = { 0 };
	uint8_t base = ctrl & ~(RTC_CTRL_GET_TIME | RTC_CTRL_READ_SEL);
	struct RK817KeyOp ops[] = {
		{ RTC_CTRL, true, (uint8_t)(base | RTC_CTRL_READ_SEL), NULL },
		{ RTC_CTRL, true, (uint8_t)(base | RTC_CTRL_READ_SEL | RTC_CTRL_GET_TIME), NULL },
		{ RTC_SECONDS, false, 0, &t[0] }, { RTC_SECONDS + 1, false, 0, &t[1] }, { RTC_SECONDS + 2, false, 0, &t[2] },
		{ RTC_SECONDS + 3, false, 0, &t[3] }, { RTC_SECONDS + 4, false, 0, &t[4] }, { RTC_SECONDS + 5, false, 0, &t[5] },
		{ RTC_CTRL, true, base, NULL },
	};
	if (runOps(ops, 9, end) != 1) {
		return false;
	}
	unsigned sec = fromBCD(t[0] & 0x7f), min = fromBCD(t[1] & 0x7f), hour = fromBCD(t[2] & 0x3f);
	unsigned day = fromBCD(t[3] & 0x3f), month = fromBCD(t[4] & 0x1f), year = 2000 + fromBCD(t[5]);
	if (sec > 59 || min > 59 || hour > 23 || month < 1 || month > 12 || day < 1 || day > monthDays(year, month)) {
		IOLog("RK817: RTC reads %02x %02x %02x %02x %02x %02x\n", t[5], t[4], t[3], t[2], t[1], t[0]);
		return false;
	}
	uint64_t days = 0;
	for (unsigned y = 1970; y < year; y++) {
		days += leapYear(y) ? 366 : 365;
	}
	for (unsigned m = 1; m < month; m++) {
		days += monthDays(year, m);
	}
	days += day - 1;
	*secs = ((days * 24 + hour) * 60 + min) * 60 + sec;
	return true;
}

bool
RK817::rtcAlarm(uint32_t in)
{
	IOLockLock(rtcLock);
	bool ok = rtcAlarmLocked(in);
	IOLockUnlock(rtcLock);
	return ok;
}

bool
RK817::rtcAlarmLocked(uint32_t in)
{
	uint64_t end, now;
	clock_interval_to_deadline(RTC_RUN_MS, kMillisecondScale, &end);
	uint8_t intr = 0;
	struct RK817KeyOp get = { RTC_INT, false, 0, &intr };
	if (runOps(&get, 1, end) != 1) {
		return false;
	}
	rtcIntOff = intr & ~RTC_INT_ALARM_EN;
	if (in == 0) {
		alarmOn = false;
		struct RK817KeyOp off[] = {
			{ RTC_INT, true, rtcIntOff, NULL }, { RTC_STATUS, true, RTC_STATUS_ALARM, NULL },
			{ PMIC_INT_MSK0, true, intMask(), NULL },
		};
		return runOps(off, 3, end) == 1;
	}
	if (!keyArmed || !rtcReadLocked(&now)) {
		return false;
	}
	uint64_t at = now + in, days = at / 86400, rest = at % 86400;
	unsigned year = 1970, month = 1;
	while (days >= (leapYear(year) ? 366U : 365U)) {
		days -= leapYear(year) ? 366 : 365;
		year++;
	}
	while (days >= monthDays(year, month)) {
		days -= monthDays(year, month);
		month++;
	}
	if (year < 2000 || year > 2099) {
		return false;
	}
	clock_interval_to_deadline(RTC_RUN_MS, kMillisecondScale, &end);
	alarmOn = true;
	struct RK817KeyOp ops[] = {
		{ RTC_INT, true, rtcIntOff, NULL }, { RTC_STATUS, true, RTC_STATUS_ALARM, NULL },
		{ PMIC_INT_STS0, true, INT_RTC_ALARM, NULL },
		{ RTC_ALARM_SECONDS, true, toBCD((unsigned)(rest % 60)), NULL },
		{ RTC_ALARM_SECONDS + 1, true, toBCD((unsigned)(rest / 60 % 60)), NULL },
		{ RTC_ALARM_SECONDS + 2, true, toBCD((unsigned)(rest / 3600)), NULL },
		{ RTC_ALARM_SECONDS + 3, true, toBCD((unsigned)days + 1), NULL },
		{ RTC_ALARM_SECONDS + 4, true, toBCD(month), NULL },
		{ RTC_ALARM_SECONDS + 5, true, toBCD(year - 2000), NULL },
		{ RTC_INT, true, (uint8_t)(rtcIntOff | RTC_INT_ALARM_EN), NULL },
		{ PMIC_INT_MSK0, true, intMask(), NULL },
	};
	if (runOps(ops, 11, end) != 1) {
		return false;
	}
	IOLog("RK817: RTC alarm at %llu, now %llu\n", at, now);
	return true;
}

long
RK817::rtcHandler(void *arg)
{
	uint64_t secs;
	return ((RK817 *)arg)->rtcRead(&secs) ? (long)secs : 0;
}

/*
 * The PMIC's sleep mode for a suspend. The SoC drives the SLEEP pin while it
 * is suspended; with SLP_FUN at sleep, the PMIC then holds each rail as its
 * SLP_EN bit and SLP_VSEL say. Rails are numbered 0-3 for BUCK1-4 and 4-12
 * for LDO1-9. A rail goes off in sleep only when its device tree node says
 * regulator-off-in-suspend and it is none of the rails this kernel needs
 * through a suspend: the logic domain, which the firmware keeps powered,
 * the SD card's I/O, the 1.8 V I/O rail and the PHYs' 0.9 V supply. Every
 * other rail keeps its running state and voltage. BOOST is off in sleep.
 * SLP_FUN is set last and cleared first.
 */
static const char *const kSleepKeep[] = { "vdd_logic", "vccio_sd", "vcc_1v8", "vdda_0v9" };

void
RK817::sleepPolicy(IORegistryEntry *regulators)
{
	sleepOff = 0;
	for (unsigned r = 0; r < RAILS && regulators != NULL; r++) {
		char name[12];
		snprintf(name, sizeof(name), r < 4 ? "DCDC_REG%u" : "LDO_REG%u", r < 4 ? r + 1 : r - 3);
		IORegistryEntry *node = RKChildNamed(regulators, name);
		IORegistryEntry *mem = node != NULL ? RKChildNamed(node, "regulator-state-mem") : NULL;
		OSData *label = node != NULL ? OSDynamicCast(OSData, node->getProperty("regulator-name")) : NULL;
		bool off = mem != NULL && mem->getProperty("regulator-off-in-suspend") != NULL;
		for (unsigned k = 0; off && label != NULL && k < sizeof(kSleepKeep) / sizeof(kSleepKeep[0]); k++) {
			if (strncmp((const char *)label->getBytesNoCopy(), kSleepKeep[k], label->getLength()) == 0) {
				off = false;
			}
		}
		if (off) {
			sleepOff |= (uint16_t)(1U << r);
		}
		OSSafeReleaseNULL(mem);
		OSSafeReleaseNULL(node);
	}
	IOLog("RK817: rails off in sleep 0x%04x\n", sleepOff);
}

bool
RK817::pmicSleep(bool entering)
{
	if (!entering && !pmicTouched) {
		return true;
	}
	uint64_t end;
	clock_interval_to_deadline(SLEEP_RUN_MS, kMillisecondScale, &end);
	uint8_t cfg = 0;
	struct RK817KeyOp getCfg = { PMIC_SYS_CFG3, false, 0, &cfg };
	if (runOps(&getCfg, 1, end) != 1) {
		return false;
	}
	uint8_t slpBits = SYS_CFG3_SLP_FUN | SYS_CFG3_SLP_POL;
	if (!entering) {
		uint8_t back = (uint8_t)((cfg & SYS_CFG3_KEEP & ~slpBits) | (sysCfg3Saved & slpBits));
		struct RK817KeyOp put = { PMIC_SYS_CFG3, true, back, NULL };
		if (runOps(&put, 1, end) != 1) {
			return false;
		}
		pmicTouched = false;
		return true;
	}
	if (!pmicTouched) {
		sysCfg3Saved = cfg;
	}
	uint8_t en[4] = { 0 };
	struct RK817KeyOp getEn[] = {
		{ PMIC_POWER_EN0, false, 0, &en[0] }, { PMIC_POWER_EN1, false, 0, &en[1] },
		{ (uint8_t)(PMIC_POWER_EN1 + 1), false, 0, &en[2] }, { PMIC_POWER_EN3, false, 0, &en[3] },
	};
	if (runOps(getEn, 4, end) != 1) {
		return false;
	}
	uint16_t running = (uint16_t)((en[0] & 0xf) | (en[1] & 0xf) << 4 | (en[2] & 0xf) << 8 | (en[3] & 1) << 12);
	uint16_t kept = running & ~sleepOff;
	for (unsigned r = 0; r < RAILS; r++) {
		if (!(kept & (1U << r))) {
			continue;
		}
		uint8_t on_reg = r < 4 ? (uint8_t)(PMIC_BUCK1_ON_VSEL + 3 * r) : (uint8_t)(PMIC_LDO1_ON_VSEL + 2 * (r - 4));
		uint8_t on = 0, slp = 0;
		struct RK817KeyOp get[] = { { on_reg, false, 0, &on }, { (uint8_t)(on_reg + 1), false, 0, &slp } };
		if (runOps(get, 2, end) != 1) {
			return false;
		}
		uint8_t want = (uint8_t)((slp & 0x80) | (on & 0x7f));
		if (want != slp) {
			struct RK817KeyOp put = { (uint8_t)(on_reg + 1), true, want, NULL };
			if (runOps(&put, 1, end) != 1) {
				return false;
			}
		}
	}
	uint8_t slp0 = (uint8_t)((kept & 0xf) | ((kept >> 12) & 1 ? SLP_EN0_LDO9 : 0));
	uint8_t slp1 = (uint8_t)((kept >> 4) & 0xff);
	uint8_t cfgSleep = (uint8_t)((cfg & SYS_CFG3_KEEP & ~slpBits) | SYS_CFG3_SLP_POL | SYS_CFG3_SLP_FUN_SLEEP);
	uint8_t back0 = 0, back1 = 0, back3 = 0;
	struct RK817KeyOp set[] = {
		{ PMIC_POWER_SLP_EN0, true, slp0, NULL }, { PMIC_POWER_SLP_EN1, true, slp1, NULL },
		{ PMIC_POWER_SLP_EN0, false, 0, &back0 }, { PMIC_POWER_SLP_EN1, false, 0, &back1 },
		{ PMIC_SYS_CFG3, true, cfgSleep, NULL }, { PMIC_SYS_CFG3, false, 0, &back3 },
	};
	pmicTouched = true;
	if (runOps(set, 6, end) != 1 || (back0 & 0x7f) != slp0 || back1 != slp1 ||
	    (back3 & slpBits) != (cfgSleep & slpBits)) {
		return false;
	}
	IOLog("RK817: sleep mode: running 0x%04x, SLP_EN 0x%02x 0x%02x, SYS_CFG3 0x%02x\n", running, back0, back1,
	    back3);
	return true;
}

enum { CPU_VSEL_EN = 0x80 };

/*
 * The CPU's regulator, a FAN53555 or one like it on the PMIC's bus, when its
 * device tree node has fcs,suspend-voltage-selector, the VSEL register the
 * SoC's sleep pin selects, and says regulator-off-in-suspend.
 */
void
RK817::findCpuRegulator(IORegistryEntry *provider)
{
	static const char *const compatible[] = { "fcs,fan53555", "silergy,syr827", "silergy,syr828" };
	cpuAddr = 0;
	IORegistryEntry *parent = provider->copyParentEntry(gIODTPlane);
	OSIterator *it = parent != NULL ? parent->getChildIterator(gIODTPlane) : NULL;
	for (OSObject *o; it != NULL && cpuAddr == 0 && (o = it->getNextObject()) != NULL;) {
		IORegistryEntry *c = OSDynamicCast(IORegistryEntry, o);
		OSData *compat = c != NULL ? OSDynamicCast(OSData, c->getProperty("compatible")) : NULL;
		OSData *reg = c != NULL ? OSDynamicCast(OSData, c->getProperty("pieboot,bus-reg")) : NULL;
		OSData *sel = c != NULL ? OSDynamicCast(OSData, c->getProperty("fcs,suspend-voltage-selector")) : NULL;
		if (compat == NULL || reg == NULL || reg->getLength() < 16 || sel == NULL || sel->getLength() != 4) {
			continue;
		}
		bool match = false;
		for (unsigned k = 0; !match && k < sizeof(compatible) / sizeof(compatible[0]); k++) {
			match = strncmp((const char *)compat->getBytesNoCopy(), compatible[k], compat->getLength()) == 0;
		}
		IORegistryEntry *mem = match ? RKChildNamed(c, "regulator-state-mem") : NULL;
		uint64_t a = *(const uint64_t *)reg->getBytesNoCopy();
		uint32_t v = OSSwapBigToHostInt32(*(const uint32_t *)sel->getBytesNoCopy());
		if (mem != NULL && mem->getProperty("regulator-off-in-suspend") != NULL && a > 0 && a <= 0x7f && v <= 1) {
			cpuAddr = (uint8_t)a;
			cpuSleepReg = (uint8_t)v;
		}
		OSSafeReleaseNULL(mem);
	}
	OSSafeReleaseNULL(it);
	OSSafeReleaseNULL(parent);
	if (cpuAddr != 0) {
		IOLog("RK817: vdd_cpu at 0x%02x off in sleep, VSEL%u\n", cpuAddr, cpuSleepReg);
	}
}

/* The CPU regulator's sleep VSEL register: read when value is negative, else written. The value, or -1. */
int
RK817::cpuSleepVsel(int value)
{
	uint8_t v = (uint8_t)value;
	uint64_t end;
	clock_interval_to_deadline(SLEEP_RUN_MS, kMillisecondScale, &end);
	IOLockLock(lock);
	IOReturn ret = kIOReturnNotReady;
	if (ldoSlot(end) != SLOT_NONE) {
		ret = value >= 0 ? bus->writeRegisters(cpuAddr, cpuSleepReg, &v, 1) :
		    bus->readRegisters(cpuAddr, cpuSleepReg, &v, 1);
	}
	IOLockUnlock(lock);
	if (ret != kIOReturnSuccess) {
		IOLog("RK817: vdd_cpu VSEL%u failed\n", cpuSleepReg);
		return -1;
	}
	return v;
}

/*
 * A suspend: the key work held, so the key and the RTC alarm stay armed,
 * BOOST off and the follower held, the PMIC's sleep mode set and the CPU
 * regulator's sleep VSEL off, all put back after the wake. No suspend while
 * the key is off, since its interrupt is then masked with the alarm's, or
 * while a key or alarm edge waits for the work, or if BOOST does not read
 * off. Codec requests are refused from its start until BOOST has read off
 * for it, and served from then on. Without a BOOST to switch they are served
 * throughout. Only the RG353V registers this.
 */
bool
RK817::boostSuspend(bool entering)
{
	if (entering) {
		IOLockLock(lock);
		RK817CodecSuspend(&codec, boostRule == BOOST_NONE);
		IOLockWakeup(lock, &checkAt, false);
		IOLockUnlock(lock);
		keyHold(true);
		if (keyCall != NULL) {
			thread_call_cancel_wait(keyCall);
		}
		bool waiting = false;
		if (sKeySink.lock != NULL) {
			IOSimpleLockLock(sKeySink.lock);
			waiting = sKeySink.now;
			IOSimpleLockUnlock(sKeySink.lock);
		}
		IOLockLock(rtcLock);
		bool armed = keyArmed && keyLine;
		IOLockUnlock(rtcLock);
		if (!armed) {
			IOLog("RK817: no suspend: the power key and RTC alarm are masked\n");
			return false;
		}
		if (waiting) {
			IOLog("RK817: no suspend: a key or alarm event waits\n");
			return false;
		}
		if (!park()) {
			IOLog("RK817: no suspend: BOOST has not read off\n");
			return false;
		}
		pmicArmed = pmicSleep(true);
		if (pmicArmed && cpuAddr != 0) {
			if (!cpuCut) {
				cpuVsel = cpuSleepVsel(-1);
				pmicArmed = cpuVsel >= 0;
				cpuCut = pmicArmed && (cpuVsel & CPU_VSEL_EN);
			}
			if (cpuCut) {
				pmicArmed = cpuSleepVsel(cpuVsel & ~CPU_VSEL_EN) >= 0;
			}
		}
		IOLog("RK817: sleep mode for the suspend: %s, vdd_cpu %s\n", pmicArmed ? "set" : "not set",
		    cpuCut && pmicArmed ? "off" : "on");
		return pmicArmed;
	}
	bool back = true;
	if (cpuCut) {
		back = cpuSleepVsel(cpuVsel) >= 0;
		cpuCut = !back;
	}
	back = pmicSleep(false) && back;
	pmicArmed = false;
	IOLockLock(lock);
	RK817CodecResume(&codec);
	if (boostRule != BOOST_NONE) {
		suspend = SUSPEND_NONE;
		checkAt = 0;
		IOLockWakeup(lock, &stopping, false);
	}
	IOLockUnlock(lock);
	if (!back) {
		IOLog("RK817: the sleep mode was not all put back\n");
	}
	keyHold(false);
	if (keyCall != NULL) {
		keyKick();
	}
	return back;
}

void
RK817::keyHold(bool held)
{
	if (sKeySink.lock != NULL) {
		IOSimpleLockLock(sKeySink.lock);
		sKeySink.held = held;
		IOSimpleLockUnlock(sKeySink.lock);
	}
}

/*
 * The follower asked to turn BOOST off and to leave it so until the suspend
 * ends; true once BOOST has read off for this suspend.
 */
bool
RK817::park(void)
{
	if (boostRule == BOOST_NONE) {
		return true;
	}
	uint64_t until;
	clock_interval_to_deadline(PARK_MS, kMillisecondScale, &until);
	IOLockLock(lock);
	suspend = SUSPEND_ASKED;
	checkAt = 0;
	IOLockWakeup(lock, &stopping, false);
	while (suspend == SUSPEND_ASKED && !stopping && mach_absolute_time() < until) {
		IOLockSleepDeadline(lock, &suspend, until, THREAD_UNINT);
	}
	bool held = suspend == SUSPEND_HELD && !stopping;
	IOLockUnlock(lock);
	return held;
}

bool
RK817::pmicSleepHandler(void *arg, bool entering)
{
	return ((RK817 *)arg)->boostSuspend(entering);
}

static RK817 *sRTC;
static IOLock *sRTCLock;

/* debug.pie_rtc_alarm (root): an RTC alarm this many seconds on, 0 for none; reads the RTC's seconds. */
static int
sysctl_rtc_alarm SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	IOLockLock(sRTCLock);
	RK817 *rtc = sRTC;
	if (rtc != NULL) {
		rtc->retain();
	}
	IOLockUnlock(sRTCLock);
	uint64_t now = 0;
	int value = rtc != NULL && rtc->rtcRead(&now) ? (int)now : -1, changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (!err && changed) {
		if (rtc == NULL) {
			err = ENODEV;
		} else if (value < 0 || value > 86400) {
			err = EINVAL;
		} else if (!rtc->rtcAlarm((uint32_t)value)) {
			err = EIO;
		}
	}
	OSSafeReleaseNULL(rtc);
	return err;
}

SYSCTL_OID_MANUAL(_debug, OID_AUTO, pie_rtc_alarm, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_rtc_alarm, "I", "RK817 RTC alarm in seconds; reads the RTC");

/*
 * The key masked as far as a slot allows, its line released unless its
 * controller has gone, KEY_POWER up and its device removed. A gone
 * controller is let go, and one published since is used; otherwise the
 * key stays off until stop.
 */
void
RK817::keyDrop(const char *why, bool gone)
{
	IOLog("RK817: power key off: %s\n", why);
	bool held = keyArmed && mach_absolute_time() >= keyArmedAt;
	clock_interval_to_deadline(KEY_RUN_MS, kMillisecondScale, &keyRunEnd);
	IOLockLock(rtcLock);
	keyArmed = false;
	if (keyTouched) {
		struct RK817KeyOp mask = { PMIC_INT_MSK0, true, intMask(), NULL };
		if (keyRun(&mask, 1) == 1) {
			keyTouched = false;
		}
	}
	IOLockUnlock(rtcLock);
	keyMaskGiven = false;
	keyBits = 0;
	if (keyLine && !gone) {
		PieGPIOCall(keyController, kPieGPIORelease, (void *)KEY_CONSUMER, NULL, NULL);
	}
	keyLine = false;
	keyGiveUp = 0;
	if (keyDev != NULL) {
		if (keyDown) {
			keyReport(false);
		}
		evdev_free(keyDev);
		keyDev = NULL;
	}
	keyDown = keyShown = false;
	if (!gone) {
		keyFailed = true;
		if (held) {
			keyRearmS = 0;
		}
		keyRearmS = keyRearmS == 0 ? KEY_REARM_S : keyRearmS * 2;
		if (keyRearmS > KEY_REARM_MAX_S) {
			keyRearmS = KEY_REARM_MAX_S;
		}
		clock_interval_to_deadline(keyRearmS, kSecondScale, &keyRearmAt);
		IOLockLock(lock);
		if (!stopping) {
			if (keyTouched) {
				keyLater();
			} else {
				keyAt(keyRearmAt);
			}
		}
		IOLockUnlock(lock);
		return;
	}
	IOLockLock(lock);
	IOService *old = keyController, *stale = NULL;
	keyController = keyPending;
	keyPending = NULL;
	keyFresh = keyController != NULL;
	if (keyController != NULL && keyController->isInactive()) {
		stale = keyController;
		keyController = NULL;
	}
	keyDetach = false;
	keyFailed = false;
	keyRearmS = 0;
	if ((keyController != NULL || keyTouched) && !stopping) {
		keyKick();
	}
	IOLockUnlock(lock);
	OSSafeReleaseNULL(stale);
	OSSafeReleaseNULL(old);
}

/*
 * The key work ended, after endThreads: no notices taken and the running
 * call waited for.
 */
void
RK817::keyQuiesce(void)
{
	IOLockLock(lock);
	IONotifier *published = keyNotifier, *gone = keyGoneNotifier;
	thread_call_t call = keyCall;
	keyNotifier = keyGoneNotifier = NULL;
	IOLockUnlock(lock);
	if (published != NULL) {
		published->remove();
	}
	if (gone != NULL) {
		gone->remove();
	}
	if (call != NULL) {
		thread_call_cancel_wait(call);
	}
}

/* At stop, after keyQuiesce and once the threads have ended. */
void
RK817::keyFinish(void)
{
	if (keyLine && keyController != NULL) {
		PieGPIOCall(keyController, kPieGPIORelease, (void *)KEY_CONSUMER, NULL, NULL);
		keyLine = false;
	}
	if (keyCall != NULL) {
		if (sKeySink.lock != NULL) {
			IOSimpleLockLock(sKeySink.lock);
			if (sKeySink.call == keyCall) {
				sKeySink.call = NULL;
			}
			IOSimpleLockUnlock(sKeySink.lock);
		}
		thread_call_cancel_wait(keyCall);
		thread_call_free(keyCall);
		keyCall = NULL;
	}
	IOLockLock(lock);
	bool off = boostOff();
	if (keyTouched && off && write(PMIC_INT_MSK0, 0xff) == kIOReturnSuccess) {
		keyTouched = false;
	}
	IOLockUnlock(lock);
	if (keyTouched) {
		IOLog("RK817: the power key is left unmasked%s\n", off ? "" : " while BOOST may be on");
	}
	if (keyDev != NULL) {
		if (keyDown) {
			keyReport(false);
		}
		evdev_free(keyDev);
		keyDev = NULL;
	}
	OSSafeReleaseNULL(keyPending);
	OSSafeReleaseNULL(keyController);
}

/*
 * BOOST's and the OTG switch's enables as they read, 0 when both are off,
 * -1 when they do not read. Under lock, as all that follows about BOOST.
 */
int
RK817::readBoost(void)
{
	uint8_t v;
	clock_interval_to_deadline(LOOK_MS, kMillisecondScale, &lookAt);
	int on = read(PMIC_POWER_EN3, &v) == kIOReturnSuccess ? v & (EN3_BOOST | EN3_OTG) : -1;
	os_atomic_store(&sBoost, on > 0 ? 1 : on, relaxed);
	return on;
}

/*
 * 1 with USB power at the charger's input, as SYS_STS or CHRG_STS shows
 * it; 0 when both read without it; -1 when neither shows it and one cannot
 * be read. If SYS_STS does not read at or after until, CHRG_STS is not read
 * either: the status has gone unread too long already.
 */
int
RK817::usbPower(uint64_t until)
{
	uint8_t sys, chrg;
	bool haveSys = read(PMIC_SYS_STS, &sys) == kIOReturnSuccess;
	if (haveSys && (sys & SYS_STS_PLUG_IN)) {
		return 1;
	}
	if (!haveSys && mach_absolute_time() >= until) {
		return -1;
	}
	bool haveChrg = read(PMIC_CHRG_STS, &chrg) == kIOReturnSuccess;
	if (haveChrg && (chrg & CHRG_STS_USB_EXISTS)) {
		return 1;
	}
	return haveSys && haveChrg ? 0 : -1;
}

/*
 * The charger's USB power as usbPower reads it, kept in lastUsb. blindUntil
 * is BLIND_MS after the start of the first of a run of checks that cannot
 * read it, and 0 while checks can.
 */
int
RK817::checkPower(void)
{
	uint64_t until = blindUntil;
	if (until == 0) {
		clock_interval_to_deadline(BLIND_MS, kMillisecondScale, &until);
	}
	int usb = usbPower(until);
	blindUntil = usb >= 0 ? 0 : until;
	lastUsb = usb;
	return usb;
}

/*
 * BOOST and the OTG switch turned off, unless they read off already; true
 * once they do. A write that does not read back off is tried again at once,
 * three tries in all. charger says it is for the charger: the first reading
 * since BOOST was last turned on then says whether the OTG switch was on. One
 * that came back less than OTG_OWN_MS ago counts as off.
 */
bool
RK817::turnOff(const char *why, bool charger)
{
	int on, tries = 0;
	for (;; tries++) {
		on = readBoost();
		if (charger && !charged && on >= 0) {
			charged = true;
			otgWasOn = (on & EN3_OTG) && mach_absolute_time() >= otgOwnUntil;
		}
		if (on == 0 || tries == FOLLOW_TRIES) {
			break;
		}
		write(PMIC_POWER_EN3, (EN3_BOOST | EN3_OTG) << EN3_WRITE);
	}
	if (on == 0) {
		if (tries != 0) {
			IOLog("RK817: BOOST turned off%s\n", why);
		}
		failing = false;
	} else if (!failing) {
		IOLog("RK817: BOOST did not turn off\n");
		failing = true;
	}
	return on == 0;
}

/*
 * BOOST turned on, if the charger's USB power, read again just before the
 * write, is still absent. It is read once more just after: if it has come in
 * between, BOOST is turned off at once.
 */
void
RK817::turnOn(void)
{
	if (checkPower() != 0) {
		return;
	}
	uint8_t bits = charged && otgWasOn ? EN3_BOOST | EN3_OTG : EN3_BOOST;
	if (bits & EN3_OTG) {
		clock_interval_to_deadline(OTG_OWN_MS, kMillisecondScale, &otgOwnUntil);
	}
	write(PMIC_POWER_EN3, (uint8_t)(bits << EN3_WRITE | bits));
	if (checkPower() == 1) {
		charged = false;
		turnOff(": the charger has USB power", true);
		return;
	}
	int on = readBoost();
	if (on > 0 && (on & EN3_BOOST)) {
		IOLog("RK817: BOOST turned on\n");
		charged = false;
		failing = false;
	} else if (!failing) {
		IOLog("RK817: BOOST did not turn on\n");
		failing = true;
	}
}

/*
 * One check, by the follower, and by start before there is one. POWER_EN3
 * is read when BOOST is not known to be as it should, and LOOK_MS after it
 * was last read. booted says that BOOST may be turned on.
 */
void
RK817::check(bool booted)
{
	if (boostRule == BOOST_KEPT_OFF) {
		if (!turnOff(": it is kept off")) {
			checkPower();
		}
		return;
	}
	int usb = checkPower();
	uint64_t now = mach_absolute_time();
	bool look = now >= lookAt;
	if (usb == 1 || (usb < 0 && now >= blindUntil)) {
		if (sBoost != 0 || look) {
			turnOff(usb == 1 ? ": the charger has USB power" : ": the charger's status cannot be read", true);
		}
	} else if (look || (usb == 0 && booted && sBoost != 1)) {
		int on = readBoost();
		if (usb == 0 && booted && on >= 0 && !(on & EN3_BOOST)) {
			turnOn();
		}
	}
}

/* BOOST turned off as the follower ends, tried again every 50 ms for UNFOLLOW_MS with the lock let go. */
void
RK817::unfollow(void)
{
	uint64_t until;
	clock_interval_to_deadline(UNFOLLOW_MS, kMillisecondScale, &until);
	bool off = turnOff(ending);
	while (!off && mach_absolute_time() < until) {
		IOLockUnlock(lock);
		IOSleep(FOLLOW_MS);
		IOLockLock(lock);
		off = turnOff(ending);
	}
	if (!off) {
		IOLog("RK817: BOOST DID NOT TURN OFF in 2 s. Nothing follows the charger's USB power now, and BOOST may run "
		    "with it.\n");
	}
}

/*
 * The follower started. start has counted it in threads already, so a halt
 * waits for BOOST meanwhile. Until it runs, start keeps BOOST off itself.
 */
void
RK817::startFollower(void)
{
	for (bool first = true; !RKStartThread(this, &RK817::follow, "RK817 follow"); first = false) {
		if (first) {
			IOLog("RK817: no thread to follow the charger's USB power yet\n");
		}
		IOLockLock(lock);
		bool end = stopping;
		if (end) {
			unfollow();
			threads--;
			IOLockWakeup(lock, &threads, false);
		} else {
			turnOff(": nothing follows the charger's USB power yet");
		}
		IOLockUnlock(lock);
		if (end) {
			return;
		}
		IOSleep(FOLLOW_MS);
	}
}

/* Runs fn on a new thread named name, counted until it calls threadDone. */
bool
RK817::startThread(void (*fn)(void *, wait_result_t), const char *name)
{
	IOLockLock(lock);
	threads++;
	IOLockUnlock(lock);
	if (RKStartThread(this, fn, name)) {
		return true;
	}
	IOLockLock(lock);
	threads--;
	IOLockWakeup(lock, &threads, false);
	IOLockUnlock(lock);
	return false;
}

/* Waits ms, or less once stop has begun; false once it has. */
bool
RK817::pause(uint32_t ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
	IOLockLock(lock);
	while (!stopping && mach_absolute_time() < deadline) {
		IOLockSleepDeadline(lock, &stopping, deadline, THREAD_UNINT);
	}
	bool go = !stopping;
	IOLockUnlock(lock);
	return go;
}

/*
 * The follower's wait under lock until its next check is due, in ms or as
 * checkAt is set to 0. Others use the bus then. The codec's slot is open in
 * it if the check before it could read BOOST, and read no USB power.
 */
void
RK817::followPause(uint32_t ms)
{
	clock_interval_to_deadline(ms, kMillisecondScale, &checkAt);
	RK817CodecPause(&codec, lastUsb == 0 && sBoost >= 0, checkAt, codecBurst);
	IOLockWakeup(lock, &checkAt, false);
	while (!stopping && suspend != SUSPEND_ASKED && !checkDue()) {
		IOLockSleepDeadline(lock, &stopping, checkAt, THREAD_UNINT);
	}
	checkAt = 0;
}

/* A thread's last call: stop may go on, and the thread's reference is released. */
void
RK817::threadDone(void)
{
	IOLockLock(lock);
	threads--;
	IOLockWakeup(lock, &threads, false);
	IOLockUnlock(lock);
	release();
}

/*
 * The follower. It holds the lock but in its pauses and while it looks for
 * the boot volume, and a check is due then, so nobody sees half a check. A
 * BOOST that is kept off and reads off is looked at every LOOK_MS. Held for
 * a suspend, it makes no check. It turns BOOST off before it ends.
 */
void
RK817::follow(void *arg, wait_result_t wr)
{
	(void)wr;
	RK817 *me = (RK817 *)arg;
	bool booted = me->boostRule != BOOST_FOLLOWS;
	uint64_t giveUp, askAt = 0;
	clock_interval_to_deadline(60000, kMillisecondScale, &giveUp);
	IOLockLock(me->lock);
	while (!me->stopping) {
		if (me->suspend == SUSPEND_ASKED) {
			me->suspend = me->turnOff(" for a suspend") ? SUSPEND_HELD : SUSPEND_REFUSED;
			IOLockWakeup(me->lock, &me->suspend, false);
		}
		if (me->suspend == SUSPEND_HELD) {
			RK817CodecHeld(&me->codec);
			me->checkAt = UINT64_MAX;
			IOLockWakeup(me->lock, &me->checkAt, false);
			while (me->suspend == SUSPEND_HELD && !me->stopping) {
				IOLockSleep(me->lock, &me->stopping, THREAD_UNINT);
			}
			me->checkAt = 0;
			continue;
		}
		me->check(booted);
		if (!booted && mach_absolute_time() >= askAt) {
			IOLockUnlock(me->lock);
			booted = RKWaitForBootVolume(0);
			if (!booted && mach_absolute_time() >= giveUp) {
				IOLog("RK817: no boot volume within a minute\n");
				booted = true;
			}
			clock_interval_to_deadline(1000, kMillisecondScale, &askAt);
			IOLockLock(me->lock);
			if (booted) {
				if (me->lastUsb == 1 && sBoost == 0) {
					IOLog("RK817: BOOST left off: the charger has USB power\n");
				}
				continue;
			}
		}
		me->followPause(me->boostRule == BOOST_KEPT_OFF && sBoost == 0 ? LOOK_MS : FOLLOW_MS);
	}
	me->unfollow();
	IOLockUnlock(me->lock);
	me->threadDone();
}

/*
 * Each board's device tree values, for while pieboot drops property names
 * of 32 characters or more: rockchip,resistor-sense-micro-ohms, and the
 * battery's charge-full-design-microamp-hours and
 * factory-internal-resistance-micro-ohms. halt: the gauge's voltage and
 * current scales were checked on the board, so the low-battery halt starts on.
 */
struct BoardBattery {
	const char *keys, *name;
	uint32_t senseMicroOhm, designMicroAh, resistanceMicroOhm;
	bool halt;
};

static const BoardBattery boardBatteries[] = {
	{ "'anbernic,rg353v'", "RG353V", 10000, 3151000, 117000, true },
	{ "'miyoo,flip-v2'", "Miyoo Flip V2", 10000, 3000000, 100000, false },
};

/* The board's entry in boardBatteries, or NULL. */
static const BoardBattery *
boardBattery(void)
{
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	const BoardBattery *found = NULL;
	for (unsigned i = 0; root != NULL && found == NULL && i < sizeof(boardBatteries) / sizeof(boardBatteries[0]); i++) {
		if (IODTMatchNubWithKeys(root, boardBatteries[i].keys)) {
			found = &boardBatteries[i];
		}
	}
	OSSafeReleaseNULL(root);
	return found;
}

static bool
onRG353V(void)
{
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	bool yes = root != NULL && IODTMatchNubWithKeys(root, "'anbernic,rg353v'");
	OSSafeReleaseNULL(root);
	return yes;
}

/*
 * On the RG353V, set the charger's USB input current limit to 1.5 A with
 * CHRG_IN's USB_ILIM_EN enabled and USB_ILIM_SEL set to 011. Keep the
 * voltage limit in CHRG_IN<7:4> and leave the other charger registers
 * unchanged. On the RG353V, CHRG_IN<3:0> read 8 again after USB power has
 * gone, so the battery's polls set the limit again, as keepInputLimit says.
 */
void
RK817::setInputLimit(void)
{
	uint8_t out[2], now;
	limited = onRG353V();
	if (!limited || bus->readRegisters(address, PMIC_CHRG_OUT, out, sizeof(out)) != kIOReturnSuccess) {
		return;
	}
	uint8_t want;
	if ((out[1] & CHRG_IN_USB_ILIM) == CHRG_IN_USB_ILIM_1500MA) {
		IOLog("RK817: charger: CHRG_OUT 0x%02x, CHRG_IN 0x%02x, input limit 1.5 A\n", out[0], out[1]);
		return;
	}
	IOLockLock(lock);
	if (lastUsb < 0) {
		checkPower();
	}
	IOReturn ret = writeLimit(&out[1], &want);
	IOLockUnlock(lock);
	if (ret == kIOReturnNotReady) {
		return;
	}
	if (ret != kIOReturnSuccess || read(PMIC_CHRG_IN, &now) != kIOReturnSuccess) {
		IOLog("RK817: charger: CHRG_IN 0x%02x could not be set to 0x%02x\n", out[1], want);
		return;
	}
	IOLog("RK817: charger: CHRG_OUT 0x%02x, CHRG_IN 0x%02x set to 0x%02x, reads 0x%02x: input limit 1.5 A\n", out[0],
	    out[1], want, now);
}

#pragma mark Battery

/*
 * The battery, read from the charger's state and the gas gauge, and never
 * written: no gauge register is set. The datasheet gives the gauge's ADC
 * ranges but not its registers' scales. The scales here were measured on
 * an RG353V, and root can set others: two reference voltages for the
 * VCALIB0 and VCALIB1 codes, the current step in nV across the sense
 * resistor, and the current's sign. The charge is an estimate: the
 * voltage less the current through the battery's internal resistance,
 * looked up in its OCV table.
 */
enum {
	BAT_PERCENT, BAT_CHARGING, BAT_EXTERNAL, BAT_INSTALLED, BAT_FULL, BAT_STATE, BAT_VOLTAGE, BAT_CURRENT,
	BAT_REMAINING, BAT_DESIGN, BAT_GAUGE, BAT_RAW_VOLTAGE, BAT_RAW_CURRENT, BAT_RAW_CHARGE, BAT_VCALIB0,
	BAT_VCALIB1, BAT_IOFFSET, BAT_CAL_OFFSET, BAT_VALUES,
};

static IOLock *sBatteryLock;
static int sBattery[BAT_VALUES];
static int sVref0 = 2250, sVref1 = 4050, sCurrentStep = 1736, sCurrentSign = 1;
/* On battery, the system halts once the charge stays at or below this, as guard says; 0: never. */
static int sHaltPercent = 5;

static int
sysctl_boost SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = os_atomic_load(&sBoost, relaxed);
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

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

enum { SCALE_MILLIVOLT, SCALE_NANOVOLT, SCALE_SIGN, LIMIT_PERCENT };

static int
sysctl_battery_scale SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp)
	int *p = (int *)arg1;
	if (sBatteryLock == NULL || p == NULL) {
		return ENOENT;
	}
	IOLockLock(sBatteryLock);
	int value = *p;
	IOLockUnlock(sBatteryLock);
	int changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	bool ok = arg2 == SCALE_MILLIVOLT ? value >= 0 && value <= 6000 : arg2 == SCALE_NANOVOLT ?
	    value >= 1 && value <= 100000 : arg2 == LIMIT_PERCENT ? value >= 0 && value <= HALT_PERCENT_MAX :
	    value == 1 || value == -1;
	if (!ok) {
		return EINVAL;
	}
	IOLockLock(sBatteryLock);
	*p = value;
	IOLockUnlock(sBatteryLock);
	return 0;
}

SYSCTL_NODE_MANUAL(_hw, OID_AUTO, battery, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "the battery, from the PMIC");
#define BAT_OID(name, which, descr) \
	SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, name, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, which, \
	    sysctl_battery, "I", descr)
#define BAT_SCALE(name, var, kind, descr) \
	SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, name, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, &var, kind, \
	    sysctl_battery_scale, "I", descr)
BAT_OID(percent, BAT_PERCENT, "charge, an estimate from the voltage and the battery's OCV table, 0-100; -1: unknown");
BAT_OID(charging, BAT_CHARGING, "1: charging");
BAT_OID(external, BAT_EXTERNAL, "1: the charger has USB power");
BAT_OID(installed, BAT_INSTALLED, "1: the charger sees a battery");
BAT_OID(full, BAT_FULL, "1: charging has ended, the battery is full");
BAT_OID(charger_state, BAT_STATE, "CHRG_STS<6:4>: 0 off, 1 dead battery, 2 trickle, 3 CC or CV, 4 done, 5 USB over voltage, 6 temperature error, 7 timer error");
BAT_OID(voltage_mv, BAT_VOLTAGE, "battery voltage, mV, by the scales below; -1: unknown");
BAT_OID(current_ma, BAT_CURRENT, "battery current, mA, positive into the battery, by the scales below");
BAT_OID(time_remaining, BAT_REMAINING, "minutes to empty, or to full while charging, from the charge estimate and the current; -1: unknown");
BAT_OID(design_mah, BAT_DESIGN, "the battery's design capacity, mAh, from the device tree");
BAT_OID(gauge, BAT_GAUGE, "1: the gas gauge measures voltage and current; 0: its ADCs are off, left so");
BAT_OID(raw_voltage, BAT_RAW_VOLTAGE, "BAT_VOL, the gauge's voltage code");
BAT_OID(raw_current, BAT_RAW_CURRENT, "BAT_CUR, the gauge's signed current code");
BAT_OID(raw_charge, BAT_RAW_CHARGE, "Q_PRES, the gauge's coulomb count");
BAT_OID(vcalib0, BAT_VCALIB0, "VCALIB0, the voltage code at the gauge's first reference");
BAT_OID(vcalib1, BAT_VCALIB1, "VCALIB1, the voltage code at the gauge's second reference");
BAT_OID(ioffset, BAT_IOFFSET, "IOFFSET, the gauge's current offset");
BAT_OID(cal_offset, BAT_CAL_OFFSET, "CAL_OFFSET, the board's current offset");
SYSCTL_OID_MANUAL(_hw_battery, OID_AUTO, boost, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_boost, "I",
    "1: BOOST, the host USB-C socket's 5 V, or its OTG switch is on, as POWER_EN3 reads back; 0: off; -1: unknown");
BAT_SCALE(scale_vref0_mv, sVref0, SCALE_MILLIVOLT, "mV that VCALIB0 stands for, measured; 0 with scale_vref1_mv: 4600 mV per 65536 codes");
BAT_SCALE(scale_vref1_mv, sVref1, SCALE_MILLIVOLT, "mV that VCALIB1 stands for");
BAT_SCALE(scale_current_nv, sCurrentStep, SCALE_NANOVOLT, "nV across the sense resistor per BAT_CUR step");
BAT_SCALE(scale_current_sign, sCurrentSign, SCALE_SIGN, "1: a positive BAT_CUR charges the battery; -1: it discharges it");
BAT_SCALE(halt_percent, sHaltPercent, LIMIT_PERCENT, "on battery, the system halts once six polls in a row, 25 s, see a charge at or below this, from 2 minutes after start; 0-50; 0: never");

static struct sysctl_oid *const sBatteryOIDs[] = {
	&sysctl__hw_battery, &sysctl__hw_battery_percent, &sysctl__hw_battery_charging, &sysctl__hw_battery_external,
	&sysctl__hw_battery_installed, &sysctl__hw_battery_full, &sysctl__hw_battery_charger_state,
	&sysctl__hw_battery_voltage_mv, &sysctl__hw_battery_current_ma, &sysctl__hw_battery_time_remaining,
	&sysctl__hw_battery_design_mah, &sysctl__hw_battery_gauge, &sysctl__hw_battery_raw_voltage,
	&sysctl__hw_battery_raw_current, &sysctl__hw_battery_raw_charge, &sysctl__hw_battery_vcalib0,
	&sysctl__hw_battery_vcalib1, &sysctl__hw_battery_ioffset, &sysctl__hw_battery_cal_offset, &sysctl__hw_battery_boost,
	&sysctl__hw_battery_scale_vref0_mv, &sysctl__hw_battery_scale_vref1_mv,
	&sysctl__hw_battery_scale_current_nv, &sysctl__hw_battery_scale_current_sign, &sysctl__hw_battery_halt_percent,
};

static bool
dtNumber(IORegistryEntry *node, const char *name, uint32_t *value)
{
	OSData *d = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	if (d == NULL || d->getLength() != 4) {
		return false;
	}
	*value = OSSwapBigToHostInt32(*(const uint32_t *)d->getBytesNoCopy());
	return true;
}

/* The charger's node and its monitored-battery: the sense resistor, the design capacity, the OCV table. */
bool
RK817::batteryFound(IOService *provider)
{
	IORegistryEntry *charger = RKChildNamed(provider, "charger");
	uint32_t ph = 0;
	IORegistryEntry *cell = charger != NULL && dtNumber(charger, "monitored-battery", &ph) ?
	    RKFindPHandle(IORegistryEntry::getRegistryRoot(), ph) : NULL;
	bool sense = cell != NULL && dtNumber(charger, "rockchip,resistor-sense-micro-ohms", &senseMicroOhm);
	bool design = cell != NULL && dtNumber(cell, "charge-full-design-microamp-hours", &designMicroAh);
	bool resistance = cell != NULL && dtNumber(cell, "factory-internal-resistance-micro-ohms", &resistanceMicroOhm);
	const BoardBattery *board = cell != NULL ? boardBattery() : NULL;
	if (board != NULL && (!sense || !design || !resistance)) {
		IOLog("RK817: battery values missing from the device tree; the %s's are used\n", board->name);
		senseMicroOhm = sense ? senseMicroOhm : board->senseMicroOhm;
		designMicroAh = design ? designMicroAh : board->designMicroAh;
		resistanceMicroOhm = resistance ? resistanceMicroOhm : board->resistanceMicroOhm;
		sense = design = true;
	}
	bool found = cell != NULL && sense && senseMicroOhm != 0 && design;
	if (found && board != NULL && !board->halt) {
		sHaltPercent = 0;
		IOLog("RK817: the low-battery halt is off on the %s; hw.battery.halt_percent turns it on\n", board->name);
	}
	if (found) {
		OSData *table = OSDynamicCast(OSData, cell->getProperty("ocv-capacity-table-0"));
		const uint32_t *c = table != NULL ? (const uint32_t *)table->getBytesNoCopy() : NULL;
		for (uint32_t i = 0; c != NULL && i + 1 < table->getLength() / 4 && ocvPoints < OCV_POINTS; i += 2) {
			ocvMicroVolt[ocvPoints] = OSSwapBigToHostInt32(c[i]);
			ocvPercent[ocvPoints] = OSSwapBigToHostInt32(c[i + 1]);
			ocvPoints++;
		}
	}
	OSSafeReleaseNULL(cell);
	OSSafeReleaseNULL(charger);
	return found;
}

/* The charge at an open-circuit voltage, in hundredths of a percent, from the OCV table; -1 without one. */
int
RK817::ocvCharge(int millivolt)
{
	if (ocvPoints < 2) {
		return -1;
	}
	int64_t uv = (int64_t)millivolt * 1000;
	uint32_t top = 0, bottom = 0;
	for (uint32_t i = 1; i < ocvPoints; i++) {
		top = ocvMicroVolt[i] > ocvMicroVolt[top] ? i : top;
		bottom = ocvMicroVolt[i] < ocvMicroVolt[bottom] ? i : bottom;
	}
	if (uv >= ocvMicroVolt[top]) {
		return (int)ocvPercent[top] * 100;
	}
	if (uv <= ocvMicroVolt[bottom]) {
		return (int)ocvPercent[bottom] * 100;
	}
	for (uint32_t i = 0; i + 1 < ocvPoints; i++) {
		int64_t v0 = ocvMicroVolt[i], v1 = ocvMicroVolt[i + 1];
		int64_t p0 = (int64_t)ocvPercent[i] * 100, p1 = (int64_t)ocvPercent[i + 1] * 100;
		if (v0 != v1 && uv >= (v0 < v1 ? v0 : v1) && uv <= (v0 < v1 ? v1 : v0)) {
			return (int)(p0 + (uv - v0) * (p1 - p0) / (v1 - v0));
		}
	}
	return -1;
}

/* One transfer of a battery poll, under lock once no check is due. */
IOReturn
RK817::pollRead(uint8_t reg, uint8_t *data, uint32_t length)
{
	IOLockLock(lock);
	while (!stopping && checkDue()) {
		IOLockSleep(lock, &checkAt, THREAD_UNINT);
	}
	IOReturn ret = stopping ? kIOReturnOffline : bus->readRegisters(address, reg, data, length);
	IOLockUnlock(lock);
	return ret;
}

IOReturn
RK817::writeLimit(uint8_t *was, uint8_t *want)
{
	if (readBoost() != 0 || read(PMIC_CHRG_IN, was) != kIOReturnSuccess) {
		return kIOReturnNotReady;
	}
	*want = (uint8_t)((*was & ~CHRG_IN_USB_ILIM) | CHRG_IN_USB_ILIM_1500MA);
	if (*was == *want) {
		return kIOReturnNotReady;
	}
	IOReturn ret = write(PMIC_CHRG_IN, *want);
	if (limitTries < LIMIT_TRIES) {
		limitTries++;
	}
	uint64_t delay;
	clock_interval_to_absolutetime_interval(LIMIT_RETRY_S, kSecondScale, &delay);
	limitAgain = mach_continuous_time() + delay;
	return ret;
}

/*
 * CHRG_IN written with the input limit of 1.5 A, as pollRead's transfers, if
 * the charger still has USB power and CHRG_IN still reads another limit. Both
 * are read again just before, in one hold of the lock with the write, so that
 * no suspend comes between. was: what CHRG_IN read; want: what it should read.
 * It is not made while BOOST or the OTG switch may be on, or in a suspend.
 */
IOReturn
RK817::pollLimit(uint8_t *was, uint8_t *want)
{
	IOLockLock(lock);
	while (!stopping && checkDue()) {
		IOLockSleep(lock, &checkAt, THREAD_UNINT);
	}
	IOReturn ret = stopping ? kIOReturnOffline : !boostOff() || codec.suspended ? kIOReturnNotReady : kIOReturnSuccess;
	if (ret == kIOReturnSuccess && usbPower(0) != 1) {
		ret = kIOReturnNotReady;
	}
	if (ret == kIOReturnSuccess) {
		ret = writeLimit(was, want);
	}
	IOLockUnlock(lock);
	return ret;
}

/*
 * At the end of each poll: the input limit that setInputLimit set, set again
 * if CHRG_IN reads another one while the charger has USB power, external.
 * That finds an unplug between two polls too, and a charger that came in a
 * suspend. Only CHRG_IN<3:0> change.
 */
void
RK817::keepInputLimit(bool external)
{
	uint8_t in, want, now = 0;
	if (!limited) {
		return;
	}
	if (external && pollRead(PMIC_CHRG_IN, &in, 1) != kIOReturnSuccess) {
		return;
	}
	bool due = mach_continuous_time() >= limitAgain;
	bool right = external && (in & CHRG_IN_USB_ILIM) == CHRG_IN_USB_ILIM_1500MA;
	if (due || right) {
		limitLogged = false;
	}
	if (due && (!external || right || limitTries < LIMIT_TRIES)) {
		limitTries = 0;
	}
	if (!external || right || (!due && limitTries == LIMIT_TRIES)) {
		return;
	}
	IOReturn ret = pollLimit(&in, &want);
	if (ret == kIOReturnSuccess) {
		ret = pollRead(PMIC_CHRG_IN, &now, 1);
	}
	if (ret == kIOReturnOffline || ret == kIOReturnNotReady) {
		return;
	}
	if (ret == kIOReturnSuccess && now == want) {
		IOLog("RK817: charger: CHRG_IN 0x%02x set again to 0x%02x: input limit 1.5 A\n", in, want);
		return;
	}
	if (!limitLogged) {
		IOLog("RK817: charger: CHRG_IN 0x%02x does not keep the input limit of 1.5 A\n", in);
		limitLogged = true;
	}
}

/*
 * One poll of the charger's state, and of the gauge with gauge; false if
 * the state does not read. A gauge reading that gives a charge keeps it
 * fresh for the guard for GAUGE_AGE_MS. A poll with gauge leaves it stale
 * until it gives one, so a gauge that fails or reads out of range leaves
 * the guard nothing to count. A reading that gives a charge after the
 * charge went stale replaces the smoothed charge, as the first reading
 * does, so a charge from before a gap does not linger in it.
 */
bool
RK817::batteryPoll(bool gauge)
{
	uint8_t chrg, sys;
	bool stale = gaugeUntil == 0 || mach_absolute_time() >= gaugeUntil;
	if (gauge) {
		gaugeUntil = 0;
	}
	if (pollRead(PMIC_CHRG_STS, &chrg, 1) != kIOReturnSuccess || pollRead(PMIC_SYS_STS, &sys, 1) != kIOReturnSuccess) {
		return false;
	}
	int state = (chrg >> 4) & 7;
	bool external = (sys & SYS_STS_PLUG_IN) || (chrg & CHRG_STS_USB_EXISTS);
	bool charging = external && (state == CHARGE_DEAD || state == CHARGE_TRICKLE || state == CHARGE_CCCV);
	bool full = external && state == CHARGE_DONE;

	IOLockLock(sBatteryLock);
	int v[BAT_VALUES];
	bcopy(sBattery, v, sizeof(v));
	int vref0 = sVref0, vref1 = sVref1, step = sCurrentStep, sign = sCurrentSign;
	IOLockUnlock(sBatteryLock);

	v[BAT_CHARGING] = charging;
	v[BAT_EXTERNAL] = external;
	v[BAT_INSTALLED] = (chrg & CHRG_STS_BAT_EXISTS) != 0;
	v[BAT_FULL] = full;
	v[BAT_STATE] = state;

	uint8_t cfg, g[14], cal[8];
	if (gauge && pollRead(GG_ADC_CONFIG0, &cfg, 1) == kIOReturnSuccess &&
	    pollRead(GG_Q_PRES, g, sizeof(g)) == kIOReturnSuccess &&
	    pollRead(GG_CAL_OFFSET, cal, sizeof(cal)) == kIOReturnSuccess) {
		v[BAT_GAUGE] = (cfg & ADC_CONFIG0_GG_EN) || (cfg & (ADC_CONFIG0_BAT_VOL | ADC_CONFIG0_BAT_CUR)) ==
		    (ADC_CONFIG0_BAT_VOL | ADC_CONFIG0_BAT_CUR);
		v[BAT_RAW_CHARGE] = (int)OSReadBigInt32(g, 0);
		v[BAT_RAW_VOLTAGE] = OSReadBigInt16(g, 4);
		v[BAT_RAW_CURRENT] = (int16_t)OSReadBigInt16(g, 6);
		v[BAT_CAL_OFFSET] = OSReadBigInt16(cal, 0);
		v[BAT_VCALIB0] = OSReadBigInt16(cal, 2);
		v[BAT_VCALIB1] = OSReadBigInt16(cal, 4);
		v[BAT_IOFFSET] = (int16_t)OSReadBigInt16(cal, 6);

		int64_t code = v[BAT_RAW_VOLTAGE], c0 = v[BAT_VCALIB0], c1 = v[BAT_VCALIB1];
		int mv = vref0 > 0 && vref1 > vref0 && c1 > c0 ?
		    (int)(vref0 + (code - c0) * (vref1 - vref0) / (c1 - c0)) : (int)(code * 4600 / 65536);
		int ma = (int)((int64_t)v[BAT_RAW_CURRENT] * step * sign / (int64_t)senseMicroOhm);
		bool sane = v[BAT_GAUGE] && mv >= 2500 && mv <= 4800;
		v[BAT_VOLTAGE] = sane ? mv : -1;
		v[BAT_CURRENT] = v[BAT_GAUGE] ? ma : 0;

		int charge = full ? 10000 : sane ? ocvCharge(mv - (int)((int64_t)ma * resistanceMicroOhm / 1000000)) : -1;
		if (charge >= 0) {
			smoothedCharge = smoothedCharge < 0 || stale ? charge : (smoothedCharge * 3 + charge) / 4;
			clock_interval_to_deadline(GAUGE_AGE_MS, kMillisecondScale, &gaugeUntil);
		}
		if (v[BAT_GAUGE]) {
			smoothedCurrent = currentSeeded ? (smoothedCurrent * 3 + ma) / 4 : ma;
			currentSeeded = true;
		} else {
			smoothedCurrent = 0;
			currentSeeded = false;
		}
		v[BAT_PERCENT] = smoothedCharge < 0 ? -1 : (smoothedCharge + 50) / 100;

		int64_t mah = designMicroAh / 1000;
		v[BAT_REMAINING] = -1;
		if (v[BAT_PERCENT] >= 0 && !charging && smoothedCurrent < -20) {
			v[BAT_REMAINING] = (int)(mah * v[BAT_PERCENT] * 60 / 100 / -smoothedCurrent);
		} else if (v[BAT_PERCENT] >= 0 && charging && smoothedCurrent > 20) {
			v[BAT_REMAINING] = (int)(mah * (100 - v[BAT_PERCENT]) * 60 / 100 / smoothedCurrent);
		}
		if (v[BAT_REMAINING] > 5999) {
			v[BAT_REMAINING] = 5999;
		}

		if (!gaugeLogged) {
			uint8_t otp[8];
			bool haveOTP = pollRead(GG_VOL_ADC_B, otp, sizeof(otp)) == kIOReturnSuccess;
			IOLog("RK817: gauge: ADC_CONFIG0 0x%02x, BAT_VOL %d, BAT_CUR %d, Q_PRES %d, VCALIB0 %d, VCALIB1 %d, "
			    "IOFFSET %d, CAL_OFFSET %d, VOL_ADC_B 0x%08x, CUR_ADC_K 0x%08x\n", cfg, v[BAT_RAW_VOLTAGE],
			    v[BAT_RAW_CURRENT], v[BAT_RAW_CHARGE], v[BAT_VCALIB0], v[BAT_VCALIB1], v[BAT_IOFFSET],
			    v[BAT_CAL_OFFSET], haveOTP ? OSReadBigInt32(otp, 0) : 0, haveOTP ? OSReadBigInt32(otp, 4) : 0);
			gaugeLogged = true;
		}
	} else if (full) {
		smoothedCharge = 10000;
		v[BAT_PERCENT] = 100;
	}

	IOLockLock(sBatteryLock);
	bcopy(v, sBattery, sizeof(v));
	IOLockUnlock(sBatteryLock);

	struct RK817Report r = {
		external, v[BAT_INSTALLED] != 0, charging, full,
		v[BAT_PERCENT], v[BAT_VOLTAGE], v[BAT_CURRENT], v[BAT_REMAINING],
	};
	battery->report(&r);
	keepInputLimit(external);
	return true;
}

/*
 * On battery, the system halts once the charge stays low: from 2 minutes
 * after start, six polls in a row, 25 s, that read the charger without USB
 * power and a charge of at most hw.battery.halt_percent that the gauge gave
 * within GAUGE_AGE_MS. The gauge is read every 30 s. init is then sent
 * SIGUSR2 and halts as halt(8) asks it to: its shutdown script, every
 * process told to quit, a sync, then the halt, which switches the board
 * off. While the count still holds GUARD_AGAIN_MS after a signal, another
 * is sent: init drops one that comes during a soft reboot, and its own
 * halt takes far less. A poll that does not read, USB power, a charge not
 * known, stale or above the limit, and a limit of 0 start the count again.
 */
void
RK817::guard(bool polled)
{
	IOLockLock(sBatteryLock);
	int percent = sBattery[BAT_PERCENT], external = sBattery[BAT_EXTERNAL], millivolt = sBattery[BAT_VOLTAGE];
	int limit = sHaltPercent;
	IOLockUnlock(sBatteryLock);
	uint64_t now = mach_absolute_time();
	bool fresh = gaugeUntil != 0 && now < gaugeUntil;
	bool low = polled && fresh && external == 0 && percent >= 0 && limit > 0 && percent <= limit && now >= guardFrom;
	guardLow = low ? guardLow + 1 : 0;
	if (guardLow < GUARD_POLLS || (guardAgain != 0 && now < guardAgain)) {
		return;
	}
	clock_interval_to_deadline(GUARD_AGAIN_MS, kMillisecondScale, &guardAgain);
	IOLog("RK817: the battery is at %d%%, %d mV, at most %d%% for six polls, 25 s, on battery: halting\n",
	    percent, millivolt, limit);
	proc_signal(1, SIGUSR2);
}

void
RK817::batteryStart(void)
{
	sBatteryLock = IOLockAlloc();
	battery = OSTypeAlloc(RK817Battery);
	if (sBatteryLock == NULL || battery == NULL || !battery->init() || !battery->attach(this)) {
		IOLog("RK817: no battery object\n");
		OSSafeReleaseNULL(battery);
		return;
	}
	for (unsigned i = 0; i < BAT_VALUES; i++) {
		sBattery[i] = -1;
	}
	sBattery[BAT_DESIGN] = (int)(designMicroAh / 1000);
	smoothedCharge = -1;
	battery->setDesign(designMicroAh / 1000);
	batteryPoll(true);
	battery->registerService();
	for (unsigned i = 0; i < sizeof(sBatteryOIDs) / sizeof(sBatteryOIDs[0]); i++) {
		sysctl_register_oid(sBatteryOIDs[i]);
	}
	IOLog("RK817: battery %u mAh, %u OCV points, internal resistance %u uOhm, sense resistor %u uOhm; "
	    "%d%%, %d mV, %d mA, charger state %d\n", designMicroAh / 1000,
	    ocvPoints, resistanceMicroOhm, senseMicroOhm, sBattery[BAT_PERCENT], sBattery[BAT_VOLTAGE],
	    sBattery[BAT_CURRENT], sBattery[BAT_STATE]);
}

/*
 * After the boot volume, waited for in steps of a second: the charger's
 * state every 5 s, the gauge every 30 s, until stop, a halt or a restart,
 * each poll followed by the low-battery guard.
 */
void
RK817::batteryThread(void *arg, wait_result_t wr)
{
	(void)wr;
	RK817 *me = (RK817 *)arg;
	bool found = false;
	for (int s = 0; s < 60 && !found && me->pause(0); s++) {
		found = RKWaitForBootVolume(1);
	}
	if (me->pause(0)) {
		me->batteryStart();
	}
	for (uint32_t n = 1; me->battery != NULL && me->pause(5000); n++) {
		me->guard(me->batteryPoll(n % 6 == 0));
	}
	me->threadDone();
}

#pragma mark Regulators

/* The LDO's number, 1 to 9, of a node LDO_REG1 to LDO_REG9 of this PMIC's regulators; 0 for any other node. */
unsigned
RK817::ldo(IORegistryEntry *node)
{
	IORegistryEntry *group = node != NULL ? node->copyParentEntry(gIODTPlane) : NULL;
	IORegistryEntry *pmic = group != NULL ? group->copyParentEntry(gIODTPlane) : NULL;
	const char *name = node != NULL ? node->getName(gIODTPlane) : NULL;
	const char *groupName = group != NULL ? group->getName(gIODTPlane) : NULL;
	unsigned n = 0;
	if (pmic != NULL && pmic == getProvider() && groupName != NULL && strcmp(groupName, "regulators") == 0 &&
	    name != NULL && strncmp(name, "LDO_REG", 7) == 0 && name[7] >= '1' && name[7] <= '9' && name[8] == '\0') {
		n = (unsigned)(name[7] - '0');
	}
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(group);
	return n;
}

/* Under lock: true while BOOST read off last, or is not the driver's to switch. */
bool
RK817::boostOff(void) const
{
	return boostRule == BOOST_NONE || sBoost == 0;
}

/* Under lock: true while the follower is about to check. Everybody else leaves the bus alone until &checkAt is woken. */
bool
RK817::checkDue(void) const
{
	return mach_absolute_time() >= checkAt;
}

/*
 * Under lock, when a call may make transfers, once no check is due:
 * SLOT_OFF at once while BOOST reads off; SLOT_BOOST, for two one-byte
 * transfers at most, while BOOST reads on and the last check read no USB
 * power, once LDO_SLOT_MS have passed since the last such slot began;
 * SLOT_NONE otherwise, once stop has begun, and once end, if given, has
 * passed. It waits with the lock let go.
 */
int
RK817::ldoSlot(uint64_t end)
{
	for (;;) {
		uint64_t now = mach_absolute_time(), wake = end;
		if (stopping || (end != 0 && now >= end)) {
			return SLOT_NONE;
		}
		if (!checkDue()) {
			if (boostOff()) {
				return SLOT_OFF;
			}
			if (lastUsb != 0 || sBoost < 0) {
				return SLOT_NONE;
			}
			if (now >= ldoSlotNext) {
				clock_interval_to_deadline(LDO_SLOT_MS, kMillisecondScale, &ldoSlotNext);
				return SLOT_BOOST;
			}
			wake = end != 0 && end < ldoSlotNext ? end : ldoSlotNext;
		}
		if (wake != 0) {
			IOLockSleepDeadline(lock, &checkAt, wake, THREAD_UNINT);
		} else {
			IOLockSleep(lock, &checkAt, THREAD_UNINT);
		}
	}
}

/*
 * The LDOs' enables and active voltages read into ldoOn and ldoVsel, under
 * lock: POWER_EN1 to POWER_EN3, then LDO1_ON_VSEL to LDO9_ON_VSEL. Bit n-1
 * of ldoKnown says whether LDO n's hold.
 */
bool
RK817::readLDOs(void)
{
	uint8_t en[3], v[2 * LDOS - 1];
	bool ok = bus->readRegisters(address, PMIC_POWER_EN1, en, sizeof(en)) == kIOReturnSuccess &&
	    bus->readRegisters(address, PMIC_LDO1_ON_VSEL, v, sizeof(v)) == kIOReturnSuccess;
	ldoKnown = ok ? LDO_ALL : 0;
	if (ok) {
		ldoOn = (uint16_t)((en[0] & 0xf) | (en[1] & 0xf) << 4 | (en[2] & 1) << 8);
		for (unsigned i = 0; i < LDOS; i++) {
			ldoVsel[i] = v[2 * i];
		}
	}
	return ok;
}

/* LDO n's enable and active voltage read into the copy, under lock, in two one-byte transfers. */
bool
RK817::readLDO(unsigned n)
{
	uint8_t en, v;
	uint16_t bit = (uint16_t)(1U << (n - 1));
	if (read((uint8_t)(PMIC_POWER_EN1 + (n - 1) / 4), &en) != kIOReturnSuccess ||
	    read((uint8_t)(PMIC_LDO1_ON_VSEL + 2 * (n - 1)), &v) != kIOReturnSuccess) {
		ldoKnown &= (uint16_t)~bit;
		return false;
	}
	ldoOn = (uint16_t)((ldoOn & ~bit) | (((en >> ((n - 1) % 4)) & 1) << (n - 1)));
	ldoVsel[n - 1] = v;
	ldoKnown |= bit;
	return true;
}

/*
 * Whether a call on LDO n refused for why, or 0 if it was not refused,
 * starts a run of refusals for that reason, under lock; only that call
 * logs it.
 */
bool
RK817::firstRefusal(unsigned n, uint8_t why)
{
	bool first = why != 0 && ldoRefused[n - 1] != why;
	ldoRefused[n - 1] = why;
	return first;
}

bool
RK817::isBuck2(IORegistryEntry *node)
{
	IORegistryEntry *group = node != NULL ? node->copyParentEntry(gIODTPlane) : NULL;
	IORegistryEntry *pmic = group != NULL ? group->copyParentEntry(gIODTPlane) : NULL;
	const char *name = node != NULL ? node->getName(gIODTPlane) : NULL;
	const char *groupName = group != NULL ? group->getName(gIODTPlane) : NULL;
	bool matches = pmic == getProvider() && pmic != NULL && groupName != NULL &&
	    strcmp(groupName, "regulators") == 0 && name != NULL && strcmp(name, "DCDC_REG2") == 0;
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(group);
	return matches;
}

IOReturn
RK817::readBuck2(uint32_t *microvolt)
{
	IOLockLock(lock);
	IOReturn ret = kIOReturnSuccess;
	uint8_t enabled = 0, selector = 0;
	if (stopping) {
		ret = kIOReturnOffline;
	} else if (ldoSlot() == SLOT_NONE) {
		ret = stopping ? kIOReturnOffline : kIOReturnBusy;
	} else if (read(PMIC_POWER_EN0, &enabled) != kIOReturnSuccess ||
	    read(PMIC_BUCK2_ON_VSEL, &selector) != kIOReturnSuccess) {
		ret = kIOReturnBusy;
	}
	if (ret == kIOReturnSuccess && (enabled & BUCK2_ENABLED) != 0) {
		*microvolt = RK817BuckMicrovolt(selector);
	}
	IOLockUnlock(lock);
	return ret;
}

static uint64_t
regulatorNanoseconds(void)
{
    uint64_t value;
    absolutetime_to_nanoseconds(mach_absolute_time(), &value);
    return value;
}

IOReturn
RK817::voteBuck2(IORegistryEntry *node, const struct PieRegulatorVoteRequest *input,
    IOService *client, struct PieRegulatorVoteResult *out)
{
    if (input == NULL || out == NULL || client == NULL || node == NULL)
        return kIOReturnBadArgument;
    struct PieRegulatorVoteRequest request;
    bcopy(input, &request, sizeof(request));
    if (!RK817VoteRequestValid(&request)) return kIOReturnBadArgument;
    if (!(request.operation == kPieRegulatorVoteRelease && node == buckVoteNode) && !isBuck2(node))
        return kIOReturnBadArgument;
    uint32_t minimum, maximum;
    if (!dtNumber(node, "regulator-min-microvolt", &minimum) ||
        !dtNumber(node, "regulator-max-microvolt", &maximum) || minimum == 0 || maximum < minimum)
        return kIOReturnNotReady;
    if ((request.operation == kPieRegulatorVoteCreate || request.operation == kPieRegulatorVoteUpdate) &&
        (request.minimum_microvolt < minimum || request.maximum_microvolt > maximum ||
        request.maximum_microvolt < request.minimum_microvolt)) return kIOReturnBadArgument;
    struct PieRegulatorVoteResult result = {};
    result.version = kPieRegulatorVoteVersion;
    result.size = sizeof(result);
    result.flags = kPieRegulatorVoteFixedBaseline;
    IOReturn ret = kIOReturnSuccess;
    IOService *released = NULL;
    unsigned slot = RK817_VOTES_MAX;
    IOLockLock(lock);
    if (stopping && request.operation != kPieRegulatorVoteRelease) ret = kIOReturnOffline;
    uint8_t enabled = 0, selector = 0;
    if (ret == kIOReturnSuccess && request.operation != kPieRegulatorVoteRelease) {
        if (ldoSlot() == SLOT_NONE || read(PMIC_POWER_EN0, &enabled) != kIOReturnSuccess ||
            read(PMIC_BUCK2_ON_VSEL, &selector) != kIOReturnSuccess) {
            ret = stopping ? kIOReturnOffline : kIOReturnBusy;
        } else {
            result.observed_ns = regulatorNanoseconds();
            result.current_microvolt = (enabled & BUCK2_ENABLED) != 0 ? RK817BuckMicrovolt(selector) : 0;
            bool first = buckVotes.baseline == 0;
            RK817VoteObserve(&buckVotes, result.current_microvolt, minimum, maximum);
            if (first && buckVotes.baseline != 0) {
                buckBaselineObserved = result.observed_ns;
                buckVoteNode = node;
                buckVoteNode->retain();
            }
            result.flags |= kPieRegulatorVoteReadback;
            if (buckVotes.faulted) ret = kIOReturnNotReady;
        }
    }
    for (unsigned i = 0; i < RK817_VOTES_MAX; ++i) {
        if (buckClients[i] != NULL && buckClients[i]->isInactive())
            buckVotes.entries[i].orphaned = true;
        if (request.token != 0 && buckVotes.entries[i].token == request.token) slot = i;
    }
    if (slot != RK817_VOTES_MAX && buckClients[slot] != client) slot = RK817_VOTES_MAX;
    if (ret == kIOReturnSuccess && request.token != 0 && slot == RK817_VOTES_MAX) {
        ret = kIOReturnNotFound;
        slot = RK817_VOTES_MAX;
    }
    if (ret == kIOReturnSuccess && request.token != 0 &&
        request.generation != buckVotes.entries[slot].generation) ret = kIOReturnNotPermitted;
    if (ret == kIOReturnSuccess && request.operation != kPieRegulatorVoteRelease && client->isInactive())
        ret = kIOReturnOffline;
    if (ret == kIOReturnSuccess && request.operation != kPieRegulatorVoteObserve) {
        enum RK817VoteStatus status = RK817VoteChange(&buckVotes, &slot, &request);
        if (status == RK817VoteBadArgument) ret = kIOReturnBadArgument;
        else if (status == RK817VoteNotFound) ret = kIOReturnNotFound;
        else if (status == RK817VoteConflict) ret = kIOReturnNoPower;
        else if (status == RK817VoteNoSpace) ret = kIOReturnNoResources;
        else if (status == RK817VoteStale) ret = kIOReturnNotPermitted;
        else if (request.operation == kPieRegulatorVoteCreate) {
            client->retain();
            buckClients[slot] = client;
        } else if (request.operation == kPieRegulatorVoteRelease) {
            released = buckClients[slot];
            buckClients[slot] = NULL;
            slot = RK817_VOTES_MAX;
        }
    }
    result.baseline_microvolt = buckVotes.baseline;
    result.minimum_microvolt = buckVotes.baseline;
    result.maximum_microvolt = buckVotes.baseline;
    result.baseline_observed_ns = buckBaselineObserved;
    if (buckVotes.faulted) result.flags |= kPieRegulatorVoteFaulted;
    for (unsigned i = 0; i < RK817_VOTES_MAX; ++i) {
        if (buckVotes.entries[i].token == 0) continue;
        ++result.active_votes;
        if (buckVotes.entries[i].orphaned) ++result.orphaned_votes;
    }
    if (slot != RK817_VOTES_MAX) {
        result.token = buckVotes.entries[slot].token;
        result.generation = buckVotes.entries[slot].generation;
        if (buckVotes.entries[slot].orphaned) result.flags |= kPieRegulatorVoteOrphaned;
    }
    bcopy(&result, out, sizeof(result));
    IOLockUnlock(lock);
    OSSafeReleaseNULL(released);
    return ret;
}

/*
 * A codec request, one transfer under lock, once no check is due: at once
 * while BOOST reads off, else in the codec's own slot, as RK817Codec.h says,
 * waited for with the lock let go for CODEC_WAIT_MS at most. Stop, halt,
 * restart and a suspend end the wait. In a suspend a request is served or
 * refused at once, as boostSuspend says. The caller's request is copied, so
 * that the registers checked are the registers used.
 */
IOReturn
RK817::codecRegisters(struct PieRK817CodecRequest *request)
{
	if (request == NULL) {
		return kIOReturnBadArgument;
	}
	struct PieRK817CodecRequest r;
	bcopy(request, &r, sizeof(r));
	if (!RK817CodecValid(&r)) {
		return kIOReturnBadArgument;
	}
	uint64_t end;
	clock_interval_to_deadline(CODEC_WAIT_MS, kMillisecondScale, &end);
	IOLockLock(lock);
	enum RK817CodecStep step;
	while ((step = RK817CodecNext(&codec, stopping, checkDue(), boostOff(), mach_absolute_time(), end)) == RK817CodecWait) {
		IOLockSleepDeadline(lock, &checkAt, end, THREAD_UNINT);
	}
	IOReturn ret = step == RK817CodecBusy ? kIOReturnBusy : kIOReturnNotReady;
	if (step == RK817CodecGo) {
		ret = r.write ? bus->writeRegisters(address, r.first, r.values, r.count) :
		    bus->readRegisters(address, r.first, r.values, r.count);
	}
	IOLockUnlock(lock);
	if (ret == kIOReturnSuccess && !r.write) {
		bcopy(r.values, request->values, r.count);
	}
	return ret;
}

IOReturn
RK817::callPlatformFunction(const OSSymbol *name, bool wait, void *node, void *microvolt,
    void *reserved1, void *reserved2)
{
    if (name != NULL && name->isEqualTo(kPieRegulatorVote)) {
        return voteBuck2(static_cast<IORegistryEntry *>(node),
            static_cast<const struct PieRegulatorVoteRequest *>(microvolt),
            static_cast<IOService *>(reserved1), static_cast<struct PieRegulatorVoteResult *>(reserved2));
    }
	if (name != NULL && name->isEqualTo(kPieRegulatorGetVoltage)) {
		if (node == NULL || microvolt == NULL || reserved1 != NULL || reserved2 != NULL)
			return kIOReturnBadArgument;
		return getVoltage(static_cast<IORegistryEntry *>(node), static_cast<uint32_t *>(microvolt));
	}
	if (name != NULL && name->isEqualTo(kPieRK817Codec)) {
		if (microvolt != NULL || reserved1 != NULL || reserved2 != NULL) {
			return kIOReturnBadArgument;
		}
		return codecRegisters(static_cast<struct PieRK817CodecRequest *>(node));
	}
	return super::callPlatformFunction(name, wait, node, microvolt, reserved1, reserved2);
}

/*
 * The LDOs' registers are read at start and kept, and getVoltage answers
 * from them. setVoltage writes and reads back. A call's transfers, and
 * reads that refill an LDO's registers once a transfer has failed, are
 * made under lock in a slot that ldoSlot gives: at once while BOOST reads
 * off, and while BOOST is on and the charger has no USB power, in slots of
 * two one-byte transfers at least 250 ms apart. So within BOOST's bound they
 * and the key's delay the follower by at most one such slot. A call that gets no slot is refused with
 * kIOReturnBusy, and so is one whose refill fails. A write that waited for
 * its slot checks the copy again: one that another call cleared meanwhile
 * is read again in the slot while BOOST is off, and the call is refused
 * while it is on, for its caller to try again. A write whose read-back
 * confirms it marks the copy known. The first call of a run of refusals on
 * an LDO logs why. Every call is refused once stop has begun.
 */
IOReturn
RK817::getVoltage(IORegistryEntry *node, uint32_t *microvolt)
{
	if (microvolt == NULL) return kIOReturnBadArgument;
	*microvolt = 0;
	if (isBuck2(node)) return readBuck2(microvolt);
	unsigned n = ldo(node);
	if (n == 0) {
		return kIOReturnUnsupported;
	}
	uint16_t bit = (uint16_t)(1U << (n - 1));
	IOLockLock(lock);
	IOReturn ret = kIOReturnSuccess;
	uint8_t why = 0;
	if (!stopping && !(ldoKnown & bit)) {
		int slot = ldoSlot();
		if (slot == SLOT_NONE) {
			ret = kIOReturnBusy;
			why = REFUSED_BOOST;
		} else if (!(slot == SLOT_OFF ? readLDOs() : readLDO(n))) {
			ret = kIOReturnBusy;
			why = REFUSED_UNREAD;
		}
	}
	if (stopping) {
		ret = kIOReturnOffline;
		why = 0;
	}
	uint32_t code = ldoVsel[n - 1] & LDO_VSEL;
	bool on = (ldoOn >> (n - 1)) & 1;
	bool log = firstRefusal(n, why);
	IOLockUnlock(lock);
	if (log) {
		IOLog("RK817: LDO%u not read %s\n", n, why == REFUSED_UNREAD ? "as the LDO registers did not read" :
		    "while BOOST may be on");
	}
	if (ret == kIOReturnSuccess) {
		*microvolt = !on ? 0 : LDO_MIN_UV + LDO_STEP_UV * (code < LDO_VSEL_MAX ? code : LDO_VSEL_MAX);
	}
	return ret;
}

/*
 * An LDO's active voltage, in 25 mV steps from 0.6 V to 3.4 V within the
 * node's limits; its current limit is kept. An LDO that is off is left
 * off, with kIOReturnNotReady.
 */
IOReturn
RK817::setVoltage(IORegistryEntry *node, uint32_t microvolt)
{
	unsigned n = ldo(node);
	uint32_t low, high;
	if (n == 0) {
		return kIOReturnUnsupported;
	}
	if (!dtNumber(node, "regulator-min-microvolt", &low) || !dtNumber(node, "regulator-max-microvolt", &high) ||
	    microvolt < low || microvolt > high || microvolt < LDO_MIN_UV ||
	    microvolt > LDO_MIN_UV + LDO_STEP_UV * LDO_VSEL_MAX || (microvolt - LDO_MIN_UV) % LDO_STEP_UV != 0) {
		return kIOReturnBadArgument;
	}
	uint8_t reg = (uint8_t)(PMIC_LDO1_ON_VSEL + 2 * (n - 1));
	uint8_t code = (uint8_t)((microvolt - LDO_MIN_UV) / LDO_STEP_UV), v;
	uint16_t bit = (uint16_t)(1U << (n - 1));
	IOLockLock(lock);
	IOReturn ret = kIOReturnSuccess;
	uint8_t why = 0;
	if (!stopping && !(ldoKnown & bit)) {
		int slot = ldoSlot();
		if (slot == SLOT_NONE) {
			ret = kIOReturnBusy;
			why = REFUSED_BOOST;
		} else if (!(slot == SLOT_OFF ? readLDOs() : readLDO(n))) {
			ret = kIOReturnBusy;
			why = REFUSED_UNREAD;
		}
	}
	int slot = SLOT_NONE;
	if (ret == kIOReturnSuccess && !stopping && (ldoOn & bit) && (ldoVsel[n - 1] & LDO_VSEL) != code) {
		slot = ldoSlot();
		if (slot == SLOT_NONE) {
			ret = kIOReturnBusy;
			why = REFUSED_BOOST;
		} else if (!(ldoKnown & bit) && !(slot == SLOT_OFF && readLDOs())) {
			ret = kIOReturnBusy;
			why = slot == SLOT_OFF ? REFUSED_UNREAD : REFUSED_BOOST;
		}
	}
	if (ret == kIOReturnSuccess && !stopping && !(ldoOn & bit)) {
		ret = kIOReturnNotReady;
	} else if (ret == kIOReturnSuccess && !stopping && slot != SLOT_NONE && (ldoVsel[n - 1] & LDO_VSEL) != code) {
		v = (uint8_t)((ldoVsel[n - 1] & ~LDO_VSEL) | code);
		ret = bus->writeRegisters(address, reg, &v, 1);
		if (ret == kIOReturnSuccess) {
			ret = read(reg, &v);
		}
		if (ret == kIOReturnSuccess) {
			ldoVsel[n - 1] = v;
			ldoKnown |= bit;
			ret = (v & LDO_VSEL) == code ? kIOReturnSuccess : kIOReturnIOError;
		} else {
			ldoKnown &= (uint16_t)~bit;
		}
	}
	if (stopping) {
		ret = kIOReturnOffline;
		why = 0;
	}
	bool log = firstRefusal(n, why);
	IOLockUnlock(lock);
	if (log) {
		IOLog("RK817: LDO%u left as it is %s\n", n,
		    why == REFUSED_UNREAD ? "as the LDO registers did not read" : "while BOOST may be on");
	} else if (ret == kIOReturnNotReady) {
		IOLog("RK817: LDO%u is off, and is left off\n", n);
	}
	return ret;
}

/* The LDOs' enables and active voltages as start read them, or why it did not. */
void
RK817::logLDOs(bool tried)
{
	if (ldoKnown != LDO_ALL) {
		IOLog("RK817: the LDOs %s\n", tried ? "cannot be read" : "are not read while BOOST may be on");
		return;
	}
	char line[80];
	size_t at = 0;
	for (unsigned i = 0; i < LDOS && at < sizeof(line); i++) {
		uint32_t code = ldoVsel[i] & LDO_VSEL;
		if ((ldoOn >> i) & 1) {
			at += (size_t)snprintf(line + at, sizeof(line) - at, " %u",
			    (LDO_MIN_UV + LDO_STEP_UV * (code < LDO_VSEL_MAX ? code : LDO_VSEL_MAX)) / 1000);
		} else {
			at += (size_t)snprintf(line + at, sizeof(line) - at, " off");
		}
	}
	IOLog("RK817: LDO1 to LDO9 at%s mV\n", line);
}

#pragma mark IOService

/* False if the children of parent cannot be walked. Else child is the one named name, retained, or NULL. */
static bool
childNamed(IORegistryEntry *parent, const char *name, IORegistryEntry **child)
{
	OSIterator *it = parent->getChildIterator(gIODTPlane);
	*child = NULL;
	if (it == NULL) {
		return false;
	}
	do {
		OSSafeReleaseNULL(*child);
		it->reset();
		for (OSObject *o; *child == NULL && (o = it->getNextObject()) != NULL;) {
			IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
			const char *n = e != NULL ? e->getName(gIODTPlane) : NULL;
			if (n != NULL && strcmp(n, name) == 0) {
				*child = e;
				e->retain();
			}
		}
	} while (*child == NULL && !it->isValid());
	it->release();
	return true;
}

/* The rule for BOOST in the device tree. A walk that fails is not taken for a missing node. */
static uint8_t
findBoost(IORegistryEntry *pmic)
{
	for (int tries = 0; tries < WALK_TRIES; tries++) {
		if (tries != 0) {
			IOSleep(WALK_RETRY_MS);
		}
		IORegistryEntry *regulators = NULL, *node = NULL;
		bool walked = childNamed(pmic, "regulators", &regulators) &&
		    (regulators == NULL || childNamed(regulators, "BOOST", &node));
		uint8_t rule = node == NULL ? BOOST_NONE : node->getProperty("regulator-always-on") != NULL ?
		    BOOST_FOLLOWS : BOOST_KEPT_OFF;
		OSSafeReleaseNULL(node);
		OSSafeReleaseNULL(regulators);
		if (walked) {
			return rule;
		}
	}
	IOLog("RK817: the device tree cannot be walked for BOOST\n");
	return BOOST_KEPT_OFF;
}

bool
RK817::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	lock = IOLockAlloc();
	rtcLock = IOLockAlloc();
	if (lock == NULL || rtcLock == NULL) {
		return false;
	}
	lastUsb = -1;
	clock_interval_to_deadline(GUARD_GRACE_MS, kMillisecondScale, &guardFrom);
	bus = OSDynamicCast(RKI2C, provider->getProvider());
	OSData *reg = OSDynamicCast(OSData, provider->getProperty("pieboot,bus-reg"));
	uint64_t a = reg != NULL && reg->getLength() >= 16 ? *(const uint64_t *)reg->getBytesNoCopy() : ~0ULL;
	if (bus == NULL || a > 0x7f) {
		IOLog("RK817: %s: no I2C bus or address\n", provider->getName());
		bus = NULL;
		return false;
	}
	bus->retain();
	address = (uint8_t)a;
	uint32_t hz = 0;
	dtNumber(bus->getProvider(), "clock-frequency", &hz);
	hz = hz == 0 || hz > 100000 ? 100000 : hz;
	clock_interval_to_absolutetime_interval(RK817CodecBurstMicroseconds(hz), kMicrosecondScale, &codecBurst);

	uint8_t id[2], en3, sys, chrg;
	IOReturn ret = kIOReturnError;
	for (int tries = 0; ret != kIOReturnSuccess && tries < NAME_TRIES; tries++) {
		if (tries != 0) {
			IOSleep(NAME_RETRY_MS);
		}
		ret = bus->readRegisters(address, PMIC_CHIP_NAME, id, sizeof(id));
	}
	if (ret != kIOReturnSuccess || id[0] != CHIP_NAME_HIGH || (id[1] >> 4) != CHIP_NAME_LOW) {
		IOLog("RK817: %s at 0x%02x: no RK817 (0x%x, chip 0x%02x%02x)\n", provider->getName(), address, ret,
		    ret == kIOReturnSuccess ? id[0] : 0, ret == kIOReturnSuccess ? id[1] : 0);
		return false;
	}
	if (read(PMIC_POWER_EN3, &en3) != kIOReturnSuccess || read(PMIC_SYS_STS, &sys) != kIOReturnSuccess ||
	    read(PMIC_CHRG_STS, &chrg) != kIOReturnSuccess) {
		IOLog("RK817: %s at 0x%02x, version %u; cannot read the power state\n", provider->getName(), address,
		    id[1] & 0xf);
	} else {
		IOLog("RK817: %s at 0x%02x, version %u; POWER_EN3 0x%02x, SYS_STS 0x%02x, CHRG_STS 0x%02x\n",
		    provider->getName(), address, id[1] & 0xf, en3, sys, chrg);
	}

	/*
	 * BOOST first: turned off now if it must be, before anything else is
	 * done. start counts as the follower from before a halt can be told of
	 * until there is one. Nothing else calls in before that but that notice:
	 * the service is not registered, and the key work, the battery's thread
	 * and the suspend and power-off hooks come later.
	 */
	boostRule = findBoost(provider);
	IOLockLock(lock);
	if (boostRule == BOOST_NONE) {
		checkAt = UINT64_MAX;
	} else {
		check(false);
		threads++;
	}
	IOLockUnlock(lock);
	haltNotifier = registerPrioritySleepWakeInterest(&RK817::haltRestart, this);
	if (haltNotifier == NULL) {
		IOLog("RK817: no notice of halt or restart; its threads run on through them\n");
		boostRule = boostRule == BOOST_NONE ? BOOST_NONE : BOOST_KEPT_OFF;
	}
	if (boostRule == BOOST_KEPT_OFF) {
		IOLog("RK817: BOOST is kept off%s\n", sBoost == 0 ? "" : ", but has not read off yet");
	}
	setInputLimit();

	/*
	 * The LDOs' registers, and SYS_CFG3, ON_SOURCE and OFF_SOURCE, are read
	 * while BOOST reads off, or once the check above has read the charger's
	 * status without USB power: the follower's first check comes without a
	 * pause, so BOOST's 200 ms hold from that check on. ON_SOURCE and
	 * OFF_SOURCE say what last switched the PMIC on and off: OFF_SOURCE bit 3
	 * is DEV_OFF.
	 */
	IOLockLock(lock);
	bool tried = boostOff() || lastUsb == 0;
	uint8_t sources[3];
	bool sourced = false;
	if (tried) {
		readLDOs();
		sourced = bus->readRegisters(address, PMIC_SYS_CFG3, sources, sizeof(sources)) == kIOReturnSuccess;
	}
	IOLockUnlock(lock);
	logLDOs(tried);
	if (sourced) {
		IOLog("RK817: SYS_CFG3 0x%02x, ON_SOURCE 0x%02x, OFF_SOURCE 0x%02x\n", sources[0], sources[1], sources[2]);
	} else {
		IOLog("RK817: SYS_CFG3, ON_SOURCE and OFF_SOURCE %s\n",
		    tried ? "cannot be read" : "are not read while BOOST may be on");
	}

	if (boostRule != BOOST_NONE) {
		startFollower();
	}
	bool found = batteryFound(provider);
	keyStart(provider);
	powerOffSet = rpi_set_power_off(&RK817::powerOffHandler, this);
	if (keyNotifier != NULL && onRG353V()) {
		rtcIntOff = 0;
		IORegistryEntry *regs = RKChildNamed(provider, "regulators");
		sleepPolicy(regs);
		OSSafeReleaseNULL(regs);
		findCpuRegulator(provider);
		sleepSet = rpi_add_suspend_hook(100, &RK817::pmicSleepHandler, this);
		if (sleepSet) {
			RKReserveGPIOLine(0, 2, "pmic-sleep");
		}
		rtcSet = sleepSet && rpi_set_rtc(&RK817::rtcHandler, this);
		if (rtcSet && sRTCLock == NULL) {
			sRTCLock = IOLockAlloc();
		}
		if (rtcSet && sRTCLock != NULL && sRTC == NULL) {
			IOLockLock(sRTCLock);
			sRTC = this;
			IOLockUnlock(sRTCLock);
			sysctl_register_oid(&sysctl__debug_pie_rtc_alarm);
		}
	}
	if (!powerOffSet) {
		IOLog("RK817: the platform takes no power-off; a halt leaves the board on\n");
	}
	if (!found) {
		IOLog("RK817: no charger or battery in the device tree\n");
	} else if (!startThread(&RK817::batteryThread, "RK817 battery")) {
		IOLog("RK817: no thread for the battery\n");
	}

	registerService();
	return true;
}

/*
 * stopping set, before anything is woken, and the threads waited for. From
 * then on BOOST is not turned on and nobody else gets the bus. The follower
 * turns BOOST off before it ends, with why in its log.
 */
void
RK817::endThreads(const char *why)
{
	IOLockLock(lock);
	if (!stopping) {
		ending = why;
		stopping = true;
	}
	IOLockWakeup(lock, &stopping, false);
	IOLockWakeup(lock, &checkAt, false);
	IOLockWakeup(lock, &suspend, false);
	while (threads != 0) {
		IOLockSleep(lock, &threads, THREAD_UNINT);
	}
	IOLockUnlock(lock);
}

/*
 * At halt and restart the threads end as at stop, so that BOOST is off
 * before the system goes: nothing turns it off in the firmware, or before
 * the next kernel's RK817 starts. A restart then cannot cut a battery
 * poll's transfer either.
 */
IOReturn
RK817::haltRestart(void *target, void *refCon, UInt32 messageType, IOService *provider, void *argument,
    vm_size_t size)
{
	(void)refCon;
	(void)provider;
	(void)argument;
	(void)size;
	if (messageType == kIOMessageSystemWillPowerOff) {
		((RK817 *)target)->endThreads(": the system is halting");
		((RK817 *)target)->keyQuiesce();
	} else if (messageType == kIOMessageSystemWillRestart) {
		((RK817 *)target)->endThreads(": the system is restarting");
		((RK817 *)target)->keyQuiesce();
	}
	return kIOReturnSuccess;
}

/*
 * At a halt, last, from the platform expert: the board switched off with
 * the PMIC's DEV_OFF, once every driver has had its shutdown notices and
 * the power tree is quiet. The threads end first, as at the halt notice,
 * which has ended them already unless it was not sent. Under lock, BOOST is
 * read back off, and 300 ms pass for its 5 V on the socket to fall: the
 * RK817 may start again at DEV_OFF while it sees that 5 V, as it does with
 * USB power. Each try reads BOOST again, and if it is on turns it off and
 * waits again. A BOOST that does not turn off does not stop the try, as
 * DEV_OFF ends it too. Then SYS_CFG3 is read and written back with DEV_OFF
 * set: RST_FUN, SLP_POL and SLP_FUN as read, the DEV_RST and DEV_SLP commands
 * 0. It is not written without a read in the same try. The power goes within
 * 100 ms of a write that takes. Tries go on for 1 s, 15 ms after a transfer that
 * failed and 100 ms after a write. False, logged, if the board is still on
 * after them: the halt then goes on as it would without this.
 */
bool
RK817::powerOff(void)
{
	endThreads(": the system is halting");
	keyQuiesce();
	IOLockLock(lock);
	if (boostRule != BOOST_NONE && !turnOff(": the system is halting")) {
		IOLog("RK817: BOOST does not read off; the RK817 may start again\n");
	}
	IOSleep(OFF_SETTLE_MS);
	if (usbPower(~0ULL) == 1) {
		IOLog("RK817: the charger has USB power; the RK817 may start again, into the loader's charge mode\n");
	}
	uint64_t deadline;
	clock_interval_to_deadline(OFF_TRY_MS, kMillisecondScale, &deadline);
	IOReturn ret = kIOReturnError;
	unsigned tries = 0, writes = 0;
	bool readOnce = false;
	do {
		uint8_t cfg, v;
		tries++;
		if (boostRule != BOOST_NONE && readBoost() != 0 && turnOff(": the system is halting")) {
			IOSleep(OFF_SETTLE_MS);
		}
		if ((ret = read(PMIC_SYS_CFG3, &cfg)) != kIOReturnSuccess) {
			IOSleep(OFF_RETRY_MS);
			continue;
		}
		v = (uint8_t)((cfg & SYS_CFG3_KEEP) | SYS_CFG3_DEV_OFF);
		if (!readOnce) {
			IOLog("RK817: switching the board off: SYS_CFG3 reads 0x%02x, writing 0x%02x\n", cfg, v);
			readOnce = true;
		}
		if ((ret = bus->writeRegisters(address, PMIC_SYS_CFG3, &v, 1)) != kIOReturnSuccess) {
			IOSleep(OFF_RETRY_MS);
			continue;
		}
		IOSleep(OFF_CHECK_MS);
		if (writes++ == 0) {
			IOLog("RK817: DEV_OFF written as 0x%02x, but the board is still on\n", v);
		}
	} while (mach_absolute_time() < deadline);
	IOLockUnlock(lock);
	if (!readOnce) {
		IOLog("RK817: SYS_CFG3 does not read: 0x%x; DEV_OFF not written\n", ret);
	} else if (writes == 0) {
		IOLog("RK817: DEV_OFF not written: 0x%x\n", ret);
	}
	IOLog("RK817: THE BOARD DID NOT POWER OFF in 1 s, %u tries; the halt timer or the watchdog restarts it\n", tries);
	return false;
}

bool
RK817::powerOffHandler(void *arg)
{
	return ((RK817 *)arg)->powerOff();
}

void
RK817::stop(IOService *provider)
{
	if (rtcSet) {
		rpi_set_rtc(NULL, NULL);
		rtcSet = false;
	}
	if (sleepSet) {
		rpi_remove_suspend_hook(&RK817::pmicSleepHandler, this);
		sleepSet = false;
	}
	endThreads(": its driver has stopped");
	keyQuiesce();
	if (sRTCLock != NULL && sRTC == this) {
		IOLockLock(sRTCLock);
		sRTC = NULL;
		IOLockUnlock(sRTCLock);
		sysctl_unregister_oid(&sysctl__debug_pie_rtc_alarm);
	}
	if (powerOffSet) {
		rpi_set_power_off(NULL, NULL);
		powerOffSet = false;
	}
	if (haltNotifier != NULL) {
		haltNotifier->remove();
		haltNotifier = NULL;
	}
	keyFinish();
	super::stop(provider);
}

void
RK817::free(void)
{
    for (unsigned i = 0; i < RK817_VOTES_MAX; ++i) OSSafeReleaseNULL(buckClients[i]);
    OSSafeReleaseNULL(buckVoteNode);
	OSSafeReleaseNULL(battery);
	OSSafeReleaseNULL(bus);
	if (lock != NULL) {
		IOLockFree(lock);
		lock = NULL;
	}
	if (rtcLock != NULL) {
		IOLockFree(rtcLock);
		rtcLock = NULL;
	}
	super::free();
}
