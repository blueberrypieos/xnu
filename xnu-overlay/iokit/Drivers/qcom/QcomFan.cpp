/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <PieGPIOKernel.h>
#include <kern/thread.h>
#include <libkern/OSByteOrder.h>
#include <os/atomic_private.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "../rpi/RPiPlatform.h"
#include "QcomFanPolicy.h"
#include "QcomRegisters.h"
#include "QcomSPMI.h"
#include "QcomTSENS.h"

enum {
	PWM_CHIP        = 5,
	PWM_CHANNEL     = 4,
	PWM             = 0xBD00,
	PWM_SIZE_CLOCK  = PWM + 0x41,
	CLOCK_19M2      = 3U << 0,
	SIZE_CLOCK_MASK = 7,
	PWM_DIVIDE      = PWM + 0x42,
	DIVIDE_BY_3     = 1U << 5,
	DIVIDE_BY_4     = 2U << 0,
	DIVIDE_MASK     = 0x67,
	PWM_TYPE        = PWM + 0x43,
	TYPE_NO_GLITCH  = 1U << 5,
	PWM_VALUE_LOW   = PWM + 0x44,
	PWM_VALUE_HIGH  = PWM + 0x45,
	PWM_CONTROL     = PWM + 0x46,
	CONTROL_ON      = 1U << 7,
	CONTROL_PWM     = 1U << 2,
	CONTROL_MASK    = 0x86,
	PWM_SYNC        = PWM + 0x47,

	PIN_CHIP        = 4,
	PIN             = 0xC900,
	PIN_MODE        = PIN + 0x40,
	MODE_OUTPUT     = 1,
	PIN_SUPPLY      = PIN + 0x41,
	PIN_PULL        = PIN + 0x42,
	PULL_NONE       = 5,
	PIN_SOURCE      = PIN + 0x44,
	SOURCE_FUNCTION = 2,
	PIN_DRIVE       = PIN + 0x45,
	DRIVE_LOW       = 3,
	PIN_ENABLE      = PIN + 0x46,
	ENABLE_ON       = 1U << 7,

	BLOCK_TYPE      = 0x04,
	TYPE_PWM        = 0x13,
	SUBTYPE_PWM     = 0x0B,
	TYPE_PIN        = 0x10,
	SUBTYPE_LV      = 0x10,
	SUBTYPE_MV      = 0x11,

	PERIOD_NS       = 40000,
	STEPS           = 64,
	DUTY_MAX        = 255,

	POLL_MS         = 2000,
};

static IOLock *sLock;
static struct QcomFanPolicy sPolicy;
static uint8_t sDuty[kQcomFanStates];
static int sHeld = kQcomFanAutomatic;
static int sShown = -1;
static bool sStopped;
static uint32_t sReady;
static IOService *sBank;
static uint32_t sLine;

static uint8_t
pwmValue(unsigned duty)
{
	return (uint8_t)MIN((duty * STEPS + DUTY_MAX / 2) / DUTY_MAX, STEPS - 1);
}

static bool
writeDuty(uint8_t value)
{
	return QcomSPMIWrite(PWM_CHIP, PWM_VALUE_LOW, value) == kIOReturnSuccess &&
	       QcomSPMIWrite(PWM_CHIP, PWM_SYNC, 1) == kIOReturnSuccess;
}

static bool
setUpHardware(unsigned duty)
{
	struct Step {
		uint8_t chip;
		uint16_t address;
		uint8_t mask, value;
	};
	const Step steps[] = {
		{ PWM_CHIP, PWM_VALUE_HIGH, 1, 0 },
		{ PWM_CHIP, PWM_VALUE_LOW, 0xFF, pwmValue(duty) },
		{ PWM_CHIP, PWM_SYNC, 0xFF, 1 },
		{ PWM_CHIP, PWM_SIZE_CLOCK, SIZE_CLOCK_MASK, CLOCK_19M2 },
		{ PWM_CHIP, PWM_DIVIDE, DIVIDE_MASK, DIVIDE_BY_3 | DIVIDE_BY_4 },
		{ PWM_CHIP, PWM_TYPE, TYPE_NO_GLITCH, TYPE_NO_GLITCH },
		{ PWM_CHIP, PWM_CONTROL, CONTROL_MASK, CONTROL_ON | CONTROL_PWM },
		{ PIN_CHIP, PIN_SUPPLY, 0xFF, 0 },
		{ PIN_CHIP, PIN_PULL, 0xFF, PULL_NONE },
		{ PIN_CHIP, PIN_DRIVE, 0xFF, DRIVE_LOW },
		{ PIN_CHIP, PIN_SOURCE, 0xFF, SOURCE_FUNCTION },
		{ PIN_CHIP, PIN_MODE, 0xFF, MODE_OUTPUT },
		{ PIN_CHIP, PIN_ENABLE, 0xFF, ENABLE_ON },
	};
	uint8_t saved[sizeof(steps) / sizeof(steps[0])];
	for (unsigned i = 0; i < sizeof(saved); i++) {
		const Step &step = steps[i];
		if (step.address != PWM_SYNC &&
		    QcomSPMIRead(step.chip, step.address, &saved[i], 1) != kIOReturnSuccess) {
			return false;
		}
	}
	unsigned done = 0;
	for (const Step &step : steps) {
		uint8_t value = step.value;
		if (step.address != PWM_SYNC) {
			value |= saved[done] & ~step.mask;
		}
		done++;
		if (QcomSPMIWrite(step.chip, step.address, value) != kIOReturnSuccess) {
			goto restore;
		}
	}
	if (PieGPIOCall(sBank, kPieGPIOSetOutput, (void *)(uintptr_t)sLine, (void *)1, (void *)"QcomFan") == kIOReturnSuccess) {
		return true;
	}
restore:
	bool ok = true;
	while (done > 0) {
		const Step &step = steps[--done];
		if (step.address != PWM_SYNC && QcomSPMIWrite(step.chip, step.address, saved[done]) != kIOReturnSuccess) {
			ok = false;
		}
	}
	if (QcomSPMIWrite(PWM_CHIP, PWM_SYNC, 1) != kIOReturnSuccess || !ok) {
		IOLog("QcomFan: cannot restore fan settings\n");
	}
	return false;
}

static bool
apply(void)
{
	unsigned state = sPolicy.effective(sHeld);
	if (sShown == (int)state) {
		return true;
	}
	static bool started, failed;
	bool ok = started ? writeDuty(pwmValue(sDuty[state])) : setUpHardware(sDuty[state]);
	if (!ok) {
		if (!failed) {
			IOLog("QcomFan: cannot set state %u\n", state);
		}
		failed = true;
		if (started && !writeDuty(pwmValue(sDuty[sPolicy.top()]))) {
			sShown = -1;
		} else {
			sShown = started ? (int)sPolicy.top() : -1;
		}
		return false;
	}
	failed = false;
	started = true;
	sShown = (int)state;
	return true;
}

enum { FAN_STATE, FAN_MAX_STATE, FAN_DUTY, FAN_OVERRIDE };

static int
sysctl_fan SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	if (!os_atomic_load(&sReady, acquire)) {
		return ENOENT;
	}
	int value = 0, changed = 0;
	IOLockLock(sLock);
	switch (arg2) {
	case FAN_STATE: value = sShown; break;
	case FAN_MAX_STATE: value = (int)sPolicy.top(); break;
	case FAN_DUTY: value = sShown < 0 ? -1 : sDuty[sShown]; break;
	case FAN_OVERRIDE: value = sHeld; break;
	}
	IOLockUnlock(sLock);
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (arg2 != FAN_OVERRIDE) {
		return EPERM;
	}
	if (value < kQcomFanAutomatic || value > (int)sPolicy.top()) {
		return EINVAL;
	}
	IOLockLock(sLock);
	sHeld = value;
	int mc = QcomTSENSHottest();
	if (sStopped || mc == kQcomFanUnknown || mc >= sPolicy.trip[sPolicy.top()] ||
	    (sPolicy.state == 0 && mc >= sPolicy.trip[1])) {
		sPolicy.next(sStopped ? kQcomFanUnknown : mc);
	}
	bool ok = apply();
	IOLockUnlock(sLock);
	return ok ? 0 : EIO;
}

SYSCTL_DECL(_hw_thermal);
SYSCTL_OID(_hw_thermal, OID_AUTO, fan_state, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, FAN_STATE,
    sysctl_fan, "I", "the fan's state, -1 if unknown");
SYSCTL_OID(_hw_thermal, OID_AUTO, fan_max_state, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL,
    FAN_MAX_STATE, sysctl_fan, "I", "the fan's top state");
SYSCTL_OID(_hw_thermal, OID_AUTO, fan_duty, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, FAN_DUTY,
    sysctl_fan, "I", "the fan's duty, out of 255, -1 if unknown");
SYSCTL_OID(_hw_thermal, OID_AUTO, fan_override, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL,
    FAN_OVERRIDE, sysctl_fan, "I", "minimum fan state, -1 for automatic");

class QcomFan : public IOService
{
	OSDeclareDefaultStructors(QcomFan);

	static void fanThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) override;
	virtual void stop(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomFan, IOService);

static unsigned
readCells(IORegistryEntry *node, const char *name, uint32_t *cells, unsigned most)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(name));
	unsigned count = data != NULL ? data->getLength() / 4 : 0;
	if (count > most || (data != NULL && data->getLength() % 4 != 0)) {
		return 0;
	}
	for (unsigned i = 0; i < count; i++) {
		cells[i] = OSReadBigInt32(data->getBytesNoCopy(), i * 4);
	}
	return count;
}

static bool
readNode(IORegistryEntry *node)
{
	uint32_t pwm[3], levels[kQcomFanStates], trips[kQcomFanStates], pin[3];
	unsigned count = readCells(node, "cooling-levels", levels, kQcomFanStates);
	if (readCells(node, "pwms", pwm, 3) != 3 || pwm[1] != PWM_CHANNEL || pwm[2] != PERIOD_NS ||
	    readCells(node, "enable-gpios", pin, 3) != 3 || pin[1] != 69 || pin[2] != 0 || count < 2 ||
	    levels[count - 1] != DUTY_MAX ||
	    readCells(node, "pie,trip-temperatures", trips, kQcomFanStates) != count - 1) {
		return false;
	}
	sPolicy.count = count;
	for (unsigned i = 0; i < count; i++) {
		if (levels[i] > DUTY_MAX || (i == 0 ? levels[0] != 0 : levels[i] <= levels[i - 1] || pwmValue(levels[i]) == 0)) {
			return false;
		}
		sDuty[i] = (uint8_t)levels[i];
		sPolicy.trip[i] = i == 0 ? 0 : (int)trips[i - 1];
	}
	IORegistryEntry *lpg = QcomCopyNode("qcom,pm8150l-lpg");
	IORegistryEntry *tlmm = QcomCopyNode("qcom,sm8250-pinctrl");
	uint32_t handle = 0;
	bool found = PieGPIOReadPHandle(lpg, &handle) && handle == pwm[0] && PieGPIOReadPHandle(tlmm, &handle);
	OSSafeReleaseNULL(lpg);
	OSSafeReleaseNULL(tlmm);
	if (!found || handle != pin[0] || !sPolicy.valid()) {
		return false;
	}
	OSData *data = OSDynamicCast(OSData, node->getProperty("enable-gpios"));
	if (data == NULL || data->getLength() != 12) {
		return false;
	}
	bool low = false;
	sBank = PieGPIOCopyLineController((const uint8_t *)data->getBytesNoCopy(), &sLine, &low, kPieGPIOWaitNs);
	return sBank != NULL && !low;
}

static bool
checkBlocks(void)
{
	uint8_t pwm[2], pin[2];
	return QcomSPMIRead(PWM_CHIP, PWM + BLOCK_TYPE, pwm, 2, true) == kIOReturnSuccess &&
	       QcomSPMIRead(PIN_CHIP, PIN + BLOCK_TYPE, pin, 2, true) == kIOReturnSuccess &&
	       pwm[0] == TYPE_PWM && pwm[1] == SUBTYPE_PWM && pin[0] == TYPE_PIN &&
	       (pin[1] == SUBTYPE_LV || pin[1] == SUBTYPE_MV);
}

void
QcomFan::fanThread(void *arg, wait_result_t wr)
{
	(void)wr;
	QcomFan *self = (QcomFan *)arg;
	bool reported = false;
	while (!self->isInactive()) {
		IORegistryEntry *node = QcomCopyNode("pwm-fan");
		bool found = node != NULL && readNode(node);
		OSSafeReleaseNULL(node);
		if (found && checkBlocks()) {
			break;
		}
		OSSafeReleaseNULL(sBank);
		if (!reported) {
			IOLog("QcomFan: waiting for fan or PM8150L\n");
			reported = true;
		}
		IOSleep(POLL_MS);
	}
	if (sBank != NULL) {
		os_atomic_store(&sReady, 1, release);
		for (;;) {
			IOLockLock(sLock);
			bool done = sStopped || self->isInactive();
			sPolicy.next(done ? kQcomFanUnknown : QcomTSENSHottest());
			apply();
			IOLockUnlock(sLock);
			if (done) {
				break;
			}
			IOSleep(POLL_MS);
		}
	}
	self->release();
	thread_terminate(current_thread());
}

void
QcomFan::stop(IOService *provider)
{
	IOLockLock(sLock);
	sStopped = true;
	if (os_atomic_load(&sReady, acquire)) {
		sPolicy.next(kQcomFanUnknown);
		apply();
	}
	IOLockUnlock(sLock);
	super::stop(provider);
}

bool
QcomFan::start(IOService *provider)
{
	if (!super::start(provider) || sLock != NULL) {
		return false;
	}
	sLock = IOLockAlloc();
	if (sLock == NULL || !RKStartThread(this, &QcomFan::fanThread, "QcomFan")) {
		if (sLock != NULL) {
			IOLockFree(sLock);
			sLock = NULL;
		}
		IOLog("QcomFan: cannot start fan thread\n");
		return false;
	}
	return true;
}
