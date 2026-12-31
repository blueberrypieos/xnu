/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLocks.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "QcomRegisters.h"
#include "QcomSPMI.h"

enum {
	PM8150L         = 5,
	WLED_SWITCH     = 0xD846,
	SWITCH_ON       = 1U << 7,
	WLED_MODULATORS = 0xD950,
	MODULATOR_NEXT  = 0x10,
	MODULATORS      = 2,
	ON_ENABLED      = 1U << 7,
	MODULATOR_WIDTH = 2,
	WIDTH_15        = 1U << 0,
	MODULATOR_LOW   = 3,
	MODULATOR_HIGH  = 4,
	MODULATOR_REGS  = 5,
	WLED_SYNC       = 0xD965,
	LEVELS          = 0xFFF,
};

static IOLock *sLock;
static unsigned sMax;

static uint16_t
modulatorRegister(unsigned m, unsigned reg)
{
	return (uint16_t)(WLED_MODULATORS + m * MODULATOR_NEXT + reg);
}

struct Backlight {
	uint8_t control, modulators;
	unsigned shift, level;
	uint16_t values[MODULATORS];

	bool read(bool starting = false);
	int percent() const;
	bool program(const uint16_t *settings) const;
	bool set(unsigned percent) const;
};

bool
Backlight::read(bool starting)
{
	if (QcomSPMIRead(PM8150L, WLED_SWITCH, &control, 1, starting) != kIOReturnSuccess) {
		return false;
	}
	modulators = 0;
	for (unsigned m = 0; m < MODULATORS; m++) {
		uint8_t regs[MODULATOR_REGS];
		if (QcomSPMIRead(PM8150L, modulatorRegister(m, 0), regs, sizeof(regs), starting) != kIOReturnSuccess) {
			return false;
		}
		if (!(regs[0] & ON_ENABLED)) {
			continue;
		}
		unsigned width = regs[MODULATOR_WIDTH] & WIDTH_15 ? 3 : 0;
		values[m] = (uint16_t)(regs[MODULATOR_HIGH] << 8 | regs[MODULATOR_LOW]);
		if (modulators == 0) {
			shift = width;
			level = values[m] & ((1U << (12 + shift)) - 1);
		} else if (width != shift) {
			return false;
		}
		modulators |= 1U << m;
	}
	return modulators != 0;
}

int
Backlight::percent() const
{
	if (!(control & SWITCH_ON) || level == 0) {
		return 0;
	}
	unsigned limit = sMax << shift;
	unsigned percent = (MIN(level, limit) * 100 + limit / 2) / limit;
	return percent == 0 ? 1 : (int)percent;
}

bool
Backlight::program(const uint16_t *settings) const
{
	for (unsigned m = 0; m < MODULATORS; m++) {
		if (!(modulators & (1U << m))) {
			continue;
		}
		if (QcomSPMIWrite(PM8150L, modulatorRegister(m, MODULATOR_LOW), (uint8_t)settings[m]) != kIOReturnSuccess ||
		    QcomSPMIWrite(PM8150L, modulatorRegister(m, MODULATOR_HIGH), (uint8_t)(settings[m] >> 8)) != kIOReturnSuccess) {
			return false;
		}
	}
	return QcomSPMIWrite(PM8150L, WLED_SYNC, 0) == kIOReturnSuccess &&
	       QcomSPMIWrite(PM8150L, WLED_SYNC, modulators) == kIOReturnSuccess;
}

bool
Backlight::set(unsigned percent) const
{
	bool switched = false;
	if (percent != 0) {
		unsigned value = MAX(1U, (percent * sMax + 50) / 100) << shift;
		uint16_t settings[MODULATORS];
		for (unsigned m = 0; m < MODULATORS; m++) {
			settings[m] = (uint16_t)value;
		}
		if (program(settings)) {
			if (control & SWITCH_ON) {
				return true;
			}
			switched = true;
			if (QcomSPMIWrite(PM8150L, WLED_SWITCH, control | SWITCH_ON) == kIOReturnSuccess) {
				return true;
			}
		}
	} else {
		switched = true;
		if (QcomSPMIWrite(PM8150L, WLED_SWITCH, (uint8_t)(control & ~SWITCH_ON)) == kIOReturnSuccess) {
			return true;
		}
	}
	bool restored = !switched || QcomSPMIWrite(PM8150L, WLED_SWITCH, control) == kIOReturnSuccess;
	if ((percent != 0 && !program(values)) || !restored) {
		IOLog("QcomBacklight: cannot restore brightness\n");
	}
	return false;
}

static int
sysctl_brightness SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	Backlight b;
	IOLockLock(sLock);
	bool ok = b.read();
	IOLockUnlock(sLock);
	if (!ok) {
		IOLog("QcomBacklight: cannot read brightness\n");
		return EIO;
	}
	int value = b.percent(), changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err != 0 || !changed) {
		return err;
	}
	if (value < 0 || value > 100) {
		return EINVAL;
	}
	IOLockLock(sLock);
	ok = b.read() && b.set((unsigned)value);
	IOLockUnlock(sLock);
	if (!ok) {
		IOLog("QcomBacklight: cannot set brightness\n");
		return EIO;
	}
	return 0;
}

SYSCTL_DECL(_hw);
SYSCTL_NODE_MANUAL(_hw, OID_AUTO, display, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "the built-in screen");
SYSCTL_OID_MANUAL(_hw_display, OID_AUTO, brightness, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_brightness, "I", "percent of the panel limit, 0 turns off the light");

class QcomBacklight : public IOService
{
	OSDeclareDefaultStructors(QcomBacklight);

public:
	virtual bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(QcomBacklight, IOService);

bool
QcomBacklight::start(IOService *provider)
{
	if (sLock != NULL || !IOService::start(provider)) {
		return false;
	}
	IORegistryEntry *node = QcomCopyNode("qcom,pm8150l-wled");
	OSData *most = node != NULL ? OSDynamicCast(OSData, node->getProperty("max-brightness")) : NULL;
	unsigned limit = most != NULL && most->getLength() == 4 ? OSReadBigInt32(most->getBytesNoCopy(), 0) : 0;
	OSSafeReleaseNULL(node);
	Backlight b;
	bool usable = limit != 0 && limit <= LEVELS;
	if (usable && !b.read(true)) {
		IOSleep(10);
		usable = b.read(true);
	}
	if (!usable || !(sLock = IOLockAlloc())) {
		IOLog("QcomBacklight: no panel limit or usable backlight\n");
		return false;
	}
	sMax = limit;
	sysctl_register_oid(&sysctl__hw_display);
	sysctl_register_oid(&sysctl__hw_display_brightness);
	IOLog("QcomBacklight: %d%% of %u\n", b.percent(), limit);
	return true;
}
