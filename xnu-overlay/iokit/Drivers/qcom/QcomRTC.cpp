/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "QcomSPMI.h"

enum {
	RTC_CHIP        = 0,
	RTC             = 0x6000,
	RTC_CONTROL     = RTC + 0x46,
	CONTROL_ON      = 1U << 7,
	RTC_SECONDS     = RTC + 0x48,
};

static IOReturn
readSeconds(uint32_t *seconds, bool starting = false)
{
	uint8_t bytes[4], low;
	IOReturn result = QcomSPMIRead(RTC_CHIP, RTC_SECONDS, bytes, sizeof(bytes), starting);
	if (result == kIOReturnSuccess) {
		result = QcomSPMIRead(RTC_CHIP, RTC_SECONDS, &low, 1, starting);
	}
	if (result == kIOReturnSuccess && low < bytes[0]) {
		result = QcomSPMIRead(RTC_CHIP, RTC_SECONDS, bytes, sizeof(bytes), starting);
	}
	if (result != kIOReturnSuccess) {
		return result;
	}
	*seconds = (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 | (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
	return kIOReturnSuccess;
}

static int
sysctl_counter SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint32_t seconds = 0;
	if (readSeconds(&seconds) != kIOReturnSuccess) {
		return EIO;
	}
	return SYSCTL_OUT(req, &seconds, sizeof(seconds));
}

SYSCTL_DECL(_hw);
SYSCTL_NODE_MANUAL(_hw, OID_AUTO, rtc, CTLFLAG_RW | CTLFLAG_LOCKED, NULL, "the board's clock");
SYSCTL_OID_MANUAL(_hw_rtc, OID_AUTO, counter, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_counter, "IU", "seconds that the board's clock has counted, from no known time on");

class QcomRTC : public IOService
{
	OSDeclareDefaultStructors(QcomRTC);

public:
	virtual bool start(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomRTC, IOService);

static bool
readClock(uint8_t *control, uint32_t *seconds)
{
	return QcomSPMIRead(RTC_CHIP, RTC_CONTROL, control, 1, true) == kIOReturnSuccess &&
	    readSeconds(seconds, true) == kIOReturnSuccess;
}

bool
QcomRTC::start(IOService *provider)
{
	uint8_t control;
	uint32_t seconds;
	if (!readClock(&control, &seconds)) {
		IOSleep(10);
		if (!readClock(&control, &seconds)) {
			IOLog("QcomRTC: cannot read the PM8150's clock\n");
			return false;
		}
	}
	if (!(control & CONTROL_ON)) {
		IOLog("QcomRTC: the PM8150's clock is off (%02x)\n", control);
		return false;
	}
	if (!super::start(provider)) {
		return false;
	}
	sysctl_register_oid(&sysctl__hw_rtc);
	sysctl_register_oid(&sysctl__hw_rtc_counter);
	IOLog("QcomRTC: at %u s\n", seconds);
	return true;
}
