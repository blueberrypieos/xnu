/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <mach/mach_time.h>

#include "../../../bsd/dev/evdev/evdev.h"
#include "../rockchip/RKSoC.h"
#include "../rpi/RPiPlatform.h"
#include "QcomSPMI.h"

enum {
	PM8150         = 0,
	PON_STATUS     = 0x0810,
	PON_POWER      = 1U << 0,
	PON_RESET      = 1U << 1,
	GPIO6_STATUS   = 0xC508,
	GPIO_HIGH      = 1U << 0,
	GPIO_ENABLED   = 1U << 7,

	POLL_MS        = 30,
	FAST_FAILURES  = 10,
	RETRY_MS       = 1000,
	LOG_MS         = 60000,
};

static const uint16_t kCodes[] = { KEY_POWER, KEY_VOLUMEDOWN, KEY_VOLUMEUP };
enum { KEYS = sizeof(kCodes) / sizeof(kCodes[0]) };

class QcomKeys : public IOService
{
	OSDeclareDefaultStructors(QcomKeys);

	struct evdev_dev *input;

	static IOReturn readKeys(uint32_t *keys, uint16_t *address, bool starting);
	static void pollThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomKeys, IOService);

IOReturn
QcomKeys::readKeys(uint32_t *keys, uint16_t *address, bool starting)
{
	uint8_t pon, gpio;
	*address = PON_STATUS;
	IOReturn result = QcomSPMIRead(PM8150, *address, &pon, 1, starting);
	if (result == kIOReturnSuccess) {
		*address = GPIO6_STATUS;
		result = QcomSPMIRead(PM8150, *address, &gpio, 1, starting);
	}
	if (result != kIOReturnSuccess) {
		return result;
	}
	*keys = ((pon & PON_POWER) ? 1U << 0 : 0) | ((pon & PON_RESET) ? 1U << 1 : 0) |
	    ((gpio & (GPIO_ENABLED | GPIO_HIGH)) == GPIO_ENABLED ? 1U << 2 : 0);
	return kIOReturnSuccess;
}

void
QcomKeys::pollThread(void *arg, wait_result_t wr)
{
	(void)wr;
	QcomKeys *self = (QcomKeys *)arg;
	bool starting = true, reported = false;
	unsigned failures = 0;
	uint64_t nextError = 0, nextRecovery = 0;
	uint32_t heldAtStart = ~0U, down = 0;
	for (; !self->isInactive(); IOSleep(failures < FAST_FAILURES ? POLL_MS : RETRY_MS)) {
		uint32_t keys;
		uint16_t address;
		IOReturn result = readKeys(&keys, &address, starting);
		starting = false;
		if (result != kIOReturnSuccess) {
			if (!reported && mach_absolute_time() >= nextError) {
				IOLog("QcomKeys: read %04x failed %08x\n", address, result);
				reported = true;
				clock_interval_to_deadline(LOG_MS, kMillisecondScale, &nextError);
			}
			if (failures < FAST_FAILURES) {
				failures++;
			}
			continue;
		}
		if (failures && mach_absolute_time() >= nextRecovery) {
			IOLog("QcomKeys: keys readable\n");
			clock_interval_to_deadline(LOG_MS, kMillisecondScale, &nextRecovery);
		}
		reported = false;
		failures = 0;
		heldAtStart &= keys;
		keys &= ~heldAtStart;
		if (keys == down) {
			continue;
		}
		for (unsigned i = 0; i < KEYS; i++) {
			if ((keys ^ down) & (1U << i)) {
				evdev_push_key(self->input, kCodes[i], (keys >> i) & 1);
			}
		}
		evdev_sync(self->input);
		down = keys;
	}
	evdev_free(self->input);
	self->release();
	thread_terminate(current_thread());
}

bool
QcomKeys::start(IOService *provider)
{
	OSArray *board = RPiDTFindCompatible("mangmi,air-x-pro");
	if (board == NULL) {
		return false;
	}
	OSSafeReleaseNULL(board);
	if (!super::start(provider)) {
		return false;
	}
	input = evdev_alloc();
	if (input == NULL) {
		IOLog("QcomKeys: no input device\n");
		return false;
	}
	evdev_set_name(input, "Power and Volume Keys");
	evdev_set_phys(input, "pm8150");
	evdev_set_id(input, BUS_HOST, 0, 0, 0);
	evdev_support_event(input, EV_SYN);
	evdev_support_event(input, EV_KEY);
	for (unsigned i = 0; i < KEYS; i++) {
		evdev_support_key(input, kCodes[i]);
	}
	if (evdev_register(input) != 0) {
		IOLog("QcomKeys: cannot register keys\n");
		evdev_free(input);
		input = NULL;
		return false;
	}

	if (!RKStartThread(this, &QcomKeys::pollThread, "QcomKeys")) {
		evdev_free(input);
		IOLog("QcomKeys: no thread\n");
		return false;
	}
	return true;
}
