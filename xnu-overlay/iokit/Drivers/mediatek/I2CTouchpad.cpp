/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>

#include "../../../bsd/dev/evdev/evdev.h"
#include "I2CTouchpadCore.h"
#include "../serialbus/PIESerialBus.h"
#include "MTKPins.h"

enum { POLL_MS = 16, FRAME_MS = 64, RESET_WAIT_MS = 1000, TRIES = 3, FAILURES_MAX = 10, AGAIN_MS = 1000 };

struct I2CTouchpadBus {
	struct pie_i2c_device *device;
	uint8_t address;

	int
	transfer(const void *out, uint32_t outLength, void *in, uint32_t inLength)
	{
		return pie_i2c_transfer(device, out, outLength, in, inLength);
	}
};

class I2CTouchpad : public IOService
{
	OSDeclareDefaultStructors(I2CTouchpad);

	struct I2CTouchpadBus bus;
	TPProtocol<I2CTouchpadBus> *pad;
	TPDescriptor *parser;
	struct TPLayout layout;
	struct TPState state;
	MTKPins *pins;
	struct evdev_dev *device;
	uint32_t descriptorAddress, powerDelay;
	unsigned contacts;
	bool clicks;

	const char *setUp();
	bool configure(void);
	bool makeDevice(void);
	void push(void);
	void run(void);
	static void thread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super IOService
OSDefineMetaClassAndStructors(I2CTouchpad, IOService);

bool
I2CTouchpad::start(IOService *provider)
{
	uint32_t address;
	bus.device = (struct pie_i2c_device *)provider;
	if (!super::start(provider) || !pie_i2c_max_bytes(bus.device) || !PIESerialBusAddress(provider, &address) ||
	    (address != 0x2C && address != 0x38) || !MTKCells(provider, "hid-descr-addr", &descriptorAddress, 1) ||
	    descriptorAddress > 0xFFFF || !MTKCells(provider, "post-power-on-delay-ms", &powerDelay, 1) ||
	    powerDelay > 1000) {
		IOLog("I2CTouchpad: invalid device tree entry\n");
		return false;
	}
	bus.address = (uint8_t)address;
	return MTKWorker(this, &I2CTouchpad::thread);
}

const char *
I2CTouchpad::setUp()
{
	IOSleep(powerDelay);
	pad = new TPProtocol<I2CTouchpadBus>(bus);
	parser = new TPDescriptor;
	if (pad == NULL || parser == NULL) {
		return "no memory";
	}
	const char *problem = NULL;
	for (unsigned i = 0; i < TRIES; i++) {
		problem = pad->find((uint16_t)descriptorAddress);
		if (problem == NULL) {
			break;
		}
		IOSleep(10);
	}
	if (problem != NULL) {
		return problem;
	}
	uint8_t *descriptor = (uint8_t *)IOMallocZeroData(TP_DESCRIPTOR_MAX);
	if (descriptor == NULL) {
		return "no memory";
	}
	if (!pad->readDescriptor(descriptor)) {
		problem = "its report descriptor cannot be read";
	} else if (!parser->parse(descriptor, pad->d.descriptorLength, &layout)) {
		problem = layout.problem;
	}
	IOFreeData(descriptor, TP_DESCRIPTOR_MAX);
	if (problem != NULL) {
		return problem;
	}
	if (layout.length + 3 > pad->d.inputLength) {
		return "its sizes do not match";
	}
	if (!configure()) {
		return "it does not take commands";
	}
	int most = pad->getFeature(layout.countMax, parser->featureLength(layout.countMax.report));
	int type = pad->getFeature(layout.padType, parser->featureLength(layout.padType.report));
	contacts = most > 0 && most <= TP_FINGERS ? (unsigned)most : layout.fingers;
	clicks = type == 0 || type == 1 || (type < 0 && layout.buttons == 1);
	return makeDevice() ? NULL : "no input device";
}

bool
I2CTouchpad::configure(void)
{
	uint8_t data[TP_REPORT_MAX];
	static const struct TPField none = {};
	if (pad->powerOn() != 0) {
		return false;
	}
	if (pad->reset() != 0) {
		return false;
	}
	if (!pins->waitPad(RESET_WAIT_MS)) {
		IOLog("I2CTouchpad: reset interrupt timed out\n");
	}
	if (pad->readInput(data) != 0) {
		return false;
	}
	if (!pad->setFeature(layout.mode, TP_MODE_TOUCHPAD, none, 0, parser->featureLength(layout.mode.report))) {
		return false;
	}
	if (layout.surfaceSwitch.size != 0) {
		return pad->setFeature(layout.surfaceSwitch, 1, layout.buttonSwitch, 1,
		           parser->featureLength(layout.surfaceSwitch.report));
	}
	return true;
}

bool
I2CTouchpad::makeDevice(void)
{
	struct evdev_dev *d = evdev_alloc();
	if (d == NULL) {
		return false;
	}
	evdev_set_name(d, "Built-in Touchpad");
	evdev_set_phys(d, "i2c-hid/input0");
	evdev_set_id(d, BUS_I2C, pad->d.vendor, pad->d.product, pad->d.version);
	evdev_support_prop(d, INPUT_PROP_POINTER);
	if (clicks) {
		evdev_support_prop(d, INPUT_PROP_BUTTONPAD);
	}
	evdev_support_event(d, EV_SYN);
	evdev_support_event(d, EV_KEY);
	evdev_support_event(d, EV_ABS);
	evdev_support_key(d, BTN_LEFT);
	if (layout.buttons & 4) {
		evdev_support_key(d, BTN_RIGHT);
	}
	evdev_support_abs(d, ABS_MT_SLOT, 0, (int32_t)contacts - 1, 0, 0, 0);
	evdev_support_abs(d, ABS_MT_TRACKING_ID, -1, (int32_t)contacts - 1, 0, 0, 0);
	evdev_support_abs(d, ABS_MT_POSITION_X, 0, layout.xMax, 0, 0, (int32_t)layout.xPerMM);
	evdev_support_abs(d, ABS_MT_POSITION_Y, 0, layout.yMax, 0, 0, (int32_t)layout.yPerMM);
	evdev_support_abs(d, ABS_MT_TOOL_TYPE, 0, MT_TOOL_PALM, 0, 0, 0);
	if (layout.pressureMax > 0) {
		evdev_support_abs(d, ABS_MT_PRESSURE, 0, layout.pressureMax, 0, 0, 0);
	}

	evdev_set_flag(d, EVDEV_FLAG_MT_STCOMPAT);
	evdev_set_flag(d, EVDEV_FLAG_MT_AUTOREL);
	if (evdev_register(d) != 0) {
		evdev_free(d);
		return false;
	}
	device = d;
	return true;
}

void
I2CTouchpad::push(void)
{
	for (unsigned i = 0; i < state.touches; i++) {
		const struct TPTouch &t = state.touch[i];
		int slot = evdev_mt_id_to_slot(device, t.contact);
		if (slot < 0) {
			continue;
		}
		union evdev_mt_slot s = {};
		s.id = t.contact;
		s.x = t.x;
		s.y = t.y;
		s.p = t.pressure;
		s.type = t.palm ? MT_TOOL_PALM : MT_TOOL_FINGER;
		evdev_mt_push_slot(device, slot, &s);
	}
	evdev_push_key(device, BTN_LEFT, (state.buttons & 3) != 0);
	if (layout.buttons & 4) {
		evdev_push_key(device, BTN_RIGHT, (state.buttons & 4) != 0);
	}
	evdev_sync(device);
}

void
I2CTouchpad::run(void)
{
	pins = MTKPins::get();
	if (pins == NULL || !pins->claim(mtkpins::Touchpad, getProvider())) {
		IOLog("I2CTouchpad: %02x pins unavailable\n", bus.address);
		OSSafeReleaseNULL(pins);
		return;
	}
	const char *problem = setUp();
	pins->finish(mtkpins::Touchpad, problem == NULL);
	if (problem != NULL) {
		IOLog("I2CTouchpad: %02x %s\n", bus.address, problem);
		delete pad;
		delete parser;
		pad = NULL;
		parser = NULL;
		OSSafeReleaseNULL(pins);
		return;
	}
	IOLog("I2CTouchpad: %04x:%04x, %u fingers, %dx%d at %ux%u a millimetre, pad %s, /dev/input/event%d\n",
	    pad->d.vendor, pad->d.product, contacts, layout.xMax, layout.yMax, layout.xPerMM, layout.yPerMM,
	    clicks ? "clicks" : "does not click", evdev_get_unit(device));
	registerService();

	uint8_t data[TP_REPORT_MAX];
	unsigned failures = 0, other = 0;
	bool ready = true;
	for (;;) {
		if (!ready) {
			IOSleep(AGAIN_MS);
			ready = configure();
			continue;
		}
		bool pending = pins->waitPad(POLL_MS);
		if (!pending && state.remaining && mach_absolute_time() >= state.deadline) {
			state = TPState();
			push();
		}
		if (!pending && failures != 1) {
			continue;
		}
		int length = pad->readInput(data);
		other = length > 0 && data[2] != layout.report ? other + 1 : 0;
		if (other == 1) {
			continue;
		}
		if (length > 0 && !other && TPRead(layout, data + 3, (uint32_t)length - 3, &state)) {
			failures = 0;
			if (!state.remaining) {
				push();
			} else if (!state.deadline) {
				clock_interval_to_deadline(FRAME_MS, kMillisecondScale, &state.deadline);
			}
			continue;
		}
		if (other && !failures) {
			failures = 1;
		}
		if (length == 0 || ++failures == 2) {
			state = TPState();
			push();
		}
		if (length != 0 && failures < FAILURES_MAX) {
			IOSleep(2);
			continue;
		}
		failures = other = 0;
		if (!pending && length == 0) {
			continue;
		}
		IOLog("I2CTouchpad: %s, configuring again\n", length == 0 ? "reset" : "bad input");
		ready = false;
	}
}

void
I2CTouchpad::thread(void *arg, wait_result_t)
{
	I2CTouchpad *me = (I2CTouchpad *)arg;
	me->run();
	me->release();
	thread_terminate(current_thread());
}

void
I2CTouchpad::free(void)
{
	if (device != NULL) {
		evdev_free(device);
	}
	delete pad;
	delete parser;
	pad = NULL;
	parser = NULL;
	OSSafeReleaseNULL(pins);
	super::free();
}
