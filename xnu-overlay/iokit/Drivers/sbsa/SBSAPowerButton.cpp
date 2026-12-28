/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The power button of Arm virtual machines, as Amazon EC2 and QEMU press it
 * to stop one: an event pin of a PL061 GPIO controller, which pieboot finds in
 * the ACPI tables. init is then sent SIGUSR2 and halts as halt(8) asks it to,
 * which turns the machine off. All of the controller's event pins count: which
 * is the power button is only in the ACPI bytecode, and the one other that
 * machines have, a sleep button, has no better use here.
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/OSByteOrder.h>
#include <sys/proc.h>
#include <sys/signal.h>

enum {
	GPIODIR = 0x400, GPIOIS = 0x404, GPIOIBE = 0x408, GPIOIEV = 0x40c,
	GPIOIE = 0x410, GPIOMIS = 0x418, GPIOIC = 0x41c,
};

#define AGAIN_S     60

class SBSAPowerButton : public IOService
{
	OSDeclareDefaultStructors(SBSAPowerButton);

	IOMemoryMap *map;
	IOWorkLoop *workLoop;
	IOInterruptEventSource *source;
	uint32_t pins;
	uint64_t again;

	volatile uint32_t &reg(unsigned off) { return *(volatile uint32_t *)(map->getVirtualAddress() + off); }
	void pressed(IOInterruptEventSource *sender, int count);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super IOService
OSDefineMetaClassAndStructors(SBSAPowerButton, IOService);

void
SBSAPowerButton::pressed(IOInterruptEventSource *sender, int count)
{
	(void)sender;
	(void)count;
	uint32_t which = reg(GPIOMIS) & pins;
	reg(GPIOIC) = which;
	uint64_t now = mach_absolute_time();
	if (which == 0 || now < again) {
		return;
	}
	clock_interval_to_deadline(AGAIN_S, kSecondScale, &again);
	IOLog("SBSAPowerButton: the power button was pressed: halting\n");
	proc_signal(1, SIGUSR2);
}

bool
SBSAPowerButton::start(IOService *provider)
{
	OSData *d = OSDynamicCast(OSData, provider->getProperty("pie,power-button"));
	if (!super::start(provider) || d == NULL || d->getLength() < 16) {
		return false;
	}
	const uint32_t *mask = (const uint32_t *)d->getBytesNoCopy();
	pins = OSSwapBigToHostInt32(mask[0]) & 0xff;
	uint32_t level = OSSwapBigToHostInt32(mask[1]), low = OSSwapBigToHostInt32(mask[2]), both = OSSwapBigToHostInt32(mask[3]);
	map = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	workLoop = IOWorkLoop::workLoop();
	source = IOInterruptEventSource::interruptEventSource(this,
	    OSMemberFunctionCast(IOInterruptEventAction, this, &SBSAPowerButton::pressed), provider, 0);
	if (pins == 0 || map == NULL || map->getLength() < 0x420 || workLoop == NULL || source == NULL ||
	    workLoop->addEventSource(source) != kIOReturnSuccess) {
		IOLog("SBSAPowerButton: cannot watch the power button\n");
		return false;
	}
	reg(GPIOIE) = 0;
	reg(GPIODIR) &= ~pins;
	reg(GPIOIS) = level & pins;
	reg(GPIOIBE) = both & pins;
	reg(GPIOIEV) = ~low & pins;
	reg(GPIOIC) = 0xff;
	source->enable();
	reg(GPIOIE) = pins;
	IOLog("SBSAPowerButton: on pins 0x%x\n", pins);
	registerService();
	return true;
}

void
SBSAPowerButton::free(void)
{
	if (source != NULL && workLoop != NULL) {
		workLoop->removeEventSource(source);
	}
	OSSafeReleaseNULL(source);
	OSSafeReleaseNULL(workLoop);
	OSSafeReleaseNULL(map);
	super::free();
}
