/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>

#include "../rpi/RPiPlatform.h"
#include "../usb/EHCIController.h"
#include "RKSoC.h"
#include "RKUSB2PHY.h"

/*
 * The RK3568's two EHCI hosts at fd800000 and fd880000: their bus clocks in
 * CRU GATE_CON16, their resets in SOFTRST_CON14, and the USB 2 PHY port of
 * their phys property.
 */
enum {
	EHCI0_BASE = 0xfd800000, EHCI1_BASE = 0xfd880000,
	GPIO_DATA = 0x00, GPIO_DIRECTION = 0x08, GPIO_VERSION = 0x78,
	GPIO0_BASE = 0xfdd60000, GPIO1_BASE = 0xfe740000, GPIO4_BASE = 0xfe770000,
	GATE16_USB_BUS = 0x7f, SOFTRST14_USB_BUS = 0xf,
};
#define GATE16_HOST(i)          (0x3U << (12 + 2 * (i)))
#define SOFTRST14_HOST(i)       (0x7U << (4 + 3 * (i)))

class RKEHCI : public EHCIController
{
	OSDeclareDefaultStructors(RKEHCI);

	IORegistryEntry *supply, *supplyBank;
	uint32_t supplyPin;

	RKUSB2PHY *findPHY(IOService *provider, unsigned *port);
	void reserveSupply(IOService *provider);
	void enableSupply(unsigned host);

protected:
	virtual bool platformStart(IOService *provider) APPLE_KEXT_OVERRIDE;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super EHCIController
OSDefineMetaClassAndStructors(RKEHCI, EHCIController);

/*
 * The PHY driver of the port that phys names, waited for up to ten
 * seconds, or until stop has begun. The port's parent is read again on
 * each try: the PHY's nub replaces its node while drivers start.
 */
RKUSB2PHY *
RKEHCI::findPHY(IOService *provider, unsigned *port)
{
	OSData *phys = OSDynamicCast(OSData, provider->getProperty("phys"));
	IORegistryEntry *portNode = phys != NULL && phys->getLength() >= 4 ?
	    RKFindPHandle(IORegistryEntry::getRegistryRoot(),
	    OSSwapBigToHostInt32(*(const uint32_t *)phys->getBytesNoCopy())) : NULL;
	if (portNode == NULL) {
		return NULL;
	}
	const char *name = portNode->getName(gIODTPlane);
	*port = name != NULL && strcmp(name, "host-port") == 0 ? RK_USB2PHY_HOST_PORT : RK_USB2PHY_OTG_PORT;
	RKUSB2PHY *phy = NULL;
	for (int tries = 0; phy == NULL && tries < 100 && !stopRequested(); tries++) {
		IORegistryEntry *phyNode = portNode->copyParentEntry(gIODTPlane);
		OSIterator *it = phyNode != NULL ? phyNode->getChildIterator(gIOServicePlane) : NULL;
		for (OSObject *o; it != NULL && (o = it->getNextObject()) != NULL;) {
			phy = OSDynamicCast(RKUSB2PHY, o);
			if (phy != NULL) {
				phy->retain();
				break;
			}
		}
		OSSafeReleaseNULL(it);
		OSSafeReleaseNULL(phyNode);
		if (phy == NULL) {
			IOSleep(100);
		}
	}
	portNode->release();
	return phy;
}

/* A device tree node with no status, or status "okay" or "ok". */
static bool
enabled(IORegistryEntry *node)
{
	OSData *status = OSDynamicCast(OSData, node->getProperty("status"));
	if (status == NULL) {
		return true;
	}
	const char *p = (const char *)status->getBytesNoCopy();
	size_t len = p != NULL ? strnlen(p, status->getLength()) : 0;
	return (len == 4 && strncmp(p, "okay", 4) == 0) || (len == 2 && strncmp(p, "ok", 2) == 0);
}

static bool
cell(IORegistryEntry *node, const char *name, unsigned index, uint32_t *value)
{
	OSData *d = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	if (d == NULL || d->getLength() < (index + 1) * 4) {
		return false;
	}
	*value = OSSwapBigToHostInt32(((const uint32_t *)d->getBytesNoCopy())[index]);
	return true;
}

static IORegistryEntry *
reference(IORegistryEntry *node, const char *name)
{
	uint32_t phandle;
	return cell(node, name, 0, &phandle) ? RKFindPHandle(IORegistryEntry::getRegistryRoot(), phandle) : NULL;
}

/*
 * The PHY port's phy-supply, when it is an always-on fixed 5 V regulator
 * switched by an active-high Rockchip GPIO line: its line is reserved at
 * start, before piegpio can hand it out. A port with no phy-supply, or
 * another kind, is left as it is.
 */
void
RKEHCI::reserveSupply(IOService *provider)
{
	IORegistryEntry *port = reference(provider, "phys");
	IORegistryEntry *reg = reference(port, "phy-supply");
	const char *line = reg != NULL && reg->getProperty("gpio") == NULL ? "gpios" : "gpio";
	IORegistryEntry *bank = reference(reg, line);
	OSString *fixed = OSString::withCString("regulator-fixed");
	uint32_t pin = ~0U, flags = ~0U, minimum = 0, maximum = 0;
	bool valid = reg != NULL && bank != NULL && fixed != NULL && enabled(reg) && IODTCompareNubName(reg, fixed, NULL) &&
	    reg->getProperty("regulator-always-on") != NULL && reg->getProperty("enable-active-high") != NULL &&
	    cell(reg, "regulator-min-microvolt", 0, &minimum) && minimum == 5000000 &&
	    cell(reg, "regulator-max-microvolt", 0, &maximum) && maximum == minimum &&
	    cell(reg, line, 1, &pin) && pin < 32 && cell(reg, line, 2, &flags) && flags == 0;
	if (valid) {
		RPiReserveGPIOLine(bank, pin, "usb-vbus");
		supply = reg;
		supplyBank = bank;
		supplyPin = pin;
		reg = bank = NULL;
	} else if (reg != NULL) {
		IOLog("RKEHCI: %s: 5 V supply left as it is\n", provider->getName());
	}
	OSSafeReleaseNULL(fixed);
	OSSafeReleaseNULL(bank);
	OSSafeReleaseNULL(reg);
	OSSafeReleaseNULL(port);
}

/*
 * The reserved supply's GPIO bank gets its bus clock, the line is set high
 * as an output and read back, and only then is the pad switched to GPIO,
 * so that the switch never sees a low level.
 */
void
RKEHCI::enableSupply(unsigned host)
{
	if (supply == NULL) {
		return;
	}
	IOMemoryMap *gpio = RKMapNode(supplyBank);
	uint64_t base = gpio != NULL ? gpio->getPhysicalAddress() : 0;
	unsigned index = base == GPIO0_BASE ? 0 : base >= GPIO1_BASE && base <= GPIO4_BASE &&
	    (base - GPIO1_BASE) % 0x10000 == 0 ? 1 + (unsigned)((base - GPIO1_BASE) / 0x10000) : 5;
	IOMemoryMap *clocks = index == 0 ? RKMapCompatible("rockchip,rk3568-pmucru") :
	    index < 5 ? RKMapCompatible("rockchip,rk3568-cru") : NULL;
	bool on = false;
	if (clocks != NULL) {
		if (index == 0) {
			RKWriteMasked(clocks, RK_PMUCRU_GATE(1), 3U << 9, 0);
		} else {
			RKWriteMasked(clocks, RK_CRU_GATE(31), 3U << (2 * index), 0);
		}
		uint32_t version = RKRead(gpio, GPIO_VERSION);
		uint32_t half = supplyPin < 16 ? 0 : 4, bit = 1U << (supplyPin & 15);
		if (version == 0x01000c2b || version == 0x0101157c || version == 0x010219c8) {
			RKWriteMasked(gpio, GPIO_DATA + half, bit, bit);
			RKWriteMasked(gpio, GPIO_DIRECTION + half, bit, bit);
			on = (RKRead(gpio, GPIO_DATA + half) & bit) && (RKRead(gpio, GPIO_DIRECTION + half) & bit);
		}
	}
	if (on) {
		if (supply->getProperty("pinctrl-0") != NULL) {
			RKApplyPinctrlNode(supply, "RKEHCI");
		}
		IOLog("RKEHCI: ehci%u: 5 V supply on, GPIO%u line %u\n", host, index, supplyPin);
	} else {
		IOLog("RKEHCI: ehci%u: 5 V supply not turned on\n", host);
	}
	OSSafeReleaseNULL(clocks);
	OSSafeReleaseNULL(gpio);
}

bool
RKEHCI::start(IOService *provider)
{
	reserveSupply(provider);
	return super::start(provider);
}

void
RKEHCI::free(void)
{
	OSSafeReleaseNULL(supply);
	OSSafeReleaseNULL(supplyBank);
	super::free();
}

/*
 * After the boot volume has appeared: the PHY port and its 5 V supply,
 * then the host's bus clocks and resets. Waited for in steps of a second,
 * so that stop can cancel it.
 */
bool
RKEHCI::platformStart(IOService *provider)
{
	IODeviceMemory *mem = provider->getDeviceMemoryWithIndex(0);
	uint64_t base = mem != NULL ? mem->getPhysicalAddress() : 0;
	if (base != EHCI0_BASE && base != EHCI1_BASE) {
		IOLog("RKEHCI: %s at 0x%llx: unknown host\n", provider->getName(), base);
		return false;
	}
	unsigned host = base == EHCI0_BASE ? 0 : 1;
	bool found = false;
	for (int s = 0; s < 60 && !found && !stopRequested(); s++) {
		found = RKWaitForBootVolume(1);
	}
	if (stopRequested()) {
		return false;
	}
	if (!found) {
		IOLog("RKEHCI: no boot volume within a minute\n");
	}
	unsigned port = 0;
	RKUSB2PHY *phy = findPHY(provider, &port);
	IOReturn ret = phy != NULL ? phy->enablePort(port) : kIOReturnNotFound;
	OSSafeReleaseNULL(phy);
	if (ret != kIOReturnSuccess) {
		IOLog("RKEHCI: ehci%u: its PHY port is not available (0x%x)\n", host, ret);
		return false;
	}
	enableSupply(host);
	IOMemoryMap *cru = RKMapCompatible("rockchip,rk3568-cru");
	if (cru == NULL) {
		IOLog("RKEHCI: ehci%u: no clock unit\n", host);
		return false;
	}
	RKWriteMasked(cru, RK_CRU_GATE(16), GATE16_USB_BUS | GATE16_HOST(host), 0);
	RKWriteMasked(cru, RK_CRU_SOFTRST(14), SOFTRST14_USB_BUS | SOFTRST14_HOST(host), 0);
	IODelay(100);
	OSSafeReleaseNULL(cru);
	return true;
}
