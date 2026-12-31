/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include "QcomGCC.h"
#include "QcomRPMh.h"
#include "QcomRegisters.h"
#include "QcomSMMU.h"
#include "QcomUSBPHY.h"

enum {
	USB_BASE              = 0x0A600000,
	USB_SIZE              = 0xCD00,
	WRAP_BASE             = USB_BASE + 0xF8800,
	PHY_BASE              = 0x088E3000,
	PHY_SIZE              = 0x400,
	USB_STREAM            = 0,

	WRAP_GENERAL_CFG      = 0x08,
	CFG_PIPE_IS_UTMI      = 1U << 0,
	CFG_PIPE_STATUS_SW    = 1U << 3,
	CFG_PIPE_CLOCK_OFF    = 1U << 8,

	DWC3_GCTL             = 0xC110,
	DWC3_GSNPSID          = 0xC120,
	DWC3_GUSB2PHYCFG      = 0xC200,
	DWC3_GUSB3PIPECTL     = 0xC2C0,
	GCTL_NO_CLOCK_GATING  = 1U << 0,
	GCTL_NO_SCRAMBLE      = 1U << 3,
	GCTL_SCALE_DOWN       = 3U << 4,
	GCTL_ROLE_MASK        = 3U << 12,
	GCTL_ROLE_HOST        = 1U << 12,
	USB2PHY_SUSPEND       = 1U << 6,
	USB2PHY_SLEEP         = 1U << 8,
	USB3PIPE_SUSPEND      = 1U << 17,
};

static const QcomClockRate kMasterRate = { 66666667, GCC_SOURCE_GPLL0, 9, 0, 0 };
static const QcomClockRate kMockRate = { 19200000, GCC_SOURCE_XO, 1, 0, 0 };

static const uint32_t kClocks[] = {
	GCC_CFG_NOC_USB3_PRIM_CBCR, GCC_AGGRE_USB3_PRIM_CBCR, GCC_USB30_PRIM_MASTER_CBCR,
	GCC_USB30_PRIM_MOCK_UTMI_CBCR, GCC_USB30_PRIM_SLEEP_CBCR,
};

static const struct {
	const char *name;
	uint32_t millivolts;
} kSupplies[] = {
	{ "ldoa5", 880 }, { "ldoa12", 1800 }, { "ldoa2", 3072 },
};

class QcomUSB : public IOService
{
	OSDeclareDefaultStructors(QcomUSB);

	QcomRegisters usb, wrap, phy;
	QcomGCCState clocks;
	QcomSMMUStream stream;
	unsigned supplies;
	uint32_t wrapper, control, usb2, pipe;
	bool switched, configured;

	bool switchPipe(uint32_t clear, uint32_t set);
	const char *setUpCore(void);
	const char *bringUp(IORegistryEntry *child, IORegistryEntry *hs);
	void shutDown(void);
	static void startThread(void *arg, wait_result_t);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomUSB, IOService);

bool
QcomUSB::switchPipe(uint32_t clear, uint32_t set)
{
	wrap.change(WRAP_GENERAL_CFG, clear, set);
	IODelay(200);
	return (wrap.read(WRAP_GENERAL_CFG) & (clear | set)) == set;
}

const char *
QcomUSB::setUpCore(void)
{
	wrapper = wrap.read(WRAP_GENERAL_CFG);
	switched = true;
	if (!switchPipe(0, CFG_PIPE_CLOCK_OFF)) {
		return "cannot stop the pipe clock";
	}
	if (!switchPipe(0, CFG_PIPE_IS_UTMI | CFG_PIPE_STATUS_SW)) {
		return "cannot select the USB 2 clock";
	}
	if (!switchPipe(CFG_PIPE_CLOCK_OFF, 0)) {
		return "cannot restart the pipe clock";
	}

	uint32_t id = usb.read(DWC3_GSNPSID) >> 16;
	if (id != 0x5533 && id != 0x3331 && id != 0x3332) {
		return "no DWC3 core";
	}
	control = usb.read(DWC3_GCTL);
	usb2 = usb.read(DWC3_GUSB2PHYCFG);
	pipe = usb.read(DWC3_GUSB3PIPECTL);
	configured = true;
	usb.change(DWC3_GUSB3PIPECTL, USB3PIPE_SUSPEND, 0);
	usb.change(DWC3_GUSB2PHYCFG, USB2PHY_SUSPEND | USB2PHY_SLEEP, 0);
	usb.change(DWC3_GCTL, GCTL_NO_SCRAMBLE | GCTL_SCALE_DOWN | GCTL_ROLE_MASK,
	    GCTL_NO_CLOCK_GATING | GCTL_ROLE_HOST);
	IODelay(1000);
	uint32_t mode = usb.read(DWC3_GCTL);
	if ((mode & GCTL_ROLE_MASK) != GCTL_ROLE_HOST) {
		return "cannot set host mode";
	}
	if ((mode & (GCTL_NO_SCRAMBLE | GCTL_SCALE_DOWN | GCTL_NO_CLOCK_GATING)) != GCTL_NO_CLOCK_GATING ||
	    (usb.read(DWC3_GUSB3PIPECTL) & USB3PIPE_SUSPEND) ||
	    (usb.read(DWC3_GUSB2PHYCFG) & (USB2PHY_SUSPEND | USB2PHY_SLEEP))) {
		IOLog("QcomUSB: power settings differ\n");
	}
	return NULL;
}

const char *
QcomUSB::bringUp(IORegistryEntry *child, IORegistryEntry *hs)
{
	if (!QcomGCCSetUp()) {
		return "no clock controller";
	}
	if (!wrap.open(WRAP_BASE, 0x400) || !usb.openNode(child, USB_BASE, USB_SIZE) ||
	    !phy.openNode(hs, PHY_BASE, PHY_SIZE)) {
		return "cannot map the registers";
	}
	for (const auto &s : kSupplies) {
		if (!QcomRPMhSetRegulator(s.name, s.millivolts)) {
			return "cannot power the PHY";
		}
		supplies++;
	}
	IODelay(1000);
	if (!clocks.powerOn(GCC_USB30_PRIM_GDSCR)) {
		return "power switch stays off";
	}
	if (!clocks.reset(GCC_USB30_PRIM_BCR, true)) {
		return "cannot reset the controller";
	}
	IODelay(1000);
	if (!clocks.reset(GCC_USB30_PRIM_BCR, false)) {
		return "controller stays in reset";
	}
	IODelay(1000);
	if (!clocks.rate(GCC_USB30_PRIM_MASTER_RCG, &kMasterRate) ||
	    !clocks.rate(GCC_USB30_PRIM_MOCK_UTMI_RCG, &kMockRate) ||
	    !clocks.enable(kClocks, sizeof(kClocks) / sizeof(kClocks[0]))) {
		return "clocks do not run";
	}
	if (!clocks.reset(GCC_QUSB2PHY_PRIM_BCR, true)) {
		return "cannot reset the PHY";
	}
	IODelay(150);
	if (!clocks.reset(GCC_QUSB2PHY_PRIM_BCR, false)) {
		return "PHY stays in reset";
	}
	IODelay(100);
	static const QcomUSBPHY::Tuning tuning[] = { { 0x70, 0x43 } };
	QcomUSBPHY::Readback first;
	if (!QcomUSBPHY::start(phy, tuning, 1, first)) {
		return first.offset ? "cannot read PHY registers" : "invalid PHY tuning";
	}
	if (first.offset) {
		IOLog("QcomUSB: PHY %x wanted %x, read %x\n", first.offset, first.wanted, first.read);
	}
	IODelay(1000);
	const char *problem = setUpCore();
	if (problem == NULL) {
		problem = QcomSMMUPassStream(USB_STREAM, &stream);
	}
	if (problem != NULL) {
		return problem;
	}
	RPiIODevice *nub = OSTypeAlloc(RPiIODevice);
	if (nub == NULL || !nub->init(child, gIODTPlane) || !nub->attach(this)) {
		OSSafeReleaseNULL(nub);
		return "cannot publish the host";
	}
	nub->registerService();
	nub->release();
	return NULL;
}

void
QcomUSB::shutDown(void)
{
	if (configured) {
		usb.write(DWC3_GCTL, control);
		usb.write(DWC3_GUSB2PHYCFG, usb2);
		usb.write(DWC3_GUSB3PIPECTL, pipe);
		(void)usb.read(DWC3_GUSB3PIPECTL);
		configured = false;
	}
	QcomSMMURestoreStream(&stream);
	if (switched) {
		wrap.write(WRAP_GENERAL_CFG, wrapper);
		(void)wrap.read(WRAP_GENERAL_CFG);
		switched = false;
	}
	clocks.restore();
	while (supplies != 0) {
		const char *name = kSupplies[--supplies].name;
		if (!QcomRPMhKeepSupply(name)) {
			QcomRPMhSetRegulator(name, 0);
		}
	}
	phy.close();
	usb.close();
	wrap.close();
}

void
QcomUSB::startThread(void *arg, wait_result_t)
{
	QcomUSB *self = (QcomUSB *)arg;
	const char *problem = "no boot volume";
	if (RKWaitForBootVolume(60)) {
		IOService *provider = self->getProvider();
		OSIterator *children = provider != NULL ? provider->getChildIterator(gIODTPlane) : NULL;
		IORegistryEntry *hs = QcomCopyNode("qcom,sm8250-usb-hs-phy");
		problem = "missing PHY or DWC3 node";
		while (hs != NULL && children != NULL) {
			IORegistryEntry *child = OSDynamicCast(IORegistryEntry, children->getNextObject());
			if (child == NULL) {
				break;
			}
			if (QcomNodeEnabled(child) && QcomNodeCompatible(child, "snps,dwc3")) {
				problem = self->bringUp(child, hs);
				break;
			}
		}
		OSSafeReleaseNULL(hs);
		OSSafeReleaseNULL(children);
	}
	if (problem != NULL) {
		self->shutDown();
		IOLog("QcomUSB: %s\n", problem);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomUSB::start(IOService *provider)
{
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL) {
		IOLog("QcomUSB: no controller address\n");
		return false;
	}
	if (memory->getPhysicalAddress() != USB_BASE && memory->getPhysicalAddress() != WRAP_BASE) {
		return false;
	}
	if (!super::start(provider) || !RKStartThread(this, &QcomUSB::startThread, "QcomUSB")) {
		IOLog("QcomUSB: cannot start the host thread\n");
		return false;
	}
	return true;
}

void
QcomUSB::free(void)
{
	shutDown();
	super::free();
}
