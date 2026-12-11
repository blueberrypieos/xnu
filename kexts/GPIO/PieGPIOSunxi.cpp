/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <pie/sunxi.h>

#include "PieGPIOController.h"
#include "PieGPIOKernel.h"

struct SunxiFunction {
	unsigned bank, function;
	uint32_t pins;
	const char *name;
};

static const SunxiFunction sFunctions[] = {
	{ 0, 2, 0x000003ff, "emac1" }, { 0, 4, 0x00000003, "i2c0" },
	{ 0, 4, 0x0000000c, "i2c1" }, { 0, 3, 0x000003e0, "i2s0" },
	{ 0, 2, 0x00000c00, "i2c3" }, { 0, 2, 0x00001000, "pwm5" },
	{ 2, 2, 0x0001ffff, "nand0" }, { 2, 3, 0x0001ef63, "mmc2" },
	{ 2, 4, 0x0001809d, "spi0" },
	{ 3, 2, 0x0fffffff, "lcd0" }, { 3, 3, 0x000003ff, "lvds0" },
	{ 3, 4, 0x00000fff, "ts0" }, { 3, 3, 0x000ffc00, "lvds1" },
	{ 3, 4, 0x0007f000, "sim" }, { 3, 2, 0x10000000, "pwm0" },
	{ 4, 2, 0x007fffff, "csi" }, { 4, 5, 0x00300000, "i2c2" },
	{ 4, 4, 0x00400000, "tcon0" },
	{ 5, 2, 0x0000003f, "mmc0" }, { 5, 3, 0x0000002b, "jtag" },
	{ 5, 3, 0x00000014, "uart0" },
	{ 6, 2, 0x0000003f, "mmc1" }, { 6, 2, 0x000003c0, "uart1" },
	{ 6, 4, 0x000001c0, "jtag" }, { 6, 3, 0x00000500, "clock" },
	{ 6, 2, 0x00007c00, "i2s2" }, { 6, 2, 0x00078000, "uart2" },
	{ 6, 5, 0x00018000, "i2c4" }, { 6, 5, 0x00060000, "i2c3" },
	{ 6, 4, 0x00080000, "pwm1" },
	{ 7, 2, 0x00000003, "uart0" }, { 7, 4, 0x00000001, "pwm3" },
	{ 7, 5, 0x00000003, "i2c1" }, { 7, 4, 0x00000002, "pwm4" },
	{ 7, 2, 0x0000000c, "uart5" }, { 7, 3, 0x00000014, "spdif" },
	{ 7, 4, 0x00000004, "pwm2" }, { 7, 5, 0x0000000c, "i2c2" },
	{ 7, 4, 0x00000008, "pwm1" }, { 7, 5, 0x00000030, "i2c3" },
	{ 7, 2, 0x000001e0, "uart2" }, { 7, 3, 0x000000e0, "i2s3" },
	{ 7, 4, 0x000003e0, "spi1" }, { 7, 5, 0x000000c0, "i2c4" },
	{ 7, 3, 0x00000100, "i2s3_dout0" }, { 7, 5, 0x00000100, "i2s3_din1" },
	{ 7, 3, 0x00000200, "i2s3_din0" }, { 7, 5, 0x00000200, "i2s3_dout1" },
	{ 7, 3, 0x00000400, "ir_rx" },
	{ 8, 2, 0x0001ffff, "emac0" }, { 8, 3, 0x0000001f, "dmic" },
	{ 8, 4, 0x00000007, "i2s0" }, { 8, 5, 0x00000007, "hdmi" },
	{ 8, 4, 0x00000008, "i2s0_dout0" }, { 8, 5, 0x00000008, "i2s0_din1" },
	{ 8, 4, 0x00000010, "i2s0_din0" }, { 8, 5, 0x00000010, "i2s0_dout1" },
	{ 8, 3, 0x000001e0, "uart2" }, { 8, 4, 0x0001ffe0, "ts0" },
	{ 8, 5, 0x00000060, "i2c0" }, { 8, 5, 0x00000180, "i2c1" },
	{ 8, 3, 0x00001e00, "uart3" }, { 8, 5, 0x00000600, "i2c2" },
	{ 8, 5, 0x00000800, "pwm1" }, { 8, 5, 0x00001000, "pwm2" },
	{ 8, 3, 0x0001e000, "uart4" }, { 8, 5, 0x00002000, "pwm3" },
	{ 8, 5, 0x00004000, "pwm4" }, { 8, 5, 0x00018000, "clock" },
	{ 11, 2, 3, "s_rsb" }, { 11, 3, 3, "s_i2c" },
};

class PieGPIOSunxiBank;

struct SunxiSetting {
	unsigned bank, pin;
	int function, output;
	uint8_t bias;
	uint32_t drive;
	PieGPIOController::Line was;
	uint32_t wasFunction, wasPull, wasDrive;
	bool wasHigh;
};

class PieGPIOSunxi : public IOService
{
	OSDeclareDefaultStructors(PieGPIOSunxi);
	IOWorkLoop *fWorkLoop;
	IOCommandGate *fGate;
	OSArray *fBanks;
	PieGPIOSunxiBank *fByNumber[12];
	bool fReady;

	IOReturn setPinctrl(IORegistryEntry *config, const char *consumer);
	IOReturn applyPinctrl(IORegistryEntry *config, const char *consumer);
	void cleanup(void);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOWorkLoop *getWorkLoop(void) const APPLE_KEXT_OVERRIDE { return fWorkLoop; }
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1,
	    void *p2, void *p3, void *p4) APPLE_KEXT_OVERRIDE;
};

class PieGPIOSunxiBank : public PieGPIOController
{
	OSDeclareDefaultStructors(PieGPIOSunxiBank);
	IORegistryEntry *fNode;
	IOTimerEventSource *fPoll;
	unsigned fBank, fUnit;
	uint32_t fBase, fRising, fFalling, fPrevious, fEdgeHigh;
	pie_sunxi_register_t fData, fConfig[4];
	bool fLive, fStarted, fStopped;
	char fLabel[4];

	uint32_t read(unsigned off);
	void update(unsigned off, uint32_t mask, uint32_t value);
	void quiet(void);
	static void poll(OSObject *owner, IOTimerEventSource *timer);

protected:
	virtual bool hwStart(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void hwClaim(unsigned pin) APPLE_KEXT_OVERRIDE
	{ if (!hwIsOutput(pin)) { hwSetFunction(pin, 0); } }
	virtual void hwSetOutput(unsigned pin, bool output) APPLE_KEXT_OVERRIDE { hwSetFunction(pin, output ? 1 : 0); }
	virtual bool hwIsOutput(unsigned pin) APPLE_KEXT_OVERRIDE
	{ return ((read(4 * (pin / 8)) >> (4 * (pin % 8))) & 15) == 1; }
	virtual bool hwRead(unsigned pin) APPLE_KEXT_OVERRIDE { return (read(0x10) & (1U << pin)) != 0; }
	virtual void hwWrite(unsigned pin, bool high) APPLE_KEXT_OVERRIDE
	{ if (!fLines[pin].immutable) { update(0x10, 1U << pin, high ? 1U << pin : 0); } }
	virtual void hwDriveOutput(unsigned pin, bool high) APPLE_KEXT_OVERRIDE;
	virtual bool hwCanWriteMasked(void) APPLE_KEXT_OVERRIDE { return fData.reg != NULL; }
	virtual void hwWriteMasked(uint64_t mask, uint64_t levels) APPLE_KEXT_OVERRIDE
	{ pie_sunxi_register_update(&fData, (uint32_t)mask, (uint32_t)levels); }
	virtual bool hwSupportsBias(void) APPLE_KEXT_OVERRIDE { return true; }
	virtual bool hwSetBias(unsigned pin, uint8_t bias) APPLE_KEXT_OVERRIDE;
	virtual uint8_t hwGetBias(unsigned pin) APPLE_KEXT_OVERRIDE;
	virtual bool hwSupportsDrive(uint32_t mA) APPLE_KEXT_OVERRIDE { return mA >= 10 && mA <= 40 && mA % 10 == 0; }
	virtual bool hwSetDrive(unsigned pin, uint32_t mA) APPLE_KEXT_OVERRIDE;
	virtual bool hwFunctionNumber(unsigned pin, const char *name, unsigned *function) APPLE_KEXT_OVERRIDE;
	virtual void hwSetFunction(unsigned pin, unsigned function) APPLE_KEXT_OVERRIDE;
	virtual void hwSetEdges(unsigned pin, bool rising, bool falling) APPLE_KEXT_OVERRIDE;
	virtual bool hwCanDetectEdges(void) APPLE_KEXT_OVERRIDE { return fLive; }
	virtual uint64_t hwTakeEdges(void) APPLE_KEXT_OVERRIDE;
	virtual bool hwEdgeType(unsigned pin, bool *rising) APPLE_KEXT_OVERRIDE
	{ *rising = (fEdgeHigh & (1U << pin)) != 0; return true; }
	virtual IORegistryEntry *dtNode(void) APPLE_KEXT_OVERRIDE { return fNode; }
	virtual int dtBank(void) APPLE_KEXT_OVERRIDE { return fBank == 11 ? 0 : (int)fBank; }
	virtual unsigned lineNamesFirst(void) APPLE_KEXT_OVERRIDE { return fBank == 11 ? 0 : fBank * 32; }
	virtual unsigned chipNumber(void) APPLE_KEXT_OVERRIDE { return fBank; }
	virtual const char *chipLabel(void) APPLE_KEXT_OVERRIDE { return fLabel; }

public:
	bool initBank(PieGPIOSunxi *parent, IORegistryEntry *node, unsigned bank);
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	bool started(void) const { return fStarted; }
	bool available(unsigned pin, const char *consumer);
	IOReturn save(SunxiSetting *setting);
	void rollback(const SunxiSetting *setting);
	IOReturn configure(const SunxiSetting *setting, const char *consumer);
	bool functionNumber(unsigned pin, const char *name, unsigned *function)
	{ return hwFunctionNumber(pin, name, function); }
};

OSDefineMetaClassAndStructors(PieGPIOSunxi, IOService);
OSDefineMetaClassAndStructors(PieGPIOSunxiBank, PieGPIOController);

bool
PieGPIOSunxiBank::initBank(PieGPIOSunxi *parent, IORegistryEntry *node, unsigned bank)
{
	if (!init()) { return false; }
	fNode = node;
	fNode->retain();
	fBank = bank;
	fUnit = bank == 11 ? PIE_SUNXI_R_PIO : PIE_SUNXI_PIO;
	fBase = bank == 11 ? 0 : bank * 0x24;
	fLineCount = pie_sunxi_pin_count(bank);
	snprintf(fLabel, sizeof(fLabel), "P%c", 'A' + (int)bank);
	fWorkLoop = parent->getWorkLoop();
	fWorkLoop->retain();
	OSObject *group = parent->getProperty("GPIOGroupID");
	return group == NULL || setProperty("GPIOGroupID", group);
}

uint32_t
PieGPIOSunxiBank::read(unsigned off)
{
	uint32_t value = 0;
	(void)pie_sunxi_read(fUnit, fBase + off, &value);
	return value;
}

void
PieGPIOSunxiBank::update(unsigned off, uint32_t mask, uint32_t value)
{
	(void)pie_sunxi_update(fUnit, fBase + off, mask, value);
}

bool
PieGPIOSunxiBank::hwStart(IOService *)
{
	uint32_t value;
	if (pie_sunxi_read(fUnit, fBase + 0x20, &value) != kIOReturnSuccess) { return false; }
	bool cached = pie_sunxi_register(fUnit, fBase + 0x10, &fData) == kIOReturnSuccess;
	for (unsigned i = 0; cached && i < (fLineCount + 7) / 8; i++) {
		cached = pie_sunxi_register(fUnit, fBase + 4 * i, &fConfig[i]) == kIOReturnSuccess;
	}
	if (!cached) { fData.reg = NULL; }
	for (unsigned pin = 0; pin < fLineCount; pin++) {
		unsigned function = (read(4 * (pin / 8)) >> (4 * (pin % 8))) & 15;
		if ((function >= 2 && function != 7 && function != 15) || (fBank == 8 && pin == 16)) {
			Line &line = fLines[pin];
			line.immutable = line.reserved = line.peripheral = true;
			strlcpy(line.consumer, fBank == 8 && pin == 16 ? "AXP717-vbus" : "boot-peripheral", sizeof(line.consumer));
		}
	}
	fPoll = IOTimerEventSource::timerEventSource(this, poll);
	if (fPoll == NULL || fWorkLoop->addEventSource(fPoll) != kIOReturnSuccess) { return false; }
	fLive = true;
	return true;
}

bool
PieGPIOSunxiBank::start(IOService *provider)
{
	if (!PieGPIOController::start(provider)) { stop(provider); return false; }
	fStarted = true;
	return true;
}

void
PieGPIOSunxiBank::quiet(void)
{
	fLive = false;
	fRising = fFalling = 0;
	if (fPoll != NULL) { fPoll->cancelTimeout(); }
}

void
PieGPIOSunxiBank::stop(IOService *provider)
{
	if (fStopped) { return; }
	IOReturn ret = gated(^IOReturn {
		quiet();
		for (unsigned pin = 0; pin < fLineCount; pin++) {
			Line &line = fLines[pin];
			if (line.owner != NULL) { releaseLines(line.owner); }
			line.kernelFn = NULL;
			line.kernelRefcon = NULL;
			line.debounceDeadline = 0;
		}
		if (fChipClients != NULL) { fChipClients->flushCollection(); }
		fStopped = true;
		fGate->disable();
		PieGPIOController::stop(provider);
		return kIOReturnSuccess;
	});
	if (ret != kIOReturnSuccess) { quiet(); fStopped = true; PieGPIOController::stop(provider); }
	if (fPoll != NULL && fPoll->getWorkLoop() != NULL) { fWorkLoop->removeEventSource(fPoll); }
	fStarted = false;
}

void
PieGPIOSunxiBank::free(void)
{
	if (fPoll != NULL && fPoll->getWorkLoop() != NULL) { fWorkLoop->removeEventSource(fPoll); }
	OSSafeReleaseNULL(fPoll);
	OSSafeReleaseNULL(fNode);
	PieGPIOController::free();
}

void
PieGPIOSunxiBank::hwDriveOutput(unsigned pin, bool high)
{
	if (fLines[pin].immutable) { return; }
	if (fData.reg == NULL) {
		hwWrite(pin, high);
		hwSetOutput(pin, true);
		return;
	}
	uint32_t bit = 1U << pin, shift = 4 * (pin % 8);
	volatile uint32_t *config = fConfig[pin / 8].reg;
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(fData.lock);
	*fData.reg = (*fData.reg & ~bit) | (high ? bit : 0);
	OSSynchronizeIO();
	*config = (*config & ~(15U << shift)) | (1U << shift);
	OSSynchronizeIO();
	IOSimpleLockUnlockEnableInterrupt(fData.lock, state);
}

bool
PieGPIOSunxiBank::hwSetBias(unsigned pin, uint8_t bias)
{
	if (fLines[pin].immutable || bias < 3 || bias > 5) { return false; }
	unsigned shift = 2 * (pin % 16);
	update(0x1c + 4 * (pin / 16), 3U << shift, (uint32_t)(bias - 3) << shift);
	return true;
}

uint8_t
PieGPIOSunxiBank::hwGetBias(unsigned pin)
{
	unsigned value = (read(0x1c + 4 * (pin / 16)) >> (2 * (pin % 16))) & 3;
	return value < 3 ? (uint8_t)(value + 3) : 2;
}

bool
PieGPIOSunxiBank::hwSetDrive(unsigned pin, uint32_t mA)
{
	if (fLines[pin].immutable || !hwSupportsDrive(mA)) { return false; }
	unsigned shift = 2 * (pin % 16);
	update(0x14 + 4 * (pin / 16), 3U << shift, (mA / 10 - 1) << shift);
	return true;
}

bool
PieGPIOSunxiBank::hwFunctionNumber(unsigned pin, const char *name, unsigned *function)
{
	if (pin >= fLineCount) { return false; }
	if (strcmp(name, "gpio_in") == 0) { *function = 0; return true; }
	if (strcmp(name, "gpio_out") == 0) { *function = 1; return true; }
	if (strcmp(name, "irq") == 0 && fBank != 11) { *function = 6; return true; }
	for (unsigned i = 0; i < sizeof(sFunctions) / sizeof(sFunctions[0]); i++) {
		const SunxiFunction &f = sFunctions[i];
		if (f.bank == fBank && (f.pins & (1U << pin)) != 0 && strcmp(f.name, name) == 0) {
			*function = f.function;
			return true;
		}
	}
	return false;
}

void
PieGPIOSunxiBank::hwSetFunction(unsigned pin, unsigned function)
{
	if (fLines[pin].immutable || function > 15) { return; }
	unsigned shift = 4 * (pin % 8);
	update(4 * (pin / 8), 15U << shift, function << shift);
}

void
PieGPIOSunxiBank::hwSetEdges(unsigned pin, bool rising, bool falling)
{
	if (!fLive || fLines[pin].immutable) { return; }
	uint32_t bit = 1U << pin;
	fPrevious = (fPrevious & ~bit) | (read(0x10) & bit);
	fRising = (fRising & ~bit) | (rising ? bit : 0);
	fFalling = (fFalling & ~bit) | (falling ? bit : 0);
	if ((fRising | fFalling) != 0) { fPoll->setTimeoutMS(10); }
	else { fPoll->cancelTimeout(); }
}

uint64_t
PieGPIOSunxiBank::hwTakeEdges(void)
{
	if (!fLive) { return 0; }
	uint32_t current = read(0x10);
	uint32_t changed = current ^ fPrevious;
	fPrevious = fEdgeHigh = current;
	return changed & ((current & fRising) | (~current & fFalling));
}

void
PieGPIOSunxiBank::poll(OSObject *owner, IOTimerEventSource *)
{
	PieGPIOSunxiBank *me = (PieGPIOSunxiBank *)owner;
	if (!me->fLive) { return; }
	uint64_t mono;
	absolutetime_to_nanoseconds(mach_continuous_time(), &mono);
	clock_sec_t seconds;
	clock_nsec_t ns;
	clock_get_calendar_nanotime(&seconds, &ns);
	me->handleInterrupt(mono, (uint64_t)seconds * NSEC_PER_SEC + ns);
	if (me->fLive && (me->fRising | me->fFalling) != 0) { me->fPoll->setTimeoutMS(10); }
}

bool
PieGPIOSunxiBank::available(unsigned pin, const char *consumer)
{
	refreshReservations();
	if (!fLive || pin >= fLineCount) { return false; }
	const Line &line = fLines[pin];
	return !line.immutable && line.owner == NULL &&
	       (!line.reserved || (strncmp(line.consumer, consumer, sizeof(line.consumer)) == 0 &&
	       (!line.fixedReservation || line.keptHolder)));
}

IOReturn
PieGPIOSunxiBank::save(SunxiSetting *s)
{
	uint32_t function, pull, drive, data;
	IOReturn ret = pie_sunxi_read(fUnit, fBase + 4 * (s->pin / 8), &function);
	if (ret == kIOReturnSuccess) { ret = pie_sunxi_read(fUnit, fBase + 0x1c + 4 * (s->pin / 16), &pull); }
	if (ret == kIOReturnSuccess) { ret = pie_sunxi_read(fUnit, fBase + 0x14 + 4 * (s->pin / 16), &drive); }
	if (ret == kIOReturnSuccess) { ret = pie_sunxi_read(fUnit, fBase + 0x10, &data); }
	if (ret != kIOReturnSuccess) { return ret; }
	s->was = fLines[s->pin];
	s->wasFunction = (function >> (4 * (s->pin % 8))) & 15;
	s->wasPull = (pull >> (2 * (s->pin % 16))) & 3;
	s->wasDrive = (drive >> (2 * (s->pin % 16))) & 3;
	s->wasHigh = (data & (1U << s->pin)) != 0;
	return kIOReturnSuccess;
}

void
PieGPIOSunxiBank::rollback(const SunxiSetting *s)
{
	if (s->function >= 0) { hwSetEdges(s->pin, false, false); }
	uint32_t bit = 1U << s->pin, shift = 2 * (s->pin % 16);
	IOReturn ret = pie_sunxi_update(fUnit, fBase + 0x1c + 4 * (s->pin / 16), 3U << shift, s->wasPull << shift), r;
	r = pie_sunxi_update(fUnit, fBase + 0x14 + 4 * (s->pin / 16), 3U << shift, s->wasDrive << shift);
	if (r != kIOReturnSuccess) { ret = r; }
	if (s->wasFunction == 1 && fData.reg != NULL) {
		hwDriveOutput(s->pin, s->wasHigh);
	} else {
		r = pie_sunxi_update(fUnit, fBase + 0x10, bit, s->wasHigh ? bit : 0);
		if (r != kIOReturnSuccess) { ret = r; }
		shift = 4 * (s->pin % 8);
		r = pie_sunxi_update(fUnit, fBase + 4 * (s->pin / 8), 15U << shift, s->wasFunction << shift);
		if (r != kIOReturnSuccess) { ret = r; }
	}
	if (ret != kIOReturnSuccess) { IOLog("PieGPIOSunxi: pin %u rollback failed %x\n", s->pin, ret); }
	Line &line = fLines[s->pin];
	line = s->was;
	if (s->function >= 0 && line.kernelFn != NULL) {
		hwSetEdges(s->pin, line.kernelActiveLow ? line.kernelFalling : line.kernelRising,
		    line.kernelActiveLow ? line.kernelRising : line.kernelFalling);
	}
	postInfo(s->pin, s->was.reserved ? kPieGPIOLineConfigChanged : kPieGPIOLineReleased);
}

IOReturn
PieGPIOSunxiBank::configure(const SunxiSetting *s, const char *consumer)
{
	if (!available(s->pin, consumer)) { return kIOReturnBusy; }
	dropWriters(1ULL << s->pin);
	Line &line = fLines[s->pin];
	bool first = !line.reserved;
	line.reserved = true;
	strlcpy(line.consumer, consumer, sizeof(line.consumer));
	if (s->function >= 0) {
		line.peripheral = s->function > 1;
		hwSetEdges(s->pin, false, false);
		line.kernelFn = NULL;
		line.kernelRefcon = NULL;
		line.debounceDeadline = 0;
	}
	if (s->bias != 0) { hwSetBias(s->pin, s->bias); }
	if (s->drive != 0) { hwSetDrive(s->pin, s->drive); }
	if (s->output >= 0 && s->function == 1) {
		hwDriveOutput(s->pin, s->output != 0);
	} else {
		if (s->output >= 0) { hwWrite(s->pin, s->output != 0); }
		if (s->function >= 0) { hwSetFunction(s->pin, (unsigned)s->function); }
	}
	if (first) { postInfo(s->pin, kPieGPIOLineRequested); }
	return kIOReturnSuccess;
}

bool
PieGPIOSunxi::start(IOService *provider)
{
	if (!IOService::start(provider)) { return false; }
	bool rpio = IODTMatchNubWithKeys(provider, "'allwinner,sun50i-h616-r-pinctrl'");
	fWorkLoop = IOWorkLoop::workLoop();
	fGate = IOCommandGate::commandGate(this);
	fBanks = OSArray::withCapacity(9);
	uint32_t handle;
	OSData *cells = OSDynamicCast(OSData, provider->getProperty("#gpio-cells"));
	if (fWorkLoop == NULL || fGate == NULL || fBanks == NULL || cells == NULL || cells->getLength() != 4 ||
	    OSReadBigInt32(cells->getBytesNoCopy(), 0) != 3 || !PieGPIOReadPHandle(provider, &handle) ||
	    fWorkLoop->addEventSource(fGate) != kIOReturnSuccess) { cleanup(); return false; }
	for (unsigned b = rpio ? 11 : 0; b < (rpio ? 12U : 9U); b++) {
		if (pie_sunxi_pin_count(b) == 0) { continue; }
		PieGPIOSunxiBank *bank = OSTypeAlloc(PieGPIOSunxiBank);
		bool ok = bank != NULL && bank->initBank(this, provider, b) && bank->attach(this);
		if (ok && !fBanks->setObject(bank)) { bank->detach(this); ok = false; }
		if (ok) { ok = bank->start(this); }
		if (ok) { fByNumber[b] = bank; }
		OSSafeReleaseNULL(bank);
		if (!ok) { cleanup(); return false; }
	}
	if (!setProperty(kPieGPIOPHandleKey, handle, 32) || !setProperty(kPieGPIOCellsKey, 3, 32)) {
		cleanup(); return false;
	}
	fGate->runActionBlock(^IOReturn { fReady = true; return kIOReturnSuccess; });
	IOLog("PieGPIOSunxi: %s banks, edges polled at 10 ms\n", rpio ? "PL" : "PA-PC-PD-PE-PF-PG-PH-PI");
	registerService();
	return true;
}

void
PieGPIOSunxi::cleanup(void)
{
	if (fGate != NULL && fGate->getWorkLoop() != NULL) {
		fGate->runActionBlock(^IOReturn { fReady = false; return kIOReturnSuccess; });
	}
	for (unsigned i = fBanks != NULL ? fBanks->getCount() : 0; i > 0; i--) {
		PieGPIOSunxiBank *bank = (PieGPIOSunxiBank *)fBanks->getObject(i - 1);
		if (bank->started()) { bank->terminate(kIOServiceRequired | kIOServiceSynchronous); }
		else if (bank->getProvider() != NULL) { bank->detach(this); }
	}
	OSSafeReleaseNULL(fBanks);
	bzero(fByNumber, sizeof(fByNumber));
	if (fGate != NULL && fGate->getWorkLoop() != NULL) { fWorkLoop->removeEventSource(fGate); }
}

void PieGPIOSunxi::stop(IOService *provider) { cleanup(); IOService::stop(provider); }

void
PieGPIOSunxi::free(void)
{
	cleanup();
	OSSafeReleaseNULL(fGate);
	OSSafeReleaseNULL(fWorkLoop);
	IOService::free();
}

IOReturn
PieGPIOSunxi::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
	if (name->isEqualTo(kPieGPIOSetPinctrl)) {
		return setPinctrl((IORegistryEntry *)p1, p2 != NULL ? (const char *)p2 : "kernel");
	}
	return IOService::callPlatformFunction(name, wait, p1, p2, p3, p4);
}

IOReturn
PieGPIOSunxi::setPinctrl(IORegistryEntry *config, const char *consumer)
{
	return fGate != NULL ? fGate->runActionBlock(^IOReturn {
		return fReady ? applyPinctrl(config, consumer) : kIOReturnNotReady;
	}) : kIOReturnNotReady;
}

IOReturn
PieGPIOSunxi::applyPinctrl(IORegistryEntry *config, const char *consumer)
{
	IORegistryEntry *ancestor = config;
	for (unsigned n = 0; ancestor != NULL && ancestor != getProvider() && n < 32; n++) {
		ancestor = ancestor->getParentEntry(gIODTPlane);
	}
	if (config == NULL || ancestor != getProvider()) { return kIOReturnBadArgument; }
	OSArray *groups = OSArray::withCapacity(4);
	SunxiSetting *pins = IONewZero(SunxiSetting, 160);
	if (groups == NULL || pins == NULL) {
		OSSafeReleaseNULL(groups);
		if (pins != NULL) { IODelete(pins, SunxiSetting, 160); }
		return kIOReturnNoMemory;
	}
	IOReturn ret = kIOReturnSuccess;
	if (config->getProperty("pins") != NULL) {
		if (!groups->setObject(config)) { ret = kIOReturnNoMemory; }
	} else {
		OSIterator *it = config->getChildIterator(gIODTPlane);
		for (IORegistryEntry *node; it != NULL && (node = OSDynamicCast(IORegistryEntry, it->getNextObject())) != NULL;) {
			if (node->getProperty("pins") != NULL && !groups->setObject(node)) { ret = kIOReturnNoMemory; break; }
		}
		OSSafeReleaseNULL(it);
	}
	unsigned count = 0;
	for (unsigned g = 0; ret == kIOReturnSuccess && g < groups->getCount(); g++) {
		IORegistryEntry *node = (IORegistryEntry *)groups->getObject(g);
		OSData *names = OSDynamicCast(OSData, node->getProperty("pins"));
		OSData *function = OSDynamicCast(OSData, node->getProperty("function"));
		OSData *drive = OSDynamicCast(OSData, node->getProperty("drive-strength"));
		const char *fn = function != NULL ? (const char *)function->getBytesNoCopy() : NULL;
		if (names == NULL || names->getLength() == 0 ||
		    (function != NULL && (function->getLength() == 0 || strnlen(fn, function->getLength()) + 1 != function->getLength())) ||
		    (drive != NULL && drive->getLength() != 4)) { ret = kIOReturnBadArgument; break; }
		bool up = node->getProperty("bias-pull-up") != NULL, down = node->getProperty("bias-pull-down") != NULL;
		bool none = node->getProperty("bias-disable") != NULL, input = node->getProperty("input-enable") != NULL;
		bool high = node->getProperty("output-high") != NULL, low = node->getProperty("output-low") != NULL;
		uint32_t mA = drive != NULL ? OSReadBigInt32(drive->getBytesNoCopy(), 0) : 0;
		if ((unsigned)up + (unsigned)down + (unsigned)none > 1 || (high && low) || ((high || low) && input)) {
			ret = kIOReturnBadArgument; break;
		}
		if (drive != NULL && (mA < 10 || mA > 40 || mA % 10 != 0)) { ret = kIOReturnUnsupported; break; }
		const char *q = (const char *)names->getBytesNoCopy();
		for (unsigned off = 0; off < names->getLength() && ret == kIOReturnSuccess;) {
			size_t length = strnlen(q + off, names->getLength() - off);
			if (length < 3 || length > 4 || length == names->getLength() - off || q[off] != 'P' ||
			    q[off + 1] < 'A' || q[off + 1] > 'L' || count == 160) { ret = kIOReturnBadArgument; break; }
			SunxiSetting &s = pins[count];
			s.bank = q[off + 1] - 'A';
			s.pin = 0;
			for (unsigned i = 2; i < length; i++) {
				if (q[off + i] < '0' || q[off + i] > '9') { ret = kIOReturnBadArgument; break; }
				s.pin = s.pin * 10 + q[off + i] - '0';
			}
			PieGPIOSunxiBank *bank = fByNumber[s.bank];
			if (ret != kIOReturnSuccess || bank == NULL || s.pin >= bank->lineCount()) { ret = kIOReturnBadArgument; break; }
			s.function = -1;
			unsigned number;
			if (fn != NULL) {
				if (!bank->functionNumber(s.pin, fn, &number)) { ret = kIOReturnUnsupported; break; }
				s.function = (int)number;
			}
			if (input || high || low) {
				if (s.function >= 0 && s.function != (input ? 0 : 1)) { ret = kIOReturnBadArgument; break; }
				s.function = input ? 0 : 1;
			}
			s.output = high ? 1 : low ? 0 : -1;
			s.bias = up ? 4 : down ? 5 : none ? 3 : 0;
			s.drive = mA;
			for (unsigned i = 0; i < count; i++) {
				if (pins[i].bank == s.bank && pins[i].pin == s.pin) { ret = kIOReturnBadArgument; break; }
			}
			count++;
			off += (unsigned)length + 1;
		}
	}
	groups->release();
	if (ret == kIOReturnSuccess && count == 0) { ret = kIOReturnNotFound; }
	if (ret == kIOReturnSuccess) {
		for (unsigned i = 0; i < count; i++) {
			if (!fByNumber[pins[i].bank]->available(pins[i].pin, consumer)) { ret = kIOReturnBusy; break; }
		}
		for (unsigned i = 0; ret == kIOReturnSuccess && i < count; i++) {
			ret = fByNumber[pins[i].bank]->save(&pins[i]);
		}
		if (ret == kIOReturnSuccess) {
			for (unsigned i = 0; i < count; i++) {
				ret = fByNumber[pins[i].bank]->configure(&pins[i], consumer);
				if (ret != kIOReturnSuccess) {
					for (unsigned j = i; j-- > 0;) { fByNumber[pins[j].bank]->rollback(&pins[j]); }
					break;
				}
			}
		}
	}
	IODelete(pins, SunxiSetting, 160);
	return ret;
}
