/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>

#include "PieGPIOController.h"
#include "PieGPIOKernel.h"

enum {
	LINES            = 180,
	DT_LINES         = 181,
	BANK_LINES       = kPieGPIOMaxChipLines,
	BANKS            = (LINES + BANK_LINES - 1) / BANK_LINES,
	LINE_STRIDE      = 0x1000,

	CONTROL          = 0x0,
	CONTROL_PULL     = 3U << 0,
	CONTROL_FUNCTION = 0xFU << 2,
	CONTROL_DRIVE    = 7U << 6,
	CONTROL_OUTPUT   = 1U << 9,
	LEVEL            = 0x4,
	LEVEL_IN         = 1U << 0,
	LEVEL_OUT        = 1U << 1,
	EDGES            = 0x8,
	EDGES_ON         = 1U << 0,
	EDGES_POLARITY   = 1U << 1,
	EDGES_RISING     = 1U << 2,
	EDGES_FALLING    = 1U << 3,
	EDGES_LATCH      = 1U << 4,
	EDGES_TO_CPUS    = 3U << 5,
	EDGES_ALL        = 0xFF,
	LATCHED          = 0xC,

	PULL_NONE        = 0,
	PULL_DOWN        = 1,
	PULL_UP          = 3,

	WLAN_ENABLE      = 20,
	PERST            = 79,

	STRAY_LIMIT      = 1000,
	MAX_PASSES       = 8,
};

enum { WEST, SOUTH, NORTH, BLOCKS };
static const uint32_t kBase[BLOCKS] = { 0x0F100000, 0x0F500000, 0x0F900000 };
static const uint64_t kSouth[BANKS] = { 0xFFFFFFFF0F00000FULL, 0xE00000000FE01FE3ULL, 0x1F };
static const uint64_t kNorth[BANKS] = { 0x00000000F0FFFFF0ULL, 0x1FFFFFFFF01FE01CULL, 0 };

static const struct {
	uint8_t first, last, number;
	const char *name;
} kFunctions[] = {
	{ 0, LINES - 1, 0, "gpio" },
	{ 0, 3, 1, "qup19" },
	{ 36, 37, 1, "qup13" },
	{ 80, 80, 1, "pci_e0" },
	{ 115, 116, 1, "qup2" },
	{ 136, 136, 2, "gcc_gp1" },
};

class PieGPIOQcomBank;

class PieGPIOQcom : public IOService
{
	OSDeclareDefaultStructors(PieGPIOQcom);

	IOMemoryMap *fMaps[BLOCKS];
	IOWorkLoop *fWorkLoop;
	IOCommandGate *fGate;
	IOFilterInterruptEventSource *fInterrupt;
	PieGPIOQcomBank *fBanks[BANKS];
	_Atomic uint64_t fStamp;
	unsigned fStray;
	bool fReady;

	static bool filter(OSObject *owner, IOFilterInterruptEventSource *source);
	static void action(OSObject *owner, IOInterruptEventSource *source, int count);
	void cleanup(void);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOWorkLoop *getWorkLoop(void) const APPLE_KEXT_OVERRIDE { return fWorkLoop; }
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1,
	    void *p2, void *p3, void *p4) APPLE_KEXT_OVERRIDE;

	volatile uint32_t *block(unsigned b) { return (volatile uint32_t *)fMaps[b]->getVirtualAddress(); }
	bool hasInterrupt(void) const { return fInterrupt != NULL && fStray < STRAY_LIMIT; }
};

class PieGPIOQcomBank : public PieGPIOController
{
	OSDeclareDefaultStructors(PieGPIOQcomBank);

	PieGPIOQcom *fParent;
	IOService *fNode;
	unsigned fBank;
	uint64_t fUsable, fArmed;
	char fLabel[24];

	bool usable(unsigned line) const { return line < fLineCount && (fUsable & (1ULL << line)); }
	volatile uint32_t *reg(unsigned line, unsigned offset)
	{
		if (!usable(line)) { return NULL; }
		uint64_t bit = 1ULL << line;
		unsigned block = kSouth[fBank] & bit ? SOUTH : kNorth[fBank] & bit ? NORTH : WEST;
		return fParent->block(block) + ((lineNamesFirst() + line) * LINE_STRIDE + offset) / 4;
	}
	uint32_t read(unsigned line, unsigned offset)
	{
		volatile uint32_t *p = reg(line, offset);
		return p != NULL ? *p : 0;
	}
	void change(unsigned line, unsigned offset, uint32_t mask, uint32_t value)
	{
		volatile uint32_t *p = reg(line, offset);
		if (p != NULL) {
			*p = (*p & ~mask) | value;
			(void)*p;
		}
	}

protected:
	virtual bool hwStart(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void hwClaim(unsigned line) APPLE_KEXT_OVERRIDE
	{ if (read(line, CONTROL) & CONTROL_FUNCTION) { change(line, CONTROL, CONTROL_FUNCTION | CONTROL_OUTPUT, 0); } }
	virtual void hwDriveOutput(unsigned line, bool high) APPLE_KEXT_OVERRIDE;
	virtual bool hwCanUseGPIO(unsigned line) APPLE_KEXT_OVERRIDE { return usable(line); }
	virtual void hwSetOutput(unsigned line, bool output) APPLE_KEXT_OVERRIDE
	{ change(line, CONTROL, CONTROL_OUTPUT, output ? CONTROL_OUTPUT : 0); }
	virtual bool hwIsOutput(unsigned line) APPLE_KEXT_OVERRIDE { return (read(line, CONTROL) & CONTROL_OUTPUT) != 0; }
	virtual bool hwRead(unsigned line) APPLE_KEXT_OVERRIDE { return (read(line, LEVEL) & LEVEL_IN) != 0; }
	virtual void hwWrite(unsigned line, bool high) APPLE_KEXT_OVERRIDE
	{ change(line, LEVEL, LEVEL_OUT, high ? LEVEL_OUT : 0); }
	virtual bool hwCanWriteMasked(void) override { return true; }
	virtual void hwWriteMasked(uint64_t mask, uint64_t levels) override
	{
		for (; mask != 0; mask &= mask - 1) {
			unsigned line = (unsigned)__builtin_ctzll(mask);
			hwWrite(line, (levels & (1ULL << line)) != 0);
		}
	}
	virtual bool hwSupportsBias(void) APPLE_KEXT_OVERRIDE { return true; }
	virtual bool hwSetBias(unsigned line, uint8_t bias) APPLE_KEXT_OVERRIDE;
	virtual uint8_t hwGetBias(unsigned line) APPLE_KEXT_OVERRIDE;
	virtual bool hwSupportsDrive(uint32_t mA) APPLE_KEXT_OVERRIDE { return mA >= 2 && mA <= 16 && mA % 2 == 0; }
	virtual bool hwSetDrive(unsigned line, uint32_t mA) APPLE_KEXT_OVERRIDE;
	virtual bool hwFunctionNumber(unsigned line, const char *name, unsigned *fsel) APPLE_KEXT_OVERRIDE;
	virtual void hwSetFunction(unsigned line, unsigned fsel) APPLE_KEXT_OVERRIDE;
	virtual void hwSetEdges(unsigned line, bool rising, bool falling) APPLE_KEXT_OVERRIDE;
	virtual bool hwCanDetectEdges(void) APPLE_KEXT_OVERRIDE { return fParent->hasInterrupt(); }
	virtual uint64_t hwTakeEdges(void) APPLE_KEXT_OVERRIDE;
	virtual IORegistryEntry *dtNode(void) APPLE_KEXT_OVERRIDE { return fNode; }
	virtual int dtBank(void) APPLE_KEXT_OVERRIDE { return (int)fBank; }
	virtual unsigned dtCells(void) APPLE_KEXT_OVERRIDE { return 2; }
	virtual bool sharesPinctrl(void) APPLE_KEXT_OVERRIDE { return true; }
	virtual unsigned chipNumber(void) APPLE_KEXT_OVERRIDE { return fBank; }
	virtual const char *chipLabel(void) APPLE_KEXT_OVERRIDE { return fLabel; }
	virtual unsigned lineNamesFirst(void) APPLE_KEXT_OVERRIDE { return fBank * BANK_LINES; }

public:
	bool initBank(PieGPIOQcom *parent, IOService *node, unsigned bank, uint64_t usable);
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	bool edgesLatched(void);
	IOReturn applyPinctrl(IORegistryEntry *config, const char *consumer) { return setPinctrl(config, consumer); }
};

OSDefineMetaClassAndStructors(PieGPIOQcom, IOService);
OSDefineMetaClassAndStructors(PieGPIOQcomBank, PieGPIOController);

static bool
readRanges(IOService *node, uint64_t usable[BANKS])
{
	OSData *ranges = OSDynamicCast(OSData, node->getProperty("gpio-reserved-ranges"));
	OSData *kernel = OSDynamicCast(OSData, node->getProperty(kPieGPIOKernelLinesKey));
	if (ranges == NULL || ranges->getLength() == 0 || ranges->getLength() % 8 != 0 ||
	    kernel == NULL || kernel->getLength() == 0 || kernel->getLength() % 4 != 0) {
		return false;
	}
	for (unsigned i = 0; i < kernel->getLength(); i += 4) {
		if (OSReadBigInt32(kernel->getBytesNoCopy(), i) >= LINES) { return false; }
	}
	for (unsigned n = 0; n < LINES; n++) {
		usable[n / BANK_LINES] |= 1ULL << (n % BANK_LINES);
	}
	for (unsigned i = 0; i < ranges->getLength(); i += 8) {
		uint32_t first = OSReadBigInt32(ranges->getBytesNoCopy(), i);
		uint32_t count = OSReadBigInt32(ranges->getBytesNoCopy(), i + 4);
		if (first >= DT_LINES || count == 0 || count > DT_LINES - first) { return false; }
		for (unsigned n = first; n < first + count && n < LINES; n++) {
			usable[n / BANK_LINES] &= ~(1ULL << (n % BANK_LINES));
		}
	}
	return true;
}

bool
PieGPIOQcom::start(IOService *provider)
{
	uint32_t handle;
	uint64_t usable[BANKS] = {};
	if (!IOService::start(provider) || !PieGPIOReadPHandle(provider, &handle) || !readRanges(provider, usable)) {
		IOLog("PieGPIOQcom: missing or invalid pin reservations or handle\n");
		return false;
	}
	for (unsigned b = 0; b < BLOCKS; b++) {
		fMaps[b] = provider->mapDeviceMemoryWithIndex(b, kIOMapInhibitCache);
		if (fMaps[b] == NULL || fMaps[b]->getPhysicalAddress() != kBase[b] ||
		    fMaps[b]->getLength() < LINES * LINE_STRIDE || !fMaps[b]->getVirtualAddress()) {
			IOLog("PieGPIOQcom: no register block %u\n", b);
			return false;
		}
	}
	fWorkLoop = IOWorkLoop::workLoop();
	fGate = IOCommandGate::commandGate(this);
	if (fWorkLoop == NULL || fGate == NULL || fWorkLoop->addEventSource(fGate) != kIOReturnSuccess) {
		IOLog("PieGPIOQcom: cannot start the work loop\n");
		return false;
	}
	fInterrupt = IOFilterInterruptEventSource::filterInterruptEventSource(this, action, filter, provider, 0);
	if (fInterrupt == NULL || fWorkLoop->addEventSource(fInterrupt) != kIOReturnSuccess) {
		OSSafeReleaseNULL(fInterrupt);
		IOLog("PieGPIOQcom: no interrupt for edges\n");
	}
	for (unsigned b = 0; b < BANKS; b++) {
		PieGPIOQcomBank *bank = OSTypeAlloc(PieGPIOQcomBank);
		bool ok = bank != NULL && bank->initBank(this, provider, b, usable[b]) && bank->attach(this);
		if (ok && !bank->start(this)) {
			bank->stop(this);
			bank->detach(this);
			ok = false;
		}
		if (!ok) {
			IOLog("PieGPIOQcom: cannot start bank %u\n", b);
			OSSafeReleaseNULL(bank);
			cleanup();
			return false;
		}
		fBanks[b] = bank;
	}
	if (!setProperty(kPieGPIOCellsKey, 2, 32) || !setProperty(kPieGPIOBankLinesKey, BANK_LINES, 32) ||
	    !setProperty(kPieGPIOPHandleKey, handle, 32)) {
		IOLog("PieGPIOQcom: cannot publish the banks\n");
		cleanup();
		return false;
	}
	fGate->runActionBlock(^IOReturn { fReady = true; return kIOReturnSuccess; });
	if (fInterrupt != NULL) { fInterrupt->enable(); }
	registerService();
	return true;
}

void
PieGPIOQcom::cleanup(void)
{
	if (fInterrupt != NULL) {
		fInterrupt->disable();
		fWorkLoop->removeEventSource(fInterrupt);
		OSSafeReleaseNULL(fInterrupt);
	}
	if (fGate != NULL && fGate->getWorkLoop() != NULL) {
		fGate->runActionBlock(^IOReturn { fReady = false; return kIOReturnSuccess; });
		fWorkLoop->removeEventSource(fGate);
	}
	for (unsigned i = BANKS; i != 0; i--) {
		PieGPIOQcomBank *bank = fBanks[i - 1];
		if (bank != NULL) {
			bank->terminate(kIOServiceRequired | kIOServiceSynchronous);
			OSSafeReleaseNULL(fBanks[i - 1]);
		}
	}
}

void
PieGPIOQcom::stop(IOService *provider)
{
	cleanup();
	IOService::stop(provider);
}

void
PieGPIOQcom::free(void)
{
	cleanup();
	OSSafeReleaseNULL(fGate);
	OSSafeReleaseNULL(fWorkLoop);
	for (unsigned b = 0; b < BLOCKS; b++) { OSSafeReleaseNULL(fMaps[b]); }
	IOService::free();
}

bool
PieGPIOQcom::filter(OSObject *owner, IOFilterInterruptEventSource *)
{
	PieGPIOQcom *self = (PieGPIOQcom *)owner;
	uint64_t none = 0;
	__c11_atomic_compare_exchange_strong(&self->fStamp, &none, mach_continuous_time(),
	    __ATOMIC_RELAXED, __ATOMIC_RELAXED);
	return true;
}

void
PieGPIOQcom::action(OSObject *owner, IOInterruptEventSource *source, int)
{
	PieGPIOQcom *self = (PieGPIOQcom *)owner;
	uint64_t at = __c11_atomic_exchange(&self->fStamp, 0, __ATOMIC_RELAXED);
	if (!self->fReady) { return; }
	for (unsigned pass = 0; pass < MAX_PASSES; pass++) {
		uint64_t now = mach_continuous_time();
		if (pass || at == 0 || at > now) { at = now; }
		uint64_t atNs, nowNs;
		absolutetime_to_nanoseconds(at, &atNs);
		absolutetime_to_nanoseconds(now, &nowNs);
		clock_sec_t s;
		clock_nsec_t ns;
		clock_get_calendar_nanotime(&s, &ns);
		uint64_t real = (uint64_t)s * NSEC_PER_SEC + ns - (nowNs - atNs);
		bool any = false;
		for (PieGPIOQcomBank *bank : self->fBanks) {
			if (bank->edgesLatched()) {
				bank->handleInterrupt(atNs, real);
				any = true;
			}
		}
		if (!any) {
			if (!pass && ++self->fStray == STRAY_LIMIT) {
				IOLog("PieGPIOQcom: interrupt stuck, disabling edges\n");
				source->disable();
			}
			break;
		}
		self->fStray = 0;
	}
}

IOReturn
PieGPIOQcom::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
	if (!name->isEqualTo(kPieGPIOSetPinctrl)) {
		return IOService::callPlatformFunction(name, wait, p1, p2, p3, p4);
	}
	return fGate->runActionBlock(^IOReturn {
		if (!fReady) { return kIOReturnNotReady; }
		const char *consumer = p2 != NULL ? (const char *)p2 : "kernel";
		IOReturn result = kIOReturnNotFound;
		for (PieGPIOQcomBank *bank : fBanks) {
			IOReturn ret = bank->applyPinctrl((IORegistryEntry *)p1, consumer);
			if (ret == kIOReturnSuccess) {
				result = ret;
			} else if (ret != kIOReturnNotFound) {
				return ret;
			}
		}
		return result;
	});
}

bool
PieGPIOQcomBank::initBank(PieGPIOQcom *parent, IOService *node, unsigned bank, uint64_t usable)
{
	if (!init()) { return false; }
	fParent = parent;
	fNode = node;
	fNode->retain();
	fBank = bank;
	fUsable = usable;
	fLineCount = bank + 1 < BANKS ? (unsigned)BANK_LINES : LINES - bank * BANK_LINES;
	snprintf(fLabel, sizeof(fLabel), "tlmm-%u", lineNamesFirst());
	fWorkLoop = parent->getWorkLoop();
	fWorkLoop->retain();
	OSObject *group = parent->getProperty("GPIOGroupID");
	return group == NULL || setProperty("GPIOGroupID", group);
}

void
PieGPIOQcomBank::stop(IOService *provider)
{
	gated(^IOReturn {
		for (unsigned line = 0; line < fLineCount; line++) {
			if (fArmed & (1ULL << line)) { hwSetEdges(line, false, false); }
		}
		dropWriters(~0ULL);
		fUsable = 0;
		return kIOReturnSuccess;
	});
	PieGPIOController::stop(provider);
}

void
PieGPIOQcomBank::free(void)
{
	OSSafeReleaseNULL(fNode);
	PieGPIOController::free();
}

bool
PieGPIOQcomBank::hwStart(IOService *)
{
	for (unsigned line = 0; line < fLineCount; line++) {
		if (!usable(line)) {
			Line &l = fLines[line];
			l.immutable = l.reserved = l.peripheral = true;
			strlcpy(l.consumer, "firmware", sizeof(l.consumer));
			continue;
		}
		if (read(line, EDGES) & EDGES_ON) {
			change(line, EDGES, EDGES_ON, 0);
		}
	}
	return true;
}

void
PieGPIOQcomBank::hwDriveOutput(unsigned line, bool high)
{
	if (!usable(line)) { return; }
	unsigned pin = lineNamesFirst() + line;
	hwWrite(line, high);
	if ((pin == WLAN_ENABLE || pin == PERST) && fLines[line].reserved &&
	    strcmp(fLines[line].consumer, "QcomPCIe") == 0) {
		uint32_t pad = pin == WLAN_ENABLE && high ? CONTROL_DRIVE | PULL_UP : (uint32_t)PULL_DOWN;
		change(line, CONTROL, CONTROL_OUTPUT | CONTROL_DRIVE | CONTROL_PULL, CONTROL_OUTPUT | pad);
	} else if ((pin == 85 || pin == 136) && !strcmp(fLines[line].consumer, "QcomVibrator")) {
		uint32_t drive = pin == 136 ? 3U << 6 : 0;
		change(line, CONTROL, CONTROL_OUTPUT | CONTROL_DRIVE | CONTROL_PULL, CONTROL_OUTPUT | drive);
	} else {
		hwSetOutput(line, true);
	}
}

void
PieGPIOQcomBank::hwSetFunction(unsigned line, unsigned fsel)
{
	if (!usable(line)) { return; }
	uint32_t mask = CONTROL_FUNCTION | CONTROL_OUTPUT;
	if (fsel == 0 && lineNamesFirst() + line == PERST && strcmp(fLines[line].consumer, "QcomPCIe") == 0) {
		mask = CONTROL_FUNCTION;
	}
	change(line, CONTROL, mask, (fsel << 2) & CONTROL_FUNCTION);
}

bool
PieGPIOQcomBank::hwSetBias(unsigned line, uint8_t bias)
{
	if (!usable(line) || bias < 3 || bias > 5) {
		return false;
	}
	change(line, CONTROL, CONTROL_PULL, bias == 4 ? PULL_UP : bias == 5 ? PULL_DOWN : PULL_NONE);
	return true;
}

uint8_t
PieGPIOQcomBank::hwGetBias(unsigned line)
{
	if (!usable(line)) {
		return 2;
	}
	uint32_t pull = read(line, CONTROL) & CONTROL_PULL;
	return pull == PULL_NONE ? 3 : pull == PULL_UP ? 4 : pull == PULL_DOWN ? 5 : 2;
}

bool
PieGPIOQcomBank::hwSetDrive(unsigned line, uint32_t mA)
{
	if (!usable(line) || !hwSupportsDrive(mA)) {
		return false;
	}
	change(line, CONTROL, CONTROL_DRIVE, (mA / 2 - 1) << 6);
	return true;
}

bool
PieGPIOQcomBank::hwFunctionNumber(unsigned line, const char *name, unsigned *fsel)
{
	unsigned number = fBank * BANK_LINES + line;
	for (unsigned i = 0; i < sizeof(kFunctions) / sizeof(kFunctions[0]); i++) {
		if (number >= kFunctions[i].first && number <= kFunctions[i].last && strcmp(name, kFunctions[i].name) == 0) {
			*fsel = kFunctions[i].number;
			return true;
		}
	}
	return false;
}

void
PieGPIOQcomBank::hwSetEdges(unsigned line, bool rising, bool falling)
{
	if (!usable(line)) {
		return;
	}
	fArmed &= ~(1ULL << line);
	change(line, EDGES, EDGES_ON, 0);
	if (!rising && !falling) {
		return;
	}
	change(line, EDGES, EDGES_ALL, EDGES_TO_CPUS | EDGES_LATCH | EDGES_POLARITY |
	    (rising ? EDGES_RISING : 0) | (falling ? EDGES_FALLING : 0));
	volatile uint32_t *latch = reg(line, LATCHED);
	*latch = 0;
	(void)*latch;
	fArmed |= 1ULL << line;
	change(line, EDGES, 0, EDGES_ON);
}

bool
PieGPIOQcomBank::edgesLatched(void)
{
	for (uint64_t left = fArmed; left != 0; left &= left - 1) {
		if (read((unsigned)__builtin_ctzll(left), LATCHED) & 1) {
			return true;
		}
	}
	return false;
}

uint64_t
PieGPIOQcomBank::hwTakeEdges(void)
{
	uint64_t taken = 0;
	for (uint64_t left = fArmed; left != 0; left &= left - 1) {
		unsigned line = (unsigned)__builtin_ctzll(left);
		volatile uint32_t *latch = reg(line, LATCHED);
		if (latch != NULL && (*latch & 1)) {
			*latch = 0;
			(void)*latch;
			taken |= 1ULL << line;
		}
	}
	return taken;
}
