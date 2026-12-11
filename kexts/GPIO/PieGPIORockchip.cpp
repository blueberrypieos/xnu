/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * PieGPIORockchip matches rockchip,rk3568-pinctrl. Its GPIO bank children
 * are gpiochip0..4, labelled gpio0..4, on one work loop. Each bank uses
 * its own level-triggered GIC interrupt. GRF and clock accesses go through
 * <pie/rockchip.h>. Debouncing is the family's software debounce.
 * Start enables the bank clocks and leaves them running after stop.
 *
 * kPieGPIOSetPinctrl accepts rockchip,pins quads. Their pcfg nodes may
 * specify bias-disable, bias-pull-up, bias-pull-down, drive-strength
 * levels 0..5, input-enable, output-low and output-high. Configured lines
 * stay the consumer's until kPieGPIORelease. Reapplying GPIO pinctrl for
 * the same consumer preserves the line's edge request and callback.
 * Functions 1..7 select peripherals. Their lines refuse GPIO I/O and
 * edges until configured as GPIO again or released. Peripheral functions
 * refuse output-low and output-high. Route selectors, including GRF
 * IOFUNC_SEL m0/m1 bits, must be set by the consumer.
 * Releasing a peripheral line returns it to function 0 as a GPIO input
 * with the bias saved before its first peripheral configuration.
 * A request that fails part way puts every line back as it was.
 * A line the kernel reserves while a consumer holds it stays that
 * consumer's to configure until it is released, and stays reserved,
 * under the kernel's name, after its release. Consumer names are
 * shorter than kPieGPIONameSize.
 * Pins already muxed to peripherals at start stay unavailable to callers.
 * Line info labels them "boot-peripheral".
 * Phandles of group containers also name this pin controller for the
 * existing <PieGPIOKernel.h> helpers.
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <pie/rockchip.h>

#include "PieGPIOController.h"
#include "PieGPIOKernel.h"
#include "PieGPIORockchipRegs.h"

class PieGPIORockchipBank;

struct PieRKPinSetting {
	unsigned bank, pin, function;
	uint8_t bias;
	uint8_t savedPull;
	int drive, output;
	bool input, first;
	PieGPIOController::Line was;
	uint32_t wasMux, wasPull, wasDrive;
	bool wasOutput, wasHigh, wasRestore;
	uint8_t wasSavedPull;
};

class PieGPIORockchip : public IOService
{
	OSDeclareDefaultStructors(PieGPIORockchip);

	IOWorkLoop *fWorkLoop;
	IOCommandGate *fGate;
	OSArray *fBanks, *fNubs, *fAliases;
	PieGPIORockchipBank *fByNumber[5];
	bool fReady;

	bool makeBank(IORegistryEntry *node, unsigned number);
	bool makeAliases(IOService *provider);
	IOReturn setPinctrl(IORegistryEntry *config, const char *consumer);
	void cleanup(void);

public:
	void unpublishBank(unsigned number, PieGPIORockchipBank *bank);
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOWorkLoop *getWorkLoop(void) const APPLE_KEXT_OVERRIDE { return fWorkLoop; }
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1,
	    void *p2, void *p3, void *p4) APPLE_KEXT_OVERRIDE;
};

class PieGPIORockchipNub : public IOService
{
	OSDeclareDefaultStructors(PieGPIORockchipNub);

public:
	virtual IOReturn getResources(void) APPLE_KEXT_OVERRIDE
	{ return getDeviceMemory() != NULL ? kIOReturnSuccess : kIOReturnNoResources; }
};

class PieGPIORockchipPinctrl : public IOService
{
	OSDeclareDefaultStructors(PieGPIORockchipPinctrl);

public:
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1,
	    void *p2, void *p3, void *p4) APPLE_KEXT_OVERRIDE
	{
		if (name->isEqualTo(kPieGPIOSetPinctrl) || name->isEqualTo(kPieGPIORelease)) {
			IORegistryEntry *entry = copyParentEntry(gIOServicePlane);
			IOService *parent = OSDynamicCast(IOService, entry);
			IOReturn ret = parent != NULL ?
			    parent->callPlatformFunction(name, wait, p1, p2, p3, p4) : kIOReturnNotReady;
			OSSafeReleaseNULL(entry);
			return ret;
		}
		return IOService::callPlatformFunction(name, wait, p1, p2, p3, p4);
	}
};

class PieGPIORockchipBank : public PieGPIOController
{
	OSDeclareDefaultStructors(PieGPIORockchipBank);

	IORegistryEntry *fNode;
	PieGPIORockchip *fParent;
	IOMemoryMap *fMap;
	volatile uint32_t *fRegs;
	IOFilterInterruptEventSource *fInterrupt;
	unsigned fBank;
	uint32_t fArmed;
	uint32_t fRestore;
	uint8_t fSavedPull[32];
	bool fStarted, fLive, fStopped;
	char fLabel[16];
	_Atomic uint64_t fStamp;

	unsigned padUnit(void) const { return fBank == 0 ? PIE_RK_PMUGRF : PIE_RK_GRF; }
	unsigned clockUnit(void) const { return fBank == 0 ? PIE_RK_PMUCRU : PIE_RK_CRU; }
	uint32_t clockOffset(void) const { return fBank == 0 ? 0x184 : 0x37c; }
	uint32_t clockMask(void) const { return 3U << (fBank == 0 ? 9 : 2 * fBank); }
	uint32_t readReg(unsigned off) const { return fRegs != NULL ? fRegs[off / 4] : 0; }
	void writeBits(unsigned low, uint32_t mask, uint32_t value);
	void writeBit(unsigned low, unsigned pin, bool value)
	{ writeBits(low, 1U << pin, value ? 1U << pin : 0); }
	IOReturn padWrite(PieRKPadField field, uint32_t value)
	{
		return fRegs != NULL ? pie_rk_update(padUnit(), field.offset, field.mask, value << field.shift) :
		    kIOReturnNotReady;
	}
	void quiet(void);
	void releaseHardware(void);
	static bool filter(OSObject *owner, IOFilterInterruptEventSource *source);
	static void action(OSObject *owner, IOInterruptEventSource *source, int count);

protected:
	virtual bool hwStart(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void hwClaim(unsigned pin) APPLE_KEXT_OVERRIDE
	{ if (!fLines[pin].immutable) { hwSetFunction(pin, 0); } }
	virtual bool hwCanUseGPIO(unsigned pin) APPLE_KEXT_OVERRIDE
	{ return !fLines[pin].peripheral || (fRestore & (1U << pin)) == 0; }
	virtual IOReturn releaseConsumer(const char *consumer) APPLE_KEXT_OVERRIDE;
	virtual void hwSetOutput(unsigned pin, bool output) APPLE_KEXT_OVERRIDE
	{ if (!fLines[pin].immutable) { writeBit(RK_GPIO_DDR, pin, output); } }
	virtual bool hwIsOutput(unsigned pin) APPLE_KEXT_OVERRIDE
	{ return (readReg(PieRKHalfOffset(RK_GPIO_DDR, pin)) & PieRKHalfBit(pin)) != 0; }
	virtual bool hwRead(unsigned pin) APPLE_KEXT_OVERRIDE
	{ return (readReg(RK_GPIO_EXT_PORT) & (1U << pin)) != 0; }
	virtual void hwWrite(unsigned pin, bool high) APPLE_KEXT_OVERRIDE
	{ if (!fLines[pin].immutable) { writeBit(RK_GPIO_DR, pin, high); } }
	virtual bool hwCanWriteMasked(void) APPLE_KEXT_OVERRIDE { return fRegs != NULL; }
	virtual void hwWriteMasked(uint64_t mask, uint64_t levels) APPLE_KEXT_OVERRIDE
	{ writeBits(RK_GPIO_DR, (uint32_t)mask, (uint32_t)levels); }
	virtual bool hwSetBias(unsigned pin, uint8_t bias) APPLE_KEXT_OVERRIDE;
	virtual uint8_t hwGetBias(unsigned pin) APPLE_KEXT_OVERRIDE;
	virtual bool hwSupportsBias(void) APPLE_KEXT_OVERRIDE { return true; }
	virtual bool hwSupportsDrive(uint32_t mA) APPLE_KEXT_OVERRIDE { return false; }
	virtual bool hwSetDrive(unsigned pin, uint32_t mA) APPLE_KEXT_OVERRIDE { return false; }
	virtual void hwSetFunction(unsigned pin, unsigned function) APPLE_KEXT_OVERRIDE
	{ if (!fLines[pin].immutable) { (void)padWrite(PieRKIOMUX(fBank, pin), function); } }
	virtual void hwSetEdges(unsigned pin, bool rising, bool falling) APPLE_KEXT_OVERRIDE;
	virtual bool hwCanDetectEdges(void) APPLE_KEXT_OVERRIDE { return fLive && fRegs != NULL; }
	virtual uint64_t hwTakeEdges(void) APPLE_KEXT_OVERRIDE;
	virtual bool hwEdgeType(unsigned pin, bool *rising) APPLE_KEXT_OVERRIDE { return false; }
	virtual IORegistryEntry *dtNode(void) APPLE_KEXT_OVERRIDE { return fNode; }
	virtual unsigned chipNumber(void) APPLE_KEXT_OVERRIDE { return fBank; }
	virtual const char *chipLabel(void) APPLE_KEXT_OVERRIDE { return fLabel; }

public:
	bool initBank(PieGPIORockchip *parent, IORegistryEntry *node, unsigned number);
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	bool started(void) const { return fStarted; }
	void quiesce(void);
	bool available(unsigned pin, const char *consumer) const;
	IOReturn prepare(PieRKPinSetting *setting, const char *consumer);
	IOReturn releaseLine(unsigned pin);
	IOReturn save(PieRKPinSetting *setting);
	void reserve(const PieRKPinSetting *setting, const char *consumer);
	IOReturn configure(const PieRKPinSetting *setting, const char *consumer);
	void rollback(const PieRKPinSetting *setting, bool touched, bool configured);
};

OSDefineMetaClassAndStructors(PieGPIORockchip, IOService);
OSDefineMetaClassAndStructors(PieGPIORockchipNub, IOService);
OSDefineMetaClassAndStructors(PieGPIORockchipPinctrl, IOService);
OSDefineMetaClassAndStructors(PieGPIORockchipBank, PieGPIOController);

static bool
compatible(IORegistryEntry *node, const char *name)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty("compatible"));
	const char *s = data != NULL ? (const char *)data->getBytesNoCopy() : NULL;
	for (unsigned off = 0; data != NULL && off < data->getLength();) {
		size_t len = strnlen(s + off, data->getLength() - off);
		if (len == data->getLength() - off) { return false; }
		if (strlen(name) == len && memcmp(s + off, name, len) == 0) { return true; }
		off += (unsigned)len + 1;
	}
	return false;
}

static bool
below(IORegistryEntry *node, IORegistryEntry *parent)
{
	for (; node != NULL; node = node->getParentEntry(gIODTPlane)) {
		if (node == parent) { return true; }
	}
	return false;
}

bool
PieGPIORockchip::makeBank(IORegistryEntry *node, unsigned number)
{
	if (IODTResolveAddressing(node, "reg", NULL) == NULL || !IODTMapInterrupts(node)) {
		return false;
	}
	OSDictionary *properties = node->dictionaryWithProperties();
	PieGPIORockchipNub *nub = OSTypeAlloc(PieGPIORockchipNub);
	bool ok = properties != NULL && nub != NULL && nub->init(properties) && nub->attach(this);
	OSSafeReleaseNULL(properties);
	if (!ok) {
		OSSafeReleaseNULL(nub);
		return false;
	}
	nub->setName(node->getName());
	if (!fNubs->setObject(nub)) {
		nub->detach(this);
		nub->release();
		return false;
	}
	PieGPIORockchipBank *bank = OSTypeAlloc(PieGPIORockchipBank);
	ok = bank != NULL && bank->initBank(this, node, number) && bank->attach(nub);
	if (ok && !fBanks->setObject(bank)) {
		bank->detach(nub);
		ok = false;
	}
	if (ok) {
		fByNumber[number] = bank;
		ok = bank->start(nub);
	}
	OSSafeReleaseNULL(bank);
	nub->release();
	return ok;
}

bool
PieGPIORockchip::makeAliases(IOService *provider)
{
	IORegistryIterator *iter = IORegistryIterator::iterateOver(provider, gIODTPlane,
	    kIORegistryIterateRecursively);
	if (iter == NULL) { return false; }
	IORegistryEntry *entry;
	bool ok = true;
	while (ok && (entry = iter->getNextObject()) != NULL) {
		if (entry->getProperty("rockchip,pins") == NULL) { continue; }
		IORegistryEntry *container = entry->getParentEntry(gIODTPlane);
		if (container == provider) { continue; }
		uint32_t handle;
		if (!PieGPIOReadPHandle(container, &handle)) { ok = false; break; }
		bool exists = false;
		for (unsigned i = 0; i < fAliases->getCount(); i++) {
			IOService *alias = (IOService *)fAliases->getObject(i);
			OSNumber *value = OSDynamicCast(OSNumber, alias->getProperty(kPieGPIOPHandleKey));
			if (value != NULL && value->unsigned32BitValue() == handle) { exists = true; break; }
		}
		if (exists) { continue; }
		PieGPIORockchipPinctrl *alias = OSTypeAlloc(PieGPIORockchipPinctrl);
		ok = alias != NULL && alias->init() && alias->setProperty(kPieGPIOPHandleKey, handle, 32) &&
		    alias->attach(this);
		if (ok && !fAliases->setObject(alias)) {
			alias->detach(this);
			ok = false;
		}
		OSSafeReleaseNULL(alias);
	}
	iter->release();
	return ok;
}

bool
PieGPIORockchip::start(IOService *provider)
{
	if (!IOService::start(provider)) { return false; }
	fWorkLoop = IOWorkLoop::workLoop();
	fGate = IOCommandGate::commandGate(this);
	fBanks = OSArray::withCapacity(5);
	fNubs = OSArray::withCapacity(5);
	fAliases = OSArray::withCapacity(16);
	uint32_t parentHandle = 0;
	bool ok = fWorkLoop != NULL && fGate != NULL && fBanks != NULL && fNubs != NULL &&
	    fAliases != NULL && fWorkLoop->addEventSource(fGate) == kIOReturnSuccess &&
	    PieGPIOReadPHandle(provider, &parentHandle);
	OSIterator *iter = ok ? provider->getChildIterator(gIODTPlane) : NULL;
	if (iter == NULL) { ok = false; }
	IORegistryEntry *node;
	while (ok && (node = OSDynamicCast(IORegistryEntry, iter->getNextObject())) != NULL) {
		if (!compatible(node, "rockchip,gpio-bank")) { continue; }
		OSData *range = OSDynamicCast(OSData, node->getProperty("gpio-ranges"));
		if (range == NULL || range->getLength() != 16) { ok = false; break; }
		const void *r = range->getBytesNoCopy();
		uint32_t first = OSReadBigInt32(r, 8), number = first / 32;
		if (OSReadBigInt32(r, 0) != parentHandle || OSReadBigInt32(r, 4) != 0 ||
		    first % 32 != 0 || OSReadBigInt32(r, 12) != 32 || number >= 5 ||
		    fByNumber[number] != NULL) { ok = false; break; }
		ok = makeBank(node, number);
	}
	OSSafeReleaseNULL(iter);
	if (!ok || fBanks->getCount() == 0 || !makeAliases(provider) ||
	    !setProperty(kPieGPIOPHandleKey, parentHandle, 32)) {
		cleanup();
		return false;
	}
	fGate->runActionBlock(^IOReturn { fReady = true; return kIOReturnSuccess; });
	for (unsigned i = 0; i < fAliases->getCount(); i++) {
		((IOService *)fAliases->getObject(i))->registerService();
	}
	registerService();
	return true;
}

void
PieGPIORockchip::unpublishBank(unsigned number, PieGPIORockchipBank *bank)
{
	if (fGate != NULL) {
		(void)fGate->runActionBlock(^IOReturn {
			if (number < 5 && fByNumber[number] == bank) { fByNumber[number] = NULL; }
			return kIOReturnSuccess;
		});
	}
}

void
PieGPIORockchip::cleanup(void)
{
	if (fGate != NULL && fGate->getWorkLoop() != NULL) {
		fGate->runActionBlock(^IOReturn { fReady = false; return kIOReturnSuccess; });
	}
	for (unsigned i = 0; fBanks != NULL && i < fBanks->getCount(); i++) {
		((PieGPIORockchipBank *)fBanks->getObject(i))->quiesce();
	}
	for (unsigned i = fAliases != NULL ? fAliases->getCount() : 0; i != 0; i--) {
		IOService *alias = (IOService *)fAliases->getObject(i - 1);
		alias->terminate(kIOServiceRequired | kIOServiceSynchronous);
	}
	OSSafeReleaseNULL(fAliases);
	for (unsigned i = fBanks != NULL ? fBanks->getCount() : 0; i != 0; i--) {
		PieGPIORockchipBank *bank = (PieGPIORockchipBank *)fBanks->getObject(i - 1);
		if (bank->started()) {
			bank->terminate(kIOServiceRequired | kIOServiceSynchronous);
		} else if (bank->getProvider() != NULL) {
			bank->detach(bank->getProvider());
		}
	}
	OSSafeReleaseNULL(fBanks);
	bzero(fByNumber, sizeof(fByNumber));
	for (unsigned i = fNubs != NULL ? fNubs->getCount() : 0; i != 0; i--) {
		IOService *nub = (IOService *)fNubs->getObject(i - 1);
		if (nub->getProvider() == this) { nub->detach(this); }
	}
	OSSafeReleaseNULL(fNubs);
	if (fGate != NULL && fGate->getWorkLoop() != NULL) { fWorkLoop->removeEventSource(fGate); }
}

void
PieGPIORockchip::stop(IOService *provider)
{
	cleanup();
	IOService::stop(provider);
}

void
PieGPIORockchip::free(void)
{
	cleanup();
	OSSafeReleaseNULL(fGate);
	OSSafeReleaseNULL(fWorkLoop);
	IOService::free();
}

IOReturn
PieGPIORockchip::callPlatformFunction(const OSSymbol *name, bool wait, void *p1,
    void *p2, void *p3, void *p4)
{
	if (name->isEqualTo(kPieGPIOSetPinctrl)) {
		return setPinctrl((IORegistryEntry *)p1, p2 != NULL ? (const char *)p2 : "kernel");
	}
	if (name->isEqualTo(kPieGPIORelease)) {
		if (p1 == NULL) { return kIOReturnBadArgument; }
		return fGate != NULL ? fGate->runActionBlock(^IOReturn {
			if (!fReady) { return kIOReturnNotReady; }
			IOReturn ret = kIOReturnSuccess;
			for (unsigned i = 0; i < fBanks->getCount(); i++) {
				IOService *bank = (IOService *)fBanks->getObject(i);
				IOReturn result = bank->callPlatformFunction(name, false, p1, NULL, NULL, NULL);
				if (ret == kIOReturnSuccess) { ret = result; }
			}
			return ret;
		}) : kIOReturnNotReady;
	}
	return IOService::callPlatformFunction(name, wait, p1, p2, p3, p4);
}

static IOReturn
pinSettings(IORegistryEntry *pcfg, PieRKPinSetting *s)
{
	bool up = pcfg->getProperty("bias-pull-up") != NULL;
	bool down = pcfg->getProperty("bias-pull-down") != NULL;
	bool disable = pcfg->getProperty("bias-disable") != NULL;
	bool high = pcfg->getProperty("output-high") != NULL;
	bool low = pcfg->getProperty("output-low") != NULL;
	s->input = pcfg->getProperty("input-enable") != NULL;
	if ((unsigned)up + (unsigned)down + (unsigned)disable > 1 || (high && low) ||
	    ((high || low) && (s->function != 0 || s->input))) { return kIOReturnBadArgument; }
	s->bias = up ? 4 : down ? 5 : disable ? 3 : 0;
	s->output = high ? 1 : low ? 0 : -1;
	s->drive = -1;
	OSObject *drive = pcfg->getProperty("drive-strength");
	if (drive != NULL) {
		OSData *d = OSDynamicCast(OSData, drive);
		if (d == NULL || d->getLength() != 4) { return kIOReturnBadArgument; }
		uint32_t level = OSReadBigInt32(d->getBytesNoCopy(), 0);
		if (level > 5) { return kIOReturnUnsupported; }
		s->drive = (int)level;
	}
	return kIOReturnSuccess;
}

IOReturn
PieGPIORockchip::setPinctrl(IORegistryEntry *config, const char *consumer)
{
	if (config == NULL || !below(config, getProvider()) ||
	    strnlen(consumer, kPieGPIONameSize) >= kPieGPIONameSize) { return kIOReturnBadArgument; }
	PieRKPinSetting *pins = IONew(PieRKPinSetting, 160);
	if (pins == NULL) { return kIOReturnNoMemory; }
	OSArray *groups = OSArray::withCapacity(4);
	IOReturn ret = groups != NULL ? kIOReturnSuccess : kIOReturnNoMemory;
	if (groups != NULL && config->getProperty("rockchip,pins") != NULL) {
		if (!groups->setObject(config)) { ret = kIOReturnNoMemory; }
	} else if (groups != NULL) {
		OSIterator *iter = config->getChildIterator(gIODTPlane);
		IORegistryEntry *node;
		if (iter == NULL) { ret = kIOReturnNoMemory; }
		while (iter != NULL && (node = OSDynamicCast(IORegistryEntry, iter->getNextObject())) != NULL) {
			if (node->getProperty("rockchip,pins") != NULL && !groups->setObject(node)) {
				ret = kIOReturnNoMemory; break;
			}
		}
		OSSafeReleaseNULL(iter);
	}
	unsigned count = 0;
	for (unsigned i = 0; ret == kIOReturnSuccess && i < groups->getCount(); i++) {
		IORegistryEntry *node = (IORegistryEntry *)groups->getObject(i);
		OSData *data = OSDynamicCast(OSData, node->getProperty("rockchip,pins"));
		if (data == NULL || data->getLength() == 0 || data->getLength() % 16 != 0 ||
		    data->getLength() / 16 > 160 - count) { ret = kIOReturnBadArgument; break; }
		const void *q = data->getBytesNoCopy();
		for (unsigned off = 0; off < data->getLength() && ret == kIOReturnSuccess; off += 16) {
			PieRKPinSetting *s = &pins[count];
			s->bank = OSReadBigInt32(q, off);
			s->pin = OSReadBigInt32(q, off + 4);
			s->function = OSReadBigInt32(q, off + 8);
			if (s->bank >= 5 || s->pin >= 32) { ret = kIOReturnBadArgument; break; }
			PieRKPadField mux = PieRKIOMUX(s->bank, s->pin);
			if (s->function > (mux.mask >> mux.shift)) { ret = kIOReturnUnsupported; break; }
			for (unsigned j = 0; j < count; j++) {
				if (pins[j].bank == s->bank && pins[j].pin == s->pin) { ret = kIOReturnBadArgument; break; }
			}
			if (ret != kIOReturnSuccess) { break; }
			IORegistryEntry *pcfg = PieGPIOCopyNodeForPHandle(OSReadBigInt32(q, off + 12));
			if (pcfg == NULL || !below(pcfg, getProvider())) {
				ret = kIOReturnNotFound;
			} else {
				ret = pinSettings(pcfg, s);
			}
			OSSafeReleaseNULL(pcfg);
			count++;
		}
	}
	OSSafeReleaseNULL(groups);
	if (ret == kIOReturnSuccess && count == 0) { ret = kIOReturnNotFound; }
	if (ret == kIOReturnSuccess) {
		ret = fGate != NULL ? fGate->runActionBlock(^IOReturn {
			if (!fReady) { return kIOReturnNotReady; }
			for (unsigned i = 0; i < count; i++) {
				PieGPIORockchipBank *bank = fByNumber[pins[i].bank];
				if (bank == NULL) { return kIOReturnNotReady; }
				IOReturn result = bank->prepare(&pins[i], consumer);
				if (result != kIOReturnSuccess) { return result; }
			}
			for (unsigned i = 0; i < count; i++) {
				if (!fByNumber[pins[i].bank]->available(pins[i].pin, consumer)) { return kIOReturnBusy; }
			}
			for (unsigned i = 0; i < count; i++) {
				IOReturn result = fByNumber[pins[i].bank]->save(&pins[i]);
				if (result != kIOReturnSuccess) { return result; }
			}
			for (unsigned i = 0; i < count; i++) { fByNumber[pins[i].bank]->reserve(&pins[i], consumer); }
			for (unsigned i = 0; i < count; i++) {
				IOReturn result = fByNumber[pins[i].bank]->configure(&pins[i], consumer);
				if (result != kIOReturnSuccess) {
					for (unsigned j = count; j-- > 0;) {
						fByNumber[pins[j].bank]->rollback(&pins[j], j <= i, j < i);
					}
					return result;
				}
			}
			return kIOReturnSuccess;
		}) : kIOReturnNotReady;
	}
	IODelete(pins, PieRKPinSetting, 160);
	return ret;
}

bool
PieGPIORockchipBank::initBank(PieGPIORockchip *parent, IORegistryEntry *node, unsigned number)
{
	if (!init()) { return false; }
	fParent = parent;
	fNode = node;
	fNode->retain();
	fBank = number;
	fLineCount = 32;
	snprintf(fLabel, sizeof(fLabel), "gpio%u", number);
	fWorkLoop = parent->getWorkLoop();
	fWorkLoop->retain();
	OSObject *group = parent->getProperty("GPIOGroupID");
	return group == NULL || setProperty("GPIOGroupID", group);
}

void
PieGPIORockchipBank::writeBits(unsigned low, uint32_t mask, uint32_t value)
{
	if (fRegs == NULL) { return; }
	if ((mask & 0xffffU) != 0) {
		fRegs[low / 4] = PieRKWriteEnable(mask, value);
	}
	if ((mask >> 16) != 0) {
		fRegs[low / 4 + 1] = PieRKWriteEnable(mask >> 16, value >> 16);
	}
	OSSynchronizeIO();
}

void
PieGPIORockchipBank::quiet(void)
{
	if (fRegs == NULL) { return; }
	fArmed = 0;
	writeBits(RK_GPIO_INT_MASK, ~0U, ~0U);
	writeBits(RK_GPIO_INT_EN, ~0U, 0);
	writeBits(RK_GPIO_DEBOUNCE, ~0U, 0);
	writeBits(RK_GPIO_DBCLK_DIV_EN, ~0U, 0);
	writeBits(RK_GPIO_EOI, ~0U, ~0U);
	(void)readReg(RK_GPIO_INT_STATUS);
}

bool
PieGPIORockchipBank::hwStart(IOService *provider)
{
	uint32_t value;
	if (pie_rk_read(padUnit(), 0, &value) != kIOReturnSuccess ||
	    pie_rk_update(clockUnit(), clockOffset(), clockMask(), 0) != kIOReturnSuccess) { return false; }
	if (provider->getResources() != kIOReturnSuccess) { return false; }
	fMap = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (fMap == NULL || fMap->getLength() < 0x7c) { return false; }
	fRegs = (volatile uint32_t *)fMap->getVirtualAddress();
	quiet();
	for (unsigned pin = 0; pin < fLineCount; pin++) {
		PieRKPadField field = PieRKIOMUX(fBank, pin);
		if (pin % 4 == 0 && pie_rk_read(padUnit(), field.offset, &value) != kIOReturnSuccess) { return false; }
		if (PieRKIOMUXFunction(fBank, pin, value) != 0) {
			Line &l = fLines[pin];
			l.immutable = l.reserved = l.peripheral = true;
			strlcpy(l.consumer, "boot-peripheral", sizeof(l.consumer));
		}
	}
	int type;
	if (provider->getInterruptType(0, &type) != kIOReturnSuccess ||
	    (type & kIOInterruptTypeLevel) == 0) { return false; }
	fInterrupt = IOFilterInterruptEventSource::filterInterruptEventSource(this, action, filter, provider, 0);
	if (fInterrupt == NULL || fWorkLoop->addEventSource(fInterrupt) != kIOReturnSuccess) { return false; }
	fLive = true;
	return true;
}

bool
PieGPIORockchipBank::start(IOService *provider)
{
	if (!PieGPIOController::start(provider)) {
		stop(provider);
		return false;
	}
	fStarted = true;
	fInterrupt->enable();
	return true;
}

void
PieGPIORockchipBank::quiesce(void)
{
	if (fStopped) { return; }
	if (fInterrupt != NULL) { fInterrupt->disable(); }
	if (gated(^IOReturn { fLive = false; quiet(); return kIOReturnSuccess; }) != kIOReturnSuccess) {
		fLive = false;
		quiet();
	}
}

void
PieGPIORockchipBank::releaseHardware(void)
{
	if (fInterrupt != NULL && fInterrupt->getWorkLoop() != NULL) { fWorkLoop->removeEventSource(fInterrupt); }
	OSSafeReleaseNULL(fInterrupt);
	fRegs = NULL;
	OSSafeReleaseNULL(fMap);
}

void
PieGPIORockchipBank::stop(IOService *provider)
{
	if (fStopped) { return; }
	fParent->unpublishBank(fBank, this);
	quiesce();
	IOReturn ret = gated(^IOReturn {
		refreshReservations();
		for (unsigned pin = 0; pin < fLineCount; pin++) {
			if (fLines[pin].immutable) { continue; }
			if (fLines[pin].owner != NULL) { releaseLines(fLines[pin].owner); }
			IOReturn result = releaseLine(pin);
			if (result != kIOReturnSuccess) {
				IOLog("%s: pin %u release failed: 0x%x\n", getName(), pin, result);
			}
		}
		if (fChipClients != NULL) { fChipClients->flushCollection(); }
		fStopped = true;
		fGate->disable();
		PieGPIOController::stop(provider);
		return kIOReturnSuccess;
	});
	if (ret != kIOReturnSuccess) {
		fStopped = true;
		PieGPIOController::stop(provider);
	}
	releaseHardware();
	fStarted = false;
	OSSafeReleaseNULL(fNode);
}

void
PieGPIORockchipBank::free(void)
{
	releaseHardware();
	OSSafeReleaseNULL(fNode);
	PieGPIOController::free();
}

bool
PieGPIORockchipBank::hwSetBias(unsigned pin, uint8_t bias)
{
	if (fLines[pin].immutable) { return false; }
	int value = PieRKPullValue(fBank, pin, bias);
	if (value < 0) { return false; }
	return padWrite(PieRKPull(fBank, pin), (uint32_t)value) == kIOReturnSuccess;
}

uint8_t
PieGPIORockchipBank::hwGetBias(unsigned pin)
{
	if (fRegs == NULL || !PieRKHasPull(fBank, pin)) { return RK_GPIO_BIAS_UNKNOWN; }
	PieRKPadField f = PieRKPull(fBank, pin);
	uint32_t value;
	if (pie_rk_read(padUnit(), f.offset, &value) != kIOReturnSuccess) { return 2; }
	value = (value & f.mask) >> f.shift;
	return PieRKPullBias(fBank, pin, value);
}

void
PieGPIORockchipBank::hwSetEdges(unsigned pin, bool rising, bool falling)
{
	if (fRegs == NULL || fLines[pin].immutable) { return; }
	uint32_t bit = 1U << pin;
	writeBit(RK_GPIO_INT_MASK, pin, true);
	writeBit(RK_GPIO_INT_EN, pin, false);
	fArmed &= ~bit;
	writeBit(RK_GPIO_INT_TYPE, pin, true);
	writeBit(RK_GPIO_INT_POLARITY, pin, rising);
	writeBit(RK_GPIO_INT_BOTHEDGE, pin, rising && falling);
	writeBit(RK_GPIO_EOI, pin, true);
	if (fLive && (rising || falling)) {
		fArmed |= bit;
		writeBit(RK_GPIO_INT_EN, pin, true);
		writeBit(RK_GPIO_INT_MASK, pin, false);
	}
}

uint64_t
PieGPIORockchipBank::hwTakeEdges(void)
{
	if (!fLive || fRegs == NULL) { return 0; }
	uint32_t pending = readReg(RK_GPIO_INT_STATUS) & fArmed;
	writeBits(RK_GPIO_EOI, pending, pending);
	return pending;
}

bool
PieGPIORockchipBank::filter(OSObject *owner, IOFilterInterruptEventSource *)
{
	PieGPIORockchipBank *self = (PieGPIORockchipBank *)owner;
	uint64_t none = 0;
	__c11_atomic_compare_exchange_strong(&self->fStamp, &none, mach_continuous_time(),
	    __ATOMIC_RELAXED, __ATOMIC_RELAXED);
	return true;
}

void
PieGPIORockchipBank::action(OSObject *owner, IOInterruptEventSource *, int)
{
	PieGPIORockchipBank *self = (PieGPIORockchipBank *)owner;
	uint64_t at = __c11_atomic_exchange(&self->fStamp, 0, __ATOMIC_RELAXED);
	uint64_t now = mach_continuous_time();
	if (at == 0 || at > now) { at = now; }
	uint64_t atNs, nowNs;
	absolutetime_to_nanoseconds(at, &atNs);
	absolutetime_to_nanoseconds(now, &nowNs);
	clock_sec_t seconds;
	clock_nsec_t ns;
	clock_get_calendar_nanotime(&seconds, &ns);
	self->handleInterrupt(atNs, (uint64_t)seconds * NSEC_PER_SEC + ns - (nowNs - atNs));
}

bool
PieGPIORockchipBank::available(unsigned pin, const char *consumer) const
{
	const Line &l = fLines[pin];
	return !l.immutable && l.owner == NULL &&
	       (!l.reserved || (strncmp(l.consumer, consumer, sizeof(l.consumer)) == 0 &&
	       (!l.fixedReservation || l.keptHolder)));
}

IOReturn
PieGPIORockchipBank::prepare(PieRKPinSetting *s, const char *consumer)
{
	if (!fLive || fRegs == NULL) { return kIOReturnNotReady; }
	refreshReservations();
	if (!available(s->pin, consumer)) { return kIOReturnBusy; }
	if (s->bias != 0 && PieRKPullValue(fBank, s->pin, s->bias) < 0) { return kIOReturnUnsupported; }
	s->first = !fLines[s->pin].reserved;
	s->savedPull = 0;
	uint32_t probe;
	IOReturn reach = pie_rk_read(padUnit(), PieRKIOMUX(fBank, s->pin).offset, &probe);
	if (reach == kIOReturnSuccess && s->drive >= 0) {
		reach = pie_rk_read(padUnit(), PieRKDrive(fBank, s->pin).offset, &probe);
	}
	if (reach == kIOReturnSuccess && s->bias != 0 && PieRKHasPull(fBank, s->pin)) {
		reach = pie_rk_read(padUnit(), PieRKPull(fBank, s->pin).offset, &probe);
	}
	if (reach != kIOReturnSuccess) { return reach; }
	if (s->function != 0 && (fRestore & (1U << s->pin)) == 0 && PieRKHasPull(fBank, s->pin)) {
		PieRKPadField pull = PieRKPull(fBank, s->pin);
		uint32_t value;
		IOReturn ret = pie_rk_read(padUnit(), pull.offset, &value);
		if (ret != kIOReturnSuccess) { return ret; }
		s->savedPull = (uint8_t)((value & pull.mask) >> pull.shift);
	}
	return kIOReturnSuccess;
}

static IOReturn
padRead(unsigned unit, PieRKPadField field, uint32_t *value)
{
	IOReturn ret = pie_rk_read(unit, field.offset, value);
	if (ret == kIOReturnSuccess) { *value = (*value & field.mask) >> field.shift; }
	return ret;
}

IOReturn
PieGPIORockchipBank::save(PieRKPinSetting *s)
{
	if (fRegs == NULL) { return kIOReturnNotReady; }
	uint32_t bit = 1U << s->pin;
	s->was = fLines[s->pin];
	s->wasRestore = (fRestore & bit) != 0;
	s->wasSavedPull = fSavedPull[s->pin];
	s->wasOutput = hwIsOutput(s->pin);
	s->wasHigh = (readReg(PieRKHalfOffset(RK_GPIO_DR, s->pin)) & PieRKHalfBit(s->pin)) != 0;
	s->wasPull = s->wasDrive = 0;
	IOReturn ret = padRead(padUnit(), PieRKIOMUX(fBank, s->pin), &s->wasMux);
	if (ret == kIOReturnSuccess && s->drive >= 0) {
		ret = padRead(padUnit(), PieRKDrive(fBank, s->pin), &s->wasDrive);
	}
	if (ret == kIOReturnSuccess && s->bias != 0 && PieRKHasPull(fBank, s->pin)) {
		ret = padRead(padUnit(), PieRKPull(fBank, s->pin), &s->wasPull);
	}
	return ret;
}

void
PieGPIORockchipBank::rollback(const PieRKPinSetting *s, bool touched, bool configured)
{
	Line &l = fLines[s->pin];
	uint32_t bit = 1U << s->pin;
	bool disarmed = s->first || s->function != 0;
	if (touched) {
		if (disarmed) { hwSetEdges(s->pin, false, false); }
		hwWrite(s->pin, s->wasHigh);
		hwSetOutput(s->pin, s->wasOutput);
		IOReturn ret = kIOReturnSuccess, r;
		if (s->bias != 0 && PieRKHasPull(fBank, s->pin) &&
		    (r = padWrite(PieRKPull(fBank, s->pin), s->wasPull)) != kIOReturnSuccess) { ret = r; }
		if (s->drive >= 0 && (r = padWrite(PieRKDrive(fBank, s->pin), s->wasDrive)) != kIOReturnSuccess) { ret = r; }
		if ((r = padWrite(PieRKIOMUX(fBank, s->pin), s->wasMux)) != kIOReturnSuccess) { ret = r; }
		if (ret != kIOReturnSuccess) { IOLog("%s: pin %u rollback failed: 0x%x\n", getName(), s->pin, ret); }
	}
	l = s->was;
	fRestore = s->wasRestore ? fRestore | bit : fRestore & ~bit;
	fSavedPull[s->pin] = s->wasSavedPull;
	if (l.kernelFn != NULL && disarmed) {
		hwSetEdges(s->pin, l.kernelActiveLow ? l.kernelFalling : l.kernelRising,
		    l.kernelActiveLow ? l.kernelRising : l.kernelFalling);
	}
	if (configured) { postInfo(s->pin, s->first ? kPieGPIOLineReleased : kPieGPIOLineConfigChanged); }
}

void
PieGPIORockchipBank::reserve(const PieRKPinSetting *s, const char *consumer)
{
	dropWriters(1ULL << s->pin);
	Line &l = fLines[s->pin];
	if (s->first || s->function != 0) {
		hwSetEdges(s->pin, false, false);
		l.kernelFn = NULL;
		l.kernelRefcon = NULL;
		l.debounceDeadline = 0;
	}
	uint32_t bit = 1U << s->pin;
	if (s->function != 0 && (fRestore & bit) == 0) {
		fSavedPull[s->pin] = s->savedPull;
		fRestore |= bit;
	}
	if (s->first) {
		l.reserved = true;
		strlcpy(l.consumer, consumer, sizeof(l.consumer));
	}
}

IOReturn
PieGPIORockchipBank::configure(const PieRKPinSetting *s, const char *consumer)
{
	const Line &l = fLines[s->pin];
	if (!l.reserved || strncmp(l.consumer, consumer, sizeof(l.consumer)) != 0 || l.immutable ||
	    (l.fixedReservation && !l.keptHolder)) { return kIOReturnBusy; }
	dropWriters(1ULL << s->pin);
	IOReturn ret = kIOReturnSuccess;
	if (s->function != 0) { hwSetOutput(s->pin, false); }
	if (s->bias != 0 && !hwSetBias(s->pin, s->bias)) { return kIOReturnIOError; }
	if (s->drive >= 0) {
		ret = padWrite(PieRKDrive(fBank, s->pin), (1U << (s->drive + 1)) - 1);
		if (ret != kIOReturnSuccess) { return ret; }
	}
	if (s->output >= 0) {
		hwWrite(s->pin, s->output != 0);
		hwSetOutput(s->pin, true);
	} else if (s->input && s->function == 0) {
		hwSetOutput(s->pin, false);
	}
	ret = padWrite(PieRKIOMUX(fBank, s->pin), s->function);
	if (ret == kIOReturnSuccess) {
		fLines[s->pin].peripheral = s->function != 0;
		postInfo(s->pin, s->first ? kPieGPIOLineRequested : kPieGPIOLineConfigChanged);
	}
	return ret;
}

IOReturn
PieGPIORockchipBank::releaseLine(unsigned pin)
{
	Line &l = fLines[pin];
	if (l.immutable || !l.reserved || l.owner != NULL) { return kIOReturnSuccess; }
	dropWriters(1ULL << pin);
	uint32_t bit = 1U << pin;
	if (l.kernelFn != NULL || (fRestore & bit) != 0) { hwSetEdges(pin, false, false); }
	l.kernelFn = NULL;
	l.kernelRefcon = NULL;
	l.debounceDeadline = 0;
	bool restored = (fRestore & bit) != 0;
	if (restored) {
		if (fRegs == NULL) { return kIOReturnNotReady; }
		hwSetOutput(pin, false);
		if (PieRKHasPull(fBank, pin)) {
			IOReturn ret = padWrite(PieRKPull(fBank, pin), fSavedPull[pin]);
			if (ret != kIOReturnSuccess) { return ret; }
		}
		IOReturn ret = padWrite(PieRKIOMUX(fBank, pin), 0);
		if (ret != kIOReturnSuccess) { return ret; }
		fRestore &= ~bit;
		l.peripheral = false;
	}
	if (l.fixedReservation) {
		if (l.keptHolder) {
			strlcpy(l.consumer, l.fixedConsumer, sizeof(l.consumer));
			l.keptHolder = false;
			restored = true;
		}
		if (restored) { postInfo(pin, kPieGPIOLineConfigChanged); }
		return kIOReturnSuccess;
	}
	l.reserved = l.peripheral = false;
	l.consumer[0] = '\0';
	postInfo(pin, kPieGPIOLineReleased);
	return kIOReturnSuccess;
}

IOReturn
PieGPIORockchipBank::releaseConsumer(const char *consumer)
{
	return gated(^IOReturn {
		IOReturn ret = kIOReturnSuccess;
		refreshReservations();
		for (unsigned pin = 0; pin < fLineCount; pin++) {
			if (strncmp(fLines[pin].consumer, consumer, sizeof(fLines[pin].consumer)) != 0) { continue; }
			IOReturn result = releaseLine(pin);
			if (ret == kIOReturnSuccess) { ret = result; }
		}
		return ret;
	});
}
