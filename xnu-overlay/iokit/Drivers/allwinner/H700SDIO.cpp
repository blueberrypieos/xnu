/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

#include "AXP717.h"
#include "H700SoC.h"
#include "H700SDIOCore.h"
#include "../rpi/RPiPlatform.h"
#include "../sdmmc/PIESDIO.h"

enum {
	CCU_PLL_PERI0 = 0x020, CCU_MMC1 = 0x834, CCU_MMC_BGR = 0x84c,
	PLL_READY = (1U << 31) | (1U << 28) | (1U << 27),
	MMC1_GATE = 1U << 1, MMC1_RESET = 1U << 17,
	MMC1_CLOCK_MASK = (1U << 31) | (7U << 24) | (3U << 8) | 15,
	HOSC_HZ = 24000000, RTC_LOSC_CTRL = 0x00, RTC_LOSC_AUTO_SWT_STA = 0x04,
	RTC_CALIBRATION = 0x0c, RTC_FANOUT = 0x60, RTC_DCXO = 0x160,
	RTC_LOSC_EXT = 1U, RTC_DCXO_ENABLE = 1U, RTC_CALIBRATION_MASK = 3U,
	RTC_FANOUT_GATE = 1U, RTC_FANOUT_MASK = 7U,
	PIO_POWER_SELECT = 0x340, PIO_POWER_CONTROL = 0x344, PG_POWER_BIT = 1U << 6,
	WIFI_UV = 3300000,
};

class H700SDIO : public PIESDIOHost
{
	OSDeclareDefaultStructors(H700SDIO);

	IOMemoryMap *regsMap, *rtcMap;
	IOBufferMemoryDescriptor *descriptorMemory, *bounceMemory;
	IOMemoryMap *descriptorMap, *bounceMap;
	volatile uint32_t *regs, *rtc;
	IORegistryEntry *pioNode;
	IOService *pmic;
	IOWorkLoop *workLoop;
	IOTimerEventSource *poll;
	IOFilterInterruptEventSource *intSource;
	IOCommandGate *pollGate;
	IONotifier *haltNotice;
	IOSimpleLock *irqLock;
	H700SdioCore core;
	bool stopping, busStarted, controllerOn, irqArmed, clocksSaved, rtcSaved, powerOn, pinsOwned, wide;
	bool pollAdded, gateAdded, intAdded, dataFailureLogged, pollPending;
	bool systemStopping, cleanupHeld, bluetoothEnable, externalLogged, powerUpAttempted;
	unsigned pollActive;
	uint32_t oldModule, oldBus, oldFanout, powerDelay;
	uint32_t recoveryOffMs, recoveryOnMs;

	bool isStopping(void) { return __atomic_load_n(&stopping, __ATOMIC_ACQUIRE) || IOPMRootDomainGetWillShutdown(); }
	static uint32_t readRegister(void *cookie, uint32_t offset);
	static void writeRegister(void *cookie, uint32_t offset, uint32_t value);
	static uint64_t microseconds(void *cookie);
	static void delay(void *cookie, uint32_t usec);
	static bool cancelled(void *cookie) { return ((H700SDIO *)cookie)->isStopping(); }
	static void dmaBarrier(void *cookie) { (void)cookie; __builtin_arm_dsb(0xf); }
	static bool allocateDMA(IOService *provider, uint32_t size, IOBufferMemoryDescriptor **memory,
	    IOMemoryMap **mapping, uint32_t *address);
	bool prepareDMA(IOService *provider);
	void freeDMA(void);
	static bool cell(IORegistryEntry *node, const char *name, unsigned index, uint32_t *value);
	static IORegistryEntry *reference(IORegistryEntry *node, const char *name);
	static bool compatible(IORegistryEntry *node, const char *name);
	static bool text(IORegistryEntry *node, const char *name, const char *value);
	static bool rejectProperty(IORegistryEntry *node, const char *name, const char *check);
	static bool checkReference(IORegistryEntry *node, const char *name,
	    IORegistryEntry *target, const char *check);
	static bool checkCell(IORegistryEntry *node, const char *name, unsigned index,
	    uint32_t expected, const char *check);
	static bool checkCompatible(IORegistryEntry *node, const char *name, const char *check);
	static bool checkText(IORegistryEntry *node, const char *name, const char *value, const char *check);
	static bool checkRegulator(IORegistryEntry *node, const char *name, const char *check);
	static bool checkMap(IOMemoryMap *map, uint64_t address, uint64_t length, const char *check);
	void readRecoveryDelays(IORegistryEntry *power);
	bool setupDT(IOService *provider);
	bool preparePins(void);
	static bool readBankModes(uint32_t modes[3]);
	bool prepareVoltage(void);
	void dumpDataFailure(void);
	void logDMA(void);
	bool prepareClocks(void);
	bool fanoutOn(void);
	bool waitForPower(void);
	bool waitPowerDelay(uint32_t ms);
	bool powerDown(void);
	bool removePoll(void);
	bool maskInterrupt(void);
	bool quiesce(bool freeing);
	void shutdown(const char *why, bool hold = true);
	static IOReturn haltRestart(void *target, void *, UInt32 type, IOService *, void *, vm_size_t);
	static IOReturn quietPoll(OSObject *owner, void *, void *, void *, void *);
	static void pollInterrupt(OSObject *owner, IOTimerEventSource *source);
	bool interruptFilter(IOFilterInterruptEventSource *source);
	void interruptOccurred(IOInterruptEventSource *source, int count);
	bool lockIrq(bool wait, IOInterruptState *state);
	IOReturn result(H700SdioCore::Result ret, uint32_t index, uint32_t argument);

protected:
	virtual bool sdioPowerUp(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdioSetClock(uint32_t hz) APPLE_KEXT_OVERRIDE;
	virtual void sdioSetBusWidth4(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdioSetHighSpeed(bool on) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdioCommand(uint32_t index, uint32_t argument, SDIOResponse type,
	    uint32_t response[4]) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdioData(uint32_t argument, void *buffer, uint32_t block, uint32_t count,
	    bool write, uint32_t *r5) APPLE_KEXT_OVERRIDE;
	virtual void sdioInterruptEnable(bool on) APPLE_KEXT_OVERRIDE;
	virtual void sdioRecover(void) APPLE_KEXT_OVERRIDE;
	virtual void sdioCardReady(uint16_t vendor, uint16_t device) APPLE_KEXT_OVERRIDE;

public:
	virtual IOService *probe(IOService *provider, SInt32 *score) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super PIESDIOHost
OSDefineMetaClassAndStructors(H700SDIO, PIESDIOHost);

uint32_t H700SDIO::readRegister(void *cookie, uint32_t off)
{
	H700SDIO *host = (H700SDIO *)cookie;
	return host->regs[off / 4];
}
void H700SDIO::writeRegister(void *cookie, uint32_t off, uint32_t value)
{
	H700SDIO *host = (H700SDIO *)cookie;
	host->regs[off / 4] = value;
}

bool
H700SDIO::allocateDMA(IOService *provider, uint32_t size, IOBufferMemoryDescriptor **memory,
    IOMemoryMap **mapping, uint32_t *address)
{
	*memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, size, 0xfffff000ULL);
	if (*memory == NULL ||
	    (*memory)->performOperation(kIOMemoryIncoherentIOFlush, 0, size) != kIOReturnSuccess) { return false; }
	*mapping = (*memory)->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
	if (*mapping == NULL || (*mapping)->getLength() < size || (*mapping)->getVirtualAddress() == 0) { return false; }
	IOByteCount length = 0;
	uint64_t physical = (*memory)->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
	uint64_t bus = 0, end = 0;
	if (length < size || !RPiDMAAddress(provider, physical, &bus) ||
	    !RPiDMAAddress(provider, physical + size - 1, &end) || bus >= (1ULL << 32) ||
	    bus + size > (1ULL << 32) || end != bus + size - 1 || (bus & 3) != 0) { return false; }
	*address = (uint32_t)bus;
	return true;
}

bool
H700SDIO::prepareDMA(IOService *provider)
{
	uint32_t descriptors = 0, bounce = 0;
	if (allocateDMA(provider, sizeof(H700SdioCore::Descriptor) * H700SdioCore::DMADescriptorCount,
	    &descriptorMemory, &descriptorMap, &descriptors) &&
	    allocateDMA(provider, H700SdioCore::DMABufferSize, &bounceMemory, &bounceMap, &bounce) &&
	    core.setDMA((volatile H700SdioCore::Descriptor *)descriptorMap->getVirtualAddress(), descriptors,
	    (uint8_t *)bounceMap->getVirtualAddress(), bounce)) { return true; }
	freeDMA();
	return false;
}

void
H700SDIO::freeDMA(void)
{
	OSSafeReleaseNULL(bounceMap);
	OSSafeReleaseNULL(descriptorMap);
	OSSafeReleaseNULL(bounceMemory);
	OSSafeReleaseNULL(descriptorMemory);
}

uint64_t
H700SDIO::microseconds(void *cookie)
{
	(void)cookie;
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

void H700SDIO::delay(void *cookie, uint32_t usec) { (void)cookie; IODelay(usec); }

bool
H700SDIO::cell(IORegistryEntry *node, const char *name, unsigned index, uint32_t *value)
{
	OSData *data = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	if (data == NULL || index >= data->getLength() / 4) { return false; }
	*value = OSReadBigInt32(data->getBytesNoCopy(), index * 4);
	return true;
}

IORegistryEntry *
H700SDIO::reference(IORegistryEntry *node, const char *name)
{
	uint32_t handle;
	return cell(node, name, 0, &handle) ? H700FindPHandle(handle) : NULL;
}

bool
H700SDIO::compatible(IORegistryEntry *node, const char *name)
{
	OSString *key = OSString::withCString(name);
	bool yes = node != NULL && key != NULL && IODTCompareNubName(node, key, NULL);
	OSSafeReleaseNULL(key);
	return yes;
}

bool
H700SDIO::text(IORegistryEntry *node, const char *name, const char *value)
{
	OSData *data = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	return data != NULL && data->getLength() == strlen(value) + 1 &&
	       memcmp(data->getBytesNoCopy(), value, data->getLength()) == 0;
}

bool
H700SDIO::rejectProperty(IORegistryEntry *node, const char *name, const char *check)
{
	OSObject *property = node != NULL ? node->getProperty(name) : NULL;
	OSData *data = OSDynamicCast(OSData, property);
	OSString *string = OSDynamicCast(OSString, property);
	if (data != NULL) {
		unsigned length = data->getLength();
		IOLog("H700SDIO: DT %s, len %u\n", check, length);
		IOLog("H700SDIO: saw '%.*s'\n", (int)(length < 32 ? length : 32), (const char *)data->getBytesNoCopy());
	} else if (string != NULL) {
		IOLog("H700SDIO: DT %s saw '%.32s'\n", check, string->getCStringNoCopy());
	} else {
		IOLog("H700SDIO: DT %s missing or wrong type\n", check);
	}
	return false;
}

bool
H700SDIO::checkReference(IORegistryEntry *node, const char *name,
    IORegistryEntry *target, const char *check)
{
	if (target != NULL) { return true; }
	uint32_t handle;
	if (cell(node, name, 0, &handle)) {
		IOLog("H700SDIO: DT %s unresolved phandle 0x%x\n", check, handle);
	} else {
		IOLog("H700SDIO: DT %s phandle missing\n", check);
	}
	return false;
}

bool
H700SDIO::checkCell(IORegistryEntry *node, const char *name, unsigned index,
    uint32_t expected, const char *check)
{
	uint32_t value;
	if (!cell(node, name, index, &value)) {
		IOLog("H700SDIO: DT %s missing\n", check);
		return false;
	}
	if (value == expected) { return true; }
	IOLog("H700SDIO: DT %s saw 0x%x, need 0x%x\n", check, value, expected);
	return false;
}

bool
H700SDIO::checkCompatible(IORegistryEntry *node, const char *name, const char *check)
{
	return compatible(node, name) || rejectProperty(node, "compatible", check);
}

bool
H700SDIO::checkText(IORegistryEntry *node, const char *name, const char *value, const char *check)
{
	return text(node, name, value) || rejectProperty(node, name, check);
}

bool
H700SDIO::checkRegulator(IORegistryEntry *node, const char *name, const char *check)
{
	IORegistryEntry *parent = node != NULL ? node->copyParentEntry(gIODTPlane) : NULL;
	IORegistryEntry *pmic = parent != NULL ? parent->copyParentEntry(gIODTPlane) : NULL;
	const char *found = node != NULL ? node->getName(gIODTPlane) : NULL;
	bool yes = found != NULL && strcmp(found, name) == 0;
	if (!yes) {
		IOLog("H700SDIO: DT %s node saw '%.32s'\n", check, found != NULL ? found : "missing");
	} else {
		yes = checkCompatible(pmic, "x-powers,axp717", check);
	}
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(parent);
	return yes;
}

bool
H700SDIO::checkMap(IOMemoryMap *map, uint64_t address, uint64_t length, const char *check)
{
	if (map == NULL) { IOLog("H700SDIO: DT %s map missing\n", check); return false; }
	if (map->getPhysicalAddress() != address) {
		IOLog("H700SDIO: DT %s map address 0x%llx\n", check,
		    (unsigned long long)map->getPhysicalAddress());
		return false;
	}
	if (map->getLength() < length) {
		IOLog("H700SDIO: DT %s map length 0x%llx\n", check,
		    (unsigned long long)map->getLength());
		return false;
	}
	return true;
}

void
H700SDIO::readRecoveryDelays(IORegistryEntry *power)
{
	uint32_t offUs = 500000, onUs = 100000, value;
	if (cell(power, "off-on-delay-us", 0, &value) && value > offUs) { offUs = value; }
	static const char *const delays[] = {
		"regulator-enable-ramp-delay", "regulator-settling-time-us",
		"regulator-settling-time-up-us", "startup-delay-us",
	};
	for (const char *name : delays) {
		if (cell(power, name, 0, &value) && value > onUs) { onUs = value; }
	}
	if (cell(power, "regulator-ramp-delay", 0, &value) && value != 0) {
		uint32_t rampUs = 1 + (WIFI_UV - 1) / value;
		if (rampUs > onUs) { onUs = rampUs; }
	}
	recoveryOffMs = 1 + (offUs - 1) / 1000;
	recoveryOnMs = 1 + (onUs - 1) / 1000;
}

bool
H700SDIO::setupDT(IOService *provider)
{
	IORegistryEntry *clock = reference(provider, "clocks");
	IORegistryEntry *sequence = reference(provider, "mmc-pwrseq");
	IORegistryEntry *power = reference(provider, "vmmc-supply");
	IORegistryEntry *signal = reference(provider, "vqmmc-supply");
	IORegistryEntry *fanout = reference(sequence, "clocks");
	IORegistryEntry *pins = reference(provider, "pinctrl-0");
	IORegistryEntry *clockPins = reference(sequence, "pinctrl-0");
	pioNode = reference(sequence, "reset-gpios");
	static const char busPins[] = "PG0\0PG1\0PG2\0PG3\0PG4\0PG5";
	OSData *names = pins != NULL ? OSDynamicCast(OSData, pins->getProperty("pins")) : NULL;
	IORegistryEntry *pinParent = pins != NULL ? pins->copyParentEntry(gIODTPlane) : NULL;
	IORegistryEntry *clockParent = clockPins != NULL ? clockPins->copyParentEntry(gIODTPlane) : NULL;
	IOMemoryMap *ccuMap = NULL, *pioMap = NULL;
	bool valid = false;
	powerDelay = 200;
	(void)cell(sequence, "post-power-on-delay-ms", 0, &powerDelay);
	do {
		uint32_t ph = 0;
		if (!checkReference(provider, "clocks", clock, "host clock")) { break; }
		if (!checkCompatible(clock, "allwinner,sun50i-h616-ccu", "host clock compatible")) { break; }
		(void)cell(provider, "clocks", 0, &ph);
		if (!checkCell(provider, "clocks", 1, 64, "bus clock ID")) { break; }
		if (!checkCell(provider, "clocks", 2, ph, "module clock phandle")) { break; }
		if (!checkCell(provider, "clocks", 3, 61, "module clock ID")) { break; }
		if (!checkCell(provider, "resets", 0, ph, "reset phandle")) { break; }
		if (!checkCell(provider, "resets", 1, 15, "reset ID")) { break; }
		if (!checkCell(provider, "bus-width", 0, 4, "bus-width")) { break; }
		if (!checkReference(provider, "mmc-pwrseq", sequence, "pwrseq")) { break; }
		if (!checkCompatible(sequence, "mmc-pwrseq-simple", "pwrseq compatible")) { break; }
		if (!checkCell(sequence, "reset-gpios", 1, 6, "reset GPIO bank")) { break; }
		if (!checkCell(sequence, "reset-gpios", 2, 18, "reset GPIO pin")) { break; }
		if (!checkCell(sequence, "reset-gpios", 3, 1, "reset GPIO flags")) { break; }
		if (!checkReference(sequence, "reset-gpios", pioNode, "reset GPIO controller")) { break; }
		if (!checkCompatible(pioNode, "allwinner,sun50i-h616-pinctrl", "PIO compatible")) { break; }
		if (!checkReference(provider, "vmmc-supply", power, "vmmc supply")) { break; }
		if (!checkRegulator(power, "cldo4", "vmmc regulator")) { break; }
		if (!checkText(power, "regulator-name", "vcc-wifi", "vmmc name")) { break; }
		if (!checkCell(power, "regulator-min-microvolt", 0, WIFI_UV, "vmmc min uV")) { break; }
		if (!checkCell(power, "regulator-max-microvolt", 0, WIFI_UV, "vmmc max uV")) { break; }
		readRecoveryDelays(power);
		if (!checkReference(provider, "vqmmc-supply", signal, "vqmmc supply")) { break; }
		if (!checkRegulator(signal, "aldo4", "vqmmc regulator")) { break; }
		if (!checkCell(signal, "regulator-min-microvolt", 0, 1800000, "vqmmc min uV")) { break; }
		if (!checkCell(signal, "regulator-max-microvolt", 0, 1800000, "vqmmc max uV")) { break; }
		if (!checkReference(sequence, "clocks", fanout, "RTC fanout")) { break; }
		if (!checkCompatible(fanout, "allwinner,sun50i-h616-rtc", "fanout compatible")) { break; }
		if (!checkCell(sequence, "clocks", 1, 1, "fanout clock ID")) { break; }
		if (!checkReference(provider, "pinctrl-0", pins, "bus pinctrl")) { break; }
		if (!checkText(pins, "function", "mmc1", "bus pin function")) { break; }
		if (!checkReference(sequence, "pinctrl-0", clockPins, "fanout pinctrl")) { break; }
		if (!checkText(clockPins, "function", "clock", "fanout pin function")) { break; }
		if (!checkText(clockPins, "pins", "PG10", "fanout pin")) { break; }
		if (pinParent != pioNode) {
			IOLog("H700SDIO: DT bus pin parent saw '%.32s'\n",
			    pinParent != NULL ? pinParent->getName(gIODTPlane) : "missing"); break;
		}
		if (clockParent != pioNode) {
			IOLog("H700SDIO: DT fanout pin parent saw '%.32s'\n",
			    clockParent != NULL ? clockParent->getName(gIODTPlane) : "missing"); break;
		}
		if (names == NULL || names->getLength() != sizeof(busPins)) {
			IOLog("H700SDIO: DT bus pins length %u, need %u\n",
			    names != NULL ? names->getLength() : 0, (unsigned)sizeof(busPins)); break;
		}
		bool pinsMatch = true;
		const uint8_t *bytes = (const uint8_t *)names->getBytesNoCopy();
		for (unsigned i = 0; i < sizeof(busPins); i++) {
			if (bytes[i] != (uint8_t)busPins[i]) {
				IOLog("H700SDIO: DT bus pins byte %u saw 0x%x, need 0x%x\n", i, bytes[i], busPins[i]);
				pinsMatch = false; break;
			}
		}
		if (!pinsMatch) { break; }
		if (powerDelay < 200 || powerDelay > 1000) {
			IOLog("H700SDIO: DT power delay %u ms outside 200..1000\n", powerDelay); break;
		}
		unsigned tries = 0;
		rtcMap = H700MapNode(fanout);
		for (; rtcMap == NULL && tries < 40; tries++) {
			IOSleep(50);
			OSArray *rtcs = RPiDTFindCompatible("allwinner,sun50i-h616-rtc");
			IORegistryEntry *rtc = rtcs != NULL ? OSDynamicCast(IORegistryEntry, rtcs->getObject(0)) : NULL;
			rtcMap = H700MapNode(rtc);
			OSSafeReleaseNULL(rtcs);
		}
		if (rtcMap == NULL) {
			IOLog("H700SDIO: RTC node %s, %s, memory %s\n", fanout->getMetaClass()->getClassName(),
			    fanout->inPlane(gIOServicePlane) ? "service" : "DT only",
			    fanout->getProperty(gIODeviceMemoryKey) != NULL ? "yes" : "no");
		}
		if (!checkMap(rtcMap, 0x07000000, 0x164, "RTC")) { break; }
		ccuMap = H700MapNode(clock);
		if (!checkMap(ccuMap, 0x03001000, 0x850, "CCU")) { break; }
		pioMap = H700MapNode(pioNode);
		if (!checkMap(pioMap, 0x0300b000, 0, "PIO")) { break; }
		bool modesMapped = true;
		for (unsigned i = 0; i < 3; i++) {
			uint32_t value, offset = PIO_POWER_SELECT + 4 * i;
			IOReturn ret = pie_sunxi_read(PIE_SUNXI_PIO, offset, &value);
			if (ret != kIOReturnSuccess) {
				IOLog("H700SDIO: DT PIO %03x read 0x%x, probe size 0x%llx\n", offset, ret,
				    (unsigned long long)pioMap->getLength());
				modesMapped = false; break;
			}
		}
		if (!modesMapped) { break; }
		valid = true;
	} while (false);
	OSSafeReleaseNULL(pioMap);
	OSSafeReleaseNULL(ccuMap);
	OSSafeReleaseNULL(clockParent);
	OSSafeReleaseNULL(pinParent);
	OSSafeReleaseNULL(clockPins);
	OSSafeReleaseNULL(pins);
	OSSafeReleaseNULL(fanout);
	OSSafeReleaseNULL(signal);
	OSSafeReleaseNULL(power);
	OSSafeReleaseNULL(sequence);
	OSSafeReleaseNULL(clock);
	if (!valid) { return false; }
	rtc = (volatile uint32_t *)rtcMap->getVirtualAddress();
	return true;
}

bool
H700SDIO::preparePins(void)
{
	for (unsigned pin = 0; pin < 6; pin++) { RPiReserveGPIOLine(pioNode, 6 * 32 + pin, "H700SDIO"); }
	RPiReserveGPIOLine(pioNode, 6 * 32 + 10, "wifi-32k");
	RPiReserveGPIOLine(pioNode, 6 * 32 + 18, "wifi-reset");
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	bluetoothEnable = compatible(root, "anbernic,rg40xx-h");
	OSSafeReleaseNULL(root);
	if (bluetoothEnable) { RPiReserveGPIOLine(pioNode, 6 * 32 + 19, "bluetooth-enable"); }
	pinsOwned = true;
	if (H700PinOutput(6, 18, false) != kIOReturnSuccess) { return false; }
	for (unsigned pin = 0; pin < 6; pin++) {
		if (H700PinFunction(6, pin, 2) != kIOReturnSuccess ||
		    H700PinPull(6, pin, 1) != kIOReturnSuccess) { return false; }
	}
	if (pie_sunxi_update(PIE_SUNXI_PIO, 6 * 0x24 + 0x14, 0xfff, 0xaaa) != kIOReturnSuccess) { return false; }
	return H700PinPull(6, 10, 0) == kIOReturnSuccess && H700PinFunction(6, 10, 3) == kIOReturnSuccess;
}

bool
H700SDIO::readBankModes(uint32_t modes[3])
{
	for (unsigned i = 0; i < 3; i++) {
		if (pie_sunxi_read(PIE_SUNXI_PIO, PIO_POWER_SELECT + 4 * i, &modes[i]) != kIOReturnSuccess) {
			return false;
		}
	}
	return true;
}

bool
H700SDIO::prepareVoltage(void)
{
	uint32_t before[3], after[3];
	if (!readBankModes(before)) { IOLog("H700SDIO: PG voltage mode read failed\n"); return false; }
	if (pie_sunxi_update(PIE_SUNXI_PIO, PIO_POWER_CONTROL, PG_POWER_BIT, 0) != kIOReturnSuccess ||
	    pie_sunxi_update(PIE_SUNXI_PIO, PIO_POWER_SELECT, PG_POWER_BIT, PG_POWER_BIT) != kIOReturnSuccess ||
	    !readBankModes(after)) {
		IOLog("H700SDIO: PG 1800 mV mode setup failed\n");
		IOLog("H700SDIO: prior PIO modes %08x %08x %08x\n", before[0], before[1], before[2]);
		return false;
	}
	if (!(after[0] & PG_POWER_BIT) || (after[1] & PG_POWER_BIT)) {
		IOLog("H700SDIO: PG 1800 mV mode readback failed\n");
		IOLog("H700SDIO: PIO modes %08x %08x %08x\n", after[0], after[1], after[2]);
		return false;
	}
	return true;
}

bool
H700SDIO::prepareClocks(void)
{
	if (isStopping()) { return false; }
	if (!clocksSaved) {
		if (pie_sunxi_read(PIE_SUNXI_CCU, CCU_MMC1, &oldModule) != kIOReturnSuccess ||
		    pie_sunxi_read(PIE_SUNXI_CCU, CCU_MMC_BGR, &oldBus) != kIOReturnSuccess) { return false; }
		clocksSaved = true;
	}
	if (pie_sunxi_update(PIE_SUNXI_CCU, CCU_MMC1, MMC1_CLOCK_MASK, 1U << 31) != kIOReturnSuccess ||
	    pie_sunxi_update(PIE_SUNXI_CCU, CCU_MMC_BGR, MMC1_GATE | MMC1_RESET,
	    MMC1_GATE | MMC1_RESET) != kIOReturnSuccess) { return false; }
	IODelay(20);
	controllerOn = true;
	return true;
}

bool
H700SDIO::fanoutOn(void)
{
	uint32_t losc = rtc[RTC_LOSC_CTRL / 4] & 0xffffU;
	uint32_t status = rtc[RTC_LOSC_AUTO_SWT_STA / 4], before = rtc[RTC_FANOUT / 4];
	if (losc & RTC_LOSC_EXT) {
		if (!externalLogged) {
			IOLog("H700SDIO: losc ext c%04x s%x fanout %s, unsupported\n",
			    losc, status, before & RTC_FANOUT_GATE ? "on" : "off");
			externalLogged = true;
		}
		return false;
	}
	uint32_t dcxo = rtc[RTC_DCXO / 4], calibration = rtc[RTC_CALIBRATION / 4];
	rtc[RTC_DCXO / 4] = dcxo | RTC_DCXO_ENABLE;
	rtc[RTC_CALIBRATION / 4] = calibration | RTC_CALIBRATION_MASK;
	uint32_t foundCalibration = rtc[RTC_CALIBRATION / 4], foundDCXO = rtc[RTC_DCXO / 4];
	bool configured = (foundDCXO & RTC_DCXO_ENABLE) &&
	    (foundCalibration & RTC_CALIBRATION_MASK) == RTC_CALIBRATION_MASK;
	if (configured) {
		if (!rtcSaved) { oldFanout = before & RTC_FANOUT_MASK; rtcSaved = true; }
		rtc[RTC_FANOUT / 4] = (before & ~RTC_FANOUT_MASK) | RTC_FANOUT_GATE;
	}
	uint32_t after = rtc[RTC_FANOUT / 4];
	IOLog("H700SDIO: losc int c%04x s%x cal %x fanout %s %x>%x\n",
	    losc, status, foundCalibration, after & RTC_FANOUT_GATE ? "on" : "off",
	    before & RTC_FANOUT_MASK, after & RTC_FANOUT_MASK);
	if (!configured || (after & RTC_FANOUT_MASK) != RTC_FANOUT_GATE) {
		IOLog("H700SDIO: RTC fanout readback failed\n");
		IOLog("H700SDIO: fanout %08x -> %08x\n", before, after);
		IOLog("H700SDIO: calibration %08x -> %08x\n", calibration, foundCalibration);
		IOLog("H700SDIO: DCXO %08x -> %08x\n", dcxo, foundDCXO);
		return false;
	}
	return true;
}

bool
H700SDIO::waitForPower(void)
{
	uint64_t started = microseconds(NULL);
	IOReturn ret;
	do {
		if (isStopping()) { return false; }
		if (pmic == NULL) {
			OSDictionary *match = IOService::serviceMatching("AXP717");
			pmic = match != NULL ? IOService::copyMatchingService(match) : NULL;
			OSSafeReleaseNULL(match);
		}
		ret = AXP717WiFiIOReady(pmic);
		if (ret != kIOReturnNoDevice && ret != kIOReturnBusy) { break; }
		IOSleep(20);
	} while (microseconds(NULL) - started < 5000000);
	if (ret != kIOReturnSuccess) {
		IOLog("H700SDIO: ALDO4 is not confirmed on at 1800 mV: 0x%x\n", ret);
		return false;
	}
	return true;
}

bool
H700SDIO::waitPowerDelay(uint32_t ms)
{
	while (ms != 0 && !isStopping()) {
		uint32_t step = ms > 50 ? 50 : ms;
		IOSleep(step);
		ms -= step;
	}
	return !isStopping();
}

bool
H700SDIO::sdioPowerUp(void)
{
	const bool recovery = powerUpAttempted;
	powerUpAttempted = true;
	sdioInterruptEnable(false);
	if (isStopping() || !waitForPower() || !prepareVoltage()) { powerDown(); return false; }
	sdioClock = 0;
	wide = false;
	if (H700PinOutput(6, 18, false) != kIOReturnSuccess || !fanoutOn() ||
	    !prepareClocks() || !core.initialize() || !core.clock(false)) { powerDown(); return false; }
	if (recovery) {
		IOReturn off = AXP717WiFiPower(pmic, false);
		if (off != kIOReturnSuccess) {
			IOLog("H700SDIO: CLDO4 off failed: 0x%x\n", off);
			powerDown();
			return false;
		}
		powerOn = false;
		if (!waitPowerDelay(recoveryOffMs)) { powerDown(); return false; }
	}
	powerOn = true;
	bool changed = false;
	IOReturn ret = AXP717WiFiPower(pmic, true, &changed);
	if (ret != kIOReturnSuccess) {
		IOLog("H700SDIO: CLDO4 enable failed: 0x%x\n", ret);
		powerDown();
		return false;
	}
	if (!waitPowerDelay((recovery || changed) ? recoveryOnMs : 20)) { powerDown(); return false; }
	if (H700PinOutput(6, 18, true) != kIOReturnSuccess) { powerDown(); return false; }
	if (!waitPowerDelay(powerDelay)) { return false; }
	if (recovery) { IOLog("H700SDIO: vcc-wifi cycled, off %u ms\n", recoveryOffMs); }
	return !isStopping();
}

bool
H700SDIO::sdioSetClock(uint32_t hz)
{
	if (isStopping() || !controllerOn || hz == 0 || !core.clock(false)) { return false; }
	uint32_t pll = 0, best = 0, value = 0;
	if (pie_sunxi_read(PIE_SUNXI_CCU, CCU_PLL_PERI0, &pll) != kIOReturnSuccess) { pll = 0; }
	uint64_t sources[2] = { HOSC_HZ, 0 };
	if ((pll & PLL_READY) == PLL_READY) {
		sources[1] = (uint64_t)HOSC_HZ * (((pll >> 8) & 0xff) + 1) / ((pll & 1) + 1) / (((pll >> 1) & 1) + 1);
	}
	for (uint32_t source = 0; source < 2; source++) {
		uint64_t rate = sources[source] / 2;
		if (rate == 0) { continue; }
		uint64_t div = (rate + hz - 1) / hz;
		uint32_t n = 0;
		while (div > 16 && n < 3) { n++; div = (div + 1) / 2; }
		if (div == 0 || div > 16) { continue; }
		uint32_t actual = (uint32_t)(rate / ((1U << n) * div));
		if (actual > best) {
			best = actual;
			value = (1U << 31) | (source << 24) | (n << 8) | (uint32_t)(div - 1);
		}
	}
	if (best == 0 || pie_sunxi_update(PIE_SUNXI_CCU, CCU_MMC1, MMC1_CLOCK_MASK, value) != kIOReturnSuccess ||
	    !core.clock(true)) { return false; }
	sdioClock = best;
	return true;
}

void H700SDIO::sdioSetBusWidth4(void) { if (!isStopping()) { core.width4(true); wide = true; } }
bool H700SDIO::sdioSetHighSpeed(bool on) { (void)on; return true; }

IOReturn
H700SDIO::result(H700SdioCore::Result ret, uint32_t index, uint32_t argument)
{
	if (ret == H700SdioCore::Success) { return kIOReturnSuccess; }
	if (ret == H700SdioCore::Stopped || isStopping()) { return kIOReturnOffline; }
	if (index == 52 && argument == 0x80000c08 && ret == H700SdioCore::TimedOut) { return kIOReturnTimeout; }
	IOLog("H700SDIO: CMD%u arg %08x failed %u\n", index, argument, (unsigned)ret);
	IOLog("H700SDIO: raw %08x, bytes %u\n", core.status(), core.transferred());
	return ret == H700SdioCore::TimedOut ? kIOReturnTimeout :
	       ret == H700SdioCore::Invalid ? kIOReturnBadArgument : kIOReturnIOError;
}

IOReturn
H700SDIO::sdioCommand(uint32_t index, uint32_t argument, SDIOResponse type, uint32_t response[4])
{
	if (isStopping() || !controllerOn) { return kIOReturnOffline; }
	return result(core.command(index, argument, (H700SdioCore::ResponseType)type, response), index, argument);
}

IOReturn
H700SDIO::sdioData(uint32_t argument, void *buffer, uint32_t block, uint32_t count, bool write, uint32_t *r5)
{
	if (isStopping() || !controllerOn) { return kIOReturnOffline; }
	H700SdioCore::Result ret = core.transfer(argument, buffer, block, count, write, r5);
	logDMA();
	if (isStopping()) { return kIOReturnOffline; }
	if (ret != H700SdioCore::Success && !dataFailureLogged) { dataFailureLogged = true; dumpDataFailure(); }
	return result(ret, 53, argument);
}

void
H700SDIO::logDMA(void)
{
	if (isStopping()) { return; }
	const H700SdioCore::DMADiagnostic &d = core.dmaDiagnostic();
	if (d.event != H700SdioCore::DMAFallback) { return; }
	dataFailureLogged = true;
	IOLog("H700SDIO: DMA fail %c, %u bytes\n", d.write ? 'W' : 'R', d.bytes);
	IOLog("H700SDIO: raw %08x status %08x\n", d.raw, d.status);
	IOLog("H700SDIO: DMA %08x control %08x d0 %08x\n", d.idmac, d.control, d.descriptor);
	IOLog("H700SDIO: DMA failed at %s, %llu us\n", H700SdioCore::stageName(d.stage), (unsigned long long)d.elapsed);
	IOLog("H700SDIO: DMA stop %s, PIO for this boot\n", d.stopped ? "ok" : "timeout");
}

void
H700SDIO::dumpDataFailure(void)
{
	uint32_t raw = regs[H700SdioCore::Raw / 4], status = regs[H700SdioCore::Status / 4];
	IOLog("H700SDIO: first data failure at %s\n", core.stageName());
	IOLog("H700SDIO: cmd %08x arg %08x raw %08x\n",
	    regs[H700SdioCore::Command / 4], regs[H700SdioCore::Argument / 4], raw);
	IOLog("H700SDIO: status %08x, FIFO %u words, block %u\n", status, (status >> 17) & 0x3fff,
	    regs[H700SdioCore::BlockSize / 4]);
	IOLog("H700SDIO: bytes %u, timeout %08x, width %u\n", regs[H700SdioCore::ByteCount / 4],
	    regs[H700SdioCore::TimeoutReg / 4], regs[H700SdioCore::Width / 4]);
	IOLog("H700SDIO: ctrl %08x clock %08x mask %08x\n", regs[H700SdioCore::Control / 4],
	    regs[H700SdioCore::Clock / 4], regs[H700SdioCore::Mask / 4]);
	IOLog("H700SDIO: timing %08x sample %08x threshold %08x\n", regs[H700SdioCore::Timing / 4],
	    regs[H700SdioCore::Sample / 4], regs[H700SdioCore::Threshold / 4]);
	if (core.dmaEnabled()) { IOLog("H700SDIO: IDMAC status %08x\n", core.dmaStatus()); }
	uint32_t modes[3];
	if (readBankModes(modes)) {
		IOLog("H700SDIO: failure PIO 340=%08x 344=%08x 348=%08x\n", modes[0], modes[1], modes[2]);
	}
}

void
H700SDIO::sdioInterruptEnable(bool on)
{
	if (irqLock == NULL) { return; }
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
	irqArmed = on && !isStopping() && controllerOn;
	if (controllerOn) {
		if (irqArmed) { regs[H700SdioCore::Raw / 4] = H700SdioCore::CardInterrupt; }
		regs[H700SdioCore::Mask / 4] = irqArmed ? H700SdioCore::CardInterrupt : 0;
	}
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
}

void
H700SDIO::sdioRecover(void)
{
	if (isStopping()) { return; }
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(irqLock);
	bool armed = irqArmed;
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
	sdioInterruptEnable(false);
	uint32_t hz = sdioClock;
	bool ok = !isStopping() && controllerOn && core.initialize() && sdioSetClock(hz);
	if (ok) { core.width4(wide); sdioInterruptEnable(armed); }
	else { IOLog("H700SDIO: controller recovery failed\n"); }
}

void
H700SDIO::pollInterrupt(OSObject *owner, IOTimerEventSource *source)
{
	H700SDIO *host = (H700SDIO *)owner;
	__atomic_add_fetch(&host->pollActive, 1U, __ATOMIC_SEQ_CST);
	if (!host->isStopping()) {
		IOInterruptState state;
		if (host->lockIrq(false, &state)) {
			if (host->irqArmed && (host->regs[H700SdioCore::Raw / 4] & H700SdioCore::CardInterrupt)) {
				host->irqArmed = false;
				host->regs[H700SdioCore::Mask / 4] = 0;
				host->pollPending = true;
			}
			IOSimpleLockUnlockEnableInterrupt(host->irqLock, state);
		}
		if (host->pollPending && host->sdioTryInterrupt()) { host->pollPending = false; }
		if (!host->isStopping()) { source->setTimeoutMS(5); }
	}
	__atomic_sub_fetch(&host->pollActive, 1U, __ATOMIC_SEQ_CST);
}

bool
H700SDIO::lockIrq(bool wait, IOInterruptState *state)
{
	if (wait) {
		*state = IOSimpleLockLockDisableInterrupt(irqLock);
		return true;
	}
	*state = ml_set_interrupts_enabled(FALSE);
	if (IOSimpleLockTryLock(irqLock)) { return true; }
	ml_set_interrupts_enabled(*state);
	return false;
}

bool
H700SDIO::interruptFilter(IOFilterInterruptEventSource *source)
{
	(void)source;
	bool wake = false;
	IOSimpleLockLock(irqLock);
	if (irqArmed && (regs[H700SdioCore::Raw / 4] & H700SdioCore::CardInterrupt)) {
		irqArmed = false;
		regs[H700SdioCore::Mask / 4] = 0;
		wake = true;
	} else if (!irqArmed && controllerOn) {
		regs[H700SdioCore::Mask / 4] = 0;
	}
	IOSimpleLockUnlock(irqLock);
	return wake && !isStopping();
}

void
H700SDIO::interruptOccurred(IOInterruptEventSource *source, int count)
{
	(void)source;
	(void)count;
	if (isStopping() || !busStarted) { return; }
	pollPending = true;
	if (sdioTryInterrupt()) { pollPending = false; }
}

IOService *
H700SDIO::probe(IOService *provider, SInt32 *score)
{
	if (IOPMRootDomainGetWillShutdown()) { return NULL; }
	uint32_t on = 1;
	if (PE_parse_boot_argn("pie_sdio", &on, sizeof(on)) && on == 0) { return NULL; }
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL || memory->getPhysicalAddress() != 0x04021000 ||
	    provider->getProperty("non-removable") == NULL ||
	    !compatible(provider, "allwinner,sun50i-h616-mmc")) { return NULL; }
	return super::probe(provider, score);
}

bool
H700SDIO::start(IOService *provider)
{
	SInt32 score = 0;
	if (probe(provider, &score) == NULL || !super::start(provider)) { return false; }
	setName("H700SDIO");
	regsMap = provider->mapDeviceMemoryWithIndex(0);
	if (regsMap == NULL || regsMap->getLength() < 0x204 || !setupDT(provider)) { return false; }
	regs = (volatile uint32_t *)regsMap->getVirtualAddress();
	H700SdioIO access = { this, readRegister, writeRegister, microseconds, delay, cancelled, dmaBarrier };
	core.bind(access);
	uint32_t pio = 0;
	if (!PE_parse_boot_argn("h700sdio_pio", &pio, sizeof(pio)) || pio == 0) { (void)prepareDMA(provider); }
	irqLock = IOSimpleLockAlloc();
	if (irqLock == NULL || !preparePins()) { return false; }
	workLoop = IOWorkLoop::workLoop();
	poll = IOTimerEventSource::timerEventSource(this, pollInterrupt);
	if (workLoop == NULL || poll == NULL || workLoop->addEventSource(poll) != kIOReturnSuccess) { return false; }
	pollAdded = true;
	pollGate = IOCommandGate::commandGate(this);
	if (pollGate == NULL || workLoop->addEventSource(pollGate) != kIOReturnSuccess) { return false; }
	gateAdded = true;
	intSource = IOFilterInterruptEventSource::filterInterruptEventSource(this,
	    OSMemberFunctionCast(IOInterruptEventAction, this, &H700SDIO::interruptOccurred),
	    OSMemberFunctionCast(IOFilterInterruptEventSource::Filter, this, &H700SDIO::interruptFilter),
	    provider, 0);
	if (intSource != NULL && workLoop->addEventSource(intSource) == kIOReturnSuccess) { intAdded = true; }
	else { OSSafeReleaseNULL(intSource); }
	setProperty("pie,short-sdio-log", kOSBooleanTrue);
	if (!setProperty("pie,sdio-default-speed", kOSBooleanTrue)) { return false; }
	if (!setProperty("pie,bounded-sdio-shutdown", kOSBooleanTrue)) { return false; }
	uint32_t oneBit = 0;
	if (PE_parse_boot_argn("h700sdio_1bit", &oneBit, sizeof(oneBit)) && oneBit != 0) {
		if (!setProperty("pie,sdio-force-1bit", kOSBooleanTrue)) { return false; }
	}
	haltNotice = registerPrioritySleepWakeInterest(haltRestart, this);
	if (haltNotice == NULL) { return false; }
	powerUpAttempted = false;
	busStarted = true;
	if (!sdioStartBus()) { busStarted = false; removePoll(); return false; }
	if (intAdded) { intSource->enable(); }
	poll->setTimeoutMS(5);
	return true;
}

void
H700SDIO::sdioCardReady(uint16_t vendor, uint16_t device)
{
	if (isStopping()) { return; }
	char identity[10];
	snprintf(identity, sizeof(identity), "%04x:%04x", vendor, device);
	bool diagnostic = getProperty("pie,sdio-force-1bit") == kOSBooleanTrue;
	const char *mode = core.dmaEnabled() ?
	    (diagnostic ? "DMA, diagnostic 1-bit" : wide ? "DMA, 4-bit" : "DMA, 1-bit") :
	    (diagnostic ? "PIO, diagnostic 1-bit" : wide ? "PIO, 4-bit" : "PIO, 1-bit");
	IOLog("H700SDIO: %s, %u kHz, %s\n", identity, sdioClock / 1000, mode);
}

bool
H700SDIO::removePoll(void)
{
	(void)maskInterrupt();
	if (!pollAdded && !gateAdded && !intAdded) { return true; }
	if (!gateAdded) { return false; }
	uint64_t started = microseconds(NULL);
	for (;;) {
		IOReturn ret = pollGate->attemptAction(quietPoll);
		if (ret == kIOReturnSuccess) { return true; }
		if (IOPMRootDomainGetWillShutdown() || microseconds(NULL) - started >= 100000) { return false; }
		IOSleep(1);
	}
}

IOReturn
H700SDIO::quietPoll(OSObject *owner, void *, void *, void *, void *)
{
	H700SDIO *host = (H700SDIO *)owner;
	host->poll->cancelTimeout();
	host->poll->disable();
	if (host->intAdded) { host->intSource->disable(); host->workLoop->removeEventSource(host->intSource); host->intAdded = false; }
	if (host->pollAdded) { host->workLoop->removeEventSource(host->poll); host->pollAdded = false; }
	if (host->gateAdded) { host->workLoop->removeEventSource(host->pollGate); host->gateAdded = false; }
	return kIOReturnSuccess;
}

bool
H700SDIO::maskInterrupt(void)
{
	if (irqLock == NULL) { return true; }
	IOInterruptState state;
	if (!lockIrq(false, &state)) { return false; }
	irqArmed = false;
	if (controllerOn) { regs[H700SdioCore::Mask / 4] = 0; }
	IOSimpleLockUnlockEnableInterrupt(irqLock, state);
	return true;
}

void
H700SDIO::shutdown(const char *why, bool hold)
{
	if (__atomic_exchange_n(&systemStopping, true, __ATOMIC_SEQ_CST)) { return; }
	if (hold) { retain(); }
	__atomic_store_n(&stopping, true, __ATOMIC_SEQ_CST);
	if (poll != NULL) { poll->cancelTimeout(); poll->disable(); }
	if (intSource != NULL) { intSource->disable(); }
	sdioRequestStop();
	bool masked = maskInterrupt();
	if (!masked) { IOLog("H700SDIO: %s interrupt mask failed\n", why); }
	uint64_t started = microseconds(NULL);
	bool idle;
	do {
		idle = sdioBusIdle() && __atomic_load_n(&pollActive, __ATOMIC_SEQ_CST) == 0;
		if (idle || microseconds(NULL) - started >= 100000) { break; }
		IOSleep(1);
	} while (true);
	if (!idle) { IOLog("H700SDIO: bus drain timeout, mappings retained\n"); }
	bool dmaIdle = idle && (!controllerOn || core.stopDMA());
	if (!dmaIdle) { IOLog("H700SDIO: DMA not stopped, mappings retained\n"); }
	IOReturn reset = pinsOwned ? H700TryPinOutput(6, 18, false) : kIOReturnNotReady;
	if (pinsOwned && reset != kIOReturnSuccess) { IOLog("H700SDIO: PG18 reset failed: 0x%x\n", reset); }
	if (pinsOwned && bluetoothEnable) {
		IOReturn bt = H700TryPinOutput(6, 19, false);
		if (bt != kIOReturnSuccess) { IOLog("H700SDIO: PG19 off failed: 0x%x\n", bt); }
	}
	if (dmaIdle && controllerOn) {
		IOReturn ret = H700TryUpdate(PIE_SUNXI_CCU, CCU_MMC_BGR, MMC1_GATE | MMC1_RESET, 0);
		if (ret == kIOReturnSuccess) {
			controllerOn = false;
			ret = H700TryUpdate(PIE_SUNXI_CCU, CCU_MMC1, 1U << 31, 0);
		}
		if (ret != kIOReturnSuccess) { IOLog("H700SDIO: SMHC1 clock stop failed: 0x%x\n", ret); }
	} else if (controllerOn) { IOLog("H700SDIO: SMHC1 clocks retained after stop failure\n"); }
}

IOReturn
H700SDIO::haltRestart(void *target, void *, UInt32 type, IOService *, void *, vm_size_t)
{
	if (type == kIOMessageSystemWillPowerOff || type == kIOMessageSystemWillRestart) {
		((H700SDIO *)target)->shutdown(type == kIOMessageSystemWillRestart ? "restart" : "halt");
	}
	return kIOReturnSuccess;
}

bool
H700SDIO::quiesce(bool freeing)
{
	if (IOPMRootDomainGetWillShutdown() || __atomic_load_n(&systemStopping, __ATOMIC_ACQUIRE)) {
		shutdown("stop", !freeing); return false;
	}
	__atomic_store_n(&stopping, true, __ATOMIC_SEQ_CST);
	sdioRequestStop();
	bool timerIdle = removePoll();
	bool busIdle = sdioStopBus(1000);
	if (IOPMRootDomainGetWillShutdown()) { shutdown("stop", !freeing); return false; }
	if (!timerIdle || !busIdle || !powerDown()) {
		if (!freeing && !cleanupHeld) { cleanupHeld = true; retain(); }
		IOLog("H700SDIO: stop timeout, resources retained\n");
		return false;
	}
	busStarted = false;
	if (haltNotice != NULL) { haltNotice->remove(); haltNotice = NULL; }
	return true;
}

bool
H700SDIO::powerDown(void)
{
	if (IOPMRootDomainGetWillShutdown() || __atomic_load_n(&systemStopping, __ATOMIC_ACQUIRE)) { return false; }
	if (controllerOn && !core.stopDMA()) {
		IOLog("H700SDIO: DMA stop timeout, resources retained\n");
		return false;
	}
	if (pinsOwned) {
		IOReturn reset = H700TryPinOutput(6, 18, false);
		if (reset != kIOReturnSuccess) { IOLog("H700SDIO: PG18 reset failed: 0x%x\n", reset); }
	}
	if (powerOn) {
		IOReturn ret = AXP717WiFiPower(pmic, false);
		if (ret != kIOReturnSuccess) { IOLog("H700SDIO: CLDO4 disable failed: 0x%x\n", ret); }
		powerOn = false;
	}
	if (controllerOn) { regs[H700SdioCore::Mask / 4] = 0; controllerOn = false; }
	if (clocksSaved) {
		IOReturn module = H700TryUpdate(PIE_SUNXI_CCU, CCU_MMC1, MMC1_CLOCK_MASK, oldModule);
		IOReturn bus = H700TryUpdate(PIE_SUNXI_CCU, CCU_MMC_BGR, MMC1_GATE | MMC1_RESET, oldBus);
		if (module != kIOReturnSuccess || bus != kIOReturnSuccess) {
			IOLog("H700SDIO: SMHC1 clock restore failed: 0x%x 0x%x\n", module, bus);
		}
		clocksSaved = false;
	}
	if (rtcSaved) {
		rtc[RTC_FANOUT / 4] = (rtc[RTC_FANOUT / 4] & ~RTC_FANOUT_MASK) | oldFanout;
		rtcSaved = false;
	}
	return true;
}

void
H700SDIO::stop(IOService *provider)
{
	(void)quiesce(false);
	super::stop(provider);
}

void
H700SDIO::free(void)
{
	if (!quiesce(true)) { return; }
	freeDMA();
	OSSafeReleaseNULL(pollGate);
	OSSafeReleaseNULL(intSource);
	OSSafeReleaseNULL(poll);
	OSSafeReleaseNULL(workLoop);
	if (irqLock != NULL) { IOSimpleLockFree(irqLock); irqLock = NULL; }
	OSSafeReleaseNULL(pioNode);
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(rtcMap);
	OSSafeReleaseNULL(regsMap);
	super::free();
}
