/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>

#include "RPiPlatform.h"
#include "BootDisplayInternal.h"
#include "config_h700.h"
#include <pexpert/arm64/board_config.h>
#if SM8250
#include "../qcom/QcomDump.h"
#include "../qcom/QcomVibrator.h"
#endif

extern "C" {
#include <pexpert/pexpert.h>
#if PANIC_REGION_TWICE
void PE_store_panic_twice(void);
#endif
}

#pragma mark PSCI

static bool psci_use_hvc;
static bool psci_ready;

static bool
compatible_with_psci(IORegistryEntry *entry)
{
	OSData *compat = OSDynamicCast(OSData, entry->getProperty("compatible"));
	if (!compat) {
		return false;
	}
	const char *s = (const char *)compat->getBytesNoCopy();
	const char *end = s + compat->getLength();
	while (s < end) {
		if (strncmp(s, "arm,psci", 8) == 0) {
			return true;
		}
		s += strnlen(s, (size_t)(end - s)) + 1;
	}
	return false;
}

bool
rpi_psci_init(void)
{
	if (psci_ready) {
		return true;
	}

	IORegistryEntry *armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	if (!armio) {
		return false;
	}

	IORegistryEntry *psci = NULL;
	OSIterator *iter = armio->getChildIterator(gIODTPlane);
	if (iter) {
		IORegistryEntry *child;
		while ((child = OSDynamicCast(IORegistryEntry, iter->getNextObject()))) {
			if (compatible_with_psci(child)) {
				psci = child;
				psci->retain();
				break;
			}
		}
		iter->release();
	}
	armio->release();
	if (!psci) {
		return false;
	}

	OSData *method = OSDynamicCast(OSData, psci->getProperty("method"));
	psci_use_hvc = method && method->getLength() >= 3 &&
	    strncmp((const char *)method->getBytesNoCopy(), "hvc", 3) == 0;
	psci->release();
	psci_ready = true;
	return true;
}

int64_t
rpi_psci_call(uint64_t fn, uint64_t arg0, uint64_t arg1, uint64_t arg2)
{
	register uint64_t x0 asm("x0") = fn;
	register uint64_t x1 asm("x1") = arg0;
	register uint64_t x2 asm("x2") = arg1;
	register uint64_t x3 asm("x3") = arg2;

	if (psci_use_hvc) {
		asm volatile ("hvc #0"
                    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                    :
                    : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12",
                    "x13", "x14", "x15", "x16", "x17", "memory");
	} else {
		asm volatile ("smc #0"
                    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                    :
                    : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12",
                    "x13", "x14", "x15", "x16", "x17", "memory");
	}
	return (int64_t)x0;
}

#pragma mark Power-off

static IOLock *power_off_lock;
static bool (*power_off_fn)(void *);
static void *power_off_arg;
static bool panic_began;

bool
rpi_set_power_off(bool (*fn)(void *arg), void *arg)
{
	if (power_off_lock == NULL) {
		return false;
	}
	IOLockLock(power_off_lock);
	power_off_fn = fn;
	power_off_arg = fn != NULL ? arg : NULL;
	IOLockUnlock(power_off_lock);
	return true;
}

#pragma mark RPiPlatformExpert

/* RPiGPIOUpdate's lock, made before any driver starts. */
static IOSimpleLock *rpi_gpio_lock;

#undef super
#define super IODTPlatformExpert
OSDefineMetaClassAndStructors(RPiPlatformExpert, IODTPlatformExpert);

bool
RPiPlatformExpert::start(IOService *provider)
{
#if SM8250
	QcomWatchdogOff();
	QcomDumpOff();
#endif
#if defined(ARM64_BOARD_CONFIG_H700)
	IOLog("H700: Cortex-A53 GICv2\n");
#endif
	if (power_off_lock == NULL) {
		power_off_lock = IOLockAlloc();
	}
	if (!rpi_psci_init()) {
		IOLog("RPiPlatformExpert: no PSCI node, restart and SMP unavailable\n");
	} else {
		int64_t version = rpi_psci_call(PSCI_0_2_FN_PSCI_VERSION, 0, 0, 0);
		IOLog("RPiPlatformExpert: PSCI %lld.%lld\n", (version >> 16) & 0xffff, version & 0xffff);
	}

	rpi_gpio_lock = IOSimpleLockAlloc();
	if (rpi_gpio_lock == NULL || !super::start(provider)) {
		return false;
	}

	OSArray *rtc = RPiDTFindCompatible("raspberrypi,rpi-rtc");
	hasRTC = rtc != NULL;
	OSSafeReleaseNULL(rtc);
	publishResource("IORTC", this);

	registerService();
	return true;
}

bool
RPiPlatformExpert::configure(IOService *provider)
{
	PIEBootDisplayInitialize();
	return super::configure(provider);
}

enum { FW_GET_RTC_REG = 0x00030087, FW_SET_RTC_REG = 0x00038087, RTC_TIME = 0 };

static long (*rtc_fn)(void *);
static void *rtc_arg;
static int64_t rtc_offset_us;
static bool rtc_anchored;
static bool suspend_prepared;

bool
rpi_set_rtc(long (*fn)(void *arg), void *arg)
{
	if (power_off_lock == NULL) {
		return false;
	}
	IOLockLock(power_off_lock);
	while (suspend_prepared) {
		IOLockSleep(power_off_lock, &suspend_prepared, THREAD_UNINT);
	}
	rtc_fn = fn;
	rtc_arg = fn != NULL ? arg : NULL;
	IOLockUnlock(power_off_lock);
	return true;
}

static long
rtc_raw(void)
{
	if (power_off_lock == NULL) {
		return 0;
	}
	IOLockLock(power_off_lock);
	long secs = rtc_fn != NULL ? rtc_fn(rtc_arg) : 0;
	IOLockUnlock(power_off_lock);
	return secs;
}

#define SUSPEND_HOOKS 8
static struct {
	int order;
	bool (*fn)(void *, bool);
	void *arg;
} suspend_hooks[SUSPEND_HOOKS];
static unsigned suspend_hook_count;

bool
rpi_add_suspend_hook(int order, bool (*fn)(void *arg, bool entering), void *arg)
{
	if (power_off_lock == NULL || fn == NULL) {
		return false;
	}
	IOLockLock(power_off_lock);
	while (suspend_prepared) {
		IOLockSleep(power_off_lock, &suspend_prepared, THREAD_UNINT);
	}
	bool added = suspend_hook_count < SUSPEND_HOOKS;
	if (added) {
		unsigned i = suspend_hook_count++;
		for (; i > 0 && suspend_hooks[i - 1].order > order; i--) {
			suspend_hooks[i] = suspend_hooks[i - 1];
		}
		suspend_hooks[i].order = order;
		suspend_hooks[i].fn = fn;
		suspend_hooks[i].arg = arg;
	}
	IOLockUnlock(power_off_lock);
	return added;
}

void
rpi_remove_suspend_hook(bool (*fn)(void *arg, bool entering), void *arg)
{
	if (power_off_lock == NULL) {
		return;
	}
	IOLockLock(power_off_lock);
	while (suspend_prepared) {
		IOLockSleep(power_off_lock, &suspend_prepared, THREAD_UNINT);
	}
	for (unsigned i = 0; i < suspend_hook_count; i++) {
		if (suspend_hooks[i].fn == fn && suspend_hooks[i].arg == arg) {
			for (unsigned j = i + 1; j < suspend_hook_count; j++) {
				suspend_hooks[j - 1] = suspend_hooks[j];
			}
			suspend_hook_count--;
			break;
		}
	}
	IOLockUnlock(power_off_lock);
}

bool
rpi_suspend_hooks(bool entering)
{
	if (power_off_lock == NULL) {
		return false;
	}
	IOLockLock(power_off_lock);
	bool all = true;
	if (entering) {
		for (unsigned k = 0; k < suspend_hook_count; k++) {
			if (!suspend_hooks[k].fn(suspend_hooks[k].arg, true)) {
				for (unsigned j = k + 1; j > 0; j--) {
					suspend_hooks[j - 1].fn(suspend_hooks[j - 1].arg, false);
				}
				all = false;
				break;
			}
		}
		suspend_prepared = all;
	} else {
		for (unsigned k = suspend_hook_count; k > 0; k--) {
			if (!suspend_hooks[k - 1].fn(suspend_hooks[k - 1].arg, false)) {
				all = false;
			}
		}
		suspend_prepared = false;
		IOLockWakeup(power_off_lock, &suspend_prepared, false);
	}
	IOLockUnlock(power_off_lock);
	return all;
}

/* The board clock's next second, read as it starts; 0 when it cannot be read or does not move. */
static long
rtc_next_second(void)
{
	long first = rtc_raw(), raw = first;
	uint64_t deadline;
	clock_interval_to_deadline(1500, kMillisecondScale, &deadline);
	while (raw > 0 && raw == first && mach_absolute_time() < deadline) {
		IOSleep(5);
		raw = rtc_raw();
	}
	return raw > 0 && raw != first ? raw : 0;
}

bool
rpi_rtc_anchor(void)
{
	long raw = rtc_next_second();
	if (raw == 0) {
		return false;
	}
	clock_sec_t secs;
	clock_usec_t usecs;
	clock_get_calendar_microtime(&secs, &usecs);
	rtc_offset_us = (int64_t)secs * USEC_PER_SEC + usecs - (int64_t)raw * USEC_PER_SEC;
	rtc_anchored = true;
	return true;
}

void
RPiPlatformExpert::getUTCTimeOfDay(clock_sec_t *secs, clock_nsec_t *nsecs)
{
	if (rtc_fn == NULL) {
		super::getUTCTimeOfDay(secs, nsecs);
		return;
	}
	long raw = rtc_anchored ? rtc_next_second() : 0;
	int64_t t = raw > 0 ? (int64_t)raw * USEC_PER_SEC + rtc_offset_us : 0;
	*secs = t > 0 ? (clock_sec_t)(t / USEC_PER_SEC) : 0;
	*nsecs = t > 0 ? (clock_nsec_t)(t % USEC_PER_SEC) * NSEC_PER_USEC : 0;
}

long
RPiPlatformExpert::getGMTTimeOfDay(void)
{
	if (rtc_fn != NULL) {
		long raw = rtc_raw();
		return raw > 0 && rtc_anchored ? (long)(((int64_t)raw * USEC_PER_SEC + rtc_offset_us) / USEC_PER_SEC) : 0;
	}
	if (!hasRTC) {
		return 0;
	}
	IOService *mbox = waitForMatchingService(nameMatching("brcm,bcm2835-mbox"), 5ULL * kSecondScale);
	OSSafeReleaseNULL(mbox);
	uint32_t data[2] = { RTC_TIME, 0 };
	if (RPiFirmwareProperty(FW_GET_RTC_REG, data, sizeof(data)) != kIOReturnSuccess) {
		IOLog("RPiPlatformExpert: the firmware RTC does not answer\n");
		return 0;
	}
	IOLog("RPiPlatformExpert: RTC time %u\n", data[1]);
	return (long)data[1];
}

void
RPiPlatformExpert::setGMTTimeOfDay(long secs)
{
	if (hasRTC && secs > 0) {
		uint32_t data[2] = { RTC_TIME, (uint32_t)secs };
		RPiFirmwareProperty(FW_SET_RTC_REG, data, sizeof(data));
	}
}

const char *
RPiPlatformExpert::deleteList(void)
{
	return "('packages')";
}

const char *
RPiPlatformExpert::excludeList(void)
{
	return "('chosen', 'memory', 'options', 'cpus', 'defaults', 'aliases')";
}

/*
 * A halt sets the watchdog's halt count, then calls the board's power-off,
 * if a driver registered one and no panic has begun, then PSCI SYSTEM_OFF.
 * By then every driver has had its shutdown notices and the power tree is
 * quiet.
 */
int
RPiPlatformExpert::haltRestart(unsigned int type)
{
	if (type == kPEHaltCPU || type == kPEUPSDelayHaltCPU) {
		rpi_watchdog_halt();
		if (!os_atomic_load(&panic_began, relaxed) && power_off_lock != NULL) {
#if CONFIG_H700
			if (IOLockTryLock(power_off_lock)) {
				if (power_off_fn != NULL) { power_off_fn(power_off_arg); }
				IOLockUnlock(power_off_lock);
			} else { IOLog("H700: late power-off hook busy, continuing\n"); }
#else
			IOLockLock(power_off_lock);
			if (power_off_fn != NULL) {
				power_off_fn(power_off_arg);
			}
			IOLockUnlock(power_off_lock);
#endif
		}
	} else if (type == kPEPanicBegin) {
		os_atomic_store(&panic_began, true, relaxed);
		rpi_watchdog_panic();
	}
#if CONFIG_H700
	if (type == kPERestartCPU) { rpi_watchdog_restart(); }
	if (type == kPEPanicRestartCPU || type == kPEPanicRestartCPUNoCallouts) { rpi_watchdog_panic_restart(); }
#endif
#if SM8250
	if (type == kPERestartCPU || type == kPEHaltCPU || type == kPEUPSDelayHaltCPU) {
		QcomVibratorOff();
		QcomDumpOffAgain();
	} else if (type == kPEPanicBegin) {
		QcomVibratorOff();
	}
#endif
#if PANIC_REGION_TWICE
	if (type == kPEPanicRestartCPU || type == kPEPanicRestartCPUNoCallouts) {
		PE_store_panic_twice();
	}
#endif
	if (!psci_ready) {
		return super::haltRestart(type);
	}

	switch (type) {
	case kPEHaltCPU:
	case kPEUPSDelayHaltCPU:
		rpi_psci_call(PSCI_0_2_FN_SYSTEM_OFF, 0, 0, 0);
		break;
	case kPERestartCPU:
	case kPEPanicRestartCPU:
	case kPEPanicRestartCPUNoCallouts:
		rpi_psci_call(PSCI_0_2_FN_SYSTEM_RESET, 0, 0, 0);
		break;
	default:
		return super::haltRestart(type);
	}
	return -1;
}

#pragma mark RPiIO

#undef super
#define super IOService
OSDefineMetaClassAndStructors(RPiIO, IOService);

static bool
dt_node_disabled(IORegistryEntry *entry)
{
	OSData *status = OSDynamicCast(OSData, entry->getProperty("status"));
	if (status == NULL) {
		return false;
	}
	const char *s = (const char *)status->getBytesNoCopy();
	size_t len = strnlen(s, status->getLength());
	return !((len == 4 && !strncmp(s, "okay", 4)) || (len == 2 && !strncmp(s, "ok", 2)));
}

bool
RPiIO::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}

	RPiPublishDTChildren(this, provider);
	registerService();
	return true;
}

void
RPiPublishDTChildren(IOService *parent, IORegistryEntry *dtNode)
{
	OSIterator *iter = IODTFindMatchingEntries(dtNode, kIODTExclusive, NULL);
	if (iter) {
		IORegistryEntry *entry;
		while ((entry = OSDynamicCast(IORegistryEntry, iter->getNextObject()))) {
			if (dt_node_disabled(entry)) {
				continue;
			}
			RPiIODevice *nub = OSTypeAlloc(RPiIODevice);
			if (!nub) {
				continue;
			}
			if (nub->init(entry, gIODTPlane)) {
				nub->attach(parent);
				bool mbox = IODTMatchNubWithKeys(nub, "'brcm,bcm2835-mbox'");
				bool pm = IODTMatchNubWithKeys(nub, "('brcm,bcm2835-pm-wdt', 'brcm,bcm2711-pm', 'brcm,bcm2712-pm', 'snps,dw-wdt', 'allwinner,sun50i-h616-wdt', 'allwinner,sun6i-a31-wdt')");
#if SM8250
				pm = pm || IODTMatchNubWithKeys(nub, PIE_QCOM_WATCHDOGS);
#endif
#ifdef PIE_WATCHDOG_NAMES
				pm = pm || IODTMatchNubWithKeys(nub, PIE_WATCHDOG_NAMES);
#endif
				if (mbox || pm) {
					nub->getResources();
				}
				nub->registerService();
				if (mbox) {
					RPiIO::logFirmware();
				}
				if (pm) {
					rpi_watchdog_early_start(nub);
				}
			}
			nub->release();
		}
		iter->release();
	}
}

void
RPiIO::logFirmware(void)
{
	uint32_t fw = 0, board = 0;
	if (RPiFirmwareProperty(0x00000001, &fw, sizeof(fw)) == kIOReturnSuccess &&
	    RPiFirmwareProperty(0x00010002, &board, sizeof(board)) == kIOReturnSuccess) {
		IOLog("RPi: firmware revision %u, board revision 0x%x\n", fw, board);
	}
}

#pragma mark RPiIODevice

#undef super
#define super IOPlatformDevice
OSDefineMetaClassAndStructors(RPiIODevice, IOPlatformDevice);

bool
RPiIODevice::compareName(OSString *name, OSString **matched) const
{
	return IODTCompareNubName(this, name, matched) ||
	       IOService::compareName(name, matched);
}

IOReturn
RPiIODevice::getResources(void)
{
	if (!getDeviceMemory()) {
		IODTResolveAddressing(this, "reg", NULL);
	}
	return kIOReturnSuccess;
}

#pragma mark Device tree

OSArray *
RPiDTFindCompatible(const char *compat)
{
	OSString *key = OSString::withCString(compat);
	IORegistryIterator *iter = IORegistryIterator::iterateOver(IORegistryEntry::getRegistryRoot(), gIODTPlane,
	    kIORegistryIterateRecursively);
	OSArray *found = NULL;
	if (key != NULL && iter != NULL) {
		do {
			OSSafeReleaseNULL(found);
			found = OSArray::withCapacity(2);
			iter->reset();
			IORegistryEntry *entry;
			while (found != NULL && (entry = iter->getNextObject()) != NULL) {
				if (IODTCompareNubName(entry, key, NULL)) {
					found->setObject(entry);
				}
			}
		} while (found != NULL && !iter->isValid());
	}
	OSSafeReleaseNULL(iter);
	OSSafeReleaseNULL(key);
	if (found != NULL && found->getCount() == 0) {
		OSSafeReleaseNULL(found);
	}
	return found;
}

/*
 * line of a GPIO controller's node, recorded as the kernel's in the
 * node's IOGPIOReservedLines, line number to consumer, beside the lines
 * already there. One lock for all callers, which start on different
 * threads.
 */
void
RPiReserveGPIOLine(IORegistryEntry *node, unsigned line, const char *consumer)
{
	static IOLock *lock;
	if (lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (l == NULL || !OSCompareAndSwapPtr(NULL, l, &lock)) {
			if (l != NULL) {
				IOLockFree(l);
			}
		}
	}
	if (lock == NULL) {
		return;
	}
	char key[12];
	snprintf(key, sizeof(key), "%u", line);
	IOLockLock(lock);
	OSDictionary *old = OSDynamicCast(OSDictionary, node->getProperty("IOGPIOReservedLines"));
	OSDictionary *lines = old != NULL ? OSDictionary::withDictionary(old) : OSDictionary::withCapacity(1);
	OSString *who = OSString::withCString(consumer);
	if (lines != NULL && who != NULL) {
		lines->setObject(key, who);
		node->setProperty("IOGPIOReservedLines", lines);
	}
	OSSafeReleaseNULL(who);
	OSSafeReleaseNULL(lines);
	IOLockUnlock(lock);
}

void
RPiGPIOUpdate(volatile uint32_t *reg, uint32_t clear, uint32_t set)
{
	IOInterruptState is = IOSimpleLockLockDisableInterrupt(rpi_gpio_lock);
	*reg = (*reg & ~clear) | set;
	IOSimpleLockUnlockEnableInterrupt(rpi_gpio_lock, is);
}

#pragma mark DMA addresses

bool
RPiDMAAddress(IORegistryEntry *device, uint64_t pa, uint64_t *bus)
{
	OSData *ranges = device != NULL ? OSDynamicCast(OSData, device->getProperty("pieboot,dma-ranges")) : NULL;
	if (ranges == NULL || ranges->getLength() < 3 * sizeof(uint64_t)) {
		*bus = pa;
		return true;
	}
	const uint64_t *r = (const uint64_t *)ranges->getBytesNoCopy();
	for (unsigned i = 0; i + 3 <= ranges->getLength() / sizeof(uint64_t); i += 3) {
		uint64_t cpu = r[i], base = r[i + 1], size = r[i + 2];
		if (pa >= cpu && pa - cpu < size) {
			*bus = base + (pa - cpu);
			return true;
		}
	}
	return false;
}

bool
RPiCPUAddress(IORegistryEntry *device, uint64_t bus, uint64_t *pa)
{
	OSData *ranges = device != NULL ? OSDynamicCast(OSData, device->getProperty("pieboot,dma-ranges")) : NULL;
	if (ranges == NULL || ranges->getLength() < 3 * sizeof(uint64_t)) {
		*pa = bus;
		return true;
	}
	const uint64_t *r = (const uint64_t *)ranges->getBytesNoCopy();
	for (unsigned i = 0; i + 3 <= ranges->getLength() / sizeof(uint64_t); i += 3) {
		uint64_t cpu = r[i], base = r[i + 1], size = r[i + 2];
		if (bus >= base && bus - base < size) {
			*pa = cpu + (bus - base);
			return true;
		}
	}
	return false;
}

#pragma mark Firmware mailbox

enum {
	MBOX_READ = 0x00, MBOX_STATUS0 = 0x18, MBOX_WRITE = 0x20, MBOX_STATUS1 = 0x38,
	MBOX_FULL = 0x80000000, MBOX_EMPTY = 0x40000000, MBOX_CH_PROPERTY = 8,
	MBOX_RESPONSE_OK = 0x80000000,
	MBOX_GET_CLOCK_RATE = 0x00030002, MBOX_GET_MAX_CLOCK_RATE = 0x00030004,
	MBOX_GET_MIN_CLOCK_RATE = 0x00030007, MBOX_GET_CLOCK_MEASURED = 0x00030047,
	MBOX_SET_CLOCK_RATE = 0x00038002,
};

static void
logRejectedProperty(uint32_t tag, uint32_t status, uint32_t reply)
{
	static uint32_t logged[64];
	static unsigned count;
	for (unsigned i = 0; i < count; ++i) {
		if (logged[i] == tag) { return; }
	}
	if (count < sizeof(logged) / sizeof(logged[0])) {
		logged[count++] = tag;
		IOLog("RPiPlatformExpert: rejected tag 0x%x msg[1] 0x%x msg[4] 0x%x\n", tag, status, reply);
	}
}

static IOReturn
firmwareProperty(uint32_t tag, void *data, uint32_t length, uint32_t minimum,
    bool *answered, uint32_t *responseLength)
{
	static IOLock *lock;
	static IOMemoryMap *regsMap;
	static IOBufferMemoryDescriptor *msgMem;
	static uint32_t msgBus;

	if (answered != NULL) { *answered = false; }
	if (responseLength != NULL) { *responseLength = 0; }
	if (length > 1024 || minimum > length || (length != 0 && data == NULL)) {
		return kIOReturnBadArgument;
	}
	if (lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (l == NULL || !OSCompareAndSwapPtr(NULL, l, &lock)) {
			if (l != NULL) {
				IOLockFree(l);
			}
		}
	}
	if (lock == NULL) {
		return kIOReturnNoMemory;
	}
	IOLockLock(lock);
	if (regsMap == NULL) {
		IOService *mbox = IOService::copyMatchingService(IOService::nameMatching("brcm,bcm2835-mbox"));
		if (msgMem == NULL) {
			msgMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
			    kIODirectionInOut | kIOMemoryPhysicallyContiguous, 4096, 0x3ffff000ULL);
		}
		uint64_t bus = 0;
		if (mbox != NULL && msgMem != NULL &&
		    RPiDMAAddress(mbox, msgMem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &bus) &&
		    bus < (1ULL << 32)) {
			mbox->getResources();
			regsMap = mbox->mapDeviceMemoryWithIndex(0);
			msgBus = (uint32_t)bus;
		}
		OSSafeReleaseNULL(mbox);
	}
	if (regsMap == NULL || msgMem == NULL) {
		IOLockUnlock(lock);
		return kIOReturnNotFound;
	}
	uintptr_t regs = (uintptr_t)regsMap->getVirtualAddress();
	uint32_t *msg = (uint32_t *)msgMem->getBytesNoCopy();
	uint32_t words = (length + 3) / 4;
	uint32_t total = 6 + words;
	bzero(msg, total * 4);
	msg[0] = total * 4;
	msg[1] = 0;
	msg[2] = tag;
	msg[3] = words * 4;
	msg[4] = length;
	if (length != 0) { bcopy(data, &msg[5], length); }
	msg[5 + words] = 0;
	msgMem->performOperation(kIOMemoryIncoherentIOFlush, 0, total * 4);

	uint32_t word = msgBus | MBOX_CH_PROPERTY;
	IOReturn ret = kIOReturnTimeout;
	for (int i = 0; i < 100000 && (*(volatile uint32_t *)(regs + MBOX_STATUS1) & MBOX_FULL); i++) {
		IODelay(10);
	}
	*(volatile uint32_t *)(regs + MBOX_WRITE) = word;
	for (int i = 0; i < 100000; i++) {
		if (*(volatile uint32_t *)(regs + MBOX_STATUS0) & MBOX_EMPTY) {
			IODelay(10);
			continue;
		}
		if (*(volatile uint32_t *)(regs + MBOX_READ) == word) {
			msgMem->performOperation(kIOMemoryIncoherentIOFlush, 0, total * 4);
			bool rtc = tag == FW_GET_RTC_REG || tag == FW_SET_RTC_REG;
			uint32_t bytes = rtc ? length : (msg[4] & ~MBOX_RESPONSE_OK);
			bool clockRate = tag == MBOX_SET_CLOCK_RATE || tag == MBOX_GET_CLOCK_RATE ||
			    tag == MBOX_GET_MIN_CLOCK_RATE || tag == MBOX_GET_MAX_CLOCK_RATE ||
			    tag == MBOX_GET_CLOCK_MEASURED;
			if (msg[1] != MBOX_RESPONSE_OK) {
				ret = kIOReturnError;
			} else if (msg[2] != tag || !(msg[4] & MBOX_RESPONSE_OK) ||
			    bytes < minimum || bytes > length ||
			    (clockRate && (bytes < 2 * sizeof(uint32_t) || memcmp(data, &msg[5], sizeof(uint32_t)) != 0))) {
				ret = kIOReturnIOError;
			} else {
				if (bytes != 0) { bcopy(&msg[5], data, bytes); }
				if (answered != NULL) { *answered = true; }
				if (responseLength != NULL) { *responseLength = bytes; }
				ret = kIOReturnSuccess;
			}
			if (ret != kIOReturnSuccess) { logRejectedProperty(tag, msg[1], msg[4]); }
			break;
		}
	}
	IOLockUnlock(lock);
	return ret;
}

IOReturn
RPiFirmwarePropertyResponse(uint32_t tag, void *data, uint32_t length,
    bool *answered, uint32_t *responseLength)
{
	uint32_t minimum = length;
	if (tag == MBOX_SET_CLOCK_RATE && length == 3 * sizeof(uint32_t)) {
		minimum = 2 * sizeof(uint32_t);
	}
	return firmwareProperty(tag, data, length, minimum, answered, responseLength);
}

IOReturn
RPiFirmwareProperty(uint32_t tag, void *data, uint32_t length)
{
	return RPiFirmwarePropertyResponse(tag, data, length, NULL, NULL);
}

IOReturn
RPiFirmwarePropertySized(uint32_t tag, void *data, uint32_t length, uint32_t minimum)
{
	return firmwareProperty(tag, data, length, minimum, NULL, NULL);
}
