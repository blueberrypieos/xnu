/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_RPI_PLATFORM_H
#define _IOKIT_RPI_PLATFORM_H

#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOInterruptController.h>
#include <IOKit/IOPMGR.h>

#include "../../pie/rpi.h"

/* Records line of a GPIO controller's node as the kernel's, for piegpio. */
void RPiReserveGPIOLine(IORegistryEntry *node, unsigned line, const char *consumer);

class RPiPlatformExpert : public IODTPlatformExpert
{
	OSDeclareDefaultStructors(RPiPlatformExpert);

	bool hasRTC;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual bool configure(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual long getGMTTimeOfDay(void) APPLE_KEXT_OVERRIDE;
	virtual void getUTCTimeOfDay(clock_sec_t *secs, clock_nsec_t *nsecs) APPLE_KEXT_OVERRIDE;
	virtual void setGMTTimeOfDay(long secs) APPLE_KEXT_OVERRIDE;
	virtual const char *deleteList(void) APPLE_KEXT_OVERRIDE;
	virtual const char *excludeList(void) APPLE_KEXT_OVERRIDE;
	virtual int haltRestart(unsigned int type) APPLE_KEXT_OVERRIDE;
};

class RPiIO : public IOService
{
	OSDeclareDefaultStructors(RPiIO);

public:
	static void logFirmware(void);

	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

class RPiIODevice : public IOPlatformDevice
{
	OSDeclareDefaultStructors(RPiIODevice);

public:
	virtual bool compareName(OSString *name, OSString **matched = NULL) const APPLE_KEXT_OVERRIDE;
	virtual IOReturn getResources(void) APPLE_KEXT_OVERRIDE;
};

class RPiPCIe;
class RPiPCIDevice : public IOService
{
	OSDeclareDefaultStructors(RPiPCIDevice);

public:
	RPiPCIe *pcie;
	uint32_t location;

	uint32_t configRead32(uint16_t offset);
	void configWrite32(uint16_t offset, uint32_t value);
	uint16_t configRead16(uint16_t offset);
	void configWrite16(uint16_t offset, uint16_t value);
	uint8_t findCapability(uint8_t capID);
	int barIndex(unsigned bar);
};

class RPiMIP : public IOService
{
	OSDeclareDefaultStructors(RPiMIP);

	IOMemoryMap *regsMap;
	IOLock *lock;
	uint64_t doorbellAddress;
	uint32_t spiBase;
	uint32_t count;
	uint64_t used;
	const OSSymbol *gicName;
	const OSSymbol *owner[64];
	bool started;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual bool serializeProperties(OSSerialize *s) const APPLE_KEXT_OVERRIDE;

	int allocate(unsigned n);
	uint64_t doorbell(void) const { return doorbellAddress; }
	uint32_t gicInterrupt(unsigned v) const { return 32 + spiBase + v; }
	const OSSymbol *gicControllerName(void) const { return gicName; }
};

void RPiPublishDTChildren(IOService *parent, IORegistryEntry *dtNode);

class RPiL2InterruptController : public IOInterruptController
{
	OSDeclareDefaultStructors(RPiL2InterruptController);

	IOMemoryMap *regsMap;
	volatile uint32_t *regs;
	bool levelType;
	uint32_t maskStatus, maskSet, maskClear, clear;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	virtual IOReturn registerInterrupt(IOService *nub, int source, void *target,
	    IOInterruptHandler handler, void *refCon) APPLE_KEXT_OVERRIDE;
	virtual IOInterruptAction getInterruptHandlerAddress(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn handleInterrupt(void *refCon, IOService *nub, int source) APPLE_KEXT_OVERRIDE;

	virtual bool vectorCanBeShared(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual int getVectorType(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void disableVectorHard(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void enableVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
};

class RPiGICInterruptController : public IOInterruptController
{
	OSDeclareDefaultStructors(RPiGICInterruptController);

	uint32_t numVectors;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	virtual IOInterruptAction getInterruptHandlerAddress(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn handleInterrupt(void *refCon, IOService *nub, int source) APPLE_KEXT_OVERRIDE;

	virtual bool vectorCanBeShared(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual int getVectorType(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void disableVectorHard(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void enableVector(IOInterruptVectorNumber vectorNumber, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
};

class RPiPSCIPMGR : public IOPMGR
{
	OSDeclareDefaultStructors(RPiPSCIPMGR);

	uint64_t secondaryEntry;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	virtual void enableCPUCore(unsigned int cpu_id, uint64_t entry_pa) APPLE_KEXT_OVERRIDE;
	virtual void disableCPUCore(unsigned int cpu_id) APPLE_KEXT_OVERRIDE;
	virtual void enableCPUCluster(unsigned int cluster_id) APPLE_KEXT_OVERRIDE;
	virtual void disableCPUCluster(unsigned int cluster_id) APPLE_KEXT_OVERRIDE;
	virtual void initCPUIdle(ml_processor_info_t *info) APPLE_KEXT_OVERRIDE;
	virtual void enterCPUIdle(UInt64 *newIdleTimeoutTicks) APPLE_KEXT_OVERRIDE;
	virtual void exitCPUIdle(UInt64 *newIdleTimeoutTicks) APPLE_KEXT_OVERRIDE;
	virtual void updateCPUIdle(UInt64 *newIdleTimeoutTicks) APPLE_KEXT_OVERRIDE;
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3,
	    void *p4) APPLE_KEXT_OVERRIDE;
};

#define PSCI_0_2_FN_PSCI_VERSION        0x84000000u
#define PSCI_0_2_FN_CPU_OFF             0x84000002u
#define PSCI_0_2_FN64_CPU_ON            0xc4000003u
#define PSCI_0_2_FN_SYSTEM_OFF          0x84000008u
#define PSCI_0_2_FN_SYSTEM_RESET        0x84000009u
#define PSCI_0_2_FN64_AFFINITY_INFO     0xc4000004u
#define PSCI_1_0_FN_PSCI_FEATURES       0x8400000au
#define PSCI_1_0_FN64_SYSTEM_SUSPEND    0xc400000eu

#define PSCI_RET_SUCCESS                0
#define PSCI_RET_NOT_SUPPORTED          (-1)
#define PSCI_RET_ALREADY_ON             (-4)
#define PSCI_AFFINITY_OFF               1

bool rpi_psci_init(void);
int64_t rpi_psci_call(uint64_t fn, uint64_t arg0, uint64_t arg1, uint64_t arg2);

void rpi_watchdog_early_start(IOService *nub);
void rpi_watchdog_halt(void);
void rpi_watchdog_restart(void);
void rpi_watchdog_panic(void);
void rpi_watchdog_panic_restart(void);

/*
 * The board's power-off at a halt: the platform expert calls fn(arg) last,
 * after rpi_watchdog_halt and before PSCI SYSTEM_OFF, and never once a
 * panic has begun. fn returns only while the board is still on. A NULL fn
 * unregisters, and waits for a call in progress. False before the
 * platform expert has started.
 */
bool rpi_set_power_off(bool (*fn)(void *arg), void *arg);
/*
 * A board clock for the time of day: fn returns its seconds, 0 when it
 * cannot be read. rpi_rtc_anchor takes the offset from it to the calendar
 * at the start of one of its seconds. After a suspend the time is read at
 * the start of a second too, and the calendar moves on by the time the
 * clock ran.
 */
bool rpi_set_rtc(long (*fn)(void *arg), void *arg);
bool rpi_rtc_anchor(void);
/*
 * Drivers' work around a suspend, in thread context: fn(arg, true) before
 * it, lowest order first, and fn(arg, false) after the wake, highest first.
 * rpi_suspend_hooks says whether every hook did its part. When one fails
 * before a suspend, it and those before it are called with false at once.
 */
bool rpi_add_suspend_hook(int order, bool (*fn)(void *arg, bool entering), void *arg);
void rpi_remove_suspend_hook(bool (*fn)(void *arg, bool entering), void *arg);
bool rpi_suspend_hooks(bool entering);
/*
 * A wake source fired after its driver's hook ran: the system does not
 * sleep, and the wake hooks run at once. Any context.
 */
void rpi_suspend_wake(void);

#endif
