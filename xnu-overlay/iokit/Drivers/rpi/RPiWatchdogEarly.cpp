/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <os/atomic_private.h>

#include "RPiPlatform.h"
#include "../../pie/watchdog.h"
#include "../../pie/trial_boot.h"
#include <pexpert/arm64/board_config.h>
#if SM8250
#include "../qcom/QcomDump.h"
#endif
#if MT8189
#include "../../pie/mtk_watchdog.h"
#endif

extern "C" {
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <pexpert/pexpert.h>
}

enum {
	PM_PASSWORD = 0x5a000000, PM_PASSWORD_MASK = 0xff000000,
	PM_RSTC = 0x1c, PM_RSTC_WRCFG = 0x30, PM_RSTC_WRCFG_FULL_RESET = 0x20, PM_RSTC_RESET = 0x102,
	PM_WDOG = 0x24, PM_WDOG_TIME = 0xfffff,
	PM_REGS_SIZE = 0x28,
	DW_CR = 0x00, DW_CR_EN = 0x01, DW_CR_RMOD = 0x02, DW_TORR = 0x04, DW_CRR = 0x0c, DW_CRR_RESTART = 0x76,
	DW_REGS_SIZE = 0x18,
	DW_TOP = 13, DW_TOP_HALT = 15,
	SUN_CTRL = 0x10, SUN_CFG = 0x14, SUN_MODE = 0x18, SUN_REGS_SIZE = 0x1c,
	SUN_RELOAD = (0xa57U << 1) | 1U, SUN_ENABLE = 1U, SUN_16S = 11U << 4,
	FW_GET_FIRMWARE_REVISION = 0x00000001,
	FW_VIDEOCORE_SINCE = 1546300800,
};

#define kTimeoutS       15
#define kPetMs          1000
#define kFirmwareTries  30
#define kBootMinS       60
#define kBootMaxS       86400

enum Owner { kOwnerUndecided, kOwnerNone, kOwnerKernel, kOwnerKext };
enum TrialState { kTrialOpen, kTrialSelected, kTrialDenied };

static IOService *sNub;
static IOLock *sLock;
static thread_call_t sCall;
static IOMemoryMap *sMap;
static volatile uint32_t *sRegs;
static Owner sOwner = kOwnerUndecided;
static bool sMayArm;
static unsigned sTries;
static bool sStopped;
static uint32_t sBootS;
static uint64_t sBootDeadline;
static bool sDW;
static bool sSun6i;
#if MT8189
static bool sMTK;
#endif
static bool sTrial;
static bool sKextArmed;
static int sTrialState = kTrialOpen;

static void
wr(unsigned off, uint32_t v)
{
	sRegs[off / 4] = PM_PASSWORD | v;
}

static bool
hardwareArmed(void)
{
#if MT8189
	if (sMTK) {
		return mtk_watchdog_on(sRegs);
	}
#endif
	if (sSun6i) {
		return (sRegs[SUN_MODE / 4] & SUN_ENABLE) != 0;
	}
	if (sDW) {
		return sRegs[DW_CR / 4] & DW_CR_EN;
	}
	return (sRegs[PM_RSTC / 4] & PM_RSTC_WRCFG) == PM_RSTC_WRCFG_FULL_RESET;
}

/*
 * A DesignWare watchdog counts 2^(16 + TOP) cycles of its clock, 24 MHz on
 * the RK3566: TOP 13 is 22 s. Its count's end resets the board at once,
 * not after an interrupt and a second count.
 */
static void
dwSet(uint32_t top)
{
	sRegs[DW_TORR / 4] = (top << 4) | top;
	uint32_t cr = sRegs[DW_CR / 4];
	if ((cr & (DW_CR_EN | DW_CR_RMOD)) != DW_CR_EN) {
		sRegs[DW_CR / 4] = (cr & ~DW_CR_RMOD) | DW_CR_EN;
	}
	sRegs[DW_CRR / 4] = DW_CRR_RESTART;
}

static void
setCount(void)
{
#if MT8189
	if (sMTK) {
		mtk_watchdog_set(sRegs, kTimeoutS);
		return;
	}
#endif
	if (sSun6i) {
		sRegs[SUN_CFG / 4] = (sRegs[SUN_CFG / 4] & ~3U) | 1U;
		sRegs[SUN_MODE / 4] = (sRegs[SUN_MODE / 4] & ~0xf0U) | SUN_16S | SUN_ENABLE;
		sRegs[SUN_CTRL / 4] = SUN_RELOAD;
		return;
	}
	if (sDW) {
		dwSet(DW_TOP);
		return;
	}
	wr(PM_WDOG, (kTimeoutS << 16) & PM_WDOG_TIME);
	wr(PM_RSTC, (sRegs[PM_RSTC / 4] & ~(PM_PASSWORD_MASK | PM_RSTC_WRCFG)) | PM_RSTC_WRCFG_FULL_RESET);
}

static uint32_t
periodS(void)
{
	return sSun6i ? 16U : sDW ? (uint32_t)((1ULL << (16 + DW_TOP)) / 24000000ULL) : kTimeoutS;
}

static void
setOwner(Owner owner)
{
	sOwner = owner;
	sKextArmed = false;
	sNub->setProperty("WatchdogOwner", owner == kOwnerKernel ? "kernel" : owner == kOwnerKext ? "kext" : "none");
}

/* Under sLock, or before it is published. */
static void
dropTrial(const char *why)
{
	if (sTrial) {
		IOLog("RPiWatchdog: protected trial denied, %s; the normal root boots\n", why);
	}
	sTrial = false;
	sBootDeadline = 0;
	sBootS = 0;
}

static bool
denyTrial(const char *why)
{
	int open = kTrialOpen;
	if (os_atomic_cmpxchgv(&sTrialState, open, kTrialDenied, &open, seq_cst) || open == kTrialDenied) {
		dropTrial(why);
		return true;
	}
	return false;
}

#if MT8189
static bool
decideMTK(void)
{
	uint32_t bootArg = 1;
	PE_parse_boot_argn("pie_watchdog", &bootArg, sizeof(bootArg));
	if (bootArg == 0) {
		mtk_watchdog_off(sRegs);
		IOLog("RPiWatchdog: pie_watchdog=0; the kernel does not arm it\n");
		return true;
	}
	setCount();
	sMayArm = mtk_watchdog_resets(sRegs);
	if (!sMayArm) {
		uint32_t mode = sRegs[MTK_WDT_MODE / 4];
		mtk_watchdog_off(sRegs);
		IOLog("RPiWatchdog: bad mode 0x%08x, %s\n", mode, hardwareArmed() ? "still on" : "disabled");
	}
	return true;
}
#endif

static bool
decide(void)
{
#if SM8250
	if (IODTMatchNubWithKeys(sNub, PIE_QCOM_WATCHDOGS)) {
		return true;
	}
#endif
	if (sMap == NULL) {
		sMap = sNub->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
		if (sMap == NULL || sMap->getLength() < (sSun6i ? SUN_REGS_SIZE : sDW ? DW_REGS_SIZE : PM_REGS_SIZE) ||
		    (sSun6i && sMap->getPhysicalAddress() != 0x030090a0)) {
			OSSafeReleaseNULL(sMap);
			if (sSun6i && sTries == 0) {
				IOLog("H700: early watchdog refuses register map\n");
			}
			if (++sTries < kFirmwareTries) {
				return false;
			}
			IOLog("RPiWatchdog: cannot map the PM block; the kernel does not arm it\n");
			return true;
		}
		os_atomic_store(&sRegs, (volatile uint32_t *)sMap->getVirtualAddress(), release);
	}
	/* One the boot loader armed, pieboot's fallback boot, must not run out while this waits. */
	if (hardwareArmed()) {
		setCount();
	}
#if MT8189
	if (sMTK) {
		return decideMTK();
	}
#endif
	if (sSun6i) {
		uint32_t bootArg = 1;
		PE_parse_boot_argn("pie_watchdog", &bootArg, sizeof(bootArg));
		if (bootArg == 0) {
			sRegs[SUN_MODE / 4] &= ~SUN_ENABLE;
			IOLog("H700: early watchdog disabled by boot arg\n");
			return true;
		}
		sMayArm = true;
		return true;
	}
	if (sDW) {
		uint32_t bootArg = 1;
		PE_parse_boot_argn("pie_watchdog", &bootArg, sizeof(bootArg));
		if (bootArg == 0 && !hardwareArmed()) {
			IOLog("RPiWatchdog: pie_watchdog=0; the kernel does not arm it\n");
			return true;
		}
		if (bootArg == 0) {
			IOLog("RPiWatchdog: pie_watchdog=0, but this watchdog cannot be disarmed once armed\n");
		}
		sMayArm = true;
		return true;
	}
	uint32_t revision = 0;
	IOReturn ret = RPiFirmwareProperty(FW_GET_FIRMWARE_REVISION, &revision, sizeof(revision));
	if (ret == kIOReturnNotFound && ++sTries < kFirmwareTries) {
		return false;
	}
	if (ret != kIOReturnSuccess || revision < FW_VIDEOCORE_SINCE) {
		if (!hardwareArmed()) {
			IOLog("RPiWatchdog: firmware revision %u is not the VideoCore's (QEMU's: 346337, whose model "
			    "resets at once when armed); the kernel does not arm it\n", revision);
			return true;
		}
		IOLog("RPiWatchdog: firmware revision check failed (0x%x, %u), but the boot loader armed it\n", ret, revision);
	}
	uint32_t bootArg = 1;
	PE_parse_boot_argn("pie_watchdog", &bootArg, sizeof(bootArg));
	if (bootArg == 0) {
		if (hardwareArmed()) {
			wr(PM_RSTC, PM_RSTC_RESET);
			IOLog("RPiWatchdog: pie_watchdog=0; found armed, disarmed\n");
		} else {
			IOLog("RPiWatchdog: pie_watchdog=0; the kernel does not arm it\n");
		}
		return true;
	}
	sMayArm = true;
	return true;
}

static void
tick(thread_call_param_t, thread_call_param_t)
{
	IOLockLock(sLock);
	if (os_atomic_load(&sStopped, relaxed)) {
		IOLockUnlock(sLock);
		return;
	}
	if (sBootDeadline != 0 && (sTrial || sOwner != kOwnerKext) && mach_absolute_time() >= sBootDeadline) {
		if (sTrial) panic("RPiWatchdog: protected trial expired after %u s", sBootS);
		panic("RPiWatchdog: no check-in from user space within %u s of boot (pie_watchdog_boot)", sBootS);
	}
	if (sOwner == kOwnerUndecided) {
		if (!decide()) {
			uint64_t deadline;
			clock_interval_to_deadline(kPetMs, kMillisecondScale, &deadline);
			thread_call_enter_delayed(sCall, deadline);
			IOLockUnlock(sLock);
			return;
		}
		if (sTrial && !sMayArm && !denyTrial("no hardware watchdog")) {
			panic("RPiWatchdog: protected trial has no hardware watchdog");
		}
		bool pet = sMayArm;
#if MT8189
		if (sMTK && sRegs != NULL && hardwareArmed()) {
			pet = true;
		}
#endif
		if (pet) {
			setCount();
			if (sSun6i) {
				if (sBootS != 0) { IOLog("H700: early watchdog %u s, boot deadline %u s\n", periodS(), sBootS); }
				else { IOLog("H700: early watchdog armed %u s\n", periodS()); }
			} else {
				IOLog("RPiWatchdog: armed by the kernel, %u s, set again every %u ms until PIEWatchdog "
				    "takes it\n", periodS(), kPetMs);
			}
			setOwner(kOwnerKernel);
		} else {
			setOwner(kOwnerNone);
		}
	} else if (sOwner == kOwnerKernel && !os_atomic_load(&sStopped, relaxed)) {
		setCount();
	}
	if ((sOwner == kOwnerKernel || (sBootDeadline != 0 && (sTrial || sOwner == kOwnerNone))) &&
	    !os_atomic_load(&sStopped, relaxed)) {
		uint64_t deadline;
		clock_interval_to_deadline(kPetMs, kMillisecondScale, &deadline);
		thread_call_enter_delayed(sCall, deadline);
	}
	IOLockUnlock(sLock);
}

void
rpi_watchdog_early_start(IOService *nub)
{
	if (!os_atomic_cmpxchg(&sNub, (IOService *)NULL, nub, acq_rel)) {
		return;
	}
	int trialMode = pie_boot_trial_mode(PE_boot_args());
	if (trialMode < 0) panic("RPiWatchdog: invalid pie_trial argument");
	sTrial = trialMode == 1 && os_atomic_load(&sTrialState, seq_cst) != kTrialDenied;
	if (sTrial && !pie_boot_trial_watchdog(PE_boot_args())) panic("RPiWatchdog: protected trial requires pie_watchdog=1 or none");
	nub->retain();
	sDW = IODTMatchNubWithKeys(nub, "'snps,dw-wdt'");
	sSun6i = IODTMatchNubWithKeys(nub, "('allwinner,sun50i-h616-wdt', 'allwinner,sun6i-a31-wdt')");
#if MT8189
	sMTK = IODTMatchNubWithKeys(nub, PIE_WATCHDOG_NAMES);
#endif
	IOLock *lock = IOLockAlloc();
	sCall = thread_call_allocate_with_priority(tick, NULL, THREAD_CALL_PRIORITY_KERNEL_HIGH);
	if (lock == NULL || sCall == NULL) {
		IOLog("RPiWatchdog: no lock or thread call; the kernel does not arm it\n");
		if (sTrial) {
			denyTrial("no lock or thread call");
		}
		return;
	}
	char arg[128];
	arg[0] = '\0';
	if (PE_parse_boot_arg_str("pie_watchdog_boot", arg, sizeof(arg))) {
		/* Digits only, saturating; anything else, or too long, gets the longest deadline. */
		uint64_t bootS = 0;
		bool digits = arg[0] != '\0' && strlen(arg) < sizeof(arg) - 1;
		for (const char *c = arg; *c != '\0'; c++) {
			if (*c < '0' || *c > '9') {
				digits = false;
				break;
			}
			bootS = bootS * 10 + (uint64_t)(*c - '0');
			if (bootS > kBootMaxS) {
				bootS = kBootMaxS;
			}
		}
		if (!digits) {
			IOLog("RPiWatchdog: pie_watchdog_boot=%s is not a number; %u s\n", arg, kBootMaxS);
			bootS = kBootMaxS;
		} else if (bootS != 0 && bootS < kBootMinS) {
			/* A bare pie_watchdog_boot reads as 1. */
			IOLog("RPiWatchdog: pie_watchdog_boot=%s is below %u; %u s\n", arg, kBootMinS, kBootMaxS);
			bootS = kBootMaxS;
		}
		sBootS = (uint32_t)bootS;
	}
	if (sTrial) {
		char root[PIE_BOOT_ROOT_MAX + 1], pool[PIE_BOOT_POOL_MAX + 1];
		if (pie_boot_arg_value(PE_boot_args(), "pie_root", root, sizeof(root)) != PIE_BOOT_ARG_PRESENT ||
		    !pie_boot_root_name(root, pool, sizeof(pool))) panic("RPiWatchdog: protected trial requires a valid pie_root");
		if (pie_boot_arg_value(PE_boot_args(), "pie_watchdog_boot", arg, sizeof(arg)) != PIE_BOOT_ARG_PRESENT ||
		    !pie_boot_trial_seconds(arg, &sBootS)) panic("RPiWatchdog: protected trial requires a deadline from 60 to 86400 s");
	}
	if (sBootS != 0) {
		/* From now, early in boot: after a reset the counter need not start at 0. */
		clock_interval_to_deadline(sBootS, kSecondScale, &sBootDeadline);
		if (!sSun6i) {
			IOLog(sTrial ? "RPiWatchdog: protected trial has an absolute deadline of %u s\n" :
			    "RPiWatchdog: pie_watchdog_boot: user space must check in within %u s of boot\n", sBootS);
		}
	}
	os_atomic_store(&sLock, lock, seq_cst);
	IOLockLock(lock);
	if (os_atomic_load(&sTrialState, seq_cst) == kTrialDenied) {
		dropTrial("ZFS chose the normal root");
	}
	IOLockUnlock(lock);
	thread_call_enter(sCall);
}

void
rpi_watchdog_halt(void)
{
	if (sLock != NULL) {
		IOLockLock(sLock);
	}
	os_atomic_store(&sStopped, true, relaxed);
	volatile uint32_t *regs = os_atomic_load(&sRegs, acquire);
#if MT8189
	if (regs != NULL && sMTK) {
		mtk_watchdog_off(regs);
		regs = NULL;
	}
#endif
	if (regs != NULL && sSun6i) {
		regs[SUN_MODE / 4] &= ~SUN_ENABLE;
	} else if (regs != NULL && sDW) {
		/* It cannot be disarmed: the longest count, 89 s, for the board to power off first. */
		if (hardwareArmed()) {
			dwSet(DW_TOP_HALT);
		}
	} else if (regs != NULL) {
		wr(PM_RSTC, PM_RSTC_RESET);
	}
	if (sLock != NULL) {
		IOLockUnlock(sLock);
	}
}

void
rpi_watchdog_restart(void)
{
	if (sLock != NULL) {
		IOLockLock(sLock);
	}
	os_atomic_store(&sStopped, true, relaxed);
	volatile uint32_t *regs = os_atomic_load(&sRegs, acquire);
	if (regs != NULL && sSun6i && (regs[SUN_MODE / 4] & SUN_ENABLE) != 0) {
		setCount();
	}
	if (sLock != NULL) {
		IOLockUnlock(sLock);
	}
}

void
rpi_watchdog_panic(void)
{
	os_atomic_store(&sStopped, true, relaxed);
	volatile uint32_t *regs = os_atomic_load(&sRegs, acquire);
	if (regs != NULL && hardwareArmed()) {
		setCount();
	}
}

void
rpi_watchdog_panic_restart(void)
{
	os_atomic_store(&sStopped, true, relaxed);
	volatile uint32_t *regs = os_atomic_load(&sRegs, acquire);
	if (regs != NULL && sSun6i) {
		regs[SUN_CFG / 4] = (regs[SUN_CFG / 4] & ~3U) | 1U;
		regs[SUN_MODE / 4] = (regs[SUN_MODE / 4] & ~0xf0U) | SUN_ENABLE;
		regs[SUN_CTRL / 4] = SUN_RELOAD;
	}
}

bool
pie_watchdog_trial(void)
{
	return os_atomic_load(&sLock, acquire) != NULL && sTrial;
}

int
pie_watchdog_trial_select(bool final)
{
	IOLock *lock = os_atomic_load(&sLock, seq_cst);
	if (lock != NULL) {
		IOLockLock(lock);
		bool armed = sTrial && sBootDeadline != 0 && !os_atomic_load(&sStopped, relaxed) &&
		    ((sOwner == kOwnerKernel && sMayArm && hardwareArmed()) || (sOwner == kOwnerKext && sKextArmed));
		int open = kTrialOpen;
		if (armed) {
			os_atomic_cmpxchg(&sTrialState, open, kTrialSelected, seq_cst);
		}
		IOLockUnlock(lock);
	}
	int state = os_atomic_load(&sTrialState, seq_cst);
	if (state == kTrialOpen && final) {
		int open = kTrialOpen;
		if (os_atomic_cmpxchg(&sTrialState, open, kTrialDenied, seq_cst)) {
			lock = os_atomic_load(&sLock, seq_cst);
			if (lock != NULL) {
				IOLockLock(lock);
				dropTrial("no armed watchdog");
				IOLockUnlock(lock);
			}
		}
		state = os_atomic_load(&sTrialState, seq_cst);
	}
	return state == kTrialSelected ? 1 : state == kTrialDenied ? 0 : -1;
}

void
pie_watchdog_kext_armed(bool armed)
{
	IOLock *lock = os_atomic_load(&sLock, acquire);
	if (lock == NULL) {
		return;
	}
	IOLockLock(lock);
	if (sOwner == kOwnerKext) {
		sKextArmed = armed;
	}
	IOLockUnlock(lock);
}

bool
pie_watchdog_takeover(void)
{
	if (sLock == NULL || sCall == NULL) {
		return false;
	}
	IOLockLock(sLock);
	bool had = sOwner == kOwnerKernel;
	setOwner(kOwnerKext);
	IOLockUnlock(sLock);
	thread_call_cancel_wait(sCall);
	IOLockLock(sLock);
	if (sTrial && sBootDeadline != 0 && !os_atomic_load(&sStopped, relaxed)) {
		uint64_t deadline;
		clock_interval_to_deadline(kPetMs, kMillisecondScale, &deadline);
		thread_call_enter_delayed(sCall, deadline);
	}
	IOLockUnlock(sLock);
	return had;
}

void
pie_watchdog_boot_restore(uint64_t deadline, uint32_t seconds)
{
	if (sLock == NULL || sCall == NULL || deadline == 0 || sTrial) {
		return;
	}
	IOLockLock(sLock);
	sBootDeadline = deadline;
	sBootS = seconds;
	IOLockUnlock(sLock);
}

uint64_t
pie_watchdog_boot_deadline(uint32_t *seconds)
{
	if (sLock == NULL) {
		return 0;
	}
	IOLockLock(sLock);
	uint64_t deadline = sBootDeadline;
	*seconds = sTrial ? 0 : sBootS;
	if (sTrial) {
		IOLockUnlock(sLock);
		return 0;
	}
	sBootDeadline = 0;
	IOLockUnlock(sLock);
	return deadline;
}

bool
pie_watchdog_handback(bool armed)
{
	if (sLock == NULL || sCall == NULL) {
		return false;
	}
	IOLockLock(sLock);
	bool kernel = armed && sMayArm && !os_atomic_load(&sStopped, relaxed);
	setOwner(kernel ? kOwnerKernel : kOwnerNone);
	if (kernel) {
		setCount();
		IOLog("RPiWatchdog: back with the kernel, %u s\n", periodS());
	}
	if (kernel || (sBootDeadline != 0 && !os_atomic_load(&sStopped, relaxed))) {
		uint64_t deadline;
		clock_interval_to_deadline(kPetMs, kMillisecondScale, &deadline);
		thread_call_enter_delayed(sCall, deadline);
	}
	IOLockUnlock(sLock);
	return kernel;
}
