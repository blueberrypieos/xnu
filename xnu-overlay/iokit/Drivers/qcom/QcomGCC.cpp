/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <os/atomic_private.h>

#include "../rpi/RPiPlatform.h"
#include "QcomGCC.h"

enum {
	GCC_BASE         = 0x00100000,
	GCC_SIZE         = 0x001F0000,
	GCC_PLL_VOTE     = 0x52018,
	PLL_VOTE_GPLL0   = 1U << 0,

	CBCR_ENABLE      = 1U << 0,
	CBCR_HW_GATED    = 1U << 1,
	CBCR_FSM         = 7U << 28,
	CBCR_FSM_ON      = 2U << 28,
	CBCR_OFF         = 1U << 31,

	BCR_ASSERT       = 1U << 0,
	GDSCR_COLLAPSE   = 1U << 0,
	GDSCR_ON         = 1U << 31,

	RCG_CMD          = 0x00,
	RCG_CFG          = 0x04,
	RCG_M            = 0x08,
	RCG_N            = 0x0C,
	RCG_D            = 0x10,
	RCG_CMD_UPDATE   = 1U << 0,
	RCG_CFG_MASK     = 0x1F | 7U << 8 | 3U << 12 | 1U << 20,
	RCG_CFG_DUAL_EDGE = 2U << 12,
	RCG_MND_MASK     = 0xFF,
	RCG_TABLE        = 0x14,
	RCG_TABLE_ON     = 1U << 0,
	RCG_TABLE_CFG    = 0x1C,
	RCG_TABLE_SIZE   = 8,
	RCG_CFG_DIVIDER  = 0x1F,
	RCG_CFG_MODE     = 3U << 12,
	RCG_CFG_SOURCE   = 7U << 8,
};

static volatile uint32_t *sGCC;

bool
QcomGCCSetUp(void)
{
	if (os_atomic_load(&sGCC, acquire) != NULL) {
		return true;
	}
	bool found = false;
	OSArray *nodes = RPiDTFindCompatible("qcom,gcc-kona");
	found = nodes != NULL && nodes->getCount() != 0;
	OSSafeReleaseNULL(nodes);
	if (!found) {
		nodes = RPiDTFindCompatible("qcom,gcc-sm8250");
		found = nodes != NULL && nodes->getCount() != 0;
		OSSafeReleaseNULL(nodes);
	}
	if (!found) {
		return false;
	}
	/* The offsets are this SoC's, and so is the address. */
	IODeviceMemory *range = IODeviceMemory::withRange(GCC_BASE, GCC_SIZE);
	IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
	OSSafeReleaseNULL(range);
	if (map == NULL) {
		return false;
	}
	/* The map stays for good; one lost to another caller's is let go. */
	volatile uint32_t *regs = (volatile uint32_t *)map->getVirtualAddress();
	if (!os_atomic_cmpxchg(&sGCC, (volatile uint32_t *)NULL, regs, acq_rel)) {
		map->release();
	}
	return true;
}

uint32_t
QcomGCCRead(uint32_t off)
{
	return sGCC[off / 4];
}

static void
gccWrite(uint32_t off, uint32_t value)
{
	sGCC[off / 4] = value;
	(void)sGCC[off / 4];
}

void
QcomGCCBranchEnable(uint32_t cbcr)
{
	gccWrite(cbcr, QcomGCCRead(cbcr) | CBCR_ENABLE);
}

static bool
waitForBranch(uint32_t cbcr, bool direct)
{
	uint32_t value = 0;
	for (unsigned t = 0; t < 1000; t++) {
		value = QcomGCCRead(cbcr);
		if (!(value & CBCR_OFF) || (value & CBCR_FSM) == CBCR_FSM_ON) {
			return true;
		}
		IODelay(1);
	}
	/* One that the hardware gates is off whenever nobody needs it. */
	return (value & CBCR_HW_GATED) && (!direct || (value & CBCR_ENABLE));
}

bool
QcomGCCBranchWait(uint32_t cbcr)
{
	return waitForBranch(cbcr, false);
}

static uint32_t sPLLLock;
static unsigned sPLLUsers;
static bool sKeepPLL;

static bool
pllVote(bool enable, bool permanent)
{
	for (unsigned t = 0; !os_atomic_cmpxchg(&sPLLLock, 0, 1, acquire); t++) {
		if (t == 1000) {
			return false;
		}
		IODelay(1);
	}
	if (enable) {
		if (sPLLUsers == 0) {
			sKeepPLL = (QcomGCCRead(GCC_PLL_VOTE) & PLL_VOTE_GPLL0) != 0;
		}
		if (permanent) {
			sKeepPLL = true;
		} else {
			sPLLUsers++;
		}
		RPiGPIOUpdate(&sGCC[GCC_PLL_VOTE / 4], 0, PLL_VOTE_GPLL0);
	} else if (--sPLLUsers == 0 && !sKeepPLL) {
		RPiGPIOUpdate(&sGCC[GCC_PLL_VOTE / 4], PLL_VOTE_GPLL0, 0);
	}
	bool voted = (QcomGCCRead(GCC_PLL_VOTE) & PLL_VOTE_GPLL0) != 0;
	bool ok = voted == (enable || sPLLUsers != 0 || sKeepPLL);
	if (!ok && enable && !permanent) {
		sPLLUsers--;
	}
	os_atomic_store(&sPLLLock, 0, release);
	if (ok && enable) {
		IODelay(100);
	}
	return ok;
}

static bool
updateRoot(uint32_t rcg)
{
	gccWrite(rcg + RCG_CMD, QcomGCCRead(rcg + RCG_CMD) | RCG_CMD_UPDATE);
	for (unsigned t = 0; t < 500; t++) {
		if (!(QcomGCCRead(rcg + RCG_CMD) & RCG_CMD_UPDATE)) {
			return true;
		}
		IODelay(1);
	}
	return false;
}

static bool
setRate(uint32_t rcg, const QcomClockRate *rate, uint32_t high = 0)
{
	/* The divider field counts halves, less one. */
	uint32_t cfg = (2U * rate->div - 1) | (uint32_t)rate->source << 8;
	if (rate->n != 0) {
		uint32_t m = rate->m, n = rate->n, d = high != 0 ? high : n;
		gccWrite(rcg + RCG_M, m);
		gccWrite(rcg + RCG_N, ~(n - m) & RCG_MND_MASK);
		gccWrite(rcg + RCG_D, ~d & RCG_MND_MASK);
		cfg |= RCG_CFG_DUAL_EDGE;
	}
	gccWrite(rcg + RCG_CFG, (QcomGCCRead(rcg + RCG_CFG) & ~RCG_CFG_MASK) | cfg);
	return updateRoot(rcg);
}

bool
QcomGCCSetRate(uint32_t rcg, const QcomClockRate *rate)
{
	return (rate->source != GCC_SOURCE_GPLL0 || pllVote(true, true)) && setRate(rcg, rate);
}

bool
QcomGCCState::save(uint32_t reg, uint32_t mask, bool root)
{
	if (count == sizeof(changes) / sizeof(changes[0])) {
		return false;
	}
	changes[count++] = { reg, mask, QcomGCCRead(reg) & mask, root };
	return true;
}

bool
QcomGCCState::powerOn(uint32_t reg)
{
	if (!save(reg, GDSCR_COLLAPSE)) {
		return false;
	}
	gccWrite(reg, QcomGCCRead(reg) & ~(uint32_t)GDSCR_COLLAPSE);
	for (unsigned t = 0; t < 2000; t++) {
		if ((QcomGCCRead(reg) & (GDSCR_ON | GDSCR_COLLAPSE)) == GDSCR_ON) {
			IODelay(1);
			return true;
		}
		IODelay(1);
	}
	return false;
}

bool
QcomGCCState::reset(uint32_t reg, bool hold)
{
	if (hold && !save(reg, BCR_ASSERT)) {
		return false;
	}
	uint32_t bit = hold ? BCR_ASSERT : 0;
	gccWrite(reg, (QcomGCCRead(reg) & ~(uint32_t)BCR_ASSERT) | bit);
	return (QcomGCCRead(reg) & BCR_ASSERT) == bit;
}

bool
QcomGCCState::rate(uint32_t rcg, const QcomClockRate *setting)
{
	if (setting->n != 0) {
		return false;
	}
	if (setting->source == GCC_SOURCE_GPLL0 && !pll) {
		pll = pllVote(true, false);
		if (!pll) {
			return false;
		}
	}
	return save(rcg + RCG_CFG, RCG_CFG_MASK, true) && setRate(rcg, setting);
}

void
QcomGCCMotorOff(void)
{
	gccWrite(GCC_GP1_CBCR, QcomGCCRead(GCC_GP1_CBCR) & ~(uint32_t)CBCR_ENABLE);
}

bool
QcomGCCState::motorDuty(unsigned duty)
{
	static const QcomClockRate motor = { 10000, GCC_SOURCE_XO, 16, 1, 120 };
	if (duty < 50 || duty > 254) {
		return false;
	}
	const uint32_t root = GCC_GP1_RCG;
	if (!count && (!save(root + RCG_CFG, RCG_CFG_MASK, true) ||
	    !save(root + RCG_M, ~0U) || !save(root + RCG_N, ~0U) ||
	    !save(root + RCG_D, ~0U))) {
		return false;
	}
	unsigned high = 2U * motor.n * duty / 255;
	unsigned limit = 2U * (motor.n - motor.m);
	return setRate(GCC_GP1_RCG, &motor, high > limit ? limit : high);
}

int
QcomGCCState::serialCrystal(uint32_t rcg)
{
	static const QcomClockRate crystal = { 19200000, GCC_SOURCE_XO, 1, 0, 0 };
	if (!(QcomGCCRead(rcg + RCG_TABLE) & RCG_TABLE_ON)) {
		return rate(rcg, &crystal) ? 0 : -1;
	}
	for (int i = 0; i < RCG_TABLE_SIZE; i++) {
		uint32_t cfg = QcomGCCRead(rcg + RCG_TABLE_CFG + 4 * i);
		if ((cfg & (RCG_CFG_SOURCE | RCG_CFG_MODE)) == 0 && (cfg & RCG_CFG_DIVIDER) <= 1) {
			return i;
		}
	}
	return -1;
}

bool
QcomGCCState::votes(uint32_t bits, uint32_t reg)
{
	if ((reg != GCC_VOTES_1 && !(reg == GCC_VOTES_0 && bits == GCC_VOTE_PRNG_AHB) &&
	    !(reg == GCC_VOTES_2 && !(bits & ~0x20FU))) || !save(reg, bits)) {
		return false;
	}
	RPiGPIOUpdate(&sGCC[reg / 4], 0, bits);
	return (QcomGCCRead(reg) & bits) == bits;
}

bool
QcomGCCState::enable(const uint32_t *branches, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		if (!save(branches[i], CBCR_ENABLE)) {
			return false;
		}
		QcomGCCBranchEnable(branches[i]);
	}
	for (unsigned i = 0; i < n; i++) {
		if (!waitForBranch(branches[i], true)) {
			return false;
		}
	}
	return true;
}

void
QcomGCCState::restore(void)
{
	while (count != 0) {
		Change &c = changes[--count];
		RPiGPIOUpdate(&sGCC[c.reg / 4], c.mask, c.before);
		if ((QcomGCCRead(c.reg) & c.mask) != c.before || (c.root && !updateRoot(c.reg - RCG_CFG))) {
			IOLog("QcomGCC: cannot restore register %x\n", c.reg);
		}
	}
	if (pll && !pllVote(false, false)) {
		IOLog("QcomGCC: cannot release GPLL0\n");
	}
	pll = false;
}
