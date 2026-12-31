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

	RCG_CMD          = 0x00,
	RCG_CFG          = 0x04,
	RCG_M            = 0x08,
	RCG_N            = 0x0C,
	RCG_D            = 0x10,
	RCG_CMD_UPDATE   = 1U << 0,
	RCG_CFG_MASK     = 0x1F | 7U << 8 | 3U << 12 | 1U << 20,
	RCG_CFG_DUAL_EDGE = 2U << 12,
	RCG_MND_MASK     = 0xFF,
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

bool
QcomGCCBranchWait(uint32_t cbcr)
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
	return (value & CBCR_HW_GATED) != 0;
}

bool
QcomGCCSetRate(uint32_t rcg, const QcomClockRate *rate)
{
	if (rate->source == GCC_SOURCE_GPLL0) {
		/* Drivers start on different threads, and share this register. */
		RPiGPIOUpdate(&sGCC[GCC_PLL_VOTE / 4], 0, PLL_VOTE_GPLL0);
		(void)sGCC[GCC_PLL_VOTE / 4];
		IODelay(100);
	}
	/* The divider field counts halves, less one. */
	uint32_t cfg = (2U * rate->div - 1) | (uint32_t)rate->source << 8;
	if (rate->n != 0) {
		/* High for half of the period: n halves of a cycle of the divided source. */
		uint32_t m = rate->m, n = rate->n, d = n;
		gccWrite(rcg + RCG_M, m);
		gccWrite(rcg + RCG_N, ~(n - m) & RCG_MND_MASK);
		gccWrite(rcg + RCG_D, ~d & RCG_MND_MASK);
		cfg |= RCG_CFG_DUAL_EDGE;
	}
	gccWrite(rcg + RCG_CFG, (QcomGCCRead(rcg + RCG_CFG) & ~RCG_CFG_MASK) | cfg);
	gccWrite(rcg + RCG_CMD, QcomGCCRead(rcg + RCG_CMD) | RCG_CMD_UPDATE);
	for (unsigned t = 0; t < 500; t++) {
		if (!(QcomGCCRead(rcg + RCG_CMD) & RCG_CMD_UPDATE)) {
			return true;
		}
		IODelay(1);
	}
	return false;
}
