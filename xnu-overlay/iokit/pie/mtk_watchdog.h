/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/mtk_watchdog.h>: the registers of MediaTek's watchdog
 * (mediatek,mt8189-wdt), for the kernel's early watchdog and
 * PIEWatchdog.kext. regs is the mapped block, MTK_WDT_SIZE bytes at least.
 *
 * LENGTH has the count in 1/64 s from bit 5 on, and a write of RESTART
 * starts it. A write of each register needs its key. MODE turns the count on
 * and off. With its interrupt and dual modes off, the end of the count
 * resets the board at once.
 */

#ifndef _PIE_MTK_WATCHDOG_H_
#define _PIE_MTK_WATCHDOG_H_

#include <stdbool.h>
#include <stdint.h>

enum {
	MTK_WDT_MODE       = 0x00,
	MTK_WDT_ON         = 1U << 0,
	MTK_WDT_EXTERNAL   = 1U << 2,
	MTK_WDT_INTERRUPT  = 1U << 3,
	MTK_WDT_DUAL       = 1U << 6,
	MTK_WDT_MODE_BITS  = 0x00ffffff,
	MTK_WDT_MODE_KEY   = 0x22000000,
	MTK_WDT_LENGTH     = 0x04,
	MTK_WDT_LENGTH_KEY = 0x8,
	MTK_WDT_SECOND     = 64 << 5,
	MTK_WDT_RESTART    = 0x08,
	MTK_WDT_RESTART_KEY = 0x1971,
	MTK_WDT_SIZE       = 0x0c,

	MTK_WDT_MAX_S      = 31,
};

static inline bool
mtk_watchdog_on(volatile uint32_t *regs)
{
	return (regs[MTK_WDT_MODE / 4] & MTK_WDT_ON) != 0;
}

/* On, and the end of the count is a reset. */
static inline bool
mtk_watchdog_resets(volatile uint32_t *regs)
{
	return (regs[MTK_WDT_MODE / 4] & (MTK_WDT_ON | MTK_WDT_INTERRUPT | MTK_WDT_DUAL)) == MTK_WDT_ON;
}

/* Starts the count from seconds, 1 to MTK_WDT_MAX_S, and turns it on if it is off. */
static inline void
mtk_watchdog_set(volatile uint32_t *regs, uint32_t seconds)
{
	regs[MTK_WDT_LENGTH / 4] = seconds * MTK_WDT_SECOND | MTK_WDT_LENGTH_KEY;
	regs[MTK_WDT_RESTART / 4] = MTK_WDT_RESTART_KEY;
	uint32_t mode = regs[MTK_WDT_MODE / 4] & MTK_WDT_MODE_BITS;
	uint32_t want = (mode & ~(uint32_t)(MTK_WDT_INTERRUPT | MTK_WDT_DUAL)) | MTK_WDT_EXTERNAL | MTK_WDT_ON;
	if (mode != want) {
		regs[MTK_WDT_MODE / 4] = MTK_WDT_MODE_KEY | want;
	}
}

static inline void
mtk_watchdog_off(volatile uint32_t *regs)
{
	uint32_t mode = regs[MTK_WDT_MODE / 4] & MTK_WDT_MODE_BITS;
	regs[MTK_WDT_MODE / 4] = MTK_WDT_MODE_KEY | (mode & ~(uint32_t)MTK_WDT_ON);
}

#endif
