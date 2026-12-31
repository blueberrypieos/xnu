/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_QCOMGCC_H
#define _IOKIT_QCOM_QCOMGCC_H

#include <stdint.h>

/*
 * SM8250's global clock controller. A root clock picks a source and divides
 * it; a branch clock gates a root's output to one block. The registers of
 * a block hang the CPU while its branch clocks are off.
 */
enum {
	GCC_SDCC2_APPS_CBCR = 0x14004,
	GCC_SDCC2_AHB_CBCR  = 0x14008,
	GCC_SDCC2_APPS_RCG  = 0x1400C,
};

/* A root clock's rate: source / div * m / n; n of 0 leaves m and n out. */
struct QcomClockRate {
	uint32_t hz;
	uint8_t source;
	uint8_t div;
	uint8_t m, n;
};

/* The roots' sources: the 19.2 MHz crystal, and GPLL0 at 600 MHz. */
enum { GCC_SOURCE_XO = 0, GCC_SOURCE_GPLL0 = 1 };

/* Maps the controller; false if the device tree has none. */
bool QcomGCCSetUp(void);
uint32_t QcomGCCRead(uint32_t off);
/* A branch clock on, with no wait for it. */
void QcomGCCBranchEnable(uint32_t cbcr);
/* True once a branch clock runs, for up to 1 ms. */
bool QcomGCCBranchWait(uint32_t cbcr);
/* Sets a root clock. False if the change does not take. */
bool QcomGCCSetRate(uint32_t rcg, const QcomClockRate *rate);

#endif
