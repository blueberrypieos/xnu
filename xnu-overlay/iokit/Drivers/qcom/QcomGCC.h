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

	GCC_USB30_PRIM_BCR            = 0x0F000,
	GCC_USB30_PRIM_GDSCR          = 0x0F004,
	GCC_USB30_PRIM_MASTER_CBCR    = 0x0F010,
	GCC_USB30_PRIM_SLEEP_CBCR     = 0x0F018,
	GCC_USB30_PRIM_MOCK_UTMI_CBCR = 0x0F01C,
	GCC_USB30_PRIM_MASTER_RCG     = 0x0F020,
	GCC_USB30_PRIM_MOCK_UTMI_RCG  = 0x0F038,
	GCC_CFG_NOC_USB3_PRIM_CBCR    = 0x0F07C,
	GCC_AGGRE_USB3_PRIM_CBCR      = 0x0F080,
	GCC_QUSB2PHY_PRIM_BCR         = 0x12000,

	GCC_PCIE_0_BCR                = 0x6B000,
	GCC_PCIE_0_GDSCR              = 0x6B004,
	GCC_PCIE_0_SLV_Q2A_CBCR       = 0x6B010,
	GCC_PCIE_0_SLV_AXI_CBCR       = 0x6B014,
	GCC_PCIE_0_MSTR_AXI_CBCR      = 0x6B01C,
	GCC_PCIE_0_CFG_AHB_CBCR       = 0x6B024,
	GCC_PCIE_0_AUX_CBCR           = 0x6B028,
	GCC_PCIE_0_PIPE_CBCR          = 0x6B02C,
	GCC_PCIE_0_AUX_RCG            = 0x6B038,
	GCC_PCIE_0_PHY_BCR            = 0x6C01C,
	GCC_PCIE_PHY_AUX_CBCR         = 0x6F004,
	GCC_PCIE_PHY_REFGEN_RCG       = 0x6F014,
	GCC_PCIE0_PHY_REFGEN_CBCR     = 0x6F02C,
	GCC_PCIE_WIFI_CLKREF_EN       = 0x8C004,
	GCC_DDRSS_PCIE_SF_TBU_CBCR    = 0x8D058,
	GCC_AGGRE_NOC_PCIE_TBU_CBCR   = 0x9000C,

	GCC_GP1_CBCR                  = 0x64000,
	GCC_GP1_RCG                   = 0x64004,
	GCC_PRNG_AHB_CBCR             = 0x34004,
	GCC_VOTES_0                   = 0x52000,
	GCC_VOTE_PRNG_AHB             = 1U << 13,
	GCC_VOTES_1                   = 0x52008,
	GCC_VOTES_2                   = 0x52010,
	GCC_VOTE_PCIE_0_SLV_AXI       = 1U << 0,
	GCC_VOTE_PCIE_0_MSTR_AXI      = 1U << 1,
	GCC_VOTE_PCIE_0_CFG_AHB       = 1U << 2,
	GCC_VOTE_PCIE_0_AUX           = 1U << 3,
	GCC_VOTE_PCIE_0_PIPE          = 1U << 4,
	GCC_VOTE_PCIE_0_SLV_Q2A       = 1U << 5,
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
void QcomGCCMotorOff(void);
uint32_t QcomGCCRead(uint32_t off);
/* A branch clock on, with no wait for it. */
void QcomGCCBranchEnable(uint32_t cbcr);
/* True once a branch clock runs, for up to 1 ms. */
bool QcomGCCBranchWait(uint32_t cbcr);
/* Sets a root clock. False if the change does not take. */
bool QcomGCCSetRate(uint32_t rcg, const QcomClockRate *rate);

/* Start from zero. Restore the clocks in reverse order on failure. */
struct QcomGCCState {
	struct Change {
		uint32_t reg, mask, before;
		bool root;
	} changes[12];
	unsigned count;
	bool pll;

	bool powerOn(uint32_t reg);
	bool reset(uint32_t reg, bool hold);
	bool rate(uint32_t rcg, const QcomClockRate *rate);
	bool motorDuty(unsigned duty);
	int serialCrystal(uint32_t rcg);
	bool votes(uint32_t bits, uint32_t reg = GCC_VOTES_1);
	bool enable(const uint32_t *branches, unsigned n);
	void restore(void);

private:
	bool save(uint32_t reg, uint32_t mask, bool root = false);
};

#endif
