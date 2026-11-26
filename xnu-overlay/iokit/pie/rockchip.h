/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/rockchip.h>: the RK3566's clock units and general register files
 * for kernel modules, from the com.blueberrypieos.kpi.platform symbol set
 * (config/PIE.exports). iokit/Drivers/rockchip/RKSoC.cpp implements them.
 * C linkage, for C and C++ modules alike.
 *
 * unit is one of the PIE_RK_* below. offset is a byte offset into the
 * unit's first register range, a multiple of 4. pie_rk_read reads one
 * register. pie_rk_update writes the bits of mask, a 16-bit mask, to
 * value's, through the register's upper half of write enables; the bits
 * outside mask keep their values, so drivers need no shared lock. Only for
 * registers that have those write enables: the CRU's CLKSEL, GATE and
 * SOFTRST registers and the GRF's IOMUX, pull and drive registers.
 * kIOReturnNoDevice on a board without the unit, kIOReturnBadArgument for
 * an offset past its range or a mask wider than 16 bits. Any context but
 * a primary interrupt filter, and the first call for a unit may allocate.
 */

#ifndef _PIE_ROCKCHIP_H_
#define _PIE_ROCKCHIP_H_

#include <sys/cdefs.h>
#include <stdint.h>
#include <IOKit/IOReturn.h>

enum {
	PIE_RK_CRU      = 0,    /* rockchip,rk3568-cru */
	PIE_RK_PMUCRU   = 1,    /* rockchip,rk3568-pmucru */
	PIE_RK_GRF      = 2,    /* rockchip,rk3568-grf */
	PIE_RK_PMUGRF   = 3,    /* rockchip,rk3568-pmugrf */
	PIE_RK_UNITS    = 4
};

__BEGIN_DECLS

IOReturn pie_rk_read(unsigned unit, uint32_t offset, uint32_t *value);
IOReturn pie_rk_update(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);

__END_DECLS

#endif /* _PIE_ROCKCHIP_H_ */
