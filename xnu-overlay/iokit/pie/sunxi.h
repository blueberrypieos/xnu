/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _PIE_SUNXI_H_
#define _PIE_SUNXI_H_

#include <sys/cdefs.h>
#include <stdint.h>
#include <IOKit/IOReturn.h>

enum {
	PIE_SUNXI_CCU, PIE_SUNXI_R_CCU, PIE_SUNXI_PIO, PIE_SUNXI_R_PIO, PIE_SUNXI_UNITS,
};

/*
 * The unit's first DT register range, mapped on first use. Offsets are
 * aligned byte offsets. Updates preserve bits outside mask under the
 * unit's spinlock. Use only ordinary read/write registers, not W1C or
 * command registers. First use may allocate. Do not call from a primary
 * interrupt filter. NoDevice means this kernel has no such unit.
 */
__BEGIN_DECLS
IOReturn pie_sunxi_read(unsigned unit, uint32_t off, uint32_t *value);
IOReturn pie_sunxi_update(unsigned unit, uint32_t off, uint32_t mask, uint32_t value);
__END_DECLS

/* Bank numbers are A = 0 through I = 8, L = 11. Unpopulated banks have no pins. */
static inline unsigned
pie_sunxi_pin_count(unsigned bank)
{
	switch (bank) {
	case 0: return 13;
	case 2: return 17;
	case 3: return 29;
	case 4: return 23;
	case 5: return 7;
	case 6: return 20;
	case 7: return 11;
	case 8: return 17;
	case 11: return 2;
	default: return 0;
	}
}

#endif
