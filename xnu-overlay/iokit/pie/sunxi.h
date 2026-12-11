/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _PIE_SUNXI_H_
#define _PIE_SUNXI_H_

#include <sys/cdefs.h>
#include <stdint.h>
#include <IOKit/IOReturn.h>
#include <IOKit/IOLocks.h>

enum {
	PIE_SUNXI_CCU, PIE_SUNXI_R_CCU, PIE_SUNXI_PIO, PIE_SUNXI_R_PIO, PIE_SUNXI_UNITS,
};

/*
 * The unit's first DT register range, mapped on first use. Offsets are
 * aligned byte offsets. Updates preserve bits outside mask under the
 * unit's spinlock. Use only ordinary read/write registers, not W1C or
 * command registers. First use may allocate. Do not call from a primary
 * interrupt filter. NoDevice means this kernel has no such unit.
 * The graphics platform manages the GPU's CCU registers 0x030, 0x670 and
 * 0x67c. Updates to them return NotPermitted. After a checked H700 boot
 * display handoff, and for the rest of the boot, an update that would change
 * a held bit returns NotPermitted. The held bits are PLL_VIDEO0's and
 * PLL_DE's enable, lock enable, output, SDM, N and divider bits, the DE
 * clock's gate, source and divider, LCD0's clock gate and source, and the
 * DE, IOMMU, TCON_TOP and LCD0 bus gates and resets. Other bits, LCD1's
 * among them, stay free. The held-bit check runs under the unit's spinlock.
 */
__BEGIN_DECLS
IOReturn pie_sunxi_read(unsigned unit, uint32_t off, uint32_t *value);
IOReturn pie_sunxi_update(unsigned unit, uint32_t off, uint32_t mask, uint32_t value);
__END_DECLS

/*
 * One PIO or R_PIO register and the unit's spinlock, looked up once, for
 * a driver that owns the register's fields it changes and writes it often.
 * Other units return NotPermitted. pie_sunxi_register may map and
 * allocate, as pie_sunxi_update does: not from a primary interrupt filter.
 * pie_sunxi_register_update never does, and holds the lock with
 * interrupts off, so it may be called from any context, a primary
 * interrupt filter included.
 */
typedef struct pie_sunxi_register {
	volatile uint32_t *reg;
	IOSimpleLock *lock;
} pie_sunxi_register_t;

__BEGIN_DECLS
IOReturn pie_sunxi_register(unsigned unit, uint32_t off, pie_sunxi_register_t *out);
__END_DECLS

static inline void
pie_sunxi_register_update(const pie_sunxi_register_t *r, uint32_t mask, uint32_t value)
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(r->lock);
	*r->reg = (*r->reg & ~mask) | (value & mask);
	__builtin_arm_dsb(0xf);
	IOSimpleLockUnlockEnableInterrupt(r->lock, state);
}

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
