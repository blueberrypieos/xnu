/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_CLOCKS_H
#define _IOKIT_MTK_CLOCKS_H

#include <stdint.h>

template <class Regs, class Block> static inline bool
MTKReadback(Regs &r, Block block, uint32_t offset, uint32_t value, uint32_t mask = UINT32_MAX)
{
	for (unsigned i = 0; i < 3; i++) {
		if (i) {
			r.delay(10);
		}
		if ((r.read(block, offset) & mask) == value) {
			return true;
		}
	}
	return false;
}

template <class Block> struct MTKClockGate {
	Block block;
	uint32_t status, clear, mask;
	uint32_t value = 0;
};

class MTKClocks
{
	bool changed = false;

public:
	const char *notice() const { return changed ? ", clocks left on" : ""; }

	template <class Regs, class Block, unsigned N> bool
	start(Regs &r, MTKClockGate<Block> (&gates)[N], unsigned settleUs)
	{
		uint32_t off[N];
		for (unsigned i = 0; i < N; i++) {
			const auto &g = gates[i];
			off[i] = r.read(g.block, g.status) & g.mask;
			if (off[i]) {
				r.write(g.block, g.clear, off[i]);
				(void)r.read(g.block, g.status);
			}
		}
		for (unsigned attempt = 0; attempt < 10; attempt++) {
			r.delay(settleUs);
			bool ready = true;
			for (unsigned i = 0; i < N; i++) {
				auto &g = gates[i];
				g.value = r.read(g.block, g.status);
				if (off[i] & ~g.value) {
					changed = true;
				}
				if (g.value & g.mask) {
					ready = false;
				}
			}
			if (ready) {
				return true;
			}
		}
		return false;
	}
};

#endif
