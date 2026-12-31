/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_PINS_CORE_H
#define _IOKIT_MTK_PINS_CORE_H

#include <stdint.h>

namespace mtkpins {

enum { PadPower = 3, PadIRQ = 125, ECIRQ = 132 };

enum Group { Keyboard, Touchpad, Display, Groups };

struct Lines {
	uint8_t count, pin[5];
};

static const Lines lines[Groups] = {
	{ 5, { ECIRQ, 69, 70, 71, 72 } },
	{ 4, { PadIRQ, 65, 66, PadPower } },
	{ 2, { 13, 29 } },
};

class Changes
{
	struct Saved {
		uint32_t offset, mask, value;
	} saved[8];
	unsigned count = 0;

	template <class Regs> static bool
	set(Regs &r, uint32_t offset, uint32_t mask, uint32_t value)
	{
		uint32_t old = r.read(offset) & mask;
		if (old & ~value) {
			r.write(offset + 8, old & ~value);
		}
		if (value & ~old) {
			r.write(offset + 4, value & ~old);
		}
		for (unsigned i = 0; i < 3; i++) {
			if (i) {
				r.delay(10);
			}
			if ((r.read(offset) & mask) == value) {
				return true;
			}
		}
		return false;
	}

	template <class Regs> bool
	change(Regs &r, uint32_t offset, uint32_t mask, uint32_t value)
	{
		saved[count++] = { offset, mask, r.read(offset) & mask };
		return set(r, offset, mask, value);
	}

public:
	template <class Regs> bool
	apply(Regs &r, Group group)
	{
		if (count || (group != Keyboard && group != Touchpad)) {
			return false;
		}
		const Lines &pins = lines[group];
		for (unsigned i = 0; i < pins.count; i++) {
			unsigned pin = pins.pin[i], offset = pin / 32 * 16, shift = pin % 8 * 4;
			uint32_t bit = 1U << (pin % 32);
			if (pin == PadPower && !change(r, 0x100 + offset, bit, bit)) {
				return false;
			}
			bool gpio = pin == PadPower || i == 0;
			if (gpio && !change(r, offset, bit, pin == PadPower ? bit : 0)) {
				return false;
			}
			if (!change(r, 0x300 + pin / 8 * 16, 15U << shift, gpio ? 0 : 1U << shift)) {
				return false;
			}
		}
		return true;
	}

	template <class Regs> bool
	restore(Regs &r)
	{
		bool ok = true;
		while (count) {
			const Saved &s = saved[--count];
			if (!set(r, s.offset, s.mask, s.value)) {
				ok = false;
			}
		}
		return ok;
	}
};

}
#endif
