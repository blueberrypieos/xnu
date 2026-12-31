/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _MTK_BACKLIGHT_CORE_H_
#define _MTK_BACKLIGHT_CORE_H_

#include <stdint.h>

#include "MTKClocks.h"

enum MTKBacklightBlock { kMTKBacklightPWM, kMTKBacklightPins, kMTKBacklightClocks, kMTKBacklightGates, kMTKBacklightBlocks };

enum {
	PWM_ENABLE              = 0x000,
	PWM_DIVIDER             = 0x018,
	PWM_CYCLE               = 0x01C,
	PWM_DIRECT              = 0x080,
	PWM_DIRECT_ON           = 3,
	PIN_DIRECTION           = 0x000,
	PIN_OUTPUT              = 0x100,
	PIN_OUTPUT_SET          = 0x104,
	PIN_OUTPUT_CLEAR        = 0x108,
	PIN_13                  = 1U << 13,
	PIN_29                  = 1U << 29,
	PIN_MODE_8              = 0x310,
	PIN_MODE_13             = 0xFU << 20,
	PIN_MODE_24             = 0x330,
	PIN_MODE_24_SET         = 0x334,
	PIN_MODE_24_CLEAR       = 0x338,
	PIN_MODE_29             = 0xFU << 20,
	PIN_MODE_29_PWM         = 1U << 20,
	CLOCK_PWM               = 0x070,
	CLOCK_PWM_CLEAR         = 0x078,
	CLOCK_PWM_OFF           = 1U << 15,
	CLOCK_PWM_MASK          = 0x8700,
	CLOCK_PWM_26M           = 0x0000,
	CLOCK_PWM_MAINPLL       = 0x0600,
	GATES_PWM               = 0x010,
	GATES_PWM_CLEAR         = 0x028,
	GATE_PWM                = 1U << 10,
	PWM_HZ                  = 2000,
};

template <class Regs> class MTKBacklightCore
{
	Regs &r;
	uint32_t steps;

	bool
	pinHigh()
	{
		return (r.read(kMTKBacklightPins, PIN_MODE_24) & PIN_MODE_29) == 0 &&
		       (r.read(kMTKBacklightPins, PIN_DIRECTION) & PIN_29) != 0 &&
		       (r.read(kMTKBacklightPins, PIN_OUTPUT) & PIN_29) != 0;
	}

	uint32_t
	clock(void)
	{
		if ((r.read(kMTKBacklightGates, GATES_PWM) & GATE_PWM) != 0) {
			return 0;
		}
		switch (r.read(kMTKBacklightClocks, CLOCK_PWM) & CLOCK_PWM_MASK) {
		case CLOCK_PWM_26M: return 26000000;
		case CLOCK_PWM_MAINPLL: return 136500000;
		default: return 0;
		}
	}

public:
	constexpr MTKBacklightCore(Regs &regs) : r(regs), steps(0) {}

	const char *
	setUp(MTKClocks &clocks)
	{
		if (!enabled() || !pinHigh()) {
			return "unknown firmware pin state";
		}
		MTKClockGate<MTKBacklightBlock> gates[] = {
			{ kMTKBacklightClocks, CLOCK_PWM, CLOCK_PWM_CLEAR, CLOCK_PWM_OFF },
			{ kMTKBacklightGates, GATES_PWM, GATES_PWM_CLEAR, GATE_PWM },
		};
		if (!clocks.start(r, gates, 100)) {
			return "clock start failed";
		}
		return firmwareState() ? nullptr : "unknown firmware state";
	}

	bool
	enabled(void)
	{
		return (r.read(kMTKBacklightPins, PIN_MODE_8) & PIN_MODE_13) == 0 &&
		       (r.read(kMTKBacklightPins, PIN_DIRECTION) & PIN_13) != 0 &&
		       (r.read(kMTKBacklightPins, PIN_OUTPUT) & PIN_13) != 0;
	}

	bool
	blank(bool off)
	{
		r.write(kMTKBacklightPins, off ? PIN_OUTPUT_CLEAR : PIN_OUTPUT_SET, PIN_13);
		return MTKReadback(r, kMTKBacklightPins, PIN_OUTPUT, off ? 0U : (uint32_t)PIN_13, PIN_13);
	}

	bool
	firmwareState(void)
	{
		return clock() != 0 && pinHigh() && r.read(kMTKBacklightPWM, PWM_ENABLE) == 0;
	}

	bool
	set(uint32_t percent)
	{
		uint32_t hz = clock();
		if (percent > 100 || hz == 0) {
			return false;
		}
		bool first = steps == 0;
		if (first && !firmwareState()) {
			return false;
		}
		uint32_t ticks = hz / PWM_HZ, divider = ticks / 4096 + 1, period = ticks / divider;
		if (!first && (steps != period || !(r.read(kMTKBacklightPWM, PWM_ENABLE) & 1))) {
			return false;
		}
		uint32_t direct = r.read(kMTKBacklightPWM, PWM_DIRECT);
		uint32_t oldDivider = r.read(kMTKBacklightPWM, PWM_DIVIDER);
		uint32_t oldCycle = r.read(kMTKBacklightPWM, PWM_CYCLE);
		if (first) {
			r.write(kMTKBacklightPWM, PWM_DIRECT, direct | PWM_DIRECT_ON);
			r.write(kMTKBacklightPWM, PWM_DIVIDER, (divider - 1) << 16);
		}
		uint32_t high = (period * percent + 50) / 100;
		uint32_t cycle = high << 16 | (period - 1);
		r.write(kMTKBacklightPWM, PWM_CYCLE, cycle);
		bool ok = MTKReadback(r, kMTKBacklightPWM, PWM_CYCLE, cycle);
		if (first && ok && MTKReadback(r, kMTKBacklightPWM, PWM_DIRECT, PWM_DIRECT_ON, PWM_DIRECT_ON) &&
		    MTKReadback(r, kMTKBacklightPWM, PWM_DIVIDER, (divider - 1) << 16, 0x3FFU << 16)) {
			r.write(kMTKBacklightPWM, PWM_ENABLE, 1);
			r.delay(1000);
			if (r.read(kMTKBacklightPWM, PWM_ENABLE) & 1) {
				r.write(kMTKBacklightPins, PIN_MODE_24_SET, PIN_MODE_29_PWM);
				if (MTKReadback(r, kMTKBacklightPins, PIN_MODE_24, PIN_MODE_29_PWM, PIN_MODE_29)) {
					steps = period;
					return true;
				}
				r.write(kMTKBacklightPins, PIN_MODE_24_CLEAR, PIN_MODE_29_PWM);
			}
			r.write(kMTKBacklightPWM, PWM_ENABLE, 0);
		} else if (!first && ok) {
			return true;
		}
		r.write(kMTKBacklightPWM, PWM_CYCLE, oldCycle);
		if (first) {
			r.write(kMTKBacklightPWM, PWM_DIVIDER, oldDivider);
			r.write(kMTKBacklightPWM, PWM_DIRECT, direct);
		}
		return false;
	}
};

#endif
