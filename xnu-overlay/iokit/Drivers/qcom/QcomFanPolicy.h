/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _QCOM_FAN_POLICY_H
#define _QCOM_FAN_POLICY_H

#include <stdint.h>

enum {
	kQcomFanStates    = 8,
	kQcomFanUpPolls   = 2,
	kQcomFanDownPolls = 5,
	kQcomFanHysteresis = 5000,
	kQcomFanUnknown   = INT32_MIN,
	kQcomFanAutomatic = -1,
};

struct QcomFanPolicy {
	unsigned count;
	int trip[kQcomFanStates];
	unsigned state, above, below;

	unsigned
	top(void) const
	{
		return count - 1;
	}

	bool
	valid(void) const
	{
		if (count < 2 || count > kQcomFanStates) {
			return false;
		}
		for (unsigned i = 1; i < count; i++) {
			if (trip[i] < 30000 || trip[i] > 95000 || (i > 1 && trip[i] <= trip[i - 1])) {
				return false;
			}
		}
		return true;
	}

	unsigned
	next(int mc)
	{
		if (mc == kQcomFanUnknown || mc >= trip[top()]) {
			state = top();
			above = below = 0;
			return state;
		}
		unsigned wanted = 0;
		while (wanted < top() && mc >= trip[wanted + 1]) {
			wanted++;
		}
		above = wanted > state ? above + 1 : 0;
		below = state != 0 && mc < trip[state] - kQcomFanHysteresis ? below + 1 : 0;
		if ((state == 0 && wanted > 0) || above >= kQcomFanUpPolls) {
			state = wanted;
			above = 0;
		} else if (below >= kQcomFanDownPolls) {
			state--;
			below = 0;
		}
		return state;
	}

	unsigned
	effective(int held) const
	{
		return held > (int)state && held <= (int)top() ? (unsigned)held : state;
	}
};

#endif
