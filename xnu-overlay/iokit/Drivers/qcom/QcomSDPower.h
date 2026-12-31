/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <stdint.h>

namespace QcomSDPower {

enum class Result {
	NoRequest,
	Answered,
	NotCleared,
};

enum Register : uint32_t {
	Status = 0x240,
	Clear = 0x248,
	Answer = 0x24C,
};

enum Bits : uint32_t {
	AskedBusPower = 3u << 0,
	AskedSignalVoltage = 3u << 2,
	AskedAny = AskedBusPower | AskedSignalVoltage,
	BusPowerDone = 1u << 0,
	SignalVoltageDone = 1u << 2,
};

enum Microseconds : uint32_t {
	PollTime = 10,
};

/* answer(regs, limit): waits up to limit microseconds in all for a request and for its bits to clear, then answers it. */
template <typename Regs>
Result answer(Regs &regs, uint32_t limit)
{
	uint32_t asked = 0;

	for (;;) {
		uint32_t pending = regs.read(Status) & AskedAny;
		if (pending) {
			asked |= pending;
			regs.write(Clear, pending);
			pending = regs.read(Status) & AskedAny;
		}
		if (asked && !pending)
			break;
		if (!limit)
			return asked ? Result::NotCleared : Result::NoRequest;

		const uint32_t pause = limit < PollTime ? limit : uint32_t(PollTime);
		regs.wait(pause);
		limit -= pause;
	}

	regs.write(Answer, (asked & AskedBusPower ? BusPowerDone : 0u) |
	    (asked & AskedSignalVoltage ? SignalVoltageDone : 0u));
	return Result::Answered;
}

}
