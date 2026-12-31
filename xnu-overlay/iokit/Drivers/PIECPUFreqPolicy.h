/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <stdint.h>

enum { CPUFREQ_ONDEMAND, CPUFREQ_PERFORMANCE, CPUFREQ_POWERSAVE, CPUFREQ_GOVERNORS };

template<unsigned Rows>
struct PIECPUFreqTable {
	unsigned count;
	uint32_t hz[Rows];
	uint8_t row[Rows];

	unsigned atMost(uint32_t limit) const
	{
		unsigned i = 0;
		while (i + 1 < count && hz[i + 1] <= limit) {
			i++;
		}
		return i;
	}
};

struct PIECPUFreqPolicy {
	int hot, cool;
	unsigned upPercent, aimPercent;
	unsigned cpus;
	uint64_t slow;
	unsigned fullPercent, roomPercent, lightPercent, calmSamples;

	unsigned ceiling(unsigned count, unsigned allowed, int mc) const
	{
		if (count == 0 || mc == INT32_MIN) {
			return 0;
		}
		if (allowed >= count) {
			allowed = count - 1;
		}
		if (mc >= hot) {
			return allowed != 0 ? allowed - 1 : 0;
		}
		return mc < cool && allowed + 1 < count ? allowed + 1 : allowed;
	}

	template<unsigned Rows>
	unsigned next(const PIECPUFreqTable<Rows> &t, int governor, unsigned current, unsigned top, unsigned load) const
	{
		if (t.count == 0 || t.count > Rows || current >= t.count) {
			return 0;
		}
		if (top >= t.count) {
			top = t.count - 1;
		}
		if (governor == CPUFREQ_PERFORMANCE || (governor == CPUFREQ_ONDEMAND && load >= upPercent)) {
			return top;
		}
		unsigned entry = 0;
		if (governor == CPUFREQ_ONDEMAND && aimPercent != 0) {
			uint64_t wanted = (uint64_t)t.hz[current] * load / aimPercent;
			while (entry < top && t.hz[entry] < wanted) {
				entry++;
			}
		}
		return entry;
	}

	void steer(const unsigned *load, unsigned *calm, bool atTop, uint64_t off, uint64_t *prefer, uint64_t *leave) const
	{
		uint64_t full = 0, room = 0, light = 0;
		for (unsigned cpu = 0; cpu < cpus; cpu++) {
			uint64_t bit = 1ULL << cpu;
			calm[cpu] = load[cpu] >= lightPercent ? 0 : calm[cpu] < calmSamples ? calm[cpu] + 1 : calm[cpu];
			if (bit & slow) {
				full |= atTop && load[cpu] >= fullPercent ? bit : 0;
			} else {
				room |= load[cpu] < roomPercent && !(bit & off) ? bit : 0;
				light |= calm[cpu] == calmSamples || (bit & off) ? bit : 0;
			}
		}
		if (full != 0 && room != 0) {
			*prefer = room;
			*leave = full | (off & ~slow);
		} else {
			*prefer = slow;
			*leave = light;
		}
	}
};
