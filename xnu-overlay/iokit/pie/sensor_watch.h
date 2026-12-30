/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _PIE_SENSOR_WATCH_H_
#define _PIE_SENSOR_WATCH_H_

/*
 * <pie/sensor_watch.h>: the one rule for a machine whose temperature is not
 * known. While a sensor is lost, the CPUs and the GPU run at their lowest
 * speed and the fan at its highest. When it has been lost for a minute, the
 * system halts.
 *
 * The machine's temperature driver calls start() with a bit for each sensor
 * that it relies on, also when setting the sensors up has failed. It calls
 * reading() for each valid and new reading, and poll() at least every two
 * seconds, and does what poll() says. With a reading each second, one that
 * is missing does no harm. A reading that the driver finds implausible, or
 * that a stopped sensor repeats, is none.
 *
 * A sensor without a reading for kPIESensorLostMs is lost, also when the
 * next reading comes before the next poll(). It is back when its readings
 * have come for kPIESensorBackMs with no such gap. halt is true for one
 * poll, and again after each kPIESensorHaltMs that a sensor stays lost, for
 * a halt that did not happen.
 *
 * Times are milliseconds of a clock that never goes back and stands still
 * in a suspend. A time that is a little older than the last call's does no
 * harm. The calls are made one at a time. Nothing here needs the kernel.
 */

#include <stdbool.h>
#include <stdint.h>

enum {
	kPIESensorsMax   = 32,
	kPIESensorLostMs = 3000,
	kPIESensorBackMs = 10000,
	kPIESensorHaltMs = 60000,
};

struct PIESensorAction {
	uint32_t lost;                  /* a bit for each lost sensor */
	bool lowestSpeed, fullFan;
	bool halt;
};

class PIESensorWatch
{
	struct Sensor {
		uint64_t last, steadySince, haltAt;
	} sensors[kPIESensorsMax];
	uint32_t watched, lost;

	static uint64_t
	since(uint64_t then, uint64_t now)
	{
		return now > then ? now - then : 0;
	}

	void
	lose(unsigned sensor, uint64_t now)
	{
		if (watched & ~lost & 1U << sensor) {
			lost |= 1U << sensor;
			sensors[sensor].haltAt = now + kPIESensorHaltMs;
		}
	}

public:
	constexpr PIESensorWatch() : sensors(), watched(0), lost(0) {}

	void
	start(uint32_t which, uint64_t now)
	{
		watched = which;
		lost = 0;
		for (unsigned i = 0; i < kPIESensorsMax; i++) {
			sensors[i].last = sensors[i].steadySince = now;
			sensors[i].haltAt = 0;
		}
	}

	void
	reading(unsigned sensor, uint64_t now)
	{
		if (sensor >= kPIESensorsMax) {
			return;
		}
		struct Sensor &s = sensors[sensor];
		if (since(s.last, now) >= kPIESensorLostMs) {
			lose(sensor, now);
			s.steadySince = now;
		}
		s.last = now > s.last ? now : s.last;
	}

	struct PIESensorAction
	poll(uint64_t now)
	{
		struct PIESensorAction action = {};
		for (unsigned i = 0; i < kPIESensorsMax; i++) {
			uint32_t bit = 1U << i;
			struct Sensor &s = sensors[i];
			if (!(watched & bit)) {
				continue;
			}
			if (since(s.last, now) >= kPIESensorLostMs) {
				lose(i, now);
			} else if ((lost & bit) && since(s.steadySince, now) >= kPIESensorBackMs) {
				lost &= ~bit;
			}
			if ((lost & bit) && now >= s.haltAt) {
				action.halt = true;
				s.haltAt = now + kPIESensorHaltMs;
			}
		}
		action.lost = lost;
		action.lowestSpeed = action.fullFan = lost != 0;
		return action;
	}
};

#endif
