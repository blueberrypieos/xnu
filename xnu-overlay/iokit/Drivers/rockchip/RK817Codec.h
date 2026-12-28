/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_RK817_CODEC_SLOT_H
#define _PIE_RK817_CODEC_SLOT_H

#include <stdbool.h>
#include <stdint.h>
#include "PieRK817Codec.h"

/*
 * When a codec request may use the bus. Times are in one unit, any, and
 * every call is made under the driver's lock, which a burst holds to its
 * end. While a check is due none goes. While BOOST may be on, a burst goes
 * only in a pause of the follower that began after a check without USB
 * power, one in each pause, and only while its longest time still fits into
 * the pause. So every such burst ends before the next check is due.
 *
 * In a suspend no request waits. It is refused until held says that BOOST is
 * off and is not turned on: the follower has read it off for this suspend,
 * or there is no BOOST to switch. From then on no check is due and BOOST
 * reads off, so it goes at once.
 */
struct RK817CodecSlot {
	uint64_t until;
	bool open, suspended, held;
};

enum RK817CodecStep { RK817CodecGo, RK817CodecWait, RK817CodecNotReady, RK817CodecBusy };

enum { RK817_CODEC_FIRST = 0x12, RK817_CODEC_LAST = 0x4f };

static inline bool
RK817CodecValid(const struct PieRK817CodecRequest *request)
{
	return request->version == kPieRK817CodecVersion && request->size == sizeof(*request) &&
	    request->reserved == 0 && request->write <= 1 && request->count >= 1 &&
	    request->count <= kPieRK817CodecValues && request->first >= RK817_CODEC_FIRST &&
	    (uint32_t)request->first + request->count - 1 <= RK817_CODEC_LAST;
}

/* The longest burst at a bus rate, failed or not, as RKI2C's waits end it: 17.68 ms at 100 kHz. */
static inline uint32_t
RK817CodecBurstMicroseconds(uint32_t hz)
{
	return 2 * (2000 + (uint32_t)((kPieRK817CodecValues + 3) * 9 * 4 * 1000000ULL / hz));
}

/* As the follower's pause begins: clear says its check could read BOOST, and read no USB power. end is the pause's. */
static inline void
RK817CodecPause(struct RK817CodecSlot *slot, bool clear, uint64_t end, uint64_t burst)
{
	slot->open = clear && end > burst;
	slot->until = slot->open ? end - burst : 0;
}

/* As a suspend begins: without says that there is no BOOST to switch. Else it has not read off for this suspend yet. */
static inline void
RK817CodecSuspend(struct RK817CodecSlot *slot, bool without)
{
	slot->suspended = true;
	slot->held = without;
}

/* As BOOST has read off for the suspend that holds it now. */
static inline void
RK817CodecHeld(struct RK817CodecSlot *slot)
{
	slot->held = true;
}

/* As the suspend ends, in one hold of the lock with the follower let go, which may turn BOOST on again. */
static inline void
RK817CodecResume(struct RK817CodecSlot *slot)
{
	slot->suspended = false;
}

/*
 * What a request does now: stopping as the driver stops, due while a check
 * is due, off as BOOST reads off, end when the request gives up. Once that
 * has come it gets no slot. RK817CodecGo takes the slot. RK817CodecWait is
 * until end, or until one of these changes.
 */
static inline enum RK817CodecStep
RK817CodecNext(struct RK817CodecSlot *slot, bool stopping, bool due, bool off, uint64_t now, uint64_t end)
{
	if (stopping || (slot->suspended && !slot->held)) {
		return RK817CodecNotReady;
	}
	if (now >= end) {
		return RK817CodecBusy;
	}
	if (due) {
		return RK817CodecWait;
	}
	if (off) {
		return RK817CodecGo;
	}
	if (slot->open && now <= slot->until) {
		slot->open = false;
		return RK817CodecGo;
	}
	return RK817CodecWait;
}

#endif
