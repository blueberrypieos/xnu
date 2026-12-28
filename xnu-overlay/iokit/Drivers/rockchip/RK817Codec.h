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
 * end. While BOOST may be on, a burst goes only in a pause of the follower
 * that began after a check without USB power, one in each pause, and only
 * while its longest time still fits into the pause. It does not go while
 * the battery is polled, as it would wait for the bus then. So every burst
 * ends before the next check is due.
 *
 * In a suspend no request waits. It goes only once held says that BOOST is
 * known to be off and is not turned on: the follower has read it off for
 * this suspend, or there is no follower and it read off last.
 */
struct RK817CodecSlot {
	uint64_t until;
	bool open, polling, suspended, held;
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

/* As the follower's pause begins: clear says its check read no USB power, due is when the pause ends. */
static inline void
RK817CodecPause(struct RK817CodecSlot *slot, bool clear, uint64_t due, uint64_t burst)
{
	slot->open = clear && due > burst;
	slot->until = slot->open ? due - burst : 0;
}

/* As the follower's pause ends, before its next check. */
static inline void
RK817CodecCheck(struct RK817CodecSlot *slot)
{
	slot->open = false;
}

/* As a suspend begins: BOOST has not read off for it yet. */
static inline void
RK817CodecSuspend(struct RK817CodecSlot *slot)
{
	slot->suspended = true;
	slot->held = false;
}

/* As BOOST is known to be off for the suspend that holds it now. */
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
 * What a request does now: stopping as the driver stops, off as every
 * switch that follows the USB power reads off, end when the request gives
 * up. RK817CodecGo takes the slot. RK817CodecWait is until end, or until
 * the slot or one of these changes.
 */
static inline enum RK817CodecStep
RK817CodecNext(struct RK817CodecSlot *slot, bool stopping, bool off, uint64_t now, uint64_t end)
{
	if (stopping) {
		return RK817CodecNotReady;
	}
	if (slot->suspended) {
		return slot->held ? RK817CodecGo : RK817CodecNotReady;
	}
	if (off) {
		return RK817CodecGo;
	}
	if (slot->open && !slot->polling && now <= slot->until) {
		slot->open = false;
		return RK817CodecGo;
	}
	return now >= end ? RK817CodecBusy : RK817CodecWait;
}

#endif
