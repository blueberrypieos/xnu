/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * Force feedback for the board's one vibration motor, with the ioctls and
 * events of Linux. Only FF_RUMBLE effects. The strongest of the effects
 * that play sets the motor's level, as does the stronger of an effect's two
 * magnitudes.
 */

#include <sys/param.h>

#include "evdev_compat.h"
#include "evdev.h"
#include "evdev_motor.h"
#include "evdev_private.h"
#include "input.h"

#define FF_EFFECTS      16
#define FF_PER_CLIENT   8
/* An effect that no program renews runs the motor this long at most, its delays not counted. */
#define FF_LONGEST_MS   10000

struct ff_slot {
	struct evdev_client *owner;             /* NULL: free */
	uint16_t level;
	uint32_t length_ms, delay_ms;           /* a length of 0 has no end */
	uint32_t rounds;                        /* 0: does not play */
	uint64_t began_ms;
};

static LCK_MTX_DECLARE(ff_mtx, &evdev_lck_grp);
static struct ff_slot ff_slots[FF_EFFECTS];
static evdev_motor_set_t ff_motor;
static void *ff_motor_arg;
static uint16_t ff_level;
static thread_call_t ff_call;

static uint64_t
ff_now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return (ns / NSEC_PER_MSEC);
}

/* A slot's level now, and in how many ms that may change; 0 if it has ended. */
static uint16_t
ff_slot_level(const struct ff_slot *slot, uint64_t now, uint64_t *next)
{
	uint64_t t = now - slot->began_ms, phase = t;
	uint64_t end = (uint64_t)slot->delay_ms + FF_LONGEST_MS;
	uint64_t round = (uint64_t)slot->delay_ms + slot->length_ms;

	if (slot->length_ms != 0) {
		uint64_t runs = MIN((uint64_t)slot->length_ms * slot->rounds,
		    FF_LONGEST_MS);
		uint64_t before = (runs - 1) / slot->length_ms;

		end = before * round + slot->delay_ms +
		    (runs - before * slot->length_ms);
		phase = t % round;
	}
	if (t >= end) {
		*next = 0;
		return (0);
	}
	if (phase < slot->delay_ms) {
		*next = MIN(slot->delay_ms - phase, end - t);
		return (0);
	}
	*next = slot->length_ms != 0 ? MIN(round - phase, end - t) : end - t;
	return (slot->level);
}

static void
ff_update(void)
{
	uint64_t now = ff_now_ms(), soonest = UINT64_MAX, next, deadline;
	uint16_t level = 0;

	LCK_MTX_ASSERT(&ff_mtx, LCK_MTX_ASSERT_OWNED);
	for (int i = 0; i < FF_EFFECTS; i++) {
		struct ff_slot *slot = &ff_slots[i];

		if (slot->owner == NULL || slot->rounds == 0)
			continue;
		level = MAX(level, ff_slot_level(slot, now, &next));
		if (next == 0)
			slot->rounds = 0;
		else
			soonest = MIN(soonest, next);
	}
	/* The timer first: a motor that runs always has an end. */
	if (soonest != UINT64_MAX) {
		clock_interval_to_deadline((uint32_t)soonest, NSEC_PER_MSEC,
		    &deadline);
		thread_call_enter_delayed(ff_call, deadline);
	} else
		thread_call_cancel(ff_call);
	if (level != ff_level) {
		ff_level = level;
		ff_motor(ff_motor_arg, level);
	}
}

static void
ff_timer(thread_call_param_t p0, thread_call_param_t p1)
{

	(void)p0;
	(void)p1;
	lck_mtx_lock(&ff_mtx);
	ff_update();
	lck_mtx_unlock(&ff_mtx);
}

bool
evdev_motor_register(evdev_motor_set_t set, void *arg)
{
	bool done = false;

	lck_mtx_lock(&ff_mtx);
	if (ff_motor == NULL) {
		ff_call = thread_call_allocate(ff_timer, NULL);
		if (ff_call != NULL) {
			ff_motor_arg = arg;
			ff_motor = set;
			done = true;
		}
	}
	lck_mtx_unlock(&ff_mtx);
	return (done);
}

/* The motor may start after the device that has it, so it is asked for each time. */
bool
evdev_ff_present(struct evdev_dev *evdev)
{
	bool present;

	if (!bit_test(evdev->ev_flags, EVDEV_FLAG_MOTOR))
		return (false);
	lck_mtx_lock(&ff_mtx);
	present = ff_motor != NULL;
	lck_mtx_unlock(&ff_mtx);
	return (present);
}

int
evdev_ff_effects(struct evdev_dev *evdev)
{

	return (evdev_ff_present(evdev) ? FF_PER_CLIENT : 0);
}

static struct ff_slot *
ff_owned(struct evdev_client *client, int id)
{

	if (id < 0 || id >= FF_EFFECTS || ff_slots[id].owner != client)
		return (NULL);
	return (&ff_slots[id]);
}

/* Adds an effect with the id -1, and sets its id; or changes the one with that id. */
int
evdev_ff_upload(struct evdev_dev *evdev, struct evdev_client *client,
    struct ff_effect *effect)
{
	struct ff_slot *slot = NULL;
	int count = 0, ret = 0;

	if (!evdev_ff_present(evdev))
		return (ENOTTY);
	if (effect->type != FF_RUMBLE)
		return (EINVAL);

	lck_mtx_lock(&ff_mtx);
	if (client->ec_ff_ended) {
		ret = ENODEV;
		goto out;
	}
	if (effect->id == -1) {
		for (int i = FF_EFFECTS - 1; i >= 0; i--) {
			if (ff_slots[i].owner == NULL)
				slot = &ff_slots[i];
			else if (ff_slots[i].owner == client)
				count++;
		}
		if (slot == NULL || count >= FF_PER_CLIENT) {
			ret = ENOSPC;
			goto out;
		}
		bzero(slot, sizeof(*slot));
		slot->owner = client;
		effect->id = (int16_t)(slot - ff_slots);
	} else if ((slot = ff_owned(client, effect->id)) == NULL) {
		ret = EINVAL;
		goto out;
	}
	slot->level = MAX(effect->u.rumble.strong_magnitude,
	    effect->u.rumble.weak_magnitude);
	slot->length_ms = effect->replay.length;
	slot->delay_ms = effect->replay.delay;
	/* One that plays starts over as the new one. */
	if (slot->rounds != 0) {
		slot->began_ms = ff_now_ms();
		ff_update();
	}
out:
	lck_mtx_unlock(&ff_mtx);
	return (ret);
}

int
evdev_ff_erase(struct evdev_client *client, int id)
{
	struct ff_slot *slot;

	lck_mtx_lock(&ff_mtx);
	slot = ff_owned(client, id);
	if (slot != NULL) {
		slot->owner = NULL;
		ff_update();
	}
	lck_mtx_unlock(&ff_mtx);
	return (slot != NULL ? 0 : EINVAL);
}

/* An EV_FF event that a program writes: plays an effect that many times, or stops it with 0. */
void
evdev_ff_play(struct evdev_client *client, uint16_t id, int32_t rounds)
{
	struct ff_slot *slot;

	lck_mtx_lock(&ff_mtx);
	slot = ff_owned(client, id);
	if (slot != NULL) {
		slot->rounds = rounds > 0 ? (uint32_t)rounds : 0;
		slot->began_ms = ff_now_ms();
		ff_update();
	}
	lck_mtx_unlock(&ff_mtx);
}

/* For a client that goes, however it does: its effects go with it, and it gets no others. */
void
evdev_ff_release(struct evdev_client *client)
{
	bool had = false;

	lck_mtx_lock(&ff_mtx);
	client->ec_ff_ended = true;
	for (int i = 0; i < FF_EFFECTS; i++) {
		if (ff_slots[i].owner == client) {
			ff_slots[i].owner = NULL;
			had = true;
		}
	}
	if (had)
		ff_update();
	lck_mtx_unlock(&ff_mtx);
}
