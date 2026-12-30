/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _DEV_EVDEV_EVDEV_MOTOR_H
#define _DEV_EVDEV_EVDEV_MOTOR_H

#include <sys/cdefs.h>
#include <stdbool.h>
#include <stdint.h>

__BEGIN_DECLS

/*
 * The board's vibration motor, for the device that has EVDEV_FLAG_MOTOR.
 * set runs it at a level of 1 to 0xffff, or stops it with 0. It is called
 * with a mutex held, only when the level changes. The time that an effect
 * takes stands still in a suspend, so the driver itself stops the motor
 * before one. The motor stays for good.
 * False if there is one already.
 */
typedef void (*evdev_motor_set_t)(void *arg, uint16_t level);
bool evdev_motor_register(evdev_motor_set_t set, void *arg);

__END_DECLS

#endif
