/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/proc.h>
#include <sys/reboot.h>
#include <sys/signal.h>

inline void
PIEHalt(bool emergency, const char *reason)
{
	static uint64_t nextHalt;
	static uint32_t urgent;
	if (emergency) {
		if (!os_atomic_cmpxchg(&urgent, 0, 1, acq_rel)) {
			return;
		}
	} else {
		uint64_t next = os_atomic_load(&nextHalt, acquire);
		if (get_system_inshutdown() || get_system_inuserspacereboot() || mach_absolute_time() < next) {
			return;
		}
		uint64_t deadline;
		clock_interval_to_deadline(60000, kMillisecondScale, &deadline);
		if (!os_atomic_cmpxchg(&nextHalt, next, deadline, acq_rel)) {
			return;
		}
	}
	IOLog("PIE: %.96s, %shalting\n", reason, emergency ? "emergency " : "");
	if (emergency) {
		int error = reboot_kernel(RB_HALT | RB_QUICK, NULL);
		if (error != 0) {
			os_atomic_store(&urgent, 0, release);
		}
		IOLog("PIE: emergency halt returned %d\n", error);
	} else {
		proc_signal(1, SIGUSR2);
	}
}
