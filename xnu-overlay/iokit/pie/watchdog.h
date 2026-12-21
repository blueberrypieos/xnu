/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/watchdog.h>: the kernel's own use of the Raspberry Pi's PM
 * watchdog, for the driver that takes it over, from the
 * com.blueberrypieos.kpi.platform symbol set (config/PIE.exports);
 * iokit/Drivers/rpi/RPiWatchdogEarly.cpp implements it. C linkage.
 *
 * From the moment IOKit publishes the PM block (brcm,bcm2835-pm-wdt,
 * brcm,bcm2711-pm, brcm,bcm2712-pm), the kernel arms the watchdog for 15 s
 * and sets it again every second, unless the firmware is not the
 * VideoCore's (QEMU's, whose model resets at once when armed) or the
 * boot-arg pie_watchdog is 0: a hang before PIEWatchdog.kext loads
 * resets the board too. The PM block's nub says who has it in its
 * WatchdogOwner property: kernel, kext or none.
 *
 * Whoever has it, a halt disarms it (a halted board must stay halted), and
 * a panic sets it to a full 15 s once, as the panic begins: a panic that
 * never reboots resets the board then.
 *
 * With the boot-arg pie_watchdog_boot=N, N seconds from 60 to 86400, the
 * kernel panics unless user space checks in through IOWatchDogTimer
 * within N seconds of boot, armed or not. The driver takes the deadline
 * over as it starts, as a check-in due then. N=0 turns it off. Any
 * other value outside 60 to 86400, or not a number, gives 86400.
 * With pie_trial=1, a valid pie_root and explicit 60 to 86400 second
 * deadline are required, and pie_watchdog must be 1 or absent. The kernel
 * keeps that absolute deadline through driver takeover and every user
 * check-in. Reboot before it expires. A trial whose watchdog is not armed
 * within 60 s is denied: the pool's bootfs boots, without the deadline.
 * The driver never disarms a trial's watchdog.
 */

#ifndef _PIE_WATCHDOG_H_
#define _PIE_WATCHDOG_H_

#include <sys/cdefs.h>
#include <stdbool.h>
#include <stdint.h>

__BEGIN_DECLS

/*
 * The driver has the watchdog from now on: the kernel stops setting it
 * (waiting for a set that is running) and leaves the hardware as it is.
 * True if the kernel had it armed. May block; not from an interrupt.
 */
bool pie_watchdog_takeover(void);

/*
 * The driver gives it back as it stops. With armed, the kernel arms it
 * again and sets it every second, and returns true; false if it will not
 * (QEMU's firmware, pie_watchdog=0, no PM block): the driver disarms it
 * itself. Without armed, the kernel leaves it alone (false).
 */
bool pie_watchdog_handback(bool armed);

/*
 * The boot deadline, in mach_absolute_time units, for the driver to take
 * over. *seconds gets its length. It returns 0 if there is none. The
 * kernel no longer checks it once this has returned it, so the driver
 * keeps the same deadline. Protected trials return zero and keep their
 * deadline in the kernel.
 */
uint64_t pie_watchdog_boot_deadline(uint32_t *seconds);

/*
 * The driver gives back a boot deadline still due, before
 * pie_watchdog_handback, as it stops. The kernel checks it again.
 */
void pie_watchdog_boot_restore(uint64_t deadline, uint32_t seconds);

/*
 * True from the start of a protected trial boot, pie_trial=1, once the
 * kernel has its watchdog: the driver keeps the watchdog armed and refuses
 * to disarm it.
 */
bool pie_watchdog_trial(void);

/*
 * ZFS asks before it selects a trial root. 1: the trial's deadline runs
 * and the hardware watchdog is armed, by the kernel or the driver; the
 * trial root boots. 0: the trial is denied; the deadline is dropped and
 * bootfs boots. -1: neither yet. With final, -1 becomes a denial. The
 * first answer of 1 or 0 holds for the boot.
 */
int pie_watchdog_trial_select(bool final);

/*
 * The driver says whether its arm took effect in the hardware, after
 * every arm and disarm. A trial counts the driver's watchdog only then.
 */
void pie_watchdog_kext_armed(bool armed);

__END_DECLS

#endif /* _PIE_WATCHDOG_H_ */
