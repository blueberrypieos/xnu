/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_QCOMDUMP_H
#define _IOKIT_QCOM_QCOMDUMP_H

#define PIE_QCOM_WATCHDOGS "('qcom,kpss-wdt', 'qcom,msm-watchdog')"

/*
 * Turns the firmware's memory dump off, which it can make after a crash or
 * a watchdog's bite, and write to internal storage. Reads back what can be
 * read, and logs it. The sysctl hw.firmware_dump has the result: it starts
 * with "off" if the dump mode reads back as 0, the target as USB, and the
 * firmware took the call that turns its debug image off. The boot-arg
 * pie_firmware_dump=1 leaves all of it as the firmware set it.
 */
void QcomDumpOff(void);
/* Sets the dump mode to 0 once more, before a halt or a restart. */
void QcomDumpOffAgain(void);

/* Turns the watchdog off if the boot loader left it on. */
void QcomWatchdogOff(void);

#endif
