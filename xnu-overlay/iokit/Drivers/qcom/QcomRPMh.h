/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_QCOMRPMH_H
#define _IOKIT_QCOM_QCOMRPMH_H

#include <stdint.h>

/*
 * One of the PMIC's regulators, by its name in the firmware's command
 * database ("ldoc9"), on at millivolts, or off with 0. RPMh, the SoC's power
 * controller, adds up the requests of every processor, so a regulator that
 * another one needs stays on. A regulator that kRegulators does not list, or
 * a voltage outside its limits there, is refused. False if the request was
 * refused or did not complete. May sleep.
 */
bool QcomRPMhSetRegulator(const char *name, uint32_t millivolts);

#endif
