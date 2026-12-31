/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_SPMI_H
#define _IOKIT_QCOM_SPMI_H

#include <IOKit/IOTypes.h>

IOReturn QcomSPMIRead(uint8_t sid, uint16_t address, void *data, size_t length, bool starting = false);

IOReturn QcomSPMIWrite(uint8_t sid, uint16_t address, uint8_t value);

#endif
