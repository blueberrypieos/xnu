/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <stdint.h>

enum { kMTKUnknown = INT32_MIN, kMTKHot = 85000 };

/* Millidegrees Celsius, or kMTKUnknown when the chip cannot be watched. */
int MTKThermalHottest(void);
int MTKThermalGPU(void);
int MTKThermalRestAt(void);
void MTKThermalCPUsSlow(bool can);
