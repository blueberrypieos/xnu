/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_RK817_BUCK_H
#define _PIE_RK817_BUCK_H

#include <stdint.h>

static inline uint32_t
RK817BuckMicrovolt(uint8_t selector)
{
	uint32_t code = selector & 0x7f;
	if (code <= 80) return 500000U + 12500U * code;
	if (code >= 89) return 2400000U;
	return 1500000U + 100000U * (code - 80U);
}

#endif
