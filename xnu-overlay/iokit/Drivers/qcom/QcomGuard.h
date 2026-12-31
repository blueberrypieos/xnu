/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef QCOM_GUARD_H
#define QCOM_GUARD_H

#include <stdint.h>

enum {
	kQcomBatteryHaltMillivolt = 3450,
	kQcomBatteryDrain         = 50,
};

struct QcomBatteryReading {
	int percent, millivolt, milliampere, external;
};

static inline bool
QcomBatteryLow(const QcomBatteryReading &now, int limit)
{
	bool weak = now.millivolt > 0 && now.millivolt < kQcomBatteryHaltMillivolt;
	if (limit <= 0) {
		return false;
	}
	if (now.external == 0) {
		return weak || (now.percent >= 0 && now.percent <= limit);
	}
	return now.milliampere <= -kQcomBatteryDrain && (weak || now.percent == 0);
}

void QcomHalt(bool emergency, const char *reason);

#endif
