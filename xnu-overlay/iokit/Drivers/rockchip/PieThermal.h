/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_THERMAL_H
#define _PIE_THERMAL_H

#include <stdint.h>

/*
 * callPlatformFunction(kPieThermalRead, false, &snapshot, NULL, NULL, NULL)
 * on the kPieThermalServiceClass service, in thread context. Set
 * snapshot.version and snapshot.size first.
 */
#define kPieThermalRead "PieThermalRead"
#define kPieThermalServiceClass "RKTSADC"
#define kPieThermalVersion 1U

enum {
    kPieThermalReady = 0,
    kPieThermalStopped = 1,
    kPieThermalClockUnavailable = 2,
    kPieThermalConversionUnavailable = 3,
    kPieThermalCodeUnavailable = 4,
};

struct PieThermalSnapshot {
    uint32_t version, size, status, valid_channels;
    int32_t milli_celsius[2];
    uint32_t raw[2];
    uint64_t observed_begin_ns, observed_end_ns, sequence;
    uint32_t sensor_hz, converter_hz;
    uint64_t reserved[2];
};

#endif
