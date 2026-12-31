/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_QCOMSMMU_H
#define _IOKIT_QCOM_QCOMSMMU_H

#include <stdint.h>

/* What letting a stream through changed, for the log. */
struct QcomSMMUStream {
	uint32_t entry;
	uint32_t before, now;
};

/*
 * Lets a device's DMA, known by its stream number, through the application
 * processors' SMMU untranslated. NULL, or what went wrong. May sleep.
 */
const char *QcomSMMUPassStream(uint16_t stream, QcomSMMUStream *result);
/* Logs a stream, and the last fault of any. */
void QcomSMMULog(const char *who, const QcomSMMUStream *stream);

#endif
