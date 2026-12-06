/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef PIE_BOOT_DISPLAY_INTERNAL_H
#define PIE_BOOT_DISPLAY_INTERNAL_H

#include "../../pie/display.h"
#include <pexpert/pexpert.h>

void PIEBootDisplayInitialize(void);
int RKBootDisplayCapture(const PE_Video *video, pie_boot_display_t *outputs,
    pie_boot_display_recovery_t *recoveries, uint32_t *count);

#endif
