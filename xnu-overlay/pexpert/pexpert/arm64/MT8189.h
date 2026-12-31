/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The MT8189: six Cortex-A55 r2p0 and two Cortex-A78 r1p0, and GICv3. Its
 * serial ports have no driver: the RAM console has the kernel's messages.
 */

#ifndef _PEXPERT_ARM64_MT8189_H
#define _PEXPERT_ARM64_MT8189_H

#define MT8189                    1

#define NO_MONITOR                1
#define NO_ECORE                  1
#define NO_CPU_OVRD               1

#define CORTEX_A55                1
#define CORTEX_REPEAT_TLBI        1

#define __ARM_16K_PG__            1
#define __ARM_PAN_AVAILABLE__     1

#include <pexpert/arm64/cortex_arm64_common.h>

#define ARM_VM_PAGE_IS_HW_PAGE    1

#define HAS_PIE_GIC_V3            1
#define USE_APPLEARMSMP           1

#define MAX_L2_CLINE              6
#define MAX_CPUS                  8
#define MAX_CPU_CLUSTERS          1

#define NO_XNU_PLATFORM_ERROR_HANDLER 1

#define PIE_CONFIG_TABLE          "Drivers/mediatek/MT8189ConfigTable.h"
#define PIE_WATCHDOG_NAMES        "'mediatek,mt8189-wdt'"

#endif
