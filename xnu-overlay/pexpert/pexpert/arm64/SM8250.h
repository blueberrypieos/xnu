/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The SM8250: four Cortex-A55 and four Cortex-A77 r1p0, GICv3, and memory
 * from 2 GB on.
 */

#ifndef _PEXPERT_ARM64_SM8250_H
#define _PEXPERT_ARM64_SM8250_H

#define SM8250                    1

#define NO_MONITOR                1
#define NO_ECORE                  1
#define NO_CPU_OVRD               1

#define CORTEX_A55                1
#define CORTEX_REPEAT_TLBI        1
#define CORTEX_A77_ERRATUM_1508412 1

#define __ARM_16K_PG__            1
#define __ARM_PAN_AVAILABLE__     1

#define PIE_DMA_MASK              0xffffffffULL

#include <pexpert/arm64/cortex_arm64_common.h>

#define ARM_VM_PAGE_IS_HW_PAGE    1

#define HAS_PIE_GIC_V3            1
#define USE_APPLEARMSMP           1

#define MAX_L2_CLINE              6
#define MAX_CPUS                  8
#define MAX_CPU_CLUSTERS          1

#define NO_XNU_PLATFORM_ERROR_HANDLER 1

/* A reset loses three of every four 256-byte blocks of the panic region. */
#define PANIC_REGION_TWICE        1

#define PIE_CONFIG_TABLE          "Drivers/qcom/SM8250ConfigTable.h"

#endif
