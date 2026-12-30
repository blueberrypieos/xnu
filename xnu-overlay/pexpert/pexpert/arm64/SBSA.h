/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * Arm servers and virtual machines, whose device tree pieboot makes from
 * ACPI tables: GICv3 with an ITS, PCI Express with ECAM, PSCI, and cores
 * from the Neoverse N1 on, with 16K pages, LSE and PAN.
 */

#ifndef _PEXPERT_ARM64_SBSA_H
#define _PEXPERT_ARM64_SBSA_H

#define SBSA                      1

#define NO_MONITOR                1
#define NO_ECORE                  1
#define NO_CPU_OVRD               1

#define CORTEX_A76                1
#define CORTEX_REPEAT_TLBI        1

#define __ARM_16K_PG__            1
#define __ARM_PAN_AVAILABLE__     1
#define __ARM_48BIT_PA_SPACE__    1

#include <pexpert/arm64/cortex_arm64_common.h>

#define ARM_VM_PAGE_IS_HW_PAGE    1

#define HAS_PIE_GIC_V3            1
#define HAS_PIE_GIC_ITS           1
#define HAS_PIE_FAST_COUNTER      1
#define USE_APPLEARMSMP           1

#define MAX_L2_CLINE              6
#define MAX_CPUS                  32
#define MAX_CPU_CLUSTERS          1

#define NO_XNU_PLATFORM_ERROR_HANDLER 1

/* Network disks may stall for minutes. */
#define PIE_NVME_IO_TIMEOUT_S     255
#define PIE_NVME_ADMIN_TIMEOUT_S  60

#define PIE_CONFIG_TABLE          "Drivers/sbsa/SBSAConfigTable.h"
/* PCI functions have no interrupt pins here, which the xHCI driver needs. */
#define PIE_NO_PCI_XHCI           1

#ifndef ASSEMBLER
#define PL011_UART
#define DW8250_UART
#endif

#endif
