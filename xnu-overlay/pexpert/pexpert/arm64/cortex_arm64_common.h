/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _PEXPERT_ARM64_CORTEX_ARM64_COMMON_H
#define _PEXPERT_ARM64_CORTEX_ARM64_COMMON_H

#define __ARM_ARCH__                         8
#define __ARM_VMSA__                         8
#define __ARM_VFP__                          4
#define __ARM_DEBUG__                        7
#define __ARM_ENABLE_SWAP__                  1

#define ARM_ARCH_TIMER
#define ARM_WFI_KEEPS_CACHES                 1

/*
 * The bits of the physical addresses of DMA memory for USB 3 controllers and
 * PCI functions. A machine whose memory starts at 2 GB sets another mask in
 * its board header, before it includes this file.
 */
#ifndef PIE_DMA_MASK
#define PIE_DMA_MASK                         0x7fffffffULL
#endif

#define CPU_PHYS_ID_MASK                     0xffffff

#define CPU_VERSION_A0                       0x00
#define CPU_VERSION_A1                       0x01
#define CPU_VERSION_B0                       0x10
#define CPU_VERSION_B1                       0x11
#define CPU_VERSION_C0                       0x20
#define CPU_VERSION_UNKNOWN                  0xff

#endif
