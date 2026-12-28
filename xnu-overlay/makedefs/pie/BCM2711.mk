# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

PIE_MACHINE_CONFIGS += BCM2711
MACHINE_FLAGS_ARM64_BCM2711 = -DARM64_BOARD_CONFIG_BCM2711 -mcpu=cortex-a72+nocrypto
