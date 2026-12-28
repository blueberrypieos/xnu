# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

PIE_MACHINE_CONFIGS += H700
MACHINE_FLAGS_ARM64_H700 = -DARM64_BOARD_CONFIG_H700 -mcpu=cortex-a53 -mfix-cortex-a53-835769
