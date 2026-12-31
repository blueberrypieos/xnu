# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

PIE_MACHINE_CONFIGS += SM8250
MACHINE_FLAGS_ARM64_SM8250 = -DARM64_BOARD_CONFIG_SM8250 -DPIE_BOARD_HEADER='"pexpert/arm64/SM8250.h"' -mcpu=cortex-a55
