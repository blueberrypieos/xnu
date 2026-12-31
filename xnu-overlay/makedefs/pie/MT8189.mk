# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

PIE_MACHINE_CONFIGS += MT8189
MACHINE_FLAGS_ARM64_MT8189 = -DARM64_BOARD_CONFIG_MT8189 -DPIE_BOARD_HEADER='"pexpert/arm64/MT8189.h"' -mcpu=cortex-a55
