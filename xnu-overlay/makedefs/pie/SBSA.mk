# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

PIE_MACHINE_CONFIGS += SBSA
MACHINE_FLAGS_ARM64_SBSA = -DARM64_BOARD_CONFIG_SBSA -DPIE_BOARD_HEADER='"pexpert/arm64/SBSA.h"' -mcpu=neoverse-n1
