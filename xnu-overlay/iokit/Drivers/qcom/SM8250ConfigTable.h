/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The SM8250 kernel's drivers, for KernelConfigTables.cpp.
 */

    "   {"
    "     'IOClass'         = RPiPlatformExpert;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IONameMatch'     = ('qcom,sm8250', 'qcom,kona');"
    "     'IOProbeScore'    = 1000:32;"
    "   },"
    "   {"
    "     'IOClass'         = QcomSDHCI;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'qcom,sdhci-msm-v5';"
    "   },"
