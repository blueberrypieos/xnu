/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The MT8189 kernel's drivers, for KernelConfigTables.cpp.
 */

    "   {"
    "     'IOClass'         = RPiPlatformExpert;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IONameMatch'     = 'mediatek,mt8189';"
    "     'IOProbeScore'    = 1000:32;"
    "   },"
    "   {"
    "     'IOClass'         = XHCIController;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'mediatek,mt8189-xhci';"
    "   },"
