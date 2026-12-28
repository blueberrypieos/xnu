/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The server kernel's drivers, for KernelConfigTables.cpp.
 */

    "   {"
    "     'IOClass'         = RPiPlatformExpert;"
    "     'IOProviderClass' = IOPlatformExpertDevice;"
    "     'IONameMatch'     = 'pie,sbsa';"
    "     'IOProbeScore'    = 1000:32;"
    "   },"
    "   {"
    "     'IOClass'         = SBSAPCIe;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'pci-host-ecam-generic';"
    "   },"
    "   {"
    "     'IOClass'         = SBSAPowerButton;"
    "     'IOProviderClass' = IOPlatformDevice;"
    "     'IONameMatch'     = 'arm,pl061';"
    "   },"
