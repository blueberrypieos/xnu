/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <PieGPIOKernel.h>

template <unsigned N, unsigned F> static IORegistryEntry *
QcomPinGroup(const char (&pins)[N], const char (&function)[F], uint32_t drive)
{
	IORegistryEntry *group = OSTypeAlloc(IORegistryEntry);
	uint32_t strength = OSSwapHostToBigInt32(drive);
	if (group != NULL && (!group->init() || !group->setProperty("pins", (void *)pins, N) ||
	    !group->setProperty("function", (void *)function, F) || !group->setProperty("bias-disable", true) ||
	    !group->setProperty("drive-strength", &strength, sizeof(strength)))) {
		OSSafeReleaseNULL(group);
	}
	return group;
}
