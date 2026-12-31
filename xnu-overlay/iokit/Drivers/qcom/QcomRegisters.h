/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>

#include "../rockchip/RKSoC.h"
#include "../rpi/RPiPlatform.h"

struct QcomRegisters {
	IOMemoryMap *map;
	volatile uint32_t *words;

	bool open(IOPhysicalAddress base, IOPhysicalLength size)
	{
		IODeviceMemory *range = IODeviceMemory::withRange(base, size);
		map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(range);
		words = map != NULL ? (volatile uint32_t *)map->getVirtualAddress() : NULL;
		return words != NULL;
	}

	bool openNode(IORegistryEntry *node, IOPhysicalAddress base, IOPhysicalLength size)
	{
		map = RKMapNode(node);
		if (map == NULL || map->getPhysicalAddress() != base || map->getLength() < size) {
			return false;
		}
		words = (volatile uint32_t *)map->getVirtualAddress();
		return words != NULL;
	}

	void close(void)
	{
		OSSafeReleaseNULL(map);
		words = NULL;
	}

	uint32_t read(uint32_t off) { return words[off / 4]; }
	void write(uint32_t off, uint32_t value) { words[off / 4] = value; }
	void wait(uint32_t us) { IODelay(us); }

	bool change(uint32_t off, uint32_t clear, uint32_t set)
	{
		write(off, (read(off) & ~clear) | set);
		return (read(off) & (clear | set)) == set;
	}
};

static inline bool
QcomNodeEnabled(IORegistryEntry *node)
{
	OSData *status = OSDynamicCast(OSData, node->getProperty("status"));
	if (status == NULL) {
		return true;
	}
	const char *s = (const char *)status->getBytesNoCopy();
	size_t n = strnlen(s, status->getLength());
	return (n == 4 && !strncmp(s, "okay", 4)) || (n == 2 && !strncmp(s, "ok", 2));
}

static inline bool
QcomNodeCompatible(IORegistryEntry *node, const char *name)
{
	OSData *list = OSDynamicCast(OSData, node->getProperty("compatible"));
	if (list == NULL) {
		return false;
	}
	const char *s = (const char *)list->getBytesNoCopy();
	size_t left = list->getLength(), length = strlen(name);
	while (left != 0) {
		size_t n = strnlen(s, left);
		if (n == left) {
			break;
		}
		if (n == length && !memcmp(s, name, n)) {
			return true;
		}
		s += n + 1;
		left -= n + 1;
	}
	return false;
}

static inline IORegistryEntry *
QcomCopyNode(const char *name)
{
	OSArray *nodes = RPiDTFindCompatible(name);
	IORegistryEntry *node = NULL;
	for (unsigned i = 0; nodes != NULL && i < nodes->getCount(); i++) {
		IORegistryEntry *entry = OSDynamicCast(IORegistryEntry, nodes->getObject(i));
		if (entry != NULL && QcomNodeEnabled(entry)) {
			node = entry;
			node->retain();
			break;
		}
	}
	OSSafeReleaseNULL(nodes);
	return node;
}
