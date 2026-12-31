/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>

namespace mtkpins {

enum { Count = 182 };

static inline bool
allowed(unsigned pin, const uint8_t *ranges, unsigned bytes)
{
	if (pin >= Count || bytes % 8 != 0 || (bytes && !ranges)) {
		return false;
	}
	for (unsigned i = 0; i < bytes; i += 8) {
		uint32_t fields[2] = {};
		for (unsigned j = 0; j < 8; j++) {
			fields[j / 4] = fields[j / 4] << 8 | ranges[i + j];
		}
		if (pin >= fields[0] && pin - fields[0] < fields[1]) {
			return false;
		}
	}
	return true;
}

static inline bool
availablePins(IORegistryEntry *node, const uint8_t *pins, unsigned count)
{
	OSObject *property = node->getProperty("gpio-reserved-ranges");
	OSData *ranges = OSDynamicCast(OSData, property);
	if (property != NULL && ranges == NULL) {
		return false;
	}
	const uint8_t *data = ranges != NULL ? (const uint8_t *)ranges->getBytesNoCopy() : NULL;
	unsigned size = ranges != NULL ? ranges->getLength() : 0;
	OSObject *copy = node->copyProperty("IOGPIOReservedLines");
	OSDictionary *reserved = OSDynamicCast(OSDictionary, copy);
	bool ok = copy == NULL || reserved != NULL;
	for (unsigned i = 0; ok && i < count; i++) {
		unsigned pin = pins[i];
		char key[12];
		snprintf(key, sizeof(key), "%u", pin);
		ok = allowed(pin, data, size) && (reserved == NULL || reserved->getObject(key) == NULL);
	}
	OSSafeReleaseNULL(copy);
	OSIterator *children = node->getChildIterator(gIODTPlane);
	if (children == NULL) {
		return false;
	}
	IORegistryEntry *child;
	while (ok && (child = OSDynamicCast(IORegistryEntry, children->getNextObject())) != NULL) {
		if (child->getProperty("gpio-hog") == NULL) {
			continue;
		}
		OSData *gpios = OSDynamicCast(OSData, child->getProperty("gpios"));
		if (gpios == NULL || gpios->getLength() % 8 != 0) {
			ok = false;
			break;
		}
		for (unsigned offset = 0; offset < gpios->getLength(); offset += 8) {
			unsigned pin = OSReadBigInt32(gpios->getBytesNoCopy(), offset);
			for (unsigned i = 0; i < count; i++) {
				if (pins[i] == pin) {
					ok = false;
					break;
				}
			}
		}
	}
	children->release();
	return ok;
}

}
