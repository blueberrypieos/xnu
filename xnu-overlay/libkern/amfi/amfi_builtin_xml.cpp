/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#define IOKIT_ENABLE_SHARED_PTR

#include <string.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSLib.h>
#include <libkern/c++/OSUnserialize.h>

extern "C" bool amfi_builtin_xml_has_true(const char *xml, size_t len, const char *key);

extern "C" bool
amfi_builtin_xml_has_true(const char *xml, size_t len, const char *key)
{
	char *copy;
	bool found = false;

	if (xml == NULL || key == NULL || len == 0 || len > 0x100000) {
		return false;
	}
	copy = (char *)kalloc_data(len + 1, Z_WAITOK);
	if (copy == NULL) {
		return false;
	}
	memcpy(copy, xml, len);
	copy[len] = '\0';
	{
		OSSharedPtr<OSObject> object = OSUnserializeXML(copy, len + 1);
		OSDictionary *dict = OSDynamicCast(OSDictionary, object.get());
		found = dict != NULL && dict->getObject(key) == kOSBooleanTrue;
	}
	kfree_data(copy, len + 1);
	return found;
}
