/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The disk that the boot loader was started from: /chosen pieboot,start-disk,
 * three big-endian cells. They are the PCI segment, the function as
 * bus << 16 | device << 8 | function, and the NVMe namespace or 0. The loader
 * sets it only for a disk that has the PCI function to itself.
 */
#ifndef _PIE_START_DISK_H_
#define _PIE_START_DISK_H_

#include "trial_boot.h"

struct pie_start_disk {
	uint32_t segment, location, nsid;
};

/* Return 1 with the disk, or 0 for a property that is absent or not one. */
static inline int
pie_start_disk_parse(const void *property, size_t length, struct pie_start_disk *disk)
{
	const uint8_t *p = (const uint8_t *)property;
	uint32_t cells[3];
	if (p == NULL || length != sizeof(cells)) return 0;
	for (int i = 0; i < 3; i++, p += 4)
		cells[i] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
	if (cells[0] > 0xffff || cells[1] > 0xffffff || (cells[1] & 0xff) > 7 ||
	    (cells[1] >> 8 & 0xff) > 31 || cells[2] == 0xffffffff) return 0;
	disk->segment = cells[0];
	disk->location = cells[1];
	disk->nsid = cells[2];
	return 1;
}

/* Whether a disk's function and namespace, 0 if it has none, are those of the start disk. */
static inline int
pie_start_disk_is(const struct pie_start_disk *disk, uint32_t segment, uint32_t location, uint32_t nsid)
{
	return disk->segment == segment && disk->location == location &&
	    (disk->nsid == 0 || nsid == 0 || disk->nsid == nsid);
}

/* Whether the boot-args leave the root's disk open: rd and rootdev are absent, or uuid. */
static inline int
pie_start_disk_applies(const char *args)
{
	static const char *const keys[] = { "rd", "rootdev" };
	for (int i = 0; i < 2; i++) {
		char value[5];
		int found = pie_boot_arg_value(args, keys[i], value, sizeof(value));
		if (found == PIE_BOOT_ARG_ABSENT) continue;
		if (found != PIE_BOOT_ARG_PRESENT || value[0] != 'u' || value[1] != 'u' ||
		    value[2] != 'i' || value[3] != 'd') return 0;
	}
	return 1;
}

#endif
