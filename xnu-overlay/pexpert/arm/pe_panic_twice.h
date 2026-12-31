/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * For pe_init.c on boards whose reset loses up to three of every four
 * 256-byte blocks. Keep the pairs of older kernels from the middle of
 * the region and four copies in a row in the last quarter. Only the
 * extra pairs carry the longer count. Use at least two pairs so one
 * count survives. One past capacity marks a cut.
 */

struct panic_block {
	uint32_t magic, index, count, crc;
	uint8_t data[240];
};
#define PANIC_BLOCK_MAGIC 0x54574943    /* TWIC */

static uint32_t
panic_block_crc(const struct panic_block *b)
{
	return (uint32_t)crc32(crc32(0L, b, offsetof(struct panic_block, crc)), b->data, sizeof(b->data));
}

static uint32_t
panic_blocks_max(uint32_t size)
{
	return size / 4 / (4 * (uint32_t)sizeof(struct panic_block));
}

#define PANIC_BLOCK_COPIES 6

static uint32_t
panic_block_place(uint32_t size, uint32_t i, uint32_t copy)
{
	uint32_t quarter = size / 4 / (uint32_t)sizeof(struct panic_block);
	return copy < 2 ? 2 * i + copy : quarter + 4 * i + copy - 2;
}

static void
panic_twice_store(uintptr_t base, uint32_t size, uint32_t length)
{
	struct panic_block *to = (struct panic_block *)(base + size / 2);
	uint32_t count = length == 0 ? 0 : 1 + (length - 1) / (uint32_t)sizeof(to->data);
	uint32_t groups = panic_blocks_max(size), limit = size / 4 / (2 * (uint32_t)sizeof(*to));
	uint32_t head = count < groups ? count : groups;
	if (count > limit) {
		count = limit + 1;
	} else if (count == groups + 1 && count < limit) {
		count++;
	}
	for (uint32_t i = 0; i < count && i < limit; i++) {
		struct panic_block b = { .magic = PANIC_BLOCK_MAGIC, .index = i, .count = i < groups ? head : count };
		uint32_t from = i * (uint32_t)sizeof(b.data);
		uint32_t left = from < length ? length - from : 0;
		if (left) {
			memcpy(b.data, (const void *)(base + from), left < sizeof(b.data) ? left : sizeof(b.data));
		}
		b.crc = panic_block_crc(&b);
		uint32_t copies = i < groups ? PANIC_BLOCK_COPIES : 2;
		for (uint32_t copy = 0; copy < copies; copy++) {
			memcpy(&to[panic_block_place(size, i, copy)], &b, sizeof(b));
		}
	}
}

static void
panic_twice_restore(uintptr_t base, uint32_t size)
{
	const struct panic_block *from = (const struct panic_block *)(base + size / 2);
	uint32_t pairs = size / 2 / (2 * (uint32_t)sizeof(struct panic_block));
	uint32_t groups = panic_blocks_max(size);
	uint32_t count = 0, whole = 0, limit = pairs;
	for (uint32_t i = 0; i < limit && (!count || i < count || count == groups); i++) {
		if (i == groups && count == groups) {
			limit = pairs / 2;
		}
		uint32_t copies = i < groups && count <= groups ? PANIC_BLOCK_COPIES : 2;
		for (uint32_t copy = 0; copy < copies; copy++) {
			struct panic_block b;
			memcpy(&b, &from[panic_block_place(size, i, copy)], sizeof(b));
			if (b.magic == PANIC_BLOCK_MAGIC && b.index == i && b.count > i &&
			    b.count <= (copy < 2 ? pairs : groups) &&
			    (!count || b.count == count || (count == groups && i >= groups && b.count <= limit + 1)) &&
			    b.crc == panic_block_crc(&b)) {
				count = b.count;
				memcpy((void *)(base + i * sizeof(b.data)), b.data, sizeof(b.data));
				whole++;
				break;
			}
		}
		if (count == 0) {
			return;
		}
	}
	if (whole == count && count != 0) {
		uint32_t end = count * (uint32_t)sizeof(((struct panic_block *)NULL)->data);
		memset((void *)(base + end), 0, size - end);
	} else if (limit < pairs && whole == limit && count == limit + 1) {
		memset((void *)(base + size / 2), 0, size / 2);
	}
}
