/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * zfs_builtin_init sizes the ZFS ARC at boot: its maximum is a quarter of
 * the memory and its minimum 64 MiB. The boot-args zfs_arc_max= and
 * zfs_arc_min= set other sizes, in bytes, within the limits ZFS accepts.
 *
 * zfs_heap_alloc and zfs_heap_free give the ZFS heap its memory, whole pages,
 * from an address range of its own. In a kernel with the small address space
 * the range is 2 GiB, which leaves room for the other ranges with 8 GB of
 * memory. In the others it is five eighths of the memory, at least 2 GiB and
 * at most 256 GiB. A piece that finds no hole there comes from the kernel's
 * range for shared data. The sysctl vm.zfs_heap_outside_count counts these
 * pieces, and vm.zfs_heap_outside is the memory in those that are in use, in
 * bytes.
 * zfs_heap_limit is the memory that ZFS may use: half of the memory, and at
 * most four fifths of the range.
 */

#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/types.h>
#include <kern/startup.h>
#include <mach/vm_param.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <vm/vm_kern_xnu.h>

extern uint64_t zfs_arc_max;
extern uint64_t zfs_arc_min;

void zfs_builtin_init(void);
void *zfs_heap_alloc(vm_size_t size);
void zfs_heap_free(const void *address, vm_size_t size);
uint64_t zfs_heap_limit(void);

static SECURITY_READ_ONLY_LATE(struct mach_vm_range) zfs_heap_range = {};
static SECURITY_READ_ONLY_LATE(vm_map_t) zfs_heap_map;
static SECURITY_READ_ONLY_LATE(vm_map_size_t) zfs_heap_size;

KMEM_RANGE_REGISTER_DYNAMIC(zfs_heap, &zfs_heap_range, ^() {
#if ARM_LARGE_MEMORY
	zfs_heap_size = MIN(MAX(round_page(max_mem / 8 * 5), 2ULL << 30),
	    256ULL << 30);
#else
	zfs_heap_size = 2ULL << 30;
#endif
	return zfs_heap_size;
});

__startup_func
static void
zfs_heap_init(void)
{
	zfs_heap_map = kmem_suballoc(kernel_map, &zfs_heap_range.min_address,
	    zfs_heap_size, VM_MAP_CREATE_NEVER_FAULTS,
	    VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE, KMS_NOFAIL | KMS_NOSOFTLIMIT,
	    VM_KERN_MEMORY_FILE).kmr_submap;
}
STARTUP(EARLY_BOOT, STARTUP_RANK_FIRST, zfs_heap_init);

static _Atomic uint64_t zfs_heap_outside;
static _Atomic uint64_t zfs_heap_outside_count;
SYSCTL_QUAD(_vm, OID_AUTO, zfs_heap_outside, CTLFLAG_RD | CTLFLAG_LOCKED,
    (uint64_t *)&zfs_heap_outside, "ZFS memory outside its range");
SYSCTL_QUAD(_vm, OID_AUTO, zfs_heap_outside_count, CTLFLAG_RD | CTLFLAG_LOCKED,
    (uint64_t *)&zfs_heap_outside_count, "ZFS pieces taken outside its range");

void *
zfs_heap_alloc(vm_size_t size)
{
	vm_offset_t address;
	kern_return_t kr;

	kr = kernel_memory_allocate(zfs_heap_map, &address, size, 0,
	    KMA_DATA_SHARED, VM_KERN_MEMORY_FILE);
	if (kr == KERN_NO_SPACE) {
		kr = kernel_memory_allocate(kernel_map, &address, size, 0,
		    KMA_DATA_SHARED, VM_KERN_MEMORY_FILE);
		if (kr == KERN_SUCCESS) {
			os_atomic_add(&zfs_heap_outside, round_page(size), relaxed);
			os_atomic_inc(&zfs_heap_outside_count, relaxed);
		}
	}
	return kr == KERN_SUCCESS ? (void *)address : NULL;
}

void
zfs_heap_free(const void *address, vm_size_t size)
{
	vm_offset_t start = (vm_offset_t)address;

	if (start >= zfs_heap_range.min_address &&
	    start < zfs_heap_range.max_address) {
		kmem_free(zfs_heap_map, start, size);
	} else {
		kmem_free(kernel_map, start, size);
		os_atomic_sub(&zfs_heap_outside, round_page(size), relaxed);
	}
}

uint64_t
zfs_heap_limit(void)
{
	return MIN(max_mem / 2, zfs_heap_size / 5 * 4);
}

void
zfs_builtin_init(void)
{
	uint64_t value;

	if (PE_parse_boot_argn("zfs_arc_max", &value, sizeof(value))) {
		zfs_arc_max = value;
	} else {
		zfs_arc_max = MIN(max_mem / 4, zfs_heap_limit() / 8 * 7);
	}
	if (PE_parse_boot_argn("zfs_arc_min", &value, sizeof(value))) {
		zfs_arc_min = value;
	} else {
		zfs_arc_min = 64ULL << 20;
	}
}
