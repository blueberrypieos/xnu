/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_CONSOLE_COPY_INTERNAL_H_
#define _PIE_CONSOLE_COPY_INTERNAL_H_

struct pie_console_copy_claim {
	pie_console_copy_geometry_t geometry;
	uintptr_t base;
	bool graphics;
};

static LCK_MTX_DECLARE(pie_console_copy_mtx, &vconsole_lck_grp);
static pie_console_copy_claim_t *pie_console_copy_owner;
static bool pie_console_copy_invalid;
static uint64_t pie_console_binding_generation = 1;
static uint32_t pie_console_native_owners;

static bool pie_console_copy_storage_begin(bool retarget, bool *locked);
static void pie_console_copy_storage_end(bool locked);
static void pie_console_set_graphics_locked(bool graphics);

#endif
