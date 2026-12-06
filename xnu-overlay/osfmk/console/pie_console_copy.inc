/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

static bool
pie_console_copy_storage_begin(bool retarget, bool *locked)
{
	*locked = false;
	if (!vm_initialized) {
		return true;
	}
	if (panic_active()) {
		return !retarget;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (retarget && pie_console_copy_owner != NULL) {
		lck_mtx_unlock(&pie_console_copy_mtx);
		return false;
	}
	*locked = true;
	if (retarget) {
		if (pie_console_binding_generation == UINT64_MAX) {
			*locked = false;
			lck_mtx_unlock(&pie_console_copy_mtx);
			return false;
		}
		pie_console_copy_invalid = true;
		pie_console_binding_generation++;
	}
	return true;
}

static void
pie_console_copy_storage_end(bool locked)
{
	if (locked) {
		lck_mtx_unlock(&pie_console_copy_mtx);
	}
}

static bool
pie_console_copy_layout_valid(uint32_t width, uint32_t height, uint32_t row_bytes,
    uint32_t depth, uintptr_t base)
{
	uint64_t bytes = (uint64_t)row_bytes * height;
	uint32_t pixel_bytes = depth / 8;

	return (depth == 16 || depth == 32) && width != 0 && height != 0 &&
	       width <= PIE_CONSOLE_COPY_MAX_DIMENSION && height <= PIE_CONSOLE_COPY_MAX_DIMENSION &&
	       row_bytes >= (uint64_t)width * pixel_bytes && row_bytes % pixel_bytes == 0 &&
	       bytes <= PIE_CONSOLE_COPY_MAX_BYTES && base != 0 && base % pixel_bytes == 0 &&
	       base <= UINTPTR_MAX - bytes;
}

static bool
pie_console_copy_storage_valid(void)
{
	return vm_initialized && gc_initialized && gc_enabled && gc_buffer_size != 0 &&
	       !vc_progress_enable &&
#if defined(XNU_TARGET_OS_OSX)
	       !vc_progressmeter_enable &&
#endif
	       vinfo.v_rotate == 0 &&
	       pie_console_copy_layout_valid(vinfo.v_width, vinfo.v_height,
	       vinfo.v_rowbytes, vinfo.v_depth, vinfo.v_baseaddr);
}

static bool
pie_console_copy_claim_valid(pie_console_copy_claim_t *claim)
{
	return claim != NULL && claim == pie_console_copy_owner;
}

static bool
pie_console_copy_binding_matches(pie_console_copy_claim_t *claim)
{
	return !pie_console_copy_invalid && pie_console_copy_storage_valid() && claim->base == vinfo.v_baseaddr &&
	       claim->geometry.width == vinfo.v_width && claim->geometry.height == vinfo.v_height &&
	       claim->geometry.row_bytes == vinfo.v_rowbytes && claim->geometry.depth == vinfo.v_depth;
}

static void
pie_console_copy_geometry(pie_console_copy_geometry_t *info)
{
	info->width = vinfo.v_width;
	info->height = vinfo.v_height;
	info->row_bytes = vinfo.v_rowbytes;
	info->depth = vinfo.v_depth;
	info->generation = pie_console_binding_generation;
}

int
pie_console_binding_get(pie_console_copy_geometry_t *info)
{
	int error = 0;
	if (info == NULL) return EINVAL;
	memset(info, 0, sizeof(*info));
	if (!vm_initialized || panic_active()) return ENXIO;
	lck_mtx_lock(&pie_console_copy_mtx);
	info->generation = pie_console_binding_generation;
	if (pie_console_copy_owner != NULL || pie_console_native_owners != 0 || pie_graphics) {
		error = EBUSY;
	} else if (pie_console_copy_invalid || !pie_console_copy_storage_valid()) {
		error = ENXIO;
	} else {
		pie_console_copy_geometry(info);
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	return error;
}

int
pie_console_copy_claim(uint64_t generation, pie_console_copy_claim_t **out, pie_console_copy_geometry_t *info)
{
	pie_console_copy_claim_t *claim;
	int error = 0;

	if (out == NULL || info == NULL) {
		return EINVAL;
	}
	*out = NULL;
	memset(info, 0, sizeof(*info));
	if (!vm_initialized || panic_active()) {
		return ENXIO;
	}
	claim = kalloc_data(sizeof(*claim), Z_WAITOK | Z_ZERO);
	if (claim == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (generation != pie_console_binding_generation) {
		error = ESTALE;
	} else if (pie_console_copy_owner != NULL || pie_console_native_owners != 0 || pie_graphics) {
		error = EBUSY;
	} else if (pie_console_copy_invalid || !pie_console_copy_storage_valid()) {
		error = ENXIO;
	} else {
		pie_console_copy_geometry(&claim->geometry);
		claim->base = vinfo.v_baseaddr;
		pie_console_copy_owner = claim;
		*info = claim->geometry;
		*out = claim;
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	if (error != 0) {
		kfree_data(claim, sizeof(*claim));
	}
	return error;
}

int
pie_console_copy_set_graphics(pie_console_copy_claim_t *claim, uint64_t generation, bool graphics)
{
	int error = 0;

	if (!vm_initialized || panic_active()) {
		return ENXIO;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (!pie_console_copy_claim_valid(claim)) {
		error = EINVAL;
	} else if (generation != pie_console_binding_generation || generation != claim->geometry.generation) {
		error = ESTALE;
	} else if (!pie_console_copy_binding_matches(claim)) {
		error = ENXIO;
	} else {
		pie_console_set_graphics_locked(graphics);
		claim->graphics = graphics;
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	return error;
}

int
pie_console_copy_frame(pie_console_copy_claim_t *claim, uint64_t generation, const void *source,
    uint32_t width, uint32_t height, uint32_t row_bytes, size_t length)
{
	uint64_t bytes = (uint64_t)row_bytes * height;
	int error = 0;

	if (source == NULL || width == 0 || height == 0 ||
	    width > PIE_CONSOLE_COPY_MAX_DIMENSION || height > PIE_CONSOLE_COPY_MAX_DIMENSION ||
	    row_bytes < (uint64_t)width * 4 || bytes > PIE_CONSOLE_COPY_MAX_BYTES ||
	    length < bytes || length > PIE_CONSOLE_COPY_MAX_BYTES ||
	    (uintptr_t)source > UINTPTR_MAX - bytes) {
		return EINVAL;
	}
	if (!vm_initialized || panic_active()) {
		return ENXIO;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (!pie_console_copy_claim_valid(claim)) {
		error = EINVAL;
	} else if (generation != pie_console_binding_generation || generation != claim->geometry.generation) {
		error = ESTALE;
	} else if (!pie_console_copy_binding_matches(claim)) {
		error = ENXIO;
	} else if (!claim->graphics || !pie_graphics) {
		error = EPERM;
	} else if (width != claim->geometry.width || height != claim->geometry.height) {
		error = EINVAL;
	} else {
		for (uint32_t y = 0; y < height; y++) {
			const uint8_t *src = (const uint8_t *)source + (size_t)y * row_bytes;
			uint8_t *dst = (uint8_t *)claim->base + (size_t)y * claim->geometry.row_bytes;
			if (claim->geometry.depth == 32) {
				memcpy(dst, src, (size_t)width * 4);
			} else {
				for (uint32_t x = 0; x < width; x++) {
					uint32_t pixel;
					memcpy(&pixel, src + (size_t)x * 4, sizeof(pixel));
					((volatile uint16_t *)dst)[x] = (uint16_t)(((pixel >> 8) & 0xf800) |
					    ((pixel >> 5) & 0x07e0) | ((pixel >> 3) & 0x001f));
				}
			}
		}
		__asm__ volatile("dsb sy" ::: "memory");
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	return error;
}

void
pie_console_copy_release(pie_console_copy_claim_t *claim)
{
	bool owned = false;

	if (!vm_initialized || panic_active()) {
		return;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (pie_console_copy_claim_valid(claim)) {
		pie_console_set_graphics_locked(false);
		pie_console_copy_owner = NULL;
		owned = true;
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	if (owned) {
		kfree_data(claim, sizeof(*claim));
	}
}

int
pie_console_native_acquire(void)
{
	int error = 0;

	if (!vm_initialized || panic_active()) {
		return ENXIO;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (pie_console_copy_owner != NULL) {
		error = EBUSY;
	} else if (pie_console_native_owners == UINT32_MAX || pie_console_binding_generation == UINT64_MAX) {
		error = EOVERFLOW;
	} else {
		pie_console_native_owners++;
		pie_console_binding_generation++;
		pie_console_copy_invalid = true;
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	return error;
}

void
pie_console_native_release(void)
{
	if (!vm_initialized || panic_active()) {
		return;
	}
	lck_mtx_lock(&pie_console_copy_mtx);
	if (pie_console_native_owners != 0) {
		pie_console_native_owners--;
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
}

int
pie_console_native_restore(uint64_t generation, pie_console_restore_fn_t verify,
    void *context, pie_console_copy_geometry_t *info)
{
	int error;
	if (verify == NULL || info == NULL) return EINVAL;
	memset(info, 0, sizeof(*info));
	if (!vm_initialized || panic_active()) return ENXIO;
	lck_mtx_lock(&pie_console_copy_mtx);
	pie_console_copy_geometry_t binding = {0};
	if (pie_console_native_owners != 0) pie_console_copy_invalid = true;
	if (generation != pie_console_binding_generation) {
		error = ESTALE;
	} else if (pie_console_native_owners != 1 || pie_console_copy_owner != NULL) {
		error = EBUSY;
	} else if (pie_console_binding_generation == UINT64_MAX) {
		error = EOVERFLOW;
	} else if (!pie_console_copy_storage_valid()) {
		error = ENXIO;
	} else {
		pie_console_copy_geometry(&binding);
		error = verify(&binding, vinfo.v_baseaddr, context);
		if (error == 0) {
			pie_console_set_graphics_locked(false);
			pie_console_native_owners = 0;
			pie_console_binding_generation++;
			pie_console_copy_invalid = false;
			pie_console_copy_geometry(info);
		}
	}
	lck_mtx_unlock(&pie_console_copy_mtx);
	return error;
}
