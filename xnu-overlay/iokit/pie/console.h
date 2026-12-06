/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/console.h>: the kernel's video console (the text console on the
 * framebuffer) for a display driver that takes the screen over, from the
 * com.blueberrypieos.kpi.platform symbol set (config/PIE.exports);
 * osfmk/console/video_console.c and osfmk/arm/model_dep.c implement it.
 * C linkage.
 *
 * At boot the console draws on the framebuffer the firmware set up for
 * pieboot (PE_current_console describes it, and keeps describing it). A
 * DRM driver that scans out its own buffer moves the console there with
 * pie_console_takeover, stops it drawing while a program (the DRM
 * master) owns the screen with pie_console_set_graphics, and registers a
 * panic hook that puts the console's buffer back on the screen.
 */

#ifndef _PIE_CONSOLE_H_
#define _PIE_CONSOLE_H_

#include <sys/cdefs.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <pexpert/pexpert.h>

__BEGIN_DECLS

/*
 * Draw the console on the framebuffer video describes from now on:
 * v_width x v_height pixels of v_depth bits (16: RGB565; 32: XRGB8888,
 * little-endian), v_rowBytes apart, at v_baseAddr + v_offset: a kernel
 * virtual address, or a physical one with bit 0 set (the console maps
 * v_length bytes, or v_height * v_rowBytes, write-combined, and unmaps
 * them at the next takeover). A virtual buffer must stay mapped until the
 * console has been moved off it.
 *
 * With copy, the text on the old screen is redrawn on the new one (the
 * rows nearest the cursor, if it has fewer); without, it starts empty.
 * 0, or EINVAL (no console yet, or a depth other than 16 or 32, or a
 * screen smaller than one character), ENOMEM for storage allocation failure,
 * or EBUSY while a copy claim pins storage or the generation is exhausted.
 * Physical framebuffer mapping uses a non-failing kernel allocation. A mapping
 * failure panics; takeover does not return ENOMEM for it.
 * Retargeting advances the generation and invalidates copying, including a
 * failed retarget after admission. Only verified native restoration can
 * make that binding available for copying again.
 */
int pie_console_takeover(const PE_Video *video, bool copy);

/*
 * graphics: stop drawing (a program owns the screen); the console keeps
 * its text, and redraws it all when graphics ends. The console keyboard
 * reads pie_console_graphics() to keep its keys from the console while
 * graphics lasts.
 */
void pie_console_set_graphics(bool graphics);
bool pie_console_graphics(void);

#define PIE_CONSOLE_COPY_ABI_VERSION 2U
#define PIE_CONSOLE_COPY_MAX_DIMENSION 4096U
#define PIE_CONSOLE_COPY_MAX_BYTES (64U * 1024U * 1024U)

typedef struct pie_console_copy_claim pie_console_copy_claim_t;

typedef struct {
	uint32_t width;
	uint32_t height;
	uint32_t row_bytes;
	uint32_t depth;
	uint64_t generation;
} pie_console_copy_geometry_t;

/*
 * All calls below use process context and serialize with console retargeting.
 * Generations start at one and never wrap. Native acquisition and retargeting
 * advance the generation and invalidate copying. A plain native release never
 * validates a binding. Metadata queries do not acquire native access.
 *
 * Once VM is ready, binding_get returns the current generation in info even
 * when unavailable. Before VM readiness or during panic it returns ENXIO with
 * all output fields cleared. Zero means copy is available. ENXIO means an unsupported or invalid binding,
 * EBUSY means an owner or graphics drawing excludes a new claim, and EINVAL
 * means a missing output. Geometry is zero except generation on failure.
 * Boot animations and rotated bindings are unsupported.
 */
int pie_console_binding_get(pie_console_copy_geometry_t *info);

/*
 * Claim the binding returned by binding_get, using its generation. On success
 * the caller owns *out and info contains the pinned geometry and generation.
 * The claim excludes native acquisition, storage changes and other claims.
 * Screen controls still serialize with copies. Disabled or released screens
 * refuse copying with ENXIO. Enable or acquire may restore copy availability
 * at the same generation when the framebuffer binding remains unchanged.
 * A claim in graphics mode keeps progress drawing disabled during acquire.
 * ESTALE means the supplied generation is no longer current. EBUSY means an
 * existing owner. ENXIO means copying is unavailable. EINVAL and ENOMEM report
 * invalid output arguments and allocation failure. Failure clears *out.
 */
int pie_console_copy_claim(uint64_t generation, pie_console_copy_claim_t **out,
    pie_console_copy_geometry_t *info);

/*
 * Set graphics ownership for a claim. Legacy requests cannot override it.
 * Both this call and copy_frame require the claim's returned generation.
 * ESTALE means a mismatched generation. EINVAL means an invalid claim.
 * ENXIO means the binding is unavailable. Release remains valid after failure.
 */
int pie_console_copy_set_graphics(pie_console_copy_claim_t *claim,
    uint64_t generation, bool graphics);

/*
 * Copy a complete linear XRGB8888 frame synchronously while graphics is on.
 * Width and height match the claim. Source pitch covers every pixel. Pitch
 * times height and length fit PIE_CONSOLE_COPY_MAX_BYTES. Source storage stays
 * valid until return. No source pointer is retained. RGB565 is converted.
 * Zero means all writes and the completion barrier finished. It does not
 * imply vblank or scanout completion. EPERM means graphics is off. Other
 * errors follow set_graphics, with EINVAL for an invalid source or geometry.
 */
int pie_console_copy_frame(pie_console_copy_claim_t *claim, uint64_t generation,
    const void *source, uint32_t width, uint32_t height, uint32_t row_bytes,
    size_t length);

/* Drain synchronous copying, restore text drawing and free the claim. */
void pie_console_copy_release(pie_console_copy_claim_t *claim);

/*
 * Acquire before native writable mappings or register changes. Each success
 * needs one release or a successful native_restore. A copy claim returns
 * EBUSY. ENXIO means VM is not ready or panic is active. EOVERFLOW means the
 * owner count or generation is exhausted. Ownership references may nest.
 */
int pie_console_native_acquire(void);
void pie_console_native_release(void);

/*
 * Restore consumes the last native reference only on success. First revoke
 * all native writable mappings and stop every register writer and DMA user.
 * Retarget text storage with takeover if needed, then query the generation.
 * verify runs under the binding mutex, without the text console lock. It
 * must return zero only after bounded frame completion and register readback
 * prove the supplied kernel virtual buffer and geometry are scanning out.
 * It must also prove that the console owns that storage for future copying.
 * It must not call console APIs. A local counter is not proof of restoration.
 *
 * Zero atomically ends graphics, consumes the reference and publishes a new
 * valid generation in info. Re-query and re-claim for copying afterward.
 * ESTALE means generation changed. EBUSY means not exactly one native owner.
 * EINVAL means missing arguments. ENXIO means unsupported storage or panic.
 * EOVERFLOW means generation exhaustion. A verification error is returned
 * unchanged. A failed native restoration keeps copying invalid and retains
 * ownership. A call without native ownership leaves existing claims intact.
 */
typedef int (*pie_console_restore_fn_t)(const pie_console_copy_geometry_t *info,
    uintptr_t kernel_base, void *context);
int pie_console_native_restore(uint64_t generation, pie_console_restore_fn_t verify,
    void *context, pie_console_copy_geometry_t *info);

/*
 * fn is called first when the kernel panics, on the panicking CPU with the
 * others stopped: no locks, no allocation, no blocking (register writes
 * only: show the console's buffer). Then the console ends graphics and
 * draws the panic. NULL unregisters; a module unregisters before it
 * unloads.
 */
typedef void (*pie_panic_display_fn_t)(void);
void pie_panic_display_register(pie_panic_display_fn_t fn);

__END_DECLS

#endif /* _PIE_CONSOLE_H_ */
