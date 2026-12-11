/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#include <IOKit/IOLib.h>
#include <sys/errno.h>
#include "RPiPlatform.h"
#include "BootDisplayInternal.h"

static pie_boot_display_t boot_outputs[PIE_BOOT_DISPLAY_MAX_OUTPUTS];
static pie_boot_display_recovery_t boot_recoveries[PIE_BOOT_DISPLAY_MAX_OUTPUTS];
static uint32_t boot_output_count;
static int boot_capture_error = ENXIO;
static uint32_t boot_capture_state;

void
PIEBootDisplayInitialize(void)
{
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&boot_capture_state, &expected, 1, false,
        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
    PE_Video video = {};
    PE_current_console(&video);
    int error = RKBootDisplayCapture(&video, boot_outputs, boot_recoveries, &boot_output_count);
    if (error == ENODEV) {
        const char *compat[] = { "brcm,bcm2711-hvs", "brcm,bcm2712-hvs" };
        for (unsigned i = 0; i < 2; i++) {
            OSArray *nodes = RPiDTFindCompatible(compat[i]);
            IORegistryEntry *node = nodes ? OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
            if (node && video.v_width && video.v_height && video.v_width <= UINT32_MAX &&
                video.v_height <= UINT32_MAX) {
                pie_boot_display_t &out = boot_outputs[0];
                out.version = PIE_BOOT_DISPLAY_VERSION;
                out.size = sizeof(out);
                out.generation = 1;
                out.controller = PIE_DISPLAY_CONTROLLER_HVS;
                out.controller_index = 0;
                out.port = PIE_BOOT_DISPLAY_UNKNOWN;
                out.horizontal.active = (uint32_t)video.v_width;
                out.vertical.active = (uint32_t)video.v_height;
                out.known = PIE_DISPLAY_KNOWN_CONTROLLER | PIE_DISPLAY_KNOWN_ACTIVE;
                out.pixel_format = video.v_depth == 32 ? PIE_DISPLAY_FORMAT_XRGB8888 :
                    video.v_depth == 16 ? PIE_DISPLAY_FORMAT_RGB565 : PIE_DISPLAY_FORMAT_UNKNOWN;
                if (out.pixel_format) out.known |= PIE_DISPLAY_KNOWN_FORMAT;
                uint64_t base = video.v_baseAddr & ~3ULL;
                uint64_t length = (uint64_t)video.v_height * video.v_rowBytes;
                uint64_t bus, end;
                if (out.pixel_format && base && video.v_rowBytes <= UINT32_MAX &&
                    video.v_rowBytes >= video.v_width * (video.v_depth / 8) && length &&
                    video.v_offset <= UINT64_MAX - base &&
                    length <= UINT64_MAX - base - video.v_offset &&
                    (!video.v_length || (video.v_offset <= video.v_length &&
                    length <= video.v_length - video.v_offset)) &&
                    RPiDMAAddress(node, base + video.v_offset, &bus) &&
                    RPiDMAAddress(node, base + video.v_offset + length - 1, &end) &&
                    end >= bus && end - bus == length - 1) {
                    out.stride = (uint32_t)video.v_rowBytes;
                    out.framebuffer_bus = bus;
                    out.framebuffer_length = length;
                    out.known |= PIE_DISPLAY_KNOWN_FRAMEBUFFER;
                }
                boot_output_count = 1;
                error = 0;
            }
            OSSafeReleaseNULL(nodes);
            if (error == 0) break;
        }
    }
    boot_capture_error = error;
    __atomic_store_n(&boot_capture_state, 2, __ATOMIC_RELEASE);
}

int
pie_boot_display_get(uint32_t ordinal, pie_boot_display_t *output)
{
    if (!output || output->version != PIE_BOOT_DISPLAY_VERSION || output->size != sizeof(*output)) return EINVAL;
    bzero(output, sizeof(*output));
    if (__atomic_load_n(&boot_capture_state, __ATOMIC_ACQUIRE) != 2) return ENXIO;
    if (boot_capture_error) return ENXIO;
    if (ordinal >= boot_output_count) return ENOENT;
    *output = boot_outputs[ordinal];
    return 0;
}

int
pie_boot_display_recovery_get(uint32_t ordinal, pie_boot_display_recovery_t *output)
{
    if (!output || output->version != PIE_BOOT_DISPLAY_RECOVERY_VERSION ||
        output->size != sizeof(*output)) return EINVAL;
    bzero(output, sizeof(*output));
    if (__atomic_load_n(&boot_capture_state, __ATOMIC_ACQUIRE) != 2 || boot_capture_error) return ENXIO;
    if (ordinal >= boot_output_count) return ENOENT;
    const pie_boot_display_t &display = boot_outputs[ordinal];
    const pie_boot_display_recovery_t &image = boot_recoveries[ordinal];
    const uint64_t required = PIE_DISPLAY_KNOWN_ACTIVE | PIE_DISPLAY_KNOWN_TIMING |
        PIE_DISPLAY_KNOWN_CLOCK | PIE_DISPLAY_KNOWN_POLARITY |
        PIE_DISPLAY_KNOWN_FORMAT | PIE_DISPLAY_KNOWN_FRAMEBUFFER | PIE_DISPLAY_CHECKED_REGISTERS;
    bool vop2 = display.controller == PIE_DISPLAY_CONTROLLER_VOP2;
    bool de33 = display.controller == PIE_DISPLAY_CONTROLLER_DE33;
    uint32_t coverage = vop2 ? (uint32_t)PIE_DISPLAY_RECOVERY_VOP2_FULL : (uint32_t)PIE_DISPLAY_RECOVERY_DE33_FULL;
    uint32_t registers = vop2 ? (uint32_t)PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT :
        (uint32_t)PIE_BOOT_DE33_RECOVERY_REGISTER_COUNT;
    if ((display.known & required) != required || (!vop2 && !de33) ||
        image.version != PIE_BOOT_DISPLAY_RECOVERY_VERSION || image.size != sizeof(image) ||
        image.controller != display.controller || image.controller_index != display.controller_index ||
        image.port != display.port || image.coverage != coverage ||
        image.generation != display.generation || image.register_count != registers) return ENXIO;
    *output = image;
    return 0;
}
