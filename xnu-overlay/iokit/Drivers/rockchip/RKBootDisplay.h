/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef PIE_RK_BOOT_DISPLAY_H
#define PIE_RK_BOOT_DISPLAY_H

#include "../../pie/display.h"
#include <stdbool.h>

static inline bool
RKBootAxisValid(const pie_display_axis_t &axis)
{
    return axis.active && axis.sync && axis.active <= 8192 &&
        (uint64_t)axis.active + axis.front_porch + axis.sync + axis.back_porch <= 8191;
}

static inline bool
RKBootModeCells(const uint32_t *cells, pie_boot_display_t *out)
{
    if (!cells[0] || cells[0] > 600000 || !cells[1] ||
        cells[1] > cells[2] || cells[2] >= cells[3] || cells[3] >= cells[4] ||
        !cells[5] || cells[5] > cells[6] || cells[6] >= cells[7] || cells[7] >= cells[8]) return false;
    out->horizontal = {cells[1], cells[2] - cells[1], cells[3] - cells[2], cells[4] - cells[3]};
    out->vertical = {cells[5], cells[6] - cells[5], cells[7] - cells[6], cells[8] - cells[7]};
    out->pixel_clock_hz = (uint64_t)cells[0] * 1000;
    return RKBootAxisValid(out->horizontal) && RKBootAxisValid(out->vertical);
}

static inline bool
RKBootModeFlag(const char *bytes, size_t length, const char *name, bool *present)
{
    *present = false;
    if (!bytes || !length || bytes[length - 1]) return false;
    for (size_t i = 0; i < length;) {
        size_t count = strnlen(bytes + i, length - i);
        if (count == length - i) return false;
        if (!strcmp(bytes + i, name)) *present = true;
        i += count + 1;
    }
    return true;
}

struct RKBootDisplayRegisters {
    uint32_t control, htotal, hactive, vtotal, vactive, post_hactive, post_vactive;
    uint32_t polarity, window, stride, size, display_size, offset, address, mirror;
    uint32_t layer_select, port_select;
    uint32_t recovery_values[PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT];
    uint64_t clock_hz;
};

static inline bool
RKBootSmart0FeedsVP1(uint32_t layers, uint32_t ports)
{
    unsigned vp0End = ports & 15, vp1End = (ports >> 4) & 15;
    unsigned vp1Start = vp0End == 8 ? 0 : vp0End + 1;
    if ((layers & 0x00888888U) || vp1Start > vp1End || vp1End >= 6 ||
        ((ports >> 8) & 15) != 5 || ((ports >> 28) & 3) != 1) return false;
    const unsigned shifts[8] = {16, 18, 24, 28, 0, 0, 26, 30};
    unsigned seen = 0, smartLayer = 6;
    for (unsigned slot = 0; slot < 6; slot++) {
        unsigned window = (layers >> (slot * 4)) & 7;
        if (window == 4 || window == 5 || (seen & (1U << window))) return false;
        seen |= 1U << window;
        if (window == 3) smartLayer = slot;
        if (slot >= vp1Start && slot <= vp1End && ((ports >> shifts[window]) & 3) != 1) return false;
    }
    return smartLayer >= vp1Start && smartLayer <= vp1End;
}

static inline bool
RKBootDisplayMatches(const pie_boot_display_t &out, const RKBootDisplayRegisters &regs)
{
    const pie_display_axis_t &h = out.horizontal, &v = out.vertical;
    uint32_t hs = h.sync + h.back_porch, vs = v.sync + v.back_porch;
    uint32_t ht = hs + h.active + h.front_porch, vt = vs + v.active + v.front_porch;
    uint32_t ha = hs << 16 | (hs + h.active), va = vs << 16 | (vs + v.active);
    uint32_t size = (v.active - 1) << 16 | (h.active - 1);
    uint32_t format = out.pixel_format == PIE_DISPLAY_FORMAT_XRGB8888 ? 0U : 2U;
    return (out.pixel_format == PIE_DISPLAY_FORMAT_XRGB8888 || out.pixel_format == PIE_DISPLAY_FORMAT_RGB565) &&
        RKBootAxisValid(h) && RKBootAxisValid(v) &&
        RKBootSmart0FeedsVP1(regs.layer_select, regs.port_select) && !(regs.control & (1U << 31)) &&
        regs.htotal == (ht << 16 | h.sync) && regs.hactive == ha &&
        regs.vtotal == (vt << 16 | v.sync) && regs.vactive == va &&
        regs.post_hactive == ha && regs.post_vactive == va &&
        ((regs.polarity >> 16) & 3) ==
        ((out.hsync_polarity == PIE_DISPLAY_SYNC_POSITIVE ? 1U : 0U) |
        (out.vsync_polarity == PIE_DISPLAY_SYNC_POSITIVE ? 2U : 0U)) &&
        (regs.window & 1) && ((regs.window >> 1) & 31) == format &&
        (regs.stride & 0xffff) * 4U == out.stride && regs.size == size &&
        regs.display_size == size && !regs.offset && regs.address == out.framebuffer_bus &&
        !(regs.mirror & (1U << 31)) && regs.clock_hz == out.pixel_clock_hz;
}

#endif
