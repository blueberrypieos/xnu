/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_DISPLAY_H_
#define _PIE_DISPLAY_H_

#include <sys/cdefs.h>
#include <stdint.h>

#define PIE_BOOT_DISPLAY_VERSION 1U
#define PIE_BOOT_DISPLAY_UNKNOWN UINT32_MAX
#define PIE_BOOT_DISPLAY_MAX_OUTPUTS 4U

enum {
    PIE_DISPLAY_CONTROLLER_UNKNOWN = 0,
    PIE_DISPLAY_CONTROLLER_HVS = 1,
    PIE_DISPLAY_CONTROLLER_VOP2 = 2,
    PIE_DISPLAY_CONNECTOR_UNKNOWN = 0,
    PIE_DISPLAY_CONNECTOR_DSI = 1,
    PIE_DISPLAY_CONNECTOR_HDMI = 2,
    PIE_DISPLAY_PANEL_UNKNOWN = 0,
    PIE_DISPLAY_PANEL_FIXED = 1,
    PIE_DISPLAY_SYNC_UNKNOWN = 0,
    PIE_DISPLAY_SYNC_POSITIVE = 1,
    PIE_DISPLAY_SYNC_NEGATIVE = 2,
    PIE_DISPLAY_FORMAT_UNKNOWN = 0,
    PIE_DISPLAY_FORMAT_XRGB8888 = 0x34325258U,
    PIE_DISPLAY_FORMAT_RGB565 = 0x36314752U,
};

enum {
    PIE_DISPLAY_KNOWN_CONTROLLER = 1U << 0,
    PIE_DISPLAY_KNOWN_PORT = 1U << 1,
    PIE_DISPLAY_KNOWN_CONNECTOR = 1U << 2,
    PIE_DISPLAY_KNOWN_ACTIVE = 1U << 3,
    PIE_DISPLAY_KNOWN_TIMING = 1U << 4,
    PIE_DISPLAY_KNOWN_CLOCK = 1U << 5,
    PIE_DISPLAY_KNOWN_POLARITY = 1U << 6,
    PIE_DISPLAY_KNOWN_FORMAT = 1U << 7,
    PIE_DISPLAY_KNOWN_FRAMEBUFFER = 1U << 8,
    PIE_DISPLAY_KNOWN_PANEL = 1U << 9,
    PIE_DISPLAY_CHECKED_REGISTERS = 1U << 10,
};

typedef struct {
    uint32_t active, front_porch, sync, back_porch;
} pie_display_axis_t;

typedef struct {
    uint32_t version, size;
    uint32_t controller, controller_index, port, connector;
    uint32_t pixel_format, stride;
    uint64_t generation, known;
    uint64_t framebuffer_bus, framebuffer_length, pixel_clock_hz;
    pie_display_axis_t horizontal, vertical;
    uint32_t hsync_polarity, vsync_polarity, panel_type, reserved;
    char panel[64];
} pie_boot_display_t;

#define PIE_BOOT_DISPLAY_RECOVERY_VERSION 1U
#define PIE_BOOT_VOP2_INTR_EN1_MASK 0x2fdU
#define PIE_BOOT_VOP2_RECOVERY_REGISTERS(X) \
    X(SYS_AUTO_GATING_CTRL,       0x0008U, UINT32_MAX) \
    X(OTP_WIN_EN,                 0x0050U, UINT32_MAX) \
    X(OVL_CTRL,                   0x0600U, UINT32_MAX) \
    X(OVL_LAYER_SEL,              0x0604U, UINT32_MAX) \
    X(OVL_PORT_SEL,               0x0608U, UINT32_MAX) \
    X(MIX0_SRC_COLOR_CTRL,        0x0650U, UINT32_MAX) \
    X(MIX0_DST_COLOR_CTRL,        0x0654U, UINT32_MAX) \
    X(MIX0_SRC_ALPHA_CTRL,        0x0658U, UINT32_MAX) \
    X(MIX0_DST_ALPHA_CTRL,        0x065cU, UINT32_MAX) \
    X(MIX1_SRC_COLOR_CTRL,        0x0660U, UINT32_MAX) \
    X(MIX1_DST_COLOR_CTRL,        0x0664U, UINT32_MAX) \
    X(MIX1_SRC_ALPHA_CTRL,        0x0668U, UINT32_MAX) \
    X(MIX1_DST_ALPHA_CTRL,        0x066cU, UINT32_MAX) \
    X(MIX2_SRC_COLOR_CTRL,        0x0670U, UINT32_MAX) \
    X(MIX2_DST_COLOR_CTRL,        0x0674U, UINT32_MAX) \
    X(MIX2_SRC_ALPHA_CTRL,        0x0678U, UINT32_MAX) \
    X(MIX2_DST_ALPHA_CTRL,        0x067cU, UINT32_MAX) \
    X(MIX3_SRC_COLOR_CTRL,        0x0680U, UINT32_MAX) \
    X(MIX3_DST_COLOR_CTRL,        0x0684U, UINT32_MAX) \
    X(MIX3_SRC_ALPHA_CTRL,        0x0688U, UINT32_MAX) \
    X(MIX3_DST_ALPHA_CTRL,        0x068cU, UINT32_MAX) \
    X(MIX4_SRC_COLOR_CTRL,        0x0690U, UINT32_MAX) \
    X(MIX4_DST_COLOR_CTRL,        0x0694U, UINT32_MAX) \
    X(MIX4_SRC_ALPHA_CTRL,        0x0698U, UINT32_MAX) \
    X(MIX4_DST_ALPHA_CTRL,        0x069cU, UINT32_MAX) \
    X(VP1_BG_MIX_CTRL,            0x06e4U, UINT32_MAX) \
    X(SMART_DLY_NUM,              0x06f8U, UINT32_MAX) \
    X(ESMART0_CTRL0,              0x1800U, UINT32_MAX) \
    X(ESMART0_CTRL1,              0x1804U, UINT32_MAX) \
    X(ESMART0_REGION0_CTRL,       0x1810U, UINT32_MAX) \
    X(ESMART0_REGION0_YRGB_MST,   0x1814U, UINT32_MAX) \
    X(ESMART0_REGION0_VIR,        0x181cU, UINT32_MAX) \
    X(ESMART0_REGION0_ACT_INFO,   0x1820U, UINT32_MAX) \
    X(ESMART0_REGION0_DSP_INFO,   0x1824U, UINT32_MAX) \
    X(ESMART0_REGION0_DSP_ST,     0x1828U, UINT32_MAX) \
    X(ESMART0_REGION0_SCL_CTRL,   0x1830U, UINT32_MAX) \
    X(ESMART0_REGION0_SCL_YRGB,   0x1834U, UINT32_MAX) \
    X(ESMART0_REGION0_SCL_OFFSET, 0x183cU, UINT32_MAX) \
    X(ESMART0_REGION1_CTRL,       0x1840U, UINT32_MAX) \
    X(ESMART0_REGION2_CTRL,       0x1870U, UINT32_MAX) \
    X(ESMART0_REGION3_CTRL,       0x18a0U, UINT32_MAX) \
    X(SMART0_CTRL0,               0x1c00U, UINT32_MAX) \
    X(SMART0_CTRL1,               0x1c04U, UINT32_MAX) \
    X(SMART0_REGION0_YRGB_MST,    0x1c14U, UINT32_MAX) \
    X(SMART0_REGION0_VIR,         0x1c1cU, UINT32_MAX) \
    X(SMART0_REGION0_ACT_INFO,    0x1c20U, UINT32_MAX) \
    X(SMART0_REGION0_DSP_INFO,    0x1c24U, UINT32_MAX) \
    X(SMART0_REGION0_CTRL,        0x1c10U, UINT32_MAX) \
    X(SMART0_REGION1_CTRL,        0x1c40U, UINT32_MAX) \
    X(SMART0_REGION2_CTRL,        0x1c70U, UINT32_MAX) \
    X(SMART0_REGION3_CTRL,        0x1ca0U, UINT32_MAX) \
    X(SMART0_REGION0_DSP_ST,      0x1c28U, UINT32_MAX) \
    X(INTR_EN1,                   0x00b0U, PIE_BOOT_VOP2_INTR_EN1_MASK)

enum {
#define PIE_BOOT_VOP2_OFFSET(name, offset, mask) PIE_BOOT_VOP2_##name = offset,
    PIE_BOOT_VOP2_RECOVERY_REGISTERS(PIE_BOOT_VOP2_OFFSET)
#undef PIE_BOOT_VOP2_OFFSET
};
enum {
#define PIE_BOOT_VOP2_INDEX(name, offset, mask) PIE_BOOT_VOP2_INDEX_##name,
    PIE_BOOT_VOP2_RECOVERY_REGISTERS(PIE_BOOT_VOP2_INDEX)
#undef PIE_BOOT_VOP2_INDEX
    PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT
};
enum { PIE_DISPLAY_RECOVERY_VOP2_FULL = 1U << 0 };

typedef struct { uint32_t offset, value; } pie_display_register_t;
typedef struct {
    uint32_t version, size;
    uint64_t generation;
    uint32_t controller, controller_index, port, coverage;
    uint32_t register_count, reserved;
    pie_display_register_t registers[PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT];
} pie_boot_display_recovery_t;

/*
 * Read the immutable boot handoff by ordinal, starting at zero. The platform
 * captures it before publishing device services. It never reads live display
 * registers for a query. Zero returns one active boot output. ENOENT ends the
 * list. ENXIO means capture is unavailable. Before every call, set version to
 * PIE_BOOT_DISPLAY_VERSION and size to sizeof(*output). Version 1 requires
 * exactly 184 bytes. EINVAL rejects NULL or a mismatched version or capacity
 * without changing the buffer. Other failures clear that validated capacity.
 * Reinitialize version and size after a failed call. Use thread context.
 * The platform symbol set exports this call on the Pis and RK3566.
 *
 * Each snapshot has version, size and a nonzero generation. This generation
 * identifies the boot description. It is independent of console bindings and
 * never proves current scanout, ownership or safe memory retirement.
 *
 * Only fields selected by known may be used. Unknown numbers are zero, except
 * port and controller_index, which use PIE_BOOT_DISPLAY_UNKNOWN. Stride and
 * framebuffer_length belong to KNOWN_FRAMEBUFFER. Addresses are device bus
 * addresses. Formats name little-endian DRM fourcc values. Timings use pixels
 * horizontally, lines vertically, and Hz. Polarity names the active level.
 * panel is a terminated device-tree compatible or panel-node name when known.
 *
 * RK3566 timing is published only when panel data matches VOP2, DSI and the
 * pixel clock. Other active ports remain in the list with unknown fields.
 * The Pi handoff describes the inherited framebuffer. It does not invent a
 * connector, output port, porch, sync polarity or pixel clock.
 */
__BEGIN_DECLS
int pie_boot_display_get(uint32_t ordinal, pie_boot_display_t *output);

/*
 * Read the immutable recovery image for the same ordinal as display_get.
 * Initialize version to PIE_BOOT_DISPLAY_RECOVERY_VERSION and size to
 * sizeof(*output) before each call. Version 1 requires exactly 464 bytes.
 * EINVAL rejects NULL or a mismatched header without changing the buffer.
 * Other failures clear the validated output. ENOENT ends the output list.
 * ENXIO means no fully checked, stable VOP2 image exists for that output.
 * Partial handoffs and the Pis have no image. Queries never read registers.
 *
 * VOP2_FULL covers exactly the 53 entries in RECOVERY_REGISTERS, in its order.
 * The macro supplies each name, byte offset from the VOP base, and value mask.
 * The first 47 entries are saved configuration, followed by four Smart0 region
 * controls, its region-zero display offset and masked INTR_EN1. Every covered
 * register word matched in both boot snapshots. Values are raw except
 * INTR_EN1, which contains only PIE_BOOT_VOP2_INTR_EN1_MASK. Its write-enable
 * bits are not supplied.
 * generation, controller and port match the corresponding display handoff.
 *
 * This is a recovery image, not a complete controller save or a write script.
 * Before retaining it for normal or panic recovery, require VOP2_FULL, the
 * expected register count and offsets, and the same handoff generation.
 * Check its enabled windows, addresses, strides, geometry and routing against
 * the consumer's own retained console storage and its display description.
 * Retain that storage and its mappings for the full recovery lifetime. Never
 * replay an image that could restore an unretained buffer. The consumer owns
 * quiescing writers and DMA, safe write order, write masks and config commit.
 * Fetch and validate in thread context before panic. The getter grants no
 * native ownership, mapping, live-state or memory-retirement guarantee.
 */
int pie_boot_display_recovery_get(uint32_t ordinal, pie_boot_display_recovery_t *output);
__END_DECLS

#endif
