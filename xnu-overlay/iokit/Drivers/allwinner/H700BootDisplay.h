/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef PIE_H700_BOOT_DISPLAY_H
#define PIE_H700_BOOT_DISPLAY_H

#include "../../pie/display.h"
#include "../rockchip/RKBootDisplay.h"
#include <libkern/OSByteOrder.h>
#include <stdbool.h>

#define H700_BOOT_RECORD_VERSION 1U
#define H700_BOOT_DE_BASE 0x01000000ULL
#define H700_BOOT_DE_LENGTH 0x289000ULL
#define H700_BOOT_SYSCON_BASE 0x03000000ULL
#define H700_BOOT_CCU_BASE 0x03001000ULL
#define H700_BOOT_IOMMU_BASE 0x030f0000ULL
#define H700_BOOT_TCON_BASE 0x06510000ULL
#define H700_BOOT_TCON_LENGTH 0x2000ULL
#define H700_BOOT_UI_CHANNEL 6U
#define H700_BOOT_UI_XRGB 0xff010403U
#define H700_BOOT_BLEND_OVER 0x03010301U
#define H700_BOOT_ENABLE (1U << 31)
#define H700_BOOT_BUS 0x10001U
#define H700_BOOT_CCSC 0x011c0800U
#define H700_BOOT_CCSC_WORDS 16U
#define H700_BOOT_RGB_LIMIT 0x0fff0000U

struct H700BootRecord {
    uint32_t version, size, mixer, tcon, channel, pipe;
    uint32_t framebuffer_low, framebuffer_high, framebuffer_length, stride, format, clock_khz;
    uint32_t horizontal[4], vertical[4], flags, phase;
    char panel[64];
};
static_assert(sizeof(H700BootRecord) == 152, "pieboot,display-mode is 152 bytes");

enum {
    H700_BOOT_HSYNC_HIGH = 1U << 0,
    H700_BOOT_VSYNC_HIGH = 1U << 1,
    H700_BOOT_RGB666 = 1U << 2,
};

#define H700_BOOT_REGISTERS(X) \
    X(SRAM_C,         0x03000004U) \
    X(VIDEO_PLL,      0x03001040U) \
    X(DE_PLL,         0x03001060U) \
    X(DE_CLOCK,       0x03001600U) \
    X(DE_BUS,         0x0300160cU) \
    X(IOMMU_BUS,      0x030017bcU) \
    X(TOP_BUS,        0x03001b5cU) \
    X(LCD0_CLOCK,     0x03001b60U) \
    X(LCD0_BUS,       0x03001b7cU) \
    X(DE_GATE,        0x01008000U) \
    X(DE_RESET,       0x01008004U) \
    X(DE_MBUS,        0x01008008U) \
    X(DE_OWNER,       0x01008024U) \
    X(DE_PORTS,       0x01008028U) \
    X(MIXER_CONTROL,  0x01008100U) \
    X(MIXER_SIZE,     0x01008108U) \
    X(FMT_CONTROL,    0x01285000U) \
    X(FMT_SIZE,       0x01285004U) \
    X(FMT_SWAP,       0x01285008U) \
    X(FMT_DEPTH,      0x0128500cU) \
    X(FMT_FORMAT,     0x01285010U) \
    X(FMT_COLOR,      0x01285014U) \
    X(FMT_LIMIT_Y,    0x01285020U) \
    X(FMT_LIMIT_C0,   0x01285024U) \
    X(FMT_LIMIT_C1,   0x01285028U) \
    X(UI6_SCALER,     0x011c4000U) \
    X(KSC_CONTROL,    0x01288000U) \
    X(TOP_CONTROL,    0x06510000U) \
    X(TOP_PORTS,      0x0651001cU) \
    X(TCON_CONTROL,   0x06511000U) \
    X(TCON_FRM,       0x06511010U) \
    X(TCON_LCD,       0x06511040U) \
    X(TCON_DCLK,      0x06511044U) \
    X(TCON_ACTIVE,    0x06511048U) \
    X(TCON_HTIMING,   0x0651104cU) \
    X(TCON_VTIMING,   0x06511050U) \
    X(TCON_SYNC,      0x06511054U) \
    X(TCON_HV,        0x06511058U) \
    X(TCON_CPU,       0x06511060U) \
    X(TCON_LVDS,      0x06511084U) \
    X(TCON_POLARITY,  0x06511088U) \
    X(TCON_TRISTATE,  0x0651108cU) \
    X(TCON_CMAP,      0x06511180U)

enum {
#define H700_BOOT_INDEX(name, address) H700_BOOT_##name,
    H700_BOOT_REGISTERS(H700_BOOT_INDEX)
#undef H700_BOOT_INDEX
    H700_BOOT_REGISTER_COUNT
};

static const uint32_t H700BootQuietLayers[] = {
    0x01101000U, 0x01101030U, 0x01101060U, 0x01101090U,
    0x011c1020U, 0x011c1040U, 0x011c1060U,
    0x011e1000U, 0x011e1020U, 0x011e1040U, 0x011e1060U,
    0x01201000U, 0x01201020U, 0x01201040U, 0x01201060U,
};
#define H700_BOOT_QUIET_LAYERS (sizeof(H700BootQuietLayers) / sizeof(H700BootQuietLayers[0]))

struct H700BootDisplayRegisters {
    uint32_t values[H700_BOOT_REGISTER_COUNT];
    uint32_t layers[H700_BOOT_QUIET_LAYERS];
    uint32_t ccsc[H700_BOOT_CCSC_WORDS];
    uint32_t recovery_values[PIE_BOOT_DE33_RECOVERY_REGISTER_COUNT];
    uint32_t iommu_enable;
};

static inline bool
H700BootPLLLocked(uint32_t pll)
{
    const uint32_t locked = (1U << 31) | (1U << 28) | (1U << 27);
    return (pll & locked) == locked && !(pll & (1U << 24));
}

static inline bool
H700BootLCDOn(uint32_t topBus, uint32_t lcdClock, uint32_t lcdBus)
{
    return (topBus & H700_BOOT_BUS) == H700_BOOT_BUS && (lcdClock & H700_BOOT_ENABLE) &&
        (lcdBus & H700_BOOT_BUS) == H700_BOOT_BUS;
}

static inline bool
H700BootDEClocksOn(uint32_t sram, uint32_t dePll, uint32_t deClock, uint32_t deBus)
{
    return !(sram & (1U << 24)) && (deClock & (H700_BOOT_ENABLE | (1U << 24))) == H700_BOOT_ENABLE &&
        (deBus & H700_BOOT_BUS) == H700_BOOT_BUS && H700BootPLLLocked(dePll);
}

static inline bool
H700BootEngineOn(uint32_t gate, uint32_t reset, uint32_t mbus)
{
    return (gate & 1) && (reset & 1) && mbus == 1;
}

static inline bool
H700BootIOMMUBypassed(uint32_t bus, uint32_t enable)
{
    if (!(bus & (1U << 16))) return true;
    return (bus & 1) && !(enable & 1);
}

static inline bool
H700BootIOMMUReadable(uint32_t bus)
{
    return (bus & H700_BOOT_BUS) == H700_BOOT_BUS;
}

static inline uint64_t
H700BootPixelClock(uint32_t pll, uint32_t lcdClock, uint32_t dclk)
{
    uint32_t divider = dclk & 0x7f;
    if (!H700BootPLLLocked(pll) || (pll & 3) || (lcdClock & 0x87000000U) != H700_BOOT_ENABLE ||
        (dclk & 0xf0000000U) != 0xf0000000U || divider < 2) return 0;
    uint64_t hz = 6000000ULL * (((pll >> 8) & 0xff) + 1);
    return hz % divider ? 0 : hz / divider;
}

static inline bool
H700BootRecordRead(const void *bytes, size_t length, H700BootRecord *record)
{
    if (!bytes || length != sizeof(*record)) return false;
    uint32_t words[22];
    for (unsigned i = 0; i < 22; i++) words[i] = OSReadLittleInt32(bytes, 4 * i);
    *record = {words[0], words[1], words[2], words[3], words[4], words[5], words[6], words[7], words[8], words[9],
        words[10], words[11], {words[12], words[13], words[14], words[15]},
        {words[16], words[17], words[18], words[19]}, words[20], words[21], {}};
    memcpy(record->panel, (const uint8_t *)bytes + 88, sizeof(record->panel));
    return record->version == H700_BOOT_RECORD_VERSION && record->size == sizeof(*record);
}

static inline bool
H700BootRecordDisplay(const H700BootRecord &record, pie_boot_display_t *out)
{
    const uint32_t cells[9] = {record.clock_khz, record.horizontal[0], record.horizontal[1], record.horizontal[2],
        record.horizontal[3], record.vertical[0], record.vertical[1], record.vertical[2], record.vertical[3]};
    size_t name = strnlen(record.panel, sizeof(record.panel));
    pie_boot_display_t candidate = {};
    if (record.mixer || record.tcon || record.channel != H700_BOOT_UI_CHANNEL || record.pipe ||
        record.format != PIE_DISPLAY_FORMAT_XRGB8888 || (record.flags & ~7U) ||
        (record.phase != 0 && record.phase != 90 && record.phase != 180 && record.phase != 270) ||
        name == sizeof(record.panel) || !RKBootModeCells(cells, &candidate) ||
        candidate.horizontal.active > 4096 || candidate.vertical.active > 4096 ||
        record.stride < candidate.horizontal.active * 4U || (record.stride & 3) ||
        record.framebuffer_length != (uint64_t)record.stride * candidate.vertical.active ||
        record.framebuffer_high || !record.framebuffer_low ||
        record.framebuffer_low > (1ULL << 32) - record.framebuffer_length) return false;
    candidate.version = PIE_BOOT_DISPLAY_VERSION;
    candidate.size = sizeof(candidate);
    candidate.generation = 1;
    candidate.controller = PIE_DISPLAY_CONTROLLER_DE33;
    candidate.controller_index = record.mixer;
    candidate.port = record.tcon;
    candidate.connector = PIE_DISPLAY_CONNECTOR_RGB;
    candidate.pixel_format = record.format;
    candidate.stride = record.stride;
    candidate.framebuffer_bus = record.framebuffer_low;
    candidate.framebuffer_length = record.framebuffer_length;
    candidate.hsync_polarity = (record.flags & H700_BOOT_HSYNC_HIGH) ? PIE_DISPLAY_SYNC_POSITIVE : PIE_DISPLAY_SYNC_NEGATIVE;
    candidate.vsync_polarity = (record.flags & H700_BOOT_VSYNC_HIGH) ? PIE_DISPLAY_SYNC_POSITIVE : PIE_DISPLAY_SYNC_NEGATIVE;
    *out = candidate;
    return true;
}

static inline bool
H700BootCCSCIdentity(const uint32_t *ccsc)
{
    if (!(ccsc[0] & 1)) return true;
    for (unsigned i = 0; i < H700_BOOT_CCSC_WORDS; i++) {
        if (ccsc[i] != (i == 0 ? 1U : i == 4 || i == 9 || i == 14 ? 0x20000U : 0U)) return false;
    }
    return true;
}

static inline bool
H700BootFramebufferInDRAM(uint64_t framebuffer, uint64_t length, uint64_t dramBase, uint64_t dramSize,
    const uint8_t *holes, size_t holesLength)
{
    if (!length || dramSize > UINT64_MAX - dramBase || framebuffer < dramBase ||
        framebuffer - dramBase > dramSize || length > dramSize - (framebuffer - dramBase) ||
        holesLength % 16 || (holesLength && !holes)) return false;
    for (size_t i = 0; i < holesLength; i += 16) {
        uint64_t base = OSReadLittleInt64(holes, i), size = OSReadLittleInt64(holes, i + 8);
        if (size > UINT64_MAX - base || (base < framebuffer + length && framebuffer < base + size)) return false;
    }
    return true;
}

static inline bool
H700BootDisplayMatches(const pie_boot_display_t &out, const H700BootRecord &record,
    const H700BootDisplayRegisters &regs)
{
    const uint32_t *r = regs.values, *image = regs.recovery_values;
    const pie_display_axis_t &h = out.horizontal, &v = out.vertical;
    uint32_t ht = h.active + h.front_porch + h.sync + h.back_porch;
    uint32_t vt = v.active + v.front_porch + v.sync + v.back_porch;
    uint32_t size = (v.active - 1) << 16 | (h.active - 1);
    static const uint32_t phases[4] = {0, 2U << 28, 1U << 26, (1U << 26) | (2U << 28)};
    uint32_t polarity = phases[(record.phase / 90) & 3] | ((record.flags & H700_BOOT_HSYNC_HIGH) ? 1U << 25 : 0) |
        ((record.flags & H700_BOOT_VSYNC_HIGH) ? 1U << 24 : 0);
    if (!H700BootLCDOn(r[H700_BOOT_TOP_BUS], r[H700_BOOT_LCD0_CLOCK], r[H700_BOOT_LCD0_BUS]) ||
        !H700BootDEClocksOn(r[H700_BOOT_SRAM_C], r[H700_BOOT_DE_PLL], r[H700_BOOT_DE_CLOCK], r[H700_BOOT_DE_BUS]) ||
        !H700BootEngineOn(r[H700_BOOT_DE_GATE], r[H700_BOOT_DE_RESET], r[H700_BOOT_DE_MBUS]) ||
        !H700BootIOMMUBypassed(r[H700_BOOT_IOMMU_BUS], regs.iommu_enable) ||
        H700BootPixelClock(r[H700_BOOT_VIDEO_PLL], r[H700_BOOT_LCD0_CLOCK], r[H700_BOOT_TCON_DCLK]) !=
        out.pixel_clock_hz) return false;
    for (unsigned i = 0; i < H700_BOOT_QUIET_LAYERS; i++) {
        if (regs.layers[i] & 1) return false;
    }
    return (r[H700_BOOT_DE_OWNER] & 0x003f0003U) == 0 && r[H700_BOOT_DE_PORTS] == 0xa980U &&
        (r[H700_BOOT_MIXER_CONTROL] & 1) && r[H700_BOOT_MIXER_SIZE] == size &&
        r[H700_BOOT_FMT_CONTROL] == 1 && r[H700_BOOT_FMT_SIZE] == size && !r[H700_BOOT_FMT_SWAP] &&
        !r[H700_BOOT_FMT_DEPTH] && !r[H700_BOOT_FMT_FORMAT] && !r[H700_BOOT_FMT_COLOR] &&
        r[H700_BOOT_FMT_LIMIT_Y] == H700_BOOT_RGB_LIMIT && r[H700_BOOT_FMT_LIMIT_C0] == H700_BOOT_RGB_LIMIT &&
        r[H700_BOOT_FMT_LIMIT_C1] == H700_BOOT_RGB_LIMIT && H700BootCCSCIdentity(regs.ccsc) &&
        !(r[H700_BOOT_KSC_CONTROL] & 1) && !(r[H700_BOOT_UI6_SCALER] & 1) &&
        image[PIE_BOOT_DE33_INDEX_UI6_ATTR] == H700_BOOT_UI_XRGB &&
        image[PIE_BOOT_DE33_INDEX_UI6_SIZE] == size && !image[PIE_BOOT_DE33_INDEX_UI6_COORD] &&
        image[PIE_BOOT_DE33_INDEX_UI6_PITCH] == out.stride &&
        image[PIE_BOOT_DE33_INDEX_UI6_TOP] == (uint32_t)out.framebuffer_bus &&
        !image[PIE_BOOT_DE33_INDEX_UI6_BOTTOM] && !image[PIE_BOOT_DE33_INDEX_UI6_TOP_HIGH] &&
        !image[PIE_BOOT_DE33_INDEX_UI6_BOTTOM_HIGH] &&
        image[PIE_BOOT_DE33_INDEX_UI6_CHANNEL_SIZE] == size &&
        image[PIE_BOOT_DE33_INDEX_BLD_PIPES] == 0x101U &&
        image[PIE_BOOT_DE33_INDEX_BLD_PIPE0_SIZE] == size && !image[PIE_BOOT_DE33_INDEX_BLD_PIPE0_COORD] &&
        (image[PIE_BOOT_DE33_INDEX_BLD_ROUTE] & 0xf) == 1 &&
        image[PIE_BOOT_DE33_INDEX_BLD_OUTPUT_SIZE] == size &&
        image[PIE_BOOT_DE33_INDEX_BLD_PIPE0_MODE] == H700_BOOT_BLEND_OVER &&
        !image[PIE_BOOT_DE33_INDEX_BLD_OUTPUT] && !image[PIE_BOOT_DE33_INDEX_BLD_COLORKEY] &&
        !(r[H700_BOOT_TOP_CONTROL] & ((1U << 15) | (1U << 8))) && !(r[H700_BOOT_TOP_PORTS] & 0xf) &&
        (r[H700_BOOT_TCON_CONTROL] & 0xc0000001U) == H700_BOOT_ENABLE &&
        (r[H700_BOOT_TCON_LCD] & (H700_BOOT_ENABLE | 0x03000000U | 7U)) == H700_BOOT_ENABLE &&
        !r[H700_BOOT_TCON_HV] && !r[H700_BOOT_TCON_CPU] && !(r[H700_BOOT_TCON_CMAP] & H700_BOOT_ENABLE) &&
        (r[H700_BOOT_TCON_FRM] & (H700_BOOT_ENABLE | 0x70U)) ==
        ((record.flags & H700_BOOT_RGB666) ? H700_BOOT_ENABLE : 0U) &&
        r[H700_BOOT_TCON_ACTIVE] == ((h.active - 1) << 16 | (v.active - 1)) &&
        r[H700_BOOT_TCON_HTIMING] == ((ht - 1) << 16 | (h.sync + h.back_porch - 1)) &&
        r[H700_BOOT_TCON_VTIMING] == (vt * 2 << 16 | (v.sync + v.back_porch - 1)) &&
        r[H700_BOOT_TCON_SYNC] == ((h.sync - 1) << 16 | (v.sync - 1)) &&
        !(r[H700_BOOT_TCON_LVDS] & H700_BOOT_ENABLE) &&
        (r[H700_BOOT_TCON_POLARITY] & 0xff000000U) == polarity && !r[H700_BOOT_TCON_TRISTATE];
}

static inline bool
H700BootPanelMode(const uint8_t *modes, size_t length, bool hsyncLow, bool hsyncHigh, bool vsyncLow,
    bool vsyncHigh, const pie_boot_display_t &out)
{
    if (!modes || !length || length % 36 || (hsyncLow && hsyncHigh) || (vsyncLow && vsyncHigh) ||
        (hsyncLow ? PIE_DISPLAY_SYNC_NEGATIVE : PIE_DISPLAY_SYNC_POSITIVE) != out.hsync_polarity ||
        (vsyncLow ? PIE_DISPLAY_SYNC_NEGATIVE : PIE_DISPLAY_SYNC_POSITIVE) != out.vsync_polarity) return false;
    for (size_t offset = 0; offset < length; offset += 36) {
        uint32_t cells[9];
        for (unsigned i = 0; i < 9; i++) {
            const uint8_t *b = modes + offset + i * 4;
            cells[i] = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
        }
        pie_boot_display_t mode = {};
        if (RKBootModeCells(cells, &mode) && mode.pixel_clock_hz == out.pixel_clock_hz &&
            !memcmp(&mode.horizontal, &out.horizontal, sizeof(mode.horizontal)) &&
            !memcmp(&mode.vertical, &out.vertical, sizeof(mode.vertical))) return true;
    }
    return false;
}

#endif
