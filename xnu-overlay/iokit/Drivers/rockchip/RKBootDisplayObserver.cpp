/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>
#include <sys/errno.h>
#include "../rpi/BootDisplayInternal.h"
#include "../rpi/RPiPlatform.h"
#include "RKBootDisplay.h"
#include "RKSoC.h"

class RKBootDisplayObserver
{
public:
    static int capture(const PE_Video *video, pie_boot_display_t *outputs,
        pie_boot_display_recovery_t *recoveries, uint32_t *count);
};

static const struct { uint32_t offset, mask; } bootRecoveryRegisters[] = {
#define PIE_BOOT_RECOVERY_REGISTER(name, offset, mask) {offset, mask},
    PIE_BOOT_VOP2_RECOVERY_REGISTERS(PIE_BOOT_RECOVERY_REGISTER)
#undef PIE_BOOT_RECOVERY_REGISTER
};

static IORegistryEntry *
bootNode(const char *compatible, uint64_t address)
{
    OSArray *nodes = RPiDTFindCompatible(compatible);
    IORegistryEntry *found = NULL;
    for (unsigned i = 0; nodes && !found && i < nodes->getCount(); i++) {
        IORegistryEntry *node = OSDynamicCast(IORegistryEntry, nodes->getObject(i));
        IOMemoryMap *map = node && address ? RKMapNode(node) : NULL;
        if (node && (!address || (map && map->getPhysicalAddress() == address))) {
            found = node;
            found->retain();
        }
        OSSafeReleaseNULL(map);
    }
    OSSafeReleaseNULL(nodes);
    return found;
}

static bool
bootCell(IORegistryEntry *node, const char *name, uint32_t *value)
{
    OSData *data = OSDynamicCast(OSData, node->getProperty(name));
    if (!data || (data->getLength() != 4 && data->getLength() != 12)) return false;
    const void *bytes = data->getBytesNoCopy();
    *value = OSReadBigInt32(bytes, data->getLength() == 12 ? 4 : 0);
    return data->getLength() == 4 || (OSReadBigInt32(bytes, 0) <= *value &&
        *value <= OSReadBigInt32(bytes, 8));
}

static bool
bootFlag(IORegistryEntry *node, const char *name, bool *present)
{
    *present = false;
    OSData *data = OSDynamicCast(OSData, node->getProperty("pie,mode-flags"));
    if (!data) return true;
    const char *bytes = (const char *)data->getBytesNoCopy();
    size_t length = data->getLength();
    if (!length || bytes[length - 1]) return false;
    for (size_t i = 0; i < length;) {
        size_t count = strnlen(bytes + i, length - i);
        if (count == length - i) return false;
        if (!strcmp(bytes + i, name)) *present = true;
        i += count + 1;
    }
    return true;
}

static uint64_t
bootPixelClock(IOMemoryMap *cru)
{
    uint32_t select = RKRead(cru, 0x1a0), mode = RKRead(cru, 0xc0);
    uint32_t con0 = RKRead(cru, 0xa0), con1 = RKRead(cru, 0xa4);
    uint32_t ref = con1 & 63, post1 = (con0 >> 12) & 7, post2 = (con1 >> 6) & 7;
    if (((select >> 10) & 3) != 1 || ((mode >> 12) & 3) != 1 ||
        (con0 & (1U << 15)) || (con1 & 0x6400) != 0x400 || !ref || !post1 || !post2) return 0;
    uint64_t feedback = (uint64_t)(con0 & 4095) << 24;
    if (!(con1 & (1U << 12))) feedback += RKRead(cru, 0xa8) & 0xffffff;
    uint64_t divisor = (uint64_t)ref * post1 * post2 * ((select & 255) + 1) * (1ULL << 24);
    uint64_t numerator = 24000000ULL * feedback;
    return numerator % divisor ? 0 : numerator / divisor;
}

static RKBootDisplayRegisters
bootRegisters(IOMemoryMap *vop, IOMemoryMap *cru)
{
    RKBootDisplayRegisters regs = {};
    for (unsigned i = 0; i < PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT; i++)
        regs.recovery_values[i] = RKRead(vop, bootRecoveryRegisters[i].offset);
    regs.control = RKRead(vop, 0xd00);
    regs.htotal = RKRead(vop, 0xd48);
    regs.hactive = RKRead(vop, 0xd4c);
    regs.vtotal = RKRead(vop, 0xd50);
    regs.vactive = RKRead(vop, 0xd54);
    regs.post_hactive = RKRead(vop, 0xd34);
    regs.post_vactive = RKRead(vop, 0xd38);
    regs.polarity = RKRead(vop, 0x30);
    regs.window = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_CTRL];
    regs.stride = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_VIR];
    regs.size = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_ACT_INFO];
    regs.display_size = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_DSP_INFO];
    regs.offset = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_DSP_ST];
    regs.address = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_REGION0_YRGB_MST];
    regs.mirror = regs.recovery_values[PIE_BOOT_VOP2_INDEX_SMART0_CTRL1];
    regs.layer_select = regs.recovery_values[PIE_BOOT_VOP2_INDEX_OVL_LAYER_SEL];
    regs.port_select = regs.recovery_values[PIE_BOOT_VOP2_INDEX_OVL_PORT_SEL];
    regs.clock_hz = bootPixelClock(cru);
    return regs;
}

static bool
bootStandardTiming(IORegistryEntry *node, pie_boot_display_t *out)
{
    const char *names[] = {"hactive", "hfront-porch", "hsync-len", "hback-porch",
        "vactive", "vfront-porch", "vsync-len", "vback-porch"};
    uint32_t values[8], clock, hs, vs;
    for (unsigned i = 0; i < 8; i++) if (!bootCell(node, names[i], &values[i])) return false;
    if (!bootCell(node, "clock-frequency", &clock) || !clock ||
        !bootCell(node, "hsync-active", &hs) || hs > 1 ||
        !bootCell(node, "vsync-active", &vs) || vs > 1) return false;
    out->horizontal = {values[0], values[1], values[2], values[3]};
    out->vertical = {values[4], values[5], values[6], values[7]};
    out->pixel_clock_hz = clock;
    out->hsync_polarity = hs ? PIE_DISPLAY_SYNC_POSITIVE : PIE_DISPLAY_SYNC_NEGATIVE;
    out->vsync_polarity = vs ? PIE_DISPLAY_SYNC_POSITIVE : PIE_DISPLAY_SYNC_NEGATIVE;
    return RKBootAxisValid(out->horizontal) && RKBootAxisValid(out->vertical);
}

static void
bootPanelName(IORegistryEntry *node, pie_boot_display_t *out)
{
    OSData *compatible = OSDynamicCast(OSData, node->getProperty("compatible"));
    const char *name = compatible ? (const char *)compatible->getBytesNoCopy() : node->getName(gIODTPlane);
    size_t bound = compatible ? compatible->getLength() : name ? strlen(name) + 1 : 0;
    size_t length = name ? strnlen(name, bound) : 0;
    if (length && length < bound && length < sizeof(out->panel)) {
        memcpy(out->panel, name, length + 1);
        out->panel_type = PIE_DISPLAY_PANEL_FIXED;
        out->known |= PIE_DISPLAY_KNOWN_PANEL;
    }
}

static bool
bootPanelMode(IORegistryEntry *dsi, const RKBootDisplayRegisters &regs, pie_boot_display_t *output)
{
    bool found = false;
    IORegistryIterator *it = IORegistryIterator::iterateOver(dsi, gIODTPlane, kIORegistryIterateRecursively);
    if (!it) return false;
    for (IORegistryEntry *node; (node = it->getNextObject());) {
        pie_boot_display_t candidate = *output;
        candidate.known &= ~PIE_DISPLAY_KNOWN_PANEL;
        candidate.panel_type = PIE_DISPLAY_PANEL_UNKNOWN;
        bzero(candidate.panel, sizeof(candidate.panel));
        const char *name = node->getName(gIODTPlane);
        if (name && !strcmp(name, "panel-timing") && bootStandardTiming(node, &candidate) &&
            RKBootDisplayMatches(candidate, regs)) {
            IORegistryEntry *parent = node->copyParentEntry(gIODTPlane);
            if (parent) bootPanelName(parent, &candidate);
            OSSafeReleaseNULL(parent);
        } else {
            OSData *modes = OSDynamicCast(OSData, node->getProperty("pie,modes"));
            if (!modes || !modes->getLength() || modes->getLength() % 36) continue;
            bool hl, hh, vl, vh;
            if (!bootFlag(node, "hsync-low", &hl) || !bootFlag(node, "hsync-high", &hh) ||
                !bootFlag(node, "vsync-low", &vl) || !bootFlag(node, "vsync-high", &vh) ||
                (hl && hh) || (vl && vh)) continue;
            candidate.hsync_polarity = hl ? PIE_DISPLAY_SYNC_NEGATIVE : PIE_DISPLAY_SYNC_POSITIVE;
            candidate.vsync_polarity = vl ? PIE_DISPLAY_SYNC_NEGATIVE : PIE_DISPLAY_SYNC_POSITIVE;
            bool match = false;
            for (unsigned offset = 0; offset < modes->getLength(); offset += 36) {
                uint32_t cells[9];
                for (unsigned i = 0; i < 9; i++) cells[i] = OSReadBigInt32(modes->getBytesNoCopy(), offset + i * 4);
                if (RKBootModeCells(cells, &candidate) && RKBootDisplayMatches(candidate, regs)) {
                    match = true;
                    break;
                }
            }
            if (!match) continue;
            bootPanelName(node, &candidate);
        }
        if (found && memcmp(output->panel, candidate.panel, sizeof(output->panel))) {
            candidate.panel_type = PIE_DISPLAY_PANEL_UNKNOWN;
            bzero(candidate.panel, sizeof(candidate.panel));
            candidate.known &= ~PIE_DISPLAY_KNOWN_PANEL;
        }
        *output = candidate;
        found = true;
    }
    it->release();
    return found;
}

static bool
bootDisplayAccessible(IOMemoryMap *pmu, IOMemoryMap *cru)
{
    if (!pmu || pmu->getPhysicalAddress() != 0xfdd90000 || pmu->getLength() < 0xa4 ||
        !cru || cru->getPhysicalAddress() != 0xfdd20000 || cru->getLength() < 0x358) return false;
    uint32_t power = RKRead(pmu, 0xa0), status = RKRead(pmu, 0x98);
    uint32_t idle = RKRead(pmu, 0x50) | RKRead(pmu, 0x60) | RKRead(pmu, 0x68);
    uint32_t voGates = RKRead(cru, 0x350), dsiGates = RKRead(cru, 0x354);
    return !((power | status | RKRead(pmu, 0xa0)) & (1U << 7)) &&
        !(idle & (1U << 4)) && !(voGates & 0x3feU) && !(dsiGates & (1U << 6));
}

static bool
bootMMUsBypassed(IORegistryEntry *vop)
{
    OSData *spec = OSDynamicCast(OSData, vop->getProperty("iommus"));
    IORegistryEntry *node = spec && spec->getLength() >= 4 ?
        RKFindPHandle(IORegistryEntry::getRegistryRoot(), OSReadBigInt32(spec->getBytesNoCopy(), 0)) : NULL;
    IOMemoryMap *first = node ? RKMapNodeRange(node, 0) : NULL;
    IOMemoryMap *second = NULL;
    bool bypass = false;
    if (first && first->getPhysicalAddress() == 0xfe043e00) {
        IOMemoryMap *last = NULL;
        uint32_t offset = 4;
        if (first->getLength() >= 0x200) {
            last = first;
            offset = 0x104;
        } else if (first->getLength() == 0x100) {
            second = RKMapNodeRange(node, 1);
            if (second && second->getPhysicalAddress() == 0xfe043f00 && second->getLength() >= 0x100)
                last = second;
        }
        if (last) {
            uint32_t status0 = RKRead(first, 4), status1 = RKRead(last, offset);
            bypass = !((status0 | status1) & 1U);
        }
    }
    OSSafeReleaseNULL(second);
    OSSafeReleaseNULL(first);
    OSSafeReleaseNULL(node);
    return bypass;
}

int
RKBootDisplayObserver::capture(const PE_Video *video, pie_boot_display_t *outputs,
    pie_boot_display_recovery_t *recoveries, uint32_t *count)
{
    *count = 0;
    bzero(recoveries, sizeof(*recoveries) * PIE_BOOT_DISPLAY_MAX_OUTPUTS);
    IORegistryEntry *node = bootNode("rockchip,rk3566-vop", 0);
    if (!node) return ENODEV;
    IOMemoryMap *vop = RKMapNode(node), *pmu = RKMapCompatible("rockchip,rk3568-pmu");
    IOMemoryMap *cru = RKMapCompatible("rockchip,rk3568-cru");
    IORegistryEntry *dsi = bootNode("rockchip,rk3568-mipi-dsi", 0xfe060000);
    IOMemoryMap *dsiMap = dsi ? RKMapNode(dsi) : NULL;
    int error = ENXIO;
    if (vop && vop->getPhysicalAddress() == 0xfe040000 && vop->getLength() >= 0x2000 &&
        bootDisplayAccessible(pmu, cru)) {
        bool bypass = bootMMUsBypassed(node);
        error = 0;
        for (uint32_t vp = 0; vp < 3; vp++) {
            if (!bootDisplayAccessible(pmu, cru)) break;
            if (RKRead(vop, 0xc00 + vp * 0x100) & (1U << 31)) continue;
            pie_boot_display_t &out = outputs[(*count)++];
            out.version = PIE_BOOT_DISPLAY_VERSION;
            out.size = sizeof(out);
            out.generation = 1;
            out.controller = PIE_DISPLAY_CONTROLLER_VOP2;
            out.controller_index = 0;
            out.port = vp;
            out.known = PIE_DISPLAY_KNOWN_CONTROLLER | PIE_DISPLAY_KNOWN_PORT;
            uint32_t interface = RKRead(vop, 0x28);
            if (vp != 1 || !(interface & (1U << 4)) || ((interface >> 16) & 3) != 1 ||
                !dsiMap || dsiMap->getPhysicalAddress() != 0xfe060000 || dsiMap->getLength() < 0xc4 || RKRead(dsiMap, 0x4) != 1 ||
                (RKRead(dsiMap, 0x34) & 1)) continue;
            out.connector = PIE_DISPLAY_CONNECTOR_DSI;
            out.known |= PIE_DISPLAY_KNOWN_CONNECTOR;
            if ((video->v_depth != 16 && video->v_depth != 32) || !video->v_width ||
                !video->v_height || video->v_width > 8192 || video->v_height > 8192 ||
                video->v_rowBytes > UINT32_MAX || video->v_rowBytes < video->v_width * (video->v_depth / 8)) continue;
            uint64_t base = video->v_baseAddr & ~3ULL, length = video->v_height * video->v_rowBytes;
            uint64_t bus, end;
            if (!base || !length || video->v_offset > UINT64_MAX - base ||
                length > UINT64_MAX - base - video->v_offset ||
                (video->v_length && (video->v_offset > video->v_length || length > video->v_length - video->v_offset)) ||
                !RPiDMAAddress(node, base + video->v_offset, &bus) ||
                !RPiDMAAddress(node, base + video->v_offset + length - 1, &end) ||
                end < bus || end - bus != length - 1 || bus > UINT32_MAX) continue;
            pie_boot_display_t candidate = out;
            candidate.pixel_format = video->v_depth == 32 ? PIE_DISPLAY_FORMAT_XRGB8888 : PIE_DISPLAY_FORMAT_RGB565;
            candidate.stride = (uint32_t)video->v_rowBytes;
            candidate.framebuffer_bus = bus;
            candidate.framebuffer_length = length;
            if (!bootDisplayAccessible(pmu, cru)) break;
            RKBootDisplayRegisters before = bootRegisters(vop, cru);
            bool match = bootPanelMode(dsi, before, &candidate);
            if (!bootDisplayAccessible(pmu, cru)) break;
            RKBootDisplayRegisters after = bootRegisters(vop, cru);
            if (!match || !bypass || candidate.horizontal.active != video->v_width ||
                candidate.vertical.active != video->v_height || memcmp(&before, &after, sizeof(before)) ||
                RKRead(vop, 0xd3c) != 0x10001000 || RKRead(vop, 0xd40) ||
                RKRead(dsiMap, 0x10) != 5 || RKRead(dsiMap, 0x3c) != candidate.horizontal.active ||
                RKRead(dsiMap, 0x54) != candidate.vertical.sync ||
                RKRead(dsiMap, 0x58) != candidate.vertical.back_porch ||
                RKRead(dsiMap, 0x5c) != candidate.vertical.front_porch ||
                RKRead(dsiMap, 0x60) != candidate.vertical.active ||
                (RKRead(dsiMap, 0x14) & 6) !=
                ((candidate.hsync_polarity == PIE_DISPLAY_SYNC_NEGATIVE ? 4U : 0U) |
                (candidate.vsync_polarity == PIE_DISPLAY_SYNC_NEGATIVE ? 2U : 0U))) continue;
            candidate.known |= PIE_DISPLAY_KNOWN_ACTIVE | PIE_DISPLAY_KNOWN_TIMING |
                PIE_DISPLAY_KNOWN_CLOCK | PIE_DISPLAY_KNOWN_POLARITY |
                PIE_DISPLAY_KNOWN_FORMAT | PIE_DISPLAY_KNOWN_FRAMEBUFFER | PIE_DISPLAY_CHECKED_REGISTERS;
            out = candidate;
            pie_boot_display_recovery_t &image = recoveries[*count - 1];
            image.version = PIE_BOOT_DISPLAY_RECOVERY_VERSION;
            image.size = sizeof(image);
            image.generation = out.generation;
            image.controller = out.controller;
            image.controller_index = out.controller_index;
            image.port = out.port;
            image.coverage = PIE_DISPLAY_RECOVERY_VOP2_FULL;
            image.register_count = PIE_BOOT_VOP2_RECOVERY_REGISTER_COUNT;
            for (unsigned i = 0; i < image.register_count; i++)
                image.registers[i] = {bootRecoveryRegisters[i].offset,
                    before.recovery_values[i] & bootRecoveryRegisters[i].mask};
        }
    }
    OSSafeReleaseNULL(dsiMap);
    OSSafeReleaseNULL(dsi);
    OSSafeReleaseNULL(cru);
    OSSafeReleaseNULL(pmu);
    OSSafeReleaseNULL(vop);
    OSSafeReleaseNULL(node);
    return error;
}

int
RKBootDisplayCapture(const PE_Video *video, pie_boot_display_t *outputs,
    pie_boot_display_recovery_t *recoveries, uint32_t *count)
{
    return RKBootDisplayObserver::capture(video, outputs, recoveries, count);
}
