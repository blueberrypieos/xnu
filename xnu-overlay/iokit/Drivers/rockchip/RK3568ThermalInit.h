/*
 * SPDX-License-Identifier: ISC
 * Copyright (c) 2017 Mark Kettenis <kettenis@openbsd.org>
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 * Modified 2026-11-29: Restore owned controls after rejected thermal initialization.
 */

#ifndef _PIE_RK3568_THERMAL_INIT_H
#define _PIE_RK3568_THERMAL_INIT_H

#include <stdint.h>

enum {
    TSADC_USER_CON = 0x000, TSADC_AUTO_CON = 0x004, TSADC_INT_EN = 0x008,
    TSADC_SHUT0 = 0x040, TSADC_SHUT1 = 0x044,
    TSADC_INT0 = 0x030, TSADC_INT1 = 0x034, TSADC_LOW0 = 0x080, TSADC_LOW1 = 0x084,
    TSADC_DATA0 = 0x020, TSADC_DATA1 = 0x024,
    TSADC_HIGHT_INT_DEBOUNCE = 0x060, TSADC_HIGHT_TSHUT_DEBOUNCE = 0x064,
    TSADC_AUTO_PERIOD = 0x068, TSADC_AUTO_PERIOD_HT = 0x06c,
    TSADC_BUSY = 1U << 15, TSADC_AUTO_EN = 1U << 0,
    TSADC_Q_SEL = 1U << 1, TSADC_SOURCES = 3U << 4,
    TSADC_AUTO_MASK = TSADC_AUTO_EN | TSADC_Q_SEL | TSADC_SOURCES,
    GRF_TSADC_CON = 0x600, GRF_TSADC_EN = 1U << 8, GRF_TSADC_ANALOG = 7,
    GRF_TSADC_ANALOG_MASK = 0x7f,
    TSADC_CLOCK_MASK = 0x7f37, TSADC_CLOCK_VALUE = 0x1715,
    TSADC_GATE_MASK = 7U << 4, BUS_GATE_MASK = (1U << 1) | (1U << 3),
    TSADC_RESET_MASK = (1U << 1) | (1U << 2), TSADCPHY_RESET = 1U << 7,
    THERMAL_PROGRESS_MS = 20,
    TSADC_MANUAL_ACTIVE = TSADC_BUSY | 0x3f,
    TSADC_AUTO_CONTROL = TSADC_AUTO_MASK | (1U << 8) | (3U << 12) | (1U << 17),
    TSADC_AUTO_TRACK = TSADC_AUTO_CONTROL | (3U << 24),
    RK_THERMAL_ADC = 0, RK_THERMAL_CRU = 1, RK_THERMAL_GRF = 2,
    RK_THERMAL_CLOCK = 0x1cc, RK_THERMAL_GATE = 0x368,
    RK_THERMAL_RESET = 0x460, RK_THERMAL_PHY_RESET = 0x474,
};

struct RK3568ThermalOwnership {
    struct Field {
        unsigned space;
        uint32_t offset, watch_mask, write_mask, initial, expected, reset;
    } fields[20] = {};
    unsigned count = 0, reset_index = 0, phy_reset_index = 0, auto_index = 0;
    bool lost = false, resetting = false;

    template<class IO> unsigned watch(IO &io, unsigned space, uint32_t offset,
        uint32_t watch_mask, uint32_t write_mask, uint32_t reset = 0)
    {
        if (count == sizeof(fields) / sizeof(fields[0])) { lost = true; return count; }
        uint32_t value = io.read(space, offset) & watch_mask;
        fields[count] = Field{space, offset, watch_mask, write_mask, value, value, reset & watch_mask};
        return count++;
    }

    template<class IO> bool matches(IO &io, bool skip_adc = false)
    {
        if (lost) return false;
        for (unsigned i = 0; i < count; ++i) {
            const Field &field = fields[i];
            if (skip_adc && field.space == RK_THERMAL_ADC) continue;
            if ((io.read(field.space, field.offset) & field.watch_mask) != field.expected) {
                lost = true;
                return false;
            }
        }
        return true;
    }

    template<class IO> bool set(IO &io, unsigned index, uint32_t value, bool skip_adc = false)
    {
        if (index >= count || !matches(io, skip_adc)) return false;
        Field &field = fields[index];
        uint32_t next = (field.expected & ~field.write_mask) | (value & field.write_mask);
        if (next == field.expected) return true;
        io.store(field.space, field.offset, field.write_mask, next);
        uint32_t observed = io.read(field.space, field.offset) & field.watch_mask;
        if (observed != next) {
            if (observed != field.expected) lost = true;
            return false;
        }
        field.expected = next;
        return true;
    }

    template<class IO> bool accept_reset(IO &io)
    {
        if (!matches(io, true)) return false;
        for (unsigned i = 0; i < count; ++i) {
            const Field &field = fields[i];
            if (field.space == RK_THERMAL_ADC &&
                (io.read(field.space, field.offset) & field.watch_mask) != field.reset) {
                lost = true;
                return false;
            }
        }
        for (unsigned i = 0; i < count; ++i)
            if (fields[i].space == RK_THERMAL_ADC) fields[i].expected = fields[i].reset;
        resetting = false;
        return true;
    }

    template<class IO> bool restore(IO &io)
    {
        if (resetting) {
            if (!set(io, phy_reset_index, fields[phy_reset_index].initial, true) ||
                !set(io, reset_index, fields[reset_index].initial, true) || !accept_reset(io))
                return false;
        }
        if (!matches(io)) return false;
        Field &automatic = fields[auto_index];
        if (automatic.space == RK_THERMAL_ADC && (automatic.expected & TSADC_AUTO_EN) != 0 &&
            automatic.expected != automatic.initial) {
            if (!set(io, auto_index, automatic.initial) || !io.wait_idle()) return false;
        }
        for (unsigned i = count; i != 0; --i) {
            Field &field = fields[i - 1];
            if (field.write_mask != 0 && !set(io, i - 1, field.initial)) return false;
        }
        return matches(io);
    }
};

template<class IO> bool
RK3568ThermalInitialize(IO &io, bool *restored, bool *ownership_lost)
{
    RK3568ThermalOwnership ownership;
    bool accepted = [&]() {
        uint32_t gate = io.read(RK_THERMAL_CRU, RK_THERMAL_GATE);
        if ((gate & BUS_GATE_MASK) != 0 ||
            (io.read(RK_THERMAL_CRU, RK_THERMAL_RESET) & TSADC_RESET_MASK) != 0 ||
            (io.read(RK_THERMAL_CRU, RK_THERMAL_PHY_RESET) & TSADCPHY_RESET) != 0 ||
            (io.read(RK_THERMAL_GRF, GRF_TSADC_CON) &
            (GRF_TSADC_ANALOG_MASK & ~GRF_TSADC_ANALOG)) != 0) return false;
        unsigned gate_index = ownership.watch(io, RK_THERMAL_CRU, RK_THERMAL_GATE,
            TSADC_GATE_MASK | BUS_GATE_MASK, TSADC_GATE_MASK);
        unsigned clock_index = ownership.watch(io, RK_THERMAL_CRU, RK_THERMAL_CLOCK,
            TSADC_CLOCK_MASK, TSADC_CLOCK_MASK);
        ownership.reset_index = ownership.watch(io, RK_THERMAL_CRU, RK_THERMAL_RESET,
            TSADC_RESET_MASK, TSADC_RESET_MASK);
        ownership.phy_reset_index = ownership.watch(io, RK_THERMAL_CRU, RK_THERMAL_PHY_RESET,
            TSADCPHY_RESET, TSADCPHY_RESET);
        unsigned analog_index = ownership.watch(io, RK_THERMAL_GRF, GRF_TSADC_CON,
            GRF_TSADC_EN | GRF_TSADC_ANALOG_MASK, GRF_TSADC_EN | GRF_TSADC_ANALOG);
        if (ownership.fields[gate_index].initial != (gate & (TSADC_GATE_MASK | BUS_GATE_MASK)) ||
            ownership.fields[ownership.reset_index].initial != 0 ||
            ownership.fields[ownership.phy_reset_index].initial != 0 ||
            (ownership.fields[analog_index].initial &
            (GRF_TSADC_ANALOG_MASK & ~GRF_TSADC_ANALOG)) != 0) return false;
        if (!ownership.set(io, gate_index, 0)) return false;
        unsigned user_index = ownership.watch(io, RK_THERMAL_ADC, TSADC_USER_CON, 0x7fff, 0x7fff, 0x200);
        ownership.auto_index = ownership.watch(io, RK_THERMAL_ADC, TSADC_AUTO_CON,
            TSADC_AUTO_TRACK, TSADC_AUTO_CONTROL);
        unsigned period = ownership.watch(io, RK_THERMAL_ADC, TSADC_AUTO_PERIOD,
            UINT32_MAX, UINT32_MAX, 0x10000);
        unsigned high_period = ownership.watch(io, RK_THERMAL_ADC, TSADC_AUTO_PERIOD_HT,
            UINT32_MAX, UINT32_MAX, 0x10000);
        unsigned debounce = ownership.watch(io, RK_THERMAL_ADC, TSADC_HIGHT_INT_DEBOUNCE, 0xff, 0xff, 3);
        unsigned high_debounce = ownership.watch(io, RK_THERMAL_ADC, TSADC_HIGHT_TSHUT_DEBOUNCE, 0xff, 0xff, 3);
        const uint32_t untouched[] = { TSADC_INT_EN, TSADC_INT0, TSADC_INT1,
            TSADC_SHUT0, TSADC_SHUT1, TSADC_LOW0, TSADC_LOW1 };
        for (unsigned i = 0; i < sizeof(untouched) / sizeof(untouched[0]); ++i)
            ownership.watch(io, RK_THERMAL_ADC, untouched[i], UINT32_MAX, 0);
        uint32_t auto_con = io.read(RK_THERMAL_ADC, TSADC_AUTO_CON);
        if ((auto_con & TSADC_AUTO_EN) != 0)
            return (gate & TSADC_GATE_MASK) == 0 && io.configured() && io.clock_good();
        if (auto_con != 0 || (io.read(RK_THERMAL_ADC, TSADC_USER_CON) & TSADC_MANUAL_ACTIVE) != 0)
            return false;
        for (unsigned i = 0; i < sizeof(untouched) / sizeof(untouched[0]); ++i)
            if (io.read(RK_THERMAL_ADC, untouched[i]) != 0) return false;
        if (!ownership.set(io, clock_index, TSADC_CLOCK_VALUE) || !io.clock_good()) return false;
        if ((io.read(RK_THERMAL_ADC, TSADC_USER_CON) & TSADC_MANUAL_ACTIVE) != 0) {
            ownership.lost = true;
            return false;
        }
        if (!ownership.set(io, ownership.reset_index, TSADC_RESET_MASK)) return false;
        ownership.resetting = true;
        if (!ownership.set(io, ownership.phy_reset_index, TSADCPHY_RESET, true)) return false;
        io.delay(10);
        if (!ownership.set(io, ownership.phy_reset_index, 0, true) ||
            !ownership.set(io, ownership.reset_index, 0, true) || !ownership.accept_reset(io)) return false;
        if (!ownership.set(io, user_index, 63U << 6) || !ownership.set(io, period, 1622) ||
            !ownership.set(io, high_period, 1622) || !ownership.set(io, debounce, 4) ||
            !ownership.set(io, high_debounce, 4) ||
            !ownership.set(io, analog_index, ownership.fields[analog_index].expected | GRF_TSADC_EN)) return false;
        io.delay(15);
        if (!ownership.set(io, analog_index, GRF_TSADC_EN | GRF_TSADC_ANALOG)) return false;
        io.delay(100);
        if (!ownership.set(io, ownership.auto_index, TSADC_AUTO_MASK)) return false;
        return io.configured() && io.clock_good();
    }();
    *restored = accepted || ownership.restore(io);
    *ownership_lost = ownership.lost;
    return accepted;
}

#endif
