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
 * Modified 2026-12-15: Arm and check hardware shutdown on both channels.
 * Modified 2026-12-15: Route shutdown to the CRU after a pin failure.
 * Modified 2026-12-15: Keep conversions running during shutdown setup and rollback.
 * Modified 2026-12-16: Prepare TSADC clocks and resets and identify failed register checks.
 * Modified 2026-12-16: Separate automatic conversion status from the TSADC controls.
 * Modified 2026-12-16: Check inherited shutdown routes before resuming conversion.
 * Modified 2026-12-16: Preserve and verify automatic controls during polarity changes and rollback.
 * Modified 2026-12-16: Track the selected parent gate and check conversion progress before pin setup.
 * Modified 2026-12-16: Clear pending status and route shutdown before starting automatic conversion.
 * Modified 2026-12-16: Capture the initial data and bound the conversion wait by the TSADC clock.
 * Modified 2026-12-17: Sequence reset release, sensor power and automatic channel selection.
 * Modified 2026-12-17: Separate automatic activity from controls and capture pending flags at startup.
 * Modified 2026-12-17: Track channel pending flags separately from conversion completion.
 * Modified 2026-12-17: Keep inherited shutdown routes through validation and pin selection.
 * Modified 2026-12-17: Track owned settings through shutdown rollback and diagnostic recovery.
 * Modified 2026-12-17: Derive the channel sample time from the converter clock.
 * Modified 2026-12-17: Check only threshold flags after clearing pending status.
 */

#ifndef _PIE_RK3568_THERMAL_INIT_H
#define _PIE_RK3568_THERMAL_INIT_H

#include <stdint.h>
#include "RK3568Thermal.h"

enum {
    TSADC_USER_CON = 0x000, TSADC_AUTO_CON = 0x004, TSADC_INT_EN = 0x008, TSADC_INT_PD = 0x00c,
    TSADC_SHUT0 = 0x040, TSADC_SHUT1 = 0x044,
    TSADC_INT0 = 0x030, TSADC_INT1 = 0x034, TSADC_LOW0 = 0x080, TSADC_LOW1 = 0x084,
    TSADC_DATA0 = 0x020, TSADC_DATA1 = 0x024,
    TSADC_HIGHT_INT_DEBOUNCE = 0x060, TSADC_HIGHT_TSHUT_DEBOUNCE = 0x064,
    TSADC_AUTO_PERIOD = 0x068, TSADC_AUTO_PERIOD_HT = 0x06c,
    TSADC_POWER = 1U << 3, TSADC_SOFTWARE = 1U << 4, TSADC_START = 1U << 5,
    TSADC_BUSY = 1U << 15, TSADC_EOC = 1U << 16, TSADC_AUTO_EN = 1U << 0,
    TSADC_Q_SEL = 1U << 1, TSADC_SOURCES = 3U << 4,
    TSADC_TSHUT_HIGH = 1U << 8,
    TSADC_TSHUT_GPIO = 3U << 4, TSADC_TSHUT_CRU = 3U << 8,
    TSADC_TSHUT_ROUTES = TSADC_TSHUT_GPIO | TSADC_TSHUT_CRU,
    TSADC_CODE_MASK = 0xfff,
    TSADC_AUTO_MASK = TSADC_AUTO_EN | TSADC_Q_SEL | TSADC_SOURCES,
    GRF_TSADC_CON = 0x600, GRF_TSADC_EN = 1U << 8, GRF_TSADC_ANALOG = 7,
    TSADC_CLOCK_MASK = 0x7f37, TSADC_CLOCK_VALUE = 0x1715, TSADC_CLOCK_CPLL = 0x1725,
    TSADC_GPLL_GATE = 1U << 4, TSADC_CPLL_GATE = 1U << 11, RK_THERMAL_PARENT_GATE = 0x38c,
    TSADC_CONVERSION_GATES = 3U << 5, TSADC_GATE_MASK = TSADC_CONVERSION_GATES | (1U << 4),
    BUS_GATE_MASK = (1U << 1) | (1U << 3),
    TSADC_RESET_MASK = (1U << 1) | (1U << 2), TSADCPHY_RESET = 1U << 7,
    TSADC_PARENT_HZ = 100000000U, TSADC_SENSOR_HZ = TSADC_PARENT_HZ / 6U,
    TSADC_CONVERTER_HZ = TSADC_SENSOR_HZ / 24U,
    TSADC_PERIOD_TICKS = 1622, TSADC_SAMPLE_TICKS = 63,
    THERMAL_SAMPLE_US = (TSADC_SAMPLE_TICKS * 1000000U + TSADC_CONVERTER_HZ - 1U) / TSADC_CONVERTER_HZ,
    THERMAL_PROGRESS_MS = (8U * (TSADC_PERIOD_TICKS + TSADC_SAMPLE_TICKS) * 1000U +
        TSADC_CONVERTER_HZ - 1U) / TSADC_CONVERTER_HZ,
    THERMAL_FIRST_PAIR_MS = 2U * THERMAL_PROGRESS_MS,
    TSADC_MANUAL_ACTIVE = TSADC_BUSY | 0x3f,
    TSADC_AUTO_CONTROL = TSADC_AUTO_MASK | TSADC_TSHUT_HIGH | (3U << 12),
    TSADC_AUTO_STATUS16 = 1U << 16, TSADC_AUTO_STATUS17 = 1U << 17,
    TSADC_AUTO_ACTIVITY = TSADC_AUTO_STATUS16 | TSADC_AUTO_STATUS17,
    TSADC_LAST_TSHUT = 3U << 24,
    TSADC_CHANNEL_PENDING = 3U << 4, TSADC_THRESHOLD_PENDING = 3U | (3U << 12),
    RK_THERMAL_ADC = 0, RK_THERMAL_CRU = 1, RK_THERMAL_GRF = 2,
    RK_THERMAL_CLOCK = 0x1cc, RK_THERMAL_GATE = 0x368,
    RK_THERMAL_RESET = 0x460, RK_THERMAL_PHY_RESET = 0x474,
};

static inline uint32_t
RK3568ThermalParentGate(uint32_t clock)
{
    return clock == TSADC_CLOCK_CPLL ? TSADC_CPLL_GATE : TSADC_GPLL_GATE;
}

struct RK3568ThermalShutdown {
    uint32_t temperature = 95000;
    uint32_t mode = 0;
    uint32_t polarity = 0;
    bool valid = true;

    bool threshold(uint32_t *code) const {
        return valid && mode <= 1 && polarity <= 1 && temperature <= INT32_MAX &&
            RK3568ThermalCode((int32_t)temperature, code);
    }
    uint32_t route() const { return mode ? TSADC_TSHUT_GPIO : TSADC_TSHUT_CRU; }
    uint32_t level() const { return polarity ? (uint32_t)TSADC_TSHUT_HIGH : 0U; }
    bool matches(uint32_t routes, uint32_t high, uint32_t first, uint32_t second, uint32_t code) const {
        return (routes == route() || (mode && routes == TSADC_TSHUT_CRU)) &&
            high == level() && first == code && second == code;
    }
};

struct RK3568ThermalData {
    uint32_t first, second;

    bool valid() const {
        int32_t temperature;
        return RK3568ThermalConvert(first, &temperature) && RK3568ThermalConvert(second, &temperature);
    }
};

template<class IO> RK3568ThermalData
RK3568ThermalRead(IO &io)
{
    return {io.read(RK_THERMAL_ADC, TSADC_DATA0), io.read(RK_THERMAL_ADC, TSADC_DATA1)};
}

template<class IO> bool
RK3568ThermalClearPending(IO &io, uint32_t mask)
{
    uint32_t pending = io.read(RK_THERMAL_ADC, TSADC_INT_PD) & mask;
    if (!pending) return true;
    io.store(RK_THERMAL_ADC, TSADC_INT_PD, pending, (pending & ~TSADC_EOC) | (TSADC_EOC & ~mask));
    return !(io.read(RK_THERMAL_ADC, TSADC_INT_PD) & mask & TSADC_THRESHOLD_PENDING);
}

struct RK3568ThermalFailure {
    const char *check = nullptr;
    uint32_t value = 0;

    bool fail(const char *name, uint32_t word)
    {
        if (check == nullptr) {
            check = name;
            value = word;
        }
        return false;
    }
};

template<class IO> bool
RK3568ThermalConfigured(IO &io)
{
    auto check = [&](const char *name, unsigned space, uint32_t offset, uint32_t mask, uint32_t expected) {
        uint32_t word = io.read(space, offset);
        return (word & mask) == expected || io.failure.fail(name, word);
    };
    return check("gate26", RK_THERMAL_CRU, RK_THERMAL_GATE, TSADC_GATE_MASK | BUS_GATE_MASK, 0) &&
        check("reset24", RK_THERMAL_CRU, RK_THERMAL_RESET, TSADC_RESET_MASK, 0) &&
        check("reset29", RK_THERMAL_CRU, RK_THERMAL_PHY_RESET, TSADCPHY_RESET, 0) &&
        check("analog", RK_THERMAL_GRF, GRF_TSADC_CON, GRF_TSADC_EN | GRF_TSADC_ANALOG,
            GRF_TSADC_EN | GRF_TSADC_ANALOG) &&
        check("auto", RK_THERMAL_ADC, TSADC_AUTO_CON, TSADC_AUTO_MASK, TSADC_AUTO_MASK) &&
        check("user", RK_THERMAL_ADC, TSADC_USER_CON, 0x1ffU << 6, TSADC_SAMPLE_TICKS << 6) &&
        check("period", RK_THERMAL_ADC, TSADC_AUTO_PERIOD, UINT32_MAX, TSADC_PERIOD_TICKS) &&
        check("period-ht", RK_THERMAL_ADC, TSADC_AUTO_PERIOD_HT, UINT32_MAX, TSADC_PERIOD_TICKS);
}

struct RK3568ThermalOwnership {
    struct Field {
        const char *name;
        unsigned space;
        uint32_t offset, watch_mask, write_mask, initial, expected;
    } fields[20] = {};
    unsigned count = 0, reset_index = 0, phy_reset_index = 0, auto_index = 0;
    unsigned shut0 = 0, shut1 = 0, routes = 0;
    bool lost = false, resetting = false;

    template<class IO> unsigned watch(IO &io, const char *name, unsigned space, uint32_t offset,
        uint32_t watch_mask, uint32_t write_mask)
    {
        if (count == sizeof(fields) / sizeof(fields[0])) {
            lost = true;
            io.failure.fail("fields", count);
            return 0;
        }
        uint32_t value = io.read(space, offset) & watch_mask;
        fields[count] = Field{name, space, offset, watch_mask, write_mask, value, value};
        return count++;
    }

    template<class IO> bool matches(IO &io, bool skip_adc = false)
    {
        if (lost) return false;
        for (unsigned i = 0; i < count; ++i) {
            const Field &field = fields[i];
            if (skip_adc && field.space == RK_THERMAL_ADC) continue;
            uint32_t word = io.read(field.space, field.offset);
            if ((word & field.watch_mask) != field.expected) {
                lost = true;
                return io.failure.fail(field.name, word);
            }
        }
        return true;
    }

    template<class IO> bool write(IO &io, Field &field, uint32_t value)
    {
        uint32_t next = (field.expected & ~field.write_mask) | (value & field.write_mask);
        if (next == field.expected) return true;
        io.store(field.space, field.offset, field.write_mask, next);
        uint32_t word = io.read(field.space, field.offset);
        if ((word & field.watch_mask) != next) {
            if (field.space == RK_THERMAL_ADC && field.offset == TSADC_AUTO_CON &&
                (field.expected & TSADC_AUTO_EN) && (word & TSADC_AUTO_CONTROL) == (next & ~TSADC_AUTO_EN))
                field.expected = word & TSADC_AUTO_CONTROL;
            else if ((word & field.watch_mask) != field.expected) lost = true;
            return io.failure.fail(field.name, word);
        }
        field.expected = next;
        return true;
    }

    template<class IO> bool set(IO &io, unsigned index, uint32_t value, bool skip_adc = false)
    {
        return index < count && matches(io, skip_adc) && write(io, fields[index], value);
    }

    template<class IO> bool undo(IO &io, unsigned index, uint32_t value)
    {
        if (index >= count) return false;
        Field &field = fields[index];
        for (unsigned attempt = 0; attempt < 2; ++attempt) {
            if ((io.read(field.space, field.offset) & field.watch_mask) != field.expected) return false;
            if (write(io, field, value)) return true;
        }
        return false;
    }

    template<class IO> bool accept_reset(IO &io)
    {
        if (!matches(io, true)) return false;
        for (unsigned i = 0; i < count; ++i) {
            Field &field = fields[i];
            if (field.space != RK_THERMAL_ADC) continue;
            uint32_t word = io.read(field.space, field.offset);
            if ((field.write_mask == 0 && word != field.initial) ||
                (field.offset == TSADC_USER_CON && (word & TSADC_MANUAL_ACTIVE)) ||
                (field.offset == TSADC_AUTO_CON && (word & ~TSADC_LAST_TSHUT))) {
                lost = true;
                return io.failure.fail(field.name, word);
            }
            field.expected = word & field.watch_mask;
        }
        resetting = false;
        return true;
    }

    template<class IO> bool release_resets(IO &io)
    {
        if (!set(io, reset_index, 0, true)) return false;
        if (fields[phy_reset_index].expected) {
            io.delay(10);
            if (!set(io, phy_reset_index, 0, true)) return false;
        }
        io.delay(10);
        return true;
    }

    template<class IO> const char *prepare(IO &io, const RK3568ThermalShutdown &shutdown)
    {
        uint32_t code;
        if (!shutdown.threshold(&code)) return "dt";
        fields[shut0].write_mask = fields[shut1].write_mask = TSADC_CODE_MASK;
        fields[routes].write_mask = TSADC_TSHUT_ROUTES;
        if (!set(io, shut0, code)) return "shut0";
        if (!set(io, shut1, code)) return "shut1";
        if (!set(io, auto_index, shutdown.level())) return "polarity";
        if (!RK3568ThermalClearPending(io, UINT32_MAX)) return "pending";
        return nullptr;
    }

    template<class IO> bool restore(IO &io)
    {
        if (resetting && (!release_resets(io) || !accept_reset(io))) return false;
        if (!matches(io)) return false;
        if (routes && fields[routes].expected && !undo(io, routes, 0)) return false;
        Field &automatic = fields[auto_index];
        if (automatic.space == RK_THERMAL_ADC && automatic.expected != automatic.initial &&
            !(automatic.initial & TSADC_AUTO_EN)) {
            if (!undo(io, auto_index, automatic.initial) || !io.wait_idle()) return false;
        }
        for (unsigned i = count; i != 0; --i) {
            Field &field = fields[i - 1];
            if (field.write_mask && (!matches(io, field.space == RK_THERMAL_CRU) ||
                !undo(io, i - 1, field.initial))) return false;
        }
        return matches(io, true);
    }
};

struct RK3568ThermalStart {
    RK3568ThermalOwnership ownership;
    RK3568ThermalData initial = {};
    uint32_t pending = 0;
    bool prepared = false;
    const char *failure = nullptr;
};

template<class IO> bool
RK3568ThermalInitialize(IO &io, bool *restored, bool *ownership_lost, uint32_t clock,
    const RK3568ThermalShutdown &shutdown, RK3568ThermalStart &start)
{
    start = {};
    RK3568ThermalOwnership &ownership = start.ownership;
    bool accepted = [&]() {
        uint32_t parent_mask = RK3568ThermalParentGate(clock);
        unsigned gate = ownership.watch(io, "gate26", RK_THERMAL_CRU, RK_THERMAL_GATE,
            TSADC_GATE_MASK | BUS_GATE_MASK, TSADC_GATE_MASK | BUS_GATE_MASK);
        unsigned parent = ownership.watch(io, "gate35", RK_THERMAL_CRU, RK_THERMAL_PARENT_GATE,
            parent_mask, parent_mask);
        unsigned select = ownership.watch(io, "clk51", RK_THERMAL_CRU, RK_THERMAL_CLOCK,
            TSADC_CLOCK_MASK, TSADC_CLOCK_MASK);
        ownership.reset_index = ownership.watch(io, "reset24", RK_THERMAL_CRU, RK_THERMAL_RESET,
            TSADC_RESET_MASK, TSADC_RESET_MASK);
        ownership.phy_reset_index = ownership.watch(io, "reset29", RK_THERMAL_CRU, RK_THERMAL_PHY_RESET,
            TSADCPHY_RESET, TSADCPHY_RESET);
        unsigned analog = ownership.watch(io, "analog", RK_THERMAL_GRF, GRF_TSADC_CON,
            GRF_TSADC_EN | GRF_TSADC_ANALOG, GRF_TSADC_EN | GRF_TSADC_ANALOG);
        bool gated = ownership.fields[gate].initial || ownership.fields[parent].initial ||
            ownership.fields[select].initial != clock || ownership.fields[ownership.reset_index].initial ||
            ownership.fields[ownership.phy_reset_index].initial;
        if ((gated && !ownership.set(io, gate, TSADC_CONVERSION_GATES)) ||
            !ownership.set(io, parent, 0) ||
            !ownership.set(io, select, clock) || !ownership.release_resets(io)) return false;
        uint32_t auto_con = io.read(RK_THERMAL_ADC, TSADC_AUTO_CON);
        if ((auto_con & TSADC_AUTO_EN) == 0) {
            if (auto_con & ~TSADC_LAST_TSHUT) return io.failure.fail("auto", auto_con);
            uint32_t manual = io.read(RK_THERMAL_ADC, TSADC_USER_CON);
            if (manual & TSADC_MANUAL_ACTIVE) return io.failure.fail("user", manual);
        } else if (gated || ownership.fields[analog].initial != (GRF_TSADC_EN | GRF_TSADC_ANALOG)) {
            uint32_t routes = io.read(RK_THERMAL_ADC, TSADC_INT_EN) & TSADC_TSHUT_ROUTES;
            if (routes) {
                uint32_t code;
                uint32_t first = io.read(RK_THERMAL_ADC, TSADC_SHUT0) & TSADC_CODE_MASK;
                uint32_t second = io.read(RK_THERMAL_ADC, TSADC_SHUT1) & TSADC_CODE_MASK;
                if (!shutdown.threshold(&code) ||
                    !shutdown.matches(routes, auto_con & TSADC_TSHUT_HIGH, first, second, code))
                    return io.failure.fail("shutdown", routes);
            }
        }
        if (!ownership.set(io, gate, 0) || !io.clock_good()) return false;

        auto enable_analog = [&]() {
            uint32_t current = ownership.fields[analog].expected;
            if (!(current & GRF_TSADC_EN) && current && !(auto_con & TSADC_AUTO_EN)) {
                if (!ownership.set(io, analog, 0)) return false;
                current = 0;
            }
            current |= GRF_TSADC_EN;
            if (!ownership.set(io, analog, current)) return false;
            io.delay(15);
            for (unsigned bit = 1; bit <= GRF_TSADC_ANALOG; bit <<= 1) {
                current |= bit;
                if (!ownership.set(io, analog, current)) return false;
            }
            io.delay(100);
            return true;
        };
        if ((auto_con & TSADC_AUTO_EN) != 0) {
            start.pending = io.read(RK_THERMAL_ADC, TSADC_INT_PD);
            start.initial = RK3568ThermalRead(io);
            return enable_analog() && io.configured() && io.clock_good();
        }
        unsigned user = ownership.watch(io, "user", RK_THERMAL_ADC, TSADC_USER_CON, 0x7fff, 0x7fff);
        ownership.auto_index = ownership.watch(io, "auto", RK_THERMAL_ADC, TSADC_AUTO_CON,
            TSADC_AUTO_CONTROL, TSADC_AUTO_CONTROL);
        unsigned period = ownership.watch(io, "period", RK_THERMAL_ADC, TSADC_AUTO_PERIOD,
            UINT32_MAX, UINT32_MAX);
        unsigned high_period = ownership.watch(io, "period-ht", RK_THERMAL_ADC, TSADC_AUTO_PERIOD_HT,
            UINT32_MAX, UINT32_MAX);
        unsigned debounce = ownership.watch(io, "debounce", RK_THERMAL_ADC, TSADC_HIGHT_INT_DEBOUNCE,
            0xff, 0xff);
        unsigned high_debounce = ownership.watch(io, "tshut-db", RK_THERMAL_ADC, TSADC_HIGHT_TSHUT_DEBOUNCE,
            0xff, 0xff);
        unsigned int0 = 0, int1 = 0;
        const struct { const char *name; uint32_t offset; unsigned *index; } alarms[] = {
            {"int-en", TSADC_INT_EN, &ownership.routes},
            {"int0", TSADC_INT0, &int0}, {"int1", TSADC_INT1, &int1},
            {"shut0", TSADC_SHUT0, &ownership.shut0}, {"shut1", TSADC_SHUT1, &ownership.shut1},
            {"low0", TSADC_LOW0, nullptr}, {"low1", TSADC_LOW1, nullptr},
        };
        for (const auto &alarm : alarms) {
            unsigned index = ownership.watch(io, alarm.name, RK_THERMAL_ADC, alarm.offset, UINT32_MAX, 0);
            uint32_t word = ownership.fields[index].initial;
            if (word != 0) return io.failure.fail(alarm.name, word);
            if (alarm.index) *alarm.index = index;
        }
        uint32_t automatic = io.read(RK_THERMAL_ADC, TSADC_AUTO_CON);
        uint32_t manual = io.read(RK_THERMAL_ADC, TSADC_USER_CON);
        bool autoChanged = (automatic & ~TSADC_LAST_TSHUT) != 0;
        if (autoChanged || (manual & TSADC_MANUAL_ACTIVE)) {
            ownership.lost = true;
            return autoChanged ? io.failure.fail("auto", automatic) : io.failure.fail("user", manual);
        }
        if (!ownership.set(io, ownership.reset_index, TSADC_RESET_MASK)) return false;
        ownership.resetting = true;
        if (!ownership.set(io, ownership.phy_reset_index, TSADCPHY_RESET, true)) return false;
        io.delay(10);
        if (!ownership.release_resets(io) || !ownership.accept_reset(io) || !enable_analog()) return false;
        ownership.fields[int0].write_mask = ownership.fields[int1].write_mask = TSADC_CODE_MASK;
        if (!ownership.set(io, user, TSADC_SAMPLE_TICKS << 6) || !ownership.set(io, period, TSADC_PERIOD_TICKS) ||
            !ownership.set(io, high_period, TSADC_PERIOD_TICKS) ||
            !ownership.set(io, int0, TSADC_CODE_MASK) || !ownership.set(io, int1, TSADC_CODE_MASK) ||
            !ownership.set(io, debounce, 4) || !ownership.set(io, high_debounce, 4)) return false;
        start.failure = ownership.prepare(io, shutdown);
        if (start.failure) {
            if (!ownership.set(io, ownership.routes, 0) || !ownership.set(io, ownership.auto_index, 0) ||
                !ownership.set(io, ownership.shut1, 0) || !ownership.set(io, ownership.shut0, 0)) return false;
            io.failure = {};
        } else {
            start.prepared = true;
        }
        uint32_t controls = TSADC_AUTO_MASK | (start.prepared ? shutdown.level() : 0U);
        if (!ownership.set(io, ownership.auto_index, controls & ~TSADC_AUTO_EN)) return false;
        start.initial = RK3568ThermalRead(io);
        if (!ownership.set(io, ownership.auto_index, controls)) return false;
        return io.configured() && io.clock_good();
    }();
    *restored = accepted || ownership.restore(io);
    *ownership_lost = ownership.lost;
    return accepted;
}

template<class IO> const char *
RK3568ThermalArm(IO &io, const RK3568ThermalShutdown &shutdown, const char **fallback,
    RK3568ThermalStart &start)
{
    *fallback = nullptr;
    if (start.failure) return start.failure;
    uint32_t code;
    if (!shutdown.threshold(&code)) return "dt";
    uint32_t route = shutdown.route();
    uint32_t polarity = shutdown.level();
    auto read = [&](uint32_t offset, uint32_t mask) {
        return io.read(RK_THERMAL_ADC, offset) & mask;
    };
    RK3568ThermalOwnership &owned = start.ownership;
    uint32_t previous = 0, automatic = TSADC_AUTO_MASK;
    if (!start.prepared) {
        owned.routes = owned.watch(io, "int-en", RK_THERMAL_ADC, TSADC_INT_EN, UINT32_MAX, TSADC_TSHUT_ROUTES);
        owned.auto_index = owned.watch(io, "auto", RK_THERMAL_ADC, TSADC_AUTO_CON,
            TSADC_AUTO_CONTROL, TSADC_AUTO_CONTROL);
        owned.shut0 = owned.watch(io, "shut0", RK_THERMAL_ADC, TSADC_SHUT0, UINT32_MAX, TSADC_CODE_MASK);
        owned.shut1 = owned.watch(io, "shut1", RK_THERMAL_ADC, TSADC_SHUT1, UINT32_MAX, TSADC_CODE_MASK);
        previous = owned.fields[owned.routes].initial & TSADC_TSHUT_ROUTES;
        automatic = owned.fields[owned.auto_index].initial;
        if ((automatic & TSADC_AUTO_MASK) != TSADC_AUTO_MASK) return "auto";
        uint32_t first = owned.fields[owned.shut0].initial & TSADC_CODE_MASK;
        uint32_t second = owned.fields[owned.shut1].initial & TSADC_CODE_MASK;
        if ((previous || first || second) &&
            !shutdown.matches(previous, automatic & TSADC_TSHUT_HIGH, first, second, code)) return "state";
    }
    uint32_t targetAuto = (automatic & ~TSADC_TSHUT_HIGH) | polarity;

    auto rollback = [&](const char *step) {
        if (!owned.undo(io, owned.routes, previous)) return "restore";
        if (previous == 0) {
            bool restored = owned.undo(io, owned.auto_index, automatic);
            restored &= owned.undo(io, owned.shut1, 0);
            restored &= owned.undo(io, owned.shut0, 0);
            if (!restored) return "restore";
        }
        return step;
    };
    auto verified = [&](uint32_t target) {
        return read(TSADC_SHUT0, TSADC_CODE_MASK) == code &&
            read(TSADC_SHUT1, TSADC_CODE_MASK) == code &&
            read(TSADC_AUTO_CON, TSADC_AUTO_CONTROL) == targetAuto &&
            read(TSADC_INT_EN, TSADC_TSHUT_ROUTES) == target &&
            io.configured() && io.clock_good();
    };
    if (!start.prepared && previous == 0) {
        if (!owned.set(io, owned.shut0, code)) return rollback("shut0");
        if (!owned.set(io, owned.shut1, code)) return rollback("shut1");
        if (!owned.set(io, owned.auto_index, targetAuto)) return rollback("polarity");
    }
    if (!io.wait_start(start)) return rollback("conversion timeout");
    if (!verified(previous)) return rollback("readback");
    if (shutdown.mode) {
        *fallback = io.shutdown_pin();
        if (*fallback) route = TSADC_TSHUT_CRU;
    }
    if (route != previous) {
        uint32_t pending = start.prepared ? UINT32_MAX : (uint32_t)TSADC_CHANNEL_PENDING;
        if (!RK3568ThermalClearPending(io, pending)) return rollback("pending");
        if (!RK3568ThermalRead(io).valid()) return rollback("readback");
        if (!owned.set(io, owned.routes, route)) return rollback(*fallback ? "fallback" : "route");
    }
    if (!verified(route)) return rollback(*fallback ? "fallback" : "readback");
    return nullptr;
}

#endif
