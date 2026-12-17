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
 * Modified 2026-11-29: Provide bounded RK3568 thermal observations on PIE.
 * Modified 2026-11-29: Restore owned controls after rejected initialization.
 * Modified 2026-12-15: Read and apply hardware shutdown settings.
 * Modified 2026-12-15: Select and verify the RK3566 shutdown pin.
 * Modified 2026-12-15: Start observations independently of hardware shutdown.
 * Modified 2026-12-16: Select and verify a 100 MHz parent and report measurement failures.
 * Modified 2026-12-16: Read shutdown settings before starting the converter.
 * Modified 2026-12-16: Verify measurement after shutdown setup fails.
 * Modified 2026-12-16: Check the selected parent gate and wait for a conversion at startup.
 * Modified 2026-12-16: Verify shutdown settings prepared before conversion starts.
 * Modified 2026-12-16: Check automatic conversion progress from channel data and automatic status.
 * Modified 2026-12-17: Track ADC activity and probe channel zero after an automatic timeout.
 * Modified 2026-12-17: Wait for the first valid pair or fresh evidence on a running converter.
 * Modified 2026-12-17: Check both channels and track each activity bit during startup and observation.
 * Modified 2026-12-17: Reserve the shutdown pin after route verification and restore it on failure.
 * Modified 2026-12-17: Restore owned controls when a diagnostic conversion fails to resume.
 * Modified 2026-12-17: Discard invalid scans and keep the pin selected while GPIO shutdown is routed.
 * Modified 2026-12-17: Wait one sample for DATA1 after DATA0 changes on a warm start.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>

#include "RKSoC.h"
#include "RK3568Thermal.h"
#include "PieThermal.h"

#include "RK3568ThermalInit.h"

static uint64_t
thermalNanoseconds(void)
{
    uint64_t value;
    absolutetime_to_nanoseconds(mach_absolute_time(), &value);
    return value;
}

class RKTSADC : public IOService
{
    OSDeclareDefaultStructors(RKTSADC);

    IOMemoryMap *adc, *cru, *grf;
    IOLock *lock;
    bool stopping;
    uint64_t sequence;
    uint32_t clockSelection, clockWords[5];

    bool parentClock(uint32_t clock, bool capture, RK3568ThermalFailure &failure);
    bool sourceClock(uint32_t *sensor, uint32_t *converter, RK3568ThermalFailure &failure);
    bool initialize(IOService *provider, const RK3568ThermalShutdown &shutdown);
    struct Registers;
    IOReturn observe(struct PieThermalSnapshot *snapshot);

public:
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait,
        void *arg0, void *arg1, void *arg2, void *arg3) APPLE_KEXT_OVERRIDE;
};

#define super IOService
OSDefineMetaClassAndStructors(RKTSADC, IOService);

bool
RKTSADC::parentClock(uint32_t clock, bool capture, RK3568ThermalFailure &failure)
{
    bool cpll = clock == TSADC_CLOCK_CPLL;
    uint32_t base = cpll ? RK_CRU_CPLL_CON0 : RK_CRU_GPLL_CON0;
    unsigned shift = cpll ? RK_CRU_CPLL_MODE_SHIFT : RK_CRU_GPLL_MODE_SHIFT;
    uint32_t divider = cpll ? RK_CRU_CLKSEL(82) : RK_CRU_CLKSEL(77);
    const uint32_t offsets[] = {base, base + 4, base + 8, RK_CRU_MODE_CON, divider};
    const uint32_t masks[] = {UINT32_MAX, UINT32_MAX, UINT32_MAX, 3U << shift, 31U};
    uint32_t words[5];
    for (unsigned i = 0; i < 5; ++i) words[i] = RKRead(cru, offsets[i]);
    if (((words[3] >> shift) & 3) != 1) return failure.fail("pll-mode", words[3]);
    if ((words[1] & (1U << 10)) == 0) return failure.fail(cpll ? "cpll-lock" : "gpll-lock", words[1]);
    uint64_t parent = RKPLLRate(cru, base, RK_CRU_MODE_CON, shift);
    if (parent == 0 || parent % TSADC_PARENT_HZ != 0)
        return failure.fail(cpll ? "cpll-hz" : "gpll-hz", (uint32_t)parent);
    if (parent / TSADC_PARENT_HZ != (words[4] & 31U) + 1)
        return failure.fail(cpll ? "clk82" : "clk77", words[4]);
    for (unsigned i = 0; i < 5; ++i) {
        uint32_t word = RKRead(cru, offsets[i]);
        if (((word ^ words[i]) & masks[i]) || (!capture && ((word ^ clockWords[i]) & masks[i]))) {
            const char *names[] = {"pll0", "pll1", "pll2", "pll-mode", cpll ? "clk82" : "clk77"};
            return failure.fail(names[i], word);
        }
    }
    if (capture) {
        clockSelection = clock;
        bcopy(words, clockWords, sizeof(words));
    }
    return true;
}

bool
RKTSADC::sourceClock(uint32_t *sensor, uint32_t *converter, RK3568ThermalFailure &failure)
{
    uint32_t word = RKRead(cru, RK_CRU_CLKSEL(51));
    if ((word & TSADC_CLOCK_MASK) != clockSelection) return failure.fail("clk51", word);
    word = RKRead(cru, RK_CRU_GATE(35));
    if (word & RK3568ThermalParentGate(clockSelection)) return failure.fail("gate35", word);
    word = RKRead(cru, RK_CRU_GATE(26));
    if (word & (TSADC_GATE_MASK | BUS_GATE_MASK)) return failure.fail("gate26", word);
    if (!parentClock(clockSelection, false, failure)) return false;
    *sensor = TSADC_SENSOR_HZ;
    *converter = TSADC_CONVERTER_HZ;
    return true;
}

struct RKTSADC::Registers {
    RKTSADC *owner;
    IOService *provider;
    RK3568ThermalFailure failure = {};
    bool timedOut = false;
    RK3568ThermalData lastPoll = {};
    IOMemoryMap *pinMap = nullptr;
    uint32_t pinOriginal = 0;
    const char *shutdown_pin();
    bool finish_pin(bool armed);
    IOMemoryMap *map(unsigned space) {
        return space == RK_THERMAL_ADC ? owner->adc :
            space == RK_THERMAL_CRU ? owner->cru : owner->grf;
    }
    uint32_t read(unsigned space, uint32_t offset) { return RKRead(map(space), offset); }
    void store(unsigned space, uint32_t offset, uint32_t mask, uint32_t value) {
        if (space == RK_THERMAL_ADC)
            *(volatile uint32_t *)(map(space)->getVirtualAddress() + offset) = value;
        else RKWriteMasked(map(space), offset, mask, value);
    }
    void delay(unsigned microseconds) { IODelay(microseconds); }
    bool configured(void) { return RK3568ThermalConfigured(*this); }
    bool clock_good(void) {
        uint32_t sensor, converter;
        return owner->sourceClock(&sensor, &converter, failure);
    }
    bool wait_scan(const RK3568ThermalStart *start) {
        const bool cold = start && start->prepared && !start->initial.first && !start->initial.second;
        uint32_t pending = start ? start->pending : read(RK_THERMAL_ADC, TSADC_INT_PD);
        RK3568ThermalData last = start ? start->initial : RK3568ThermalRead(*this);
        uint64_t until;
        clock_interval_to_deadline(start ? THERMAL_FIRST_PAIR_MS : THERMAL_PROGRESS_MS,
            kMillisecondScale, &until);
        RK3568ThermalProgress status16 = {}, status17 = {}, converter = {}, eoc = {};
        eoc.busy = !(pending & TSADC_EOC);
        uint32_t fresh = 0;
        unsigned changes = 0;
        uint64_t now, data1Ready = 0;
        while ((now = mach_absolute_time()) < until) {
            if (!cold) {
                uint32_t automatic = read(RK_THERMAL_ADC, TSADC_AUTO_CON);
                RK3568ThermalAdvanced(&status16, automatic & TSADC_AUTO_STATUS16);
                RK3568ThermalAdvanced(&status17, automatic & TSADC_AUTO_STATUS17);
                RK3568ThermalAdvanced(&converter, read(RK_THERMAL_ADC, TSADC_USER_CON) & TSADC_BUSY);
                uint32_t flags = read(RK_THERMAL_ADC, TSADC_INT_PD);
                RK3568ThermalAdvanced(&eoc, !(flags & TSADC_EOC));
                fresh |= flags & ~pending & TSADC_CHANNEL_PENDING;
                pending = flags;
            }
            lastPoll = RK3568ThermalRead(*this);
            if (!start) {
                changes += lastPoll.first != last.first;
                changes += lastPoll.second != last.second;
            } else if (!cold && lastPoll.first != last.first) {
                clock_interval_to_deadline(THERMAL_SAMPLE_US, kMicrosecondScale, &data1Ready);
            }
            last = lastPoll;
            bool complete = cold || changes >= 2 || fresh == TSADC_CHANNEL_PENDING ||
                status16.completed == 2 || status17.completed == 2 || converter.completed == 2 ||
                eoc.completed == 2;
            if (data1Ready) complete = now >= data1Ready;
            if (complete) {
                if (!start || lastPoll.valid()) return true;
                data1Ready = 0;
                fresh = 0;
                status16.completed = status17.completed = converter.completed = eoc.completed = 0;
            }
            IODelay(10);
        }
        return false;
    }
    bool wait_start(const RK3568ThermalStart &start) {
        timedOut = !wait_scan(&start);
        return !timedOut;
    }
    bool wait_samples(uint32_t *raw) {
        if (!wait_scan(nullptr)) return false;
        raw[0] = lastPoll.first;
        raw[1] = lastPoll.second;
        return true;
    }
    bool wait_idle(void) {
        uint64_t until;
        clock_interval_to_deadline(THERMAL_PROGRESS_MS, kMillisecondScale, &until);
        while (mach_absolute_time() < until) {
            if (!(read(RK_THERMAL_ADC, TSADC_AUTO_CON) & (TSADC_AUTO_EN | TSADC_AUTO_ACTIVITY)) &&
                !(read(RK_THERMAL_ADC, TSADC_USER_CON) & TSADC_MANUAL_ACTIVE)) return true;
            IODelay(10);
        }
        return false;
    }
    bool probe_channel_zero(RK3568ThermalOwnership &owned);
    bool dump(RK3568ThermalStart &setup);
};

bool
RKTSADC::Registers::probe_channel_zero(RK3568ThermalOwnership &owned)
{
    const uint32_t interval = TSADC_SAMPLE_TICKS << 6;
    const uint32_t stopped = TSADC_AUTO_MASK & ~TSADC_AUTO_EN;
    auto adc = [&](uint32_t offset) { return read(RK_THERMAL_ADC, offset); };
    auto idle_controls = [&]() {
        return (adc(TSADC_USER_CON) & ~TSADC_BUSY) == interval && !adc(TSADC_INT_EN) &&
            !adc(TSADC_SHUT0) && !adc(TSADC_SHUT1) && !adc(TSADC_INT_PD);
    };
    if ((adc(TSADC_AUTO_CON) & TSADC_AUTO_CONTROL) != TSADC_AUTO_MASK || !idle_controls()) {
        IOLog("RKTSADC: manual0 skipped controls\n");
        return true;
    }
    if (!owned.set(*this, owned.auto_index, stopped) || !wait_idle()) {
        IOLog("RKTSADC: manual0 skipped busy user 0x%x auto 0x%x\n",
            adc(TSADC_USER_CON), adc(TSADC_AUTO_CON));
    } else if (!idle_controls() || adc(TSADC_DATA0) || adc(TSADC_DATA1)) {
        IOLog("RKTSADC: manual0 skipped change\n");
    } else {
        auto user = [&](uint32_t value) {
            store(RK_THERMAL_ADC, TSADC_USER_CON, 0x7fff, value);
            return (adc(TSADC_USER_CON) & 0x7fff) == value;
        };
        const uint32_t select = interval | TSADC_SOFTWARE;
        const uint32_t power = select | TSADC_POWER;
        const char *result = "setup";
        if (user(select) && user(power)) {
            delay(100);
            store(RK_THERMAL_ADC, TSADC_USER_CON, 0x7fff, power | TSADC_START);
            uint64_t until;
            clock_interval_to_deadline(THERMAL_PROGRESS_MS, kMillisecondScale, &until);
            result = "timeout";
            while (mach_absolute_time() < until) {
                uint32_t state = adc(TSADC_USER_CON);
                if (!(state & (TSADC_BUSY | TSADC_START)) && ((adc(TSADC_INT_PD) & TSADC_EOC) ||
                    adc(TSADC_DATA0))) {
                    result = "done";
                    break;
                }
                delay(10);
            }
        }
        IOLog("RKTSADC: manual0 %s user 0x%x pd 0x%x data 0x%x\n", result,
            adc(TSADC_USER_CON), adc(TSADC_INT_PD), adc(TSADC_DATA0));
        for (unsigned attempt = 0; attempt < 2; ++attempt) {
            uint32_t current = adc(TSADC_USER_CON) & 0x7fff;
            if (current == interval) break;
            if (current != select && current != power && current != (power | TSADC_START))
                return failure.fail("manual-user", current);
            if (user(interval)) break;
        }
        if ((adc(TSADC_USER_CON) & 0x7fff) != interval || !wait_idle())
            return failure.fail("manual-user", adc(TSADC_USER_CON));
        if (adc(TSADC_INT_PD) & TSADC_EOC) store(RK_THERMAL_ADC, TSADC_INT_PD, TSADC_EOC, 0);
    }
    return owned.set(*this, owned.auto_index, TSADC_AUTO_MASK) && configured() && clock_good();
}

bool
RKTSADC::Registers::dump(RK3568ThermalStart &setup)
{
    RK3568ThermalData before = RK3568ThermalRead(*this);
    delay(20000);
    RK3568ThermalData after = RK3568ThermalRead(*this);
    uint32_t clock = read(RK_THERMAL_CRU, RK_THERMAL_CLOCK);
    IOLog("RKTSADC: user 0x%x auto 0x%x int 0x%x pd 0x%x\n", read(RK_THERMAL_ADC, TSADC_USER_CON),
        read(RK_THERMAL_ADC, TSADC_AUTO_CON), read(RK_THERMAL_ADC, TSADC_INT_EN),
        read(RK_THERMAL_ADC, TSADC_INT_PD));
    IOLog("RKTSADC: data 0x%x 0x%x then 0x%x 0x%x\n", before.first, before.second, after.first, after.second);
    IOLog("RKTSADC: clock 0x%x gate26 0x%x gate35 0x%x\n", clock,
        read(RK_THERMAL_CRU, RK_THERMAL_GATE), read(RK_THERMAL_CRU, RK_THERMAL_PARENT_GATE));
    IOLog("RKTSADC: grf 0x%x reset24 0x%x reset29 0x%x\n", read(RK_THERMAL_GRF, GRF_TSADC_CON),
        read(RK_THERMAL_CRU, RK_THERMAL_RESET), read(RK_THERMAL_CRU, RK_THERMAL_PHY_RESET));
    IOLog("RKTSADC: clk51 mux %u tsen_div %u adc_div %u\n",
        (clock >> 4) & 3, clock & 7, (clock >> 8) & 127);
    if (timedOut)
        IOLog("RKTSADC: initial 0x%x 0x%x last poll 0x%x 0x%x\n",
            setup.initial.first, setup.initial.second, lastPoll.first, lastPoll.second);
    bool data = before.first || before.second || after.first || after.second;
    if (!timedOut || !setup.prepared || data) {
        IOLog("RKTSADC: manual0 skipped timeout %u prepared %u data %u\n",
            (unsigned)timedOut, (unsigned)setup.prepared, (unsigned)data);
        return true;
    }
    return configured() && clock_good() && probe_channel_zero(setup.ownership);
}

static bool
shutdownCell(IOService *provider, const char *name, uint32_t *value)
{
    OSObject *property = provider->getProperty(name);
    if (property == nullptr) return true;
    OSData *data = OSDynamicCast(OSData, property);
    if (data == nullptr || data->getLength() != sizeof(*value)) return false;
    *value = OSReadBigInt32(data->getBytesNoCopy(), 0);
    return true;
}

const char *
RKTSADC::Registers::shutdown_pin()
{
    uint32_t handle = 0;
    if (!shutdownCell(provider, "pinctrl-0", &handle) || handle == 0) return "pin";
    IORegistryEntry *group = RKFindPHandle(IORegistryEntry::getRegistryRoot(), handle);
    if (group == nullptr) return "pin";
    OSData *pins = OSDynamicCast(OSData, group->getProperty("rockchip,pins"));
    bool valid = pins != nullptr && pins->getLength() == 16 &&
        OSReadBigInt32(pins->getBytesNoCopy(), 0) == 0 &&
        OSReadBigInt32(pins->getBytesNoCopy(), 4) == 1 &&
        OSReadBigInt32(pins->getBytesNoCopy(), 8) == 2;
    group->release();
    if (!valid) return "pin";

    IOMemoryMap *pmu = RKMapCompatible("rockchip,rk3568-pmugrf");
    if (pmu == nullptr || pmu->getLength() < 4) {
        OSSafeReleaseNULL(pmu);
        return "map";
    }
    const uint32_t mask = 7U << 4;
    uint32_t original = RKRead(pmu, 0) & mask;
    RKApplyPinctrl(provider, nullptr);
    if ((RKRead(pmu, 0) & mask) != (2U << 4)) {
        RKWriteMasked(pmu, 0, mask, original);
        bool restored = (RKRead(pmu, 0) & mask) == original;
        pmu->release();
        return restored ? "pin" : "pin restore";
    }
    pinMap = pmu;
    pinOriginal = original;
    return nullptr;
}

bool
RKTSADC::Registers::finish_pin(bool armed)
{
    if (!pinMap) return true;
    const uint32_t mask = 7U << 4;
    bool restored = true;
    if (armed || (read(RK_THERMAL_ADC, TSADC_INT_EN) & TSADC_TSHUT_GPIO)) {
        RKReserveGPIOLine(0, 1, "tsadc-shutdown");
    } else if (pinOriginal != (2U << 4)) {
        if ((RKRead(pinMap, 0) & mask) == (2U << 4))
            RKWriteMasked(pinMap, 0, mask, pinOriginal);
        restored = (RKRead(pinMap, 0) & mask) == pinOriginal;
    }
    OSSafeReleaseNULL(pinMap);
    return restored;
}

bool
RKTSADC::initialize(IOService *provider, const RK3568ThermalShutdown &shutdown)
{
    Registers io = {this, provider};
    uint32_t current = RKRead(cru, RK_CRU_CLKSEL(51)) & TSADC_CLOCK_MASK;
    bool cpll = current == TSADC_CLOCK_CPLL;
    RK3568ThermalFailure primary, alternate;
    if (!parentClock(cpll ? TSADC_CLOCK_CPLL : TSADC_CLOCK_VALUE, true, primary) &&
        !parentClock(cpll ? TSADC_CLOCK_VALUE : TSADC_CLOCK_CPLL, true, alternate)) {
        IOLog("RKTSADC: measurement failed: %s 0x%x\n", primary.check, primary.value);
        return false;
    }
    bool restored, ownershipLost;
    RK3568ThermalStart setup;
    if (!RK3568ThermalInitialize(io, &restored, &ownershipLost, clockSelection, shutdown, setup)) {
        IOLog("RKTSADC: measurement failed: %s 0x%x%s\n", io.failure.check, io.failure.value,
            restored ? "" : ownershipLost ? " changed" : " retained");
        return false;
    }
    const char *fallback = nullptr;
    const char *failure = RK3568ThermalArm(io, shutdown, &fallback, setup);
    if (!io.finish_pin(failure == nullptr)) failure = "pin restore";
    const char *polarity = shutdown.polarity ? "high" : "low";
    if (failure != nullptr) {
        io.failure = {};
        if (!io.configured() || !io.clock_good()) {
            IOLog("RKTSADC: measurement failed: %s 0x%x\n", io.failure.check, io.failure.value);
            return false;
        }
        IOLog("RKTSADC: shutdown not armed: %s\n", failure);
        if (!io.dump(setup)) {
            restored = setup.prepared && setup.ownership.restore(io);
            IOLog("RKTSADC: measurement failed: %s 0x%x%s\n", io.failure.check, io.failure.value,
                restored ? "" : setup.ownership.lost ? " changed" : " retained");
            return false;
        }
    } else if (fallback != nullptr)
        IOLog("RKTSADC: armed %u mC cru fallback %s: %s\n", shutdown.temperature, polarity, fallback);
    else
        IOLog("RKTSADC: armed %u mC %s %s\n", shutdown.temperature, shutdown.mode ? "gpio" : "cru", polarity);
    return true;
}

IOReturn
RKTSADC::observe(struct PieThermalSnapshot *out)
{
    if (out == NULL || out->version != kPieThermalVersion || out->size != sizeof(*out))
        return kIOReturnBadArgument;
    struct PieThermalSnapshot sample = {};
    sample.version = kPieThermalVersion;
    sample.size = sizeof(sample);
    sample.status = kPieThermalConversionUnavailable;
    IOLockLock(lock);
    sample.observed_begin_ns = thermalNanoseconds();
    IOReturn ret = kIOReturnNotReady;
    Registers io = {this, nullptr};
    if (stopping) {
        sample.status = kPieThermalStopped;
        ret = kIOReturnOffline;
    } else if (!io.configured() || !sourceClock(&sample.sensor_hz, &sample.converter_hz, io.failure)) {
        sample.status = kPieThermalClockUnavailable;
    } else if (io.wait_samples(sample.raw)) {
        for (unsigned i = 0; i < 2; ++i) {
            if (RK3568ThermalConvert(sample.raw[i], &sample.milli_celsius[i]))
                sample.valid_channels |= 1U << i;
        }
        sample.status = kPieThermalCodeUnavailable;
        if (!io.configured() || !sourceClock(&sample.sensor_hz, &sample.converter_hz, io.failure)) {
            sample.valid_channels = 0;
            sample.status = kPieThermalClockUnavailable;
        } else if (sample.valid_channels == 3 && sequence != UINT64_MAX) {
            sample.sequence = ++sequence;
            sample.status = kPieThermalReady;
            ret = kIOReturnSuccess;
        }
    }
    sample.observed_end_ns = thermalNanoseconds();
    bcopy(&sample, out, sizeof(sample));
    IOLockUnlock(lock);
    return ret;
}

bool
RKTSADC::start(IOService *provider)
{
    if (!super::start(provider)) return false;
    lock = IOLockAlloc();
    if (lock == NULL) return false;
    adc = RKMapNode(provider);
    cru = RKMapCompatible("rockchip,rk3568-cru");
    OSData *phandle = OSDynamicCast(OSData, provider->getProperty("rockchip,grf"));
    if (phandle != NULL && phandle->getLength() == 4)
        grf = RKMapPHandle(OSReadBigInt32(phandle->getBytesNoCopy(), 0));
    auto mapped = [](IOMemoryMap *map, uint32_t minimum, const char *name) {
        if (map != nullptr && map->getLength() >= minimum) return true;
        IOLog("RKTSADC: measurement failed: %s 0x%x\n", name,
            map != nullptr ? (uint32_t)map->getLength() : 0U);
        return false;
    };
    if (!mapped(adc, 0x100, "adc-map") || !mapped(cru, 0x478, "cru-map") ||
        !mapped(grf, 0x604, "grf-map")) return false;
    RK3568ThermalShutdown shutdown;
    shutdown.valid = shutdownCell(provider, "rockchip,hw-tshut-temp", &shutdown.temperature) &&
        shutdownCell(provider, "rockchip,hw-tshut-mode", &shutdown.mode) &&
        shutdownCell(provider, "rockchip,hw-tshut-polarity", &shutdown.polarity);
    if (!initialize(provider, shutdown)) return false;
    setProperty("ThermalObservationVersion", kPieThermalVersion, 32);
    registerService();
    return true;
}

IOReturn
RKTSADC::callPlatformFunction(const OSSymbol *name, bool wait,
    void *arg0, void *arg1, void *arg2, void *arg3)
{
    if (name != NULL && name->isEqualTo(kPieThermalRead)) {
        if (arg1 != NULL || arg2 != NULL || arg3 != NULL) return kIOReturnBadArgument;
        return observe(static_cast<struct PieThermalSnapshot *>(arg0));
    }
    return super::callPlatformFunction(name, wait, arg0, arg1, arg2, arg3);
}

void
RKTSADC::stop(IOService *provider)
{
    IOLockLock(lock);
    stopping = true;
    IOLockUnlock(lock);
    super::stop(provider);
}

void
RKTSADC::free(void)
{
    OSSafeReleaseNULL(adc);
    OSSafeReleaseNULL(grf);
    OSSafeReleaseNULL(cru);
    if (lock != NULL) IOLockFree(lock);
    super::free();
}
