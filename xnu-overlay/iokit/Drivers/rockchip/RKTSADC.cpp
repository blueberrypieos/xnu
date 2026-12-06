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
    uint32_t clockWords[5];

    bool sourceClock(uint32_t *sensor, uint32_t *converter, bool capture);
    bool configured(void);
    bool initialize(void);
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
RKTSADC::sourceClock(uint32_t *sensor, uint32_t *converter, bool capture)
{
    uint32_t words[5] = {
        RKRead(cru, RK_CRU_GPLL_CON0), RKRead(cru, RK_CRU_GPLL_CON0 + 4),
        RKRead(cru, RK_CRU_GPLL_CON0 + 8), RKRead(cru, RK_CRU_MODE_CON),
        RKRead(cru, RK_CRU_CLKSEL(77)),
    };
    if (((words[3] >> RK_CRU_GPLL_MODE_SHIFT) & 3) != 1 ||
        (words[1] & (1U << 10)) == 0 ||
        (RKRead(cru, RK_CRU_GATE(35)) & (1U << 4)) != 0 ||
        (RKRead(cru, RK_CRU_GATE(26)) & BUS_GATE_MASK) != 0)
        return false;
    uint64_t parent = RKPLLRate(cru, RK_CRU_GPLL_CON0, RK_CRU_MODE_CON,
        RK_CRU_GPLL_MODE_SHIFT);
    uint32_t divider = (words[4] & 31) + 1;
    if (parent == 0 || parent % divider != 0 || parent / divider != 100000000)
        return false;
    for (unsigned i = 0; i < 5; ++i) {
        uint32_t off = i < 3 ? RK_CRU_GPLL_CON0 + 4 * i :
            i == 3 ? RK_CRU_MODE_CON : RK_CRU_CLKSEL(77);
        if (RKRead(cru, off) != words[i]) return false;
        if (!capture && clockWords[i] != words[i]) return false;
    }
    uint32_t value = RKRead(cru, RK_CRU_CLKSEL(51));
    if ((value & TSADC_CLOCK_MASK) != TSADC_CLOCK_VALUE) return false;
    if (capture) bcopy(words, clockWords, sizeof(words));
    *sensor = 100000000U / 6U;
    *converter = 100000000U / (6U * 24U);
    return true;
}

bool
RKTSADC::configured(void)
{
    return (RKRead(cru, RK_CRU_GATE(26)) & TSADC_GATE_MASK) == 0 &&
        (RKRead(cru, RK_CRU_SOFTRST(24)) & TSADC_RESET_MASK) == 0 &&
        (RKRead(cru, RK_CRU_SOFTRST(29)) & TSADCPHY_RESET) == 0 &&
        (RKRead(grf, GRF_TSADC_CON) & (GRF_TSADC_EN | GRF_TSADC_ANALOG_MASK)) ==
            (GRF_TSADC_EN | GRF_TSADC_ANALOG) &&
        (RKRead(adc, TSADC_AUTO_CON) & TSADC_AUTO_MASK) == TSADC_AUTO_MASK &&
        (RKRead(adc, TSADC_USER_CON) & (0x1ffU << 6)) == (63U << 6) &&
        RKRead(adc, TSADC_AUTO_PERIOD) == 1622 &&
        RKRead(adc, TSADC_AUTO_PERIOD_HT) == 1622;
}

struct RKTSADC::Registers {
    RKTSADC *owner;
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
    bool configured(void) { return owner->configured(); }
    bool clock_good(void) {
        uint32_t sensor, converter;
        return owner->sourceClock(&sensor, &converter, true);
    }
    bool wait_idle(void) {
        uint64_t until;
        clock_interval_to_deadline(THERMAL_PROGRESS_MS, kMillisecondScale, &until);
        while (mach_absolute_time() < until) {
            if ((read(RK_THERMAL_ADC, TSADC_USER_CON) & TSADC_MANUAL_ACTIVE) == 0) return true;
            IODelay(10);
        }
        return false;
    }
};

bool
RKTSADC::initialize(void)
{
    Registers io = {this};
    bool restored = false, ownershipLost = false;
    bool accepted = RK3568ThermalInitialize(io, &restored, &ownershipLost);
    if (!accepted && !restored)
        IOLog("RKTSADC: local controls were retained after %s\n",
            ownershipLost ? "an ownership change" : "incomplete restoration");
    return accepted;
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
    if (stopping) {
        sample.status = kPieThermalStopped;
        ret = kIOReturnOffline;
    } else if (!configured() || !sourceClock(&sample.sensor_hz, &sample.converter_hz, false)) {
        sample.status = kPieThermalClockUnavailable;
    } else {
        uint64_t until;
        clock_interval_to_deadline(THERMAL_PROGRESS_MS, kMillisecondScale, &until);
        struct RK3568ThermalProgress progress = {};
        while (mach_absolute_time() < until && progress.completed < 2) {
            bool now = (RKRead(adc, TSADC_USER_CON) & TSADC_BUSY) != 0;
            RK3568ThermalAdvanced(&progress, now);
            IODelay(10);
        }
        if (progress.completed == 2) {
            sample.raw[0] = RKRead(adc, TSADC_DATA0);
            sample.raw[1] = RKRead(adc, TSADC_DATA1);
            for (unsigned i = 0; i < 2; ++i) {
                if (RK3568ThermalConvert(sample.raw[i], &sample.milli_celsius[i]))
                    sample.valid_channels |= 1U << i;
            }
            sample.status = kPieThermalCodeUnavailable;
            if (!configured() || !sourceClock(&sample.sensor_hz, &sample.converter_hz, false)) {
                sample.valid_channels = 0;
                sample.status = kPieThermalClockUnavailable;
            } else if (sample.valid_channels == 3 && sequence != UINT64_MAX) {
                sample.sequence = ++sequence;
                sample.status = kPieThermalReady;
                ret = kIOReturnSuccess;
            }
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
    if (adc == NULL || adc->getLength() < 0x100 || cru == NULL || cru->getLength() < 0x478 ||
        grf == NULL || grf->getLength() < 0x604 || !initialize()) {
        IOLog("RKTSADC: temperature observation is unavailable\n");
        return false;
    }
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
