/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef PIE_H700_GRAPHICS_POWER_H
#define PIE_H700_GRAPHICS_POWER_H

#include <stdint.h>

namespace h700graphics {
enum Error { Success, BadArgument, Busy, Unsupported, NotReady, Timeout, NoResources };
enum State { Off, On, Unknown };
enum { CCU, PPU };
enum : uint32_t {
    PLL = 0x030, Clock = 0x670, Bus = 0x67c, Domain = 0x004,
    Enable = 1U << 31, LockEnable = 1U << 29, Locked = 1U << 28,
    OutputEnable = 1U << 27, SDM = 1U << 24,
    Factors = 0xff03, Profile = 0x2301,
    PLLFields = Enable | LockEnable | OutputEnable | SDM | Factors,
    ClockGate = 1U << 31, ClockSource = 1U << 24, Divider = 3,
    ClockFields = ClockGate | ClockSource | Divider,
    Reset = 1U << 16, BusGate = 1, DomainOff = 1,
};
static const uint64_t GPUHz = 432000000;

struct IO {
    void *context;
    uint32_t (*read)(void *, unsigned, uint32_t);
    void (*write)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    bool (*poll)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    void (*delay)(void *, uint32_t);
};

class Power {
    IO io;
    uint32_t savedPLL, savedClock, savedDomain, expectedPLL, expectedClock, expectedBus, expectedDomain;
    bool clockOwned, suspendAdmitted, pllEnabled;

    uint32_t read(unsigned unit, uint32_t offset) const { return io.read(io.context, unit, offset); }
    Error failed(Error error) { faulted = true; return error; }

    bool controlsMatch(bool locked) const {
        return (read(CCU, PLL) & ~Locked) == expectedPLL &&
            (!locked || (read(CCU, PLL) & Locked)) &&
            read(CCU, Clock) == expectedClock &&
            (read(CCU, Bus) & (Reset | BusGate)) == expectedBus &&
            (read(PPU, Domain) & DomainOff) == expectedDomain;
    }

    Error put(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value) {
        uint32_t *expected = unit == PPU ? &expectedDomain :
            offset == PLL ? &expectedPLL : offset == Clock ? &expectedClock : &expectedBus;
        *expected = (*expected & ~mask) | (value & mask);
        io.write(io.context, unit, offset, mask, value);
        return io.poll(io.context, unit, offset, mask, value & mask) ? Success : failed(Timeout);
    }

    Error update(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value, bool locked) {
        Error error = put(unit, offset, mask, value);
        if (error != Success) return error;
        return controlsMatch(locked) ? Success : failed(NotReady);
    }

    Error prepare(void) {
        Error error = update(PPU, Domain, DomainOff, 0, false);
        if (error != Success) return error;
        error = pllEnabled ? update(CCU, PLL, PLLFields, OutputEnable | Profile, false) :
            update(CCU, PLL, OutputEnable, OutputEnable, false);
        if (error != Success) return error;
        if (pllEnabled) {
            error = update(CCU, PLL, Enable, Enable, false);
            if (error != Success) return error;
        }
        error = update(CCU, PLL, LockEnable, LockEnable, false);
        if (error != Success) return error;
        if (!io.poll(io.context, CCU, PLL, Locked, Locked)) return failed(Timeout);
        io.delay(io.context, 20);
        if (!controlsMatch(true)) return failed(NotReady);
        return update(CCU, Clock, ClockFields, 0, true);
    }

    Error restore(uint32_t domain) {
        Error error = put(CCU, Clock, ClockSource | Divider, savedClock);
        if (error != Success) return error;
        if (pllEnabled) {
            error = put(CCU, PLL, Enable, 0);
            if (error != Success) return error;
        }
        error = put(CCU, PLL, pllEnabled ? PLLFields & ~Enable : OutputEnable | LockEnable, savedPLL);
        if (error != Success) return error;
        error = put(PPU, Domain, DomainOff, domain);
        if (error != Success) return error;
        return controlsMatch(false) ? Success : failed(NotReady);
    }

public:
    uint32_t references, kernelReferences;
    bool faulted;

    explicit Power(IO operations) : io(operations), savedPLL(0), savedClock(0), savedDomain(0), expectedPLL(0),
        expectedClock(0), expectedBus(0), expectedDomain(0), clockOwned(false),
        suspendAdmitted(false), pllEnabled(false), references(0), kernelReferences(0), faulted(false) {}

    void preserveBootUsers(void) {
        if ((read(CCU, Bus) & Reset) || (read(CCU, Clock) & ClockGate))
            references = kernelReferences = 1;
    }

    State hardwareState(void) const {
        uint32_t clock = read(CCU, Clock), bus = read(CCU, Bus);
        uint32_t pll = read(CCU, PLL), domain = read(PPU, Domain);
        if (clock != read(CCU, Clock) || bus != read(CCU, Bus)) return Unknown;
        if (!(clock & ClockGate) && !(bus & Reset)) return Off;
        if (!(domain & DomainOff) && (bus & (Reset | BusGate)) == (Reset | BusGate) &&
            (clock & ClockFields) == ClockGate &&
            (pll & (PLLFields | Locked)) == (Enable | LockEnable | OutputEnable | Profile | Locked)) return On;
        return Unknown;
    }

    Error validate(void) {
        if (faulted) return NotReady;
        if (clockOwned && !controlsMatch(true)) return failed(NotReady);
        return Success;
    }

    State state(void) {
        if (validate() != Success) return Unknown;
        return hardwareState();
    }

    bool ownsClock(void) const { return clockOwned; }
    bool suspendIsAdmitted(void) const { return suspendAdmitted; }
    bool suspendReady(void) const {
        return !suspendAdmitted && !references && !faulted && !clockOwned && hardwareState() == Off;
    }

    Error suspendBegin(void) {
        if (validate() != Success) return NotReady;
        if (!suspendReady()) return Busy;
        suspendAdmitted = true;
        return Success;
    }

    Error suspendEnd(void) {
        if (!suspendAdmitted) return BadArgument;
        suspendAdmitted = false;
        return Success;
    }

    Error on(void) {
        if (suspendAdmitted) return Busy;
        if (validate() != Success) return NotReady;
        if (references == UINT32_MAX) return NoResources;
        if (kernelReferences) return Busy;
        if (references) {
            references++;
            return Success;
        }
        if (hardwareState() != Off) return Busy;
        savedPLL = read(CCU, PLL) & ~Locked;
        savedClock = read(CCU, Clock);
        pllEnabled = !(savedPLL & Enable);
        if (!pllEnabled && (savedPLL & (Factors | SDM)) != Profile) return Unsupported;
        if ((savedClock & ClockGate) || (read(CCU, Bus) & Reset)) return Busy;
        expectedPLL = savedPLL;
        expectedClock = savedClock;
        expectedBus = read(CCU, Bus) & (Reset | BusGate);
        expectedDomain = savedDomain = read(PPU, Domain) & DomainOff;
        clockOwned = true;
        Error error = prepare();
        if (error != Success) {
            if (restore(savedDomain) == Success) clockOwned = false;
            return error;
        }
        error = update(CCU, Clock, ClockGate, ClockGate, true);
        if (error != Success) return error;
        error = update(CCU, Bus, Reset, Reset, true);
        if (error != Success) return error;
        error = update(CCU, Bus, BusGate, BusGate, true);
        if (error != Success) return error;
        references = 1;
        return Success;
    }

    Error off(bool quiesced) {
        if (!quiesced || references <= kernelReferences) return BadArgument;
        if (references > 1) {
            references--;
            return Success;
        }
        if (validate() != Success) return NotReady;
        Error error = update(CCU, Bus, BusGate, 0, true);
        if (error != Success) return error;
        error = update(CCU, Bus, Reset, 0, true);
        if (error != Success) return error;
        error = update(CCU, Clock, ClockGate, 0, true);
        if (error != Success) return error;
        error = restore(DomainOff);
        if (error != Success) return error;
        clockOwned = false;
        references = 0;
        return Success;
    }

    Error clockGet(uint64_t *hz) {
        *hz = 0;
        if (suspendAdmitted) return Busy;
        if (validate() != Success) return NotReady;
        State current = hardwareState();
        if (current == Off) return Success;
        if (current != On || !clockOwned) return NotReady;
        *hz = GPUHz;
        return Success;
    }

    Error clockSet(uint64_t hz) {
        if (!hz) return BadArgument;
        if (suspendAdmitted) return Busy;
        if (validate() != Success) return NotReady;
        if (hz != GPUHz) return Unsupported;
        return references && !kernelReferences && clockOwned ? Success : NotReady;
    }
};
}
#endif
