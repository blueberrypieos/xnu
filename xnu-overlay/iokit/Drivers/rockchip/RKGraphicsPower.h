/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef PIE_RK_GRAPHICS_POWER_H
#define PIE_RK_GRAPHICS_POWER_H

#include <stdint.h>

namespace rkgraphics {
enum Error { Success, BadArgument, Busy, Unsupported, NotReady, Timeout, NoResources };
enum State { Off, On, Unknown };
enum { GPU, VO, Domains, CRU = 0, PMU = 1 };
enum { VoteObserve, VoteCreate, VoteRelease };
static const uint64_t GPUHz = 200000000;

struct IO {
    void *context;
    uint32_t (*read)(void *, unsigned, uint32_t);
    void (*write)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    bool (*poll)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    Error (*vote)(void *, unsigned);
};

class Power {
    IO io;
    uint32_t savedSelect, savedGates, expectedSelect;
    bool clockOwned, suspendAdmitted;

    uint32_t read(unsigned unit, uint32_t offset) const { return io.read(io.context, unit, offset); }
    void write(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value) {
        io.write(io.context, unit, offset, mask, value);
    }
    bool poll(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value) {
        return io.poll(io.context, unit, offset, mask, value);
    }
    Error failed(unsigned domain, Error error) { faulted[domain] = true; return error; }

public:
    uint32_t references[Domains], kernelReferences[Domains];
    bool faulted[Domains];

    explicit Power(IO operations) : io(operations), savedSelect(0), savedGates(0),
        expectedSelect(0), clockOwned(false), suspendAdmitted(false), references{}, kernelReferences{}, faulted{} {}

    State hardwareState(unsigned domain) const {
        uint32_t bit = domain == GPU ? 1U : 1U << 7;
        uint32_t idle = domain == GPU ? 1U << 1 : 1U << 4;
        uint32_t first = read(PMU, 0xa0) & bit, status = read(PMU, 0x98) & bit;
        uint32_t request = read(PMU, 0x50) & idle;
        uint32_t ack = read(PMU, 0x60) & idle, bus = read(PMU, 0x68) & idle;
        uint32_t last = read(PMU, 0xa0) & bit;
        if (!first && !last && !status && !request && !ack && !bus) return On;
        if (first && last && status && ack && bus) return Off;
        return Unknown;
    }

    void preserveBootUsers(void) {
        for (unsigned domain = 0; domain < Domains; domain++) {
            if (hardwareState(domain) != Off) references[domain] = kernelReferences[domain] = 1;
        }
    }

    State state(unsigned domain) {
        State current = hardwareState(domain);
        if (domain == GPU && clockOwned && current != On) failed(GPU, NotReady);
        return faulted[domain] ? Unknown : current;
    }

    bool parentValid(void) const {
        return ((read(CRU, 0xc0) >> 6) & 3) == 1 &&
            read(CRU, 0x40) == 0x2064 && read(CRU, 0x44) == 0x1441 && read(CRU, 0x48) == 0;
    }

    bool clockValid(void) const {
        return clockOwned && parentValid() && read(CRU, 0x118) == expectedSelect &&
            !(read(CRU, 0x308) & 0x83d);
    }

    Error checkOwnedClock(void) {
        if (faulted[GPU]) return NotReady;
        if (clockOwned && (!clockValid() || state(GPU) != On)) return failed(GPU, NotReady);
        return Success;
    }

    bool ownsClock(void) const { return clockOwned; }
    bool suspendIsAdmitted(void) const { return suspendAdmitted; }
    bool suspendReady(void) const {
        return !suspendAdmitted && !references[GPU] && !references[VO] &&
            !faulted[GPU] && !faulted[VO] && !clockOwned;
    }

    Error suspendBegin(void) {
        if (faulted[GPU] || faulted[VO]) return NotReady;
        if (!suspendReady()) return Busy;
        suspendAdmitted = true;
        return Success;
    }

    Error suspendEnd(void) {
        if (!suspendAdmitted) return BadArgument;
        suspendAdmitted = false;
        return Success;
    }

    Error on(unsigned domain) {
        if (domain >= Domains) return BadArgument;
        if (suspendAdmitted) return Busy;
        if (faulted[domain]) return NotReady;
        if (references[domain] == UINT32_MAX) return NoResources;
        if (domain == GPU && kernelReferences[GPU]) return Busy;
        if (references[domain]) {
            if (hardwareState(domain) != On) return failed(domain, NotReady);
            if (domain == GPU) {
                if (!clockValid()) return failed(domain, NotReady);
                Error supply = io.vote(io.context, VoteObserve);
                if (supply != Success) return supply;
            }
            references[domain]++;
            return Success;
        }
        if (hardwareState(domain) != Off) return Busy;
        if (domain == VO && (read(CRU, 0x350) & 0xfe)) return NotReady;
        if (domain == GPU) {
            if (!parentValid()) return Unsupported;
            savedSelect = read(CRU, 0x118);
            savedGates = read(CRU, 0x308);
            if ((savedSelect != 0x4191 && savedSelect != 0x4155) || (savedGates & 0x834)) return Unsupported;
            Error supply = io.vote(io.context, VoteCreate);
            if (supply != Success) return supply;
            expectedSelect = (savedSelect & ~0xcfU) | 0x45;
            clockOwned = true;
            write(CRU, 0x118, 0xcf, 0x45);
            if (read(CRU, 0x118) != expectedSelect || !parentValid()) return failed(domain, NotReady);
            write(CRU, 0x308, 9, 0);
        }
        uint32_t bit = domain == GPU ? 1U : 1U << 7;
        uint32_t idle = domain == GPU ? 1U << 1 : 1U << 4;
        write(PMU, 0xa0, bit, 0);
        if (!poll(PMU, 0x98, bit, 0)) return failed(domain, Timeout);
        if (domain == VO && (read(CRU, 0x350) & 0xfe)) return failed(domain, NotReady);
        write(PMU, 0x50, idle, 0);
        if (!poll(PMU, 0x60, idle, 0) || !poll(PMU, 0x68, idle, 0)) return failed(domain, Timeout);
        if (hardwareState(domain) != On || (domain == GPU && !clockValid())) return failed(domain, NotReady);
        references[domain] = 1;
        return Success;
    }

    Error off(unsigned domain, bool quiesced) {
        if (domain >= Domains || !quiesced) return BadArgument;
        if (references[domain] <= kernelReferences[domain]) return BadArgument;
        if (references[domain] > kernelReferences[domain] + 1 || kernelReferences[domain]) {
            references[domain]--;
            return Success;
        }
        if (faulted[domain] || hardwareState(domain) != On) return failed(domain, NotReady);
        if (domain == GPU && !clockValid()) return failed(domain, NotReady);
        uint32_t bit = domain == GPU ? 1U : 1U << 7;
        uint32_t idle = domain == GPU ? 1U << 1 : 1U << 4;
        write(PMU, 0x50, idle, idle);
        if (!poll(PMU, 0x60, idle, idle) || !poll(PMU, 0x68, idle, idle)) return failed(domain, Timeout);
        write(PMU, 0xa0, bit, bit);
        if (!poll(PMU, 0x98, bit, bit)) return failed(domain, Timeout);
        if (hardwareState(domain) != Off) return failed(domain, NotReady);
        if (domain == GPU) {
            if (!parentValid() || read(CRU, 0x118) != expectedSelect) return failed(domain, NotReady);
            write(CRU, 0x308, 9, savedGates);
            write(CRU, 0x118, 0xcf, savedSelect);
            if (read(CRU, 0x118) != savedSelect || (read(CRU, 0x308) & 9) != (savedGates & 9) ||
                !parentValid() || hardwareState(GPU) != Off) return failed(domain, NotReady);
            Error supply = io.vote(io.context, VoteRelease);
            if (supply != Success) return failed(domain, supply);
            clockOwned = false;
        }
        references[domain] = 0;
        return Success;
    }

    Error releaseBoot(unsigned domain) {
        if (domain >= Domains) return BadArgument;
        if (!kernelReferences[domain]) {
            if (references[domain]) return Busy;
            return !faulted[domain] && hardwareState(domain) == Off ? Success : NotReady;
        }
        if (suspendAdmitted || references[domain] != kernelReferences[domain]) return Busy;
        if (faulted[domain]) return NotReady;
        State current = hardwareState(domain);
        if (current == Unknown) return NotReady;
        uint32_t bit = domain == GPU ? 1U : 1U << 7;
        uint32_t idle = domain == GPU ? 1U << 1 : 1U << 4;
        if (current == On) {
            write(PMU, 0x50, idle, idle);
            if (!poll(PMU, 0x60, idle, idle) || !poll(PMU, 0x68, idle, idle)) {
                write(PMU, 0x50, idle, 0);
                if (!poll(PMU, 0x60, idle, 0) || !poll(PMU, 0x68, idle, 0) ||
                    hardwareState(domain) != On) return failed(domain, Timeout);
                return Timeout;
            }
            write(PMU, 0xa0, bit, bit);
            if (!poll(PMU, 0x98, bit, bit)) {
                write(PMU, 0xa0, bit, 0);
                if (!poll(PMU, 0x98, bit, 0)) return failed(domain, Timeout);
                write(PMU, 0x50, idle, 0);
                if (!poll(PMU, 0x60, idle, 0) || !poll(PMU, 0x68, idle, 0) ||
                    hardwareState(domain) != On) return failed(domain, Timeout);
                return Timeout;
            }
            if (hardwareState(domain) != Off) return failed(domain, NotReady);
        }
        references[domain] = kernelReferences[domain] = 0;
        return Success;
    }

    Error clockGet(uint64_t *hz) {
        *hz = 0;
        if (checkOwnedClock() != Success) return NotReady;
        State current = state(GPU);
        if (current == Off) return Success;
        if (current != On || !clockValid()) return clockOwned ? failed(GPU, NotReady) : NotReady;
        *hz = GPUHz;
        return Success;
    }

    Error clockSet(uint64_t hz) {
        if (!hz) return BadArgument;
        if (hz != GPUHz) return Unsupported;
        if (suspendAdmitted) return Busy;
        if (checkOwnedClock() != Success) return NotReady;
        if (!references[GPU] || kernelReferences[GPU] || faulted[GPU]) return NotReady;
        if (state(GPU) != On || !clockValid()) return failed(GPU, NotReady);
        return io.vote(io.context, VoteObserve);
    }
};
}
#endif
