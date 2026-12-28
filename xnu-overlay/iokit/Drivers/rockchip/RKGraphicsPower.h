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
enum { GPU, VO, VPU, RGA, RKVDEC, NPU, Domains, CRU = 0, PMU = 1 };
enum { VoteObserve, VoteCreate, VoteRelease };
static const uint64_t GPUHz = 200000000;

struct Profile {
    uint32_t gpllFeedback;
    uint64_t gpuHz;
};
static const Profile RG353V = {0x2064, GPUHz};
static const Profile MiyooFlip = {0x2063, 198000000};

/* power is the bit in PMU 0xa0 and 0x98, idle the bit in PMU 0x50, 0x60 and 0x68. The clock gates must be open while
 * the domain powers up and its bus leaves idle. */
struct DomainBits {
    uint32_t power, idle;
    struct { uint32_t offset, mask; } gates[2];
};
static const DomainBits kDomainBits[Domains] = {
    {1U << 0, 1U << 1, {{0, 0}, {0, 0}}},
    {1U << 7, 1U << 4, {{0x350, 0xfe}, {0, 0}}},
    {1U << 2, 1U << 6, {{0x358, 0x0f}, {0, 0}}},
    {1U << 5, 1U << 5, {{0x35c, 0x0f}, {0x358, 0x3000}}},
    {1U << 4, 1U << 8, {{0x364, 0x0f}, {0, 0}}},
    {1U << 1, 1U << 2, {{0x30c, 0x7d}, {0, 0}}},
};

struct IO {
    void *context;
    uint32_t (*read)(void *, unsigned, uint32_t);
    void (*write)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    bool (*poll)(void *, unsigned, uint32_t, uint32_t, uint32_t);
    Error (*vote)(void *, unsigned);
};

class Power {
    IO io;
    Profile profile;
    uint32_t savedSelect, savedGates, expectedSelect;
    bool clockOwned, suspendAdmitted, gpuSuspended, gpuResume;

    uint32_t read(unsigned unit, uint32_t offset) const { return io.read(io.context, unit, offset); }
    void write(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value) {
        io.write(io.context, unit, offset, mask, value);
    }
    bool poll(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value) {
        return io.poll(io.context, unit, offset, mask, value);
    }
    Error failed(unsigned domain, Error error) { faulted[domain] = true; return error; }

    bool gatesOpen(unsigned domain) const {
        for (const auto &gate : kDomainBits[domain].gates) {
            if (gate.mask && (read(CRU, gate.offset) & gate.mask)) return false;
        }
        return true;
    }

    bool npuParentReady(void) const { return (read(PMU, 0xa8) & 2) && (read(CRU, 0x44) & 0x400); }

    Error powerUp(unsigned domain) {
        uint32_t bit = kDomainBits[domain].power, idle = kDomainBits[domain].idle;
        write(PMU, 0xa0, bit, 0);
        if (!poll(PMU, 0x98, bit, 0)) return failed(domain, Timeout);
        if (!gatesOpen(domain)) return failed(domain, NotReady);
        write(PMU, 0x50, idle, 0);
        if (!poll(PMU, 0x60, idle, 0) || !poll(PMU, 0x68, idle, 0)) return failed(domain, Timeout);
        if (hardwareState(domain) != On || (domain == GPU && !clockValid())) return failed(domain, NotReady);
        return Success;
    }

    Error powerDown(unsigned domain) {
        uint32_t bit = kDomainBits[domain].power, idle = kDomainBits[domain].idle;
        write(PMU, 0x50, idle, idle);
        if (!poll(PMU, 0x60, idle, idle) || !poll(PMU, 0x68, idle, idle)) return failed(domain, Timeout);
        write(PMU, 0xa0, bit, bit);
        if (!poll(PMU, 0x98, bit, bit)) return failed(domain, Timeout);
        if (hardwareState(domain) != Off) return failed(domain, NotReady);
        return Success;
    }

    bool restoreClock(void) {
        if (!parentValid() || read(CRU, 0x118) != expectedSelect) return false;
        write(CRU, 0x308, 9, savedGates);
        write(CRU, 0x118, 0xcf, savedSelect);
        return read(CRU, 0x118) == savedSelect && (read(CRU, 0x308) & 9) == (savedGates & 9) &&
            parentValid() && hardwareState(GPU) == Off;
    }

    bool selectClock(void) {
        expectedSelect = (savedSelect & ~0xcfU) | 0x45;
        clockOwned = true;
        write(CRU, 0x118, 0xcf, 0x45);
        return read(CRU, 0x118) == expectedSelect && parentValid();
    }

public:
    uint32_t references[Domains], kernelReferences[Domains];
    bool faulted[Domains];

    explicit Power(IO operations) : io(operations), profile(RG353V), savedSelect(0), savedGates(0),
        expectedSelect(0), clockOwned(false), suspendAdmitted(false), gpuSuspended(false), gpuResume(false),
        references{}, kernelReferences{}, faulted{} {}

    State hardwareState(unsigned domain) const {
        uint32_t bit = kDomainBits[domain].power, idle = kDomainBits[domain].idle;
        uint32_t first = read(PMU, 0xa0) & bit, status = read(PMU, 0x98) & bit;
        uint32_t request = read(PMU, 0x50) & idle;
        uint32_t ack = read(PMU, 0x60) & idle, bus = read(PMU, 0x68) & idle;
        uint32_t last = read(PMU, 0xa0) & bit;
        if (!first && !last && !status && !request && !ack && !bus) return On;
        if (first && last && status && ack && bus) return Off;
        return Unknown;
    }

    void preserveBootUsers(void) {
        for (unsigned domain = 0; domain < NPU; domain++) {
            if (hardwareState(domain) != Off) references[domain] = kernelReferences[domain] = 1;
        }
    }

    State state(unsigned domain) {
        if (domain == GPU && gpuResume) return faulted[GPU] ? Unknown : On;
        State current = hardwareState(domain);
        if (domain == GPU && clockOwned && current != On) failed(GPU, NotReady);
        return faulted[domain] ? Unknown : current;
    }

    void selectProfile(const Profile &board) { profile = board; }

    bool parentValid(void) const {
        return ((read(CRU, 0xc0) >> 6) & 3) == 1 && read(CRU, 0x40) == profile.gpllFeedback &&
            read(CRU, 0x44) == 0x1441 && read(CRU, 0x48) == 0;
    }

    uint64_t gpuHz(void) const { return profile.gpuHz; }
    uint32_t readRegister(unsigned unit, uint32_t offset) const { return read(unit, offset); }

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
        return !suspendAdmitted && !gpuSuspended && !references[GPU] && !references[VO] &&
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

    bool gpuIsSuspended(void) const { return gpuSuspended; }
    bool gpuPoweredDown(void) const { return gpuResume; }

    Error gpuSuspendBegin(void) {
        if (gpuSuspended || kernelReferences[GPU]) return Busy;
        if (faulted[GPU]) return NotReady;
        gpuSuspended = true;
        gpuResume = false;
        return Success;
    }

    Error gpuPowerDown(void) {
        if (!gpuSuspended || gpuResume) return BadArgument;
        if (!references[GPU]) return Success;
        if (faulted[GPU]) return NotReady;
        if (hardwareState(GPU) != On || !clockValid()) return failed(GPU, NotReady);
        Error down = powerDown(GPU);
        if (down != Success) return down;
        if (!restoreClock()) return failed(GPU, NotReady);
        clockOwned = false;
        gpuResume = true;
        return Success;
    }

    void settleParent(void) {
        if (!parentValid() && !(read(CRU, 0x44) & 0x400)) poll(CRU, 0x44, 0x400, 0x400);
    }

    void restoreClockFields(uint32_t select, uint32_t gates) {
        if (clockOwned || hardwareState(GPU) != Off) return;
        if ((read(CRU, 0x118) & 0xffff) != (select & 0xffff)) write(CRU, 0x118, 0xffff, select);
        if ((read(CRU, 0x308) & 0x83d) != (gates & 0x83d)) write(CRU, 0x308, 0x83d, gates);
    }

    void restoreVoltageGate(uint32_t gate) {
        if (clockOwned || hardwareState(GPU) != Off) return;
        if ((read(PMU, 0xa8) & 3) != (gate & 3)) write(PMU, 0xa8, 3, gate);
    }

    Error gpuSuspendEnd(void) {
        if (!gpuSuspended) return BadArgument;
        Error result = gpuResume ? gpuPowerUp() : Success;
        gpuSuspended = gpuResume = false;
        return result;
    }

    Error gpuPowerUp(void) {
        if (faulted[GPU]) return NotReady;
        if (hardwareState(GPU) != Off || !parentValid() || read(CRU, 0x118) != savedSelect ||
            (read(CRU, 0x308) & 9) != (savedGates & 9) || (read(CRU, 0x308) & 0x834)) return failed(GPU, NotReady);
        Error supply = io.vote(io.context, VoteObserve);
        if (supply != Success && supply != Busy) return failed(GPU, supply);
        if (!selectClock()) return failed(GPU, NotReady);
        write(CRU, 0x308, 9, 0);
        return powerUp(GPU);
    }

    Error resume(unsigned domain) {
        if (faulted[domain]) return NotReady;
        State current = hardwareState(domain);
        if (current == On) return Success;
        if (current != Off || !references[domain] || !gatesOpen(domain) ||
            (domain == NPU && !npuParentReady())) return NotReady;
        return powerUp(domain);
    }

    bool closeGates(unsigned domain, uint32_t offset, uint32_t mask) {
        if (domain >= Domains || references[domain] || hardwareState(domain) != Off) return false;
        write(CRU, offset, mask, mask);
        return true;
    }

    Error on(unsigned domain) {
        if (domain >= Domains) return BadArgument;
        if (suspendAdmitted || (domain == GPU && gpuSuspended)) return Busy;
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
        if (!gatesOpen(domain) || (domain == NPU && !npuParentReady())) return NotReady;
        if (domain == GPU) {
            if (!parentValid()) return NotReady;
            uint32_t select = read(CRU, 0x118), gates = read(CRU, 0x308);
            if ((select != 0x4191 && select != 0x4155) || (gates & 0x834)) return NotReady;
            Error supply = io.vote(io.context, VoteCreate);
            if (supply != Success) return supply;
            savedSelect = select;
            savedGates = gates;
            if (!selectClock()) {
                write(CRU, 0x118, 0xcf, savedSelect);
                if (read(CRU, 0x118) == savedSelect && io.vote(io.context, VoteRelease) == Success) clockOwned = false;
                return failed(domain, NotReady);
            }
            write(CRU, 0x308, 9, 0);
        }
        Error up = powerUp(domain);
        if (up != Success) return up;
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
        if (domain == GPU && gpuResume) {
            if (faulted[GPU]) return NotReady;
            Error supply = io.vote(io.context, VoteRelease);
            if (supply != Success) return failed(domain, supply);
            gpuResume = false;
            references[domain] = 0;
            return Success;
        }
        if (faulted[domain] || hardwareState(domain) != On) return failed(domain, NotReady);
        if (domain == GPU && !clockValid()) return failed(domain, NotReady);
        Error down = powerDown(domain);
        if (down != Success) return down;
        if (domain == GPU) {
            if (!restoreClock()) return failed(domain, NotReady);
            Error supply = io.vote(io.context, VoteRelease);
            if (supply != Success) return failed(domain, supply);
            clockOwned = false;
        }
        references[domain] = 0;
        return Success;
    }

    /* For a block that may still use its bus. Only the last reference may do this, and a boot reference goes with it.
     * Success means that the bus was idle and the power is off. */
    Error cut(unsigned domain) {
        if (domain >= Domains || domain <= VO) return BadArgument;
        if (references[domain] <= kernelReferences[domain]) return BadArgument;
        if (references[domain] > kernelReferences[domain] + 1) return Busy;
        if (hardwareState(domain) != Off) {
            if (faulted[domain] || hardwareState(domain) != On) return failed(domain, NotReady);
            Error down = powerDown(domain);
            if (down != Success) return down;
        }
        references[domain] = kernelReferences[domain] = 0;
        return Success;
    }

    /* After a wake. A held domain that does not come back is faulted. */
    Error restore(unsigned domain) {
        if (domain >= Domains) return BadArgument;
        if (!references[domain]) return Success;
        Error result = resume(domain);
        return result == Success ? Success : failed(domain, result);
    }

    Error releaseBoot(unsigned domain) {
        if (domain >= Domains) return BadArgument;
        if (!kernelReferences[domain]) {
            if (references[domain]) return Busy;
            return !faulted[domain] && hardwareState(domain) == Off ? Success : NotReady;
        }
        if (domain > VO && references[domain] > kernelReferences[domain]) {
            references[domain] -= kernelReferences[domain];
            kernelReferences[domain] = 0;
            return Busy;
        }
        if (suspendAdmitted || (domain == GPU && gpuSuspended) || references[domain] != kernelReferences[domain]) return Busy;
        if (faulted[domain]) return NotReady;
        State current = hardwareState(domain);
        if (current == Unknown) return NotReady;
        uint32_t bit = kDomainBits[domain].power, idle = kDomainBits[domain].idle;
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
        *hz = gpuHz();
        return Success;
    }

    Error clockSet(uint64_t hz) {
        if (!hz) return BadArgument;
        if (hz != gpuHz()) return Unsupported;
        if (suspendAdmitted || gpuSuspended) return Busy;
        if (checkOwnedClock() != Success) return NotReady;
        if (!references[GPU] || kernelReferences[GPU] || faulted[GPU]) return NotReady;
        if (state(GPU) != On || !clockValid()) return failed(GPU, NotReady);
        return io.vote(io.context, VoteObserve);
    }
};
}
#endif
