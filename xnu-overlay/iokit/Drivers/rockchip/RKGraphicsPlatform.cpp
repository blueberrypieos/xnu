/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IONotifier.h>
#include <libkern/OSByteOrder.h>
#include <kern/clock.h>
#include "../../pie/rockchip.h"
#include "../rpi/RPiPlatform.h"
#include "PieRegulator.h"
#include "RKGraphicsPower.h"
#include "RKSoC.h"

static IOReturn
powerResult(rkgraphics::Error error)
{
    const IOReturn results[] = {kIOReturnSuccess, kIOReturnBadArgument, kIOReturnBusy,
        kIOReturnUnsupported, kIOReturnNotReady, kIOReturnTimeout, kIOReturnNoResources};
    return results[error];
}

class RKGraphicsPlatform : public IOService
{
    OSDeclareDefaultStructors(RKGraphicsPlatform);
    IOMemoryMap *cru, *pmu;
    IOLock *lock;
    rkgraphics::Power *power;
    RKRegulators *regulator;
    IORegistryEntry *supply;
    uint64_t voteToken, voteGeneration;
    uint32_t voltage;
    bool stopping, qualified;
    IOService *suspendClient;
    IONotifier *suspendInterest;
    bool suspendTerminating;
    struct Client { IOService *service; uint32_t references[2]; } clients[16];

    int slot(IOService *client, bool available);
    bool findSupply(void);
    rkgraphics::Error vote(unsigned operation);
    static uint32_t read(void *context, unsigned unit, uint32_t offset);
    static void write(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static bool poll(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static rkgraphics::Error supplyVote(void *context, unsigned operation);
    static IOReturn suspendMessage(void *target, void *ref, UInt32 message, IOService *provider,
        void *argument, vm_size_t size);
public:
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;
    IOReturn domain(unsigned domain, IOService *client, bool on, uint32_t flags);
    IOReturn state(unsigned domain, pie_rk_power_domain_info_t *info);
    IOReturn clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range);
    IOReturn suspendQuery(pie_rk_graphics_suspend_info_t *info);
    IOReturn suspendBegin(IOService *client);
    IOReturn suspendEnd(IOService *client);
};

#define super IOService
OSDefineMetaClassAndStructors(RKGraphicsPlatform, IOService);
static RKGraphicsPlatform *graphicsPlatform;

uint32_t
RKGraphicsPlatform::read(void *context, unsigned unit, uint32_t offset)
{
    RKGraphicsPlatform *self = (RKGraphicsPlatform *)context;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t value = RKRead(unit == rkgraphics::CRU ? self->cru : self->pmu, offset);
    __asm__ volatile("dsb sy" ::: "memory");
    return value;
}

void
RKGraphicsPlatform::write(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value)
{
    RKGraphicsPlatform *self = (RKGraphicsPlatform *)context;
    RKWriteMasked(unit == rkgraphics::CRU ? self->cru : self->pmu, offset, mask, value);
    __asm__ volatile("dsb sy" ::: "memory");
}

bool
RKGraphicsPlatform::poll(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value)
{
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    for (;;) {
        if ((read(context, unit, offset) & mask) == value) return true;
        if (mach_absolute_time() >= deadline) return false;
        IOSleep(1);
    }
}

rkgraphics::Error
RKGraphicsPlatform::supplyVote(void *context, unsigned operation)
{
    return ((RKGraphicsPlatform *)context)->vote(operation);
}

bool
RKGraphicsPlatform::findSupply(void)
{
    if (supply && regulator) return true;
    OSArray *nodes = RPiDTFindCompatible("rockchip,rk3568-mali");
    IORegistryEntry *gpu = nodes && nodes->getCount() == 1 ?
        OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
    OSData *data = gpu ? OSDynamicCast(OSData, gpu->getProperty("mali-supply")) : NULL;
    IORegistryEntry *entry = data && data->getLength() == 4 ?
        RKFindPHandle(IORegistryEntry::getRegistryRoot(), OSReadBigInt32(data->getBytesNoCopy(), 0)) : NULL;
    RKRegulators *found = entry && !strcmp(entry->getName(gIODTPlane), "DCDC_REG2") ? RKFindRegulators(entry, 0) : NULL;
    if (found) {
        supply = entry;
        regulator = found;
    } else {
        OSSafeReleaseNULL(entry);
    }
    OSSafeReleaseNULL(nodes);
    return found != NULL;
}

rkgraphics::Error
RKGraphicsPlatform::vote(unsigned operation)
{
    if (!findSupply()) return rkgraphics::NotReady;
    bool release = operation == rkgraphics::VoteRelease;
    uint32_t op = release ? kPieRegulatorVoteRelease :
        operation == rkgraphics::VoteCreate && !voteToken ? kPieRegulatorVoteCreate : kPieRegulatorVoteObserve;
    if (op != kPieRegulatorVoteCreate && !voteToken) return rkgraphics::NotReady;
    PieRegulatorVoteRequest request = {kPieRegulatorVoteVersion, sizeof(request), op,
        release ? (uint32_t)kPieRegulatorVoteQuiesced : 0U,
        op == kPieRegulatorVoteCreate ? 825000U : 0U,
        op == kPieRegulatorVoteCreate ? 1350000U : 0U,
        voteToken, voteGeneration, {0, 0}};
    PieRegulatorVoteResult result = {};
    IOReturn error = regulator->callPlatformFunction(kPieRegulatorVote, false, supply, &request, this, &result);
    if (error != kIOReturnSuccess) return error == kIOReturnBusy ? rkgraphics::Busy : rkgraphics::NotReady;
    if (result.version != kPieRegulatorVoteVersion || result.size != sizeof(result)) return rkgraphics::NotReady;
    if (release) {
        voteToken = voteGeneration = 0;
        voltage = 0;
        return rkgraphics::Success;
    }
    if (result.token) { voteToken = result.token; voteGeneration = result.generation; }
    if (!voteToken || !voteGeneration || (result.flags & (kPieRegulatorVoteOrphaned | kPieRegulatorVoteFaulted)) ||
        !(result.flags & kPieRegulatorVoteReadback) || result.current_microvolt < 825000 ||
        result.current_microvolt > 1350000 || (voltage && voltage != result.current_microvolt)) return rkgraphics::NotReady;
    voltage = result.current_microvolt;
    return rkgraphics::Success;
}

bool
RKGraphicsPlatform::start(IOService *provider)
{
    if (!super::start(provider)) return false;
    OSArray *boards = RPiDTFindCompatible("rockchip,rk3566");
    bool supported = boards && boards->getCount();
    OSSafeReleaseNULL(boards);
    if (!supported) return false;
    lock = IOLockAlloc();
    cru = RKMapCompatible("rockchip,rk3568-cru");
    pmu = RKMapNode(provider);
    if (!lock || !cru || cru->getLength() < 0x354 || !pmu || pmu->getLength() < 0xa4) return false;
    boards = RPiDTFindCompatible("anbernic,rg353v");
    qualified = boards && boards->getCount();
    OSSafeReleaseNULL(boards);
    rkgraphics::IO operations = {this, read, write, poll, supplyVote};
    power = new rkgraphics::Power(operations);
    if (!power) return false;
    power->preserveBootUsers();
    RKGraphicsPlatform *expected = NULL;
    if (!__atomic_compare_exchange_n(&graphicsPlatform, &expected, this, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) return false;
    retain();
    registerService();
    return true;
}

void
RKGraphicsPlatform::stop(IOService *provider)
{
    if (lock) { IOLockLock(lock); stopping = true; IOLockUnlock(lock); }
    super::stop(provider);
}

void
RKGraphicsPlatform::free(void)
{
    delete power;
    OSSafeReleaseNULL(regulator);
    OSSafeReleaseNULL(supply);
    OSSafeReleaseNULL(cru);
    OSSafeReleaseNULL(pmu);
    if (lock) IOLockFree(lock);
    super::free();
}

int
RKGraphicsPlatform::slot(IOService *client, bool available)
{
    int empty = -1;
    for (unsigned i = 0; i < 16; i++) {
        if (clients[i].service == client) return (int)i;
        if (!clients[i].service && empty < 0) empty = (int)i;
    }
    return available ? empty : -1;
}

IOReturn
RKGraphicsPlatform::domain(unsigned id, IOService *client, bool on, uint32_t flags)
{
    if (id >= rkgraphics::Domains || !client || (on ? flags != 0 : flags != PIE_RK_POWER_QUIESCED)) return kIOReturnBadArgument;
    IOLockLock(lock);
    int index = slot(client, on);
    IOService *released = NULL;
    IOReturn error = kIOReturnSuccess;
    if (on && (stopping || client->isInactive())) error = kIOReturnNotReady;
    else if (on && id == PIE_RK_PD_GPU && !qualified) error = kIOReturnUnsupported;
    else if (index < 0) error = on ? kIOReturnNoResources : kIOReturnBadArgument;
    else if (!on && !clients[index].references[id]) error = kIOReturnBadArgument;
    else {
        error = powerResult(on ? power->on(id) : power->off(id, true));
        if (error == kIOReturnSuccess) {
            Client &entry = clients[index];
            if (on) {
                if (!entry.service) { entry.service = client; client->retain(); }
                entry.references[id]++;
            } else {
                entry.references[id]--;
                if (!entry.references[0] && !entry.references[1]) {
                    released = entry.service;
                    entry.service = NULL;
                }
            }
        }
    }
    IOLockUnlock(lock);
    OSSafeReleaseNULL(released);
    return error;
}

IOReturn
RKGraphicsPlatform::state(unsigned id, pie_rk_power_domain_info_t *info)
{
    if (id >= rkgraphics::Domains || !info) return kIOReturnBadArgument;
    IOLockLock(lock);
    rkgraphics::State current = power->state(id);
    *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), id, (uint32_t)current,
        power->references[id], power->kernelReferences[id], power->faulted[id] ? PIE_RK_POWER_FAULTED : 0U, 0};
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

IOReturn
RKGraphicsPlatform::clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range)
{
    IOLockLock(lock);
    IOReturn error = kIOReturnSuccess;
    if (stopping) error = kIOReturnNotReady;
    else if (power->suspendIsAdmitted()) error = kIOReturnBusy;
    else if (power->checkOwnedClock() != rkgraphics::Success) error = kIOReturnNotReady;
    else if (!qualified || !power->parentValid()) error = kIOReturnUnsupported;
    else if (client) {
        int index = slot(client, false);
        if (index < 0 || !clients[index].references[PIE_RK_PD_GPU] || client->isInactive()) error = kIOReturnNotPermitted;
        else error = powerResult(power->clockSet(hz));
    } else if (info) {
        uint64_t current = 0;
        rkgraphics::Error result = power->clockGet(&current);
        if (!range && result != rkgraphics::Success) error = powerResult(result);
        else *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), current,
            rkgraphics::GPUHz, rkgraphics::GPUHz, 0,
            result == rkgraphics::Success ? PIE_RK_CLOCK_CURRENT_KNOWN : 0U, 0};
    } else error = kIOReturnBadArgument;
    IOLockUnlock(lock);
    return error;
}

IOReturn
RKGraphicsPlatform::suspendQuery(pie_rk_graphics_suspend_info_t *info)
{
    if (!info) return kIOReturnBadArgument;
    IOLockLock(lock);
    uint32_t flags = 0;
    if (power->suspendReady() && !voteToken && !stopping) flags |= PIE_RK_SUSPEND_READY;
    if (power->suspendIsAdmitted()) flags |= PIE_RK_SUSPEND_ADMITTED;
    if (power->faulted[rkgraphics::GPU]) flags |= PIE_RK_SUSPEND_GPU_FAULTED;
    if (power->faulted[rkgraphics::VO]) flags |= PIE_RK_SUSPEND_VO_FAULTED;
    if (voteToken) flags |= PIE_RK_SUSPEND_VOTE_HELD;
    if (power->ownsClock()) flags |= PIE_RK_SUSPEND_CLOCK_OWNED;
    if (stopping) flags |= PIE_RK_SUSPEND_STOPPING;
    if (suspendTerminating) flags |= PIE_RK_SUSPEND_TERMINATING;
    *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), power->references[rkgraphics::GPU],
        power->references[rkgraphics::VO], power->kernelReferences[rkgraphics::GPU],
        power->kernelReferences[rkgraphics::VO], flags, 0};
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

IOReturn
RKGraphicsPlatform::suspendBegin(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    client->retain();
    IONotifier *notification = client->registerInterest(gIOGeneralInterest, suspendMessage, this, NULL);
    if (!notification) {
        IOReturn error = client->isInactive() ? kIOReturnNotReady : kIOReturnNoResources;
        client->release();
        return error;
    }
    IOLockLock(lock);
    IOReturn error;
    if (stopping || client->isInactive() || power->faulted[rkgraphics::GPU] ||
        power->faulted[rkgraphics::VO]) error = kIOReturnNotReady;
    else if (voteToken) error = kIOReturnBusy;
    else error = powerResult(power->suspendBegin());
    if (error == kIOReturnSuccess) {
        suspendClient = client;
        suspendInterest = notification;
        suspendTerminating = false;
    }
    IOLockUnlock(lock);
    if (error != kIOReturnSuccess) {
        notification->remove();
        client->release();
    }
    return error;
}

IOReturn
RKGraphicsPlatform::suspendMessage(void *target, void *, UInt32 message, IOService *provider,
    void *, vm_size_t)
{
    if (message != kIOMessageServiceIsTerminated) return kIOReturnSuccess;
    RKGraphicsPlatform *self = (RKGraphicsPlatform *)target;
    IOLockLock(self->lock);
    if (self->suspendClient == provider) self->suspendTerminating = true;
    IOLockUnlock(self->lock);
    return kIOReturnSuccess;
}

IOReturn
RKGraphicsPlatform::suspendEnd(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    IOLockLock(lock);
    IOService *released = NULL;
    IONotifier *notification = NULL;
    IOReturn error = kIOReturnNotPermitted;
    if (suspendClient == client) {
        error = powerResult(power->suspendEnd());
        if (error == kIOReturnSuccess) {
            released = suspendClient;
            notification = suspendInterest;
            suspendClient = NULL;
            suspendInterest = NULL;
            suspendTerminating = false;
        }
    }
    IOLockUnlock(lock);
    if (notification) notification->remove();
    OSSafeReleaseNULL(released);
    return error;
}

IOReturn pie_rk_power_domain_on(unsigned domain, IOService *client)
{
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->domain(domain, client, true, 0) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_off(unsigned domain, IOService *client, uint32_t flags)
{
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->domain(domain, client, false, flags) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_state(unsigned domain, pie_rk_power_domain_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->state(domain, info) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(NULL, 0, info, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz)
{
    if (!client || !hz) return kIOReturnBadArgument;
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(client, hz, NULL, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(NULL, 0, info, true) : kIOReturnNoDevice;
}

IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendQuery(info) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_begin(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendBegin(client) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_end(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendEnd(client) : kIOReturnNoDevice;
}
