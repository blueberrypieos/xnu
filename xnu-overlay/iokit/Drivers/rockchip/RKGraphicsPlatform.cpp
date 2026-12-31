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
#include <pexpert/pexpert.h>
#include "../../pie/display.h"
#include "../../pie/rockchip.h"
#include "../rpi/RPiPlatform.h"
#include "PieRegulator.h"
#include "RKGraphicsPower.h"
#include "RKSoC.h"

static_assert((int)PIE_RK_PD_GPU == (int)rkgraphics::GPU && (int)PIE_RK_PD_VO == (int)rkgraphics::VO &&
    (int)PIE_RK_PD_VPU == (int)rkgraphics::VPU && (int)PIE_RK_PD_RGA == (int)rkgraphics::RGA &&
    (int)PIE_RK_PD_RKVDEC == (int)rkgraphics::RKVDEC && (int)PIE_RK_PD_NPU == (int)rkgraphics::NPU, "domain numbers");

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
    struct Client { IOService *service; uint32_t references[rkgraphics::Domains]; } clients[16];
    bool hookSet, stepActive, stepCaptured;
    IOService *stepClients[16];
    unsigned stepCount;
    uint32_t stepCRU[6], stepPMU[6], logged[13];

    int slot(IOService *client, bool available);
    bool findSupply(void);
    rkgraphics::Error vote(unsigned operation);
    static uint32_t read(void *context, unsigned unit, uint32_t offset);
    static void write(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static bool poll(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static rkgraphics::Error supplyVote(void *context, unsigned operation);
    bool gatesOpen(unsigned reg, uint32_t mask);
    bool displayOff(void);
    static IOReturn suspendMessage(void *target, void *ref, UInt32 message, IOService *provider,
        void *argument, vm_size_t size);
    void snapshot(uint32_t *cru, uint32_t *pmu);
    void logRegisters(const char *what, IOReturn error);
    bool gpuSuspend(void);
    bool gpuResume(void);
    static bool suspendHook(void *arg, bool entering);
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
    IOReturn releaseBoot(unsigned domain);
    bool closeGates(unsigned domain, uint32_t offset, uint32_t mask);
    IOReturn voWake(void);
};

#define super IOService
OSDefineMetaClassAndStructors(RKGraphicsPlatform, IOService);
static RKGraphicsPlatform *graphicsPlatform;

enum {
    VOP_VP_CTRL = 0xc00, VOP_VP_STRIDE = 0x100, VOP_VPS = 3, VOP_STANDBY = 1U << 31,
    VOP_INT_CLR = 0xa4, VOP_INT_RAW = 0xac, VOP_INT_STRIDE = 0x10, VOP_HOLD_VALID = 1U << 6, VOP_HOLD_MS = 100,
    DSI_PWR_UP = 0x04, DSI0_BASE = 0xfe060000, DSI1_BASE = 0xfe070000,
    GATE_VO = 20, GATE_ACLK_VO = 1U << 0, GATE_HCLK_VO = 1U << 1, GATE_PCLK_VO = 1U << 2, GATE_HCLK_VOP = 1U << 9,
    GATE_DCLK_VOP0 = 10, GATE_DSI = 21, GATE_PCLK_DSITX0 = 6,
};

static const uint32_t kStepCRU[6] = {0x40, 0x44, 0x48, 0xc0, 0x118, 0x308};
static const uint32_t kStepPMU[6] = {0x50, 0x60, 0x68, 0x98, 0xa0, 0xa8};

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
    if (!lock || !cru || cru->getLength() < 0x368 || !pmu || pmu->getLength() < 0xac) return false;
    static const struct {
        const char *compatible;
        const rkgraphics::Profile *profile;
    } qualifiedBoards[] = {{"anbernic,rg353v", &rkgraphics::RG353V}, {"miyoo,flip-v2", &rkgraphics::MiyooFlip}};
    const rkgraphics::Profile *profile = NULL;
    for (const auto &board : qualifiedBoards) {
        boards = RPiDTFindCompatible(board.compatible);
        if (!profile && boards && boards->getCount()) profile = board.profile;
        OSSafeReleaseNULL(boards);
    }
    qualified = profile != NULL;
    rkgraphics::IO operations = {this, read, write, poll, supplyVote};
    power = new rkgraphics::Power(operations);
    if (!power) return false;
    if (profile) power->selectProfile(*profile);
    power->preserveBootUsers();
    RKGraphicsPlatform *expected = NULL;
    if (!__atomic_compare_exchange_n(&graphicsPlatform, &expected, this, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) return false;
    retain();
    hookSet = rpi_add_suspend_hook(5, &RKGraphicsPlatform::suspendHook, this);
    registerService();
    return true;
}

void
RKGraphicsPlatform::stop(IOService *provider)
{
    if (hookSet) {
        rpi_remove_suspend_hook(&RKGraphicsPlatform::suspendHook, this);
        hookSet = false;
    }
    if (lock) { IOLockLock(lock); stopping = true; IOLockUnlock(lock); }
    super::stop(provider);
}

void
RKGraphicsPlatform::snapshot(uint32_t *cruValues, uint32_t *pmuValues)
{
    for (unsigned i = 0; i < 6; i++) cruValues[i] = power->readRegister(rkgraphics::CRU, kStepCRU[i]);
    for (unsigned i = 0; i < 6; i++) pmuValues[i] = power->readRegister(rkgraphics::PMU, kStepPMU[i]);
}

void
RKGraphicsPlatform::logRegisters(const char *what, IOReturn error)
{
    uint32_t now[13];
    snapshot(now, now + 6);
    now[12] = (uint32_t)error;
    if (!memcmp(now, logged, sizeof(now))) return;
    memcpy(logged, now, sizeof(now));
    IOLog("RKGraphicsPlatform: GPU %s 0x%x\n", what, error);
    IOLog("RKGraphicsPlatform: CRU 40 %x 44 %x 48 %x c0 %x\n", now[0], now[1], now[2], now[3]);
    IOLog("RKGraphicsPlatform: CRU 118 %x 308 %x\n", now[4], now[5]);
    IOLog("RKGraphicsPlatform: PMU 50 %x 60 %x 68 %x\n", now[6], now[7], now[8]);
    IOLog("RKGraphicsPlatform: PMU 98 %x a0 %x a8 %x\n", now[9], now[10], now[11]);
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
    if (id >= rkgraphics::Domains || !client ||
        (on ? flags != 0 : flags != PIE_RK_POWER_QUIESCED && flags != PIE_RK_POWER_CUT)) return kIOReturnBadArgument;
    IOLockLock(lock);
    int index = slot(client, on);
    IOService *released = NULL;
    IOReturn error = kIOReturnSuccess;
    if (on && (stopping || client->isInactive())) error = kIOReturnNotReady;
    else if (on && id == PIE_RK_PD_GPU && !qualified) error = kIOReturnUnsupported;
    else if (index < 0) error = on ? kIOReturnNoResources : kIOReturnBadArgument;
    else if (!on && !clients[index].references[id]) error = kIOReturnBadArgument;
    else {
        error = powerResult(on ? power->on(id) : flags == PIE_RK_POWER_CUT ? power->cut(id) : power->off(id, true));
        if (on && id == PIE_RK_PD_GPU && !power->suspendIsAdmitted() && !power->gpuIsSuspended() &&
            (error == kIOReturnUnsupported || error == kIOReturnBusy || error == kIOReturnNotReady ||
            error == kIOReturnTimeout)) {
            logRegisters("on", error);
        }
        if (error == kIOReturnSuccess) {
            Client &entry = clients[index];
            if (on) {
                if (!entry.service) { entry.service = client; client->retain(); }
                entry.references[id]++;
            } else {
                entry.references[id]--;
                bool used = false;
                for (uint32_t references : entry.references) used |= references != 0;
                if (!used) {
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
    uint32_t flags = power->faulted[id] ? PIE_RK_POWER_FAULTED : 0U;
    if (id == PIE_RK_PD_GPU && power->gpuIsSuspended()) flags |= PIE_RK_POWER_SUSPENDED;
    if (id == PIE_RK_PD_GPU && current == rkgraphics::Unknown) logRegisters("state", kIOReturnNotReady);
    *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), id, (uint32_t)current,
        power->references[id], power->kernelReferences[id], flags, 0};
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

IOReturn
RKGraphicsPlatform::clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range)
{
    IOLockLock(lock);
    IOReturn error = kIOReturnSuccess;
    if (stopping) error = kIOReturnNotReady;
    else if (power->suspendIsAdmitted() || power->gpuIsSuspended()) error = kIOReturnBusy;
    else if (power->checkOwnedClock() != rkgraphics::Success) error = kIOReturnNotReady;
    else if (!qualified) error = kIOReturnUnsupported;
    else if (!power->parentValid()) error = kIOReturnNotReady;
    else if (client) {
        int index = slot(client, false);
        if (index < 0 || !clients[index].references[PIE_RK_PD_GPU] || client->isInactive()) error = kIOReturnNotPermitted;
        else error = powerResult(power->clockSet(hz));
    } else if (info) {
        uint64_t current = 0;
        rkgraphics::Error result = power->clockGet(&current);
        if (!range && result != rkgraphics::Success) error = powerResult(result);
        else *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), current,
            power->gpuHz(), power->gpuHz(), 0,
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

#if !MT8189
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
#endif

bool
RKGraphicsPlatform::gatesOpen(unsigned reg, uint32_t mask)
{
    return (read(this, rkgraphics::CRU, RK_CRU_GATE(reg)) & mask) == 0;
}

bool
RKGraphicsPlatform::displayOff(void)
{
    PE_Video video = {};
    PE_current_console(&video);
    pie_boot_display_t output = {};
    output.version = PIE_BOOT_DISPLAY_VERSION;
    output.size = sizeof(output);
    if (video.v_baseAddr != 0 || pie_boot_display_get(0, &output) == 0) {
        IOLog("RKGraphicsPlatform: VO stays on for the boot display\n");
        return false;
    }
    OSArray *vops = RPiDTFindCompatible("rockchip,rk3566-vop");
    if (vops == NULL || vops->getCount() == 0) {
        OSSafeReleaseNULL(vops);
        vops = RPiDTFindCompatible("rockchip,rk3568-vop");
    }
    IORegistryEntry *vop = vops != NULL ? OSDynamicCast(IORegistryEntry, vops->getObject(0)) : NULL;
    bool stopped = false;
    if (vop != NULL && gatesOpen(GATE_VO, GATE_ACLK_VO | GATE_HCLK_VO | GATE_HCLK_VOP)) {
        IOMemoryMap *map = RKMapNode(vop);
        if (map != NULL) {
            volatile uint32_t *r = (volatile uint32_t *)map->getVirtualAddress();
            uint32_t active = 0;
            for (unsigned vp = 0; vp < VOP_VPS; vp++) {
                uint32_t ctrl = (VOP_VP_CTRL + vp * VOP_VP_STRIDE) / 4, v = r[ctrl];
                if ((v & VOP_STANDBY) != 0 || !gatesOpen(GATE_VO, 1U << (GATE_DCLK_VOP0 + vp))) continue;
                active |= 1U << vp;
                r[(VOP_INT_CLR + vp * VOP_INT_STRIDE) / 4] = VOP_HOLD_VALID << 16 | VOP_HOLD_VALID;
                r[ctrl] = v | VOP_STANDBY;
            }
            for (unsigned ms = 0; active != 0 && ms < VOP_HOLD_MS; ms++) {
                IOSleep(1);
                for (unsigned vp = 0; vp < VOP_VPS; vp++) {
                    if ((active & (1U << vp)) && (r[(VOP_INT_RAW + vp * VOP_INT_STRIDE) / 4] & VOP_HOLD_VALID)) {
                        active &= ~(1U << vp);
                    }
                }
            }
            stopped = active == 0;
            if (!stopped) IOLog("RKGraphicsPlatform: VOP ports 0x%x did not stop\n", active);
        }
        OSSafeReleaseNULL(map);
    }
    OSSafeReleaseNULL(vops);
    if (!stopped) {
        IOLog("RKGraphicsPlatform: VO stays on: the VOP could not be put in standby\n");
        return false;
    }
    OSArray *dsis = RPiDTFindCompatible("rockchip,rk3568-mipi-dsi");
    for (unsigned i = 0; dsis != NULL && i < dsis->getCount(); i++) {
        IORegistryEntry *dsi = OSDynamicCast(IORegistryEntry, dsis->getObject(i));
        IOMemoryMap *dm = dsi != NULL ? RKMapNode(dsi) : NULL;
        IOPhysicalAddress base = dm != NULL ? dm->getPhysicalAddress() : 0;
        unsigned n = base == DSI0_BASE ? 0 : base == DSI1_BASE ? 1 : 2;
        if (n <= 1 && gatesOpen(GATE_VO, GATE_ACLK_VO | GATE_PCLK_VO) && gatesOpen(GATE_DSI, 1U << (GATE_PCLK_DSITX0 + n))) {
            *(volatile uint32_t *)(dm->getVirtualAddress() + DSI_PWR_UP) = 0;
        }
        OSSafeReleaseNULL(dm);
    }
    OSSafeReleaseNULL(dsis);
    return true;
}

IOReturn
RKGraphicsPlatform::releaseBoot(unsigned id)
{
    if (id >= rkgraphics::Domains) return kIOReturnBadArgument;
    IOLockLock(lock);
    IOReturn error;
    if (stopping) error = kIOReturnNotReady;
    else if (!power->kernelReferences[id]) error = powerResult(power->releaseBoot(id));
    else if (power->suspendIsAdmitted()) error = kIOReturnBusy;
    else if (id > rkgraphics::VO) error = powerResult(power->releaseBoot(id));
    else if (power->references[id] != power->kernelReferences[id]) error = kIOReturnBusy;
    else if (power->faulted[id]) error = kIOReturnNotReady;
    else {
        rkgraphics::State current = power->hardwareState(id);
        if (current == rkgraphics::Unknown) error = kIOReturnNotReady;
        else if (id == rkgraphics::VO && current == rkgraphics::On && !displayOff()) error = kIOReturnBusy;
        else error = powerResult(power->releaseBoot(id));
    }
    IOLockUnlock(lock);
    return error;
}

IOReturn
RKGraphicsReleaseBoot(unsigned domain)
{
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->releaseBoot(domain) : kIOReturnNoDevice;
}

bool
RKGraphicsPlatform::closeGates(unsigned id, uint32_t offset, uint32_t mask)
{
    IOLockLock(lock);
    bool closed = !stopping && power->closeGates(id, offset, mask);
    IOLockUnlock(lock);
    return closed;
}

bool
RKGraphicsCloseGates(unsigned domain, uint32_t offset, uint32_t mask)
{
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform && platform->closeGates(domain, offset, mask);
}

IOReturn
RKGraphicsPlatform::voWake(void)
{
    IOLockLock(lock);
    rkgraphics::State before = power->hardwareState(rkgraphics::VO);
    IOReturn error = stopping ? kIOReturnNotReady : powerResult(power->resume(rkgraphics::VO));
    IOLockUnlock(lock);
    if (before != rkgraphics::On) IOLog("RKGraphicsPlatform: VO was %s after the wake: 0x%x\n",
        before == rkgraphics::Off ? "off" : "unknown", error);
    return error;
}

IOReturn
RKGraphicsVOWake(void)
{
    RKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->voWake() : kIOReturnNoDevice;
}

bool
RKGraphicsPlatform::gpuSuspend(void)
{
    IOService *holders[16];
    unsigned count = 0;
    IOLockLock(lock);
    rkgraphics::Error begin = stopping ? rkgraphics::NotReady : power->gpuSuspendBegin();
    if (begin == rkgraphics::Success) {
        stepActive = true;
        stepCaptured = false;
        stepCount = 0;
        for (unsigned i = 0; i < 16; i++) {
            if (clients[i].service && clients[i].references[PIE_RK_PD_GPU]) {
                holders[count++] = clients[i].service;
                clients[i].service->retain();
            }
        }
    }
    IOLockUnlock(lock);
    if (begin != rkgraphics::Success) {
        IOLog("RKGraphicsPlatform: no suspend: the GPU is %s\n", begin == rkgraphics::Busy ? "held" : "not ready");
        return false;
    }
    bool quiet = true;
    for (unsigned i = 0; i < count; i++) {
        if (!quiet) {
            holders[i]->release();
            continue;
        }
        IOReturn answer = holders[i]->message(PIE_RK_GPU_MESSAGE_SUSPEND, this, NULL);
        stepClients[stepCount++] = holders[i];
        if (answer != kIOReturnSuccess) {
            IOLog("RKGraphicsPlatform: no suspend: %s answers 0x%x\n", holders[i]->getName(), answer);
            quiet = false;
        }
    }
    if (!quiet) return false;
    IOLockLock(lock);
    rkgraphics::Error down = power->gpuPowerDown();
    snapshot(stepCRU, stepPMU);
    stepCaptured = true;
    if (down != rkgraphics::Success) logRegisters("down", powerResult(down));
    IOLockUnlock(lock);
    if (down != rkgraphics::Success) {
        IOLog("RKGraphicsPlatform: no suspend: GPU power-down 0x%x\n", powerResult(down));
        return false;
    }
    return true;
}

bool
RKGraphicsPlatform::gpuResume(void)
{
    IOService *notify[16];
    uint32_t now[12];
    IOLockLock(lock);
    if (!stepActive) {
        IOLockUnlock(lock);
        return true;
    }
    stepActive = false;
    unsigned count = stepCount;
    stepCount = 0;
    memcpy(notify, stepClients, sizeof(notify));
    if (stepCaptured) {
        snapshot(now, now + 6);
        for (unsigned i = 0; i < 12; i++) {
            uint32_t before = i < 6 ? stepCRU[i] : stepPMU[i - 6];
            if (now[i] != before) IOLog("RKGraphicsPlatform: %s %x was %x, now %x\n", i < 6 ? "CRU" : "PMU",
                i < 6 ? kStepCRU[i] : kStepPMU[i - 6], before, now[i]);
        }
        power->settleParent();
        power->restoreVoltageGate(stepPMU[5]);
        power->restoreClockFields(stepCRU[4], stepCRU[5]);
        stepCaptured = false;
    }
    uintptr_t cycled = power->gpuPoweredDown();
    rkgraphics::Error end = power->gpuSuspendEnd();
    rkgraphics::Error vo = power->references[rkgraphics::VO] &&
        power->hardwareState(rkgraphics::VO) == rkgraphics::Off ? power->resume(rkgraphics::VO) : rkgraphics::Success;
    uint32_t restored = 0, lost = 0;
    for (unsigned id = rkgraphics::VPU; id < rkgraphics::Domains; id++) {
        bool on = !power->references[id] || power->hardwareState(id) == rkgraphics::On;
        if (power->restore(id) != rkgraphics::Success) lost |= 1U << id;
        else if (!on) restored |= 1U << id;
    }
    if (end != rkgraphics::Success) logRegisters("restore", powerResult(end));
    IOLockUnlock(lock);
    if (restored || lost) IOLog("RKGraphicsPlatform: domains 0x%x back after the wake, 0x%x not\n", restored, lost);
    if (vo != rkgraphics::Success) IOLog("RKGraphicsPlatform: VO not restored: 0x%x\n", powerResult(vo));
    for (unsigned i = 0; i < count; i++) {
        notify[i]->message(PIE_RK_GPU_MESSAGE_RESUME, this, (void *)cycled);
        notify[i]->release();
    }
    return end == rkgraphics::Success && vo == rkgraphics::Success;
}

bool
RKGraphicsPlatform::suspendHook(void *arg, bool entering)
{
    RKGraphicsPlatform *self = (RKGraphicsPlatform *)arg;
    return entering ? self->gpuSuspend() : self->gpuResume();
}
