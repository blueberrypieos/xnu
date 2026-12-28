/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IONotifier.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <machine/machine_routines.h>
#include "../../pie/rockchip.h"
#include "H700GraphicsPower.h"
#include "H700SoC.h"

static IOReturn
powerResult(h700graphics::Error error)
{
    const IOReturn results[] = {kIOReturnSuccess, kIOReturnBadArgument, kIOReturnBusy,
        kIOReturnUnsupported, kIOReturnNotReady, kIOReturnTimeout, kIOReturnNoResources};
    return results[error];
}

static bool
compatible(IORegistryEntry *node, const char *name)
{
    OSObject *property = node ? node->copyProperty("compatible") : NULL;
    OSData *data = OSDynamicCast(OSData, property);
    OSString *string = OSDynamicCast(OSString, property);
    const char *bytes = data ? (const char *)data->getBytesNoCopy() : string ? string->getCStringNoCopy() : NULL;
    size_t length = data ? data->getLength() : string ? string->getLength() + 1 : 0;
    bool found = false;
    for (size_t offset = 0; bytes && offset < length;) {
        size_t size = strnlen(bytes + offset, length - offset);
        if (size == length - offset) break;
        if (size == strlen(name) && !memcmp(bytes + offset, name, size)) { found = true; break; }
        offset += size + 1;
    }
    OSSafeReleaseNULL(property);
    return found;
}

static IOMemoryMap *
mapCompatible(const char *name, IOPhysicalAddress address, IOPhysicalLength length)
{
    IORegistryIterator *iterator = IORegistryIterator::iterateOver(IORegistryEntry::getRegistryRoot(),
        gIODTPlane, kIORegistryIterateRecursively);
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    IOMemoryMap *map = NULL;
    for (unsigned pass = 0; iterator && pass < 50; pass++) {
        if (pass && mach_absolute_time() >= deadline) break;
        iterator->reset();
        IORegistryEntry *found = NULL;
        bool duplicate = false, valid = true;
        for (IORegistryEntry *node; (node = iterator->getNextObject()) != NULL;) {
            if (!iterator->isValid()) { valid = false; break; }
            if (!compatible(node, name)) continue;
            if (found) { duplicate = true; break; }
            found = node;
            found->retain();
        }
        if (valid && found && !duplicate) map = H700MapNode(found);
        OSSafeReleaseNULL(found);
        if (map || duplicate) break;
        if (mach_absolute_time() >= deadline) break;
        IOSleep(2);
    }
    OSSafeReleaseNULL(iterator);
    if (map && (map->getPhysicalAddress() != address || map->getLength() < length)) OSSafeReleaseNULL(map);
    return map;
}

class H700GraphicsPlatform : public IOService
{
    OSDeclareDefaultStructors(H700GraphicsPlatform);
    IOMemoryMap *ccu, *ppu;
    IOLock *lock;
    h700graphics::Power *power;
    bool stopping, qualified;
    IOService *suspendClient;
    IONotifier *suspendInterest;
    bool suspendTerminating;
    struct Client { IOService *service; uint32_t references; } clients[16];

    int slot(IOService *client, bool available);
    static uint32_t read(void *context, unsigned unit, uint32_t offset);
    static void write(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static bool poll(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);
    static void delay(void *context, uint32_t microseconds);
    static IOReturn suspendMessage(void *target, void *, UInt32 message, IOService *provider, void *, vm_size_t);
public:
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free(void) APPLE_KEXT_OVERRIDE;
    IOReturn domain(unsigned id, IOService *client, bool on, uint32_t flags);
    IOReturn state(pie_rk_power_domain_info_t *info);
    IOReturn clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range);
    IOReturn suspendQuery(pie_rk_graphics_suspend_info_t *info);
    IOReturn suspendBegin(IOService *client);
    IOReturn suspendEnd(IOService *client);
};

#define super IOService
OSDefineMetaClassAndStructors(H700GraphicsPlatform, IOService);
static H700GraphicsPlatform *graphicsPlatform;

uint32_t
H700GraphicsPlatform::read(void *context, unsigned unit, uint32_t offset)
{
    H700GraphicsPlatform *self = (H700GraphicsPlatform *)context;
    IOMemoryMap *map = unit == h700graphics::CCU ? self->ccu : self->ppu;
    OSSynchronizeIO();
    uint32_t value = *(volatile uint32_t *)(map->getVirtualAddress() + offset);
    OSSynchronizeIO();
    return value;
}

void
H700GraphicsPlatform::write(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value)
{
    H700GraphicsPlatform *self = (H700GraphicsPlatform *)context;
    IOMemoryMap *map = unit == h700graphics::CCU ? self->ccu : self->ppu;
    volatile uint32_t *reg = (volatile uint32_t *)(map->getVirtualAddress() + offset);
    *reg = (*reg & ~mask) | (value & mask);
    OSSynchronizeIO();
}

bool
H700GraphicsPlatform::poll(void *context, unsigned unit, uint32_t offset, uint32_t mask, uint32_t value)
{
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    for (;;) {
        if ((read(context, unit, offset) & mask) == value) return true;
        if (mach_absolute_time() >= deadline) return false;
        IOSleep(1);
    }
}

void
H700GraphicsPlatform::delay(void *, uint32_t microseconds)
{
    IODelay(microseconds);
}

bool
H700GraphicsPlatform::start(IOService *provider)
{
    if (!super::start(provider)) return false;
    lock = IOLockAlloc();
    ccu = mapCompatible("allwinner,sun50i-h616-ccu", 0x03001000, 0x680);
    ppu = mapCompatible("allwinner,sun50i-h616-prcm-ppu", 0x07010250, 0x10);
    if (!lock || !ccu || !ppu) return false;
    IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
    qualified = compatible(root, "anbernic,rg40xx-h");
    OSSafeReleaseNULL(root);
    h700graphics::IO operations = {this, read, write, poll, delay};
    power = new h700graphics::Power(operations);
    if (!power) return false;
    power->preserveBootUsers();
    H700GraphicsPlatform *expected = NULL;
    if (!__atomic_compare_exchange_n(&graphicsPlatform, &expected, this, false,
        __ATOMIC_RELEASE, __ATOMIC_RELAXED)) return false;
    retain();
    registerService();
    return true;
}

void
H700GraphicsPlatform::stop(IOService *provider)
{
    if (lock) { IOLockLock(lock); stopping = true; IOLockUnlock(lock); }
    super::stop(provider);
}

void
H700GraphicsPlatform::free(void)
{
    delete power;
    OSSafeReleaseNULL(ccu);
    OSSafeReleaseNULL(ppu);
    if (lock) IOLockFree(lock);
    super::free();
}

int
H700GraphicsPlatform::slot(IOService *client, bool available)
{
    int empty = -1;
    for (unsigned i = 0; i < 16; i++) {
        if (clients[i].service == client) return (int)i;
        if (!clients[i].service && empty < 0) empty = (int)i;
    }
    return available ? empty : -1;
}

IOReturn
H700GraphicsPlatform::domain(unsigned id, IOService *client, bool on, uint32_t flags)
{
    if (id > PIE_RK_PD_NPU || !client || (on ? flags != 0 : flags != PIE_RK_POWER_QUIESCED)) return kIOReturnBadArgument;
    if (id != PIE_RK_PD_GPU) return kIOReturnNoDevice;
    IOLockLock(lock);
    int index = slot(client, on);
    IOService *released = NULL;
    IOReturn error;
    if (on && (stopping || client->isInactive())) error = kIOReturnNotReady;
    else if (on && !qualified) error = kIOReturnUnsupported;
    else if (index < 0) error = on ? kIOReturnNoResources : kIOReturnBadArgument;
    else if (!on && !clients[index].references) error = kIOReturnBadArgument;
    else {
        error = powerResult(on ? power->on() : power->off(true));
        if (error == kIOReturnSuccess) {
            Client &entry = clients[index];
            if (on) {
                if (!entry.service) { entry.service = client; client->retain(); }
                entry.references++;
            } else if (!--entry.references) {
                released = entry.service;
                entry.service = NULL;
            }
        }
    }
    IOLockUnlock(lock);
    OSSafeReleaseNULL(released);
    return error;
}

IOReturn
H700GraphicsPlatform::state(pie_rk_power_domain_info_t *info)
{
    IOLockLock(lock);
    h700graphics::State current = power->state();
    *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), PIE_RK_PD_GPU, (uint32_t)current,
        power->references, power->kernelReferences, power->faulted ? (uint32_t)PIE_RK_POWER_FAULTED : 0U, 0};
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

IOReturn
H700GraphicsPlatform::clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range)
{
    IOLockLock(lock);
    IOReturn error = kIOReturnSuccess;
    if (stopping) error = kIOReturnNotReady;
    else if (power->suspendIsAdmitted()) error = kIOReturnBusy;
    else if (power->validate() != h700graphics::Success) error = kIOReturnNotReady;
    else if (!qualified) error = kIOReturnUnsupported;
    else if (client) {
        int index = slot(client, false);
        if (index < 0 || !clients[index].references || client->isInactive()) error = kIOReturnNotPermitted;
        else error = powerResult(power->clockSet(hz));
    } else {
        uint64_t current = 0;
        h700graphics::Error result = power->clockGet(&current);
        if (result != h700graphics::Success && (!range || power->faulted)) error = powerResult(result);
        else *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), current,
            h700graphics::GPUHz, h700graphics::GPUHz, 0,
            result == h700graphics::Success ? (uint32_t)PIE_RK_CLOCK_CURRENT_KNOWN : 0U, 0};
    }
    IOLockUnlock(lock);
    return error;
}

IOReturn
H700GraphicsPlatform::suspendQuery(pie_rk_graphics_suspend_info_t *info)
{
    IOLockLock(lock);
    power->validate();
    uint32_t flags = 0;
    if (power->suspendReady() && !stopping) flags |= PIE_RK_SUSPEND_READY;
    if (power->suspendIsAdmitted()) flags |= PIE_RK_SUSPEND_ADMITTED;
    if (power->faulted) flags |= PIE_RK_SUSPEND_GPU_FAULTED;
    if (power->ownsClock()) flags |= PIE_RK_SUSPEND_CLOCK_OWNED;
    if (stopping) flags |= PIE_RK_SUSPEND_STOPPING;
    if (suspendTerminating) flags |= PIE_RK_SUSPEND_TERMINATING;
    *info = {PIE_RK_GRAPHICS_VERSION, sizeof(*info), power->references, 0, power->kernelReferences, 0, flags, 0};
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

IOReturn
H700GraphicsPlatform::suspendBegin(IOService *client)
{
    client->retain();
    IONotifier *notification = client->registerInterest(gIOGeneralInterest, suspendMessage, this, NULL);
    if (!notification) {
        IOReturn error = client->isInactive() ? kIOReturnNotReady : kIOReturnNoResources;
        client->release();
        return error;
    }
    IOLockLock(lock);
    IOReturn error = stopping || client->isInactive() ? kIOReturnNotReady : powerResult(power->suspendBegin());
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
H700GraphicsPlatform::suspendMessage(void *target, void *, UInt32 message, IOService *provider, void *, vm_size_t)
{
    if (message != kIOMessageServiceIsTerminated) return kIOReturnSuccess;
    H700GraphicsPlatform *self = (H700GraphicsPlatform *)target;
    IOLockLock(self->lock);
    if (self->suspendClient == provider) self->suspendTerminating = true;
    IOLockUnlock(self->lock);
    return kIOReturnSuccess;
}

IOReturn
H700GraphicsPlatform::suspendEnd(IOService *client)
{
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

static bool
threadContext(void)
{
    return !ml_at_interrupt_context() && ml_get_interrupts_enabled();
}

IOReturn pie_rk_power_domain_on(unsigned domain, IOService *client)
{
    if (!client || domain > PIE_RK_PD_NPU) return kIOReturnBadArgument;
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->domain(domain, client, true, 0) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_off(unsigned domain, IOService *client, uint32_t flags)
{
    if (!client || domain > PIE_RK_PD_NPU || flags != PIE_RK_POWER_QUIESCED) return kIOReturnBadArgument;
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->domain(domain, client, false, flags) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_state(unsigned domain, pie_rk_power_domain_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info) ||
        domain > PIE_RK_PD_NPU) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform && domain == PIE_RK_PD_GPU ? platform->state(info) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(NULL, 0, info, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz)
{
    if (!client || !hz) return kIOReturnBadArgument;
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(client, hz, NULL, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->clock(NULL, 0, info, true) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info)
{
    if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendQuery(info) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_begin(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendBegin(client) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_end(IOService *client)
{
    if (!client) return kIOReturnBadArgument;
    if (!threadContext()) return kIOReturnNotPermitted;
    H700GraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
    return platform ? platform->suspendEnd(client) : kIOReturnNoDevice;
}
