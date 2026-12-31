/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IONotifier.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>

#include "../../pie/rockchip.h"
#include "MTKGraphicsPower.h"

static const IOPhysicalAddress kBases[mtkgraphics::Blocks] = {
	0x1C001000, 0x10000000, 0x10001000, 0x10270000, 0x1000C000, 0x13FBF000, 0x11F10000, 0x1CC04000,
};

struct MTKGraphicsRegs {
	IOMemoryMap *maps[mtkgraphics::Blocks] = {};

	uint32_t read(mtkgraphics::Block block, uint32_t offset);
	void write(mtkgraphics::Block block, uint32_t offset, uint32_t value);
	void delay(uint32_t us) { IODelay(us); }
	void sleep(uint32_t ms) { IOSleep(ms); }
	bool before(uint64_t when) { return mach_absolute_time() < when; }
	uint64_t deadline(uint32_t ms)
	{
		uint64_t when;
		clock_interval_to_deadline(ms, kMillisecondScale, &when);
		return when;
	}
};

uint32_t
MTKGraphicsRegs::read(mtkgraphics::Block block, uint32_t offset)
{
	uint32_t value = *(volatile uint32_t *)(maps[block]->getVirtualAddress() + offset);
	OSSynchronizeIO();
	return value;
}

void
MTKGraphicsRegs::write(mtkgraphics::Block block, uint32_t offset, uint32_t value)
{
	OSSynchronizeIO();
	*(volatile uint32_t *)(maps[block]->getVirtualAddress() + offset) = value;
	OSSynchronizeIO();
}

class MTKGraphicsPlatform : public IOService
{
	OSDeclareDefaultStructors(MTKGraphicsPlatform);

	MTKGraphicsRegs regs;
	mtkgraphics::Power<MTKGraphicsRegs> *power = nullptr;
	IOLock *lock = nullptr;
	thread_call_t timer = nullptr;
	bool stopping = false;
	IOService *suspendClient = nullptr;
	IONotifier *suspendInterest = nullptr;
	bool suspendTerminating = false;
	struct Client {
		IOService *service;
		uint32_t references;
	} clients[16] = {};

	void unlock();
	void schedule();
	static void poll(thread_call_param_t, thread_call_param_t);
	IOReturn adjust(bool request);
	Client *slot(IOService *client, bool available);
	static IOReturn suspendMessage(void *, void *, UInt32, IOService *, void *, vm_size_t);

public:
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	void free() override;
	IOReturn domain(unsigned id, IOService *client, bool on);
	IOReturn state(pie_rk_power_domain_info_t *info);
	IOReturn clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range);
	IOReturn suspendQuery(pie_rk_graphics_suspend_info_t *info);
	IOReturn suspendBegin(IOService *client);
	IOReturn suspendEnd(IOService *client);
};

OSDefineMetaClassAndStructors(MTKGraphicsPlatform, IOService);
static MTKGraphicsPlatform *graphicsPlatform;

static IOReturn
powerResult(mtkgraphics::Error error)
{
	static const IOReturn results[] = { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnBusy,
		kIOReturnUnsupported, kIOReturnNotReady, kIOReturnTimeout, kIOReturnNoResources };
	return results[error];
}

bool
MTKGraphicsPlatform::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	lock = IOLockAlloc();
	timer = thread_call_allocate_with_options(poll, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
	if (!lock || !timer) {
		IOLog("MTKGraphics: no lock or timer\n");
		return false;
	}
	for (unsigned i = 0; i < mtkgraphics::Blocks; i++) {
		if (i == mtkgraphics::Gate) {
			regs.maps[i] = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
		} else {
			IODeviceMemory *mem = IODeviceMemory::withRange(kBases[i], 0x1000);
			regs.maps[i] = mem ? mem->map(kIOMapInhibitCache) : nullptr;
			OSSafeReleaseNULL(mem);
		}
		IOMemoryMap *map = regs.maps[i];
		if (!map || map->getPhysicalAddress() != kBases[i] || map->getLength() < 0x1000) {
			IOLog("MTKGraphics: cannot map block %u\n", i);
			return false;
		}
	}
	power = new mtkgraphics::Power<MTKGraphicsRegs>(regs);
	if (!power) {
		IOLog("MTKGraphics: no memory\n");
		return false;
	}
	MTKGraphicsPlatform *expected = nullptr;
	if (!__atomic_compare_exchange_n(&graphicsPlatform, &expected, this, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
		return false;
	}
	retain();
	registerService();
	return true;
}

void
MTKGraphicsPlatform::stop(IOService *provider)
{
	__atomic_store_n(&stopping, true, __ATOMIC_RELEASE);
	IOService::stop(provider);
}

void
MTKGraphicsPlatform::free()
{
	delete power;
	if (timer) {
		thread_call_free(timer);
	}
	for (IOMemoryMap *&map : regs.maps) {
		OSSafeReleaseNULL(map);
	}
	if (lock) {
		IOLockFree(lock);
	}
	IOService::free();
}

void
MTKGraphicsPlatform::unlock()
{
	if (power->problem) {
		IOLog("MTKGraphics: %s%s\n", power->problem, power->faulted ? ", GPU unknown" : "");
		power->problem = nullptr;
		if (!power->owned() && power->monitoring()) {
			schedule();
		}
	}
	if (!power->monitoring()) {
		thread_call_cancel(timer);
	}
	IOLockUnlock(lock);
}

void
MTKGraphicsPlatform::schedule()
{
	thread_call_enter_delayed(timer, regs.deadline(250));
}

IOReturn
MTKGraphicsPlatform::adjust(bool request)
{
	if (!power->canAdjust()) {
		return kIOReturnNotReady;
	}
	return powerResult(power->adjust(MTKThermalGPU(), MTKThermalHottest(), MTKThermalRestAt(), request));
}

void
MTKGraphicsPlatform::poll(thread_call_param_t arg, thread_call_param_t)
{
	MTKGraphicsPlatform *self = (MTKGraphicsPlatform *)arg;
	IOLockLock(self->lock);
	if (self->power->monitoring()) {
		self->adjust(false);
		if (self->power->monitoring()) {
			self->schedule();
		}
	}
	self->unlock();
}

MTKGraphicsPlatform::Client *
MTKGraphicsPlatform::slot(IOService *client, bool available)
{
	Client *empty = nullptr;
	for (Client &entry : clients) {
		if (entry.service == client) {
			return &entry;
		}
		if (!entry.service && !empty) {
			empty = &entry;
		}
	}
	return available ? empty : nullptr;
}

IOReturn
MTKGraphicsPlatform::domain(unsigned id, IOService *client, bool on)
{
	if (id != PIE_RK_PD_GPU) {
		return kIOReturnNoDevice;
	}
	IOLockLock(lock);
	Client *entry = slot(client, on);
	IOService *released = nullptr;
	IOReturn error;
	if (on && (__atomic_load_n(&stopping, __ATOMIC_ACQUIRE) || client->isInactive())) {
		error = kIOReturnNotReady;
	} else if (!entry) {
		error = on ? kIOReturnNoResources : kIOReturnBadArgument;
	} else {
		error = powerResult(on ? power->on() : power->off());
		if (error == kIOReturnSuccess) {
			if (on) {
				if (!entry->service) {
					entry->service = client;
					client->retain();
				}
				entry->references++;
				if (power->references == 1) {
					schedule();
				}
			} else if (!--entry->references) {
				released = entry->service;
				entry->service = nullptr;
			}
		}
	}
	unlock();
	OSSafeReleaseNULL(released);
	return error;
}

IOReturn
MTKGraphicsPlatform::state(pie_rk_power_domain_info_t *info)
{
	IOLockLock(lock);
	mtkgraphics::State current = power->state();
	*info = { PIE_RK_GRAPHICS_VERSION, sizeof(*info), PIE_RK_PD_GPU, (uint32_t)current,
		power->references, power->kernelReferences, power->faulted ? (uint32_t)PIE_RK_POWER_FAULTED : 0U, 0 };
	unlock();
	return kIOReturnSuccess;
}

IOReturn
MTKGraphicsPlatform::clock(IOService *client, uint64_t hz, pie_rk_gpu_clock_info_t *info, bool range)
{
	IOLockLock(lock);
	IOReturn error;
	if (__atomic_load_n(&stopping, __ATOMIC_ACQUIRE)) {
		error = kIOReturnNotReady;
	} else if (power->suspended) {
		error = kIOReturnBusy;
	} else if (power->faulted) {
		error = kIOReturnNotReady;
	} else if (client) {
		if (!slot(client, false) || client->isInactive()) {
			error = kIOReturnNotPermitted;
		} else if (hz != power->highestHz()) {
			error = kIOReturnUnsupported;
		} else {
			error = adjust(true);
		}
	} else {
		uint64_t current = 0;
		error = powerResult(power->clockGet(current));
		if (error == kIOReturnSuccess) {
			*info = { PIE_RK_GRAPHICS_VERSION, sizeof(*info), range ? 0 : current,
				power->highestHz(), power->highestHz(), 0, range ? 0U : (uint32_t)PIE_RK_CLOCK_CURRENT_KNOWN, 0 };
		}
	}
	unlock();
	return error;
}

IOReturn
MTKGraphicsPlatform::suspendQuery(pie_rk_graphics_suspend_info_t *info)
{
	IOLockLock(lock);
	uint32_t flags = 0;
	bool stopped = __atomic_load_n(&stopping, __ATOMIC_ACQUIRE);
	if (power->state() == mtkgraphics::Off && !power->references && !power->suspended && !stopped) {
		flags |= PIE_RK_SUSPEND_READY;
	}
	if (power->suspended) flags |= PIE_RK_SUSPEND_ADMITTED;
	if (power->faulted) flags |= PIE_RK_SUSPEND_GPU_FAULTED;
	if (power->owned()) flags |= PIE_RK_SUSPEND_CLOCK_OWNED;
	if (stopped) flags |= PIE_RK_SUSPEND_STOPPING;
	if (suspendTerminating || (suspendClient && suspendClient->isInactive())) flags |= PIE_RK_SUSPEND_TERMINATING;
	*info = { PIE_RK_GRAPHICS_VERSION, sizeof(*info), power->references, 0, power->kernelReferences, 0, flags, 0 };
	unlock();
	return kIOReturnSuccess;
}

IOReturn
MTKGraphicsPlatform::suspendBegin(IOService *client)
{
	client->retain();
	IONotifier *notification = client->registerInterest(gIOGeneralInterest, suspendMessage, this, nullptr);
	IOReturn error;
	if (!notification) {
		error = client->isInactive() ? kIOReturnNotReady : kIOReturnNoResources;
	} else {
		IOLockLock(lock);
		mtkgraphics::State current = power->state();
		if (__atomic_load_n(&stopping, __ATOMIC_ACQUIRE) || client->isInactive() || power->faulted) {
			error = kIOReturnNotReady;
		} else if (power->suspended || power->references || current != mtkgraphics::Off) {
			error = kIOReturnBusy;
		} else {
			power->suspended = true;
			suspendClient = client;
			suspendInterest = notification;
			suspendTerminating = false;
			error = kIOReturnSuccess;
		}
		unlock();
	}
	if (error != kIOReturnSuccess) {
		if (notification) notification->remove();
		client->release();
	}
	return error;
}

IOReturn
MTKGraphicsPlatform::suspendMessage(void *target, void *, UInt32 message, IOService *provider, void *, vm_size_t)
{
	MTKGraphicsPlatform *self = (MTKGraphicsPlatform *)target;
	if (message == kIOMessageServiceIsTerminated) {
		IOLockLock(self->lock);
		if (self->suspendClient == provider) {
			self->suspendTerminating = true;
		}
		self->unlock();
	}
	return kIOReturnSuccess;
}

IOReturn
MTKGraphicsPlatform::suspendEnd(IOService *client)
{
	IOLockLock(lock);
	IONotifier *notification = nullptr;
	if (suspendClient == client) {
		notification = suspendInterest;
		suspendClient = nullptr;
		suspendInterest = nullptr;
		suspendTerminating = power->suspended = false;
	}
	unlock();
	if (!notification) {
		return kIOReturnNotPermitted;
	}
	notification->remove();
	client->release();
	return kIOReturnSuccess;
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
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->domain(domain, client, true) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_off(unsigned domain, IOService *client, uint32_t flags)
{
	if (!client || domain > PIE_RK_PD_NPU || flags != PIE_RK_POWER_QUIESCED) return kIOReturnBadArgument;
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->domain(domain, client, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_power_domain_state(unsigned domain, pie_rk_power_domain_info_t *info)
{
	if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info) ||
	    domain > PIE_RK_PD_NPU) return kIOReturnBadArgument;
	bzero(info, sizeof(*info));
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform && domain == PIE_RK_PD_GPU ? platform->state(info) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info)
{
	if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
	bzero(info, sizeof(*info));
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->clock(nullptr, 0, info, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz)
{
	if (!client || !hz) return kIOReturnBadArgument;
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->clock(client, hz, nullptr, false) : kIOReturnNoDevice;
}
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info)
{
	if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
	bzero(info, sizeof(*info));
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->clock(nullptr, 0, info, true) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info)
{
	if (!info || info->version != PIE_RK_GRAPHICS_VERSION || info->size != sizeof(*info)) return kIOReturnBadArgument;
	bzero(info, sizeof(*info));
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->suspendQuery(info) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_begin(IOService *client)
{
	if (!client) return kIOReturnBadArgument;
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->suspendBegin(client) : kIOReturnNoDevice;
}
IOReturn pie_rk_graphics_suspend_end(IOService *client)
{
	if (!client) return kIOReturnBadArgument;
	if (!threadContext()) return kIOReturnNotPermitted;
	MTKGraphicsPlatform *platform = __atomic_load_n(&graphicsPlatform, __ATOMIC_ACQUIRE);
	return platform ? platform->suspendEnd(client) : kIOReturnNoDevice;
}
