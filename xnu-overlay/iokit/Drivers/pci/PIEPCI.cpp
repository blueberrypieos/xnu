/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOInterruptController.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSByteOrder.h>
#include <pexpert/arm64/board_config.h>
#include <sys/errno.h>
#include <vm/memory_types.h>
#include <vm/vm_kern_xnu.h>

#include "PIEPCI.h"

extern "C" {
vm_map_address_t pmap_map(vm_map_address_t va, vm_offset_t start, vm_offset_t end, vm_prot_t prot, unsigned int flags);
void ml_io_unmap(vm_offset_t addr, vm_size_t size);
}

enum {
	PCI_CAP_ID_MSI = 0x05, PCI_CAP_ID_MSIX = 0x11,

	MSI_ENABLE = 0x0001, MSI_COUNT_MASK = 0x0070, MSI_COUNT_SHIFT = 4, MSI_ADDRESS_64 = 0x0080,
	MSI_MASKS = 0x0100,
	MSIX_ENTRIES = 0x07ff, MSIX_MASK_ALL = 0x4000, MSIX_ENABLE = 0x8000,
};

#define MAP_MAX (256ULL << 20)
#define CONFIG_SIZE 0x1000

#define super IOService
OSDefineMetaClassAndAbstractStructors(PIEPCIHost, IOService);
OSDefineMetaClassAndStructors(PIEPCIDevice, IOService);

#pragma mark Hosts

bool
PIEPCIHost::prepare(PIEPCIDevice *)
{
	return true;
}

int
PIEPCIHost::reserveMessages(PIEPCIDevice *, unsigned, bool, uint32_t *, uint64_t *, uint32_t *)
{
	return ENOTSUP;
}

void
PIEPCIHost::releaseMessages(PIEPCIDevice *, unsigned, const uint32_t *)
{
}

#pragma mark Config space

uint16_t
PIEPCIHost::configRead16(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	return (uint16_t)(configRead32(bus, dev, fn, off) >> ((off & 2) * 8));
}

void
PIEPCIHost::configWrite16(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint16_t val)
{
	uint32_t v = configRead32(bus, dev, fn, off);
	uint32_t shift = (off & 2) * 8;
	v = (v & ~(0xffffU << shift)) | (uint32_t)val << shift;
	configWrite32(bus, dev, fn, off, v);
}

uint8_t
PIEPCIHost::configRead8(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	return (uint8_t)(configRead32(bus, dev, fn, off) >> ((off & 3) * 8));
}

#pragma mark Device tree

static uint32_t
cell(const uint8_t *p)
{
	return OSReadBigInt32(p, 0);
}

void
PIEPCIHost::parseRanges(IOService *provider)
{
	OSData *r = OSDynamicCast(OSData, provider->getProperty("fdt,ranges"));
	if (r == NULL) {
		r = OSDynamicCast(OSData, provider->getProperty("ranges"));
	}
	nwindows = 0;
	unsigned found = 0;
	for (unsigned off = 0; r != NULL && off + 28 <= r->getLength(); off += 28) {
		const uint8_t *p = (const uint8_t *)r->getBytesNoCopy() + off;
		uint64_t pci = (uint64_t)cell(p + 4) << 32 | cell(p + 8);
		uint64_t cpu = (uint64_t)cell(p + 12) << 32 | cell(p + 16);
		uint64_t size = (uint64_t)cell(p + 20) << 32 | cell(p + 24);
		found += (cell(p) & 0x02000000) != 0;
		if ((cell(p) & 0x02000000) && nwindows < sizeof(windows) / sizeof(windows[0])) {
			windows[nwindows].pci = pci;
			windows[nwindows].cpu = cpu;
			windows[nwindows].size = size;
			nwindows++;
		}
		if (off == 0 && (cell(p) & 0x03000000) == 0x02000000) {
			winPCI = pci;
			winCPU = cpu;
			winSize = size;
		}
	}
	if (found > nwindows) {
		IOLog("%s: %u memory windows, only the first %u are used\n", getMetaClass()->getClassName(), found, nwindows);
	}
}

void
PIEPCIHost::parseInterruptMap(IOService *provider)
{
	OSData *m = OSDynamicCast(OSData, provider->getProperty("interrupt-map"));
	if (m != NULL && m->getLength() % 32 == 0) {
		const uint32_t *c = (const uint32_t *)m->getBytesNoCopy();
		for (unsigned e = 0; e < m->getLength() / 32; e++, c += 8) {
			uint32_t pin = c[3];
			if (pin >= 1 && pin <= 4 && c[5] == 0) {
				intxSPI[pin - 1] = 32 + c[6];
			}
		}
	}
	OSArray *ctl = OSDynamicCast(OSArray, provider->getProperty(gIOInterruptControllersKey));
	if (ctl != NULL && ctl->getCount() > 0) {
		const OSObject *gic = ctl->getObject(0);
		intControllers = OSArray::withObjects(&gic, 1);
	}
}

#pragma mark Enumeration

void
PIEPCIHost::publish(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t pin, IODeviceMemory **bars, int nbars,
    const uint8_t *barNumbers)
{
	const char *driver = getMetaClass()->getClassName();
	PIEPCIDevice *nub = OSTypeAlloc(PIEPCIDevice);
	if (nub == NULL || !nub->init()) {
		OSSafeReleaseNULL(nub);
		return;
	}
	uint32_t id = configRead32(bus, dev, fn, PCI_VENDOR_ID);
	uint32_t cls = configRead32(bus, dev, fn, PCI_CLASS_REVISION);
	uint32_t sub = configRead32(bus, dev, fn, PCI_SUBSYSTEM_VENDOR_ID);
	nub->setProperty("vendor-id", id & 0xffff, 32);
	nub->setProperty("device-id", id >> 16, 32);
	nub->setProperty("class-code", cls >> 8, 32);
	nub->setProperty("revision-id", cls & 0xff, 32);
	nub->setProperty("subsystem-vendor-id", sub & 0xffff, 32);
	nub->setProperty("subsystem-id", sub >> 16, 32);
	uint32_t loc = (uint32_t)bus << 16 | (uint32_t)dev << 8 | fn;
	nub->setProperty("pci-location", loc, 32);
	char name[32];
	snprintf(name, sizeof(name), "pci%x,%x", id & 0xffff, id >> 16);
	nub->setName(name);
	char where[16];
	snprintf(where, sizeof(where), "%x,%x,%x", bus, dev, fn);
	nub->setLocation(where);

	OSArray *mem = OSArray::withCapacity((unsigned)nbars);
	for (int i = 0; i < nbars && mem != NULL; i++) {
		mem->setObject(bars[i]);
	}
	if (mem != NULL) {
		nub->setDeviceMemory(mem);
		mem->release();
	}
	OSData *numbers = OSData::withBytes(barNumbers, (unsigned)nbars);
	if (numbers != NULL) {
		nub->setProperty("bar-numbers", numbers);
		numbers->release();
	}

	if (pin >= 1 && pin <= 4 && intControllers != NULL) {
		uint32_t intid = intxSPI[pin - 1];
		OSData *spec = OSData::withBytes(&intid, sizeof(intid));
		OSArray *specs = spec ? OSArray::withObjects((const OSObject **)&spec, 1) : NULL;
		if (specs != NULL) {
			nub->setProperty(gIOInterruptControllersKey, intControllers);
			nub->setProperty(gIOInterruptSpecifiersKey, specs);
		}
		OSSafeReleaseNULL(specs);
		OSSafeReleaseNULL(spec);
	}
	nub->host = this;
	nub->location = loc;
	if (dmaRanges != NULL) {
		nub->setProperty("pieboot,dma-ranges", dmaRanges);
	}

	nub->hasPin = pin != 0;
	if (!prepare(nub)) {
		nub->release();
		return;
	}
	if (messageController != NULL && !nub->offerMessages()) {
		IOLog("%s: %02x:%02x.%x: no memory for its messages\n", driver, bus, dev, fn);
	}
	IOLog("%s: %02x:%02x.%x %04x:%04x class %06x, %d BAR(s), INT%c\n", driver, bus, dev, fn,
	    id & 0xffff, id >> 16, cls >> 8, nbars, pin ? 'A' + pin - 1 : '-');
	if (nub->attach(this)) {
		nub->registerService();
	}
	nub->release();
}

void
PIEPCIHost::scanBus(uint8_t bus, uint8_t swizzle)
{
	for (uint8_t dev = 0; dev < 32; dev++) {
		if (bus <= 1 && dev > 0) {
			break;
		}
		for (uint8_t fn = 0; fn < 8; fn++) {
			uint32_t id = configRead32(bus, dev, fn, PCI_VENDOR_ID);
			if ((id & 0xffff) == 0xffff || (id & 0xffff) == 0) {
				if (fn == 0) {
					break;
				}
				continue;
			}
			uint8_t header = configRead8(bus, dev, fn, PCI_HEADER_TYPE);
			uint8_t pin = configRead8(bus, dev, fn, PCI_INTERRUPT_PIN);
			uint8_t rootPin = pin ? (uint8_t)((pin - 1 + swizzle + dev) % 4 + 1) : 0;

			if ((header & 0x7f) == 1) {
				uint8_t secondary = ++lastBus;
				configWrite32(bus, dev, fn, PCI_PRIMARY_BUS,
				    (configRead32(bus, dev, fn, PCI_PRIMARY_BUS) & 0xff000000U) |
				    0xffU << 16 | (uint32_t)secondary << 8 | bus);
				memNext = (memNext + 0xfffff) & ~0xfffffULL;
				uint64_t start = memNext;
				scanBus(secondary, bus == 0 ? 0 : (uint8_t)((swizzle + dev) % 4));
				configWrite32(bus, dev, fn, PCI_PRIMARY_BUS,
				    (configRead32(bus, dev, fn, PCI_PRIMARY_BUS) & 0xff00ffffU) | (uint32_t)lastBus << 16);
				uint64_t end = (memNext + 0xfffff) & ~0xfffffULL;
				memNext = end;
				if (end > start) {
					configWrite32(bus, dev, fn, PCI_MEMORY_BASE,
					    (uint32_t)((end - 1) >> 16 & 0xfff0) << 16 | (uint32_t)(start >> 16 & 0xfff0));
				} else {
					configWrite32(bus, dev, fn, PCI_MEMORY_BASE, 0x0000fff0);
				}
				configWrite32(bus, dev, fn, PCI_PREF_MEMORY_BASE, 0x0000fff0);
				configWrite32(bus, dev, fn, PCI_PREF_BASE_UPPER, 0);
				configWrite32(bus, dev, fn, PCI_PREF_LIMIT_UPPER, 0);
				configWrite16(bus, dev, fn, PCI_COMMAND,
				    (uint16_t)(configRead16(bus, dev, fn, PCI_COMMAND) | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER));
			} else if ((header & 0x7f) == 0) {
				IODeviceMemory *bars[PIE_PCI_BARS];
				uint8_t barNumbers[PIE_PCI_BARS];
				int nbars = 0;
				configWrite16(bus, dev, fn, PCI_COMMAND,
				    (uint16_t)(configRead16(bus, dev, fn, PCI_COMMAND) & ~(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)));
				for (int b = 0; b < PIE_PCI_BARS; b++) {
					uint16_t off = (uint16_t)(PCI_BAR0 + 4 * b);
					uint32_t orig = configRead32(bus, dev, fn, off);
					configWrite32(bus, dev, fn, off, 0xffffffff);
					uint32_t mask = configRead32(bus, dev, fn, off);
					bool is64 = !(orig & PCI_BAR_IO) && (orig & 0x6) == PCI_BAR_TYPE_64;
					if (is64) {
						configWrite32(bus, dev, fn, off + 4, 0);
					}
					if (mask == 0 || mask == 0xffffffff || (orig & PCI_BAR_IO)) {
						configWrite32(bus, dev, fn, off, 0);
						if (is64) {
							b++;
						}
						continue;
					}
					uint32_t sizeMask = mask & PCI_BAR_MEM_MASK;
					uint64_t size = (uint64_t)(uint32_t)~sizeMask + 1;
					uint64_t addr = (memNext + size - 1) & ~(size - 1);
					if (size == 0 || addr + size > winPCI + winSize) {
						IOLog("%s: %02x:%02x.%x BAR%d does not fit\n", getMetaClass()->getClassName(), bus, dev, fn, b);
						configWrite32(bus, dev, fn, off, 0);
						if (is64) {
							b++;
						}
						continue;
					}
					memNext = addr + size;
					configWrite32(bus, dev, fn, off, (uint32_t)addr | (orig & 0xf));
					bars[nbars] = IODeviceMemory::withRange(winCPU + (addr - winPCI), size);
					if (bars[nbars] != NULL) {
						barNumbers[nbars++] = (uint8_t)b;
					}
					if (is64) {
						b++;
					}
				}
				configWrite16(bus, dev, fn, PCI_COMMAND,
				    (uint16_t)((configRead16(bus, dev, fn, PCI_COMMAND) & ~PCI_COMMAND_INTX_DISABLE) |
				    PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER));
				publish(bus, dev, fn, rootPin, bars, nbars, barNumbers);
				for (int i = 0; i < nbars; i++) {
					bars[i]->release();
				}
			}
			if (fn == 0 && !(header & 0x80)) {
				break;
			}
		}
	}
}

#pragma mark PIEPCIDevice

uint32_t
PIEPCIDevice::configRead32(uint16_t offset)
{
	return offset < CONFIG_SIZE ? host->configRead32((uint8_t)(location >> 16), (uint8_t)(location >> 8), (uint8_t)location, offset) : 0xffffffff;
}

void
PIEPCIDevice::configWrite32(uint16_t offset, uint32_t value)
{
	if (offset < CONFIG_SIZE) {
		host->configWrite32((uint8_t)(location >> 16), (uint8_t)(location >> 8), (uint8_t)location, offset, value);
	}
}

uint8_t
PIEPCIDevice::findCapability(uint8_t capID)
{
	if (!(configRead16(0x06) & 0x10)) {
		return 0;
	}
	uint8_t off = (uint8_t)(configRead32(0x34) & 0xfc);
	for (int i = 0; off >= 0x40 && i < 48; i++) {
		uint32_t cap = configRead32(off);
		if ((cap & 0xff) == capID) {
			return off;
		}
		off = (uint8_t)((cap >> 8) & 0xfc);
	}
	return 0;
}

int
PIEPCIDevice::barIndex(unsigned bar)
{
	OSData *numbers = OSDynamicCast(OSData, getProperty("bar-numbers"));
	const uint8_t *n = numbers ? (const uint8_t *)numbers->getBytesNoCopy() : NULL;
	for (unsigned i = 0; n != NULL && i < numbers->getLength(); i++) {
		if (n[i] == bar) {
			return (int)i;
		}
	}
	return -1;
}

uint64_t
PIEPCIDevice::dmaMask(void)
{
	return host->dmaMask != 0 ? host->dmaMask : PIE_DMA_MASK;
}

uint16_t
PIEPCIDevice::configRead16(uint16_t offset)
{
	return offset < CONFIG_SIZE ? host->configRead16((uint8_t)(location >> 16), (uint8_t)(location >> 8), (uint8_t)location, offset) : 0xffff;
}

void
PIEPCIDevice::configWrite16(uint16_t offset, uint16_t value)
{
	if (offset < CONFIG_SIZE) {
		host->configWrite16((uint8_t)(location >> 16), (uint8_t)(location >> 8), (uint8_t)location, offset, value);
	}
}

bool
PIEPCIDevice::barMemory(unsigned bar, uint64_t *address, uint64_t *length)
{
	int index = barIndex(bar);
	IODeviceMemory *range = index >= 0 ? getDeviceMemoryWithIndex((unsigned)index) : NULL;
	*address = *length = 0;
	if (range != NULL) {
		*address = range->getPhysicalAddress();
		*length = range->getLength();
	} else if (bar < PIE_PCI_BARS) {
		*address = highMemory[bar].address;
		*length = highMemory[bar].size;
	}
	return *length != 0;
}

vm_offset_t
PIEPCIDevice::mapMemory(unsigned bar, bool combineWrites, uint64_t *size)
{
	uint64_t address, length;
	if (!barMemory(bar, &address, &length) || length > MAP_MAX) {
		return 0;
	}
	vm_offset_t va = mapRange(address, length, combineWrites);
	if (va != 0) {
		*size = length;
	}
	return va;
}

vm_offset_t
PIEPCIDevice::mapRange(uint64_t address, uint64_t length, bool combineWrites)
{
	uint64_t start = trunc_page(address), end = round_page(address + length);
	vm_offset_t va = 0;
	if (kmem_alloc(kernel_map, &va, end - start, (kma_flags_t)(KMA_PAGEABLE | KMA_IO), VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	pmap_map(va, start, end, VM_PROT_DEFAULT, combineWrites ? VM_WIMG_WCOMB : VM_WIMG_IO);
	return va + (address - start);
}

void
PIEPCIDevice::unmapMemory(vm_offset_t address, uint64_t size)
{
	if (address != 0) {
		vm_offset_t start = trunc_page(address);
		ml_io_unmap(start, round_page(address + size) - start);
	}
}

#pragma mark Messages

bool
PIEPCIDevice::offerMessages(void)
{
	unsigned count = 0;
	uint8_t cap = findCapability(PCI_CAP_ID_MSIX);
	if (cap != 0) {
		count = (configRead16(cap + 2) & MSIX_ENTRIES) + 1U;
	} else if ((cap = findCapability(PCI_CAP_ID_MSI)) != 0) {
		count = 1U << (configRead16(cap + 2) >> 1 & 7);
	}
	count = count < PIE_PCI_MESSAGES ? count : PIE_PCI_MESSAGES;
	OSArray *pinController = OSDynamicCast(OSArray, getProperty(gIOInterruptControllersKey));
	OSArray *pinNumber = OSDynamicCast(OSArray, getProperty(gIOInterruptSpecifiersKey));
	if (count == 0) {
		return true;
	}
	hasPin = hasPin && pinController != NULL && pinNumber != NULL;
	OSArray *controllers = OSArray::withCapacity(1 + count);
	OSArray *specifiers = OSArray::withCapacity(1 + count);
	messageLock = IOLockAlloc();
	for (unsigned i = 0; controllers != NULL && specifiers != NULL && i <= count; i++) {
		if (i == 0 && hasPin) {
			controllers->setObject(pinController->getObject(0));
			specifiers->setObject(pinNumber->getObject(0));
			continue;
		}
		uint32_t none = 0;
		OSData *number = OSData::withBytes(&none, sizeof(none));
		if (number != NULL) {
			controllers->setObject(host->messageController);
			specifiers->setObject(number);
			number->release();
		}
	}
	bool ok = messageLock != NULL && specifiers != NULL && specifiers->getCount() == 1 + count &&
	    controllers->getCount() == 1 + count;
	if (ok) {
		setProperty(gIOInterruptControllersKey, controllers);
		setProperty(gIOInterruptSpecifiersKey, specifiers);
		messageNumbers = specifiers;
		messageNumbers->retain();
		offered = count;
	}
	OSSafeReleaseNULL(controllers);
	OSSafeReleaseNULL(specifiers);
	return ok;
}

bool
PIEPCIDevice::writeTable(uint8_t cap, unsigned count)
{
	uint16_t control = configRead16(cap + 2);
	unsigned entries = (control & MSIX_ENTRIES) + 1U;
	uint32_t table = configRead32(cap + 4), offset = table & ~7U;
	uint64_t address, length, size = 16ULL * entries;
	if (count > entries || !barMemory(table & 7, &address, &length) || offset + size > length) {
		return false;
	}
	vm_offset_t memory = mapRange(address + offset, size, false);
	if (memory == 0) {
		return false;
	}
	configWrite16(cap + 2, control | MSIX_ENABLE | MSIX_MASK_ALL);
	volatile uint32_t *entry = (volatile uint32_t *)memory;
	for (unsigned i = 0; i < entries; i++, entry += 4) {
		entry[3] = 1;
		if (i < count) {
			entry[0] = (uint32_t)messageAddress;
			entry[1] = (uint32_t)(messageAddress >> 32);
			entry[2] = messageData + i;
			entry[3] = 0;
		}
	}
	(void)entry[-1];
	unmapMemory(memory, size);
	configWrite16(cap + 2, (uint16_t)((control & ~MSIX_MASK_ALL) | MSIX_ENABLE));
	return (configRead16(cap + 2) & (MSIX_ENABLE | MSIX_MASK_ALL)) == MSIX_ENABLE;
}

bool
PIEPCIDevice::writeMessage(uint8_t cap, unsigned count)
{
	uint16_t control = configRead16(cap + 2) & ~(MSI_ENABLE | MSI_COUNT_MASK);
	bool wide = (control & MSI_ADDRESS_64) != 0;
	if (!wide && (messageAddress >> 32) != 0) {
		return false;
	}
	configWrite16(cap + 2, control);
	configWrite32(cap + 4, (uint32_t)messageAddress);
	if (wide) {
		configWrite32(cap + 8, (uint32_t)(messageAddress >> 32));
	}
	configWrite16(cap + (wide ? 12 : 8), (uint16_t)messageData);
	if (control & MSI_MASKS) {
		configWrite32(cap + (wide ? 16 : 12), 0);
	}
	control |= (uint16_t)__builtin_ctz(count) << MSI_COUNT_SHIFT | MSI_ENABLE;
	configWrite16(cap + 2, control);
	return configRead16(cap + 2) == control;
}

int
PIEPCIDevice::enableMessages(unsigned count)
{
	if (count == 0) {
		return EINVAL;
	}
	if (offered == 0) {
		return ENOTSUP;
	}
	if (count > offered) {
		return ENOSPC;
	}
	uint8_t table = findCapability(PCI_CAP_ID_MSIX), cap = table != 0 ? table : findCapability(PCI_CAP_ID_MSI);
	if (cap == 0) {
		return ENOTSUP;
	}
	IOLockLock(messageLock);
	messagesOff(table != 0 ? PCI_CAP_ID_MSI : PCI_CAP_ID_MSIX);
	int error = 0;
	bool on = enabled != 0;
	if (on && enabled != count) {
		error = EBUSY;
	} else if (!on) {
		held = count;
		while (table == 0 && (held & (held - 1)) != 0) {
			held += held & -held;
		}
		error = host->reserveMessages(this, held, table == 0, numbers, &messageAddress, &messageData);
	}
	if (error == 0 && !(table != 0 ? writeTable(cap, count) : writeMessage(cap, held))) {
		error = ENOTSUP;
		if (!on) {
			messagesOff(table != 0 ? PCI_CAP_ID_MSIX : PCI_CAP_ID_MSI);
			host->releaseMessages(this, held, numbers);
		}
	}
	if (error == 0 && !on) {
		for (unsigned i = 0; i < count; i++) {
			OSData *number = OSDynamicCast(OSData, messageNumbers->getObject(i + 1));
			*(uint32_t *)(uintptr_t)number->getBytesNoCopy() = numbers[i];
		}
		OSMemoryBarrier();
		enabled = count;
	}
	IOLockUnlock(messageLock);
	return error;
}

void
PIEPCIDevice::messagesOff(uint8_t capID)
{
	uint8_t cap = findCapability(capID);
	uint16_t on = capID == PCI_CAP_ID_MSIX ? MSIX_ENABLE : MSI_ENABLE;
	if (cap != 0 && (configRead16(cap + 2) & on)) {
		configWrite16(cap + 2, configRead16(cap + 2) & (uint16_t)~on);
		(void)configRead16(cap + 2);
	}
}

void
PIEPCIDevice::disableMessages(void)
{
	if (offered == 0) {
		return;
	}
	IOLockLock(messageLock);
	if (enabled != 0) {
		messagesOff(PCI_CAP_ID_MSIX);
		messagesOff(PCI_CAP_ID_MSI);
		for (unsigned i = 1; i <= enabled; i++) {
			if (inUse[i]) {
				super::unregisterInterrupt((int)i);
				inUse[i] = false;
			}
		}
		host->releaseMessages(this, held, numbers);
		enabled = 0;
	}
	IOLockUnlock(messageLock);
}

bool
PIEPCIDevice::sourceIsOff(int source)
{
	return offered != 0 && (source == 0 ? !hasPin : source < 0 || (unsigned)source > enabled);
}

IOReturn
PIEPCIDevice::getInterruptType(int source, int *interruptType)
{
	if (sourceIsOff(source)) {
		return kIOReturnNoInterrupt;
	}
	return super::getInterruptType(source, interruptType);
}

IOReturn
PIEPCIDevice::registerInterrupt(int source, OSObject *target, IOInterruptAction handler, void *refCon)
{
	if (offered == 0) {
		return super::registerInterrupt(source, target, handler, refCon);
	}
	IOLockLock(messageLock);
	IOReturn ret = sourceIsOff(source) ? kIOReturnNoInterrupt : super::registerInterrupt(source, target, handler, refCon);
	if (ret == kIOReturnSuccess) {
		inUse[source] = true;
	}
	IOLockUnlock(messageLock);
	return ret;
}

IOReturn
PIEPCIDevice::unregisterInterrupt(int source)
{
	if (offered == 0) {
		return super::unregisterInterrupt(source);
	}
	IOLockLock(messageLock);
	IOReturn ret = kIOReturnNoInterrupt;
	if (!sourceIsOff(source) && inUse[source]) {
		inUse[source] = false;
		ret = super::unregisterInterrupt(source);
	}
	IOLockUnlock(messageLock);
	return ret;
}

IOReturn
PIEPCIDevice::enableInterrupt(int source)
{
	return sourceIsOff(source) ? kIOReturnNoInterrupt : super::enableInterrupt(source);
}

IOReturn
PIEPCIDevice::disableInterrupt(int source)
{
	return sourceIsOff(source) ? kIOReturnNoInterrupt : super::disableInterrupt(source);
}

IOReturn
PIEPCIDevice::causeInterrupt(int source)
{
	return sourceIsOff(source) ? kIOReturnNoInterrupt : super::causeInterrupt(source);
}

void
PIEPCIDevice::free(void)
{
	OSSafeReleaseNULL(messageNumbers);
	if (messageLock != NULL) {
		IOLockFree(messageLock);
	}
	super::free();
}

#pragma mark <pie/pci.h>

static PIEPCIDevice *
device(struct pie_pci_device *d)
{
	return OSDynamicCast(PIEPCIDevice, (OSObject *)d);
}

uint32_t
pie_pci_read32(struct pie_pci_device *d, uint16_t offset)
{
	PIEPCIDevice *nub = device(d);
	return nub != NULL && (offset & 3) == 0 ? nub->configRead32(offset) : 0xffffffff;
}

void
pie_pci_write32(struct pie_pci_device *d, uint16_t offset, uint32_t value)
{
	PIEPCIDevice *nub = device(d);
	if (nub != NULL && (offset & 3) == 0) {
		nub->configWrite32(offset, value);
	}
}

uint8_t
pie_pci_find_capability(struct pie_pci_device *d, uint8_t id)
{
	PIEPCIDevice *nub = device(d);
	return nub != NULL ? nub->findCapability(id) : 0;
}

int
pie_pci_memory_index(struct pie_pci_device *d, unsigned int bar)
{
	PIEPCIDevice *nub = device(d);
	return nub != NULL ? nub->barIndex(bar) : -1;
}

void *
pie_pci_map_memory(struct pie_pci_device *d, unsigned int bar, int combine_writes, uint64_t *size)
{
	PIEPCIDevice *nub = device(d);
	return nub != NULL ? (void *)nub->mapMemory(bar, combine_writes != 0, size) : NULL;
}

void
pie_pci_unmap_memory(void *address, uint64_t size)
{
	PIEPCIDevice::unmapMemory((vm_offset_t)address, size);
}

int
pie_pci_enable_messages(struct pie_pci_device *d, unsigned int count)
{
	PIEPCIDevice *nub = device(d);
	return nub != NULL ? nub->enableMessages(count) : ENOTSUP;
}

void
pie_pci_disable_messages(struct pie_pci_device *d)
{
	PIEPCIDevice *nub = device(d);
	if (nub != NULL) {
		nub->disableMessages();
	}
}
