/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * The PCI Express host of Arm servers and virtual machines: configuration
 * space in memory (ECAM), numbered and with its BARs set by the firmware,
 * which stay as they are. Interrupts are messages, through the GIC's ITS.
 * The interrupt pins' wiring is only in the ACPI bytecode, so they are not
 * used.
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSByteOrder.h>
#include <sys/errno.h>

#include "../pci/PIEPCI.h"
#include "../rpi/RPiPlatform.h"
#include "SBSAITS.h"

#define AMAZON_UART         0x82501d0fU

class SBSAPCIe : public PIEPCIHost
{
	OSDeclareDefaultStructors(SBSAPCIe);

	IOMemoryMap *map;
	uint8_t firstBus;
	uint32_t nbuses;
	uint32_t segment;
	bool coherent;
	OSData *msiMap;
	struct {
		uint64_t address, size;
	} highBars[PIE_PCI_BARS];

	volatile uint32_t *address(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off);
	bool cpuAddress(uint64_t pci, uint64_t size, uint64_t *cpu);
	void scan(uint8_t bus, unsigned depth);
	void function(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t id);
	void startMessages(void);
	bool deviceID(uint32_t function, uint32_t *id);

protected:
	virtual bool prepare(PIEPCIDevice *nub) APPLE_KEXT_OVERRIDE;
	virtual int reserveMessages(PIEPCIDevice *nub, unsigned count, bool aligned, uint32_t *numbers,
	    uint64_t *address, uint32_t *data) APPLE_KEXT_OVERRIDE;
	virtual void releaseMessages(PIEPCIDevice *nub, unsigned count, const uint32_t *numbers) APPLE_KEXT_OVERRIDE;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual uint32_t configRead32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off) APPLE_KEXT_OVERRIDE;
	virtual void configWrite32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val) APPLE_KEXT_OVERRIDE;
};

#define super PIEPCIHost
OSDefineMetaClassAndStructors(SBSAPCIe, PIEPCIHost);

#pragma mark Configuration space

volatile uint32_t *
SBSAPCIe::address(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	if (bus < firstBus || (uint32_t)(bus - firstBus) >= nbuses || dev > 31 || fn > 7 || off > 0xfff) {
		return NULL;
	}
	return (volatile uint32_t *)(map->getVirtualAddress() + ((IOVirtualAddress)(bus - firstBus) << 20) +
	       ((IOVirtualAddress)dev << 15) + ((IOVirtualAddress)fn << 12) + (off & ~3U));
}

uint32_t
SBSAPCIe::configRead32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	volatile uint32_t *p = address(bus, dev, fn, off);
	return p != NULL ? *p : 0xffffffff;
}

void
SBSAPCIe::configWrite32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val)
{
	volatile uint32_t *p = address(bus, dev, fn, off);
	if (p != NULL) {
		*p = val;
	}
}

#pragma mark Interrupts

#define MSI_MAP_ENTRY       16

static uint32_t
mapCell(const OSData *map, unsigned entry, unsigned n)
{
	return OSReadBigInt32(map->getBytesNoCopy(), entry * MSI_MAP_ENTRY + 4 * n);
}

static uint32_t
lastDeviceID(void)
{
	uint32_t last = 0xffff;
	OSArray *hosts = RPiDTFindCompatible("pci-host-ecam-generic");
	for (unsigned h = 0; hosts != NULL && h < hosts->getCount(); h++) {
		IORegistryEntry *node = OSDynamicCast(IORegistryEntry, hosts->getObject(h));
		OSData *map = node != NULL ? OSDynamicCast(OSData, node->getProperty("msi-map")) : NULL;
		for (unsigned i = 0; map != NULL && i < map->getLength() / MSI_MAP_ENTRY; i++) {
			uint32_t end = mapCell(map, i, 2) + mapCell(map, i, 3) - 1;
			last = end > last ? end : last;
		}
	}
	OSSafeReleaseNULL(hosts);
	return last;
}

bool
SBSAPCIe::deviceID(uint32_t function, uint32_t *id)
{
	*id = function;
	for (unsigned i = 0; msiMap != NULL && i < msiMap->getLength() / MSI_MAP_ENTRY; i++) {
		uint32_t first = mapCell(msiMap, i, 0);
		if (function >= first && function - first < mapCell(msiMap, i, 3)) {
			*id = mapCell(msiMap, i, 2) + (function - first);
			return true;
		}
	}
	return msiMap == NULL;
}

void
SBSAPCIe::startMessages(void)
{
	OSArray *gics = RPiDTFindCompatible("arm,gic-v3"), *nodes = RPiDTFindCompatible("arm,gic-v3-its");
	IORegistryEntry *gic = gics != NULL ? OSDynamicCast(IORegistryEntry, gics->getObject(0)) : NULL;
	IORegistryEntry *its = nodes != NULL ? OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
	if (gic != NULL && its != NULL && SBSAITSStart(its, lastDeviceID())) {
		messageController = IODTInterruptControllerName(gic);
	}
	if (messageController == NULL) {
		IOLog("SBSAPCIe: no message interrupts\n");
	}
	OSSafeReleaseNULL(gics);
	OSSafeReleaseNULL(nodes);
}

static uint32_t
requesterID(PIEPCIDevice *nub)
{
	uint32_t loc = nub->location;
	return (loc >> 16) << 8 | (loc >> 8 & 0x1f) << 3 | (loc & 7);
}

int
SBSAPCIe::reserveMessages(PIEPCIDevice *nub, unsigned count, bool aligned, uint32_t *numbers, uint64_t *address,
    uint32_t *data)
{
	(void)aligned;
	uint32_t id;
	if (!deviceID(requesterID(nub), &id)) {
		return ENOTSUP;
	}
	*data = 0;
	return SBSAITSReserve(id, count, numbers, address);
}

void
SBSAPCIe::releaseMessages(PIEPCIDevice *nub, unsigned count, const uint32_t *numbers)
{
	uint32_t id;
	if (deviceID(requesterID(nub), &id)) {
		SBSAITSRelease(id, count, numbers);
	}
}

bool
SBSAPCIe::prepare(PIEPCIDevice *nub)
{
	if (coherent) {
		nub->setProperty("dma-coherent", true);
	}
	nub->setProperty("pci-segment", segment, 32);
	for (unsigned b = 0; b < PIE_PCI_BARS; b++) {
		nub->highMemory[b].address = highBars[b].address;
		nub->highMemory[b].size = highBars[b].size;
	}
	return true;
}

#pragma mark Enumeration

bool
SBSAPCIe::cpuAddress(uint64_t pci, uint64_t size, uint64_t *cpu)
{
	for (unsigned w = 0; w < nwindows; w++) {
		uint64_t into = pci - windows[w].pci;
		if (pci >= windows[w].pci && into <= windows[w].size && size <= windows[w].size - into) {
			*cpu = windows[w].cpu + into;
			return true;
		}
	}
	*cpu = pci;
	return nwindows == 0;
}

void
SBSAPCIe::function(uint8_t bus, uint8_t dev, uint8_t fn, uint32_t id)
{
	IODeviceMemory *bars[PIE_PCI_BARS];
	uint8_t numbers[PIE_PCI_BARS];
	int nbars = 0;
	bzero(highBars, sizeof(highBars));
	uint16_t command = configRead16(bus, dev, fn, PCI_COMMAND);
	if (id != AMAZON_UART) {
		configWrite16(bus, dev, fn, PCI_COMMAND, (uint16_t)(command & ~(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)));
		for (uint8_t b = 0; b < PIE_PCI_BARS; b++) {
			uint8_t number = b;
			uint16_t off = (uint16_t)(PCI_BAR0 + 4 * b);
			uint32_t low = configRead32(bus, dev, fn, off), high = 0, maskHigh = 0xffffffff;
			bool wide = !(low & 1) && (low & 6) == 4 && b < PIE_PCI_BARS - 1;
			configWrite32(bus, dev, fn, off, 0xffffffff);
			uint32_t mask = configRead32(bus, dev, fn, off);
			configWrite32(bus, dev, fn, off, low);
			if (wide) {
				b++;
				high = configRead32(bus, dev, fn, off + 4);
				configWrite32(bus, dev, fn, off + 4, 0xffffffff);
				maskHigh = configRead32(bus, dev, fn, off + 4);
				configWrite32(bus, dev, fn, off + 4, high);
			}
			uint64_t pci = (uint64_t)high << 32 | (low & ~0xfU);
			uint64_t size = ~((uint64_t)maskHigh << 32 | (mask & ~0xfU)) + 1;
			if ((low & 1) || mask == 0xffffffff || (!wide && mask == 0) || size == 0) {
				continue;
			}
			if (pci == 0) {
				IOLog("SBSAPCIe: %02x:%02x.%x BAR%u: the firmware gave it no address\n", bus, dev, fn, number);
				continue;
			}
			uint64_t cpu;
			if (!cpuAddress(pci, size, &cpu)) {
				IOLog("SBSAPCIe: %02x:%02x.%x BAR%u: 0x%llx is in no memory window\n", bus, dev, fn, number, pci);
				continue;
			}
			bars[nbars] = IODeviceMemory::withRange(cpu, size);
			if (bars[nbars] != NULL) {
				numbers[nbars++] = number;
			} else {
				highBars[number].address = cpu;
				highBars[number].size = size;
				IOLog("SBSAPCIe: %02x:%02x.%x BAR%u is at 0x%llx, only for drivers that map it themselves\n",
				    bus, dev, fn, number, cpu);
			}
		}
		configWrite16(bus, dev, fn, PCI_COMMAND,
		    (uint16_t)(command | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER | PCI_COMMAND_INTX_DISABLE));
	}
	publish(bus, dev, fn, 0, bars, nbars, numbers);
	for (int i = 0; i < nbars; i++) {
		bars[i]->release();
	}
}

void
SBSAPCIe::scan(uint8_t bus, unsigned depth)
{
	for (uint8_t dev = 0; dev < 32; dev++) {
		for (uint8_t fn = 0; fn < 8; fn++) {
			uint32_t id = configRead32(bus, dev, fn, 0);
			if ((id & 0xffff) == 0xffff || (id & 0xffff) == 0) {
				if (fn == 0) {
					break;
				}
				continue;
			}
			uint8_t header = configRead8(bus, dev, fn, PCI_HEADER_TYPE);
			if ((header & 0x7f) == 1) {
				uint8_t secondary = (uint8_t)(configRead32(bus, dev, fn, PCI_PRIMARY_BUS) >> 8);
				uint16_t command = configRead16(bus, dev, fn, PCI_COMMAND);
				configWrite16(bus, dev, fn, PCI_COMMAND,
				    (uint16_t)(command | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER));
				if (secondary > bus && depth < 8) {
					scan(secondary, depth + 1);
				}
			} else if ((header & 0x7f) == 0) {
				function(bus, dev, fn, id);
			}
			if (fn == 0 && !(header & 0x80)) {
				break;
			}
		}
	}
}

bool
SBSAPCIe::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	map = provider->mapDeviceMemoryWithIndex(0);
	if (map == NULL) {
		IOLog("SBSAPCIe: cannot map the configuration space\n");
		return false;
	}
	OSData *range = OSDynamicCast(OSData, provider->getProperty("bus-range"));
	if (range != NULL && range->getLength() == 8) {
		firstBus = (uint8_t)OSReadBigInt32(range->getBytesNoCopy(), 0);
	}
	range = OSDynamicCast(OSData, provider->getProperty("linux,pci-domain"));
	if (range != NULL && range->getLength() == 4) {
		segment = OSReadBigInt32(range->getBytesNoCopy(), 0);
	}
	msiMap = OSDynamicCast(OSData, provider->getProperty("msi-map"));
	if (msiMap != NULL) {
		msiMap->retain();
	}
	nbuses = (uint32_t)(map->getLength() >> 20);
	coherent = provider->getProperty("dma-coherent") != NULL;
	parseRanges(provider);
	dmaMask = 0x0000ffffffffffffULL;
	IOLog("SBSAPCIe: segment %u, buses %u to %u%s\n", segment, firstBus, firstBus + nbuses - 1, coherent ? ", coherent" : "");
	startMessages();
	scan(firstBus, 0);
	registerService();
	return true;
}

void
SBSAPCIe::free(void)
{
	OSSafeReleaseNULL(msiMap);
	OSSafeReleaseNULL(map);
	super::free();
}
