/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_PIE_PCI_H
#define _IOKIT_PIE_PCI_H

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>

#include "../../pie/pci.h"

enum {
	PCI_VENDOR_ID = 0x00, PCI_COMMAND = 0x04, PCI_CLASS_REVISION = 0x08,
	PCI_HEADER_TYPE = 0x0e, PCI_BAR0 = 0x10, PCI_PRIMARY_BUS = 0x18,
	PCI_MEMORY_BASE = 0x20, PCI_PREF_MEMORY_BASE = 0x24, PCI_PREF_BASE_UPPER = 0x28,
	PCI_PREF_LIMIT_UPPER = 0x2c, PCI_SUBSYSTEM_VENDOR_ID = 0x2c, PCI_INTERRUPT_PIN = 0x3d,
	PCI_BRIDGE_CONTROL = 0x3e,

	PCI_COMMAND_MEMORY = 0x2, PCI_COMMAND_MASTER = 0x4, PCI_COMMAND_INTX_DISABLE = 0x400,
	PCI_BAR_IO = 0x1, PCI_BAR_TYPE_64 = 0x4,
};
#define PCI_BAR_MEM_MASK 0xfffffff0U

#define PIE_PCI_BARS      6
#define PIE_PCI_MESSAGES  32

class PIEPCIDevice;

/*
 * A PCI Express host. The base does the numbering, the BARs and the nubs.
 * A controller's driver sets the windows, brings the link up, gives access
 * to the configuration space, and calls scanBus(0, 0). A driver that finds
 * the functions itself calls publish() for each.
 *
 * A host whose functions can send messages sets messageController to the
 * name of the interrupt controller that takes them, before it publishes a
 * function. It then implements reserveMessages, which reserves count
 * messages for a function: their numbers at that controller, the address
 * they are written to, and the first one's data. The others' data follow.
 * With aligned, count is a power of 2 and the first data a multiple of it.
 * It returns 0, ENOSPC when fewer are left, ENOTSUP, or EIO when the
 * controller takes no commands. releaseMessages gives them back. Both are
 * called in thread context.
 *
 * dmaMask has the bits of the physical addresses that the functions reach.
 * A host that leaves it 0 gets PIE_DMA_MASK of the board header, which is
 * the addresses below 2 GB unless the board sets another.
 *
 * prepare() may change a nub before drivers see it. If it returns false,
 * the function is left out.
 */
class PIEPCIHost : public IOService
{
	OSDeclareAbstractStructors(PIEPCIHost);

	friend class PIEPCIDevice;

protected:
	uint64_t winPCI, winCPU, winSize;
	uint64_t memNext;
	struct {
		uint64_t pci, cpu, size;
	} windows[16];
	unsigned nwindows;
	uint8_t lastBus;
	OSArray *intControllers;
	OSData *dmaRanges;
	uint32_t intxSPI[4];
	const OSSymbol *messageController;
	uint64_t dmaMask;

	void parseRanges(IOService *provider);
	void parseInterruptMap(IOService *provider);
	void scanBus(uint8_t bus, uint8_t swizzle);
	void publish(uint8_t bus, uint8_t dev, uint8_t fn, uint8_t pin, IODeviceMemory **bars, int nbars,
	    const uint8_t *barNumbers);

	virtual bool prepare(PIEPCIDevice *nub);
	virtual int reserveMessages(PIEPCIDevice *nub, unsigned count, bool aligned, uint32_t *numbers,
	    uint64_t *address, uint32_t *data);
	virtual void releaseMessages(PIEPCIDevice *nub, unsigned count, const uint32_t *numbers);

public:
	virtual uint32_t configRead32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off) = 0;
	virtual void configWrite32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val) = 0;
	uint16_t configRead16(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off);
	void configWrite16(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint16_t val);
	uint8_t configRead8(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off);
};

/*
 * A function behind a PCI host. location is bus << 16 | device << 8 |
 * function. highMemory has the BARs that IODeviceMemory cannot describe, by
 * BAR number. mapMemory, enableMessages and disableMessages are described
 * in <pie/pci.h>.
 */
class PIEPCIDevice : public IOService
{
	OSDeclareDefaultStructors(PIEPCIDevice);

	friend class PIEPCIHost;

	IOLock *messageLock;
	OSArray *messageNumbers;
	unsigned offered, enabled, held;
	bool inUse[1 + PIE_PCI_MESSAGES];
	uint32_t numbers[PIE_PCI_MESSAGES];
	uint64_t messageAddress;
	uint32_t messageData;
	bool hasPin;

	bool barMemory(unsigned bar, uint64_t *address, uint64_t *length);
	static vm_offset_t mapRange(uint64_t address, uint64_t length, bool combineWrites);
	bool offerMessages(void);
	bool writeTable(uint8_t cap, unsigned count);
	bool writeMessage(uint8_t cap, unsigned count);
	void messagesOff(uint8_t capID);
	bool sourceIsOff(int source);

public:
	PIEPCIHost *host;
	uint32_t location;
	struct {
		uint64_t address, size;
	} highMemory[PIE_PCI_BARS];

	uint32_t configRead32(uint16_t offset);
	void configWrite32(uint16_t offset, uint32_t value);
	uint16_t configRead16(uint16_t offset);
	void configWrite16(uint16_t offset, uint16_t value);
	uint8_t findCapability(uint8_t capID);
	int barIndex(unsigned bar);
	uint64_t dmaMask(void);
	vm_offset_t mapMemory(unsigned bar, bool combineWrites, uint64_t *size);
	static void unmapMemory(vm_offset_t address, uint64_t size);
	int enableMessages(unsigned count);
	void disableMessages(void);

	virtual IOReturn getInterruptType(int source, int *interruptType) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerInterrupt(int source, OSObject *target, IOInterruptAction handler,
	    void *refCon = NULL) APPLE_KEXT_OVERRIDE;
	virtual IOReturn unregisterInterrupt(int source) APPLE_KEXT_OVERRIDE;
	virtual IOReturn enableInterrupt(int source) APPLE_KEXT_OVERRIDE;
	virtual IOReturn disableInterrupt(int source) APPLE_KEXT_OVERRIDE;
	virtual IOReturn causeInterrupt(int source) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#endif
