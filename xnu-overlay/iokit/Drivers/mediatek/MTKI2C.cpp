/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <sys/errno.h>

#include "../rpi/RPiPlatform.h"
#include "MTKBus.h"
#include "MTKI2CCore.h"
#include "MTKPins.h"

class MTKI2C : public PIEI2CController
{
	OSDeclareDefaultStructors(MTKI2C);

	struct Registers : MTKBus {
		uint8_t *out, *in;
		uint64_t outAddress, inAddress;
	} regs;
	IOBufferMemoryDescriptor *buffers;
	bool prepared, failed;
	MTKI2CCore<Registers> core{regs};

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual int transfer(IOService *device, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes)
	    APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(MTKI2C, PIEI2CController);

bool
MTKI2C::start(IOService *provider)
{
	const MTKRange blocks[kMTKI2CBlocks] = {
		{ 0x11F30000, 0x1000 }, { 0x11300900, 0x80 }, { 0x11F32000, 0x1000 },
		{ 0x10000000, 0x1000 }, { 0x11036000, 0x1000 },
	};
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL || memory->getPhysicalAddress() != blocks[0].base || !PIEI2CController::start(provider)) {
		return false;
	}
	uint32_t speed;
	if (!MTKCells(provider, "clock-frequency", &speed, 1) || speed != 400000 ||
	    memory->getLength() < blocks[0].size || !regs.init(blocks, kMTKI2CBlocks)) {
		IOLog("MTKI2C: cannot use bus at 400 kHz\n");
		return false;
	}
	buffers = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapInhibitCache, 2 * I2C_MAX, 0xFFFFC000ULL);
	if (buffers == NULL || buffers->prepare() != kIOReturnSuccess) {
		IOLog("MTKI2C: no DMA buffer\n");
		return false;
	}
	prepared = true;
	IOByteCount length = 0;
	regs.outAddress = buffers->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
	regs.out = (uint8_t *)buffers->getBytesNoCopy();
	if (regs.out == NULL || regs.outAddress == 0 || length < 2 * I2C_MAX) {
		IOLog("MTKI2C: no contiguous DMA buffer\n");
		return false;
	}
	regs.inAddress = regs.outAddress + I2C_MAX;
	regs.in = regs.out + I2C_MAX;
	MTKClocks clocks;
	const char *problem = core.setUp(clocks);
	if (problem != NULL) {
		IOLog("MTKI2C: %s%s\n", problem, clocks.notice());
		return false;
	}
	regs.listen(this, provider, I2C_STATUS, I2C_ALL, true);
	registerService();
	RPiPublishDTChildren(this, provider);
	return true;
}

int
MTKI2C::transfer(IOService *device, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes)
{
	uint32_t address;
	if (!PIESerialBusAddress(device, &address) || (address != 0x2C && address != 0x38)) {
		return ENODEV;
	}
	if (!regs.acquire()) {
		IOLog("MTKI2C: bus busy\n");
		return ETIMEDOUT;
	}
	int result = core.transfer((uint8_t)address, tx, txBytes, rx, rxBytes);
	if (result != I2C_OK && !failed) {
		IOLog("MTKI2C: %02x %s\n", address, result == I2C_ERR_TIMEOUT ? "timeout" :
		    result == I2C_ERR_NO_ANSWER ? "no answer" : "transfer failed");
	}
	failed = result != I2C_OK;
	IOLockUnlock(regs.lock);
	switch (result) {
	case I2C_OK: return 0;
	case I2C_ERR_NO_ANSWER: return ENXIO;
	case I2C_ERR_TIMEOUT: return ETIMEDOUT;
	case I2C_ERR_ARGUMENT: return EINVAL;
	default: return EIO;
	}
}

void
MTKI2C::free()
{
	regs.release();
	if (!core.dmaStuck()) {
		if (prepared) {
			buffers->complete();
		}
		OSSafeReleaseNULL(buffers);
	}
	PIEI2CController::free();
}
