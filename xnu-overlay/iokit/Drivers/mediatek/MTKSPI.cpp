/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <sys/errno.h>

#include "../rpi/RPiPlatform.h"
#include "CrosECCore.h"
#include "MTKPins.h"
#include "MTKSPI.h"

OSDefineMetaClassAndStructors(MTKSPI, PIESPIController);

bool
MTKSPI::start(IOService *provider)
{
	const MTKRange blocks[kMTKSPIBlocks] = {
		{ 0x11010800, 0x100 }, { 0x10000000, 0x1000 }, { 0x11036000, 0x1000 },
	};
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL || memory->getPhysicalAddress() != blocks[0].base || !PIESPIController::start(provider)) {
		return false;
	}
	if (memory->getLength() < blocks[0].size || !regs.init(blocks, kMTKSPIBlocks)) {
		IOLog("MTKSPI: no registers or locks\n");
		return false;
	}
	registerService();
	RPiPublishDTChildren(this, provider);
	return true;
}

bool
MTKSPI::prepare(IOService *device)
{
	uint32_t speed, select;
	if (device->getProvider() != this || !IODTMatchNubWithKeys(device, "'google,cros-ec-spi'") ||
	    !PIESerialBusAddress(device, &select) || select != 0 || device->getProperty("spi-cpol") ||
	    device->getProperty("spi-cpha") || !MTKCells(device, "spi-max-frequency", &speed, 1) || !regs.acquire()) {
		IOLog("MTKSPI: cannot select EC\n");
		return false;
	}
	MTKClocks clocks;
	const char *problem = ec != NULL ? "EC already selected" : core.setUp(speed, clocks);
	if (problem == NULL) {
		regs.listen(this, getProvider(), SPI_STATUS0, SPI_FINISHED | SPI_PAUSED, false);
		static const uint8_t hello[] = { 0x10, 0x20, 0x30, 0x40 };
		for (unsigned i = 0; i < 3; i++) {
			if (i != 0) {
				IOSleep(20);
			}
			uint32_t answer = 0, got = 0;
			int result = CrosECCommand(core, EC_HELLO, 0, hello, sizeof(hello), &answer, sizeof(answer), &got);
			if (result == EC_OK && got == sizeof(answer) && answer == 0x40302010 + EC_HELLO_ADDS) {
				ec = device;
				break;
			}
		}
		if (ec == NULL) {
			regs.stopListening();
			problem = "EC hello failed";
		}
	}
	if (problem != NULL) {
		IOLog("MTKSPI: %s%s\n", problem, clocks.notice());
	}
	IOLockUnlock(regs.lock);
	return problem == NULL;
}

int
MTKSPI::command(uint16_t number, uint8_t version, const void *out, uint32_t outLength,
    void *in, uint32_t inMax, uint32_t *got)
{
	*got = 0;
	if (!regs.acquire()) {
		return EC_BUS_ERROR;
	}
	int result = ec == NULL ? EC_BUS_ERROR :
	    CrosECCommand(core, number, version, out, outLength, in, inMax, got);
	IOLockUnlock(regs.lock);
	return result;
}

int
MTKSPI::transfer(IOService *device, const void *tx, void *rx, unsigned words, unsigned bits)
{
	if (tx == NULL || (bits != 8 && bits != 16 && bits != 32) || words > SPI_FIFO_BYTES / (bits / 8)) {
		return EINVAL;
	}
	uint8_t data[SPI_FIFO_BYTES];
	unsigned bytes = words * (bits / 8), reverse = bits / 8 - 1;
	for (unsigned i = 0; i < bytes; i++) {
		data[i] = ((const uint8_t *)tx)[i ^ reverse];
	}
	if (!CrosECRequestAllowed(data, bytes)) {
		return EINVAL;
	}
	if (!regs.acquire()) {
		return ETIMEDOUT;
	}
	int result = ENODEV;
	if (ec == device) {
		core.delay(ECP_RECOVERY_US);
		core.begin();
		result = core.exchange(data, data, bytes) ? 0 : ETIMEDOUT;
		core.end();
	}
	IOLockUnlock(regs.lock);
	if (result == 0 && rx != NULL) {
		for (unsigned i = 0; i < bytes; i++) {
			((uint8_t *)rx)[i ^ reverse] = data[i];
		}
	}
	return result;
}

void
MTKSPI::free()
{
	regs.release();
	PIESPIController::free();
}
