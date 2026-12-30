/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <libkern/OSByteOrder.h>
#include <sys/errno.h>

#include "PIESerialBus.h"

OSDefineMetaClassAndAbstractStructors(PIEI2CController, IOService);
OSDefineMetaClassAndAbstractStructors(PIESPIController, IOService);

unsigned
PIEI2CController::maxBytes(void)
{
	return PIE_I2C_MAX_BYTES;
}

unsigned
PIESPIController::maxBytes(void)
{
	return PIE_SPI_MAX_BYTES;
}

/* pieboot keeps the reg of a node whose addresses are not the CPU's as fdt,reg. */
bool
PIESerialBusAddress(IOService *device, uint32_t *address)
{
	OSData *reg = OSDynamicCast(OSData, device->getProperty("fdt,reg"));
	if (reg == NULL || reg->getLength() < sizeof(uint32_t)) {
		return false;
	}
	*address = OSReadBigInt32(reg->getBytesNoCopy(), 0);
	return true;
}

template <class Controller> static Controller *
controllerOf(void *d, IOService **device)
{
	*device = OSDynamicCast(IOService, (OSObject *)d);
	return *device != NULL ? OSDynamicCast(Controller, (*device)->getProvider()) : NULL;
}

#pragma mark <pie/i2c.h>

int
pie_i2c_transfer(struct pie_i2c_device *d, const void *tx, unsigned int tx_length, void *rx, unsigned int rx_length)
{
	IOService *device;
	PIEI2CController *bus = controllerOf<PIEI2CController>(d, &device);
	if (bus == NULL) {
		return ENODEV;
	}
	if ((tx_length == 0 && rx_length == 0) || (tx_length != 0 && tx == NULL) || (rx_length != 0 && rx == NULL)) {
		return EINVAL;
	}
	unsigned most = bus->maxBytes();
	if (tx_length > most || rx_length > most) {
		return EMSGSIZE;
	}
	return bus->transfer(device, tx, tx_length, rx, rx_length);
}

unsigned int
pie_i2c_max_bytes(struct pie_i2c_device *d)
{
	IOService *device;
	PIEI2CController *bus = controllerOf<PIEI2CController>(d, &device);
	return bus != NULL ? bus->maxBytes() : 0;
}

#pragma mark <pie/spi.h>

int
pie_spi_transfer(struct pie_spi_device *d, const void *tx, void *rx, unsigned int words, unsigned int bits)
{
	IOService *device;
	PIESPIController *bus = controllerOf<PIESPIController>(d, &device);
	if (bus == NULL) {
		return ENODEV;
	}
	if ((bits != 8 && bits != 16 && bits != 32) || words == 0 || (tx == NULL && rx == NULL)) {
		return EINVAL;
	}
	if (words > bus->maxBytes() / (bits / 8)) {
		return EMSGSIZE;
	}
	return bus->transfer(device, tx, rx, words, bits);
}

unsigned int
pie_spi_max_bytes(struct pie_spi_device *d)
{
	IOService *device;
	PIESPIController *bus = controllerOf<PIESPIController>(d, &device);
	return bus != NULL ? bus->maxBytes() : 0;
}
