/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_PIE_SERIALBUS_H
#define _IOKIT_PIE_SERIALBUS_H

#include <IOKit/IOService.h>

#include "../../pie/i2c.h"
#include "../../pie/spi.h"

/*
 * The bases of the drivers of I2C and SPI controllers, which other drivers
 * reach through <pie/i2c.h> and <pie/spi.h>. A controller's driver publishes
 * the children of its device tree node with RPiPublishDTChildren(). device
 * is one of these nubs.
 *
 * The arguments of transfer are checked before the call: the lengths are at
 * most maxBytes(). It returns 0 or an errno as in the headers, may sleep,
 * and lets one transfer at a time onto the bus.
 */
class PIEI2CController : public IOService
{
	OSDeclareAbstractStructors(PIEI2CController);

public:
	virtual int transfer(IOService *device, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes) = 0;
	virtual unsigned maxBytes(void);
};

class PIESPIController : public IOService
{
	OSDeclareAbstractStructors(PIESPIController);

public:
	virtual int transfer(IOService *device, const void *tx, void *rx, unsigned words, unsigned bits) = 0;
	virtual unsigned maxBytes(void);
};

/* The address or the chip select of a nub, from its reg; false if it has none. */
bool PIESerialBusAddress(IOService *device, uint32_t *address);

#endif
