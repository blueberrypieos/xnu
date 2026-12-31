/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_SPI_H
#define _IOKIT_MTK_SPI_H

#include "MTKBus.h"
#include "MTKSPICore.h"

class MTKSPI : public PIESPIController
{
	OSDeclareDefaultStructors(MTKSPI);

	struct Registers : MTKBus {
		uint64_t now()
		{
			uint64_t ns;
			absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
			return ns / 1000;
		}
	} regs;
	MTKSPICore<Registers> core{regs};
	IOService *ec;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual int transfer(IOService *device, const void *tx, void *rx, unsigned words, unsigned bits)
	    APPLE_KEXT_OVERRIDE;
	virtual unsigned maxBytes() APPLE_KEXT_OVERRIDE { return SPI_FIFO_BYTES; }

	bool prepare(IOService *device);
	int command(uint16_t number, uint8_t version, const void *out, uint32_t outLength,
	    void *in, uint32_t inMax, uint32_t *got);
};

#endif
