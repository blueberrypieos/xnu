/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_ALLWINNER_H700TWI_H_
#define _IOKIT_ALLWINNER_H700TWI_H_

#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>

/*
 * R_I2C at 100 kHz. Register transfers accept a 7-bit address and 1..32
 * bytes. Call from thread context. Bus-lock acquisition has a 20 ms limit;
 * each hardware transfer has a total deadline. After an error the
 * controller is reset and the bus freed before the lock is released.
 * A failed reset returns NotReady. Later calls must reset successfully
 * before transferring.
 * Published children keep their address in pieboot,bus-reg.
 */
class H700TWI : public IOService
{
	OSDeclareDefaultStructors(H700TWI);

	IOMemoryMap *fMap;
	IOLock *fLock;
	bool fStopping;
	bool fReady;

	uint32_t rd(unsigned off);
	void wr(unsigned off, uint32_t value);
	uint32_t lines(void);
	void drive(uint32_t value);
	bool recover(void);
	bool reset(void);
	bool idle(uint64_t deadline);
	IOReturn step(uint32_t flags, uint8_t expected, uint64_t deadline);
	IOReturn send(uint8_t value, uint8_t expected, uint64_t deadline);
	IOReturn transfer(uint8_t address, uint8_t reg, uint8_t *data, uint32_t length, bool read);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	IOReturn readRegisters(uint8_t address, uint8_t reg, uint8_t *data, uint32_t length);
	IOReturn writeRegisters(uint8_t address, uint8_t reg, const uint8_t *data, uint32_t length);
};

#endif
