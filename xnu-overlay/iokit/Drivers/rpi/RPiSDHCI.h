/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_RPI_RPISDHCI_H
#define _IOKIT_RPI_RPISDHCI_H

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>

#include "../sdmmc/PIESDCard.h"
#include "RPiSDHCIRegs.h"

/*
 * An SD card behind a standard SD host controller. Where a SoC wraps the
 * controller in clocks and supplies of its own, a subclass has them:
 *
 * hostSetUp runs once, with the registers mapped and not yet read, and
 * makes them answer. If it returns false, there is no card.
 * sdPowerUp resets the controller. sdSetClock sets the card's clock, and
 * sdClockHz to what it is. Both are PIESDCard's.
 * dmaMask has the bits of the physical addresses that the controller
 * reaches, at most 32 bits, or is 0 if it cannot reach memory. It is asked
 * for after hostSetUp.
 * hostPowerCycle runs when the card did not start. It returns true if the
 * card lost its power and has it again: the card is then tried once more.
 * It signals at 3.3 V then, so the hook clears HC2_SIGNAL_1V8, which
 * sdPowerUp keeps.
 */
class RPiSDHCI : public PIESDCard
{
	OSDeclareDefaultStructors(RPiSDHCI);

	IOMemoryMap *regsMap;

protected:
	volatile uint32_t *regs;

private:
	IOBufferMemoryDescriptor *bounceMem;
	IOBufferMemoryDescriptor *descMem;
	uint32_t bounceBus, descBus;
	enum { DMA_NONE, DMA_SDMA, DMA_ADMA2 } dma;
	IOWorkLoop *workLoop;
	IOFilterInterruptEventSource *intSource;
	IOLock *waitLock;
	bool irqFired;
	bool useIRQ;
	uint32_t caps;
	uint32_t baseClock;
	bool slowWrites;
	uint32_t cardErrors;

protected:
	uint32_t rd(uint32_t off) { return regs[off / 4]; }
	void
	wr(uint32_t off, uint32_t v)
	{
		regs[off / 4] = v;
		if (slowWrites && sdClockHz <= kSDClockInitHz) {
			IODelay(10);
		}
	}

	bool waitFor(uint32_t off, uint32_t mask, uint32_t want, uint32_t usec);
	void resetLines(uint32_t which);

private:
	uint32_t waitStatus(uint32_t mask, uint32_t usec);
	void failed(uint32_t status, uint32_t lines);
	IOReturn command(uint32_t index, uint32_t arg, uint32_t flags, uint32_t xfer, uint32_t resp[4]);
	IOReturn transferPIO(uint32_t index, uint32_t arg, uint32_t count, bool write);
	IOReturn transferDMA(uint32_t index, uint32_t arg, uint32_t count, bool write);
	uint32_t cardState(void);
	uint32_t pollProgramming(void);
	bool recover(void);
	bool dmaSameAs(const uint8_t *reference, const char *what);
	void setUpDMA(IOService *provider, const uint8_t *reference, uint32_t mode);
	void setUpInterrupt(IOService *provider);
	bool interruptFilter(IOFilterInterruptEventSource *src);
	void interruptOccurred(IOInterruptEventSource *src, int count);

protected:
	virtual bool hostSetUp(IOService *provider);
	virtual bool hostPowerCycle(void);
	virtual uint64_t dmaMask(void);

	virtual bool sdPowerUp(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdSetClock(uint32_t hz) APPLE_KEXT_OVERRIDE;
	virtual void sdSetBusWidth4(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdHighSpeedTiming(bool on) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdCommand(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4]) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdReadSmall(uint32_t index, uint32_t arg, uint8_t *data, uint32_t bytes) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdTransfer(uint32_t index, uint32_t arg, uint32_t count, bool write) APPLE_KEXT_OVERRIDE;

public:
	int setDMAMode(uint32_t mode);
	uint32_t dmaMode(void) const { return dma == DMA_ADMA2 ? 1 : dma == DMA_SDMA ? 2 : 0; }

	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#endif
