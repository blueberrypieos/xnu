/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOKitKeys.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <mach/mach_time.h>

#include "../rpi/RPiPlatform.h"
#include "../sdmmc/PIESDCard.h"
#include "H700SoC.h"

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wzero-as-null-pointer-constant"
#pragma clang diagnostic ignored "-Wshadow-field"
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#pragma clang diagnostic pop

enum {
	SM_GCTRL = 0x00, SM_CLK = 0x04, SM_TIMEOUT = 0x08, SM_WIDTH = 0x0c,
	SM_BLKSZ = 0x10, SM_BYTES = 0x14, SM_CMD = 0x18, SM_ARG = 0x1c,
	SM_RESP = 0x20, SM_IMASK = 0x30, SM_RINT = 0x38, SM_STATUS = 0x3c,
	SM_NTSR = 0x5c, SM_DMA = 0x80, SM_IDST = 0x88, SM_IDIE = 0x8c,
	SM_THRESHOLD = 0x100, SM_SAMPLE = 0x144, SM_FIFO = 0x200,
	GCTRL_RESET = 7, GCTRL_FIFO_RESET = 2, GCTRL_AHB = 1U << 31,
	CLK_ENABLE = 1U << 16,
	CMD_START = 1U << 31, CMD_CLOCK = 1U << 21, CMD_INIT = 1U << 15, CMD_STOP_ABORT = 1U << 14,
	CMD_WAIT = 1U << 13, CMD_AUTO_STOP = 1U << 12, CMD_WRITE = 1U << 10,
	CMD_DATA = 1U << 9, CMD_CRC = 1U << 8, CMD_LONG = 1U << 7, CMD_RESP = 1U << 6,
	INT_DONE = 1U << 2, INT_DATA_DONE = 1U << 3, INT_AUTO_DONE = 1U << 14,
	INT_RESP_TIMEOUT = 1U << 8, INT_ERRORS = 0xbfc2,
	STATUS_EMPTY = 1U << 2, STATUS_FULL = 1U << 3, STATUS_BUSY = 1U << 9,
	R1_ERRORS = 0xfdf98008U, R1_OUT_OF_RANGE = 1U << 31, R1_READY = 1U << 8, R1_STATE = 0xfU << 9,
	R1_TRANSFER = 4U << 9,
	CCU_MMC0 = 0x830, CCU_MMC_BGR = 0x84c,
	PIO_STRIDE = 0x24, PIO_DATA = 0x10, PIO_PULL = 0x1c,
	HOSC_HZ = 24000000, TRANSFER_MS = 5000, CLEANUP_MS = 1000,
};

class H700MMC : public PIESDCard
{
	OSDeclareDefaultStructors(H700MMC);

	IOMemoryMap *regsMap, *ccuMap, *pioMap;
	IOBufferMemoryDescriptor *bounceMem;
	volatile uint32_t *regs, *ccu, *pio;
	uint32_t cdBank, cdPin, cdFlags;
	bool dead;

	uint32_t rd(uint32_t off) { return regs[off / 4]; }
	void wr(uint32_t off, uint32_t value) { regs[off / 4] = value; }
	bool present(void);
	bool waitClear(uint32_t off, uint32_t mask, uint32_t ms);
	bool clockUpdate(void);
	IOReturn controlCommand(uint32_t index, uint32_t arg, uint32_t flags, uint32_t *status);
	bool resetHost(void);
	void abortTransfer(void);
	IOReturn execute(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4],
	    void *data, uint32_t bytes, uint32_t blocks, bool write);
	IOReturn refuse(const char *why, uint32_t index, IOReturn ret);
	bool setupDT(IOService *provider);

protected:
	virtual bool sdPowerUp(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdSetClock(uint32_t hz) APPLE_KEXT_OVERRIDE;
	virtual void sdSetBusWidth4(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdHighSpeedTiming(bool on) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdCommand(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4]) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdReadSmall(uint32_t index, uint32_t arg, uint8_t *data, uint32_t bytes) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdTransfer(uint32_t index, uint32_t arg, uint32_t count, bool write) APPLE_KEXT_OVERRIDE;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#define super PIESDCard
OSDefineMetaClassAndStructors(H700MMC, PIESDCard);

static uint32_t
phandle(IORegistryEntry *node)
{
	OSData *p = OSDynamicCast(OSData, node->getProperty("AAPL,phandle"));
	return p != NULL && p->getLength() == 4 ? *(const uint32_t *)p->getBytesNoCopy() : 0;
}

static IOMemoryMap *
mapNode(IORegistryEntry *node)
{
	IORegistryEntry *parent = node->copyParentEntry(gIODTPlane);
	OSObject *property = node->copyProperty("reg");
	OSData *reg = OSDynamicCast(OSData, property);
	UInt32 sizeCells = 0, addressCells = 0;
	IOPhysicalAddress pa = 0;
	IOPhysicalLength length = 0;
	IOMemoryMap *map = NULL;
	if (parent != NULL) {
		IODTGetCellCounts(parent, &sizeCells, &addressCells);
	}
	if (parent != NULL && reg != NULL && addressCells != 0 && sizeCells != 0 &&
	    reg->getLength() >= 4 * (sizeCells + addressCells) &&
	    IODTResolveAddressCell(parent, (UInt32 *)(uintptr_t)reg->getBytesNoCopy(), &pa, &length)) {
		IODeviceMemory *range = IODeviceMemory::withRange(pa, length);
		map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(range);
	}
	OSSafeReleaseNULL(property);
	OSSafeReleaseNULL(parent);
	return map;
}

bool
H700MMC::setupDT(IOService *provider)
{
	OSData *cd = OSDynamicCast(OSData, provider->getProperty("cd-gpios"));
	OSData *clocks = OSDynamicCast(OSData, provider->getProperty("clocks"));
	OSData *resets = OSDynamicCast(OSData, provider->getProperty("resets"));
	OSData *width = OSDynamicCast(OSData, provider->getProperty("bus-width"));
	if (cd == NULL || cd->getLength() != 16 || clocks == NULL || clocks->getLength() != 16 ||
	    resets == NULL || resets->getLength() != 8 || width == NULL || width->getLength() != 4 ||
	    OSSwapBigToHostInt32(*(const uint32_t *)width->getBytesNoCopy()) != 4) {
		IOLog("H700: MMC refuses DT wiring\n");
		return false;
	}
	const uint32_t *gpio = (const uint32_t *)cd->getBytesNoCopy();
	const uint32_t *clk = (const uint32_t *)clocks->getBytesNoCopy();
	const uint32_t *rst = (const uint32_t *)resets->getBytesNoCopy();
	cdBank = OSSwapBigToHostInt32(gpio[1]);
	cdPin = OSSwapBigToHostInt32(gpio[2]);
	cdFlags = OSSwapBigToHostInt32(gpio[3]);
	if (cdBank != 5 || cdPin != 6 || cdFlags != 1 ||
	    OSSwapBigToHostInt32(clk[1]) != 63 || OSSwapBigToHostInt32(clk[3]) != 60 ||
	    OSSwapBigToHostInt32(rst[1]) != 14) {
		IOLog("H700: MMC refuses pin or clock IDs\n");
		return false;
	}
	for (unsigned attempt = 0; attempt < 2 && (ccuMap == NULL || pioMap == NULL); attempt++) {
		OSArray *nodes = RPiDTFindCompatible("allwinner,sun50i-h616-ccu");
		IORegistryEntry *node = nodes != NULL ? OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
		if (ccuMap == NULL && node != NULL && phandle(node) == OSSwapBigToHostInt32(clk[0]) &&
		    phandle(node) == OSSwapBigToHostInt32(clk[2]) && phandle(node) == OSSwapBigToHostInt32(rst[0])) {
			ccuMap = mapNode(node);
		}
		OSSafeReleaseNULL(nodes);
		nodes = RPiDTFindCompatible("allwinner,sun50i-h616-pinctrl");
		node = nodes != NULL ? OSDynamicCast(IORegistryEntry, nodes->getObject(0)) : NULL;
		if (pioMap == NULL && node != NULL && phandle(node) == OSSwapBigToHostInt32(gpio[0])) {
			pioMap = mapNode(node);
			if (pioMap != NULL) {
				RPiReserveGPIOLine(node, cdBank * 32 + cdPin, "H700MMC");
			}
		}
		OSSafeReleaseNULL(nodes);
	}
	if (ccuMap == NULL || pioMap == NULL || ccuMap->getPhysicalAddress() != 0x03001000 ||
	    ccuMap->getLength() < 0x850 || pioMap->getPhysicalAddress() != 0x0300b000 || pioMap->getLength() < 0x100) {
		IOLog("H700: MMC refuses CCU or PIO map\n");
		return false;
	}
	ccu = (volatile uint32_t *)ccuMap->getVirtualAddress();
	pio = (volatile uint32_t *)pioMap->getVirtualAddress();
	uint32_t bank = cdBank * PIO_STRIDE;
	if ((pio[bank / 4] & 0xffffff) != 0x222222) {
		IOLog("H700: MMC refuses unconfigured PF0-PF5\n");
		IOLog("H700: PF config %08x data %08x\n", pio[bank / 4], pio[(bank + PIO_DATA) / 4]);
		return false;
	}
	uint32_t shift = cdPin * 2;
	return pie_sunxi_update(PIE_SUNXI_PIO, bank, 0xfU << (cdPin * 4), 0) == kIOReturnSuccess &&
	       pie_sunxi_update(PIE_SUNXI_PIO, bank + PIO_PULL, 3U << shift, 1U << shift) == kIOReturnSuccess;
}

bool
H700MMC::present(void)
{
	bool level = (pio[(cdBank * PIO_STRIDE + PIO_DATA) / 4] & (1U << cdPin)) != 0;
	return level != ((cdFlags & 1) != 0);
}

bool
H700MMC::waitClear(uint32_t off, uint32_t mask, uint32_t ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
	while (rd(off) & mask) {
		if (mach_absolute_time() >= deadline) {
			return (rd(off) & mask) == 0;
		}
		IODelay(10);
	}
	return true;
}

IOReturn
H700MMC::refuse(const char *why, uint32_t index, IOReturn ret)
{
	IOLog("H700: MMC CMD%u %s\n", index, why);
	IOLog("H700: cmd %08x irq %08x status %08x\n", rd(SM_CMD), rd(SM_RINT), rd(SM_STATUS));
	return ret;
}

bool
H700MMC::clockUpdate(void)
{
	wr(SM_CMD, CMD_START | CMD_CLOCK | CMD_WAIT);
	if (!waitClear(SM_CMD, CMD_START, 100) || (rd(SM_RINT) & (1U << 12))) {
		(void)refuse("clock update failed", 0, kIOReturnTimeout);
		dead = true;
		return false;
	}
	wr(SM_RINT, ~0U);
	return true;
}

bool
H700MMC::sdPowerUp(void)
{
	if (dead || !present()) {
		IOLog("H700: MMC refuses absent or failed card\n");
		return false;
	}
	if (pie_sunxi_update(PIE_SUNXI_CCU, CCU_MMC_BGR, 0x10001, 0x10001) != kIOReturnSuccess) { return false; }
	IODelay(10);
	if ((ccu[CCU_MMC_BGR / 4] & 0x10001) != 0x10001) {
		IOLog("H700: MMC bus gate or reset refused\n");
		return false;
	}
	wr(SM_DMA, 0);
	wr(SM_IDIE, 0);
	wr(SM_GCTRL, GCTRL_RESET);
	if (!waitClear(SM_GCTRL, GCTRL_RESET, 100)) {
		IOLog("H700: MMC reset timed out\n");
		dead = true;
		return false;
	}
	wr(SM_GCTRL, GCTRL_AHB);
	wr(SM_IMASK, 0);
	wr(SM_RINT, ~0U);
	wr(SM_IDST, ~0U);
	wr(SM_TIMEOUT, ~0U);
	wr(SM_WIDTH, 0);
	wr(SM_THRESHOLD, (512U << 16) | 5U);
	return true;
}

bool
H700MMC::sdSetClock(uint32_t hz)
{
	if (dead || hz == 0 || !waitClear(SM_STATUS, STATUS_BUSY, 2000)) {
		IOLog("H700: MMC refuses clock change\n");
		return false;
	}
	wr(SM_CLK, rd(SM_CLK) & ~CLK_ENABLE);
	if (!clockUpdate()) {
		return false;
	}
	uint32_t rate = HOSC_HZ / 2;
	uint32_t div = (rate + hz - 1) / hz, n = 0;
	while (div > 16 && n < 3) {
		div = (div + 1) / 2;
		n++;
	}
	if (div == 0 || div > 16) {
		IOLog("H700: MMC refuses clock divider\n");
		return false;
	}
	if (pie_sunxi_update(PIE_SUNXI_CCU, CCU_MMC0, 0x8700030fU,
	    (1U << 31) | (n << 8) | (div - 1)) != kIOReturnSuccess) { return false; }
	wr(SM_NTSR, rd(SM_NTSR) | (1U << 31));
	if ((ccu[CCU_MMC0 / 4] & 0x8700030fU) != ((1U << 31) | (n << 8) | (div - 1)) ||
	    !(rd(SM_NTSR) & (1U << 31))) {
		IOLog("H700: MMC clock registers refused\n");
		dead = true;
		return false;
	}
	wr(SM_SAMPLE, 1U << 7);
	wr(SM_CLK, (rd(SM_CLK) & ~0xffU) | CLK_ENABLE);
	if (!clockUpdate()) {
		return false;
	}
	sdClockHz = rate / (1U << n) / div;
	return true;
}

void
H700MMC::sdSetBusWidth4(void)
{
	wr(SM_WIDTH, 1);
}

bool
H700MMC::sdHighSpeedTiming(bool on)
{
	return !on;
}

IOReturn
H700MMC::controlCommand(uint32_t index, uint32_t arg, uint32_t flags, uint32_t *status)
{
	if (!waitClear(SM_CMD, CMD_START, 100)) {
		return refuse("command busy", index, kIOReturnTimeout);
	}
	wr(SM_RINT, ~0U);
	wr(SM_ARG, arg);
	wr(SM_CMD, CMD_START | CMD_RESP | CMD_CRC | flags | index);
	uint64_t deadline;
	clock_interval_to_deadline(500, kMillisecondScale, &deadline);
	for (;;) {
		uint32_t irq = rd(SM_RINT);
		if (irq & INT_ERRORS) {
			return refuse("control error", index,
			    (irq & INT_RESP_TIMEOUT) ? kIOReturnTimeout : kIOReturnIOError);
		}
		if ((irq & INT_DONE) && !(rd(SM_CMD) & CMD_START)) {
			*status = rd(SM_RESP);
			wr(SM_RINT, ~0U);
			return kIOReturnSuccess;
		}
		if (mach_absolute_time() >= deadline) {
			return refuse("control timed out", index, kIOReturnTimeout);
		}
		IODelay(10);
	}
}

static uint32_t
msLeft(uint64_t end)
{
	uint64_t now = mach_absolute_time(), ns;
	if (now >= end) {
		return 0;
	}
	absolutetime_to_nanoseconds(end - now, &ns);
	return (uint32_t)(ns / 1000000) + 1;
}

bool
H700MMC::resetHost(void)
{
	uint32_t clock = rd(SM_CLK), width = rd(SM_WIDTH);
	wr(SM_GCTRL, GCTRL_AHB | GCTRL_RESET);
	if (!waitClear(SM_GCTRL, GCTRL_RESET, 100)) {
		IOLog("H700: cleanup reset timed out\n");
		return false;
	}
	wr(SM_GCTRL, GCTRL_AHB);
	wr(SM_CLK, clock);
	wr(SM_WIDTH, width);
	wr(SM_RINT, ~0U);
	return clockUpdate();
}

/*
 * After a failed data command: the FIFO is reset, then up to four rounds
 * read the card's state with CMD13. No round and no CMD12 starts after
 * 1 s. A card still sending or receiving data gets CMD12. A card still
 * programming has the rest of that second to release DAT0. A host that
 * does not take a command is reset. The card is idle once it is in its
 * transfer state with DAT0 released. The host is reset at the end. The
 * card stays in use only if it ended idle and that reset worked. The
 * failed request is not retried.
 */
void
H700MMC::abortTransfer(void)
{
	dead = true;
	wr(SM_GCTRL, GCTRL_AHB | GCTRL_FIFO_RESET);
	if (!waitClear(SM_GCTRL, GCTRL_FIFO_RESET, 100)) {
		IOLog("H700: cleanup FIFO reset timed out\n");
	}
	bool idle = false;
	uint32_t state = 0xf;
	uint64_t end;
	clock_interval_to_deadline(CLEANUP_MS, kMillisecondScale, &end);
	for (int round = 0; round < 4 && !idle && msLeft(end); round++) {
		uint32_t status = 0;
		if (controlCommand(13, sdRCA << 16, 0, &status) != kIOReturnSuccess) {
			(void)resetHost();
			continue;
		}
		state = (status & R1_STATE) >> 9;
		if (state == 5 || state == 6) {
			if (!msLeft(end)) {
				break;
			}
			if (controlCommand(12, 0, CMD_STOP_ABORT, &status) != kIOReturnSuccess) {
				(void)resetHost();
			}
		} else if (state == 7) {
			(void)waitClear(SM_STATUS, STATUS_BUSY, msLeft(end));
		} else if (state == 4) {
			idle = waitClear(SM_STATUS, STATUS_BUSY, msLeft(end));
		} else {
			break;
		}
	}
	bool host = resetHost();
	wr(SM_IMASK, 0);
	wr(SM_DMA, 0);
	wr(SM_IDIE, 0);
	wr(SM_IDST, ~0U);
	wr(SM_RINT, ~0U);
	dead = !(idle && host);
	IOLog("H700: MMC card state %u, %s\n", state, dead ? "offline" : "idle, kept");
}

IOReturn
H700MMC::execute(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4],
    void *data, uint32_t bytes, uint32_t blocks, bool write)
{
	if (dead || sdStopping()) {
		return refuse("offline", index, kIOReturnOffline);
	}
	if (!present()) {
		dead = true;
		sdPresent = false;
		return refuse("card removed", index, kIOReturnOffline);
	}
	if (!waitClear(SM_CMD, CMD_START, 100) ||
	    (index != 0 && index != 12 && index != 13 && !waitClear(SM_STATUS, STATUS_BUSY, 2000))) {
		return refuse("busy", index, kIOReturnTimeout);
	}
	uint32_t flags = CMD_START | (index & 0x3f);
	if (index == 0) {
		flags |= CMD_INIT;
	}
	if (type != kSDRespNone) {
		flags |= CMD_RESP;
	}
	if (type == kSDRespR2) {
		flags |= CMD_LONG;
	}
	if (type != kSDRespNone && type != kSDRespR3) {
		flags |= CMD_CRC;
	}
	if (bytes != 0) {
		if (data == NULL || (bytes & 3) != 0 || blocks == 0 || bytes > kSDBounceBytes) {
			return refuse("invalid transfer", index, kIOReturnBadArgument);
		}
		wr(SM_GCTRL, GCTRL_AHB | GCTRL_FIFO_RESET);
		if (!waitClear(SM_GCTRL, GCTRL_FIFO_RESET, 100)) {
			dead = true;
			return refuse("FIFO reset timed out", index, kIOReturnTimeout);
		}
		wr(SM_BLKSZ, bytes / blocks);
		wr(SM_BYTES, bytes);
		flags |= CMD_DATA | CMD_WAIT | (write ? CMD_WRITE : 0) | (blocks > 1 ? CMD_AUTO_STOP : 0);
	}
	wr(SM_RINT, ~0U);
	wr(SM_ARG, arg);
	wr(SM_CMD, flags);
	uint64_t deadline;
	clock_interval_to_deadline(bytes != 0 ? TRANSFER_MS : 500, kMillisecondScale, &deadline);
	uint32_t done = INT_DONE | (bytes != 0 ? (blocks > 1 ? INT_AUTO_DONE : INT_DATA_DONE) : 0);
	uint32_t errors = INT_ERRORS & ((flags & CMD_CRC) ? ~0U : ~(1U << 6));
	uint32_t transferred = 0;
	IOReturn ret = kIOReturnSuccess;
	const char *why = NULL;
	for (;;) {
		uint32_t irq = rd(SM_RINT);
		if (irq & errors) {
			ret = (irq & INT_RESP_TIMEOUT) ? kIOReturnTimeout : kIOReturnIOError;
			why = "controller error";
			break;
		}
		if (transferred == bytes && (irq & done) == done) {
			break;
		}
		if (mach_absolute_time() >= deadline) {
			ret = kIOReturnTimeout;
			why = "transfer timed out";
			break;
		}
		if (transferred < bytes && !(rd(SM_STATUS) & (write ? STATUS_FULL : STATUS_EMPTY))) {
			uint32_t word;
			if (write) {
				bcopy((const uint8_t *)data + transferred, &word, sizeof(word));
				wr(SM_FIFO, word);
			} else {
				word = rd(SM_FIFO);
				bcopy(&word, (uint8_t *)data + transferred, sizeof(word));
			}
			transferred += sizeof(word);
		} else {
			IODelay(1);
		}
	}
	if (ret == kIOReturnSuccess && (write || type == kSDRespR1b) &&
	    !waitClear(SM_STATUS, STATUS_BUSY, 2000)) {
		ret = kIOReturnTimeout;
		why = "DAT0 timed out";
	}
	uint32_t errorBits = blocks > 1 ? R1_ERRORS & ~R1_OUT_OF_RANGE : R1_ERRORS;
	if (ret == kIOReturnSuccess && bytes != 0 && (rd(SM_RESP) & errorBits)) {
		ret = kIOReturnIOError;
		why = "card status error";
		IOLog("H700: card status %08x\n", rd(SM_RESP));
	}
	if (ret == kIOReturnSuccess && resp != NULL) {
		for (unsigned i = 0; i < 4; i++) {
			resp[i] = type == kSDRespR2 || i == 0 ? rd(SM_RESP + 4 * i) : 0;
		}
	}
	if (ret == kIOReturnSuccess && write) {
		uint32_t status = 0;
		ret = controlCommand(13, sdRCA << 16, 0, &status);
		if (ret != kIOReturnSuccess) {
			why = "write status failed";
		} else if ((status & errorBits) || !(status & R1_READY) || (status & R1_STATE) != R1_TRANSFER) {
			ret = kIOReturnIOError;
			why = "write status refused";
			IOLog("H700: write status %08x\n", status);
		}
	}
	if (ret != kIOReturnSuccess) {
		(void)refuse(why, index, ret);
		if (bytes != 0) {
			abortTransfer();
		}
	}
	wr(SM_RINT, ~0U);
	return ret;
}

IOReturn
H700MMC::sdCommand(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4])
{
	return execute(index, arg, type, resp, NULL, 0, 0, false);
}

IOReturn
H700MMC::sdReadSmall(uint32_t index, uint32_t arg, uint8_t *data, uint32_t bytes)
{
	return execute(index, arg, kSDRespR1, NULL, data, bytes, 1, false);
}

IOReturn
H700MMC::sdTransfer(uint32_t index, uint32_t arg, uint32_t count, bool write)
{
	if (count == 0 || count > kSDMaxBlocks) {
		return refuse("invalid block count", index, kIOReturnBadArgument);
	}
	return execute(index, arg, kSDRespR1, NULL, sdBounce, count * kSDBlockSize, count, write);
}

bool
H700MMC::start(IOService *provider)
{
	if (!super::start(provider)) {
		IOLog("H700: MMC superclass refused\n");
		return false;
	}
	regsMap = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (regsMap == NULL || regsMap->getPhysicalAddress() != 0x04020000 || regsMap->getLength() < 0x204 ||
	    provider->getProperty("non-removable") != NULL) {
		IOLog("H700: MMC refuses controller outside TF1\n");
		return false;
	}
	regs = (volatile uint32_t *)regsMap->getVirtualAddress();
	if (!setupDT(provider)) {
		return false;
	}
	bounceMem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, kSDBounceBytes, 4);
	sdBounce = bounceMem != NULL ? (uint32_t *)bounceMem->getBytesNoCopy() : NULL;
	if (!sdStart()) {
		IOLog("H700: MMC card identification failed\n");
		(void)sdSetupStopped();
		return false;
	}
	IOLockLock(sdLock);
	IOReturn ret = sdTransferBlocks(0, 1, false);
	IOLockUnlock(sdLock);
	if (ret != kIOReturnSuccess) {
		IOLog("H700: MMC refuses unreadable block zero\n");
		return false;
	}
	if (sdSetupStopped()) {
		IOLog("H700: MMC stopped before publication\n");
		return false;
	}
	IOLog("H700MMC: %s %s, %u kHz PIO\n", sdVendor, sdProduct, sdClockHz / 1000);
	sdPublish(kIOPropertyInternalKey);
	return true;
}

void
H700MMC::free(void)
{
	OSSafeReleaseNULL(bounceMem);
	OSSafeReleaseNULL(pioMap);
	OSSafeReleaseNULL(ccuMap);
	OSSafeReleaseNULL(regsMap);
	super::free();
}
