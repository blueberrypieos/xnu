/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_ALLWINNER_H700SDIOCORE_H_
#define _IOKIT_ALLWINNER_H700SDIOCORE_H_

#include <stdint.h>

struct H700SdioIO {
	void *cookie;
	uint32_t (*read)(void *, uint32_t);
	void (*write)(void *, uint32_t, uint32_t);
	uint64_t (*now)(void *);
	void (*delay)(void *, uint32_t);
	bool (*cancelled)(void *);
	void (*barrier)(void *);
};

class H700SdioCore
{
public:
	enum Register {
		Control = 0x00, Clock = 0x04, TimeoutReg = 0x08, Width = 0x0c,
		BlockSize = 0x10, ByteCount = 0x14, Command = 0x18, Argument = 0x1c,
		Response0 = 0x20, Mask = 0x30, Raw = 0x38, Status = 0x3c,
		FIFOLevel = 0x40, Timing = 0x5c, DMA = 0x80, DMABase = 0x84,
		DMAStatus = 0x88, DMAMask = 0x8c,
		Threshold = 0x100, Sample = 0x144, Fifo = 0x200,
	};
	enum Bits {
		Reset = 7, FIFOReset = 2, AHB = 1U << 31, InterruptEnable = 1U << 4,
		DMAReset = 1U << 2, DMAEnable = 1U << 5,
		IDMACReset = 1U << 0, IDMACBurst = 1U << 1, IDMACEnable = 1U << 7,
		DMATransmit = 1U << 0, DMAReceive = 1U << 1,
		DMAErrors = (1U << 2) | (1U << 4) | (1U << 5) | (1U << 9),
		DMAStatusBits = 0x337,
		DescriptorOwn = 1U << 31, DescriptorError = 1U << 30,
		DescriptorChain = 1U << 4, DescriptorFirst = 1U << 3,
		DescriptorLast = 1U << 2, DescriptorQuiet = 1U << 1,
		ClockOn = 1U << 16, MaskData0 = 1U << 31,
		Start = 1U << 31, UpdateClock = 1U << 21, Init = 1U << 15,
		Abort = 1U << 14, WaitData = 1U << 13, Write = 1U << 10,
		Data = 1U << 9, CRC = 1U << 8, Response = 1U << 6,
		CommandDone = 1U << 2, DataDone = 1U << 3, ResponseTimeout = 1U << 8,
		Errors = 0xbfc2, CardInterrupt = 1U << 16, CommandStatus = 0xffff,
		Empty = 1U << 2, Full = 1U << 3, CardBusy = 1U << 9,
		R5Errors = 0xcb00,
	};
	enum Result { Success, TimedOut, IOFailed, Invalid, Stopped };
	enum ResponseType { NoResponse, R1, R4, R5 };
	enum Stage { Validation, WaitCommand, WaitDAT0, ResetFifo, ResetDMA, WaitResponse, TransferData, Finished };
	enum {
		DMABufferSize = 512 * 511, DMAChunkSize = 32768,
		DMADescriptorCount = (DMABufferSize + DMAChunkSize - 1) / DMAChunkSize,
	};
	struct Descriptor {
		uint32_t flags, size, buffer, next;
	};
	enum DMAEvent { NoDMAEvent, DMAFallback };
	struct DMADiagnostic {
		DMAEvent event;
		Stage stage;
		uint32_t bytes, raw, status, idmac, control, descriptor;
		uint64_t elapsed;
		bool write, stopped;
	};

	/* Exclusive bus ownership is required, except for reads of Raw and writes of Mask. */
	void bind(const H700SdioIO &access)
	{
		io = access;
		lastStatus = lastDMAStatus = moved = 0;
		currentStage = Validation;
		descriptors = nullptr;
		dmaBuffer = nullptr;
		dmaStopped = false;
		dmaDisabled = dmaStopFailed = false;
		diagnostic = {};
	}
	uint32_t status(void) const { return lastStatus; }
	uint32_t dmaStatus(void) const { return lastDMAStatus; }
	uint32_t transferred(void) const { return moved; }
	bool dmaEnabled(void) const { return descriptors != nullptr && !dmaDisabled; }
	const DMADiagnostic &dmaDiagnostic(void) const { return diagnostic; }
	bool setDMA(volatile Descriptor *list, uint32_t listAddress, uint8_t *buffer, uint32_t bufferAddress)
	{
		if (descriptors != nullptr || dmaDisabled || list == nullptr || buffer == nullptr || io.barrier == nullptr ||
		    ((listAddress | bufferAddress) & 3) != 0 ||
		    (uint64_t)listAddress + sizeof(Descriptor) * DMADescriptorCount > (1ULL << 32) ||
		    (uint64_t)bufferAddress + DMABufferSize > (1ULL << 32)) { return false; }
		descriptors = list;
		descriptorAddress = listAddress;
		dmaBuffer = buffer;
		dmaAddress = bufferAddress;
		for (unsigned i = 0; i < DMADescriptorCount; i++) {
			descriptors[i].flags = 0;
			descriptors[i].size = 0;
			descriptors[i].buffer = 0;
			descriptors[i].next = 0;
		}
		barrier();
		return true;
	}

	/* Call with the bus drained or owned, while the controller clocks are on. */
	bool stopDMA(bool force = false)
	{
		dmaStopFailed = false;
		if (dmaStopped && !force) { return true; }
		dmaStopped = false;
		io.write(io.cookie, DMAMask, 0);
		io.write(io.cookie, DMA, 0);
		uint32_t control = io.read(io.cookie, Control);
		io.write(io.cookie, Control, (control & ~DMAEnable) | AHB | DMAReset | FIFOReset);
		io.write(io.cookie, DMA, IDMACReset);
		uint64_t started = now();
		for (;;) {
			uint32_t dma = io.read(io.cookie, DMA);
			uint32_t ctrl = io.read(io.cookie, Control);
			if (!(dma & (IDMACReset | IDMACEnable)) && !(ctrl & (DMAReset | FIFOReset | DMAEnable))) {
				io.write(io.cookie, DMABase, 0);
				io.write(io.cookie, DMAStatus, DMAStatusBits);
				barrier();
				dmaStopped = true;
				return true;
			}
			if (now() - started >= 100000) {
				dmaDisabled = dmaStopFailed = true;
				return false;
			}
			delay(5);
		}
	}
	Stage stage(void) const { return currentStage; }
	const char *stageName(void) const { return stageName(currentStage); }
	static const char *stageName(Stage stage)
	{
		switch (stage) {
		case WaitCommand: return "command idle";
		case WaitDAT0: return "DAT0 idle";
		case ResetFifo: return "FIFO reset";
		case ResetDMA: return "DMA reset";
		case WaitResponse: return "response";
		case TransferData: return "data";
		case Finished: return "complete";
		default: return "validation";
		}
	}

	bool initialize(void)
	{
		if (cancelled()) { return false; }
		dmaStopped = false;
		wr(DMAMask, 0);
		wr(DMA, 0);
		wr(Mask, 0);
		wr(Control, Reset);
		if (!waitClear(Control, Reset, 100000)) { return false; }
		if (!stopDMA(true)) { return false; }
		wr(Control, AHB | InterruptEnable);
		wr(Raw, CommandStatus);
		wr(TimeoutReg, ~0U);
		wr(Width, 0);
		wr(Threshold, (512U << 16) | 5);
		wr(Timing, rd(Timing) | (1U << 31));
		wr(Sample, 1U << 7);
		barrier();
		if (cancelled()) { return false; }
		return true;
	}

	bool clock(bool on)
	{
		if (cancelled()) { return false; }
		uint32_t value = on ? (uint32_t)ClockOn : 0;
		wr(Clock, MaskData0 | value);
		wr(Command, Start | UpdateClock | WaitData);
		bool ok = waitClear(Command, Start, 100000);
		if (cancelled()) { return false; }
		lastStatus = rd(Raw);
		wr(Raw, lastStatus & CommandStatus);
		wr(Clock, value);
		return ok && !(lastStatus & (1U << 12));
	}

	void width4(bool on) { wr(Width, on ? 1 : 0); }

	Result command(uint32_t index, uint32_t argument, ResponseType type, uint32_t response[4])
	{
		lastStatus = 0;
		lastDMAStatus = 0;
		moved = 0;
		currentStage = Validation;
		diagnostic.event = NoDMAEvent;
		if (index > 63 || type > R5 || (response == nullptr && type != NoResponse)) { return Invalid; }
		if (response != nullptr) { for (unsigned i = 0; i < 4; i++) { response[i] = 0; } }
		return execute(index, argument, type, response, nullptr, 0, 0, false);
	}

	Result transfer(uint32_t argument, void *buffer, uint32_t block, uint32_t count,
	    bool write, uint32_t *r5)
	{
		lastStatus = 0;
		lastDMAStatus = 0;
		moved = 0;
		currentStage = Validation;
		diagnostic.event = NoDMAEvent;
		dmaStopFailed = false;
		if (r5 == nullptr) { return Invalid; }
		*r5 = 0;
		bool blocks = (argument & (1U << 27)) != 0;
		uint32_t encoded = argument & 0x1ff;
		if (buffer == nullptr || block == 0 || block > 512 || count == 0 || count > 511 ||
		    ((argument >> 28) & 7) == 0 || ((argument >> 31) != 0) != write ||
		    (blocks ? encoded != count : (count != 1 || (encoded != 0 ? encoded : 512) != block))) {
			return Invalid;
		}
		uint32_t response[4] = {};
		uint32_t total = block * count;
		bool dma = useDMA(total);
		uint64_t started = dma ? now() : 0;
		Result ret = execute(53, argument, R5, response, (uint8_t *)buffer, block, count, write);
		*r5 = response[0];
		if (dma) {
			bool captured = ret != Success;
			if (captured) { captureDMA(total, write); }
			if (ret != Success) { dmaDisabled = true; }
			bool stopped = !dmaStopFailed && stopDMA(ret != Success);
			if (ret == Success && !stopped) {
				ret = TimedOut;
				currentStage = ResetDMA;
				captureDMA(total, write);
				captured = true;
			}
			if (cancelled()) { ret = Stopped; }
			if (ret != Success) {
				if (!captured) { captureDMA(total, write); }
				dmaDisabled = true;
				diagnostic.event = DMAFallback;
				diagnostic.elapsed = now() - started;
				diagnostic.stopped = stopped;
			} else {
				if (!write) { __builtin_memcpy(buffer, dmaBuffer, total); }
				wr(Raw, lastStatus & CommandStatus);
			}
		} else if (ret != Success && dmaStopped && !cancelled()) {
			(void)resetFIFO();
		}
		if (cancelled()) { return Stopped; }
		return ret;
	}

private:
	H700SdioIO io;
	uint32_t lastStatus;
	uint32_t lastDMAStatus;
	uint32_t moved;
	Stage currentStage;
	volatile Descriptor *descriptors;
	uint8_t *dmaBuffer;
	uint32_t descriptorAddress, dmaAddress;
	bool dmaStopped, dmaDisabled, dmaStopFailed;
	DMADiagnostic diagnostic;

	bool cancelled(void) { return io.cancelled != nullptr && io.cancelled(io.cookie); }
	Result waitFailure(void) { return cancelled() ? Stopped : TimedOut; }
	Result dmaFailure(void)
	{
		lastStatus = rd(Raw);
		return lastStatus & (ResponseTimeout | (1U << 9)) ? TimedOut : IOFailed;
	}
	uint32_t rd(uint32_t offset) { return cancelled() ? 0 : io.read(io.cookie, offset); }
	void wr(uint32_t offset, uint32_t value) { if (!cancelled()) { io.write(io.cookie, offset, value); } }
	uint64_t now(void) { return io.now(io.cookie); }
	void delay(uint32_t usec) { io.delay(io.cookie, usec); }
	void barrier(void) { if (io.barrier != nullptr) { io.barrier(io.cookie); } }
	bool useDMA(uint32_t bytes) const { return dmaEnabled() && bytes >= 64 && (bytes & 3) == 0; }
	bool resetFIFO(void)
	{
		wr(Control, rd(Control) | FIFOReset);
		if (!waitClear(Control, FIFOReset, 100000)) { dmaStopped = false; return false; }
		return true;
	}
	void captureDMA(uint32_t bytes, bool write)
	{
		diagnostic.stage = currentStage;
		diagnostic.bytes = bytes;
		diagnostic.write = write;
		diagnostic.raw = io.read(io.cookie, Raw);
		diagnostic.status = io.read(io.cookie, DMAStatus);
		diagnostic.idmac = io.read(io.cookie, DMA);
		diagnostic.control = io.read(io.cookie, Control);
		diagnostic.descriptor = descriptors[0].flags;
	}

	bool startDMA(uint8_t *buffer, uint32_t total, bool write)
	{
		currentStage = ResetDMA;
		if ((!dmaStopped && !stopDMA()) || cancelled()) { return false; }
		if (write) { __builtin_memcpy(dmaBuffer, buffer, total); }
		uint32_t n = (total + DMAChunkSize - 1) / DMAChunkSize;
		for (uint32_t i = 0, offset = 0; i < n; i++) {
			uint32_t bytes = total - offset;
			if (bytes > DMAChunkSize) { bytes = DMAChunkSize; }
			descriptors[i].flags = 0;
			descriptors[i].size = bytes;
			descriptors[i].buffer = (dmaAddress + offset) >> 2;
			descriptors[i].next = i + 1 < n ?
			    (descriptorAddress + (i + 1) * (uint32_t)sizeof(Descriptor)) >> 2 : 0;
			offset += bytes;
		}
		barrier();
		for (uint32_t i = 0; i < n; i++) {
			descriptors[i].flags = DescriptorOwn | DescriptorChain |
			    (i == 0 ? (uint32_t)DescriptorFirst : 0) |
			    (i + 1 == n ? (uint32_t)DescriptorLast : (uint32_t)DescriptorQuiet);
		}
		barrier();
		if (cancelled()) { return false; }
		dmaStopped = false;
		wr(Control, rd(Control) | DMAReset);
		if (!waitClear(Control, DMAReset, 100000)) { return false; }
		wr(DMA, IDMACBurst | IDMACEnable);
		wr(FIFOLevel, (2U << 28) | (7U << 16) | 248U);
		wr(DMABase, descriptorAddress >> 2);
		wr(Control, (rd(Control) & ~AHB) | DMAEnable);
		return !cancelled();
	}

	bool dmaProgress(uint32_t total)
	{
		while (moved < total) {
			uint32_t flags = descriptors[moved / DMAChunkSize].flags;
			if (flags & DescriptorError) { return false; }
			if (flags & DescriptorOwn) { break; }
			uint32_t bytes = total - moved;
			moved += bytes < DMAChunkSize ? bytes : DMAChunkSize;
		}
		return true;
	}

	bool waitClear(uint32_t offset, uint32_t mask, uint32_t usec)
	{
		uint64_t start = now();
		while (rd(offset) & mask) {
			if (cancelled()) { return false; }
			if (now() - start >= usec) { lastStatus = rd(Raw); return false; }
			delay(5);
		}
		return !cancelled();
	}

	Result execute(uint32_t index, uint32_t argument, ResponseType type, uint32_t response[4],
	    uint8_t *buffer, uint32_t block, uint32_t count, bool write)
	{
		moved = 0;
		lastStatus = 0;
		currentStage = WaitCommand;
		bool data = buffer != nullptr;
		bool dma = data && useDMA(block * count);
		if (!dmaStopped && !dma) { return IOFailed; }
		if (!waitClear(Command, Start, 100000)) { return waitFailure(); }
		if (data) {
			currentStage = WaitDAT0;
			if (!waitClear(Status, CardBusy, 500000)) { return waitFailure(); }
			if (!dma) {
				currentStage = ResetFifo;
				if (!resetFIFO()) { return waitFailure(); }
			}
			wr(BlockSize, block);
			wr(ByteCount, block * count);
			if (dma && !startDMA(buffer, block * count, write)) { return waitFailure(); }
		}
		wr(Raw, CommandStatus);
		uint32_t flags = Start | index;
		if (type != NoResponse) { flags |= Response; }
		if (type == R1 || type == R5) { flags |= CRC; }
		bool abort = index == 52 && (argument & (1U << 31)) &&
		    ((argument >> 28) & 7) == 0 && ((argument >> 9) & 0x1ffff) == 6;
		if (index == 0) { flags |= Init; }
		else if (abort) { flags |= Abort; }
		if (data) { flags |= Data | WaitData; if (write) { flags |= Write; } }
		currentStage = WaitResponse;
		wr(Argument, argument);
		wr(Command, flags);
		uint64_t started = now(), progress = started;
		uint32_t total = block * count;
		uint32_t errors = Errors & ((type == R1 || type == R5) ? ~0U : ~(1U << 6));
		bool answered = false;
		for (;;) {
			if (cancelled()) { return Stopped; }
			lastStatus = rd(Raw);
			if (dma) { lastDMAStatus = rd(DMAStatus); }
			if (lastStatus & errors) {
				return lastStatus & (ResponseTimeout | (1U << 9)) ? TimedOut : IOFailed;
			}
			if (dma && (lastDMAStatus & DMAErrors)) { return dmaFailure(); }
			if (!answered && (lastStatus & CommandDone)) {
				answered = true;
				if (type != NoResponse) { response[0] = rd(Response0); }
				if (type == R5 && (response[0] & R5Errors)) { return IOFailed; }
				if (data) { currentStage = TransferData; }
			}
			uint32_t before = moved;
			if (dma && !dmaProgress(total)) { return dmaFailure(); }
			for (unsigned burst = 0; data && !dma && moved < total && burst < 16; burst++) {
				if (cancelled()) { return Stopped; }
				if (rd(Status) & (write ? Full : Empty)) { break; }
				uint32_t bytes = total - moved;
				if (bytes > 4) { bytes = 4; }
				uint32_t word = 0;
				if (write) {
					for (unsigned i = 0; i < bytes; i++) { word |= (uint32_t)buffer[moved + i] << (8 * i); }
					wr(Fifo, word);
				} else {
					word = rd(Fifo);
					for (unsigned i = 0; i < bytes; i++) { buffer[moved + i] = (uint8_t)(word >> (8 * i)); }
				}
				moved += bytes;
			}
			if (answered && (!data || ((lastStatus & DataDone) && moved == total))) {
				if (!dma) { wr(Raw, lastStatus & CommandStatus); }
				currentStage = Finished;
				return Success;
			}
			uint64_t time = now();
			if (moved != before) { progress = time; }
			if ((!answered && time - started >= 500000) || time - progress >= 1000000 ||
			    time - started >= 5000000) { return TimedOut; }
			if (moved == before) { delay(2); }
		}
	}
};

#endif
