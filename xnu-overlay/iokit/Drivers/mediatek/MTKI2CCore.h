/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_I2C_CORE_H
#define _IOKIT_MTK_I2C_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "MTKClocks.h"

enum MTKI2CBlock { kMTKI2CBus, kMTKI2CDMA, kMTKI2CGates, kMTKI2CTopClocks, kMTKI2CPeriClocks, kMTKI2CBlocks };

enum {
	I2C_INTERRUPT_MASK      = 0x08,
	I2C_STATUS              = 0x0C,
	I2C_DONE                = 1U << 0,
	I2C_NO_ACK              = 1U << 1,
	I2C_NO_ACK_HS           = 1U << 2,
	I2C_LOST                = 1U << 3,
	I2C_ALL                 = 0x1F,
	I2C_CONTROL             = 0x10,
	I2C_RESTART             = 1U << 1,
	I2C_USE_DMA             = 1U << 2,
	I2C_STRETCH             = 1U << 3,
	I2C_TURN                = 1U << 4,
	I2C_DETECT_NO_ACK       = 1U << 5,
	I2C_LENGTH              = 0x14,
	I2C_TRANSFERS           = 0x18,
	I2C_DELAY               = 0x1C,
	I2C_TIMING              = 0x20,
	I2C_START               = 0x24,
	I2C_EXTRA               = 0x28,
	I2C_LOW_TIMING          = 0x2C,
	I2C_HIGH_SPEED          = 0x30,
	I2C_IO                  = 0x34,
	I2C_OPEN_DRAIN          = 3,
	I2C_FIFO_CLEAR          = 0x38,
	I2C_SDA_TIMING          = 0x3C,
	I2C_READ_LENGTH         = 0x44,
	I2C_DIVIDER             = 0x48,
	I2C_RESET               = 0x50,
	I2C_RESET_BUS           = 1U << 0,
	I2C_RESET_HANDSHAKE     = 1U << 5,
	I2C_COMPENSATE          = 0x90,
	I2C_ADDRESS             = 0x94,

	I2C_DMA_FLAGS           = 0x00,
	I2C_DMA_ENABLE          = 0x08,
	I2C_DMA_RESET           = 0x0C,
	I2C_DMA_RESET_WARM      = 1U << 0,
	I2C_DMA_RESET_HARD      = 1U << 1,
	I2C_DMA_RESET_HANDSHAKE = 1U << 2,
	I2C_DMA_CONTROL         = 0x18,
	I2C_DMA_READ            = 1U << 0,
	I2C_DMA_ASYNC           = 1U << 2,
	I2C_DMA_SKIP_CONFIG     = 1U << 4,
	I2C_DMA_TURN            = 1U << 9,
	I2C_DMA_OUT             = 0x1C,
	I2C_DMA_IN              = 0x20,
	I2C_DMA_OUT_LENGTH      = 0x24,
	I2C_DMA_IN_LENGTH       = 0x28,
	I2C_DMA_OUT_HIGH        = 0x54,
	I2C_DMA_IN_HIGH         = 0x58,

	I2C_TOP_CFG9            = 0xA0,
	I2C_TOP_CFG9_CLEAR      = 0xA8,
	I2C_TOP_SOURCE          = 3,
	I2C_TOP_124_8_MHZ       = 2,
	I2C_TOP_OFF             = 1U << 7,
	I2C_PERI_GATES0         = 0x10,
	I2C_PERI_GATES0_CLEAR   = 0x28,
	I2C_PERI_DMA            = 1U << 29,
	I2C_GATES               = 0x00,
	I2C_GATES_CLEAR         = 0x04,
	I2C_PAD_GATE            = 1U << 0,

	I2C_MAX                 = 4096,
	I2C_STUCK_US            = 50000,
	I2C_BYTE_NS             = 22500,
};

enum { I2C_OK = 0, I2C_ERR_ARGUMENT = -1, I2C_ERR_NO_ANSWER = -2, I2C_ERR_TIMEOUT = -3, I2C_ERR_LOST = -4 };

template <class Regs> class MTKI2CCore
{
	Regs &r;
	bool stuck = false;

public:
	explicit MTKI2CCore(Regs &regs) : r(regs) {}

	bool dmaStuck() const { return stuck; }

	const char *
	setUp(MTKClocks &clocks)
	{
		MTKClockGate<MTKI2CBlock> parents[] = {
			{ kMTKI2CTopClocks, I2C_TOP_CFG9, I2C_TOP_CFG9_CLEAR, I2C_TOP_OFF },
			{ kMTKI2CPeriClocks, I2C_PERI_GATES0, I2C_PERI_GATES0_CLEAR, I2C_PERI_DMA },
		};
		if (!clocks.start(r, parents, 10)) {
			return "clock start failed";
		}
		if ((parents[0].value & I2C_TOP_SOURCE) != I2C_TOP_124_8_MHZ) {
			return "unknown clock";
		}
		MTKClockGate<MTKI2CBlock> local[] = {
			{ kMTKI2CGates, I2C_GATES, I2C_GATES_CLEAR, I2C_PAD_GATE },
		};
		if (!clocks.start(r, local, 10)) {
			return "touchpad clock start failed";
		}
		reset();
		return MTKReadback(r, kMTKI2CBus, I2C_LOW_TIMING, kLow) ? nullptr : "timing readback failed";
	}

	int
	transfer(uint8_t address, const void *out, uint32_t outLength, void *in, uint32_t inLength)
	{
		if (stuck) {
			return I2C_ERR_TIMEOUT;
		}
		if (address > 0x7F || outLength > I2C_MAX || inLength > I2C_MAX || outLength + inLength == 0 ||
		    (outLength && !out) || (inLength && !in)) {
			return I2C_ERR_ARGUMENT;
		}
		bool turn = outLength != 0 && inLength != 0, onlyRead = outLength == 0;
		copy(r.out, out, outLength);
		r.barrier();
		r.write(kMTKI2CBus, I2C_CONTROL, kControl | (turn ? I2C_TURN | I2C_RESTART : 0));
		r.write(kMTKI2CBus, I2C_ADDRESS, (uint32_t)address << 1 | (onlyRead ? 1 : 0));
		r.write(kMTKI2CBus, I2C_STATUS, I2C_ALL);
		r.write(kMTKI2CBus, I2C_FIFO_CLEAR, 1);
		r.arm();
		r.write(kMTKI2CBus, I2C_INTERRUPT_MASK, I2C_ALL);
		r.write(kMTKI2CBus, I2C_LENGTH, onlyRead ? inLength : outLength);
		if (turn) {
			r.write(kMTKI2CBus, I2C_READ_LENGTH, inLength);
		}
		r.write(kMTKI2CBus, I2C_TRANSFERS, turn ? 2 : 1);
		r.write(kMTKI2CDMA, I2C_DMA_FLAGS, 0);
		r.write(kMTKI2CDMA, I2C_DMA_CONTROL,
		    I2C_DMA_ASYNC | I2C_DMA_SKIP_CONFIG | (turn ? I2C_DMA_TURN : 0) | (onlyRead ? I2C_DMA_READ : 0));
		if (outLength != 0) {
			r.write(kMTKI2CDMA, I2C_DMA_OUT_HIGH, (uint32_t)(r.outAddress >> 32));
			r.write(kMTKI2CDMA, I2C_DMA_OUT, (uint32_t)r.outAddress);
			r.write(kMTKI2CDMA, I2C_DMA_OUT_LENGTH, outLength);
		}
		if (inLength != 0) {
			r.write(kMTKI2CDMA, I2C_DMA_IN_HIGH, (uint32_t)(r.inAddress >> 32));
			r.write(kMTKI2CDMA, I2C_DMA_IN, (uint32_t)r.inAddress);
			r.write(kMTKI2CDMA, I2C_DMA_IN_LENGTH, inLength);
		}
		r.write(kMTKI2CDMA, I2C_DMA_ENABLE, 1);
		r.write(kMTKI2CBus, I2C_START, 1);

		uint32_t expected = (outLength + inLength + 2) * I2C_BYTE_NS / 1000;
		uint32_t status = r.wait(expected + 100);
		for (unsigned waited = 0; !(status & (I2C_DONE | I2C_NO_ACK | I2C_NO_ACK_HS | I2C_LOST)) &&
		    waited < I2C_STUCK_US; waited += 50) {
			r.delay(50);
			status |= r.status();
		}
		int result = status & (I2C_NO_ACK | I2C_NO_ACK_HS) ? I2C_ERR_NO_ANSWER : status & I2C_LOST ? I2C_ERR_LOST :
		    !(status & I2C_DONE) ? I2C_ERR_TIMEOUT : I2C_OK;

		if (result == I2C_OK && !dmaStopped()) {
			result = I2C_ERR_TIMEOUT;
		}
		r.write(kMTKI2CBus, I2C_STATUS, I2C_ALL);
		r.write(kMTKI2CBus, I2C_INTERRUPT_MASK, 0);
		if (result != I2C_OK) {
			reset();
			stuck = !dmaStopped();
			return result;
		}
		r.barrier();
		copy(in, r.in, inLength);
		return I2C_OK;
	}

private:
	enum : uint32_t { kHigh = 4 << 8 | 25, kLow = 4 << 6 | 35, kExtra = 88 << 8 | 1, kSDA = 1 << 12 | 10,
		          kControl = I2C_USE_DMA | I2C_STRETCH | I2C_DETECT_NO_ACK };

	static void
	copy(void *to, const void *from, uint32_t length)
	{
		for (uint32_t i = 0; i < length; i++) {
			((volatile uint8_t *)to)[i] = ((const volatile uint8_t *)from)[i];
		}
	}

	bool
	dmaStopped()
	{
		for (unsigned i = 0; r.read(kMTKI2CDMA, I2C_DMA_ENABLE) != 0; i++) {
			if (i == 1000) {
				return false;
			}
			r.delay(1);
		}
		return true;
	}

	void
	reset(void)
	{
		r.write(kMTKI2CBus, I2C_START, 0);
		r.write(kMTKI2CBus, I2C_INTERRUPT_MASK, 0);
		r.write(kMTKI2CBus, I2C_STATUS, r.read(kMTKI2CBus, I2C_STATUS));
		r.write(kMTKI2CDMA, I2C_DMA_RESET, I2C_DMA_RESET_WARM);
		r.delay(10);
		r.write(kMTKI2CDMA, I2C_DMA_RESET, 0);
		r.delay(10);
		r.write(kMTKI2CDMA, I2C_DMA_RESET, I2C_DMA_RESET_HANDSHAKE | I2C_DMA_RESET_HARD);
		r.write(kMTKI2CBus, I2C_RESET, I2C_RESET_HANDSHAKE | I2C_RESET_BUS);
		r.delay(10);
		r.write(kMTKI2CDMA, I2C_DMA_RESET, 0);
		r.write(kMTKI2CBus, I2C_RESET, 0);
		r.write(kMTKI2CBus, I2C_IO, I2C_OPEN_DRAIN);
		r.write(kMTKI2CBus, I2C_DIVIDER, 0);
		r.write(kMTKI2CBus, I2C_COMPENSATE, 0);
		r.write(kMTKI2CBus, I2C_SDA_TIMING, kSDA);
		r.write(kMTKI2CBus, I2C_TIMING, kHigh);
		r.write(kMTKI2CBus, I2C_LOW_TIMING, kLow);
		r.write(kMTKI2CBus, I2C_HIGH_SPEED, 0);
		r.write(kMTKI2CBus, I2C_EXTRA, kExtra);
		r.write(kMTKI2CBus, I2C_CONTROL, kControl);
		r.write(kMTKI2CBus, I2C_DELAY, 2);
	}
};

#endif
