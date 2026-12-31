/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_SPI_CORE_H
#define _IOKIT_MTK_SPI_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "MTKClocks.h"

enum MTKSPIBlock { kMTKSPIBus, kMTKSPITopClocks, kMTKSPIPeriClocks, kMTKSPIBlocks };

enum {
	SPI_CFG0                = 0x00,
	SPI_CFG1                = 0x04,
	SPI_TX_FIFO             = 0x10,
	SPI_RX_FIFO             = 0x14,
	SPI_CMD                 = 0x18,
	SPI_ACT                 = 1U << 0,
	SPI_RESUME              = 1U << 1,
	SPI_RESET               = 1U << 2,
	SPI_PAUSE_EN            = 1U << 4,
	SPI_TX_MSB_FIRST        = 1U << 12,
	SPI_RX_MSB_FIRST        = 1U << 13,
	SPI_FINISH_IE           = 1U << 16,
	SPI_PAUSE_IE            = 1U << 17,
	SPI_NO_IDLE             = 1U << 19,
	SPI_STATUS0             = 0x1C,
	SPI_FINISHED            = 1U << 0,
	SPI_PAUSED              = 1U << 1,
	SPI_STATUS1             = 0x20,
	SPI_IDLE                = 1U << 0,
	SPI_PAD                 = 0x24,
	SPI_CFG2                = 0x28,
	SPI_FIFO_BYTES          = 32,
	SPI_IDLE_POLLS          = 20,

	SPI_TOP_CFG1            = 0x20,
	SPI_TOP_CFG1_CLEAR      = 0x28,
	SPI_TOP_OFF             = 1U << 31,
	SPI_PERI_GATES0         = 0x10,
	SPI_PERI_GATES0_CLEAR   = 0x28,
	SPI_PERI_SPI0           = 1U << 12 | 1U << 18,
};

template <class Regs> class MTKSPICore
{
	Regs &r;
	uint32_t command, kiloHz;
	bool started;

public:
	explicit MTKSPICore(Regs &regs) : r(regs), command(0), kiloHz(1), started(false) {}

	const char *
	setUp(uint32_t maxHz, MTKClocks &clocks)
	{
		static const uint32_t kSourceHz[8] = {
			26000000, 208000000, 192000000, 182000000, 156000000, 136500000, 124800000, 104000000,
		};
		if (maxHz == 0 || maxHz > 3000000) {
			return "invalid bus speed";
		}
		MTKClockGate<MTKSPIBlock> gates[] = {
			{ kMTKSPITopClocks, SPI_TOP_CFG1, SPI_TOP_CFG1_CLEAR, SPI_TOP_OFF },
			{ kMTKSPIPeriClocks, SPI_PERI_GATES0, SPI_PERI_GATES0_CLEAR, SPI_PERI_SPI0 },
		};
		if (!clocks.start(r, gates, 100)) {
			return "clock start failed";
		}
		uint32_t source = kSourceHz[gates[0].value >> 24 & 7];
		uint32_t half = (source + 2 * maxHz - 1) / (2 * maxHz);
		if (half > 0x10000) {
			return "bus speed too low";
		}
		kiloHz = source / (2 * half) / 1000;
		if (kiloHz == 0) {
			return "bus speed too low";
		}
		uint32_t microsecond = (source + 999999) / 1000000;
		command = SPI_TX_MSB_FIRST | SPI_RX_MSB_FIRST | SPI_FINISH_IE | SPI_PAUSE_IE | SPI_NO_IDLE;
		reset();
		r.write(kMTKSPIBus, SPI_PAD, 0);
		uint32_t divider = (half - 1) << 16 | (half - 1);
		r.write(kMTKSPIBus, SPI_CFG2, divider);
		r.write(kMTKSPIBus, SPI_CFG0, microsecond << 16 | microsecond);
		if (!MTKReadback(r, kMTKSPIBus, SPI_CFG2, divider)) {
			return "divider readback failed";
		}
		return nullptr;
	}

	void delay(uint32_t us) { r.delay(us); }
	uint64_t now() { return r.now(); }

	void
	begin(void)
	{
		reset();
		started = false;
		r.write(kMTKSPIBus, SPI_CMD, command | SPI_PAUSE_EN);
	}

	bool
	exchange(const uint8_t *tx, uint8_t *rx, uint32_t length)
	{
		if (length == 0 || length > SPI_FIFO_BYTES) {
			return false;
		}
		r.write(kMTKSPIBus, SPI_CFG1, (length - 1) << 16);
		r.arm();
		for (uint32_t i = 0; i < length; i += 4) {
			uint32_t word = 0;
			for (uint32_t j = i; tx != NULL && j < i + 4 && j < length; j++) {
				word |= (uint32_t)tx[j] << (j - i) * 8;
			}
			r.write(kMTKSPIBus, SPI_TX_FIFO, word);
		}
		r.write(kMTKSPIBus, SPI_CMD, command | SPI_PAUSE_EN | (started ? SPI_RESUME : SPI_ACT));
		started = true;

		uint32_t status = r.wait(length * 8 * 1000 / kiloHz + 10);
		for (unsigned i = 0, idle = 0; i < 5000; i++) {
			if (r.read(kMTKSPIBus, SPI_STATUS1) & SPI_IDLE) {
				if (status || r.status() || ++idle == SPI_IDLE_POLLS) {
					return take(rx, length);
				}
			} else {
				idle = 0;
			}
			r.delay(1);
		}
		return false;
	}

	void
	end(void)
	{
		r.write(kMTKSPIBus, SPI_CMD, command);
		reset();
		started = false;
	}

private:
	bool
	take(uint8_t *rx, uint32_t length)
	{
		for (uint32_t i = 0; i < length; i += 4) {
			uint32_t word = r.read(kMTKSPIBus, SPI_RX_FIFO);
			for (uint32_t j = i; rx != NULL && j < i + 4 && j < length; j++) {
				rx[j] = (uint8_t)(word >> (j - i) * 8);
			}
		}
		return true;
	}

	void
	reset(void)
	{
		r.write(kMTKSPIBus, SPI_CMD, command | SPI_RESET);
		r.write(kMTKSPIBus, SPI_CMD, command);
	}
};

#endif
