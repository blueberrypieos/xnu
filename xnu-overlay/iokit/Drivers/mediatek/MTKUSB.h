/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_USB_H
#define _IOKIT_MTK_USB_H

#include "MTKUSBSetup.h"

#define PIE_XHCI_IMOD 20

class IOMemoryMap;
class IOService;

class MTKUSBStart
{
	struct Registers {
		IOMemoryMap *map = nullptr;

		~Registers();
		uint32_t read(uint32_t offset);
		void write(uint32_t offset, uint32_t value);
		void delay(uint32_t us);
	};

	Registers regs[mtkusb::Blocks];
	mtkusb::Setup<Registers> setup{regs};
	const char *name = nullptr;
	const char *problem = nullptr;

public:
	~MTKUSBStart();
	bool prepare(IOService *provider);
	void commit() { setup.commit(); name = nullptr; }
};

static inline uint32_t
MTKUSBPeriodicWord5(bool superSpeed, bool behindTT, uint32_t extra)
{
	return (1U + extra) | (behindTT ? 3U << 8 : 0U) | (superSpeed ? 1U << 11 : 0U);
}

#endif
