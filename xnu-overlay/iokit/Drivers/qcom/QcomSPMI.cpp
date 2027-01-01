/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>

#include "QcomRegisters.h"
#include "QcomSPMI.h"

enum {
	CORE_BASE        = 0x0C440000,
	CORE_SIZE        = 0x1100,
	WRITER_BASE      = 0x0C600000,
	WRITER_SIZE      = 0x2000000,
	OBSERVER_BASE    = 0x0E600000,
	OBSERVER_SIZE    = 0x100000,
	CONFIG_BASE      = 0x0C40A000,
	CONFIG_SIZE      = 0x26000,

	ARB_VERSION      = 0x000,
	ARB_FEATURES     = 0x004,
	ARB_CHANNEL_MAP  = 0x900,
	FEATURES_COUNT   = 0x7FF,
	CHANNELS_MAX     = 512,
	BLOCKS           = 16 * 256,
	CONFIG_OWNERS    = 0x700,
	OWNER_MASK       = 7,

	CHANNEL_STRIDE   = 0x80,
	WRITER_STRIDE    = 0x10000,
	CHANNEL_COMMAND  = 0x00,
	CHANNEL_STATUS   = 0x08,
	CHANNEL_WRITE0   = 0x10,
	CHANNEL_DATA0    = 0x18,
	CHANNEL_DATA1    = 0x1C,
	COMMAND_READ     = 1U << 27,
	COMMAND_WRITE    = 0U << 27,
	STATUS_DONE      = 1U << 0,
	STATUS_ERRORS    = 7U << 1,

	OUR_MASTER       = 0,
	BUS_WAIT_MS      = 20,
	START_WAIT_MS    = 250,
	POLLS            = 1000,
};

static const struct {
	uint8_t sid;
	uint16_t address;
} kWritable[] = {
	{ 5, 0xBD41 }, { 5, 0xBD42 }, { 5, 0xBD43 }, { 5, 0xBD44 }, { 5, 0xBD45 }, { 5, 0xBD46 }, { 5, 0xBD47 },

	{ 4, 0xC940 }, { 4, 0xC941 }, { 4, 0xC942 }, { 4, 0xC944 }, { 4, 0xC945 }, { 4, 0xC946 },
	{ 5, 0xD846 }, { 5, 0xD953 }, { 5, 0xD954 }, { 5, 0xD963 }, { 5, 0xD964 }, { 5, 0xD965 },
};

static QcomRegisters sObserver, sWriter;
static uint32_t sBusy;

enum { CHANNEL_OURS = 0x8000 };
static uint16_t sChannels[BLOCKS];

static bool
setUp(unsigned block)
{
	static bool unknown, noArbiter, noRegisters, noReader, noVersion, noChannels;
	bool rescan = sObserver.words != NULL;
	if (unknown) {
		return false;
	}
	IORegistryEntry *node = QcomCopyNode("qcom,spmi-pmic-arb");
	if (node == NULL) {
		if (!noArbiter) {
			IOLog("QcomSPMI: no arbiter\n");
			noArbiter = true;
		}
		return false;
	}
	QcomRegisters core = {}, config = {};
	bool mapped = core.openNode(node, CORE_BASE, CORE_SIZE) && config.open(CONFIG_BASE, CONFIG_SIZE);
	node->release();
	if (!mapped) {
		core.close();
		config.close();
		if (!noRegisters) {
			IOLog("QcomSPMI: cannot map the registers\n");
			noRegisters = true;
		}
		return false;
	}
	uint32_t version = core.read(ARB_VERSION);
	if ((version >> 28) != 5) {
		core.close();
		config.close();
		if (!rescan && version != 0 && version != ~0U) {
			unknown = true;
			IOLog("QcomSPMI: arbiter %08x is unknown\n", version);
		} else if (!noVersion) {
			IOLog("QcomSPMI: cannot read arbiter version\n");
			noVersion = true;
		}
		return false;
	}
	if (!rescan && !sObserver.open(OBSERVER_BASE, OBSERVER_SIZE)) {
		core.close();
		config.close();
		sObserver.close();
		if (!noReader) {
			IOLog("QcomSPMI: cannot map reader\n");
			noReader = true;
		}
		return false;
	}

	bool found = false;
	uint32_t count = core.read(ARB_FEATURES) & FEATURES_COUNT;
	for (uint32_t i = 0; i < count && i < CHANNELS_MAX; i++) {
		uint32_t map = core.read(ARB_CHANNEL_MAP + 4 * i);
		if (map == 0 || map == ~0U || (rescan && (map >> 8) % BLOCKS != block)) {
			continue;
		}
		found = true;
		uint16_t *channel = &sChannels[(map >> 8) % BLOCKS];
		if ((config.read(CONFIG_OWNERS + 4 * i) & OWNER_MASK) == OUR_MASTER) {
			*channel = (uint16_t)(i + 1) | CHANNEL_OURS;
		} else if (*channel == 0) {
			*channel = (uint16_t)(i + 1);
		}
	}
	core.close();
	config.close();
	if (!found && !rescan) {
		sObserver.close();
		if (!noChannels) {
			IOLog("QcomSPMI: no channels\n");
			noChannels = true;
		}
	}
	return found;
}

static unsigned
channelFor(unsigned block, bool writing)
{
	static const unsigned pause[] = { 10, 250, 5000 };
	static uint8_t attempts[2][BLOCKS];
	static uint64_t next[2][BLOCKS];
	const unsigned retries = sizeof(pause) / sizeof(pause[0]);
	const uint16_t &channel = sChannels[block];
	if (channel && (!writing || (channel & CHANNEL_OURS))) {
		return channel;
	}
	unsigned n = attempts[writing][block];
	if (!sObserver.words) {
		if (!setUp(block)) {
			return 0;
		}
	} else if (n || (writing && channel)) {
		if (n > retries || mach_absolute_time() < next[writing][block]) {
			return channel;
		}
		setUp(block);
	}
	if (!(channel & CHANNEL_OURS) && attempts[writing][block]++ < retries) {
		clock_interval_to_deadline(pause[n], kMillisecondScale, &next[writing][block]);
	}
	return channel;
}

static bool
lockBus(bool starting = false)
{
	for (unsigned t = 0; !os_atomic_cmpxchg(&sBusy, 0, 1, acquire); t++) {
		if (t == (starting ? START_WAIT_MS : BUS_WAIT_MS)) {
			return false;
		}
		IOSleep(1);
	}
	return true;
}

static IOReturn
runCommand(volatile uint32_t *regs, uint32_t command)
{
	regs[CHANNEL_COMMAND / 4] = command;
	uint32_t status = 0;
	for (unsigned t = 0; t < POLLS && status == 0; t++) {
		IODelay(1);
		status = regs[CHANNEL_STATUS / 4] & (STATUS_DONE | STATUS_ERRORS);
	}
	return status == STATUS_DONE ? kIOReturnSuccess : status == 0 ? kIOReturnTimeout : kIOReturnIOError;
}

IOReturn
QcomSPMIRead(uint8_t sid, uint16_t address, void *data, size_t length, bool starting)
{
	if (data == NULL || length == 0 || length > 8 || sid > 15 || (address & 0xFF) + length > 0x100) {
		return kIOReturnBadArgument;
	}
	if (!lockBus(starting)) {
		return kIOReturnTimeout;
	}
	IOReturn result = kIOReturnNoDevice;
	unsigned channel = channelFor((uint32_t)sid << 8 | address >> 8, false) & ~CHANNEL_OURS;
	if (channel != 0) {
		volatile uint32_t *regs = &sObserver.words[CHANNEL_STRIDE / 4 * (channel - 1)];
		result = runCommand(regs, COMMAND_READ | (uint32_t)(address & 0xFF) << 4 | (uint32_t)(length - 1));
		if (result == kIOReturnSuccess) {
			uint32_t words[2] = { regs[CHANNEL_DATA0 / 4], length > 4 ? regs[CHANNEL_DATA1 / 4] : 0 };
			memcpy(data, words, length);
		}
	}
	os_atomic_store(&sBusy, 0, release);
	return result;
}

IOReturn
QcomSPMIWrite(uint8_t sid, uint16_t address, uint8_t value)
{
	bool allowed = false;
	for (unsigned i = 0; i < sizeof(kWritable) / sizeof(kWritable[0]); i++) {
		allowed |= kWritable[i].sid == sid && kWritable[i].address == address;
	}
	if (!allowed) {
		return kIOReturnNotPermitted;
	}
	if (!lockBus()) {
		return kIOReturnTimeout;
	}
	IOReturn result = kIOReturnNoDevice;
	unsigned channel = channelFor((uint32_t)sid << 8 | address >> 8, true);
	if (channel != 0 && !(channel & CHANNEL_OURS)) {
		result = kIOReturnNotPermitted;
	} else if (channel != 0) {
		if (sWriter.words != NULL || sWriter.open(WRITER_BASE, WRITER_SIZE)) {
			volatile uint32_t *regs = &sWriter.words[WRITER_STRIDE / 4 * ((channel & ~CHANNEL_OURS) - 1)];
			regs[CHANNEL_WRITE0 / 4] = value;
			result = runCommand(regs, COMMAND_WRITE | (uint32_t)(address & 0xFF) << 4);
		}
	}
	os_atomic_store(&sBusy, 0, release);
	return result;
}
