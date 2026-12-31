/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_MTK_USB_SETUP_H
#define _IOKIT_MTK_USB_SETUP_H

#include "MTKUSBPHY.h"

namespace mtkusb {

enum Block { Power, Top, Peri, Pins, Port, PHY, Blocks };

enum : uint32_t {
	SPM_STATUS_MSB = 0xF48, SPM_STATUS_MSB_2ND = 0xF4C, SPM_USB = 1U << 10,
	TOP_CFG6 = 0x70, TOP_CFG7 = 0x80, TOP_CFG8 = 0x90,
	MUXES_LOW = 1U << 7 | 1U << 15, MUXES_HIGH = 1U << 23 | 1U << 31,
	TOP_CFG_CLEAR = 0x08, TOP_PHY_CLOCKS = 0x510, TOP_PHY_CLOCKS_SET = 0x514,
	PERI_GATES1 = 0x14, PERI_GATES1_CLEAR = 0x30,
	PERI_GATES2 = 0x18, PERI_GATES2_CLEAR = 0x38,
	SIX_GATES = 1U << 0 | 1U << 1 | 1U << 3 | 1U << 4 | 1U << 5 | 1U << 6,

	PORT_RESET = 0x00, PORT_RESET_ON = 1U << 0,
	PORT_HOST = 0x04, PORT_DEVICE = 0x08, PORT_POWER_DOWN = 1U << 0,
	PORT_STATUS = 0x10, STATUS_PLL = 1U << 0, STATUS_REF = 1U << 8, STATUS_SYS = 1U << 10,
	STATUS_XHCI = 1U << 11, STATUS_USB3 = 1U << 16,
	PORT_COUNTS = 0x24, PORT_USB3 = 0x30, PORT_USB2 = 0x50, PORTS_MAX = 4,
	ONE_DISABLE = 1U << 0, ONE_POWER_DOWN = 1U << 1, ONE_HOST = 1U << 2,

	PIN_HUB_RESET = 7, PIN_PORT_POWER = 131, PIN_BLUETOOTH_ON = 145, NO_PIN = 0xFF,
};

struct Controller {
	const char *name;
	uint32_t base, phy;
	uint32_t muxes, muxesOff, gates, gatesClear, gatesOff, phyClock;
	uint8_t pins[2];
	bool powerDomain, usb3;

	unsigned pinCount() const { return pins[0] == NO_PIN ? 0 : pins[1] == NO_PIN ? 1 : 2; }
};

static const Controller controllers[] = {
	{ "USB-C", 0x11200000, 0x11E80000, TOP_CFG6, MUXES_HIGH, PERI_GATES1, PERI_GATES1_CLEAR, SIX_GATES << 1, 1U << 7,
	  { NO_PIN, NO_PIN }, false, false },
	{ "modem", 0x11210000, 0x11E90000, TOP_CFG7, MUXES_LOW, PERI_GATES1, PERI_GATES1_CLEAR, SIX_GATES << 8, 1U << 10,
	  { NO_PIN, NO_PIN }, true, false },
	{ "camera", 0x11220000, 0x11EF0000, TOP_CFG7, MUXES_HIGH, PERI_GATES1, PERI_GATES1_CLEAR, SIX_GATES << 15, 1U << 11,
	  { NO_PIN, NO_PIN }, true, false },
	{ "hub", 0x11260000, 0x11B00000, TOP_CFG8, MUXES_LOW, PERI_GATES1, PERI_GATES1_CLEAR, SIX_GATES << 23, 1U << 12,
	  { PIN_HUB_RESET, PIN_PORT_POWER }, true, true },
	{ "Bluetooth", 0x11270000, 0x11B10000, TOP_CFG8, MUXES_HIGH, PERI_GATES2, PERI_GATES2_CLEAR, SIX_GATES, 1U << 13,
	  { PIN_BLUETOOTH_ON, NO_PIN }, false, false },
};

static inline const Controller *
find(uint64_t base)
{
	for (const Controller &c : controllers) {
		if (c.base == base) {
			return &c;
		}
	}
	return nullptr;
}

template <class Regs>
class Setup
{
	Regs *regs;

	bool clocksChanged = false;
	struct Switch {
		uint32_t status, undo, bits;
	} switches[2 * 3];
	unsigned switched = 0;

	struct Field {
		Block block;
		uint32_t offset, mask, value;
	} fields[3 + 2 * PORTS_MAX + sizeof(MTKUSBPHY::hubUSB2) / sizeof(MTKUSBPHY::Setting) +
	    sizeof(MTKUSBPHY::hubUSB3) / sizeof(MTKUSBPHY::Setting)];
	unsigned saved = 0;

	void
	put(Block block, uint32_t offset, uint32_t value, uint32_t status)
	{
		regs[block].write(offset, value);
		(void)regs[block].read(status);
	}

	bool
	startClocks(const Controller &c)
	{
		uint32_t muxes = regs[Top].read(c.muxes) & c.muxesOff;
		uint32_t phy = ~regs[Top].read(TOP_PHY_CLOCKS) & c.phyClock;
		uint32_t gates = regs[Peri].read(c.gates) & c.gatesOff;
		if (muxes) {
			put(Top, c.muxes + TOP_CFG_CLEAR, muxes, c.muxes);
		}
		if (phy) {
			put(Top, TOP_PHY_CLOCKS_SET, phy, TOP_PHY_CLOCKS);
		}
		if (gates) {
			put(Peri, c.gatesClear, gates, c.gates);
		}
		regs[Top].delay(100);
		uint32_t muxesOff = regs[Top].read(c.muxes) & c.muxesOff;
		uint32_t phyOff = ~regs[Top].read(TOP_PHY_CLOCKS) & c.phyClock;
		uint32_t gatesOff = regs[Peri].read(c.gates) & c.gatesOff;
		clocksChanged = (muxes & ~muxesOff) || (phy & ~phyOff) || (gates & ~gatesOff);
		return !muxesOff && !phyOff && !gatesOff;
	}

	void
	switchPin(uint32_t status, uint32_t mask, bool on)
	{
		uint32_t old = regs[Pins].read(status);
		uint32_t bits = mask & (on ? ~old : old);
		if (bits != 0) {
			switches[switched++] = { status, status + (on ? 8U : 4U), bits };
			put(Pins, status + (on ? 4U : 8U), bits, status);
		}
	}

	bool
	driveHigh(unsigned pin)
	{
		uint32_t group = pin / 32 * 0x10, bit = 1U << (pin % 32);
		uint32_t mode = 0x300 + pin / 8 * 0x10, mask = 0xFU << (pin % 8 * 4);
		switchPin(0x100 + group, bit, true);
		switchPin(group, bit, true);
		switchPin(mode, mask, false);
		for (unsigned i = 0; i < 3; i++) {
			if (i) {
				regs[Pins].delay(10);
			}
			if ((regs[Pins].read(0x100 + group) & bit) && (regs[Pins].read(group) & bit) &&
			    !(regs[Pins].read(mode) & mask)) {
				return true;
			}
		}
		return false;
	}

	void
	save(Block block, uint32_t offset, uint32_t mask)
	{
		fields[saved++] = { block, offset, mask, regs[block].read(offset) & mask };
	}

	template <uint32_t N> void
	savePHY(const MTKUSBPHY::Setting (&table)[N])
	{
		for (const MTKUSBPHY::Setting &setting : table) {
			save(PHY, setting.offset, setting.mask);
		}
	}

	void
	change(Block block, uint32_t offset, uint32_t mask, uint32_t value)
	{
		put(block, offset, (regs[block].read(offset) & ~mask) | value, offset);
	}

public:
	explicit Setup(Regs *blocks) : regs(blocks) {}
	Setup(const Setup &) = delete;
	Setup &operator=(const Setup &) = delete;

	~Setup()
	{
		while (saved != 0) {
			const Field &field = fields[--saved];
			change(field.block, field.offset, field.mask, field.value);
		}
		while (switched != 0) {
			const Switch &s = switches[--switched];
			put(Pins, s.undo, s.bits, s.status);
		}
	}

	bool enabledClocks() const { return clocksChanged; }

	void
	commit()
	{
		saved = switched = 0;
	}

	const char *
	start(const Controller &c, bool superSpeed)
	{
		if (c.powerDomain && (!(regs[Power].read(SPM_STATUS_MSB) & SPM_USB) ||
		    !(regs[Power].read(SPM_STATUS_MSB_2ND) & SPM_USB))) {
			return "power domain off";
		}
		if (!startClocks(c)) {
			return "clock start failed";
		}

		uint32_t counts = regs[Port].read(PORT_COUNTS);
		uint32_t usb3 = counts & 0xFF, usb2 = counts >> 8 & 0xFF;
		if (usb2 == 0 || usb2 > PORTS_MAX || usb3 > PORTS_MAX) {
			return "bad port counts";
		}
		superSpeed = superSpeed && c.usb3 && usb3 != 0;
		for (uint8_t pin : c.pins) {
			if (pin != NO_PIN && !driveHigh(pin)) {
				return "pin did not switch";
			}
		}

		save(Port, PORT_RESET, PORT_RESET_ON);
		save(Port, PORT_DEVICE, PORT_POWER_DOWN);
		save(Port, PORT_HOST, PORT_POWER_DOWN);
		const uint32_t portBits = ONE_DISABLE | ONE_POWER_DOWN | ONE_HOST;
		for (uint32_t i = 0; i < usb3; i++) {
			save(Port, PORT_USB3 + 8 * i, portBits);
		}
		for (uint32_t i = 0; i < usb2; i++) {
			save(Port, PORT_USB2 + 8 * i, portBits);
		}

		change(Port, PORT_RESET, PORT_RESET_ON, PORT_RESET_ON);
		regs[Port].delay(10);
		change(Port, PORT_RESET, PORT_RESET_ON, 0);
		regs[Port].delay(10);
		change(Port, PORT_DEVICE, PORT_POWER_DOWN, PORT_POWER_DOWN);
		change(Port, PORT_HOST, PORT_POWER_DOWN, 0);
		for (uint32_t i = 0; i < usb3; i++) {
			uint32_t offset = PORT_USB3 + 8 * i;
			if (superSpeed) {
				change(Port, offset, portBits, ONE_HOST);
			} else {
				change(Port, offset, 0, ONE_DISABLE | ONE_POWER_DOWN);
			}
		}
		for (uint32_t i = 0; i < usb2; i++) {
			change(Port, PORT_USB2 + 8 * i, portBits, ONE_HOST);
		}

		if (c.usb3) {
			if (superSpeed) {
				savePHY(MTKUSBPHY::hubUSB3);
			}
			savePHY(MTKUSBPHY::hubUSB2);
			MTKUSBPHY::startHub(regs[PHY], superSpeed);
		} else {
			savePHY(MTKUSBPHY::xsUSB2);
			MTKUSBPHY::startXS(regs[PHY]);
		}
		(void)regs[PHY].read(MTKUSBPHY::Replace);

		uint32_t want = STATUS_PLL | STATUS_REF | STATUS_SYS | STATUS_XHCI | (superSpeed ? STATUS_USB3 : 0U);
		for (unsigned i = 0; i < 500; i++) {
			if ((regs[Port].read(PORT_STATUS) & want) == want) {
				return nullptr;
			}
			regs[Port].delay(100);
		}
		return "clocks did not settle";
	}
};

}

#endif
