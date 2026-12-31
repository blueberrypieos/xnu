/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <stdint.h>

namespace MTKUSBPHY {

struct Setting {
	uint32_t offset;
	uint32_t mask;
	uint32_t value;
};

enum Register : uint32_t {
	Reference = 0x300,
	Transmitter = 0x314,
	Levels = 0x318,
	Pins = 0x320,
	Replace = 0x368,
	Session = 0x36C,
	ClockRecovery = 0x95C,
	IdleVoltage = 0xB18,
	ReceiverDAC = 0xB24,
	CrystalInput = 0xC00,
};

enum Bits : uint32_t {
	ReferenceResistor = 1u << 5,

	TransmitterCurrentToUSB3 = 1u << 11,
	TransmitterEdge = 7u << 12,
	TransmitterEdgeXS = 3u << 12,
	TransmitterEdgeHub = 4u << 12,
	TransmitterOscillator = 1u << 15,

	LevelsSquelch = 0xFu << 0,
	LevelsSquelchLow = 2u << 0,
	LevelsVBUSComparator = 1u << 20,
	LevelsChargerPath = 1u << 23,

	PinsAsGPIO = 3u << 8,

	ReplaceTermination = 1u << 17,
	ReplaceSuspend = 1u << 18,
	ReplaceTransceiver = 1u << 19,
	ReplacePullDownPlus = 1u << 20,
	ReplacePullDownMinus = 1u << 21,
	ReplaceData = 1u << 23,
	ReplaceAny = ReplaceTermination | ReplaceSuspend | ReplaceTransceiver |
	    ReplacePullDownPlus | ReplacePullDownMinus | ReplaceData,
	ReplaceBySerial = 1u << 26,
	ReplaceValues = 1u << 2 | 3u << 4 | 1u << 6 | 1u << 7 | 0xFu << 10,

	SessionValid = 1u << 2,
	SessionEnded = 1u << 4,
	SessionVBUSValid = 1u << 5,
	SessionSerial = 1u << 16,

	ClockRecoveryFirst = 0x1Fu << 8,
	ClockRecoverySecond = 0x1Fu << 24,
	ClockRecoveryLimits = 0x0Cu << 8 | 0x03u << 24,
	IdleVoltageLevel = 0xFu << 28,
	IdleVoltageUsed = 0xEu << 28,
	ReceiverDACChoice = 0x1Fu << 1,
	ReceiverDACUsed = 4u << 1,
	CrystalInputCode = 3u << 10,
	CrystalInputShut = 2u << 10,
};

inline constexpr Setting xsUSB2[] = {
	{ Reference, ReferenceResistor, ReferenceResistor },
	{ Transmitter, TransmitterEdge | TransmitterOscillator, TransmitterEdgeXS },
	{ Levels, LevelsVBUSComparator | LevelsChargerPath, LevelsVBUSComparator },
	{ Session, SessionValid | SessionEnded | SessionVBUSValid, SessionValid | SessionVBUSValid },
	{ Replace, ReplaceAny, 0 },
};

inline constexpr Setting hubUSB2[] = {
	{ Reference, ReferenceResistor, ReferenceResistor },
	{ Transmitter, TransmitterCurrentToUSB3 | TransmitterEdge | TransmitterOscillator, TransmitterEdgeHub },
	{ Levels, LevelsSquelch | LevelsVBUSComparator | LevelsChargerPath, LevelsSquelchLow | LevelsVBUSComparator },
	{ Pins, PinsAsGPIO, 0 },
	{ Session, SessionValid | SessionEnded | SessionVBUSValid | SessionSerial, SessionValid | SessionVBUSValid },
	{ Replace, ReplaceAny | ReplaceBySerial | ReplaceValues, 0 },
};

inline constexpr Setting hubUSB3[] = {
	{ ClockRecovery, ClockRecoveryFirst | ClockRecoverySecond, ClockRecoveryLimits },
	{ IdleVoltage, IdleVoltageLevel, IdleVoltageUsed },
	{ ReceiverDAC, ReceiverDACChoice, ReceiverDACUsed },
	{ CrystalInput, CrystalInputCode, CrystalInputShut },
};

/* applyAll(regs, table): changes the masked bits of each register in one write, in the table's order. */
template <typename Regs, uint32_t N>
void applyAll(Regs &regs, const Setting (&table)[N])
{
	for (const Setting &setting : table)
		regs.write(setting.offset, (regs.read(setting.offset) & ~setting.mask) | setting.value);
}

/* startXS(regs): sets up an XS-PHY for USB 2; call with its power domain and clocks on. */
template <typename Regs>
void startXS(Regs &regs)
{
	applyAll(regs, xsUSB2);
}

/* startHub(regs, usb3): sets up the hub's T-PHY, with its USB 3 half if usb3 is true; call with its clocks on, before a link starts. */
template <typename Regs>
void startHub(Regs &regs, bool usb3)
{
	if (usb3)
		applyAll(regs, hubUSB3);
	applyAll(regs, hubUSB2);
}

}
