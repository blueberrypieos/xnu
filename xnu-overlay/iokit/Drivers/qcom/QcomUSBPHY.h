/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include <stdint.h>

namespace QcomUSBPHY {

struct Tuning {
	uint32_t offset;
	uint32_t value;
};

struct Setting {
	uint32_t offset;
	uint32_t mask;
	uint32_t value;
};

enum Register : uint32_t {
	Sleep = 0x3C,
	PowerOnReset = 0x50,
	Analog = 0x54,
	PLL = 0x58,
	Regulator = 0x5C,
	OutsideVBUS = 0x60,
	Suspend = 0x64,
	FirstTuning = 0x6C,
	LastTuning = 0x78,
	Drive = 0x94,
	ClockInput = 0xA0,
};

enum Bits : uint32_t {
	SleepAwake = 1u << 0,
	ResetHeld = 1u << 1,
	AnalogOff = 1u << 2,
	AnalogFrequency = 7u << 4,
	AnalogFrequency19M2 = 0u << 4,
	PLLVBUSFromOutside = 1u << 4,
	PLLTune = 1u << 5,
	RegulatorBypass = 1u << 0,
	OutsideVBUSValid = 1u << 0,
	SuspendAutoResume = 1u << 0,
	SuspendRunning = 1u << 2,
	SuspendFromRegister = 1u << 3,
	TuningByte = 0xFF,
	DriveData = 1u << 0,
	DriveCommon = 1u << 1,
	ClockInputSelect = 3u << 0,
	ClockInputInside = 2u << 0,
};

enum Microseconds : uint32_t {
	HoldTime = 10,
	StartTime = 50,
};

inline constexpr Setting takeOver[] = {
	{ Drive, DriveData | DriveCommon, DriveCommon },
	{ PowerOnReset, ResetHeld, ResetHeld },
};

inline constexpr Setting straps[] = {
	{ Analog, AnalogFrequency, AnalogFrequency19M2 },
	{ PLL, PLLTune, PLLTune },
	{ ClockInput, ClockInputSelect, ClockInputInside },
	{ PLL, PLLTune | PLLVBUSFromOutside, PLLTune | PLLVBUSFromOutside },
	{ OutsideVBUS, OutsideVBUSValid, OutsideVBUSValid },
};

inline constexpr Setting powerUp[] = {
	{ Regulator, RegulatorBypass, RegulatorBypass },
	{ Suspend, SuspendAutoResume | SuspendRunning | SuspendFromRegister, SuspendRunning | SuspendFromRegister },
	{ Sleep, SleepAwake, SleepAwake },
	{ Analog, AnalogOff | AnalogFrequency, AnalogFrequency19M2 },
};

inline constexpr Setting release[] = {
	{ PowerOnReset, ResetHeld, 0 },
};

inline constexpr Setting handBack[] = {
	{ Suspend, SuspendAutoResume | SuspendRunning | SuspendFromRegister, SuspendRunning },
	{ Drive, DriveData | DriveCommon, 0 },
};

struct Readback {
	uint32_t offset;
	uint32_t wanted;
	uint32_t read;
};

/* apply(regs, setting, first) records the first difference. False if both reads give all ones. */
template <typename Regs>
bool apply(Regs &regs, const Setting &setting, Readback &first)
{
	uint32_t before = regs.read(setting.offset);
	uint32_t wanted = (before & ~setting.mask) | setting.value;
	regs.write(setting.offset, wanted);
	uint32_t read = regs.read(setting.offset);
	if (!first.offset && (read & setting.mask) != setting.value)
		first = { setting.offset, wanted, read };
	return before != ~0U || read != ~0U;
}

/* applyAll(regs, table, first) applies the whole table in order. */
template <typename Regs, uint32_t N>
bool applyAll(Regs &regs, const Setting (&table)[N], Readback &first)
{
	bool readable = false;
	for (const Setting &setting : table)
		readable |= apply(regs, setting, first);
	return readable;
}

/* tuningAllowed(tuning): true for a byte in one of the tuning registers. */
constexpr bool tuningAllowed(const Tuning &tuning)
{
	return tuning.offset >= FirstTuning && tuning.offset <= LastTuning && tuning.offset % 4 == 0 &&
	    tuning.value <= TuningByte;
}

/* Call with supplies and clock on and the outer reset released.
 * False for invalid tuning or if every read gives all ones. A zero offset means no difference. */
template <typename Regs>
bool start(Regs &regs, const Tuning *tuning, uint32_t count, Readback &first)
{
	first = {};
	for (uint32_t i = 0; i < count; i++) {
		if (!tuningAllowed(tuning[i]))
			return false;
	}

	bool readable = applyAll(regs, takeOver, first);
	readable |= applyAll(regs, straps, first);
	for (uint32_t i = 0; i < count; i++)
		readable |= apply(regs, { tuning[i].offset, TuningByte, tuning[i].value }, first);
	readable |= applyAll(regs, powerUp, first);
	regs.wait(HoldTime);

	readable |= applyAll(regs, release, first);
	regs.wait(StartTime);
	readable |= applyAll(regs, handBack, first);
	return readable;
}

}
