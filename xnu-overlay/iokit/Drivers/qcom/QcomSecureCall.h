/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_QCOM_QCOMSECURECALL_H
#define _IOKIT_QCOM_QCOMSECURECALL_H

#include <stdint.h>

/*
 * Calls to the secure firmware of a Snapdragon, by the SMC calling
 * convention's numbers for a chip maker's services. x1 has the number of
 * the arguments that follow. The answer has 0 in x0 if the call was taken,
 * and its value in x1. The numbers are those of TF-A's plat/qti, and of the
 * LK boot loader for the debug image.
 */
namespace QcomSecureCall {

struct Registers {
	uint64_t x[4];
};

enum : uint32_t {
	Fast64 = 0xC2000000,
	Fast32 = 0x82000000,
	Owner = 0x02000000,

	DebugImage = 0x0109,
	ReadRegister = 0x0501,
	WriteRegister = 0x0502,
	IsAvailable = 0x0601,
};

template <typename Monitor>
class Firmware
{
	Monitor &monitor;
	uint32_t convention;

	bool
	call(uint32_t service, uint64_t count, uint64_t a, uint64_t b, uint32_t *value)
	{
		Registers answer = monitor.call({ { convention | service, count, a, b } });
		if (answer.x[0] != 0) {
			return false;
		}
		if (value != nullptr) {
			*value = (uint32_t)answer.x[1];
		}
		return true;
	}

	bool
	has(uint32_t service)
	{
		uint32_t yes = 0;
		return call(IsAvailable, 1, Owner | service, 0, &yes) && yes != 0;
	}

public:
	explicit Firmware(Monitor &m) : monitor(m), convention(0) { }

	/* Looks for the convention that the firmware knows. */
	bool
	find(void)
	{
		convention = Fast64;
		if (has(IsAvailable)) {
			return true;
		}
		convention = Fast32;
		if (has(IsAvailable)) {
			return true;
		}
		convention = 0;
		return false;
	}

	const char *name(void) const { return convention == Fast64 ? "64" : convention == Fast32 ? "32" : "none"; }

	bool read(uint32_t address, uint32_t *value) { return has(ReadRegister) && call(ReadRegister, 1, address, 0, value); }
	bool write(uint32_t address, uint32_t value) { return has(WriteRegister) && call(WriteRegister, 2, address, value, nullptr); }

	/* The watchdog's debug mode off, and the image that would make a dump after its bite. */
	bool debugImageOff(void) { return has(DebugImage) && call(DebugImage, 2, 1, 0, nullptr); }
};

}

#endif
