/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * RK3566 GPIO v2 register fields, for the driver and its host checks.
 * bank is 0..4 and pin is 0..31. Pad offsets are in the PMU GRF for
 * bank 0 and the GRF for banks 1..4. GPIO offsets are within one bank.
 * Bias helpers use PieGPIOLineSettings.bias values and two-bit pull fields.
 * The IOMUX reader takes a whole register word.
 */

#ifndef _PIEGPIO_ROCKCHIP_REGS_H_
#define _PIEGPIO_ROCKCHIP_REGS_H_

#include <stdint.h>

enum {
	RK_GPIO_DR = 0x00,
	RK_GPIO_DDR = 0x08,
	RK_GPIO_INT_EN = 0x10,
	RK_GPIO_INT_MASK = 0x18,
	RK_GPIO_INT_TYPE = 0x20,
	RK_GPIO_INT_POLARITY = 0x28,
	RK_GPIO_INT_BOTHEDGE = 0x30,
	RK_GPIO_DEBOUNCE = 0x38,
	RK_GPIO_DBCLK_DIV_EN = 0x40,
	RK_GPIO_INT_STATUS = 0x50,
	RK_GPIO_INT_RAWSTATUS = 0x58,
	RK_GPIO_EOI = 0x60,
	RK_GPIO_EXT_PORT = 0x70,
};

enum {
	RK_GPIO_BIAS_UNKNOWN = 2,
	RK_GPIO_BIAS_DISABLED = 3,
	RK_GPIO_BIAS_PULL_UP = 4,
	RK_GPIO_BIAS_PULL_DOWN = 5,
};

typedef struct PieRKPadField {
	uint32_t offset;
	unsigned shift;
	uint32_t mask;
} PieRKPadField;

static inline PieRKPadField
PieRKIOMUX(unsigned bank, unsigned pin)
{
	PieRKPadField f = {
		(bank == 0 ? 0 : (bank - 1) * 0x20) + (pin / 4) * 4,
		(pin % 4) * 4, 0
	};
	f.mask = 7U << f.shift;
	return f;
}

static inline PieRKPadField
PieRKPull(unsigned bank, unsigned pin)
{
	PieRKPadField f = {
		(bank == 0 ? 0x20 : 0x80 + (bank - 1) * 0x10) + (pin / 8) * 4,
		(pin % 8) * 2, 0
	};
	f.mask = 3U << f.shift;
	return f;
}

static inline unsigned
PieRKIOMUXFunction(unsigned bank, unsigned pin, uint32_t value)
{
	PieRKPadField f = PieRKIOMUX(bank, pin);
	return (value & f.mask) >> f.shift;
}

static inline int
PieRKHasPull(unsigned bank, unsigned pin)
{
	return bank != 0 || (pin != 26 && pin != 31);
}

static inline int
PieRKPullValue(unsigned bank, unsigned pin, uint8_t bias)
{
	if (!PieRKHasPull(bank, pin)) { return -1; }
	if (bias == RK_GPIO_BIAS_DISABLED) { return 0; }
	if (bias == RK_GPIO_BIAS_PULL_DOWN) { return 2; }
	if (bias == RK_GPIO_BIAS_PULL_UP) { return bank == 0 && pin >= 27 && pin <= 30 ? 3 : 1; }
	return -1;
}

static inline uint8_t
PieRKPullBias(unsigned bank, unsigned pin, uint32_t value)
{
	if (!PieRKHasPull(bank, pin)) { return RK_GPIO_BIAS_UNKNOWN; }
	if (value == 0) { return RK_GPIO_BIAS_DISABLED; }
	if (value == 2) { return RK_GPIO_BIAS_PULL_DOWN; }
	if (value == (uint32_t)PieRKPullValue(bank, pin, RK_GPIO_BIAS_PULL_UP)) { return RK_GPIO_BIAS_PULL_UP; }
	return RK_GPIO_BIAS_UNKNOWN;
}

static inline PieRKPadField
PieRKDrive(unsigned bank, unsigned pin)
{
	PieRKPadField f = {
		(bank == 0 ? 0x70 : 0x200 + (bank - 1) * 0x40) + (pin / 2) * 4,
		(pin % 2) * 8, 0
	};
	f.mask = 0x3fU << f.shift;
	return f;
}

static inline uint32_t
PieRKHalfOffset(uint32_t low, unsigned pin)
{
	return low + (pin / 16) * 4;
}

static inline uint32_t
PieRKHalfBit(unsigned pin)
{
	return 1U << (pin % 16);
}

static inline uint32_t
PieRKWriteEnable(uint32_t mask, uint32_t value)
{
	return ((mask & 0xffffU) << 16) | (value & mask & 0xffffU);
}

#endif
