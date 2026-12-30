/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/spi.h>: the kernel's SPI buses, for drivers in kexts, from the
 * com.blueberrypieos.kpi.platform symbol set (config/PIE.exports).
 * iokit/Drivers/serialbus/PIESerialBus.cpp implements it. C linkage. Every
 * kernel has it. Without a driver for the SoC's SPI, no nub is on such a bus.
 *
 * An SPI controller publishes an IOPlatformDevice nub for each chip that
 * its device tree node has. A driver matches one by its compatible names.
 * The nub, cast to struct pie_spi_device *, is the handle every call takes.
 * The chip select, speed and mode come from the node: reg,
 * spi-max-frequency, spi-cpol and spi-cpha.
 *
 * transfer sends words of 8, 16 or 32 bits, highest bit first, from tx, and
 * puts the ones that come back at the same time in rx. Either may be NULL,
 * but not both. Both are arrays of uint8_t, uint16_t or uint32_t. The chip
 * stays selected from the first word to the last, and only that long. It
 * returns 0, ENODEV if the nub is not on such a bus, EINVAL, EMSGSIZE if the
 * words have more bytes than max_bytes, ETIMEDOUT or EIO. The other chips'
 * transfers wait until it is done.
 *
 * max_bytes gives the most bytes in a transfer: PIE_SPI_MAX_BYTES, or fewer
 * if the controller takes fewer. It gives 0 if the nub is not on such a bus.
 *
 * Every call may sleep: make it in a thread, with no spin lock held and not
 * in an interrupt handler. The handle is good while the driver is attached
 * to the nub.
 */

#ifndef _PIE_SPI_H_
#define _PIE_SPI_H_

#include <sys/cdefs.h>
#include <stdint.h>

#define PIE_SPI_MAX_BYTES 4096

__BEGIN_DECLS

struct pie_spi_device;

int pie_spi_transfer(struct pie_spi_device *d, const void *tx, void *rx, unsigned int words, unsigned int bits);
unsigned int pie_spi_max_bytes(struct pie_spi_device *d);

__END_DECLS

#endif
