/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/i2c.h>: the kernel's I2C buses, for drivers in kexts, from the
 * com.blueberrypieos.kpi.platform symbol set (config/PIE.exports).
 * iokit/Drivers/serialbus/PIESerialBus.cpp implements it. C linkage. Every
 * kernel has it. Where the SoC's I2C driver does not take part, no nub is on
 * such a bus.
 *
 * An I2C controller publishes an IOPlatformDevice nub for each chip that
 * its device tree node has. A driver matches one by its compatible names.
 * The nub, cast to struct pie_i2c_device *, is the handle every call takes.
 * The chip's address comes from the node's reg.
 *
 * transfer writes tx_length bytes, then reads rx_length bytes after a
 * repeated start. Either length may be 0, but not both. It returns 0, ENODEV
 * if the nub is not on such a bus, ENXIO if the chip does not answer, EINVAL,
 * EMSGSIZE if a length is above max_bytes, ETIMEDOUT or EIO. The other
 * chips' transfers wait until it is done.
 *
 * max_bytes gives the most bytes that a transfer may write, and also read:
 * PIE_I2C_MAX_BYTES, or fewer if the controller takes fewer. It gives 0 if
 * the nub is not on such a bus.
 *
 * Every call may sleep: make it in a thread, with no spin lock held and not
 * in an interrupt handler. The handle is good while the driver is attached
 * to the nub.
 */

#ifndef _PIE_I2C_H_
#define _PIE_I2C_H_

#include <sys/cdefs.h>
#include <stdint.h>

#define PIE_I2C_MAX_BYTES 4096

__BEGIN_DECLS

struct pie_i2c_device;

int pie_i2c_transfer(struct pie_i2c_device *d, const void *tx, unsigned int tx_length, void *rx,
    unsigned int rx_length);
unsigned int pie_i2c_max_bytes(struct pie_i2c_device *d);

__END_DECLS

#endif
