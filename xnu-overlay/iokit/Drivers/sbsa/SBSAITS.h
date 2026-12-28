/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_SBSA_ITS_H
#define _IOKIT_SBSA_ITS_H

#include <stdint.h>
#include <IOKit/IORegistryEntry.h>

/*
 * The GICv3's Interrupt Translation Service: turns a PCI function's message,
 * its number written to a doorbell, into an interrupt of the GIC. All go to
 * the boot CPU, as the GIC's other interrupts do. All calls are made in
 * thread context.
 */

/*
 * Set up the one in this device tree node, for device IDs up to lastID; false
 * if it cannot be used. Every PCI host calls it, with the same values: the
 * first call does the work, the others get its result.
 */
bool SBSAITSStart(IORegistryEntry *node, uint32_t lastID);

/*
 * Reserve count messages, numbered from 0, for a device that has none. It
 * returns 0 with the GIC's interrupts in irqs and the physical address that
 * the device writes a message's number to in *doorbell. Else ENOSPC when
 * fewer are left, ENOTSUP when the ITS cannot serve the device, or EIO when
 * it takes no commands.
 */
int SBSAITSReserve(uint32_t deviceID, unsigned count, uint32_t *irqs, uint64_t *doorbell);

/* Give back a device's messages, which it no longer sends. */
void SBSAITSRelease(uint32_t deviceID, unsigned count, const uint32_t *irqs);

#endif
