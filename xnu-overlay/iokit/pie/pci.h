/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/pci.h>: the kernel's PCI interface, for PCI drivers in kexts, from
 * the com.blueberrypieos.kpi.platform symbol set (config/PIE.exports).
 * iokit/Drivers/pci/PIEPCI.cpp implements it. C linkage. Every kernel has
 * it, also on boards without PCI.
 *
 * A PCI host publishes a PIEPCIDevice nub for each function behind it. A
 * driver matches one with IOProviderClass PIEPCIDevice and the properties
 * vendor-id, device-id, class-code, revision-id, subsystem-vendor-id or
 * subsystem-id. The nub, cast to struct pie_pci_device *, is the handle
 * every call takes. The property dma-coherent says that the function sees
 * the CPU's caches.
 *
 * read32 and write32 access the function's configuration space at an
 * offset that is a multiple of 4, up to 0xffc. Reads give all ones for
 * another offset and when the device does not answer. find_capability gives
 * the offset of a capability, or 0.
 *
 * memory_index gives the index of a BAR among the nub's device memory
 * ranges, for mapDeviceMemoryWithIndex(), or -1 if it is not among them.
 *
 * map_memory maps a BAR's memory into the kernel and gives its size: as
 * registers, or with combine_writes for writes to be combined. It also
 * maps memory at physical address 64 TB and above, which is never among
 * the nub's ranges. It returns NULL if the BAR has no memory or more than
 * 256 MB, or if the kernel has no room. unmap_memory takes the address and
 * the size that map_memory gave.
 *
 * enable_messages reserves count message interrupts, at most 32, for the
 * function, sets up its MSI-X table, or its MSI capability if it has no
 * table, clears their mask bits, and turns them on. The other capability is
 * turned off. The nub's interrupt n + 1 is then message n. Its interrupt 0 is
 * the function's interrupt pin. Call it before the interrupts are
 * registered. Every call for a message that is not on fails. It returns 0,
 * ENOTSUP if the function or its host has no messages, ENOSPC if the
 * function can send fewer than count or fewer are left, EINVAL for a count
 * of 0, EBUSY if another count is on, or EIO if the interrupt controller
 * takes no commands. With the same count on, it writes the function's table
 * again, for after a reset of the function.
 *
 * A message that arrives while its interrupt is disabled may be lost. After
 * enabling an interrupt, look at the device for work once.
 *
 * disable_messages turns the messages off and gives them back. An interrupt
 * that is still registered is unregistered.
 *
 * The handle is good while the driver is attached to the nub, or holds a
 * reference to it. A driver makes one call for a function at a time.
 *
 * Every call may sleep: make it in a thread, with no spin lock held and not
 * in an interrupt handler.
 */

#ifndef _PIE_PCI_H_
#define _PIE_PCI_H_

#include <sys/cdefs.h>
#include <stdint.h>

__BEGIN_DECLS

struct pie_pci_device;

uint32_t pie_pci_read32(struct pie_pci_device *d, uint16_t offset);
void pie_pci_write32(struct pie_pci_device *d, uint16_t offset, uint32_t value);
uint8_t pie_pci_find_capability(struct pie_pci_device *d, uint8_t id);
int pie_pci_memory_index(struct pie_pci_device *d, unsigned int bar);
void *pie_pci_map_memory(struct pie_pci_device *d, unsigned int bar, int combine_writes, uint64_t *size);
void pie_pci_unmap_memory(void *address, uint64_t size);
int pie_pci_enable_messages(struct pie_pci_device *d, unsigned int count);
void pie_pci_disable_messages(struct pie_pci_device *d);

__END_DECLS

#endif
