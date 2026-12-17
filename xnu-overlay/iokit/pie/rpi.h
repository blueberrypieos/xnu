/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/rpi.h>: the Raspberry Pi platform helpers that kernel modules may
 * call, from the com.blueberrypieos.kpi.platform symbol set
 * (config/PIE.exports). The kernel's own drivers get them through
 * iokit/Drivers/rpi/RPiPlatform.h; RPiPlatformExpert.cpp implements them.
 * C linkage, for C and C++ modules alike.
 */

#ifndef _PIE_RPI_H_
#define _PIE_RPI_H_

#include <sys/cdefs.h>
#include <stdint.h>
#include <stdbool.h>
#include <IOKit/IOReturn.h>

#ifdef __cplusplus
class IORegistryEntry;
class OSArray;
#else
typedef struct IORegistryEntry IORegistryEntry;
typedef struct OSArray OSArray;
#endif

__BEGIN_DECLS

/*
 * Send length bytes in data on VideoCore mailbox channel 8. Require an
 * answered tag and a full reply. For a three-word SET_CLOCK_RATE request,
 * the clock ID and rate suffice. GET_RTC_REG and SET_RTC_REG use the
 * request length for the reply. Only returned bytes replace request
 * data. On failure data keeps the request.
 */
IOReturn RPiFirmwareProperty(uint32_t tag, void *data, uint32_t length);

/*
 * The same call, with the tag's response bit in answered and the number
 * of bytes copied in responseLength. Either output may be NULL. Both
 * clear on failure.
 */
IOReturn RPiFirmwarePropertyResponse(uint32_t tag, void *data, uint32_t length,
    bool *answered, uint32_t *responseLength);

/* Accept minimum through length reply bytes. RTC tags still use length. */
IOReturn RPiFirmwarePropertySized(uint32_t tag, void *data, uint32_t length, uint32_t minimum);

/*
 * The address at which a device reaches CPU physical address pa by DMA,
 * from its "pieboot,dma-ranges" (pieboot's translation of the device tree's
 * dma-ranges); pa itself when it has none. False if it cannot reach pa.
 */
bool RPiDMAAddress(IORegistryEntry *device, uint64_t pa, uint64_t *bus);

/*
 * The reverse: the CPU physical address that a device's DMA address bus
 * reaches. False if bus lies in none of its ranges.
 */
bool RPiCPUAddress(IORegistryEntry *device, uint64_t bus, uint64_t *pa);

/*
 * Every device tree node whose compatible (or name) is compat, in tree
 * order (the caller releases the array); NULL if there is none. Not
 * IODTFindMatchingEntries: a node that has not become a nub yet compares
 * only its name there.
 */
OSArray *RPiDTFindCompatible(const char *compat);

/*
 * One read-modify-write of a GPIO register that more than one driver
 * changes, such as a brcmstb GIO bank's DATA or IODIR: the bits of clear
 * cleared and those of set set, under one lock that every such write
 * takes. The kernel's WL_ON and M2_PWR_EN lines and piegpio's brcmstb
 * banks share it. The platform expert makes the lock at its start, before
 * any driver runs. Any context but a primary interrupt filter.
 */
void RPiGPIOUpdate(volatile uint32_t *reg, uint32_t clear, uint32_t set);

__END_DECLS

#endif /* _PIE_RPI_H_ */
