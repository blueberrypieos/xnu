/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <libkern/OSAtomic.h>
#include <os/atomic_private.h>

#include "QcomSMMU.h"

enum {
	SMMU_BASE             = 0x15000000,
	SMMU_SIZE             = 0x00100000,
	SMMU_CR0              = 0x00,
	SMMU_ID0              = 0x20,
	SMMU_ID1              = 0x24,
	SMMU_GFAR             = 0x40,
	SMMU_GFSR             = 0x48,
	SMMU_GFSYNR1          = 0x54,
	SMMU_TLB_ALL          = 0x68,
	SMMU_TLB_SYNC         = 0x70,
	SMMU_TLB_STATUS       = 0x74,
	SMMU_SMR              = 0x800,
	SMMU_S2CR             = 0xC00,
	CR0_CLIENTS_OFF       = 1U << 0,
	SMR_VALID             = 1U << 31,
	S2CR_TYPE_MASK        = 3U << 16,
	S2CR_TRANSLATE        = 0U << 16,
	S2CR_BYPASS           = 1U << 16,
	CBAR_STAGE1           = 1U << 16,
	CB_SCTLR              = 0x00,
	CB_FSR                = 0x58,
};

static volatile uint32_t *sSMMU;
/* The context bank with its translation off, and its offset; 0 before it is set up. */
static uint32_t sBank, sBankOffset;
static uint32_t sBusy;

static bool
setUp(void)
{
	if (sSMMU == NULL) {
		IODeviceMemory *range = IODeviceMemory::withRange(SMMU_BASE, SMMU_SIZE);
		IOMemoryMap *map = range != NULL ? range->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(range);
		/* The map stays for good. */
		sSMMU = map != NULL ? (volatile uint32_t *)map->getVirtualAddress() : NULL;
	}
	return sSMMU != NULL;
}

/* The last context bank, for every stream that is let through. */
static bool
setUpBank(void)
{
	if (sBankOffset != 0) {
		return true;
	}
	uint32_t id1 = sSMMU[SMMU_ID1 / 4], banks = id1 & 0xFF;
	uint32_t shift = (id1 >> 31) ? 16 : 12;
	uint32_t half = 1U << (((id1 >> 28) & 7) + 1 + shift);
	if (banks == 0 || half >= SMMU_SIZE || (banks << shift) > SMMU_SIZE - half) {
		return false;
	}
	sBank = banks - 1;
	sBankOffset = half + (sBank << shift);
	sSMMU[(sBankOffset + CB_SCTLR) / 4] = 0;
	sSMMU[(1U << shift) / 4 + sBank] = CBAR_STAGE1;
	return true;
}

static bool
syncStreams(void)
{
	OSSynchronizeIO();
	sSMMU[SMMU_TLB_ALL / 4] = 0;
	sSMMU[SMMU_TLB_SYNC / 4] = 0;
	for (unsigned t = 0; t < 1000; t++) {
		if (!(sSMMU[SMMU_TLB_STATUS / 4] & 1)) {
			return true;
		}
		IODelay(1);
	}
	return false;
}

static void
restoreStream(QcomSMMUStream *stream)
{
	if (stream->changed) {
		sSMMU[SMMU_SMR / 4 + stream->entry] = stream->match;
		sSMMU[SMMU_S2CR / 4 + stream->entry] = stream->before;
		stream->changed = false;
		if (!syncStreams()) {
			IOLog("QcomSMMU: stream %u did not sync on restore\n", stream->entry);
		}
	}
}

/*
 * The hypervisor turns a stream set to bypass into one that faults, so such a
 * stream goes to a context bank with its translation off, which has the same
 * effect.
 */
static const char *
passStream(uint16_t stream, QcomSMMUStream *result)
{
	if (!setUp()) {
		return "the SMMU's registers do not map";
	}
	if (sSMMU[SMMU_CR0 / 4] & CR0_CLIENTS_OFF) {
		return NULL;
	}
	uint32_t groups = sSMMU[SMMU_ID0 / 4] & 0xFF;
	if (groups > 128) {
		groups = 128;
	}
	uint32_t entry = groups;
	for (uint32_t i = 0; i < groups; i++) {
		uint32_t smr = sSMMU[SMMU_SMR / 4 + i];
		if (!(smr & SMR_VALID)) {
			if (entry == groups) {
				entry = i;
			}
		} else if ((((smr & 0xFFFF) ^ stream) & ~((smr >> 16) & 0x7FFF)) == 0) {
			entry = i;
			break;
		}
	}
	if (entry == groups) {
		return "the SMMU has no room for its stream";
	}
	volatile uint32_t *s2cr = &sSMMU[SMMU_S2CR / 4 + entry], *smr = &sSMMU[SMMU_SMR / 4 + entry];
	bool matched = (*smr & SMR_VALID) != 0;
	uint32_t type = S2CR_BYPASS;
	result->entry = entry;
	result->before = *s2cr;
	result->match = *smr;
	if (matched && (result->before == S2CR_BYPASS ||
	    (sBankOffset != 0 && result->before == (S2CR_TRANSLATE | sBank)))) {
		result->now = result->before;
		return NULL;
	}
	result->changed = true;
	*s2cr = S2CR_BYPASS;
	if ((*s2cr & S2CR_TYPE_MASK) != S2CR_BYPASS) {
		if (!setUpBank()) {
			return "the SMMU has no context bank for its stream";
		}
		type = S2CR_TRANSLATE;
		*s2cr = S2CR_TRANSLATE | sBank;
	}
	result->now = *s2cr;
	if (!matched) {
		*smr = SMR_VALID | stream;
	}
	if (!syncStreams()) {
		return "the SMMU did not sync";
	}
	if (*smr != (matched ? result->match : SMR_VALID | stream) ||
	    ((result->now ^ type) & S2CR_TYPE_MASK) || (type == S2CR_TRANSLATE && (result->now & 0xff) != sBank)) {
		return "the SMMU refuses its stream";
	}
	return NULL;
}

static bool
take(void)
{
	for (unsigned t = 0; !os_atomic_cmpxchg(&sBusy, 0, 1, acquire); t++) {
		if (t == 100) {
			return false;
		}
		IOSleep(1);
	}
	return true;
}

void
QcomSMMURestoreStream(QcomSMMUStream *stream)
{
	if (!stream->changed) {
		return;
	}
	if (!take()) {
		IOLog("QcomSMMU: busy restoring stream %u\n", stream->entry);
		return;
	}
	restoreStream(stream);
	os_atomic_store(&sBusy, 0, release);
}

const char *
QcomSMMUPassStream(uint16_t stream, QcomSMMUStream *result)
{
	*result = {};
	if (!take()) {
		return "the SMMU stays busy";
	}
	const char *problem = passStream(stream, result);
	if (problem != NULL) {
		restoreStream(result);
	}
	os_atomic_store(&sBusy, 0, release);
	return problem;
}

void
QcomSMMULog(const char *who, const QcomSMMUStream *stream)
{
	if (sSMMU != NULL) {
		IOLog("%s: stream entry %u: %08x, now %08x; fault %x at %x by %x, bank %x\n", who, stream->entry,
		    stream->before, stream->now, sSMMU[SMMU_GFSR / 4], sSMMU[SMMU_GFAR / 4], sSMMU[SMMU_GFSYNR1 / 4],
		    sBankOffset != 0 ? sSMMU[(sBankOffset + CB_FSR) / 4] : 0);
	}
}
