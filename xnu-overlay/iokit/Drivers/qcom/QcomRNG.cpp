/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <../../Random/RPiRNGTests.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/random.h>

#include "../rockchip/RKSoC.h"
#include "QcomGCC.h"
#include "QcomRPMh.h"

enum {
	RNG_BASE        = 0x00793000,
	RNG_DATA        = 0x00,
	RNG_STATUS      = 0x04,
	STATUS_READY    = 1U << 0,
	RNG_SIZE        = 0x08,

	SEED_BYTES      = 64,
	WAIT_MS         = 100,
	INTERVAL_MS     = 60 * 1000,
};

class QcomRNG : public IOService
{
	OSDeclareDefaultStructors(QcomRNG);

	volatile uint32_t *regs;
	uint32_t last;
	uint64_t fed;

	const char *collect(uint8_t *bytes, unsigned length);
	const char *test(void);
	const char *feed(void);
	static void feedThread(void *arg, wait_result_t wr);

public:
	virtual bool start(IOService *provider) override;
};

#define super IOService
OSDefineMetaClassAndStructors(QcomRNG, IOService);

const char *
QcomRNG::collect(uint8_t *bytes, unsigned length)
{
	for (unsigned i = 0; i < length; i += 4) {
		unsigned waited = 0;
		while (!(regs[RNG_STATUS / 4] & STATUS_READY)) {
			if (waited++ == WAIT_MS) {
				return "no data";
			}
			IOSleep(1);
		}
		uint32_t word = regs[RNG_DATA / 4];
		if (word == 0 || word == last) {
			return "a word repeats";
		}
		last = word;
		memcpy(bytes + i, &word, 4);
	}
	return NULL;
}

const char *
QcomRNG::test(void)
{
	uint8_t *bits = (uint8_t *)IOMallocData(kRNGTestBytes);
	if (bits == NULL) {
		return "no memory";
	}
	const char *failed = collect(bits, kRNGTestBytes);
	if (failed == NULL) {
		failed = RNGTestFIPS140(bits);
	}
	memset_s(bits, kRNGTestBytes, 0, kRNGTestBytes);
	IOFreeData(bits, kRNGTestBytes);
	return failed;
}

const char *
QcomRNG::feed(void)
{
	uint8_t seed[SEED_BYTES];
	const char *failed = collect(seed, sizeof(seed));
	if (failed == NULL) {
		if (write_random(seed, sizeof(seed)) == 0) {
			fed += sizeof(seed);
		} else {
			failed = "seed refused";
		}
	}
	memset_s(seed, sizeof(seed), 0, sizeof(seed));
	return failed;
}

void
QcomRNG::feedThread(void *arg, wait_result_t wr)
{
#pragma unused(wr)
	QcomRNG *self = (QcomRNG *)arg;
	IOService *provider = self->getProvider();
	IOMemoryMap *map = provider != NULL ? provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache) : NULL;
	QcomGCCState clocks = {};
	const char *failed = NULL;
	if (map == NULL || map->getLength() < RNG_SIZE || map->getPhysicalAddress() != RNG_BASE) {
		failed = "cannot map registers";
	} else if (!QcomGCCSetUp() || !QcomRPMhBus("CN0", true)) {
		failed = "bus unavailable";
	} else if (!clocks.votes(GCC_VOTE_PRNG_AHB, GCC_VOTES_0) || !QcomGCCBranchWait(GCC_PRNG_AHB_CBCR)) {
		failed = "clock unavailable";
	} else {
		self->regs = (volatile uint32_t *)map->getVirtualAddress();
		self->last = 0;
		self->fed = 0;
		failed = self->test();
		for (unsigned retry = 0; failed != NULL && retry < 3 && !self->isInactive(); retry++) {
			IOSleep(INTERVAL_MS);
			failed = self->test();
		}
		while (failed == NULL && !self->isInactive()) {
			failed = self->feed();
			if (failed == NULL) {
				self->setProperty("RNGBytesFed", self->fed, 64);
				self->setProperty("RNGState", "running");
				IOSleep(INTERVAL_MS);
			}
		}
	}
	clocks.restore();
	OSSafeReleaseNULL(map);
	if (failed != NULL) {
		self->setProperty("RNGState", "failed");
		IOLog("QcomRNG: %s\n", failed);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomRNG::start(IOService *provider)
{
	uint32_t on = 1;
	PE_parse_boot_argn("pie_rng", &on, sizeof(on));
	if (on == 0 || !super::start(provider)) {
		return false;
	}
	if (!RKStartThread(this, &QcomRNG::feedThread, "QcomRNG")) {
		IOLog("QcomRNG: no thread\n");
		return false;
	}
	return true;
}
