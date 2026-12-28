/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * The Broadcom DMA channels' registers, and what a ring needs of them:
 * its control blocks, where it is, and the steps that stop it. Nothing
 * here needs the kernel. Regs has the channel's kind and rd(offset) and
 * wr(offset, value) for its registers.
 */

#ifndef _PIEDMA_BCM2835_H
#define _PIEDMA_BCM2835_H

#include <stdint.h>

enum {
	KIND_LEGACY, KIND_DMA4, KIND_2712,
	FLAG_LITE = 1U << 0,

	/* Legacy and LITE. */
	CS = 0x00, CONBLK_AD = 0x04, SOURCE_AD = 0x0c, NEXTCONBK = 0x1c, DEBUG = 0x20,
	CS_ACTIVE = 1U << 0, CS_END = 1U << 1, CS_INT = 1U << 2, CS_ERROR = 1U << 8,
	CS_PAUSED = 1U << 4, CS_WRITES_PENDING = 1U << 6, CS_WAIT_FOR_WRITES = 1U << 28, CS_ABORT = 1U << 30, CS_RESET = 1U << 31,
	TI_INTEN = 1U << 0, TI_WAIT_RESP = 1U << 3, TI_DEST_INC = 1U << 4, TI_DEST_DREQ = 1U << 6,
	TI_SRC_INC = 1U << 8, TI_SRC_DREQ = 1U << 10, TI_PERMAP_SHIFT = 16,
	DEBUG_LITE = 1U << 28, DEBUG_WRITES = 0xfU << 4,

	/* DMA4. */
	D4_CS = 0x00, D4_CB = 0x04, D4_DEBUG = 0x0c, D4_SRC = 0x14, D4_NEXT_CB = 0x28, D4_DEBUG2 = 0x2c,
	D4_CS_ERR = 1U << 10, D4_CS_PROT = 3U << 8, D4_CS_BUSY = 1U << 24, D4_CS_TRANSACTIONS = 1U << 25,
	D4_CS_HALT = 1U << 31,
	D4_TI_INTEN = 1U << 0, D4_TI_WAIT_RESP = 1U << 2, D4_TI_WAIT_RD_RESP = 1U << 3,
	D4_TI_PERMAP_SHIFT = 9, D4_TI_S_DREQ = 1U << 14, D4_TI_D_DREQ = 1U << 15,
	D4_INFO_INC = 1U << 12, D4_DEBUG_RESET = 1U << 23,
	D4_DEBUG2_READS = 0x1ffU << 16, D4_DEBUG2_WRITES = 0x1ffU,

	CB_BYTES = 32,
	LITE_MAX = 65532,
	NORMAL_MAX = 0x3ffffffc,      /* TXFR_LEN's and LEN's 30 bits, whole words */
	LEGACY_RAM_BUS = 0xc0000000U,
	PERIPH_CPU = 0xfc000000U, PERIPH_END = 0xff800000U, PERIPH_LEGACY_BUS = 0x7c000000U,
};

/* Everything a ring's CS holds besides ACTIVE. */
static inline uint32_t
ringCS(uint32_t kind)
{
	return CS_WAIT_FOR_WRITES | (kind == KIND_DMA4 ? D4_CS_PROT : 0);
}

/* A control block's bus address as the registers and NEXT_CB hold it. */
static inline uint32_t
ringBlockAddress(uint32_t kind, uint64_t bus)
{
	return kind == KIND_LEGACY ? (uint32_t)bus : (uint32_t)(bus >> 5);
}

/* Control block b of count: period b of the memory at src to the device's register; the last leads to the first. */
static inline void
ringBlock(uint32_t kind, uint32_t words[8], uint64_t cbBus, uint32_t b, uint32_t count, uint64_t src,
    uint64_t device, uint32_t period, uint32_t dreq)
{
	uint64_t s = src + (uint64_t)b * period;
	uint32_t next = ringBlockAddress(kind, cbBus + (b + 1) % count * CB_BYTES);
	uint32_t sHigh = (uint32_t)(s >> 32) & 0xff, dHigh = (uint32_t)(device >> 32) & 0xff;
	if (kind == KIND_DMA4) {
		words[0] = D4_TI_INTEN | D4_TI_WAIT_RESP | D4_TI_D_DREQ | dreq << D4_TI_PERMAP_SHIFT;
		words[1] = (uint32_t)s;
		words[2] = sHigh | D4_INFO_INC;
		words[3] = (uint32_t)device;
		words[4] = dHigh;
		words[5] = period;
		words[6] = next;
	} else {
		words[0] = TI_INTEN | TI_WAIT_RESP | TI_SRC_INC | TI_DEST_DREQ | dreq << TI_PERMAP_SHIFT;
		words[1] = (uint32_t)s;
		words[2] = (uint32_t)device;
		words[3] = period;
		words[4] = kind == KIND_2712 ? sHigh | dHigh << 8 : 0;
		words[5] = next;
		words[6] = 0;
	}
	words[7] = 0;
}

/* An idle channel starts on the ring's first block. NEXT_CB is 0 until the channel has read that block. */
template <class Regs> static inline void
ringStart(Regs &r, uint64_t cbBus)
{
	r.wr(r.kind == KIND_DMA4 ? D4_NEXT_CB : NEXTCONBK, 0);
	r.wr(CONBLK_AD, ringBlockAddress(r.kind, cbBus));
	r.wr(CS, CS_ACTIVE | ringCS(r.kind));
}

/*
 * Clears INT, whose write also writes ACTIVE. The channel may have halted
 * since cs was read, and ACTIVE alone would start it again: while a stop is
 * under way HALT goes with it.
 */
template <class Regs> static inline void
ringAcknowledge(Regs &r, uint32_t cs, bool stopping)
{
	uint32_t active = cs & CS_ACTIVE;
	if (active && stopping && r.kind == KIND_DMA4) { active |= D4_CS_HALT; }
	r.wr(CS, CS_INT | active | ringCS(r.kind));
}

/* The period the channel is in; false on an error or outside the ring, with CS in *period. */
template <class Regs> static inline bool
ringPeriod(Regs &r, uint64_t cbBus, uint32_t count, uint32_t *period)
{
	uint32_t cs = r.rd(CS);
	uint32_t at = r.rd(CONBLK_AD) - ringBlockAddress(r.kind, cbBus), unit = r.kind == KIND_LEGACY ? CB_BYTES : 1;
	bool good = !(cs & (r.kind == KIND_DMA4 ? D4_CS_ERR : CS_ERROR)) && at % unit == 0 && at / unit < count;
	*period = good ? at / unit : cs;
	return good;
}

/* The offset of the byte the channel reads next; false if its source address is outside the ring. */
template <class Regs> static inline bool
ringPosition(Regs &r, uint64_t src, uint32_t length, uint32_t *offset)
{
	/* Before the first block is read the source address is an old one. */
	if (r.rd(r.kind == KIND_DMA4 ? D4_NEXT_CB : NEXTCONBK) == 0) {
		*offset = 0;
		return true;
	}
	uint32_t at = r.rd(r.kind == KIND_DMA4 ? D4_SRC : SOURCE_AD) - (uint32_t)src;
	*offset = at == length ? 0 : at;
	return at <= length;
}

/*
 * A stop: ringStop once, then ringIdle until it says true. Neither waits.
 *
 * DMA4: HALT ends the block, waits for the bus and clears ACTIVE. ABORT
 * would go on with the next block. The others have no HALT: paused, their
 * next block becomes 0, and ABORT then ends the chain. A pause between two
 * blocks can come before the next one is read, which brings its own next
 * block along, so this repeats until the block address is 0.
 *
 * late: these steps had their time, perhaps because the request line is
 * silent. The channel is paused, and reset once nothing of it is on the
 * bus. A reset with transactions under way can hang the bus, and it clears
 * their counts, so it is never the way out of those.
 */
enum { RING_HALT, RING_PAUSE, RING_ABORT, RING_QUIET, RING_RESET };

struct RingStop { uint32_t step, polls; };

template <class Regs> static inline void
ringStop(Regs &r, RingStop &s)
{
	s.polls = 0;
	if (r.kind != KIND_DMA4) {
		r.wr(CS, ringCS(r.kind));
		s.step = RING_PAUSE;
	} else if (r.rd(CS) & CS_ACTIVE) {
		r.wr(CS, D4_CS_HALT | CS_ACTIVE | ringCS(r.kind));
		s.step = RING_HALT;
	} else {
		s.step = RING_QUIET;
	}
}

template <class Regs> static inline bool
ringIdle(Regs &r, RingStop &s, bool late)
{
	bool dma4 = r.kind == KIND_DMA4, idle = false;
	uint32_t cs = r.rd(CS);
	uint32_t busy = dma4 ? D4_CS_HALT | CS_ACTIVE | D4_CS_BUSY | D4_CS_TRANSACTIONS :
	    CS_ACTIVE | CS_ABORT | CS_RESET | CS_WRITES_PENDING;
	uint32_t bus = dma4 ? (cs & D4_CS_TRANSACTIONS) | (r.rd(D4_DEBUG2) & (D4_DEBUG2_READS | D4_DEBUG2_WRITES)) :
	    (cs & CS_WRITES_PENDING) | (r.rd(DEBUG) & DEBUG_WRITES);

	switch (s.step) {
	case RING_HALT:
		idle = !(cs & busy) && bus == 0;
		if (!idle && !late && (cs & CS_ACTIVE) && !(cs & D4_CS_HALT)) {
			r.wr(CS, D4_CS_HALT | CS_ACTIVE | ringCS(r.kind));
		}
		break;
	case RING_PAUSE:
		if (r.rd(CONBLK_AD) == 0) {
			s.step = RING_ABORT;
		} else if (cs & CS_PAUSED) {
			r.wr(NEXTCONBK, 0);
			r.wr(CS, CS_ABORT | CS_ACTIVE | ringCS(r.kind));
			s.step = RING_ABORT;
			s.polls = 0;
		}
		break;
	case RING_ABORT:
		if (r.rd(CONBLK_AD) == 0) {
			idle = !(cs & busy) && bus == 0;
		} else if (!late && !(cs & CS_ABORT) && ++s.polls >= 4) {
			r.wr(CS, ringCS(r.kind));
			s.step = RING_PAUSE;
		}
		break;
	case RING_QUIET:
		/* Twice: a transaction may still have begun with the pause. */
		s.polls = bus == 0 ? s.polls + 1 : 0;
		if (s.polls >= 2) {
			r.wr(dma4 ? D4_DEBUG : CS, dma4 ? D4_DEBUG_RESET : CS_RESET);
			s.step = RING_RESET;
		}
		break;
	case RING_RESET:
		idle = !(cs & busy) && bus == 0 && !(dma4 && (r.rd(D4_DEBUG) & D4_DEBUG_RESET));
		break;
	}
	if (idle) {
		/* Without a block address no later write of ACTIVE can start it. */
		r.wr(CS, CS_INT | ringCS(r.kind));
		r.wr(CONBLK_AD, 0);
	} else if (late && s.step < RING_QUIET) {
		r.wr(CS, ringCS(r.kind));
		s.step = RING_QUIET;
		s.polls = 0;
	}
	return idle;
}

#endif /* _PIEDMA_BCM2835_H */
