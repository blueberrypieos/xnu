/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 *
 * The Broadcom DMA channels' registers, and what a ring needs of them:
 * its control blocks, where it is, and the steps that stop it. Nothing
 * here needs the kernel. Regs has the channel's kind, the bits that its CS
 * holds all the time (held), and rd(offset) and wr(offset, value) for its
 * registers.
 */

#ifndef _PIEDMA_BCM2835_H
#define _PIEDMA_BCM2835_H

#include <stdint.h>

enum {
	KIND_LEGACY, KIND_DMA4, KIND_2712,
	FLAG_LITE = 1U << 0,
	FLAG_PROT = 1U << 1,          /* a ring sets D4_CS_PROT */
	CELL_PRIORITIES = 0xffU << 16,  /* of a dmas cell: a ring's priority on the bus, and in a panic, as in every CS */

	/* Legacy and LITE. */
	CS = 0x00, CONBLK_AD = 0x04, SOURCE_AD = 0x0c, NEXTCONBK = 0x1c, DEBUG = 0x20,
	CS_ACTIVE = 1U << 0, CS_END = 1U << 1, CS_INT = 1U << 2, CS_ERROR = 1U << 8,
	/* The datasheet says that ABORT and RESET cannot be read, nor DMA4's RESET. */
	CS_PAUSED = 1U << 4, CS_WRITES_PENDING = 1U << 6, CS_WAIT_FOR_WRITES = 1U << 28, CS_ABORT = 1U << 30, CS_RESET = 1U << 31,
	TI_INTEN = 1U << 0, TI_WAIT_RESP = 1U << 3, TI_DEST_INC = 1U << 4, TI_DEST_DREQ = 1U << 6,
	TI_SRC_INC = 1U << 8, TI_SRC_DREQ = 1U << 10, TI_PERMAP_SHIFT = 16,
	DEBUG_LITE = 1U << 28, DEBUG_WRITES = 0xfU << 4, DEBUG_ERRORS = 7U,

	/* DMA4. */
	D4_CS = 0x00, D4_CB = 0x04, D4_DEBUG = 0x0c, D4_SRC = 0x14, D4_NEXT_CB = 0x28, D4_DEBUG2 = 0x2c,
	D4_CS_ERR = 1U << 10, D4_CS_PROT = 3U << 8, D4_CS_BUSY = 1U << 24, D4_CS_TRANSACTIONS = 1U << 25,
	D4_CS_HALT = 1U << 31,
	D4_TI_INTEN = 1U << 0, D4_TI_WAIT_RESP = 1U << 2, D4_TI_WAIT_RD_RESP = 1U << 3,
	D4_TI_PERMAP_SHIFT = 9, D4_TI_S_DREQ = 1U << 14, D4_TI_D_DREQ = 1U << 15,
	D4_INFO_INC = 1U << 12, D4_DEBUG_RESET = 1U << 23, D4_DEBUG_SETTINGS = 0xfU << 8,
	D4_DEBUG2_READS = 0x1ffU << 16, D4_DEBUG2_WRITES = 0x1ffU,

	CB_BYTES = 32,
	LITE_MAX = 65532,
	NORMAL_MAX = 0x3ffffffc,      /* TXFR_LEN's and LEN's 30 bits, whole words */
	LEGACY_RAM_BUS = 0xc0000000U,
	PERIPH_CPU = 0xfc000000U, PERIPH_END = 0xff800000U, PERIPH_LEGACY_BUS = 0x7c000000U,
};

/* Everything a ring's CS holds besides ACTIVE. */
template <class Regs> static inline uint32_t
ringCS(const Regs &r)
{
	return CS_WAIT_FOR_WRITES | r.held;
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
	r.wr(CS, CS_ACTIVE | ringCS(r));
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
	r.wr(CS, CS_INT | active | ringCS(r));
}

/*
 * The period that has not ended yet; false on an error or outside the ring,
 * with CS in *period. The older engines have the next block's address while
 * the last write is under way, and read that block only afterwards: until
 * then NEXTCONBK is the same address. It is read last, so the writes that
 * were seen are the old block's.
 */
template <class Regs> static inline bool
ringPeriod(Regs &r, uint64_t cbBus, uint32_t count, uint32_t *period)
{
	bool dma4 = r.kind == KIND_DMA4;
	uint32_t block = r.rd(CONBLK_AD), cs = r.rd(CS);
	uint32_t at = block - ringBlockAddress(r.kind, cbBus), unit = r.kind == KIND_LEGACY ? CB_BYTES : 1;
	if ((cs & (dma4 ? D4_CS_ERR : CS_ERROR)) || at % unit != 0 || at / unit >= count) {
		*period = cs;
		return false;
	}
	at /= unit;
	if (!dma4 && ((cs & CS_WRITES_PENDING) || (r.rd(DEBUG) & DEBUG_WRITES)) && r.rd(NEXTCONBK) == block) {
		at = (at + count - 1) % count;
	}
	*period = at;
	return true;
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
 * A stop: ringStop once, then ringIdle until it says true. Neither waits,
 * and neither resets: a reset with something under way can hang the bus.
 *
 * DMA4: HALT ends the block, waits for the bus and clears ACTIVE. ABORT
 * would go on with the next block. A HALT that does not end is never idle.
 *
 * The others have no HALT: paused, their next block becomes 0, and ABORT
 * then ends the chain. The proof is the block address 0, which the channel
 * has only at the end of its chain. A pause can come before a block is read,
 * which brings its own next block along, so this repeats until then.
 *
 * The datasheet does not agree with itself on PAUSED: set when ACTIVE is
 * cleared, but 0 after a reset. So it only makes the stop faster. Without it
 * a cleared ACTIVE counts after some looks.
 */
enum { RING_OVER, RING_HALT, RING_PAUSE, RING_ABORT, RING_LOOKS = 4 };

struct RingStop { uint32_t step, polls; };

/* No transfer and nothing on the bus, as far as the registers tell. */
template <class Regs> static inline bool
ringQuiet(Regs &r, uint32_t cs)
{
	if (r.kind == KIND_DMA4) {
		return !(cs & (D4_CS_HALT | CS_ACTIVE | D4_CS_BUSY | D4_CS_TRANSACTIONS)) &&
		       !(r.rd(D4_DEBUG2) & (D4_DEBUG2_READS | D4_DEBUG2_WRITES));
	}
	return !(cs & (CS_ACTIVE | CS_WRITES_PENDING)) && !(r.rd(DEBUG) & DEBUG_WRITES);
}

/* An idle channel: nothing of the last use stays. */
template <class Regs> static inline void
ringClear(Regs &r)
{
	/* The error flags stay until they are written, or DMA4's read. */
	if (r.kind == KIND_DMA4) { r.rd(D4_DEBUG); } else { r.wr(DEBUG, DEBUG_ERRORS); }
	/* Without a block address no later write of ACTIVE can start it. */
	r.wr(CS, CS_INT | ringCS(r));
	r.wr(CONBLK_AD, 0);
}

template <class Regs> static inline void
ringStop(Regs &r, RingStop &s)
{
	s.polls = 0;
	if (r.kind != KIND_DMA4) {
		r.wr(CS, ringCS(r));
		s.step = RING_PAUSE;
	} else {
		if (r.rd(CS) & CS_ACTIVE) { r.wr(CS, D4_CS_HALT | CS_ACTIVE | ringCS(r)); }
		s.step = RING_HALT;
	}
}

template <class Regs> static inline bool
ringIdle(Regs &r, RingStop &s)
{
	uint32_t cs = r.rd(CS);
	bool idle = ringQuiet(r, cs) && (s.step == RING_HALT || r.rd(CONBLK_AD) == 0);

	if (idle) {
		ringClear(r);
		s.step = RING_OVER;
	} else if (s.step == RING_HALT) {
		if ((cs & CS_ACTIVE) && !(cs & D4_CS_HALT)) {
			r.wr(CS, D4_CS_HALT | CS_ACTIVE | ringCS(r));
		}
	} else if (s.step == RING_PAUSE) {
		if ((cs & CS_PAUSED) || ++s.polls >= RING_LOOKS) {
			r.wr(NEXTCONBK, 0);
			r.wr(CS, CS_ABORT | CS_ACTIVE | ringCS(r));
			s.step = RING_ABORT;
			s.polls = 0;
		}
	} else if (++s.polls >= RING_LOOKS) {
		ringStop(r, s);
	}
	return idle;
}

/*
 * Before a start: whether the channel is idle; then it is cleared, and DMA4 is
 * reset as before a single transfer. It only looks at one that is not: a
 * channel at work here is nobody's. used: the channel has worked for this
 * driver, which let it go only when it was idle, so an old block address on an
 * older engine is no transfer.
 */
template <class Regs> static inline bool
ringTake(Regs &r, bool used)
{
	bool dma4 = r.kind == KIND_DMA4, idle = ringQuiet(r, r.rd(CS)) && (dma4 || used || r.rd(CONBLK_AD) == 0);
	if (idle) {
		ringClear(r);
		if (dma4) { r.wr(D4_DEBUG, (r.rd(D4_DEBUG) & D4_DEBUG_SETTINGS) | D4_DEBUG_RESET); }
	}
	return idle;
}

/* Whether a ring can start: idle still, and without an error. */
template <class Regs> static inline bool
ringReady(Regs &r)
{
	uint32_t cs = r.rd(CS);
	return ringQuiet(r, cs) && !(cs & (r.kind == KIND_DMA4 ? D4_CS_ERR : CS_ERROR));
}

#endif /* _PIEDMA_BCM2835_H */
