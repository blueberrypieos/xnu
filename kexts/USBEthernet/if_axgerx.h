/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2013-2014 Kevin Lo
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */
/* Modified 2026-12-22: axge_rx_frame of if_axge.c as a walk over a buffer whose lengths are checked first. */

struct axge_rx_walk {
	const uint8_t *buf;
	uint32_t hdr;
	uint32_t count;
	uint32_t pos;
};

static inline uint32_t
axge_rx_word(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static inline bool
axge_rx_begin(struct axge_rx_walk *w, const uint8_t *buf, uint32_t length)
{
	if (length < 4) {
		return false;
	}
	uint32_t trailer = axge_rx_word(buf + length - 4);
	uint32_t count = trailer & 0xffff;
	uint32_t end = trailer >> 16;
	if (end > length - 4 || count > (length - 4 - end) / 4) {
		return false;
	}
	uint32_t pos = 0;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t len = AXGE_RXBYTES(axge_rx_word(buf + end + i * 4));
		uint32_t room = (len + 7) & ~7U;
		if (room > end - pos) {
			return false;
		}
		pos += room;
	}
	if (pos != end) {
		return false;
	}
	w->buf = buf;
	w->hdr = end;
	w->count = count;
	w->pos = 0;
	return true;
}

static inline bool
axge_rx_next(struct axge_rx_walk *w, uint32_t *offset, uint32_t *length, uint32_t *status)
{
	while (w->count > 0) {
		uint32_t st = axge_rx_word(w->buf + w->hdr);
		uint32_t len = AXGE_RXBYTES(st);
		w->hdr += 4;
		w->count--;
		if (len == 0) {
			continue;
		}
		*offset = w->pos;
		*length = len;
		*status = st;
		w->pos += (len + 7) & ~7U;
		return true;
	}
	return false;
}
