/*
 * Copyright (c) 2017 Mark Kettenis <kettenis@openbsd.org>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 * Modified 2026-11-29: Isolate RK3568 conversion data for PIE.
 * Modified 2026-11-29: Use an explicit C++ null output pointer.
 * Modified 2026-12-15: Convert shutdown temperatures to RK3568 codes.
 */

#ifndef _PIE_RK3568_THERMAL_H
#define _PIE_RK3568_THERMAL_H

#include <stdint.h>

struct RK3568ThermalEntry { int32_t temp, code; };

static const struct RK3568ThermalEntry RK3568ThermalTable[] = {
	{ -40000, 1584 },
	{ -35000, 1620 },
	{ -30000, 1652 },
	{ -25000, 1688 },
	{ -20000, 1720 },
	{ -15000, 1756 },
	{ -10000, 1788 },
	{  -5000, 1824 },
	{      0, 1856 },
	{   5000, 1892 },
	{  10000, 1924 },
	{  15000, 1956 },
	{  20000, 1992 },
	{  25000, 2024 },
	{  30000, 2060 },
	{  35000, 2092 },
	{  40000, 2128 },
	{  45000, 2160 },
	{  50000, 2196 },
	{  55000, 2228 },
	{  60000, 2264 },
	{  65000, 2300 },
	{  70000, 2332 },
	{  75000, 2368 },
	{  80000, 2400 },
	{  85000, 2436 },
	{  90000, 2468 },
	{  95000, 2500 },
	{ 100000, 2536 },
	{ 105000, 2572 },
	{ 110000, 2604 },
	{ 115000, 2636 },
	{ 120000, 2672 },
	{ 125000, 2704 },
};


static inline bool
RK3568ThermalCode(int32_t milli_celsius, uint32_t *code)
{
    const unsigned count = sizeof(RK3568ThermalTable) / sizeof(RK3568ThermalTable[0]);
    if (code == nullptr || milli_celsius < RK3568ThermalTable[0].temp) return false;
    for (unsigned i = 1; i < count; ++i) {
        const RK3568ThermalEntry &a = RK3568ThermalTable[i - 1];
        const RK3568ThermalEntry &b = RK3568ThermalTable[i];
        if (milli_celsius <= b.temp) {
            *code = a.code + (milli_celsius - a.temp) * (b.code - a.code) / (b.temp - a.temp);
            return true;
        }
    }
    return false;
}

struct RK3568ThermalProgress {
    bool busy;
    unsigned completed;
};

static inline bool
RK3568ThermalAdvanced(struct RK3568ThermalProgress *progress, bool busy)
{
    if (progress->busy && !busy && progress->completed < 2) ++progress->completed;
    progress->busy = busy;
    return progress->completed == 2;
}

static inline bool
RK3568ThermalConvert(uint32_t code, int32_t *milli_celsius)
{
    const unsigned count = sizeof(RK3568ThermalTable) / sizeof(RK3568ThermalTable[0]);
    if (milli_celsius == nullptr || code < (uint32_t)RK3568ThermalTable[0].code ||
        code > (uint32_t)RK3568ThermalTable[count - 1].code) return false;
    for (unsigned i = 1; i < count; ++i) {
        const RK3568ThermalEntry &a = RK3568ThermalTable[i - 1];
        const RK3568ThermalEntry &b = RK3568ThermalTable[i];
        if (code <= (uint32_t)b.code) {
            *milli_celsius = a.temp + (int32_t)((int64_t)(code - a.code) *
                (b.temp - a.temp) / (b.code - a.code));
            return true;
        }
    }
    return false;
}

#endif
