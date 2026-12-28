/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_RK817_CODEC_H
#define _PIE_RK817_CODEC_H

#include <stdint.h>

/*
 * callPlatformFunction(kPieRK817Codec, true, &request, NULL, NULL, NULL) on
 * the RK817 service, which the caller retains. It sleeps, so use thread
 * context. Set version to kPieRK817CodecVersion, size to sizeof(request)
 * and reserved to 0. write is 1 to write values, 0 to read them. A request
 * is one transfer of count registers from first on, 1 to 16 of them, all
 * from 0x12 to 0x4f.
 *
 * While BOOST feeds the USB socket, one request at most is served in each
 * pause of the charger's check, about every 50 ms. So put registers that
 * follow each other into one request.
 *
 * In a suspend no request waits for a slot. Requests are refused from the
 * suspend's start until BOOST has read off, and then served at once. So they
 * can be made in every IOPlatformSleepAction and IOPlatformWakeAction, which
 * run only after BOOST has read off and before it may come on again. In
 * between the codec loses its supply, so write all its registers again after
 * the wake. A suspend that does not happen runs neither action. Where the
 * driver does not switch BOOST, requests are served throughout. If it could
 * not start its checks and BOOST did not read off, no slot comes until BOOST
 * does, and there is no suspend.
 *
 * kIOReturnBadArgument for any other request. kIOReturnNotReady once the
 * driver stops, the system halts or restarts, or while a suspend refuses
 * requests. kIOReturnBusy when no slot came within 1 s. Otherwise the bus's
 * result: a transfer that fails ends within 17.68 ms on the 100 kHz bus.
 * values are set only by a read that succeeds. After a write that failed,
 * some registers may be written.
 */
#define kPieRK817Codec "PieRK817Codec"
#define kPieRK817CodecVersion 1U
#define kPieRK817CodecValues 16U

struct PieRK817CodecRequest {
	uint32_t version, size;
	uint8_t first, count, write, reserved;
	uint8_t values[kPieRK817CodecValues];
};

#endif
