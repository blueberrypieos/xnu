/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_CROS_EC_CORE_H
#define _IOKIT_CROS_EC_CORE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

enum {
	ECP_VERSION             = 3,
	ECP_HEADER              = 8,
	ECP_PIECE               = 32,
	ECP_DATA_MAX            = 240,
	ECP_FRAME               = 0xEC,
	ECP_PAST_END            = 0xED,
	ECP_BAD_DATA            = 0xFB,
	ECP_NOT_READY           = 0xFC,
	ECP_RECOVERY_US         = 200,
	ECP_ANSWER_US           = 200000,

	EC_HELLO                = 0x0001,
	EC_HELLO_ADDS           = 0x01020304,
	EC_GET_VERSION          = 0x0002,
	EC_COMMAND_VERSIONS     = 0x0008,
	EC_KEYBOARD_INFO        = 0x0061,
	EC_INFO_CURRENT         = 2,
	EC_NEXT_EVENT           = 0x0067,
	EC_BATTERY_STATIC       = 0x0600,
	EC_BATTERY_DYNAMIC      = 0x0601,

	EC_EVENT_KEYS           = 0,
	EC_EVENT_BUTTONS        = 3,
	EC_EVENT_SWITCHES       = 4,
	EC_EVENT_MORE           = 0x80,
	EC_BUTTON_POWER         = 1U << 0,
	EC_BUTTON_VOLUME_UP     = 1U << 1,
	EC_BUTTON_VOLUME_DOWN   = 1U << 2,
	EC_SWITCH_LID_OPEN      = 1U << 0,

	EC_OK                   = 0,
	EC_INVALID_COMMAND      = 1,
	EC_INVALID_PARAMETER    = 3,
	EC_INVALID_VERSION      = 6,
	EC_UNAVAILABLE          = 9,
	EC_BUSY                 = 16,
	EC_BUS_ERROR            = -1,
	EC_NOT_TAKEN            = -2,
	EC_NO_ANSWER            = -3,
	EC_BAD_ANSWER           = -4,
	EC_TOO_LONG             = -5,
	EC_REFUSED              = -6,
};

static inline bool
CrosECAllowed(uint16_t command, uint8_t version, const uint8_t *data, uint32_t length)
{
	if ((length && data == nullptr) || (version != 0 && command != EC_NEXT_EVENT)) {
		return false;
	}
	switch (command) {
	case EC_HELLO: return length == 4;
	case EC_GET_VERSION: return length == 0;
	case EC_COMMAND_VERSIONS: return length == 1 && data[0] == EC_NEXT_EVENT;
	case EC_KEYBOARD_INFO:
		return length == 2 && data[0] == EC_INFO_CURRENT &&
		       (data[1] == EC_EVENT_BUTTONS || data[1] == EC_EVENT_SWITCHES);
	case EC_NEXT_EVENT: return version <= 3 && length == 0;
	case EC_BATTERY_STATIC:
	case EC_BATTERY_DYNAMIC: return length == 1 && data[0] == 0;
	default: return false;
	}
}

static inline bool
CrosECRequestAllowed(const uint8_t *packet, unsigned bytes)
{
	if (bytes < ECP_HEADER || packet[0] != ECP_VERSION || packet[5] != 0) {
		return false;
	}
	unsigned length = packet[6] | packet[7] << 8;
	if (bytes < ECP_HEADER + length ||
	    !CrosECAllowed((uint16_t)(packet[2] | packet[3] << 8), packet[4], packet + ECP_HEADER, length)) {
		return false;
	}
	uint8_t sum = 0;
	for (unsigned i = 0; i < bytes; i++) {
		if (i >= ECP_HEADER + length && packet[i] != 0) {
			return false;
		}
		sum = (uint8_t)(sum + packet[i]);
	}
	return sum == 0;
}

template <class Bus> int
CrosECTransact(Bus &bus, uint16_t command, uint8_t version, const void *out, uint32_t outLength, void *in,
    uint32_t inMax, uint32_t *got)
{
	uint8_t packet[ECP_HEADER + ECP_DATA_MAX], piece[ECP_PIECE];
	*got = 0;
	if (outLength > ECP_DATA_MAX || inMax > ECP_DATA_MAX) {
		return EC_TOO_LONG;
	}
	if ((outLength && out == nullptr) || (inMax && in == nullptr)) {
		return EC_REFUSED;
	}
	const uint8_t header[ECP_HEADER] = {
		ECP_VERSION, 0, (uint8_t)command, (uint8_t)(command >> 8), version, 0, (uint8_t)outLength, (uint8_t)(outLength >> 8),
	};
	__builtin_memcpy(packet, header, sizeof(header));
	if (outLength != 0) {
		__builtin_memcpy(packet + ECP_HEADER, out, outLength);
	}
	if (!CrosECAllowed(command, version, packet + ECP_HEADER, outLength)) {
		return EC_REFUSED;
	}
	uint32_t length = ECP_HEADER + outLength;
	uint8_t sum = 0;
	for (uint32_t i = 0; i < length; i++) {
		sum = (uint8_t)(sum + packet[i]);
	}
	packet[1] = (uint8_t)-sum;

	bus.delay(ECP_RECOVERY_US);
	bus.begin();
	int result = EC_NO_ANSWER;
	for (uint32_t at = 0; at < length; at += ECP_PIECE) {
		uint32_t n = length - at < ECP_PIECE ? length - at : (uint32_t)ECP_PIECE;
		if (!bus.exchange(packet + at, piece, n)) {
			bus.end();
			return EC_BUS_ERROR;
		}
		for (uint32_t i = 0; i < n; i++) {
			if (piece[i] == ECP_PAST_END || piece[i] == ECP_BAD_DATA || piece[i] == ECP_NOT_READY) {
				bus.end();
				return EC_NOT_TAKEN;
			}
		}
	}

	uint32_t have = 0, want = ECP_HEADER;
	bool framed = false;
	uint64_t start = bus.now();
	while (have < want && bus.now() - start < ECP_ANSWER_US) {
		uint32_t n = framed && want - have < ECP_PIECE ? want - have : (uint32_t)ECP_PIECE;
		if (!bus.exchange(NULL, piece, n)) {
			result = EC_BUS_ERROR;
			break;
		}
		uint32_t i = 0;
		while (!framed && i < n) {
			framed = piece[i++] == ECP_FRAME;
		}
		if (!framed) {
			bus.delay(20);
			continue;
		}
		while (i < n && have < want) {
			packet[have++] = piece[i++];
			if (have == ECP_HEADER) {
				uint32_t data = packet[4] | (uint32_t)packet[5] << 8;
				if (packet[0] != ECP_VERSION || packet[6] || packet[7] || data > ECP_DATA_MAX) {
					bus.end();
					return EC_BAD_ANSWER;
				}
				want += data;
			}
		}
	}
	bus.end();
	if (have < want) {
		return result;
	}
	sum = 0;
	for (uint32_t i = 0; i < have; i++) {
		sum = (uint8_t)(sum + packet[i]);
	}
	if (sum != 0) {
		return EC_BAD_ANSWER;
	}
	result = packet[2] | packet[3] << 8;
	if (result == EC_OK) {
		if (have - ECP_HEADER > inMax) {
			return EC_TOO_LONG;
		}
		*got = have - ECP_HEADER;
		if (*got != 0) {
			__builtin_memcpy(in, packet + ECP_HEADER, *got);
		}
	}
	return result;
}

template <class Bus> int
CrosECCommand(Bus &bus, uint16_t command, uint8_t version, const void *out, uint32_t outLength, void *in,
    uint32_t inMax, uint32_t *got)
{
	int result = EC_NOT_TAKEN;
	for (unsigned i = 0; i < 5 && (result == EC_NOT_TAKEN || result == EC_BUSY); i++) {
		if (i != 0) {
			bus.delay(1000);
		}
		result = CrosECTransact(bus, command, version, out, outLength, in, inMax, got);
	}
	return result;
}

enum {
	BATTERY_EXTERNAL = 1 << 0, BATTERY_PRESENT = 1 << 1, BATTERY_CHARGING = 1 << 3, BATTERY_INVALID = 1 << 5,
};

enum { BAT_PERCENT, BAT_CHARGING, BAT_EXTERNAL, BAT_INSTALLED, BAT_FULL, BAT_VOLTAGE, BAT_CURRENT, BAT_REMAINING,
       BAT_NOW, BAT_CAPACITY, BAT_DESIGN, BAT_STATE, BAT_VALUES };

static inline uint16_t
CrosECWord(const uint8_t *data, unsigned offset)
{
	return (uint16_t)(data[offset] | data[offset + 1] << 8);
}

static inline void
CrosECReadBattery(const uint8_t *data, unsigned got, int *v)
{
	for (unsigned i = 0; i < BAT_VALUES; i++) {
		v[i] = -1;
	}
	if (got >= 10) {
		int flags = CrosECWord(data, 8);
		int millivolt = (int16_t)CrosECWord(data, 0), milliamp = (int16_t)CrosECWord(data, 2);
		int now = (int16_t)CrosECWord(data, 4), full = (int16_t)CrosECWord(data, 6);
		v[BAT_EXTERNAL] = (flags & BATTERY_EXTERNAL) != 0;
		v[BAT_INSTALLED] = (flags & BATTERY_PRESENT) != 0;
		v[BAT_CHARGING] = (flags & BATTERY_CHARGING) != 0;
		if (!(flags & BATTERY_PRESENT)) {
			v[BAT_FULL] = v[BAT_CHARGING] = v[BAT_STATE] = 0;
			return;
		}
		if (flags & BATTERY_INVALID) {
			v[BAT_CHARGING] = -1;
			return;
		}
		v[BAT_STATE] = v[BAT_CHARGING] ? 3 : 0;
		if (full > 0 && now >= 0 && millivolt > 0) {
			now = now < full ? now : full;
			v[BAT_VOLTAGE] = millivolt;
			v[BAT_CURRENT] = milliamp;
			v[BAT_NOW] = now;
			v[BAT_CAPACITY] = full;
			v[BAT_PERCENT] = (now * 100 + full / 2) / full;
			v[BAT_FULL] = v[BAT_EXTERNAL] && v[BAT_PERCENT] >= 100;
			if (v[BAT_FULL]) {
				v[BAT_STATE] = 4;
			}
			if (milliamp < 0) {
				v[BAT_REMAINING] = now * 60 / -milliamp;
			} else if (milliamp > 0 && v[BAT_CHARGING]) {
				v[BAT_REMAINING] = (full - now) * 60 / milliamp;
			}
		}
	}
}

class CrosECKeys
{
public:
	enum { kColumns = 18, kRows = 8 };

private:
	uint16_t map[kColumns][kRows];
	uint8_t mapped[kColumns];
	uint8_t now[kColumns];
	bool ghosts;

public:
	bool
	setMap(const uint32_t *entries, uint32_t count, bool ghostFilter, uint32_t maxCode)
	{
		__builtin_memset(this, 0, sizeof(*this));
		ghosts = ghostFilter;
		bool ok = true;
		for (uint32_t i = 0; i < count; i++) {
			uint32_t row = entries[i] >> 24, column = entries[i] >> 16 & 0xFF, code = entries[i] & 0xFFFF;
			if (row >= kRows || column >= kColumns || code == 0 || code > maxCode) {
				ok = false;
				continue;
			}
			map[column][row] = (uint16_t)code;
			mapped[column] |= (uint8_t)(1U << row);
		}
		return ok;
	}

	uint16_t keyAt(uint32_t column, uint32_t row) const { return map[column][row]; }

	bool
	ghosting(const uint8_t *state) const
	{
		for (unsigned a = 0; a < kColumns; a++) {
			for (unsigned b = a + 1; b < kColumns; b++) {
				uint8_t common = state[a] & mapped[a] & state[b] & mapped[b];
				if (common & (common - 1)) {
					return true;
				}
			}
		}
		return false;
	}

	template <class Keys> bool
	update(const uint8_t *state, uint32_t length, Keys &keys)
	{
		if (length == 0 || length > kColumns) {
			return false;
		}
		uint8_t next[kColumns] = {};
		__builtin_memcpy(next, state, length);
		if (ghosts && ghosting(next)) {
			return false;
		}
		bool changed = false;
		for (int down = 0; down < 2; down++) {
			for (unsigned c = 0; c < kColumns; c++) {
				uint8_t bits = (uint8_t)((next[c] ^ now[c]) & (down ? next[c] : now[c]));
				for (unsigned row = 0; row < kRows; row++) {
					if ((bits & 1U << row) && map[c][row] != 0) {
						keys.push(map[c][row], down != 0);
						changed = true;
					}
				}
			}
		}
		__builtin_memcpy(now, next, sizeof(now));
		return changed;
	}
};

#endif
