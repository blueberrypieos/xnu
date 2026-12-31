/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_I2C_TOUCHPAD_CORE_H
#define _IOKIT_I2C_TOUCHPAD_CORE_H

#include <stdbool.h>
#include <stdint.h>

enum {
	TP_FINGERS              = 10,
	TP_REPORT_MAX           = 256,
	TP_DESCRIPTOR_MAX       = 4096,
	TP_HID_DESCRIPTOR       = 30,

	TP_PAGE_DESKTOP         = 0x01,
	TP_PAGE_BUTTON          = 0x09,
	TP_PAGE_DIGITIZER       = 0x0D,
	TP_X                    = TP_PAGE_DESKTOP << 16 | 0x30,
	TP_Y                    = TP_PAGE_DESKTOP << 16 | 0x31,
	TP_BUTTON               = TP_PAGE_BUTTON << 16 | 0x01,
	TP_TOUCHPAD             = TP_PAGE_DIGITIZER << 16 | 0x05,
	TP_CONFIGURATION        = TP_PAGE_DIGITIZER << 16 | 0x0E,
	TP_FINGER               = TP_PAGE_DIGITIZER << 16 | 0x22,
	TP_PRESSURE             = TP_PAGE_DIGITIZER << 16 | 0x30,
	TP_TIP                  = TP_PAGE_DIGITIZER << 16 | 0x42,
	TP_CONFIDENCE           = TP_PAGE_DIGITIZER << 16 | 0x47,
	TP_CONTACT              = TP_PAGE_DIGITIZER << 16 | 0x51,
	TP_MODE                 = TP_PAGE_DIGITIZER << 16 | 0x52,
	TP_COUNT                = TP_PAGE_DIGITIZER << 16 | 0x54,
	TP_COUNT_MAX            = TP_PAGE_DIGITIZER << 16 | 0x55,
	TP_SCAN_TIME            = TP_PAGE_DIGITIZER << 16 | 0x56,
	TP_SURFACE_SWITCH       = TP_PAGE_DIGITIZER << 16 | 0x57,
	TP_BUTTON_SWITCH        = TP_PAGE_DIGITIZER << 16 | 0x58,
	TP_PAD_TYPE             = TP_PAGE_DIGITIZER << 16 | 0x59,
	TP_MODE_TOUCHPAD        = 3,

	TP_CMD_RESET            = 0x0100,
	TP_CMD_GET_REPORT       = 0x0200,
	TP_CMD_SET_REPORT       = 0x0300,
	TP_CMD_POWER_ON         = 0x0800,
	TP_FEATURE              = 3 << 4,
};

struct TPField {
	uint32_t bit;
	uint8_t size;
	uint8_t report;
};

struct TPLayout {
	const char *problem;
	uint8_t report, fingers, buttons;
	uint32_t length;
	struct { struct TPField tip, confidence, contact, x, y, pressure; } finger[TP_FINGERS];
	struct TPField count, scanTime, button[3], mode, surfaceSwitch, buttonSwitch, countMax, padType;
	int32_t xMax, yMax, pressureMax;
	uint32_t xPerMM, yPerMM;
};

struct TPTouch {
	uint8_t contact;
	bool palm;
	int32_t x, y, pressure;
};

struct TPState {
	uint64_t deadline;
	unsigned touches, remaining;
	uint32_t scanTime;
	struct TPTouch touch[TP_FINGERS];
	uint8_t buttons;
};

static inline uint32_t
TPBits(const uint8_t *data, uint32_t length, struct TPField field)
{
	uint32_t value = 0;
	for (uint32_t i = 0; i < field.size && i < 32; i++) {
		uint32_t bit = field.bit + i;
		if (bit / 8 < length && (data[bit / 8] >> bit % 8 & 1)) {
			value |= 1U << i;
		}
	}
	return value;
}

class TPDescriptor
{
	struct Globals {
		uint32_t page, id, size, count, unit;
		int32_t minimum, maximum, physicalMinimum, physicalMaximum;
		int8_t exponent;
	} g, stack[4];
	uint32_t usages[32], usageMinimum, usageMaximum, bits[2][256];
	unsigned usageCount, depth, stacked, fingerDepth;
	bool ranged;
	uint32_t application;

	uint32_t
	usage(uint32_t index)
	{
		if (index < usageCount) {
			return usages[index];
		}
		if (ranged && usageMinimum + index <= usageMaximum) {
			return usageMinimum + index;
		}
		return usageCount != 0 ? usages[usageCount - 1] : 0;
	}

	uint32_t
	perMM(void)
	{
		int64_t steps = (int64_t)g.maximum - g.minimum, length = (int64_t)g.physicalMaximum - g.physicalMinimum;
		if ((g.unit != 0x11 && g.unit != 0x13) || length <= 0 || steps <= 0 || g.exponent > 0 ||
		    g.exponent < -6) {
			return 0;
		}
		steps *= g.unit == 0x11 ? 1000 : 394;
		length *= 10000;
		for (int i = g.exponent; i < 0; i++) {
			steps *= 10;
		}
		int64_t result = (steps + length / 2) / length;
		return result <= 1000 ? (uint32_t)result : 0;
	}

	void
	field(struct TPLayout &l, bool feature, uint32_t what, struct TPField f)
	{
		if (feature) {
			struct TPField *to = what == TP_MODE ? &l.mode : what == TP_SURFACE_SWITCH ? &l.surfaceSwitch :
			    what == TP_BUTTON_SWITCH ? &l.buttonSwitch : what == TP_COUNT_MAX ? &l.countMax :
			    what == TP_PAD_TYPE ? &l.padType : nullptr;
			if (to != nullptr && to->size == 0) {
				*to = f;
			}
			return;
		}

		if (application != TP_TOUCHPAD || (l.fingers != 0 && l.report != f.report)) {
			return;
		}
		if (fingerDepth != 0 && l.fingers != 0) {
			auto &finger = l.finger[l.fingers - 1];
			struct TPField *to = what == TP_TIP ? &finger.tip : what == TP_CONFIDENCE ? &finger.confidence :
			    what == TP_CONTACT ? &finger.contact : what == TP_X ? &finger.x : what == TP_Y ? &finger.y :
			    what == TP_PRESSURE ? &finger.pressure : nullptr;
			if (to == nullptr || to->size != 0) {
				return;
			}
			*to = f;
			if (l.fingers == 1 && what == TP_X) {
				l.xMax = g.maximum;
				l.xPerMM = perMM();
			} else if (l.fingers == 1 && what == TP_Y) {
				l.yMax = g.maximum;
				l.yPerMM = perMM();
			} else if (l.fingers == 1 && what == TP_PRESSURE) {
				l.pressureMax = g.maximum;
			}
		} else if (what == TP_COUNT && l.count.size == 0) {
			l.count = f;
		} else if (what == TP_SCAN_TIME && l.scanTime.size == 0) {
			l.scanTime = f;
		} else if (what >= TP_BUTTON && what < TP_BUTTON + 3 && l.button[what - TP_BUTTON].size == 0) {
			l.button[what - TP_BUTTON] = f;
			l.buttons |= 1U << (what - TP_BUTTON);
		}
	}

	bool
	mainItem(struct TPLayout &l, uint32_t tag, uint32_t value)
	{
		if (tag == 0xA0) {
			if (++depth > 16) {
				return false;
			}
			if (depth == 1) {
				application = usage(0);
			} else if (application == TP_TOUCHPAD && fingerDepth == 0 && usage(0) == TP_FINGER) {
				if (l.fingers == 0) {
					l.report = (uint8_t)g.id;
				}
				if (l.report == g.id && l.fingers < TP_FINGERS) {
					l.fingers++;
					fingerDepth = depth;
				}
			}
		} else if (tag == 0xC0) {
			if (depth == 0) {
				return false;
			}
			if (fingerDepth == depth) {
				fingerDepth = 0;
			}
			depth--;
		} else if (tag == 0x80 || tag == 0xB0) {
			bool feature = tag == 0xB0;
			uint32_t &at = bits[feature][g.id];
			if (g.count > 0x10000 || g.size > 0x10000 || (uint64_t)at + (uint64_t)g.count * g.size > 0x80000) {
				return false;
			}

			for (uint32_t i = 0; (value & 3) == 2 && g.size != 0 && g.size <= 32 && i < g.count && i < 64; i++) {
				struct TPField f = { at + i * g.size, (uint8_t)g.size, (uint8_t)g.id };
				field(l, feature, usage(i), f);
			}
			at += g.count * g.size;
		}
		usageCount = 0;
		ranged = false;
		usageMinimum = usageMaximum = 0;
		return true;
	}

public:
	bool
	parse(const uint8_t *data, uint32_t length, struct TPLayout *layout)
	{
		struct TPLayout &l = *layout;
		__builtin_memset(static_cast<void *>(this), 0, sizeof(*this));
		l = TPLayout();
		l.problem = "its report descriptor is broken";
		for (uint32_t i = 0; i < length;) {
			uint32_t head = data[i++], size = (head & 3) == 3 ? 4 : head & 3, value = 0;
			if (head == 0xFE || size > length - i) {
				return false;
			}
			for (uint32_t k = 0; k < size; k++) {
				value |= (uint32_t)data[i + k] << k * 8;
			}
			i += size;
			int32_t whole = size == 1 ? (int8_t)value : size == 2 ? (int16_t)value : (int32_t)value;
			switch (head & 0xFC) {
			case 0x80: case 0x90: case 0xA0: case 0xB0: case 0xC0:
				if (!mainItem(l, head & 0xFC, value)) {
					return false;
				}
				break;
			case 0x04: g.page = value; break;
			case 0x14: g.minimum = whole; break;

			case 0x24: g.maximum = g.minimum >= 0 && size < 4 ? (int32_t)value : whole; break;
			case 0x34: g.physicalMinimum = whole; break;
			case 0x44: g.physicalMaximum = g.physicalMinimum >= 0 && size < 4 ? (int32_t)value : whole; break;
			case 0x54: g.exponent = (int8_t)((value & 0xF) ^ 8) - 8; break;
			case 0x64: g.unit = value; break;
			case 0x74: g.size = value; break;
			case 0x84:
				if (value == 0 || value > 0xFF) {
					return false;
				}
				g.id = value;
				break;
			case 0x94: g.count = value; break;
			case 0xA4:
				if (stacked == 4) {
					return false;
				}
				stack[stacked++] = g;
				break;
			case 0xB4:
				if (stacked == 0) {
					return false;
				}
				g = stack[--stacked];
				break;
			case 0x08:
				if (usageCount < sizeof(usages) / sizeof(usages[0])) {
					usages[usageCount++] = size == 4 ? value : g.page << 16 | value;
				}
				break;
			case 0x18: usageMinimum = size == 4 ? value : g.page << 16 | value; ranged = true; break;
			case 0x28: usageMaximum = size == 4 ? value : g.page << 16 | value; break;
			}
		}
		if (depth != 0 || stacked != 0) {
			return false;
		}
		l.length = (bits[0][l.report] + 7) / 8;
		if (l.fingers == 0) {
			l.problem = "it is not a precision touchpad";
			return false;
		}
		for (unsigned i = 0; i < l.fingers; i++) {
			if (l.finger[i].tip.size == 0 || l.finger[i].x.size == 0 || l.finger[i].y.size == 0 ||
			    (l.finger[i].contact.size == 0 && l.fingers > 1)) {
				l.problem = "its report lacks a finger's place";
				return false;
			}
		}
		if (l.xMax <= 0 || l.yMax <= 0 || l.report == 0 || l.length == 0 || l.length + 3 > TP_REPORT_MAX) {
			l.problem = "its report makes no sense";
			return false;
		}
		l.problem = nullptr;
		return true;
	}

	uint32_t featureLength(uint8_t report) { return (bits[1][report] + 7) / 8; }
};

static inline bool
TPRead(const struct TPLayout &l, const uint8_t *data, uint32_t length, struct TPState *state)
{
	if (length < l.length) {
		return false;
	}
	TPState next = {};
	uint32_t count = l.count.size != 0 ? TPBits(data, length, l.count) : l.fingers;
	if (count > TP_FINGERS) {
		return false;
	}
	if (l.scanTime.size && l.scanTime.report == l.report) {
		next.scanTime = TPBits(data, length, l.scanTime);
		if (!count && state->remaining && state->scanTime == next.scanTime) {
			next = *state;
			count = state->remaining;
		}
		next.remaining = count > l.fingers ? count - l.fingers : 0;
	}
	for (uint32_t i = 0; i < l.fingers && i < count; i++) {
		const auto &f = l.finger[i];
		if (TPBits(data, length, f.tip) == 0) {
			continue;
		}
		struct TPTouch &t = next.touch[next.touches];
		uint32_t id = TPBits(data, length, f.contact);
		if (id > 255) {
			return false;
		}
		for (unsigned j = 0; j < next.touches; j++) {
			if (next.touch[j].contact == id) {
				return false;
			}
		}
		t.contact = (uint8_t)id;
		next.touches++;
		t.palm = f.confidence.size != 0 && TPBits(data, length, f.confidence) == 0;
		int64_t x = TPBits(data, length, f.x), y = TPBits(data, length, f.y), p = TPBits(data, length, f.pressure);
		t.x = (int32_t)(x < l.xMax ? x : l.xMax);
		t.y = (int32_t)(y < l.yMax ? y : l.yMax);
		t.pressure = (int32_t)(p < l.pressureMax ? p : l.pressureMax);
	}
	for (unsigned i = 0; i < 3; i++) {
		next.buttons |= (TPBits(data, length, l.button[i]) != 0 ? 1U : 0) << i;
	}
	*state = next;
	return true;
}

struct TPDevice {
	uint16_t descriptorLength, descriptorAt, inputLength, commandAt, dataAt, vendor, product, version;
};

template <class Bus> class TPProtocol
{
	Bus &b;

	static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

	int
	command(uint16_t what)
	{
		uint8_t out[4] = { (uint8_t)d.commandAt, (uint8_t)(d.commandAt >> 8), (uint8_t)what, (uint8_t)(what >> 8) };
		return b.transfer(out, sizeof(out), nullptr, 0);
	}

	uint32_t
	head(uint8_t *out, uint16_t what, uint8_t id)
	{
		uint32_t n = 0;
		out[n++] = (uint8_t)d.commandAt;
		out[n++] = (uint8_t)(d.commandAt >> 8);
		out[n++] = TP_FEATURE | (id < 15 ? id : 15);
		out[n++] = (uint8_t)(what >> 8);
		if (id >= 15) {
			out[n++] = id;
		}
		out[n++] = (uint8_t)d.dataAt;
		out[n++] = (uint8_t)(d.dataAt >> 8);
		return n;
	}

public:
	struct TPDevice d;

	explicit TPProtocol(Bus &bus) : b(bus), d() {}

	const char *
	find(uint16_t descriptorAddress)
	{
		uint8_t out[2] = { (uint8_t)descriptorAddress, (uint8_t)(descriptorAddress >> 8) }, in[TP_HID_DESCRIPTOR];
		if (b.transfer(out, sizeof(out), in, sizeof(in)) != 0) {
			return "no answer";
		}
		d.descriptorLength = get16(in + 4);
		d.descriptorAt = get16(in + 6);
		d.inputLength = get16(in + 10);
		d.commandAt = get16(in + 16);
		d.dataAt = get16(in + 18);
		d.vendor = get16(in + 20);
		d.product = get16(in + 22);
		d.version = get16(in + 24);
		if (get16(in) != TP_HID_DESCRIPTOR || get16(in + 2) != 0x0100) {
			return "not a HID over I2C device, or a newer kind";
		}
		if (d.descriptorLength == 0 || d.descriptorLength > TP_DESCRIPTOR_MAX || d.inputLength < 4 ||
		    d.inputLength > TP_REPORT_MAX) {
			return "its sizes make no sense";
		}
		return nullptr;
	}

	bool
	readDescriptor(uint8_t *into)
	{
		uint8_t out[2] = { (uint8_t)d.descriptorAt, (uint8_t)(d.descriptorAt >> 8) };
		return b.transfer(out, sizeof(out), into, d.descriptorLength) == 0;
	}

	int powerOn(void) { return command(TP_CMD_POWER_ON); }

	int reset(void) { return command(TP_CMD_RESET); }

	int
	getFeature(struct TPField field, uint32_t length)
	{
		uint8_t out[8], in[64];
		if (field.size == 0 || length > sizeof(in) - 3) {
			return -1;
		}
		uint32_t n = head(out, TP_CMD_GET_REPORT, field.report);
		if (b.transfer(out, n, in, length + 3) != 0 || get16(in) != length + 3 || in[2] != field.report) {
			return -1;
		}
		return (int)TPBits(in + 3, length, field);
	}

	bool
	setFeature(struct TPField field, uint32_t value, struct TPField other, uint32_t otherValue, uint32_t length)
	{
		uint8_t out[64] = {};
		if (field.size == 0 || length > sizeof(out) - 12) {
			return false;
		}
		uint32_t n = head(out, TP_CMD_SET_REPORT, field.report);
		out[n++] = (uint8_t)(length + 3);
		out[n++] = (uint8_t)((length + 3) >> 8);
		out[n++] = field.report;
		const struct TPField fields[2] = { field, other };
		const uint32_t values[2] = { value, otherValue };
		for (unsigned k = 0; k < 2; k++) {
			for (uint32_t i = 0; fields[k].report == field.report && i < fields[k].size && i < 32; i++) {
				uint32_t bit = fields[k].bit + i;
				if (bit / 8 < length && (values[k] >> i & 1)) {
					out[n + bit / 8] |= (uint8_t)(1U << bit % 8);
				}
			}
		}
		return b.transfer(out, n + length, nullptr, 0) == 0;
	}

	int
	readInput(uint8_t *data)
	{
		if (b.transfer(nullptr, 0, data, d.inputLength) != 0) {
			return -1;
		}
		uint16_t length = get16(data);
		return length > d.inputLength || (length != 0 && length < 3) ? -1 : length;
	}
};

#endif
