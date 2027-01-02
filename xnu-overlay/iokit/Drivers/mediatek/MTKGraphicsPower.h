/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#pragma once

#include "MTKThermal.h"

namespace mtkgraphics {

enum Error { Success, BadArgument, Busy, Unsupported, NotReady, Timeout, NoResources };
enum State { Off, On, Unknown };
enum Block { SPM, Top, Infra, Memory, PLL, Gate, Fuses, Wrapper, Blocks };

enum : uint32_t {
	DOMAIN_FIRST = 0xEB4, DOMAINS = 4,
	RESET_OFF = 1U << 0, ISOLATED = 1U << 1, POWER_ON = 1U << 2, POWER_ON_2ND = 1U << 3,
	CLOCK_OFF = 1U << 4, SRAM_OFF = 1U << 8, SRAM_IS_OFF = 1U << 12,
	RUNNING = RESET_OFF | POWER_ON | POWER_ON_2ND, STOPPED = ISOLATED | CLOCK_OFF,
	ON_STATUS = 0xF50, ON_STATUS_2ND = 0xF54, STATUS_FIRST = 1U << 1, STATUS_ALL = 0xFU << 1,

	PLLS_ON = 0x070, PLLS_ALL = 0x7FFFC,
	GPU_PLL = 0x508, GPU_PLL_MASK = 0x073FFFFF, GPU_PLL_CHANGE = 1U << 31,
	REFERENCE_MUX = 0x110, REFERENCE_FROM = 3, REFERENCE_OFF = 1U << 7,
	CLOCK_SOURCE = 0x510, CLOCK_SOURCE_SET = 0x514, CLOCK_SOURCE_CLEAR = 0x518, CLOCK_FROM_PLL = 1U << 16,
	GATE = 0x000, GATE_SET = 0x004, GATE_CLEAR = 0x008, GATE_GPU = 1,
	FUSES_VOLTAGE = 0x308, FUSES = 3, MAX_UV = 750000, STEP_UV = 6250,

	COMMAND = 0x880, READ_DATA = 0x894, TAKEN = 0x8A4, STATE = 0x8A8,
	STATE_MASK = 7U << 1, HAS_DATA = 6U << 1,
	PMIC_ID = 0x0008, PMIC_MT6359P = 0x5930, CORE_IS_ON = 0x1728, CORE_IS_AT = 0x1726,
	SRAM_IS_ON = 0x1E8C, SRAM_IS_AT = 0x1E90,
};

struct Lock {
	Block block;
	uint32_t set, clear, state, bits;
};
static const Lock kLocks[] = {
	{ Infra,  0xC54, 0xC58, 0xC5C, 1U << 20 },
	{ Infra,  0xCA4, 0xCA8, 0xCAC, 1U << 0 | 1U << 2 },
	{ Infra,  0xCA4, 0xCA8, 0xCAC, 1U << 4 },
	{ Memory, 0x084, 0x088, 0x08C, 1U << 4 | 1U << 5 },
};

struct Rate {
	uint32_t mhz, microvolts;
};
static const Rate kRates[] = {
	{ 390, 675000 }, { 424, 681250 }, { 458, 681250 }, { 492, 687500 }, { 526, 687500 }, { 560, 693750 },
	{ 595, 693750 }, { 630, 700000 }, { 665, 700000 }, { 700, 700000 }, { 736, 718750 }, { 772, 737500 },
};
enum { RATES = sizeof(kRates) / sizeof(kRates[0]), LOCKS = sizeof(kLocks) / sizeof(kLocks[0]) };

static inline uint32_t
pllFor(unsigned rate)
{
	uint32_t mhz = kRates[rate].mhz;
	uint32_t shift = rate == 0 ? 3 : mhz < 750 ? 2 : 1;
	return shift << 24 | ((mhz << shift) << 14) / 26;
}

static inline uint32_t
microvoltsFor(unsigned rate, const uint32_t fuses[FUSES])
{
	static const uint32_t mhz[FUSES] = { 1100, 700, 390 }, margin[FUSES] = { 112500, 81250, 75000 };
	uint32_t v[FUSES];
	for (unsigned i = 0; i < FUSES; i++) {
		v[i] = (fuses[i] & 0xFF) * STEP_UV + margin[i];
		if ((fuses[i] >> 8 & 0x7FF) != mhz[i] || v[i] < 575000 || v[i] > 900000 || (i && v[i] > v[i - 1])) {
			return UINT32_MAX;
		}
	}
	uint32_t f = kRates[rate].mhz;
	unsigned high = f > mhz[1] ? 0 : 1;
	uint32_t span = mhz[high] - mhz[high + 1];
	uint32_t need = v[high + 1] + ((v[high] - v[high + 1]) * (f - mhz[high + 1]) + span - 1) / span;
	need = (need + STEP_UV - 1) / STEP_UV * STEP_UV;
	return need > kRates[rate].microvolts ? need : kRates[rate].microvolts;
}

template <class Regs>
class Power
{
	Regs &r;
	uint32_t fuses[FUSES] = {};
	unsigned rate = 0, highest = 0;
	bool qualified = false, requested = false, hot = true, gateTouched = false;
	bool clockPending = false, retrySlow = false;
	enum Reason { SupplyRead, SupplyRange, SupplyLow, ClockChange, Reasons };
	uint64_t raiseAt = 0, logAt[Reasons] = {};

	static uint32_t control(unsigned n) { return DOMAIN_FIRST + n * 4; }

	bool
	locksMatch(bool closed) const
	{
		for (const Lock &l : kLocks) {
			if ((r.read(l.block, l.state) & l.bits) != (closed ? l.bits : 0)) {
				return false;
			}
		}
		return true;
	}

	bool
	domainsRunning() const
	{
		for (unsigned n = 0; n < DOMAINS; n++) {
			uint32_t mask = RUNNING | STOPPED | (n ? SRAM_OFF | SRAM_IS_OFF : 0);
			if ((r.read(SPM, control(n)) & mask) != RUNNING) {
				return false;
			}
		}
		return (r.read(SPM, ON_STATUS) & STATUS_ALL) == STATUS_ALL &&
		       (r.read(SPM, ON_STATUS_2ND) & STATUS_ALL) == STATUS_ALL;
	}

	bool allRunning() const { return domainsRunning() && locksMatch(false); }

	bool
	offStatus() const
	{
		for (unsigned n = 0; n < DOMAINS; n++) {
			if (r.read(SPM, control(n)) & (POWER_ON | POWER_ON_2ND)) {
				return false;
			}
		}
		return !((r.read(SPM, ON_STATUS) | r.read(SPM, ON_STATUS_2ND)) & STATUS_ALL);
	}

	bool
	domainsStopped() const
	{
		for (unsigned n = 0; n < DOMAINS; n++) {
			uint32_t off = STOPPED | (n ? (uint32_t)SRAM_OFF : 0U);
			if ((r.read(SPM, control(n)) & (off | RUNNING)) != off) {
				return false;
			}
		}
		return offStatus();
	}

	bool stopped() const { return domainsStopped() && locksMatch(true); }

	bool
	clockRight() const
	{
		for (unsigned i = 0; i < 3; i++) {
			if (i) {
				r.delay(10);
			}
			if ((r.read(PLL, PLLS_ON) & PLLS_ALL) == PLLS_ALL &&
			    (r.read(PLL, GPU_PLL) & GPU_PLL_MASK) == pllFor(rate) &&
			    !(r.read(Top, REFERENCE_MUX) & (REFERENCE_OFF | REFERENCE_FROM)) &&
			    (r.read(Top, CLOCK_SOURCE) & CLOCK_FROM_PLL)) {
				return true;
			}
		}
		return false;
	}

	bool
	wait(Block block, uint32_t reg, uint32_t mask, uint32_t value)
	{
		for (unsigned waited = 0; ; ) {
			if (block == Gate && !allRunning()) {
				return false;
			}
			if ((r.read(block, reg) & mask) == value) {
				return true;
			}
			if (waited == 100000) {
				return false;
			}
			if ((block == PLL || block == Top) && waited >= 1000) {
				r.sleep(1);
				waited += 1000;
			} else {
				r.delay(10);
				waited += 10;
			}
		}
	}

	bool
	gate(bool close)
	{
		if (!allRunning()) {
			return false;
		}
		gateTouched = true;
		r.write(Gate, close ? GATE_SET : GATE_CLEAR, GATE_GPU);
		if (!wait(Gate, GATE, GATE_GPU, close ? (uint32_t)GATE_GPU : 0U)) {
			return false;
		}
		gateTouched = !close;
		return true;
	}

	bool
	change(unsigned n, uint32_t bit, bool set)
	{
		uint32_t value = r.read(SPM, control(n));
		r.write(SPM, control(n), set ? value | bit : value & ~bit);
		return wait(SPM, control(n), bit, set ? bit : 0);
	}

	bool
	powered(unsigned n, bool on)
	{
		uint32_t bit = STATUS_FIRST << n;
		return wait(SPM, ON_STATUS, bit, on ? bit : 0) && wait(SPM, ON_STATUS_2ND, bit, on ? bit : 0);
	}

	bool
	domainOn(unsigned n)
	{
		if (!change(n, POWER_ON, true) || !change(n, POWER_ON_2ND, true) || !powered(n, true) ||
		    !change(n, CLOCK_OFF, false) || !change(n, ISOLATED, false) || !change(n, RESET_OFF, true)) {
			return false;
		}
		if (n && (!change(n, SRAM_OFF, false) || !wait(SPM, control(n), SRAM_IS_OFF, 0))) {
			return false;
		}
		if (n == 1) {
			for (unsigned i = LOCKS; i-- > 0;) {
				const Lock &l = kLocks[i];
				r.write(l.block, l.clear, l.bits);
				if (!wait(l.block, l.state, l.bits, 0)) {
					return false;
				}
			}
		}
		return true;
	}

	bool
	closeLocks()
	{
		for (const Lock &l : kLocks) {
			r.write(l.block, l.set, l.bits);
			if (!wait(l.block, l.state, l.bits, l.bits)) {
				return false;
			}
		}
		return true;
	}

	bool
	domainOff(unsigned n)
	{
		if (n == 1 && !closeLocks()) {
			return false;
		}
		if (n && (r.read(SPM, control(n)) & RESET_OFF) &&
		    (!change(n, SRAM_OFF, true) || !wait(SPM, control(n), SRAM_IS_OFF, SRAM_IS_OFF))) {
			return false;
		}
		return change(n, ISOLATED, true) && change(n, CLOCK_OFF, true) && change(n, RESET_OFF, false) &&
		       change(n, POWER_ON_2ND, false) && change(n, POWER_ON, false) && powered(n, false);
	}

	bool
	shutDown(unsigned &count)
	{
		if (gateTouched && !gate(true)) {
			problem = "GPU gate did not close";
			return false;
		}
		while (count) {
			if (!domainOff(count - 1)) {
				static const char *const failed[] = { "MFG0 stop failed", "MFG1 or bus lock stop failed",
					"MFG2 stop failed", "MFG3 stop failed" };
				problem = failed[count - 1];
				return false;
			}
			count--;
		}
		if (!stopped()) {
			problem = "MFG stop readback failed";
			return false;
		}
		return true;
	}

	Error
	rollback(unsigned count)
	{
		if (!shutDown(count)) {
			fault();
		}
		return Timeout;
	}

	bool
	pmic(uint16_t address, uint32_t &value)
	{
		if ((r.read(Wrapper, STATE) & STATE_MASK) == HAS_DATA) {
			r.write(Wrapper, TAKEN, 1);
		}
		if (!wait(Wrapper, STATE, STATE_MASK, 0)) {
			return false;
		}
		r.write(Wrapper, COMMAND, address);
		if (!wait(Wrapper, STATE, STATE_MASK, HAS_DATA)) {
			return false;
		}
		value = r.read(Wrapper, READ_DATA) & 0xFFFF;
		r.write(Wrapper, TAKEN, 1);
		return wait(Wrapper, STATE, STATE_MASK, 0);
	}

	void
	rateProblem(unsigned wanted, Reason reason)
	{
		static const char *const messages[] = {
			"cannot read MT6359P supplies", "GPU supplies off or outside firmware limits",
			"GPU fuses or supply do not allow this speed", "GPU clock change failed",
		};
		if (wanted > rate && !faulted) {
			raiseAt = r.deadline(5000);
			if (r.before(logAt[reason])) {
				return;
			}
			logAt[reason] = r.deadline(60000);
		}
		problem = messages[reason];
	}

	bool
	supplies(unsigned wanted)
	{
		uint32_t id, coreOn, core, sramOn, sram;
		if (!pmic(PMIC_ID, id) || id != PMIC_MT6359P || !pmic(CORE_IS_ON, coreOn) || !pmic(CORE_IS_AT, core) ||
		    !pmic(SRAM_IS_ON, sramOn) || !pmic(SRAM_IS_AT, sram)) {
			rateProblem(wanted, SupplyRead);
			return false;
		}
		core = 400000 + (core & 0x7F) * STEP_UV;
		sram = 500000 + (sram >> 8 & 0x7F) * STEP_UV;
		if (!(coreOn & 1) || core < 675000 || core > 900000 || !(sramOn & 1) || sram < 750000 || sram > 900000) {
			rateProblem(wanted, SupplyRange);
			return false;
		}
		uint32_t available = core < MAX_UV ? core : MAX_UV;
		if (microvoltsFor(wanted, fuses) > available) {
			rateProblem(wanted, SupplyLow);
			return false;
		}
		if (!qualified) {
			while (highest + 1 < RATES && microvoltsFor(highest + 1, fuses) <= available) {
				highest++;
			}
			qualified = true;
		}
		return true;
	}

	bool
	tune(unsigned wanted)
	{
		if (r.read(Top, REFERENCE_MUX) & (REFERENCE_OFF | REFERENCE_FROM)) {
			return false;
		}
		r.write(Top, CLOCK_SOURCE_CLEAR, CLOCK_FROM_PLL);
		if (!wait(Top, CLOCK_SOURCE, CLOCK_FROM_PLL, 0)) {
			return false;
		}
		r.delay(1);
		uint32_t value = (r.read(PLL, GPU_PLL) & ~(GPU_PLL_MASK | GPU_PLL_CHANGE)) | pllFor(wanted);
		r.write(PLL, GPU_PLL, value);
		if (!wait(PLL, GPU_PLL, GPU_PLL_MASK, pllFor(wanted))) {
			return false;
		}
		r.write(PLL, GPU_PLL, value | GPU_PLL_CHANGE);
		r.delay(50);
		if (!wait(PLL, GPU_PLL, GPU_PLL_MASK, pllFor(wanted)) ||
		    !wait(PLL, PLLS_ON, PLLS_ALL, PLLS_ALL)) {
			return false;
		}
		r.write(Top, CLOCK_SOURCE_SET, CLOCK_FROM_PLL);
		return wait(Top, CLOCK_SOURCE, CLOCK_FROM_PLL, CLOCK_FROM_PLL);
	}

	void
	slowAfterFault()
	{
		clockPending = !domainsRunning();
		if (clockPending || (!retrySlow && !rate && clockRight())) {
			return;
		}
		retrySlow = !tune(0);
		if (!retrySlow) {
			rate = 0;
		}
	}

	void
	fault()
	{
		faulted = true;
		if (gateTouched) {
			slowAfterFault();
		}
	}

	Error
	setRate(unsigned wanted)
	{
		if (rate == wanted || (wanted > rate && r.before(raiseAt))) {
			return Success;
		}
		if (wanted > rate && !supplies(wanted)) {
			return NotReady;
		}
		if (!tune(wanted)) {
			if (!tune(rate)) {
				fault();
			}
			rateProblem(wanted, ClockChange);
			return Timeout;
		}
		rate = wanted;
		return Success;
	}

public:
	uint32_t references = 0, kernelReferences = 0;
	bool faulted = false, suspended = false;
	const char *problem = nullptr;

	explicit Power(Regs &regs) : r(regs)
	{
		if (!offStatus()) {
			references = kernelReferences = 1;
		}
		for (unsigned i = 0; i < FUSES; i++) {
			fuses[i] = r.read(Fuses, FUSES_VOLTAGE + 4 * i);
		}
	}

	uint64_t hz() const { return kRates[rate].mhz * 1000000ULL; }
	uint64_t highestHz() const { return kRates[highest].mhz * 1000000ULL; }
	bool owned() const { return references > kernelReferences; }
	bool monitoring() const { return faulted ? gateTouched : owned(); }
	bool canAdjust() { return faulted ? domainsRunning() : state() == On; }

	State
	state()
	{
		if (faulted) {
			return Unknown;
		}
		if (!owned() && offStatus()) {
			return Off;
		}
		if (clockRight() && allRunning() && !(r.read(Gate, GATE) & GATE_GPU)) {
			return On;
		}
		if (owned()) {
			problem = "GPU power or clock changed";
			fault();
		}
		return Unknown;
	}

	Error
	on()
	{
		if (suspended || kernelReferences) {
			return Busy;
		}
		if (faulted) {
			if (!references && gateTouched && !clockPending && !retrySlow && allRunning() && clockRight()) {
				rollback(DOMAINS);
			}
			return NotReady;
		}
		if (owned() && state() != On) {
			return NotReady;
		}
		if (references == UINT32_MAX) {
			return NoResources;
		}
		if (references) {
			references++;
			return Success;
		}
		if (!offStatus()) {
			return Busy;
		}
		if (!domainsStopped() || !clockRight()) {
			problem = "unexpected MFG controls or clock";
			return NotReady;
		}
		if ((!locksMatch(true) && !closeLocks()) || !stopped()) {
			problem = "MFG bus lock did not close";
			return NotReady;
		}
		if (!supplies(0)) {
			return NotReady;
		}
		for (unsigned n = 0; n < DOMAINS; n++) {
			if (!domainOn(n)) {
				static const char *const failed[] = { "MFG0 start failed", "MFG1 or bus unlock failed",
					"MFG2 start failed", "MFG3 start failed" };
				problem = failed[n];
				return rollback(n + 1);
			}
		}
		if (!clockRight() || !gate(false)) {
			problem = "GPU clock or gate start failed";
			return rollback(DOMAINS);
		}
		references = 1;
		hot = true;
		requested = false;
		return Success;
	}

	Error
	off()
	{
		if (!owned()) {
			return BadArgument;
		}
		if (faulted) {
			return NotReady;
		}
		if (references > 1) {
			references--;
			return Success;
		}
		if (state() != On) {
			return NotReady;
		}
		unsigned count = DOMAINS;
		for (unsigned attempt = 0; ; attempt++) {
			if (rate && !tune(0)) {
				problem = "GPU clock restore failed";
			} else {
				rate = 0;
				if (shutDown(count)) {
					break;
				}
			}
			if (attempt) {
				fault();
				return Timeout;
			}
		}
		references = 0;
		return Success;
	}

	Error
	adjust(int gpu, int hottest, int limit, bool request)
	{
		bool blind = gpu == kMTKUnknown || hottest == kMTKUnknown;
		int mc = gpu > hottest ? gpu : hottest;
		hot = blind || mc >= limit - (hot ? 10000 : 0);
		if (faulted) {
			if (clockPending || retrySlow) {
				slowAfterFault();
			}
			return NotReady;
		}
		unsigned next = rate;
		if (blind || !(requested || request)) {
			next = 0;
		} else if (hot) {
			if (!request && next) {
				next--;
			}
		} else if (request && !requested) {
			next = highest;
		} else if (!request && next < highest) {
			next++;
		}
		Error result = setRate(next);
		if (result == Success && request) {
			requested = true;
		}
		return result;
	}

	Error
	clockGet(uint64_t &current)
	{
		State now = state();
		if (now == Unknown || kernelReferences || (now == On && !owned())) {
			return NotReady;
		}
		if (!clockRight()) {
			problem = "unexpected GPU clock";
			return NotReady;
		}
		if (!qualified && !supplies(0)) {
			return NotReady;
		}
		current = now == Off ? 0 : hz();
		return Success;
	}
};

}
