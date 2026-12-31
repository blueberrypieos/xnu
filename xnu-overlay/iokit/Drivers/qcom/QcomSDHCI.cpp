/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>

#include "../rpi/RPiPlatform.h"
#include "../rpi/RPiSDHCI.h"
#include "QcomGCC.h"
#include "QcomRPMh.h"
#include "QcomSDPower.h"
#include "QcomSMMU.h"

/* The controller's own registers, past the standard ones (SDCC version 5). */
enum {
	MSM_DLL_CONFIG       = 0x200,
	MSM_VENDOR_SPEC      = 0x20C,
	MSM_CAPABILITIES     = 0x21C,
	MSM_PWRCTL_STATUS    = 0x240,
	MSM_PWRCTL_MASK      = 0x244,
	MSM_PWRCTL_CTL       = 0x24C,
	MSM_VENDOR_SPEC3     = 0x250,
	MSM_MCI_VERSION      = 0x318,

	DLL_PDN              = 1U << 29,
	DLL_RST              = 1U << 30,
	VENDOR_SPEC_RESET    = 0xA9C,
	VENDOR_PAD_SWITCH_EN = 1U << 15,
	VENDOR_PAD_SWITCH    = 1U << 16,
	VENDOR3_PWRSAVE_DLL  = 1U << 3,
	CAP_VDD_300          = 1U << 25,
	CAP_8BIT             = 1U << 18,

	HC_POWER_ON          = 1U << 8,
	HC_POWER_MASK        = 0xFU << 8,
	HC2_DRIVE_MASK       = 3U << 20,
};

/* The slot's regulators, and the voltage of both for 3 V signals. */
static const char kCardSupply[] = "ldoc9";
static const char kSignalSupply[] = "ldoc6";
enum { kCardMillivolts = 2960 };

/* What the SMMU calls the slot's DMA. */
enum { SD_STREAM = 0x4A0 };

/*
 * The card's clock comes from GCC at its final rate; the controller's own
 * divider is not used. The crystal is always on, so the card is set up from it.
 */
static const QcomClockRate kSDRates[] = {
	{ 50000000, GCC_SOURCE_GPLL0, 12, 0, 0 },
	{ 19200000, GCC_SOURCE_XO, 1, 0, 0 },
	{ 400000, GCC_SOURCE_XO, 12, 1, 4 },
};

/*
 * SM8250's SD card slot. The card keeps the power and the signal voltage
 * that the firmware left; one that does not start so is turned off and on,
 * and signals at 3 V.
 */
class QcomSDHCI : public RPiSDHCI
{
	OSDeclareDefaultStructors(QcomSDHCI);

	/* Registers for the log, of the clocks and then of the controller. */
	struct State {
		uint32_t ahb, apps, rcgCmd, rcgCfg;
		uint32_t present, host, host2, clock, vendor, dll, pwrStatus, pwrCtl;
	};

	State firmware;
	bool clocked, streamPasses;

	struct PowerRegisters {
		QcomSDHCI *host;
		uint32_t read(uint32_t off) { return host->rd(off); }
		void write(uint32_t off, uint32_t value) { host->wr(off, value); }
		void wait(uint32_t usec) { IODelay(usec); }
	};

	bool answerPower(uint32_t usec, bool optional = false);
	void readState(State *state);
	void logState(const char *when, const State *state);

protected:
	virtual bool hostSetUp(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual bool hostPowerCycle(void) APPLE_KEXT_OVERRIDE;
	virtual uint64_t dmaMask(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdPowerUp(void) APPLE_KEXT_OVERRIDE;
	virtual bool sdSetClock(uint32_t hz) APPLE_KEXT_OVERRIDE;
	virtual IOReturn sdCommand(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4]) APPLE_KEXT_OVERRIDE;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

#define super RPiSDHCI
OSDefineMetaClassAndStructors(QcomSDHCI, RPiSDHCI);

uint64_t
QcomSDHCI::dmaMask(void)
{
	return streamPasses ? 0xFFFFFFFFULL : 0;
}

void
QcomSDHCI::readState(State *state)
{
	state->ahb = QcomGCCRead(GCC_SDCC2_AHB_CBCR);
	state->apps = QcomGCCRead(GCC_SDCC2_APPS_CBCR);
	state->rcgCmd = QcomGCCRead(GCC_SDCC2_APPS_RCG);
	state->rcgCfg = QcomGCCRead(GCC_SDCC2_APPS_RCG + 4);
	if (clocked) {
		state->present = rd(SDHCI_PRESENT_STATE);
		state->host = rd(SDHCI_HOST_CONTROL);
		state->host2 = rd(SDHCI_HOST_CONTROL2);
		state->clock = rd(SDHCI_CLOCK_CONTROL);
		state->vendor = rd(MSM_VENDOR_SPEC);
		state->dll = rd(MSM_DLL_CONFIG);
		state->pwrStatus = rd(MSM_PWRCTL_STATUS);
		state->pwrCtl = rd(MSM_PWRCTL_CTL);
	}
}

void
QcomSDHCI::logState(const char *when, const State *state)
{
	IOLog("QcomSDHCI: %s: AHB %08x card %08x root %08x/%08x\n", when, state->ahb, state->apps, state->rcgCmd,
	    state->rcgCfg);
	if (clocked) {
		IOLog("QcomSDHCI: %s: present %08x host %08x host2 %08x clock %08x\n", when, state->present, state->host,
		    state->host2, state->clock);
		IOLog("QcomSDHCI: %s: vendor %08x dll %08x power %x/%x\n", when, state->vendor, state->dll,
		    state->pwrStatus, state->pwrCtl);
	}
}

/*
 * The controller asks software to switch the card's supplies, and holds the
 * bus until it has an answer. The supplies are on already, so the answer is
 * always yes. Waits up to usec for a request; pass optional if no request is needed.
 */
bool
QcomSDHCI::answerPower(uint32_t usec, bool optional)
{
	PowerRegisters power = { this };
	QcomSDPower::Result result = QcomSDPower::answer(power, usec);
	if (result == QcomSDPower::Result::NotCleared) {
		IOLog("QcomSDHCI: a power request does not go away (%x)\n", rd(MSM_PWRCTL_STATUS));
	}
	return result == QcomSDPower::Result::Answered || (optional && result == QcomSDPower::Result::NoRequest);
}

bool
QcomSDHCI::sdSetClock(uint32_t hz)
{
	const QcomClockRate *rate = &kSDRates[0];
	while (rate->hz > hz) {
		if (++rate == &kSDRates[sizeof(kSDRates) / sizeof(kSDRates[0])]) {
			return false;
		}
	}
	sdClockHz = 0;
	uint32_t cc = rd(SDHCI_CLOCK_CONTROL) & ~0xFFFFU;
	wr(SDHCI_CLOCK_CONTROL, cc);
	if (!QcomGCCSetRate(GCC_SDCC2_APPS_RCG, rate)) {
		IOLog("QcomSDHCI: the clock did not change to %u kHz\n", rate->hz / 1000);
		return false;
	}
	cc |= CLOCK_INTERNAL_EN;
	wr(SDHCI_CLOCK_CONTROL, cc);
	if (!waitFor(SDHCI_CLOCK_CONTROL, CLOCK_STABLE, CLOCK_STABLE, 20000)) {
		IOLog("QcomSDHCI: clock not stable at %u kHz\n", rate->hz / 1000);
		return false;
	}
	wr(SDHCI_CLOCK_CONTROL, cc | CLOCK_CARD_EN);
	sdClockHz = rate->hz;
	IODelay(1000);
	return true;
}

/*
 * At the slow clock the controller drops a command that comes within a few
 * card clocks of the one before, and says nothing about it. Up to one in
 * five was lost with no pause, and none in 200000 with 10 us.
 */
IOReturn
QcomSDHCI::sdCommand(uint32_t index, uint32_t arg, SDResponse type, uint32_t resp[4])
{
	if (sdClockHz <= kSDClockInitHz) {
		IODelay(50);
	}
	return super::sdCommand(index, arg, type, resp);
}

/*
 * No full reset of the controller: it would drop the bus power and return
 * the signals to 3.3 V, and a card that the firmware moved to 1.8 V stays
 * there until it loses power.
 */
bool
QcomSDHCI::sdPowerUp(void)
{
	uint32_t vendor = rd(MSM_VENDOR_SPEC) & (VENDOR_PAD_SWITCH_EN | VENDOR_PAD_SWITCH);
	wr(MSM_VENDOR_SPEC, VENDOR_SPEC_RESET | vendor);
	wr(MSM_VENDOR_SPEC3, rd(MSM_VENDOR_SPEC3) & ~VENDOR3_PWRSAVE_DLL);
	wr(MSM_CAPABILITIES, rd(SDHCI_CAPABILITIES) | CAP_VDD_300 | CAP_8BIT);
	wr(MSM_PWRCTL_MASK, 0);
	answerPower(100);

	uint32_t power = rd(SDHCI_HOST_CONTROL) & HC_POWER_MASK;
	if (power & HC_POWER_ON) {
		wr(SDHCI_HOST_CONTROL, power);
	} else {
		wr(SDHCI_HOST_CONTROL, POWER_ON_3V3);
		IOLog("QcomSDHCI: the bus power was off; %s\n",
		    answerPower(100000) ? "on now" : "no power request after turning it on");
		IODelay(10000);
	}

	/* The card's clock runs without the DLL up to 100 MHz. */
	uint32_t host2 = rd(SDHCI_HOST_CONTROL2) & (HC2_SIGNAL_1V8 | HC2_DRIVE_MASK);
	wr(SDHCI_HOST_CONTROL2, host2);
	wr(MSM_DLL_CONFIG, rd(MSM_DLL_CONFIG) | DLL_RST);
	wr(MSM_DLL_CONFIG, rd(MSM_DLL_CONFIG) | DLL_PDN);
	resetLines(RESET_CMD | RESET_DATA);
	answerPower(100);

	wr(SDHCI_CLOCK_CONTROL, (rd(SDHCI_CLOCK_CONTROL) & ~(0xFU << 16)) | TIMEOUT_MAX);
	wr(SDHCI_INT_STATUS, 0xFFFFFFFFU);
	wr(SDHCI_INT_ENABLE, 0xFFFF00FFU);
	wr(SDHCI_SIGNAL_ENABLE, 0);
	IOLog("QcomSDHCI: the card signals at %s V\n", (host2 & HC2_SIGNAL_1V8) ? "1.8" : "3.3");
	return true;
}

bool
QcomSDHCI::hostSetUp(IOService *provider)
{
	(void)provider;
	if (!QcomGCCSetUp()) {
		IOLog("QcomSDHCI: no clock controller\n");
		return false;
	}
	readState(&firmware);
	uint32_t ahb = firmware.ahb, apps = firmware.apps;
	QcomGCCBranchEnable(GCC_SDCC2_AHB_CBCR);
	QcomGCCBranchEnable(GCC_SDCC2_APPS_CBCR);
	if (!QcomGCCBranchWait(GCC_SDCC2_AHB_CBCR)) {
		IOLog("QcomSDHCI: the register clock does not run\n");
		return false;
	}
	/* A root without a running source gets the crystal. */
	if (!QcomGCCBranchWait(GCC_SDCC2_APPS_CBCR) &&
	    (!QcomGCCSetRate(GCC_SDCC2_APPS_RCG, &kSDRates[2]) || !QcomGCCBranchWait(GCC_SDCC2_APPS_CBCR))) {
		IOLog("QcomSDHCI: the card clock does not run\n");
		return false;
	}
	IOLog("QcomSDHCI: controller version %08x\n", rd(MSM_MCI_VERSION));
	clocked = true;
	/* The clocks as the firmware left them, not as they are now. */
	readState(&firmware);
	firmware.ahb = ahb;
	firmware.apps = apps;
	logState("firmware", &firmware);
	QcomSMMUStream stream = {};
	const char *problem = QcomSMMUPassStream(SD_STREAM, &stream);
	streamPasses = problem == NULL;
	if (problem != NULL) {
		IOLog("QcomSDHCI: no DMA: %s\n", problem);
	}
	QcomSMMULog("QcomSDHCI", &stream);
	return true;
}

bool
QcomSDHCI::hostPowerCycle(void)
{
	/* The card must see no clock and no signal voltage while it is off. */
	uint32_t clock = rd(SDHCI_CLOCK_CONTROL);
	uint32_t host2 = rd(SDHCI_HOST_CONTROL2);
	uint32_t vendor = rd(MSM_VENDOR_SPEC);
	wr(SDHCI_CLOCK_CONTROL, clock & ~0xFFFFU);
	uint32_t mv = (host2 & HC2_SIGNAL_1V8) ? 1800 : kCardMillivolts;
	if (QcomRPMhSetRegulator(kSignalSupply, 0)) {
		if (!QcomRPMhSetRegulator(kCardSupply, 0) && !QcomRPMhSetRegulator(kCardSupply, 0)) {
			IOLog("QcomSDHCI: card power unknown\n");
			return false;
		}
		IOSleep(100);
		mv = kCardMillivolts;
		wr(SDHCI_HOST_CONTROL2, host2 & ~HC2_SIGNAL_1V8);
		wr(MSM_VENDOR_SPEC, (vendor & ~VENDOR_PAD_SWITCH) | VENDOR_PAD_SWITCH_EN);
		if (!answerPower(1000, true)) {
			answerPower(1000);
		} else if (QcomRPMhSetRegulator(kCardSupply, kCardMillivolts) &&
		    QcomRPMhSetRegulator(kSignalSupply, mv)) {
			IOSleep(20);
			IOLog("QcomSDHCI: turned the card off and on\n");
			return true;
		}
	}
	if (QcomRPMhSetRegulator(kCardSupply, kCardMillivolts) && QcomRPMhSetRegulator(kSignalSupply, mv)) {
		IOSleep(20);
		wr(SDHCI_CLOCK_CONTROL, clock);
	} else {
		IOLog("QcomSDHCI: cannot restore card power\n");
	}
	return false;
}

bool
QcomSDHCI::start(IOService *provider)
{
	/* SM8250 has one more, for eMMC, which stays alone. */
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL || memory->getPhysicalAddress() != 0x08804000) {
		return false;
	}
	if (super::start(provider)) {
		return true;
	}
	/* The screen's console starts later than this, so the log waits for it. */
	if (!sdStopping() && QcomGCCSetUp()) {
		State now = {};
		readState(&now);
		IOSleep(1000);
		IOLog("QcomSDHCI: the card slot did not start\n");
		logState("firmware", &firmware);
		logState("now", &now);
	}
	return false;
}
