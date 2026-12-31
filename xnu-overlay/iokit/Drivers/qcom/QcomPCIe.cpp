/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <PieGPIOKernel.h>
#include <pexpert/arm64/board_config.h>

#include "../pci/PIEPCIMessages.h"
#include "QcomGCC.h"
#include "QcomRPMh.h"
#include "QcomRegisters.h"
#include "QcomSMMU.h"

enum {
	PARF_BASE            = 0x01C00000,
	PARF_SIZE            = 0x3000,
	PARF_PM_CTRL         = 0x020,
	PARF_PHY_CTRL        = 0x040,
	PARF_MHI_CLOCKS      = 0x174,
	PARF_WRITE_HALT      = 0x1A8,
	PARF_LTSSM           = 0x1B0,
	PARF_DBI_BASE        = 0x350,
	PARF_SLAVE_SIZE      = 0x358,
	PARF_DEVICE_TYPE     = 0x1000,
	PARF_SID_TABLE       = 0x2000,
	PARF_SID_CONFIG      = 0x2C00,
	PM_CTRL_NO_L1        = 1U << 5,
	PHY_CTRL_OFF         = 1U << 0,
	MHI_CLOCKS_BYPASS    = 1U << 4,
	WRITE_HALT_ENABLE    = 1U << 31,
	LTSSM_ENABLE         = 1U << 8,
	DEVICE_TYPE_ROOT     = 4,
	SID_CONFIG_BYPASS    = 1U << 0,
	SID_SLOTS            = 256,

	PHY_BASE             = 0x01C06000,
	PHY_SIZE             = 0x1000,
	PHY_STATUS           = 0x814,
	PHY_STATUS_BUSY      = 1U << 6,

	CORE_BASE            = 0x60000000,
	CORE_SIZE            = 0x2000,
	CORE_SPACE           = 0x04000000,
	CONFIG_BASE          = 0x60100000,
	CONFIG_SIZE          = 0x00100000,
	MEMORY_BASE          = 0x60300000,
	CORE_BAR0            = 0x010,
	CORE_EXPRESS         = 0x070,
	EXPRESS_LINK         = CORE_EXPRESS + 0x10,
	EXPRESS_LINK2        = CORE_EXPRESS + 0x30,
	LINK_SPEED           = 0xF,
	LINK_ACTIVE          = 1U << 29,
	CORE_CLASS           = 0x008,
	CLASS_BRIDGE         = 0x060400,
	CORE_MSI_ADDRESS     = 0x820,
	CORE_MSI_ENABLE      = 0x828,
	CORE_MSI_MASK        = 0x82C,
	CORE_MSI_STATUS      = 0x830,
	CORE_MISC_CONTROL    = 0x8BC,
	MISC_READ_ONLY_OPEN  = 1U << 0,
	CORE_AUX_CLOCK       = 0xB40,
	AUX_CLOCK_19P2       = 0x14,

	ATU_BASE             = 0x1000,
	ATU_STRIDE           = 0x200,
	ATU_TYPE             = 0x00,
	ATU_ENABLE           = 0x04,
	ATU_FROM             = 0x08,
	ATU_LIMIT            = 0x10,
	ATU_TO               = 0x14,
	ATU_TYPE_MEMORY      = 0,
	ATU_TYPE_CONFIG0     = 4,
	ATU_ENABLED          = 1U << 31,

	PIN_WLAN_ENABLE      = 20,
	PIN_PERST            = 79,

	STREAMS              = 2,
	GEN2                 = 2,
};

static const QcomClockRate kAuxRate = { 19200000, GCC_SOURCE_XO, 1, 0, 0 };
static const QcomClockRate kRefgenRate = { 100000000, GCC_SOURCE_GPLL0, 6, 0, 0 };

static const uint32_t kVotedClocks[] = {
	GCC_PCIE_0_CFG_AHB_CBCR, GCC_PCIE_0_AUX_CBCR, GCC_PCIE_0_MSTR_AXI_CBCR, GCC_PCIE_0_SLV_AXI_CBCR,
	GCC_PCIE_0_SLV_Q2A_CBCR,
};
static const uint32_t kClocks[] = {
	GCC_AGGRE_NOC_PCIE_TBU_CBCR, GCC_DDRSS_PCIE_SF_TBU_CBCR, GCC_PCIE_WIFI_CLKREF_EN, GCC_PCIE0_PHY_REFGEN_CBCR,
	GCC_PCIE_PHY_AUX_CBCR,
};

static const char *const kBuses[] = { "SN6", "SN9", "SN12" };

static const char kConsumer[] = "QcomPCIe";

static const struct {
	const char *property;
	const char *name;
	uint32_t mv;
} kSupplies[] = {
	{ "vddio-supply", "smpa4", 1800 },
	{ "vddaon-supply", "smpa6", 950 },
	{ "vddrfa1p9-supply", "smpa5", 1900 },
	{ "vddrfa1p3-supply", "smpc8", 1350 },
	{ "vddswitch-supply", "ldoc5", 1800 },
	{ "vdda-phy-supply", "ldoa5", 880 },
	{ "vdda-pll-supply", "ldoa9", 1200 },
};

enum { kChipSupplies = 5, kSupplyCount = sizeof(kSupplies) / sizeof(kSupplies[0]) };

struct QcomPCIePin {
	IOService *bank;
	uint32_t line;
	bool held;

	bool open(IORegistryEntry *node, const char *property, uint32_t handle, unsigned number, bool low);
	bool output(bool high);
	void close(void);
};

class QcomPCIe : public PIEPCIMessageHost
{
	OSDeclareDefaultStructors(QcomPCIe);

	QcomRegisters parf, phy, core, config;
	QcomGCCState clocks;
	QcomSMMUStream streams[STREAMS];
	IOBufferMemoryDescriptor *target;
	QcomPCIePin reset, enable;
	unsigned supplies, buses;
	bool training, messagesOn, ready;
	char linkError[64];

	bool takePins(IOService *provider, IORegistryEntry *chip, uint32_t handle);
	const char *setUpClocks(void);
	bool setUpWrapper(void);
	const char *setUpStreams(IOService *provider);
	const char *setUpPHY(OSData *sequence);
	bool window(unsigned index, uint32_t type, uint32_t from, uint32_t to, uint32_t size);
	bool linkUp(void);
	const char *setUpLink(void);
	const char *setUpMessages(IOService *provider);
	const char *bringUp(IOService *provider, IORegistryEntry *chip, IORegistryEntry *transceiver, uint32_t handle);
	void shutDown(void);
	static void startThread(void *arg, wait_result_t);

protected:
	virtual uint32_t messageStatus(void) APPLE_KEXT_OVERRIDE;
	virtual void clearMessages(uint32_t which) APPLE_KEXT_OVERRIDE;
	virtual void maskMessages(uint32_t masked) APPLE_KEXT_OVERRIDE;

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual uint32_t configRead32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off) APPLE_KEXT_OVERRIDE;
	virtual void configWrite32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val) APPLE_KEXT_OVERRIDE;
};

#define super PIEPCIMessageHost
OSDefineMetaClassAndStructors(QcomPCIe, PIEPCIMessageHost);

static bool
readCell(IORegistryEntry *node, const char *property, uint32_t *value)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(property));
	if (data == NULL || data->getLength() != 4) {
		return false;
	}
	*value = OSReadBigInt32(data->getBytesNoCopy(), 0);
	return true;
}

static bool
supplyMatches(IORegistryEntry *node, unsigned i)
{
	const auto &supply = kSupplies[i];
	uint32_t handle, uv;
	if (!readCell(node, supply.property, &handle) || handle == 0) {
		return false;
	}
	IORegistryEntry *regulator = RKFindPHandle(IORegistryEntry::getRegistryRoot(), handle);
	IORegistryEntry *pmic = regulator != NULL ? regulator->copyParentEntry(gIODTPlane) : NULL;
	OSData *id = pmic != NULL ? OSDynamicCast(OSData, pmic->getProperty("qcom,pmic-id")) : NULL;
	char name[8];
	snprintf(name, sizeof(name), "%s%s", supply.name[0] == 's' ? "smps" : "ldo", supply.name + 4);
	bool ok = id != NULL && id->getLength() == 2 && *(const char *)id->getBytesNoCopy() == supply.name[3] &&
	    strcmp(regulator->getName(), name) == 0 && readCell(regulator, "regulator-min-microvolt", &uv) &&
	    uv == supply.mv * 1000;
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(regulator);
	return ok;
}

bool
QcomPCIePin::open(IORegistryEntry *node, const char *property, uint32_t handle, unsigned number, bool low)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(property));
	if (data == NULL || data->getLength() != 12) {
		return false;
	}
	const uint8_t *cells = (const uint8_t *)data->getBytesNoCopy();
	if (OSReadBigInt32(cells, 0) != handle || OSReadBigInt32(cells, 4) != number || OSReadBigInt32(cells, 8) != low) {
		return false;
	}
	uint32_t value;
	bool activeLow;
	bank = PieGPIOCopyLineController(cells, &line, &activeLow, kPieGPIOWaitNs);
	return bank != NULL && activeLow == low &&
	       PieGPIOCall(bank, kPieGPIOGetValue, (void *)(uintptr_t)line, &value, NULL) == kIOReturnSuccess;
}

bool
QcomPCIePin::output(bool high)
{
	if (PieGPIOCall(bank, kPieGPIOSetOutput, (void *)(uintptr_t)line, (void *)(uintptr_t)high,
	    (void *)kConsumer) != kIOReturnSuccess) {
		return false;
	}
	held = true;
	return true;
}

void
QcomPCIePin::close(void)
{
	if (held && PieGPIOCall(bank, kPieGPIORelease, (void *)kConsumer, NULL, NULL) != kIOReturnSuccess) {
		IOLog("QcomPCIe: cannot release the bus pins\n");
	}
	held = false;
	OSSafeReleaseNULL(bank);
}

bool
QcomPCIe::takePins(IOService *provider, IORegistryEntry *chip, uint32_t handle)
{
	uint32_t state;
	return readCell(provider, "pinctrl-0", &state) && state != 0 &&
	       reset.open(provider, "perst-gpios", handle, PIN_PERST, true) &&
	       enable.open(chip, "wlan-enable-gpios", handle, PIN_WLAN_ENABLE, false) &&
	       reset.output(false) && enable.output(false);
}

const char *
QcomPCIe::setUpClocks(void)
{
	for (const char *bus : kBuses) {
		if (!QcomRPMhBus(bus, true)) {
			return "cannot power the buses";
		}
		buses++;
	}
	if (!clocks.powerOn(GCC_PCIE_0_GDSCR)) {
		return "power switch stays off";
	}
	if (!clocks.rate(GCC_PCIE_0_AUX_RCG, &kAuxRate) || !clocks.rate(GCC_PCIE_PHY_REFGEN_RCG, &kRefgenRate)) {
		return "root clocks did not change";
	}
	if (!clocks.votes(GCC_VOTE_PCIE_0_CFG_AHB | GCC_VOTE_PCIE_0_AUX | GCC_VOTE_PCIE_0_MSTR_AXI |
	    GCC_VOTE_PCIE_0_SLV_AXI | GCC_VOTE_PCIE_0_SLV_Q2A) ||
	    !clocks.enable(kClocks, sizeof(kClocks) / sizeof(kClocks[0]))) {
		return "branch clocks do not run";
	}
	for (uint32_t clock : kVotedClocks) {
		if (!QcomGCCBranchWait(clock)) {
			return "bus clocks do not run";
		}
	}
	if (!clocks.reset(GCC_PCIE_0_BCR, true) || !clocks.reset(GCC_PCIE_0_PHY_BCR, true)) {
		return "cannot reset the controller";
	}
	IODelay(1000);
	if (!clocks.reset(GCC_PCIE_0_BCR, false) || !clocks.reset(GCC_PCIE_0_PHY_BCR, false)) {
		return "controller stays in reset";
	}
	IODelay(1000);
	return NULL;
}

bool
QcomPCIe::setUpWrapper(void)
{
	parf.write(PARF_DEVICE_TYPE, DEVICE_TYPE_ROOT);
	if (parf.read(PARF_DEVICE_TYPE) != DEVICE_TYPE_ROOT || !parf.change(PARF_PM_CTRL, PM_CTRL_NO_L1, 0) ||
	    !parf.change(PARF_PHY_CTRL, PHY_CTRL_OFF, 0)) {
		return false;
	}
	parf.write(PARF_DBI_BASE, 0);
	if (!parf.change(PARF_MHI_CLOCKS, 0, MHI_CLOCKS_BYPASS)) {
		return false;
	}
	parf.write(PARF_SLAVE_SIZE, CORE_SPACE);
	return parf.change(PARF_WRITE_HALT, 0, WRITE_HALT_ENABLE);
}

static uint8_t
requesterHash(uint16_t requester)
{
	uint8_t crc = 0;
	for (int shift = 8; shift >= 0; shift -= 8) {
		crc ^= (uint8_t)(requester >> shift);
		for (unsigned bit = 0; bit < 8; bit++) {
			crc = (uint8_t)(crc & 0x80 ? crc << 1 ^ 7 : crc << 1);
		}
	}
	return crc;
}

const char *
QcomPCIe::setUpStreams(IOService *provider)
{
	OSData *data = OSDynamicCast(OSData, provider->getProperty("iommu-map"));
	if (data == NULL || data->getLength() != STREAMS * 20) {
		return "no stream map";
	}
	const uint8_t *cells = (const uint8_t *)data->getBytesNoCopy();
	uint32_t smmu = OSReadBigInt32(cells, 4);
	for (unsigned i = 0; i < STREAMS; i++) {
		const uint8_t *p = cells + 20 * i;
		if (OSReadBigInt32(p, 0) != i << 8 || smmu == 0 || OSReadBigInt32(p, 4) != smmu ||
		    OSReadBigInt32(p, 8) != 0x1C00 + i || OSReadBigInt32(p, 12) != 0 || OSReadBigInt32(p, 16) != 1) {
			return "invalid stream map";
		}
	}
	if (!parf.change(PARF_SID_CONFIG, SID_CONFIG_BYPASS, 0)) {
		return "cannot enable stream mapping";
	}
	for (unsigned i = 0; i < SID_SLOTS; i++) {
		parf.write(PARF_SID_TABLE + i * 4, 0);
	}
	for (unsigned i = 0; i < STREAMS; i++) {
		uint16_t requester = (uint16_t)OSReadBigInt32(cells, 20 * i);
		uint16_t stream = (uint16_t)OSReadBigInt32(cells, 20 * i + 8);
		uint32_t off = PARF_SID_TABLE + 4U * requesterHash(requester);
		uint32_t value = (uint32_t)requester << 16 | i << 8;
		parf.write(off, value);
		if (parf.read(off) != value) {
			return "cannot set the stream table";
		}
		const char *problem = QcomSMMUPassStream(stream, &streams[i]);
		if (problem != NULL) {
			return problem;
		}
	}
	return NULL;
}

static bool
validSequence(OSData *sequence)
{
	if (sequence == NULL || sequence->getLength() == 0 || sequence->getLength() % 12 != 0 ||
	    sequence->getLength() > 256 * 12) {
		return false;
	}
	const uint8_t *p = (const uint8_t *)sequence->getBytesNoCopy();
	for (unsigned i = 0; i < sequence->getLength(); i += 12) {
		uint32_t offset = OSReadBigInt32(p, i);
		if (offset >= PHY_SIZE || (offset & 3) || OSReadBigInt32(p, i + 8) > 10000) {
			return false;
		}
	}
	return true;
}

const char *
QcomPCIe::setUpPHY(OSData *sequence)
{
	for (; supplies < kSupplyCount; supplies++) {
		const auto &s = kSupplies[supplies];
		if (!QcomRPMhSetRegulator(s.name, s.mv)) {
			return "cannot power the PHY";
		}
	}
	const uint8_t *p = (const uint8_t *)sequence->getBytesNoCopy();
	for (unsigned i = 0; i < sequence->getLength(); i += 12) {
		uint32_t offset = OSReadBigInt32(p, i), delay = OSReadBigInt32(p, i + 8);
		phy.write(offset, OSReadBigInt32(p, i + 4));
		if (delay != 0) {
			(void)phy.read(PHY_STATUS);
			IODelay(delay);
		}
	}
	(void)phy.read(PHY_STATUS);
	IODelay(1000);
	if (!clocks.votes(GCC_VOTE_PCIE_0_PIPE)) {
		return "cannot request the pipe clock";
	}
	for (unsigned t = 0; t < 100; t++) {
		if (!(phy.read(PHY_STATUS) & PHY_STATUS_BUSY)) {
			return QcomGCCBranchWait(GCC_PCIE_0_PIPE_CBCR) ? NULL : "pipe clock does not run";
		}
		IODelay(1000);
	}
	return "PHY stays busy";
}

bool
QcomPCIe::window(unsigned index, uint32_t type, uint32_t from, uint32_t to, uint32_t size)
{
	uint32_t atu = ATU_BASE + ATU_STRIDE * index;
	core.write(atu + ATU_ENABLE, 0);
	core.write(atu + ATU_FROM, from);
	core.write(atu + ATU_FROM + 4, 0);
	core.write(atu + ATU_LIMIT, from + size - 1);
	core.write(atu + ATU_TO, to);
	core.write(atu + ATU_TO + 4, 0);
	core.write(atu + ATU_TYPE, type);
	core.write(atu + ATU_ENABLE, ATU_ENABLED);
	for (unsigned t = 0; t < 1000; t++) {
		if (core.read(atu + ATU_ENABLE) & ATU_ENABLED) {
			return true;
		}
		IODelay(10);
	}
	return false;
}

bool
QcomPCIe::linkUp(void)
{
	uint32_t link = core.read(EXPRESS_LINK);
	return link != ~0U && (link & LINK_ACTIVE);
}

const char *
QcomPCIe::setUpLink(void)
{
	IOSleep(10);
	if (!reset.output(true)) {
		return "cannot release the chip from reset";
	}
	IOSleep(10);

	if (!core.change(CORE_MISC_CONTROL, 0, MISC_READ_ONLY_OPEN)) {
		return "cannot set up the root port";
	}
	core.write(CORE_CLASS, (core.read(CORE_CLASS) & 0xFF) | CLASS_BRIDGE << 8);
	core.write(CORE_BAR0, 0);
	core.write(CORE_BAR0 + 4, 0);
	bool speed = core.change(EXPRESS_LINK2, LINK_SPEED, GEN2);
	if (!core.change(CORE_MISC_CONTROL, MISC_READ_ONLY_OPEN, 0) || !speed) {
		return "cannot limit the link to generation 2";
	}
	core.write(CORE_AUX_CLOCK, AUX_CLOCK_19P2);
	training = true;
	parf.change(PARF_LTSSM, 0, LTSSM_ENABLE);
	for (unsigned ms = 0; !linkUp(); ms += 5) {
		if (ms == 500) {
			snprintf(linkError, sizeof(linkError), "link down, LTSSM %08x, link %08x",
			    parf.read(PARF_LTSSM), core.read(EXPRESS_LINK));
			return linkError;
		}
		IOSleep(5);
	}
	if (!window(0, ATU_TYPE_CONFIG0, CONFIG_BASE, 1U << 24, CONFIG_SIZE)) {
		return "configuration window stays closed";
	}
	if (!window(1, ATU_TYPE_MEMORY, (uint32_t)winCPU, (uint32_t)winPCI, (uint32_t)winSize)) {
		return "memory window stays closed";
	}
	for (unsigned ms = 0; ms < 1000; ms += 10) {
		if (!linkUp()) {
			return "lost the link";
		}
		uint32_t vendor = config.read(0) & 0xFFFF;
		if (vendor != 0xFFFF && vendor != 1 && vendor != 0) {
			return NULL;
		}
		IOSleep(10);
	}
	return "chip does not answer";
}

uint32_t
QcomPCIe::messageStatus(void)
{
	return core.read(CORE_MSI_STATUS);
}

void
QcomPCIe::clearMessages(uint32_t which)
{
	core.write(CORE_MSI_STATUS, which);
	(void)core.read(CORE_MSI_STATUS);
}

void
QcomPCIe::maskMessages(uint32_t masked)
{
	core.write(CORE_MSI_MASK, masked);
	(void)core.read(CORE_MSI_MASK);
}

const char *
QcomPCIe::setUpMessages(IOService *provider)
{
	target = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous, PAGE_SIZE, dmaMask & ~(uint64_t)PAGE_MASK);
	uint64_t address = target != NULL ? target->getPhysicalSegment(0, NULL, kIOMemoryMapperNone) : 0;
	if (address == 0 || (address & (PAGE_MASK | ~dmaMask))) {
		return "no page for messages";
	}
	maskMessages(~0U);
	core.write(CORE_MSI_ADDRESS, (uint32_t)address);
	core.write(CORE_MSI_ADDRESS + 4, (uint32_t)(address >> 32));
	clearMessages(~0U);
	core.write(CORE_MSI_ENABLE, ~0U);
	messagesOn = true;
	if (core.read(CORE_MSI_ADDRESS) != (uint32_t)address || core.read(CORE_MSI_MASK) != ~0U) {
		return "cannot start messages";
	}
	uint32_t enabled = core.read(CORE_MSI_ENABLE);
	if (enabled != ~0U) {
		IOLog("QcomPCIe: MSI enable reads %08x\n", enabled);
	}
	return startMessages(provider, 0, address) ? NULL : "cannot start messages";
}

const char *
QcomPCIe::bringUp(IOService *provider, IORegistryEntry *chip, IORegistryEntry *transceiver, uint32_t handle)
{
	OSData *sequence = OSDynamicCast(OSData, transceiver->getProperty("pie,phy-sequence"));
	if (!validSequence(sequence)) {
		return "missing or invalid PHY settings";
	}
	for (unsigned i = 0; i < kSupplyCount; i++) {
		if (!supplyMatches(i < kChipSupplies ? chip : transceiver, i)) {
			return "unexpected supply or voltage";
		}
	}
	parseRanges(provider);
	if (nwindows != 1 || windows[0].cpu != MEMORY_BASE || windows[0].pci != windows[0].cpu ||
	    windows[0].size == 0 || windows[0].size > CORE_BASE + CORE_SPACE - windows[0].cpu) {
		return "invalid memory window";
	}
	winCPU = windows[0].cpu;
	winPCI = windows[0].pci;
	winSize = windows[0].size;
	dmaMask = PIE_DMA_MASK;
	parseInterruptMap(provider);
	if (!QcomGCCSetUp()) {
		return "no clock controller";
	}
	if (!parf.open(PARF_BASE, PARF_SIZE) || !phy.openNode(transceiver, PHY_BASE, PHY_SIZE) ||
	    !core.open(CORE_BASE, CORE_SIZE) || !config.open(CONFIG_BASE, CONFIG_SIZE)) {
		return "cannot map the registers";
	}
	if (!takePins(provider, chip, handle)) {
		return "no reset or enable pin";
	}
	for (; supplies < kChipSupplies; supplies++) {
		const auto &s = kSupplies[supplies];
		if (!QcomRPMhSetRegulator(s.name, s.mv)) {
			return "cannot power the chip";
		}
	}
	IOSleep(100);
	if (!enable.output(true)) {
		return "cannot enable the chip";
	}
	IOSleep(100);
	const char *problem = setUpClocks();
	if (problem != NULL) {
		return problem;
	}
	if (PieGPIOApplyPinctrl(provider, kConsumer, kPieGPIOWaitNs) != kIOReturnSuccess ||
	    !reset.output(false)) {
		return "cannot set the bus pins";
	}
	if (!setUpWrapper()) {
		return "cannot set up the wrapper";
	}
	problem = setUpStreams(provider);
	if (problem == NULL) {
		problem = setUpPHY(sequence);
	}
	if (problem == NULL) {
		problem = setUpLink();
	}
	if (problem == NULL) {
		problem = setUpMessages(provider);
	}
	if (problem != NULL) {
		return problem;
	}
	if (!linkUp()) {
		return "lost the link before the scan";
	}
	ready = true;
	lastBus = 0;
	memNext = winPCI;
	scanBus(0, 0);
	registerService();
	return NULL;
}

void
QcomPCIe::shutDown(void)
{
	ready = false;
	stopMessages();
	if (messagesOn) {
		core.write(CORE_MSI_ENABLE, 0);
		(void)core.read(CORE_MSI_ENABLE);
		messagesOn = false;
	}
	OSSafeReleaseNULL(target);
	if (training) {
		parf.change(PARF_LTSSM, LTSSM_ENABLE, 0);
		core.write(ATU_BASE + ATU_STRIDE + ATU_ENABLE, 0);
		core.write(ATU_BASE + ATU_ENABLE, 0);
		(void)core.read(ATU_BASE + ATU_ENABLE);
		training = false;
	}
	if (reset.held && !reset.output(false)) {
		IOLog("QcomPCIe: cannot reset the chip\n");
	}
	if (enable.held && !enable.output(false)) {
		IOLog("QcomPCIe: cannot disable the chip\n");
	}
	for (unsigned i = STREAMS; i != 0; i--) {
		QcomSMMURestoreStream(&streams[i - 1]);
	}
	clocks.restore();
	while (buses != 0) {
		QcomRPMhBus(kBuses[--buses], false);
	}
	while (supplies != 0) {
		const char *name = kSupplies[--supplies].name;
		if (!QcomRPMhKeepSupply(name)) {
			QcomRPMhSetRegulator(name, 0);
		}
	}
	enable.close();
	reset.close();
	OSSafeReleaseNULL(intControllers);
	config.close();
	core.close();
	phy.close();
	parf.close();
}

void
QcomPCIe::startThread(void *arg, wait_result_t)
{
	QcomPCIe *self = (QcomPCIe *)arg;
	const char *problem = "no boot volume";
	IOService *pins = NULL;
	uint32_t handle;
	if (RKWaitForBootVolume(60)) {
		IORegistryEntry *tlmm = QcomCopyNode("qcom,sm8250-pinctrl");
		bool found = PieGPIOReadPHandle(tlmm, &handle);
		OSSafeReleaseNULL(tlmm);
		problem = "no pin controller";
		if (found) {
			pins = PieGPIOCopyController(handle, UINT64_MAX);
		}
	}
	if (pins != NULL) {
		pins->release();
		IOService *provider = self->getProvider();
		IORegistryEntry *chip = QcomCopyNode("qcom,qca6390-pmu");
		IORegistryEntry *transceiver = QcomCopyNode("qcom,sm8250-qmp-gen3x1-pcie-phy");
		problem = "missing controller, chip or PHY";
		if (provider != NULL && chip != NULL && transceiver != NULL) {
			problem = self->bringUp(provider, chip, transceiver, handle);
		}
		OSSafeReleaseNULL(transceiver);
		OSSafeReleaseNULL(chip);
	}
	if (problem != NULL) {
		self->shutDown();
		IOLog("QcomPCIe: %s\n", problem);
	}
	self->release();
	thread_terminate(current_thread());
}

bool
QcomPCIe::start(IOService *provider)
{
	IODeviceMemory *memory = provider->getDeviceMemoryWithIndex(0);
	if (memory == NULL) {
		IOLog("QcomPCIe: no controller address\n");
		return false;
	}
	if (memory->getPhysicalAddress() != PARF_BASE) {
		return false;
	}
	if (!super::start(provider) || !RKStartThread(this, &QcomPCIe::startThread, "QcomPCIe")) {
		IOLog("QcomPCIe: cannot start the host thread\n");
		return false;
	}
	return true;
}

void
QcomPCIe::free(void)
{
	shutDown();
	super::free();
}

uint32_t
QcomPCIe::configRead32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	if (!ready || dev != 0 || fn != 0 || bus > 1 || off >= (bus == 0 ? 0xF1D : 0x1000)) {
		return ~0U;
	}
	return bus == 0 ? core.read(off) : linkUp() ? config.read(off) : ~0U;
}

void
QcomPCIe::configWrite32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val)
{
	if (!ready || dev != 0 || fn != 0 || bus > 1 || off >= (bus == 0 ? 0xF1D : 0x1000)) {
		return;
	}
	if (bus == 0) {
		core.write(off, val);
		(void)core.read(off);
	} else if (linkUp()) {
		config.write(off, val);
		if (linkUp()) {
			(void)config.read(off);
		}
	}
}
