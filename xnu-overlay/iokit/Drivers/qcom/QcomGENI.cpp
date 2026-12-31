/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <sys/param.h>

#include "../serialbus/PIESerialBus.h"
#include "QcomGCC.h"
#include "QcomPins.h"
#include "QcomRPMh.h"
#include "QcomRegisters.h"

enum {
	SE_FORCE_DEFAULT     = 0x020,
	SE_OUTPUT_CONTROL    = 0x024,
	SE_CLOCK_GATES       = 0x028,
	SE_STATE             = 0x040,
	SE_CLOCK_CONFIG      = 0x048,
	SE_FIFO_DISABLED     = 0x064,
	SE_FIRMWARE          = 0x068,
	SE_CLOCK_SELECT      = 0x07C,
	SE_SPI_CPHA          = 0x224,
	SE_SPI_LOOPBACK      = 0x22C,
	SE_SPI_CPOL          = 0x230,
	SE_SPI_INVERT_SELECT = 0x24C,
	SE_SPI_SELECT        = 0x250,
	SE_BYTE_GRANULARITY  = 0x254,
	SE_DMA_MODE          = 0x258,
	SE_SPI_CONFIG        = 0x25C,
	SE_TX_PACKING        = 0x260,
	SE_SPI_WORD_LENGTH   = 0x268,
	SE_TX_LENGTH         = 0x26C,
	SE_RX_LENGTH         = 0x270,
	SE_I2C_COUNTERS      = 0x278,
	SE_SPI_DELAYS        = 0x278,
	SE_RX_PACKING        = 0x284,
	SE_COMMAND           = 0x600,
	SE_COMMAND_CONTROL   = 0x604,
	SE_STATUS            = 0x610,
	SE_INTERRUPTS        = 0x614,
	SE_STATUS_CLEAR      = 0x618,
	SE_S_INTERRUPTS      = 0x644,
	SE_S_STATUS_CLEAR    = 0x648,
	SE_TX_FIFO           = 0x700,
	SE_RX_FIFO           = 0x780,
	SE_TX_FIFO_STATUS    = 0x800,
	SE_RX_FIFO_STATUS    = 0x804,
	SE_RX_WATERMARK      = 0x810,
	SE_RX_READY_MARK     = 0x814,
	SE_DMA_TX_CLEAR      = 0xC44,
	SE_DMA_RX_CLEAR      = 0xD44,
	SE_GSI_EVENTS        = 0xE18,
	SE_INTERRUPT_LINES   = 0xE1C,
	SE_TX_PARAMETERS     = 0xE24,
	SE_RX_PARAMETERS     = 0xE28,
	SE_DMA_CONFIG        = 0xE30,

	PROTOCOL_SPI         = 1,
	PROTOCOL_I2C         = 3,

	COMMAND_SHIFT        = 27,
	SPI_TX               = 1,
	SPI_RX               = 2,
	SPI_TX_RX            = 7,
	I2C_WRITE            = 1,
	I2C_READ             = 2,
	I2C_ADDRESS_SHIFT    = 9,
	I2C_NO_STOP          = 1U << 2,

	CONTROL_ABORT        = 1U << 1,
	CONTROL_CANCEL       = 1U << 2,

	STATE_ACTIVE         = 1U << 0,
	STATUS_REFUSED       = 3U << 1,
	STATUS_DONE          = 1U << 0,
	STATUS_BAD_COMMAND   = 7U << 1,
	STATUS_CANCELLED     = 1U << 4,
	STATUS_ABORTED       = 1U << 5,
	STATUS_I2C_NO_ANSWER = 1U << 10,
	STATUS_I2C_ERROR     = 3U << 12,

	FIFO_WORDS           = 0x3F,
	CRYSTAL_HZ           = 19200000,
	NAP_US               = 100,
	MAX_BYTES            = 64,
};

static const struct SerialPort {
	uint32_t wrapper, engine, protocol;
	uint32_t voteRegister, votes;
	uint32_t clocks[4];
	uint32_t engineVote, clock;
	const char *consumer;
} kPorts[] = {
	{ 0x008C0000, 0x00894000, PROTOCOL_SPI, GCC_VOTES_2, 0xF,
	    { 0x1E004, 0x1E008, 0x23270, 0x23278 }, 1U << 9, 0x1E5FC, "QcomSPI19" },
	{ 0x00AC0000, 0x00A94000, PROTOCOL_I2C, GCC_VOTES_1, 0xFU << 18,
	    { 0x18004, 0x18008, 0x23138, 0x23140 }, 1U << 27, 0x185FC, "QcomI2C13" },
	{ 0x009C0000, 0x00988000, PROTOCOL_I2C, GCC_VOTES_1, 0xFU << 6,
	    { 0x17004, 0x17008, 0x23000, 0x23008 }, 1U << 12, 0x1726C, "QcomI2C2" },
};

class QcomGENI : public IOService
{
	OSDeclareDefaultStructors(QcomGENI);

	static void startThread(void *arg, wait_result_t);

public:
	const SerialPort *port;
	IOService *pins;

	virtual bool start(IOService *provider) override;
	virtual void free(void) override;
};

OSDefineMetaClassAndStructors(QcomGENI, IOService);

bool
QcomGENI::start(IOService *provider)
{
	IODeviceMemory *range = provider->getDeviceMemoryWithIndex(0);
	if (range == NULL || !QcomNodeEnabled(provider) || !IOService::start(provider)) {
		return false;
	}
	for (const SerialPort &p : kPorts) {
		if (range->getPhysicalAddress() == p.wrapper) {
			port = &p;
			if (RKStartThread(this, startThread, "QcomGENI")) {
				return true;
			}
			break;
		}
	}
	IOLog("QcomGENI: cannot start wrapper %.48s\n", provider->getName());
	return false;
}

void
QcomGENI::startThread(void *arg, wait_result_t)
{
	QcomGENI *self = (QcomGENI *)arg;
	IORegistryEntry *node = QcomCopyNode("qcom,sm8250-pinctrl");
	uint32_t handle;
	bool found = PieGPIOReadPHandle(node, &handle);
	OSSafeReleaseNULL(node);
	if (found) {
		self->pins = PieGPIOCopyController(handle, UINT64_MAX);
	}
	IOService *provider = self->getProvider();
	if (self->pins != NULL && provider != NULL && !self->isInactive()) {
		self->registerService();
		RPiPublishDTChildren(self, provider);
	} else {
		IOLog("QcomGENI: %x has no pin controller\n", self->port->wrapper);
	}
	self->release();
	thread_terminate(current_thread());
}

void
QcomGENI::free(void)
{
	OSSafeReleaseNULL(pins);
	IOService::free();
}

static bool
readCell(IORegistryEntry *node, const char *key, uint32_t *value)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(key));
	if (data == NULL || data->getLength() != sizeof(uint32_t)) {
		return false;
	}
	*value = OSReadBigInt32(data->getBytesNoCopy(), 0);
	return true;
}

static bool
supplyMatches(IORegistryEntry *child)
{
	uint32_t handle, uv;
	if (!readCell(child, "vio-supply", &handle) || handle == 0) {
		return false;
	}
	IORegistryEntry *regulator = PieGPIOCopyNodeForPHandle(handle);
	IORegistryEntry *pmic = regulator != NULL ? regulator->copyParentEntry(gIODTPlane) : NULL;
	OSData *id = pmic != NULL ? OSDynamicCast(OSData, pmic->getProperty("qcom,pmic-id")) : NULL;
	bool ok = id != NULL && id->getLength() == 2 && !memcmp(id->getBytesNoCopy(), "c", 2) &&
	    !strcmp(regulator->getName(), "ldo1") && QcomNodeEnabled(regulator) &&
	    readCell(regulator, "regulator-min-microvolt", &uv) && uv == 1800000 &&
	    readCell(regulator, "regulator-max-microvolt", &uv) && uv == 1800000;
	OSSafeReleaseNULL(pmic);
	OSSafeReleaseNULL(regulator);
	return ok;
}

struct QcomEngine : QcomRegisters {
	const SerialPort *port;
	QcomGCCState clocks;
	IOLock *lock;
	bool bus, supplied, claimed, dead, failed, unconfirmed;

	const char *setUp(IOService *provider, uint32_t protocol);
	bool supplyChildren(IOService *provider);
	void tearDown();
	int acquire();
	void setPacking(unsigned bits);
	bool waitFor(uint32_t bits, uint32_t us, bool retry = false);
	bool stopCommand();
	int run(uint32_t command, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes, uint32_t us);
	int finish(int error);
};

bool
QcomEngine::supplyChildren(IOService *provider)
{
	OSIterator *children = provider->getChildIterator(gIODTPlane);
	if (children == NULL) {
		return false;
	}
	bool ok = true;
	while (IORegistryEntry *child = OSDynamicCast(IORegistryEntry, children->getNextObject())) {
		if (QcomNodeEnabled(child) && child->getProperty("vio-supply") != NULL) {
			if (!supplyMatches(child)) {
				ok = false;
				break;
			}
			if (!supplied && !(supplied = QcomRPMhSetRegulator("ldoc1", 1800))) {
				ok = false;
				break;
			}
		}
	}
	children->release();
	return ok;
}

const char *
QcomEngine::setUp(IOService *provider, uint32_t protocol)
{
	QcomGENI *parent = OSDynamicCast(QcomGENI, provider->getProvider());
	if (parent == NULL || parent->port->protocol != protocol || !QcomNodeEnabled(provider)) {
		return "unknown engine";
	}
	port = parent->port;
	lock = IOLockAlloc();
	if (lock == NULL || !openNode(provider, port->engine, 0x1000)) {
		return "no lock or registers";
	}
	if (!QcomGCCSetUp() || !(bus = QcomRPMhBus("QUP0", true)) || !clocks.votes(port->votes, port->voteRegister)) {
		return "cannot start wrapper";
	}
	for (uint32_t branch : port->clocks) {
		if (!QcomGCCBranchWait(branch)) {
			return "wrapper clock stopped";
		}
	}
	if (!clocks.votes(port->engineVote, port->voteRegister) || !QcomGCCBranchWait(port->clock)) {
		return "engine clock stopped";
	}
	if (((read(SE_FIRMWARE) >> 8) & 0xFF) != protocol) {
		return "wrong firmware protocol";
	}
	unsigned txWords = (read(SE_TX_PARAMETERS) >> 16) & FIFO_WORDS;
	unsigned rxWords = (read(SE_RX_PARAMETERS) >> 16) & FIFO_WORDS;
	if ((read(SE_FIFO_DISABLED) & 1) || 4 * txWords < MAX_BYTES || 4 * rxWords < MAX_BYTES) {
		return "FIFOs off or too small";
	}
	int select = clocks.serialCrystal(port->clock + 4);
	if (select < 0) {
		return "no crystal clock";
	}
	if (port->engine == 0x00A94000 && !supplyChildren(provider)) {
		return "cannot enable I2C supply";
	}
	IORegistryEntry *group = protocol == PROTOCOL_SPI ?
	    QcomPinGroup("gpio0\0gpio1\0gpio2\0gpio3", "qup19", 6) : port->engine == 0x00A94000 ?
	    QcomPinGroup("gpio36\0gpio37", "qup13", 2) : QcomPinGroup("gpio115\0gpio116", "qup2", 2);
	claimed = group != NULL && PieGPIOCall(parent->pins, kPieGPIOSetPinctrl, group,
	    (void *)port->consumer, NULL) == kIOReturnSuccess;
	OSSafeReleaseNULL(group);
	if (!claimed) {
		return "pins unavailable";
	}
	write(SE_CLOCK_GATES, read(SE_CLOCK_GATES) | 0x7F);
	write(SE_DMA_CONFIG, read(SE_DMA_CONFIG) | 0xF);
	write(SE_OUTPUT_CONTROL, 0x7F);
	write(SE_FORCE_DEFAULT, 1);
	write(SE_DMA_MODE, read(SE_DMA_MODE) & ~1U);
	write(SE_GSI_EVENTS, 0);
	write(SE_INTERRUPT_LINES, 0);
	write(SE_INTERRUPTS, 0);
	write(SE_S_INTERRUPTS, 0);
	write(SE_RX_WATERMARK, rxWords - 4);
	write(SE_RX_READY_MARK, rxWords - 2);
	write(SE_STATUS_CLEAR, ~0U);
	write(SE_S_STATUS_CLEAR, ~0U);
	write(SE_DMA_TX_CLEAR, ~0U);
	write(SE_DMA_RX_CLEAR, ~0U);
	write(SE_CLOCK_SELECT, (uint32_t)select);
	return NULL;
}

void
QcomEngine::tearDown()
{
	if (claimed) {
		PieGPIOReleaseAll(port->consumer);
		claimed = false;
	}
	if (supplied) {
		if (!QcomRPMhSetRegulator("ldoc1", 0)) {
			IOLog("QcomGENI: cannot release ldoc1\n");
		}
		supplied = false;
	}
	clocks.restore();
	if (bus) {
		if (!QcomRPMhBus("QUP0", false)) {
			IOLog("QcomGENI: cannot release QUP0\n");
		}
		bus = false;
	}
	close();
	if (lock != NULL) {
		IOLockFree(lock);
		lock = NULL;
	}
}

int
QcomEngine::acquire()
{
	uint64_t deadline;
	clock_interval_to_deadline(500, kMillisecondScale, &deadline);
	while (!IOLockTryLock(lock)) {
		if (mach_absolute_time() >= deadline) {
			IOLog("%s: bus busy\n", port->consumer);
			return ETIMEDOUT;
		}
		IOSleep(1);
	}
	if (dead) {
		IOLockUnlock(lock);
		return EIO;
	}
	return 0;
}

void
QcomEngine::setPacking(unsigned bits)
{
	uint32_t bytes[4];
	unsigned size = bits / 8;
	for (unsigned i = 0; i < 4; i++) {
		unsigned first = (i / size + 1) * bits - 1 - 8 * (i % size);
		bytes[i] = first << 5 | 1U << 4 | 7U << 1 | (i == 3 ? 1 : 0);
	}
	for (unsigned i = 0; i < 4; i += 2) {
		uint32_t value = bytes[i] | bytes[i + 1] << 10;
		write(SE_TX_PACKING + 2 * i, value);
		write(SE_RX_PACKING + 2 * i, value);
	}
	write(SE_BYTE_GRANULARITY, bits >> 4);
}

bool
QcomEngine::waitFor(uint32_t bits, uint32_t us, bool retry)
{
	for (uint32_t t = 0; ; t += 2) {
		uint32_t status = read(SE_STATUS) & bits;
		if (status && (!retry || status != STATUS_DONE ||
		    (!(read(SE_STATE) & STATE_ACTIVE) && !(read(SE_TX_FIFO_STATUS) & FIFO_WORDS)))) {
			return true;
		}
		if (t >= us) {
			return false;
		}
		IODelay(2);
	}
}

bool
QcomEngine::stopCommand()
{
	write(SE_STATUS_CLEAR, ~0U);
	write(SE_COMMAND_CONTROL, CONTROL_CANCEL);
	if (!waitFor(STATUS_CANCELLED, 1000)) {
		write(SE_COMMAND_CONTROL, CONTROL_ABORT);
		if (!waitFor(STATUS_ABORTED, 1000)) {
			if (read(SE_STATE) & STATE_ACTIVE) {
				return false;
			}
			unconfirmed = true;
		}
	}
	for (unsigned n = read(SE_RX_FIFO_STATUS) & FIFO_WORDS; n != 0; n--) {
		(void)read(SE_RX_FIFO);
	}
	write(SE_FORCE_DEFAULT, 1);
	write(SE_STATUS_CLEAR, ~0U);
	return !(read(SE_RX_FIFO_STATUS) & FIFO_WORDS);
}

int
QcomEngine::run(uint32_t command, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes, uint32_t us)
{
	bool retry = unconfirmed;
	unconfirmed = false;
	if (retry && (read(SE_STATE) & STATE_ACTIVE)) {
		dead = true;
		return EIO;
	}
	if (read(SE_TX_FIFO_STATUS) & FIFO_WORDS) {
		dead = !stopCommand();
		return EIO;
	}
	write(SE_STATUS_CLEAR, ~0U);
	write(SE_COMMAND, command);
	for (unsigned at = 0; at < txBytes; at += 4) {
		uint32_t word = 0;
		memcpy(&word, (const uint8_t *)tx + at, MIN(txBytes - at, 4U));
		write(SE_TX_FIFO, word);
	}
	if (us >= NAP_US) {
		uint64_t end;
		clock_interval_to_deadline(us, kMicrosecondScale, &end);
		if (assert_wait_deadline((event_t)this, THREAD_UNINT, end) == THREAD_WAITING) {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	uint32_t errors = STATUS_BAD_COMMAND;
	if (port->protocol == PROTOCOL_I2C) {
		errors |= STATUS_I2C_NO_ANSWER | STATUS_I2C_ERROR;
	}
	bool ended = waitFor(STATUS_DONE | errors, 2 * us + 5000, retry);
	bool idle = retry && !ended && !(read(SE_STATE) & STATE_ACTIVE);
	uint32_t status = read(SE_STATUS);
	ended = ended || (status & errors) || ((status & STATUS_DONE) &&
	    (!retry || (idle && !(read(SE_TX_FIFO_STATUS) & FIFO_WORDS))));
	if (!ended || (status & errors)) {
		bool refused = (retry && (status & STATUS_REFUSED)) || (!ended && idle);
		dead = !stopCommand() || refused;
		return !ended ? ETIMEDOUT : (status & STATUS_I2C_NO_ANSWER) ? ENXIO : EIO;
	}
	unsigned words = read(SE_RX_FIFO_STATUS) & FIFO_WORDS;
	if (words != (rxBytes + 3) / 4) {
		dead = !stopCommand();
		return EIO;
	}
	for (unsigned at = 0; at < rxBytes; at += 4) {
		uint32_t word = read(SE_RX_FIFO);
		memcpy((uint8_t *)rx + at, &word, MIN(rxBytes - at, 4U));
	}
	write(SE_STATUS_CLEAR, status);
	return 0;
}

int
QcomEngine::finish(int error)
{
	if (dead || (error != 0 && !failed)) {
		IOLog("%s: %s%s\n", port->consumer, error == ETIMEDOUT ? "timeout" : error == ENXIO ?
		    "no answer" : "transfer failed", dead ? ", engine disabled" : "");
	}
	failed = error != 0;
	IOLockUnlock(lock);
	return error;
}

class QcomSPI : public PIESPIController
{
	OSDeclareDefaultStructors(QcomSPI);

	QcomEngine engine;

public:
	virtual bool start(IOService *provider) override;
	virtual void free(void) override;
	virtual unsigned maxBytes(void) override { return MAX_BYTES; }
	virtual int transfer(IOService *device, const void *tx, void *rx, unsigned words, unsigned bits) override;
};

OSDefineMetaClassAndStructors(QcomSPI, PIESPIController);

bool
QcomSPI::start(IOService *provider)
{
	if (!PIESPIController::start(provider)) {
		return false;
	}
	const char *problem = engine.setUp(provider, PROTOCOL_SPI);
	if (problem != NULL) {
		IOLog("QcomSPI: %.48s: %s\n", provider->getName(), problem);
		engine.tearDown();
		return false;
	}
	engine.write(SE_SPI_LOOPBACK, 0);
	engine.write(SE_SPI_INVERT_SELECT, 0);
	engine.write(SE_SPI_CONFIG, 0);
	engine.write(SE_SPI_DELAYS, 0);
	registerService();
	RPiPublishDTChildren(this, provider);
	return true;
}

void
QcomSPI::free(void)
{
	engine.tearDown();
	PIESPIController::free();
}

int
QcomSPI::transfer(IOService *device, const void *tx, void *rx, unsigned words, unsigned bits)
{
	uint32_t select, hz;
	if (!PIESerialBusAddress(device, &select) || select > 3 || !readCell(device, "spi-max-frequency", &hz) || !hz) {
		return EINVAL;
	}
	uint32_t divider = 1 + (CRYSTAL_HZ - 1) / hz;
	if (divider > 0xFFF) {
		return EINVAL;
	}
	int error = engine.acquire();
	if (error != 0) {
		return error;
	}
	engine.write(SE_CLOCK_CONFIG, divider << 4 | 1);
	engine.write(SE_SPI_SELECT, select);
	engine.write(SE_SPI_CPHA, device->getProperty("spi-cpha") != NULL ? 1 : 0);
	engine.write(SE_SPI_CPOL, device->getProperty("spi-cpol") != NULL ? 4 : 0);
	engine.setPacking(bits);
	engine.write(SE_SPI_WORD_LENGTH, bits - 4);
	engine.write(SE_TX_LENGTH, tx != NULL ? words : 0);
	engine.write(SE_RX_LENGTH, rx != NULL ? words : 0);
	uint32_t command = tx == NULL ? SPI_RX : rx == NULL ? SPI_TX : SPI_TX_RX;
	unsigned bytes = words * bits / 8;
	uint32_t us = (uint32_t)((uint64_t)words * bits * 1000000 / (CRYSTAL_HZ / divider));
	error = engine.run(command << COMMAND_SHIFT, tx, tx != NULL ? bytes : 0, rx, rx != NULL ? bytes : 0, us);
	return engine.finish(error);
}

class QcomI2C : public PIEI2CController
{
	OSDeclareDefaultStructors(QcomI2C);

	QcomEngine engine;
	uint32_t khz;

public:
	virtual bool start(IOService *provider) override;
	virtual void free(void) override;
	virtual unsigned maxBytes(void) override { return MAX_BYTES; }
	virtual int transfer(IOService *device, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes) override;
};

OSDefineMetaClassAndStructors(QcomI2C, PIEI2CController);

bool
QcomI2C::start(IOService *provider)
{
	if (!PIEI2CController::start(provider)) {
		return false;
	}
	uint32_t hz = 100000;
	if (provider->getProperty("clock-frequency") != NULL &&
	    (!readCell(provider, "clock-frequency", &hz) || (hz != 400000 && hz != 100000))) {
		IOLog("QcomI2C: unsupported clock frequency\n");
		return false;
	}
	const char *problem = engine.setUp(provider, PROTOCOL_I2C);
	if (problem != NULL) {
		IOLog("QcomI2C: %.48s: %s\n", provider->getName(), problem);
		engine.tearDown();
		return false;
	}
	khz = hz / 1000;
	engine.write(SE_CLOCK_CONFIG, (khz == 400 ? 2U : 7U) << 4 | 1);
	engine.write(SE_I2C_COUNTERS, khz == 400 ? (5U << 20 | 12U << 10 | 24) : (10U << 20 | 11U << 10 | 26));
	engine.setPacking(8);
	registerService();
	RPiPublishDTChildren(this, provider);
	return true;
}

void
QcomI2C::free(void)
{
	engine.tearDown();
	PIEI2CController::free();
}

int
QcomI2C::transfer(IOService *device, const void *tx, unsigned txBytes, void *rx, unsigned rxBytes)
{
	uint32_t address;
	if (!PIESerialBusAddress(device, &address) || address > 0x7F) {
		return EINVAL;
	}
	int error = engine.acquire();
	if (error != 0) {
		return error;
	}
	if (txBytes != 0) {
		engine.write(SE_TX_LENGTH, txBytes);
		error = engine.run(I2C_WRITE << COMMAND_SHIFT | address << I2C_ADDRESS_SHIFT | (rxBytes ? I2C_NO_STOP : 0),
		    tx, txBytes, NULL, 0, (txBytes + 1) * 9000 / khz);
	}
	if (error == 0 && rxBytes != 0) {
		engine.write(SE_RX_LENGTH, rxBytes);
		error = engine.run(I2C_READ << COMMAND_SHIFT | address << I2C_ADDRESS_SHIFT,
		    NULL, 0, rx, rxBytes, (rxBytes + 1) * 9000 / khz);
	}
	return engine.finish(error);
}
