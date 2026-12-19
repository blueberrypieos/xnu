/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <mach/mach_time.h>

#include "H700TWI.h"
#include "H700SoC.h"
#include "../rpi/RPiPlatform.h"

enum {
	TWI_ADDRESS = 0, TWI_EXT_ADDRESS = 4, TWI_DATA = 8, TWI_CONTROL = 0x0c,
	TWI_STATUS = 0x10, TWI_DIVIDER = 0x14, TWI_RESET = 0x18, TWI_LINE = 0x20,
	CONTROL_ACK = 1U << 2, CONTROL_PENDING = 1U << 3, CONTROL_STOP = 1U << 4,
	CONTROL_START = 1U << 5, CONTROL_ENABLE = 1U << 6,
	STATUS_START = 0x08, STATUS_RESTART = 0x10, STATUS_WRITE_ADDRESS = 0x18,
	STATUS_WRITE_BYTE = 0x28, STATUS_READ_ADDRESS = 0x40, STATUS_READ_BYTE = 0x50,
	STATUS_READ_LAST = 0x58, STATUS_IDLE = 0xf8,
	R_TWI_BGR = 0x19c, R_TWI_GATE = 1U, R_TWI_RELEASE = 1U << 16,
	DIVIDER_100KHZ = (11U << 3) | 1U,
	LINE_SDA_DRIVE = 1U, LINE_SDA_HIGH = 1U << 1, LINE_SCL_DRIVE = 1U << 2, LINE_SCL_HIGH = 1U << 3,
	LINE_SDA = 1U << 4, LINE_SCL = 1U << 5, LINE_RELEASED = LINE_SDA_HIGH | LINE_SCL_HIGH,
	RECOVERY_PULSES = 9, RECOVERY_ATTEMPTS = 3, HALF_CLOCK_US = 5,
};

OSDefineMetaClassAndStructors(H700TWI, IOService);

uint32_t H700TWI::rd(unsigned off) { return *(volatile uint32_t *)(fMap->getVirtualAddress() + off); }

void
H700TWI::wr(unsigned off, uint32_t value)
{
	*(volatile uint32_t *)(fMap->getVirtualAddress() + off) = value;
	OSSynchronizeIO();
}

bool
H700TWI::idle(uint64_t deadline)
{
	do {
		if ((rd(TWI_CONTROL) & CONTROL_STOP) == 0 && (rd(TWI_STATUS) & 0xff) == STATUS_IDLE) { return true; }
		IODelay(2);
	} while (mach_absolute_time() < deadline);
	return false;
}

uint32_t
H700TWI::lines(void)
{
	return rd(TWI_LINE) & (LINE_SDA | LINE_SCL);
}

void
H700TWI::drive(uint32_t value)
{
	wr(TWI_LINE, value);
	IODelay(HALF_CLOCK_US);
}

bool
H700TWI::recover(void)
{
	for (unsigned attempt = 0; attempt < RECOVERY_ATTEMPTS; attempt++) {
		bool released = false;
		if (lines() == (LINE_SDA | LINE_SCL)) {
			drive(LINE_SCL_DRIVE | LINE_SCL_HIGH | LINE_SDA_DRIVE | LINE_SDA_HIGH);
			drive(LINE_SCL_DRIVE | LINE_SCL_HIGH | LINE_SDA_DRIVE);
			drive(LINE_SCL_DRIVE | LINE_SCL_HIGH | LINE_SDA_DRIVE | LINE_SDA_HIGH);
			released = lines() == (LINE_SDA | LINE_SCL);
		}
		for (unsigned n = 0; n < RECOVERY_PULSES && !released; n++) {
			drive(LINE_SCL_DRIVE | LINE_SDA_DRIVE | LINE_SDA_HIGH);
			drive(LINE_SCL_DRIVE | LINE_SDA_DRIVE);
			drive(LINE_SCL_DRIVE | LINE_SCL_HIGH | LINE_SDA_DRIVE);
			drive(LINE_SCL_DRIVE | LINE_SCL_HIGH | LINE_SDA_DRIVE | LINE_SDA_HIGH);
			released = lines() == (LINE_SDA | LINE_SCL);
		}
		drive(LINE_RELEASED);
		if (released && lines() == (LINE_SDA | LINE_SCL)) { return true; }
	}
	return false;
}

bool
H700TWI::reset(void)
{
	fReady = false;
	wr(TWI_CONTROL, 0);
	wr(TWI_RESET, 1U);
	uint64_t deadline;
	clock_interval_to_deadline(1000, kMicrosecondScale, &deadline);
	while ((rd(TWI_RESET) & 1U) != 0) {
		if (mach_absolute_time() >= deadline) { return false; }
		IODelay(2);
	}
	IODelay(HALF_CLOCK_US);
	if (!recover()) { return false; }
	wr(TWI_DIVIDER, DIVIDER_100KHZ);
	wr(TWI_ADDRESS, 0);
	wr(TWI_EXT_ADDRESS, 0);
	wr(TWI_CONTROL, CONTROL_ENABLE | CONTROL_PENDING | CONTROL_STOP);
	clock_interval_to_deadline(1000, kMicrosecondScale, &deadline);
	fReady = idle(deadline);
	return fReady;
}

IOReturn
H700TWI::step(uint32_t flags, uint8_t expected, uint64_t deadline)
{
	if (mach_absolute_time() >= deadline) { return kIOReturnTimeout; }
	wr(TWI_CONTROL, CONTROL_ENABLE | CONTROL_PENDING | flags);
	uint64_t byteEnd;
	clock_interval_to_deadline(1000, kMicrosecondScale, &byteEnd);
	if (deadline < byteEnd) { byteEnd = deadline; }
	while ((rd(TWI_CONTROL) & CONTROL_PENDING) == 0) {
		if (mach_absolute_time() >= byteEnd) {
			if ((rd(TWI_CONTROL) & CONTROL_PENDING) != 0) { break; }
			return kIOReturnTimeout;
		}
		IODelay(2);
	}
	uint8_t status = (uint8_t)rd(TWI_STATUS);
	if (status == expected) { return kIOReturnSuccess; }
	if (status == 0x20 || status == 0x30 || status == 0x48) { return kIOReturnNoDevice; }
	return status == 0x38 ? kIOReturnBusy : kIOReturnIOError;
}

IOReturn
H700TWI::send(uint8_t value, uint8_t expected, uint64_t deadline)
{
	wr(TWI_DATA, value);
	return step(0, expected, deadline);
}

IOReturn
H700TWI::transfer(uint8_t address, uint8_t reg, uint8_t *data, uint32_t length, bool read)
{
	if (data == NULL || address > 0x7f || length == 0 || length > 32 || (uint32_t)reg + length > 256) {
		return kIOReturnBadArgument;
	}
	if (fLock == NULL) { return kIOReturnNotReady; }
	if (__atomic_load_n(&fStopping, __ATOMIC_ACQUIRE)) { return kIOReturnOffline; }
	uint64_t lockEnd;
	clock_interval_to_deadline(20, kMillisecondScale, &lockEnd);
	while (!IOLockTryLock(fLock)) {
		if (mach_absolute_time() >= lockEnd) { return kIOReturnTimeout; }
		IOSleep(1);
	}
	if (__atomic_load_n(&fStopping, __ATOMIC_ACQUIRE)) { IOLockUnlock(fLock); return kIOReturnOffline; }
	if (!fReady && !reset()) { IOLockUnlock(fLock); return kIOReturnNotReady; }
	uint64_t deadline;
	clock_interval_to_deadline(2000 + (length + 4) * 400, kMicrosecondScale, &deadline);
	IOReturn ret = step(CONTROL_START, STATUS_START, deadline);
	if (ret == kIOReturnSuccess) { ret = send((uint8_t)(address << 1), STATUS_WRITE_ADDRESS, deadline); }
	if (ret == kIOReturnSuccess) { ret = send(reg, STATUS_WRITE_BYTE, deadline); }
	if (read && ret == kIOReturnSuccess) {
		ret = step(CONTROL_START, STATUS_RESTART, deadline);
		if (ret == kIOReturnSuccess) { ret = send((uint8_t)((address << 1) | 1), STATUS_READ_ADDRESS, deadline); }
	}
	for (uint32_t i = 0; ret == kIOReturnSuccess && i < length; i++) {
		if (read) {
			bool last = i + 1 == length;
			ret = step(last ? 0 : CONTROL_ACK, last ? STATUS_READ_LAST : STATUS_READ_BYTE, deadline);
			if (ret == kIOReturnSuccess) { data[i] = (uint8_t)rd(TWI_DATA); }
		} else {
			ret = send(data[i], STATUS_WRITE_BYTE, deadline);
		}
	}
	wr(TWI_CONTROL, CONTROL_ENABLE | CONTROL_PENDING | CONTROL_STOP);
	uint64_t stopEnd;
	clock_interval_to_deadline(1000, kMicrosecondScale, &stopEnd);
	if (!idle(stopEnd) && ret == kIOReturnSuccess) { ret = kIOReturnTimeout; }
	if (ret != kIOReturnSuccess && !reset()) {
		uint32_t state = lines();
		IOLog("H700TWI: R_I2C reset failed, SDA %u SCL %u\n", (state & LINE_SDA) != 0, (state & LINE_SCL) != 0);
		ret = kIOReturnNotReady;
	}
	IOLockUnlock(fLock);
	return ret;
}

IOReturn
H700TWI::readRegisters(uint8_t address, uint8_t reg, uint8_t *data, uint32_t length)
{
	return transfer(address, reg, data, length, true);
}

IOReturn
H700TWI::writeRegisters(uint8_t address, uint8_t reg, const uint8_t *data, uint32_t length)
{
	return transfer(address, reg, const_cast<uint8_t *>(data), length, false);
}

bool
H700TWI::start(IOService *provider)
{
	if (!IOService::start(provider)) { return false; }
	fLock = IOLockAlloc();
	fMap = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
	if (fLock == NULL || fMap == NULL || fMap->getPhysicalAddress() != 0x07081400 || fMap->getLength() < TWI_LINE + 4) {
		IOLog("H700TWI: no R_I2C registers\n");
		return false;
	}
	uint32_t gate;
	if (pie_sunxi_update(PIE_SUNXI_R_CCU, R_TWI_BGR, R_TWI_GATE, R_TWI_GATE) != kIOReturnSuccess ||
	    pie_sunxi_update(PIE_SUNXI_R_CCU, R_TWI_BGR, R_TWI_RELEASE, R_TWI_RELEASE) != kIOReturnSuccess ||
	    pie_sunxi_read(PIE_SUNXI_R_CCU, R_TWI_BGR, &gate) != kIOReturnSuccess ||
	    (gate & (R_TWI_GATE | R_TWI_RELEASE)) != (R_TWI_GATE | R_TWI_RELEASE) ||
	    H700PinFunction(11, 0, 3) != kIOReturnSuccess || H700PinFunction(11, 1, 3) != kIOReturnSuccess) {
		IOLog("H700TWI: R_I2C clock or pins failed\n");
		return false;
	}
	if (!reset()) {
		uint32_t state = lines();
		IOLog("H700TWI: R_I2C reset failed, SDA %u SCL %u\n", (state & LINE_SDA) != 0, (state & LINE_SCL) != 0);
		return false;
	}
	IOLog("H700TWI: R_I2C at 0x07081400, 100 kHz, polled\n");
	registerService();
	RPiPublishDTChildren(this, provider);
	return true;
}

void
H700TWI::stop(IOService *provider)
{
	__atomic_store_n(&fStopping, true, __ATOMIC_RELEASE);
	if (fLock != NULL) {
		uint64_t end;
		clock_interval_to_deadline(20, kMillisecondScale, &end);
		bool locked;
		do {
			locked = IOLockTryLock(fLock);
			if (locked || IOPMRootDomainGetWillShutdown() || mach_absolute_time() >= end) { break; }
			IOSleep(1);
		} while (true);
		if (locked) {
			if (fMap != NULL) { wr(TWI_CONTROL, 0); }
			IOLockUnlock(fLock);
		} else { IOLog("H700TWI: stop deferred, bus busy\n"); }
	}
	IOService::stop(provider);
}

void
H700TWI::free(void)
{
	if (IOPMRootDomainGetWillShutdown()) { return; }
	OSSafeReleaseNULL(fMap);
	if (fLock != NULL) { IOLockFree(fLock); }
	IOService::free();
}
