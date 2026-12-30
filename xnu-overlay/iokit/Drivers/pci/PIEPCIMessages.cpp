/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOInterruptController.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSAtomic.h>
#include <sys/errno.h>

#include "PIEPCIMessages.h"

class PIEPCIMessageController : public IOInterruptController
{
	OSDeclareDefaultStructors(PIEPCIMessageController);

	PIEPCIMessageHost *host;
	IOService *parent;
	int parentSource;
	IOLock *useLock;
	IOSimpleLock *maskLock;
	uint32_t used;
	volatile uint32_t masked;

	void setMask(uint32_t clear, uint32_t set);

public:
	const OSSymbol *name;

	bool setUp(PIEPCIMessageHost *owner, IOService *provider, int source);
	int reserve(unsigned count, bool aligned, uint32_t *first);
	void giveBack(unsigned count, uint32_t first);
	void tearDown(void);

	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerInterrupt(IOService *nub, int source, void *target, IOInterruptHandler handler,
	    void *refCon) APPLE_KEXT_OVERRIDE;
	virtual IOInterruptAction getInterruptHandlerAddress(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn handleInterrupt(void *refCon, IOService *nub, int source) APPLE_KEXT_OVERRIDE;
	virtual int getVectorType(IOInterruptVectorNumber number, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void disableVectorHard(IOInterruptVectorNumber number, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	virtual void enableVector(IOInterruptVectorNumber number, IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
};

#define super IOInterruptController
OSDefineMetaClassAndStructors(PIEPCIMessageController, IOInterruptController);

static uint32_t
bitsOf(unsigned count, uint32_t first)
{
	return (count < 32 ? (1U << count) - 1 : ~0U) << first;
}

bool
PIEPCIMessageController::setUp(PIEPCIMessageHost *owner, IOService *provider, int source)
{
	host = owner;
	masked = ~0U;
	useLock = IOLockAlloc();
	maskLock = IOSimpleLockAlloc();
	vectors = IONewZero(IOInterruptVector, PIE_PCI_MESSAGES);
	char text[96];
	snprintf(text, sizeof(text), "%s %s %s", owner->getMetaClass()->getClassName(), provider->getName(),
	    provider->getLocation() != NULL ? provider->getLocation() : "");
	name = OSSymbol::withCString(text);
	if (useLock == NULL || maskLock == NULL || vectors == NULL || name == NULL) {
		return false;
	}
	for (unsigned i = 0; i < PIE_PCI_MESSAGES; i++) {
		vectors[i].interruptLock = IOLockAlloc();
		if (vectors[i].interruptLock == NULL) {
			return false;
		}
	}
	host->maskMessages(masked);
	host->clearMessages(~0U);
	if (provider->registerInterrupt(source, this, getInterruptHandlerAddress(), NULL) != kIOReturnSuccess) {
		return false;
	}
	parent = provider;
	parent->retain();
	parentSource = source;
	getPlatform()->registerInterruptController((OSSymbol *)(uintptr_t)name, this);
	provider->enableInterrupt(source);
	return true;
}

/* While the parent is still attached. No message is delivered once it returns. */
void
PIEPCIMessageController::tearDown(void)
{
	setMask(0, ~0U);
	parent->disableInterrupt(parentSource);
	parent->unregisterInterrupt(parentSource);
	OSSafeReleaseNULL(parent);
	getPlatform()->deregisterInterruptController((OSSymbol *)(uintptr_t)name);
}

void
PIEPCIMessageController::free(void)
{
	for (unsigned i = 0; vectors != NULL && i < PIE_PCI_MESSAGES; i++) {
		if (vectors[i].interruptLock != NULL) {
			IOLockFree(vectors[i].interruptLock);
		}
	}
	if (vectors != NULL) {
		IODelete(vectors, IOInterruptVector, PIE_PCI_MESSAGES);
		vectors = NULL;
	}
	OSSafeReleaseNULL(name);
	if (useLock != NULL) {
		IOLockFree(useLock);
	}
	if (maskLock != NULL) {
		IOSimpleLockFree(maskLock);
	}
	super::free();
}

int
PIEPCIMessageController::reserve(unsigned count, bool aligned, uint32_t *first)
{
	int error = ENOSPC;
	IOLockLock(useLock);
	for (uint32_t at = 0; count != 0 && at + count <= PIE_PCI_MESSAGES; at += aligned ? count : 1) {
		uint32_t bits = bitsOf(count, at);
		if ((used & bits) == 0) {
			used |= bits;
			/* What came after the last owner is not the new one's. */
			host->clearMessages(bits);
			*first = at;
			error = 0;
			break;
		}
	}
	IOLockUnlock(useLock);
	return error;
}

void
PIEPCIMessageController::giveBack(unsigned count, uint32_t first)
{
	uint32_t bits = bitsOf(count, first);
	setMask(0, bits);
	IOLockLock(useLock);
	used &= ~bits;
	IOLockUnlock(useLock);
}

IOReturn
PIEPCIMessageController::registerInterrupt(IOService *nub, int source, void *target, IOInterruptHandler handler,
    void *refCon)
{
	OSData *data = nub->_interruptSources != NULL ? nub->_interruptSources[source].vectorData : NULL;
	if (data == NULL || data->getLength() < sizeof(uint32_t) ||
	    *(const uint32_t *)data->getBytesNoCopy() >= PIE_PCI_MESSAGES) {
		return kIOReturnBadArgument;
	}
	return super::registerInterrupt(nub, source, target, handler, refCon);
}

IOInterruptAction
PIEPCIMessageController::getInterruptHandlerAddress(void)
{
	return OSMemberFunctionCast(IOInterruptAction, this, &PIEPCIMessageController::handleInterrupt);
}

/*
 * A message is cleared before its handler runs, so that the next one counts
 * again. One whose interrupt is disabled is masked and stays, for when it
 * is enabled. The controller is asked before each one, as another CPU may
 * have masked it since. Each gets its turn before one gets a second.
 */
IOReturn
PIEPCIMessageController::handleInterrupt(void *, IOService *, int)
{
	uint32_t pending, served = 0;
	while ((pending = host->messageStatus() & ~masked) != 0) {
		if ((pending & ~served) == 0) {
			served = 0;
		}
		unsigned number = (unsigned)__builtin_ctz(pending & ~served);
		served |= 1U << number;
		IOInterruptVector *vector = &vectors[number];
		vector->interruptActive = 1;
		OSMemoryBarrier();
		if (!vector->interruptDisabledSoft && vector->interruptRegistered) {
			host->clearMessages(1U << number);
			OSSynchronizeIO();
			vector->handler(vector->target, vector->refCon, vector->nub, vector->source);
		} else {
			vector->interruptDisabledHard = 1;
			disableVectorHard((IOInterruptVectorNumber)number, vector);
			OSSynchronizeIO();
		}
		vector->interruptActive = 0;
	}
	return kIOReturnSuccess;
}

int
PIEPCIMessageController::getVectorType(IOInterruptVectorNumber, IOInterruptVector *)
{
	return kIOInterruptTypeEdge;
}

void
PIEPCIMessageController::setMask(uint32_t clear, uint32_t set)
{
	IOInterruptState state = IOSimpleLockLockDisableInterrupt(maskLock);
	masked = (masked & ~clear) | set;
	host->maskMessages(masked);
	IOSimpleLockUnlockEnableInterrupt(maskLock, state);
}

void
PIEPCIMessageController::disableVectorHard(IOInterruptVectorNumber number, IOInterruptVector *)
{
	setMask(0, 1U << number);
}

void
PIEPCIMessageController::enableVector(IOInterruptVectorNumber number, IOInterruptVector *)
{
	setMask(1U << number, 0);
}

#pragma mark Hosts

#undef super
#define super PIEPCIHost
OSDefineMetaClassAndAbstractStructors(PIEPCIMessageHost, PIEPCIHost);

bool
PIEPCIMessageHost::startMessages(IOService *provider, int source, uint64_t address)
{
	PIEPCIMessageController *controller = OSTypeAlloc(PIEPCIMessageController);
	if (controller == NULL || !controller->init() || !controller->setUp(this, provider, source)) {
		IOLog("%s: its messages have no interrupt\n", getMetaClass()->getClassName());
		OSSafeReleaseNULL(controller);
		return false;
	}
	messages = controller;
	messageAddress = address;
	messageController = controller->name;
	return true;
}

int
PIEPCIMessageHost::reserveMessages(PIEPCIDevice *, unsigned count, bool aligned, uint32_t *numbers, uint64_t *address,
    uint32_t *data)
{
	if (messages == NULL) {
		return ENOTSUP;
	}
	uint32_t first;
	int error = messages->reserve(count, aligned, &first);
	if (error != 0) {
		return error;
	}
	for (unsigned i = 0; i < count; i++) {
		numbers[i] = first + i;
	}
	*address = messageAddress;
	*data = first;
	return 0;
}

void
PIEPCIMessageHost::releaseMessages(PIEPCIDevice *, unsigned count, const uint32_t *numbers)
{
	if (messages != NULL && count != 0) {
		messages->giveBack(count, numbers[0]);
	}
}

void
PIEPCIMessageHost::stopMessages(void)
{
	if (messages != NULL) {
		messageController = NULL;
		messages->tearDown();
	}
	OSSafeReleaseNULL(messages);
}

void
PIEPCIMessageHost::stop(IOService *provider)
{
	stopMessages();
	super::stop(provider);
}

void
PIEPCIMessageHost::free(void)
{
	stopMessages();
	super::free();
}
