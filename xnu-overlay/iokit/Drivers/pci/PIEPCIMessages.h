/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#ifndef _IOKIT_PIE_PCI_MESSAGES_H
#define _IOKIT_PIE_PCI_MESSAGES_H

#include "PIEPCI.h"

class PIEPCIMessageController;

/*
 * A PCI Express host that takes its functions' messages itself: 32 of them,
 * with the data 0 to 31, behind one interrupt.
 *
 * The driver sets its registers up for messages, with all of them masked,
 * and calls startMessages before it publishes a function. source is the
 * provider's interrupt that the messages arrive as. address is the one that
 * the functions write them to. False if the interrupt cannot be had: the
 * functions then have no messages.
 *
 * messageStatus gives the messages that have arrived, a bit for each. It may
 * include masked ones. clearMessages forgets some of them: when it returns,
 * the write has reached the controller, so that a message from then on
 * counts again. maskMessages sets which ones cause no interrupt. One that
 * has arrived causes it when it is no longer masked. The first
 * two are called in the interrupt's handler, the last one also elsewhere,
 * with interrupts off. clearMessages is also called in a thread, for
 * messages that are masked.
 *
 * stop() ends the messages. A subclass whose start fails after startMessages
 * calls stopMessages() before it gives its registers back.
 */
class PIEPCIMessageHost : public PIEPCIHost
{
	OSDeclareAbstractStructors(PIEPCIMessageHost);

	friend class PIEPCIMessageController;

	PIEPCIMessageController *messages;
	uint64_t messageAddress;

protected:
	bool startMessages(IOService *provider, int source, uint64_t address);
	void stopMessages(void);

	virtual uint32_t messageStatus(void) = 0;
	virtual void clearMessages(uint32_t which) = 0;
	virtual void maskMessages(uint32_t masked) = 0;

	virtual int reserveMessages(PIEPCIDevice *nub, unsigned count, bool aligned, uint32_t *numbers,
	    uint64_t *address, uint32_t *data) APPLE_KEXT_OVERRIDE;
	virtual void releaseMessages(PIEPCIDevice *nub, unsigned count, const uint32_t *numbers) APPLE_KEXT_OVERRIDE;

public:
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

#endif
