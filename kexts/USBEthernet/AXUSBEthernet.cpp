/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2013-2014 Kevin Lo
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/* Modified 2026-12-23: an IOEthernetController on the kernel's USB interfaces, for the AX88178A, AX88179 and AX88179A. */

#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <libkern/OSByteOrder.h>
#include <pie/usb.h>
#include <sys/random.h>

#define __PRIVATE_SPI__ 1

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wzero-as-null-pointer-constant"
#pragma clang diagnostic ignored "-Wshadow-field"
#pragma clang diagnostic ignored "-Wdocumentation"
#pragma clang diagnostic ignored "-Wdocumentation-html"
#include <sys/kpi_mbuf.h>
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IOGatedOutputQueue.h>
#include <IOKit/network/IONetworkMedium.h>
#pragma clang diagnostic pop

#include "if_axgereg.h"
#include "if_axgerx.h"

#define USB_SPEED_HIGH          3
#define USB_SPEED_SUPER         4

#define USB_GET_CONFIGURATION   8
#define USB_SET_CONFIGURATION   9

#define USB_VENDOR_ASIX         0x0b95
#define USB_PRODUCT_AX88178A    0x178a
#define USB_PRODUCT_AX88179     0x1790

#define MII_BMCR                0
#define MII_BMSR                1
#define MII_ANAR                4
#define MII_ANLPAR              5
#define MII_100T2CR             9
#define MII_100T2SR             10
#define MII_EXTSR               15
#define BMCR_STARTNEG           0x0200
#define BMCR_AUTOEN             0x1000
#define BMCR_RESET              0x8000
#define BMSR_LINK               0x0004
#define BMSR_ACOMP              0x0020
#define BMSR_EXTSTAT            0x0100
#define ANAR_CSMA               0x0001
#define ANAR_10                 0x0020
#define ANAR_10_FD              0x0040
#define ANAR_TX                 0x0080
#define ANAR_TX_FD              0x0100
#define ANAR_FC                 0x0400
#define ANAR_PAUSE_ASYM         0x0800
#define GTCR_ADV_1000THDX       0x0100
#define GTCR_ADV_1000TFDX       0x0200
#define GTSR_LP_1000THDX        0x0400
#define GTSR_LP_1000TFDX        0x0800
#define EXTSR_1000THDX          0x1000
#define EXTSR_1000TFDX          0x2000

#define FRAME_MAX               (1500 + 14 + 4 + 4)
#define FRAME_MIN               60
#define RX_BUFFER               32768
#define RX_BUFFERS              8
#define TX_BUFFER               2048
#define TX_BUFFERS              32
#define TX_HDR                  ((uint32_t)sizeof(struct axge_frame_txhdr))
#define PHY_RESET_TRIES         500
#define RECOVER_TRIES           8
#define RECOVER_GOOD_MS         10000

#define MODE_10                 0x01
#define MODE_10_FD              0x02
#define MODE_100                0x04
#define MODE_100_FD             0x08
#define MODE_1000               0x10
#define MODE_1000_FD            0x20

static const struct { IOMediumType type; uint32_t mbps; bool full; } modes[6] = {
	{ kIOMediumEthernet10BaseT | kIOMediumOptionHalfDuplex, 10, false },
	{ kIOMediumEthernet10BaseT | kIOMediumOptionFullDuplex, 10, true },
	{ kIOMediumEthernet100BaseTX | kIOMediumOptionHalfDuplex, 100, false },
	{ kIOMediumEthernet100BaseTX | kIOMediumOptionFullDuplex, 100, true },
	{ kIOMediumEthernet1000BaseT | kIOMediumOptionHalfDuplex, 1000, false },
	{ kIOMediumEthernet1000BaseT | kIOMediumOptionFullDuplex, 1000, true },
};

static const struct {
	uint8_t ctrl;
	uint8_t timer_l;
	uint8_t timer_h;
	uint8_t size;
	uint8_t ifg;
} __attribute__((packed)) axge_bulk_size[] = {
	{ 7, 0x4f, 0x00, 0x12, 0xff },
	{ 7, 0x20, 0x03, 0x16, 0xff },
	{ 7, 0xae, 0x07, 0x18, 0xff },
	{ 7, 0xcc, 0x4c, 0x18, 0x08 }
};

struct AXPipe {
	const char *name;
	uint8_t endpoint;
	uint32_t size, count;
	PIEUSBQueueAction action;
	uint32_t tries;
	uint64_t restarted;
	volatile bool halted, worked;
	volatile uint64_t haltedAt;
};

class AXUSBEthernet : public IOEthernetController
{
	OSDeclareDefaultStructors(AXUSBEthernet);

	PIEUSBInterface *usb;
	AXPipe rx, tx;
	uint32_t usbSpeed;
	bool compat;
	uint32_t capable, advertised;
	bool gone, lostLogged, enabled, linkUp, queuesRunning, gaveUp;
	IOWorkLoop *workLoop;
	IOTimerEventSource *linkTimer;
	IOInterruptEventSource *recoverSource;
	IOTimerEventSource *recoverTimer;
	IOEthernetInterface *netif;
	IONetworkStats *netStats;
	IOGatedOutputQueue *txQueue;
	IONetworkMedium *mediumAuto;
	IONetworkMedium *mediums[6];
	IOEthernetAddress mac;
	bool promiscuous, allMulticast;
	uint8_t multicastHash[8];
	uint8_t txFrame[TX_BUFFER];

	IOReturn ctl(bool write, uint8_t cmd, uint16_t val, uint16_t index, void *buf, uint16_t len);
	uint8_t read1(uint16_t reg);
	uint16_t read2(uint16_t reg);
	void write1(uint16_t reg, uint8_t val);
	void write2(uint16_t reg, uint16_t val);
	bool phyRead(uint16_t reg, uint16_t *val);
	void phyWrite(uint16_t reg, uint16_t val);

	void chipInit(void);
	IOReturn chipReset(void);
	void setRxFilter(void);
	void startAutoneg(void);
	void checkLink(void);
	bool shortLog(void);
	bool startQueues(void);
	void stopQueues(void);

	static void rxDone(OSObject *target, void *data, uint32_t length, IOReturn status);
	static void txDone(OSObject *target, void *data, uint32_t length, IOReturn status);
	void halted(AXPipe *pipe);
	void timerFired(IOTimerEventSource *src);
	void recover(IOInterruptEventSource *src, int count);
	void giveUp(const char *what, const char *why);
	void lostDevice(void);
	bool restart(AXPipe *pipe, bool *failed);
	void recoverFired(IOTimerEventSource *src);
	bool attach(void);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;

	virtual bool createWorkLoop(void) APPLE_KEXT_OVERRIDE;
	virtual IOWorkLoop *getWorkLoop(void) const APPLE_KEXT_OVERRIDE;
	virtual IOOutputQueue *createOutputQueue(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn enable(IONetworkInterface *interface) APPLE_KEXT_OVERRIDE;
	virtual IOReturn disable(IONetworkInterface *interface) APPLE_KEXT_OVERRIDE;
	virtual UInt32 outputPacket(mbuf_t m, void *param) APPLE_KEXT_OVERRIDE;
	virtual IOReturn selectMedium(const IONetworkMedium *medium) APPLE_KEXT_OVERRIDE;
	virtual IOReturn getHardwareAddress(IOEthernetAddress *addr) APPLE_KEXT_OVERRIDE;
	virtual IOReturn getPacketFilters(const OSSymbol *group, UInt32 *filters) const APPLE_KEXT_OVERRIDE;
	virtual IOReturn enablePacketFilter(const OSSymbol *group, UInt32 aFilter, UInt32 enabledFilters,
	    IOOptionBits options) APPLE_KEXT_OVERRIDE;
	virtual IOReturn disablePacketFilter(const OSSymbol *group, UInt32 aFilter, UInt32 enabledFilters,
	    IOOptionBits options) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setPromiscuousMode(bool active) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setMulticastMode(bool active) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setMulticastList(IOEthernetAddress *addrs, UInt32 count) APPLE_KEXT_OVERRIDE;
};

#define super IOEthernetController
OSDefineMetaClassAndStructors(AXUSBEthernet, IOEthernetController);

#pragma mark Registers

IOReturn
AXUSBEthernet::ctl(bool write, uint8_t cmd, uint16_t val, uint16_t index, void *buf, uint16_t len)
{
	if (gone) {
		return kIOReturnNoDevice;
	}
	IOReturn ret = usb->controlRequest(write ? 0x40 : 0xc0, cmd, val, index, len, buf);
	if (ret == kIOReturnNoDevice) {
		gone = true;
		if (recoverSource != NULL) {
			recoverSource->interruptOccurred(NULL, NULL, 0);
		}
	}
	return ret;
}

uint8_t
AXUSBEthernet::read1(uint16_t reg)
{
	uint8_t val = 0;
	ctl(false, AXGE_ACCESS_MAC, reg, 1, &val, 1);
	return val;
}

uint16_t
AXUSBEthernet::read2(uint16_t reg)
{
	uint8_t val[2] = { 0 };
	ctl(false, AXGE_ACCESS_MAC, reg, 2, val, 2);
	return OSReadLittleInt16(val, 0);
}

void
AXUSBEthernet::write1(uint16_t reg, uint8_t val)
{
	ctl(true, AXGE_ACCESS_MAC, reg, 1, &val, 1);
}

void
AXUSBEthernet::write2(uint16_t reg, uint16_t val)
{
	uint8_t temp[2];
	OSWriteLittleInt16(temp, 0, val);
	ctl(true, AXGE_ACCESS_MAC, reg, 2, temp, 2);
}

bool
AXUSBEthernet::phyRead(uint16_t reg, uint16_t *val)
{
	uint8_t temp[2] = { 0 };
	IOReturn ret = ctl(false, AXGE_ACCESS_PHY, AXGE_PHY_ADDR, reg, temp, 2);
	*val = OSReadLittleInt16(temp, 0);
	return ret == kIOReturnSuccess;
}

void
AXUSBEthernet::phyWrite(uint16_t reg, uint16_t val)
{
	uint8_t temp[2];
	OSWriteLittleInt16(temp, 0, val);
	ctl(true, AXGE_ACCESS_PHY, AXGE_PHY_ADDR, reg, temp, 2);
}

#pragma mark Chip set-up

void
AXUSBEthernet::chipInit(void)
{
	write2(AXGE_EPPRCR, 0);
	write2(AXGE_EPPRCR, EPPRCR_IPRL);
	IOSleep(250);
	write1(AXGE_CLK_SELECT, AXGE_CLK_SELECT_ACS | AXGE_CLK_SELECT_BCS);
	IOSleep(100);
	if (compat) {
		uint8_t val = 0;
		ctl(true, AXGE_FW_MODE, AXGE_FW_MODE_178A179, 1, &val, 1);
	}
}

IOReturn
AXUSBEthernet::chipReset(void)
{
	uint8_t config = 0;
	IOReturn ret = usb->controlRequest(0x80, USB_GET_CONFIGURATION, 0, 0, 1, &config);
	if (ret == kIOReturnSuccess) {
		ret = config == 0 ? kIOReturnNotReady :
		    usb->controlRequest(0x00, USB_SET_CONFIGURATION, config, 0, 0, NULL);
	}
	if (ret == kIOReturnNoDevice) {
		return ret;
	}
	if (ret != kIOReturnSuccess) {
		IOLog("AXUSBEthernet: cannot set the configuration again (0x%x)\n", ret);
	}
	IOSleep(10);
	chipInit();
	return gone ? kIOReturnNoDevice : kIOReturnSuccess;
}

void
AXUSBEthernet::setRxFilter(void)
{
	uint16_t rxmode = RCR_DROP_CRCERR | RCR_START | RCR_ACPT_BCAST | RCR_ACPT_MCAST;
	if (promiscuous) {
		rxmode |= RCR_PROMISC;
	}
	if (promiscuous || allMulticast) {
		rxmode |= RCR_ACPT_ALL_MCAST;
	}
	uint8_t hash[8];
	bcopy(multicastHash, hash, sizeof(hash));
	ctl(true, AXGE_ACCESS_MAC, AXGE_MFA, sizeof(hash), hash, sizeof(hash));
	write2(AXGE_RCR, rxmode);
}

void
AXUSBEthernet::startAutoneg(void)
{
	uint16_t val;

	phyWrite(MII_BMCR, BMCR_RESET);
	for (int i = 0; i < PHY_RESET_TRIES && !gone; i++) {
		IOSleep(1);
		if (phyRead(MII_BMCR, &val) && !(val & BMCR_RESET)) {
			break;
		}
	}
	val = ANAR_CSMA | ANAR_FC | ANAR_PAUSE_ASYM;
	val |= (advertised & MODE_10) ? ANAR_10 : 0;
	val |= (advertised & MODE_10_FD) ? ANAR_10_FD : 0;
	val |= (advertised & MODE_100) ? ANAR_TX : 0;
	val |= (advertised & MODE_100_FD) ? ANAR_TX_FD : 0;
	phyWrite(MII_ANAR, val);
	if (capable & (MODE_1000 | MODE_1000_FD)) {
		val = (advertised & MODE_1000) ? GTCR_ADV_1000THDX : 0;
		val |= (advertised & MODE_1000_FD) ? GTCR_ADV_1000TFDX : 0;
		phyWrite(MII_100T2CR, val);
	}
	phyWrite(MII_BMCR, BMCR_AUTOEN | BMCR_STARTNEG);
}

bool
AXUSBEthernet::shortLog(void)
{
	IOService *host = usb->getProvider();
	return host != NULL && host->getProperty("pie,short-usb-log") == kOSBooleanTrue;
}

void
AXUSBEthernet::checkLink(void)
{
	uint16_t bmsr, anar, anlpar, gtcr = 0, gtsr = 0;

	if (!phyRead(MII_BMSR, &bmsr)) {
		return;
	}
	bool dropped = linkUp && !(bmsr & BMSR_LINK);
	if (!(bmsr & BMSR_LINK) && !phyRead(MII_BMSR, &bmsr)) {
		return;
	}
	bool up = (bmsr & BMSR_LINK) && (bmsr & BMSR_ACOMP);
	if (up == linkUp && !dropped) {
		return;
	}
	if (linkUp) {
		linkUp = false;
		if (!shortLog()) {
			IOLog("AXUSBEthernet: link down\n");
		}
		setLinkStatus(kIONetworkLinkValid);
	}
	if (!up || !phyRead(MII_ANAR, &anar) || !phyRead(MII_ANLPAR, &anlpar)) {
		return;
	}
	if ((capable & (MODE_1000 | MODE_1000_FD)) &&
	    (!phyRead(MII_100T2CR, &gtcr) || !phyRead(MII_100T2SR, &gtsr))) {
		return;
	}
	uint16_t both = anar & anlpar;
	unsigned mode;
	if ((gtcr & GTCR_ADV_1000TFDX) && (gtsr & GTSR_LP_1000TFDX)) {
		mode = 5;
	} else if ((gtcr & GTCR_ADV_1000THDX) && (gtsr & GTSR_LP_1000THDX)) {
		mode = 4;
	} else if (both & ANAR_TX_FD) {
		mode = 3;
	} else if (both & ANAR_TX) {
		mode = 2;
	} else if (both & ANAR_10_FD) {
		mode = 1;
	} else if (both & ANAR_10) {
		mode = 0;
	} else {
		return;
	}

	uint16_t msr = MSR_RE;
	if (modes[mode].full) {
		msr |= MSR_FD;
		if (both & ANAR_FC) {
			msr |= MSR_TFC | MSR_RFC;
		} else if ((both & ANAR_PAUSE_ASYM) && (anar & ANAR_FC)) {
			msr |= MSR_RFC;
		}
	}
	uint8_t usbLink = read1(AXGE_PLSR);
	unsigned bulk = 3;
	if (modes[mode].mbps == 1000) {
		msr |= MSR_GM | MSR_EN_125MHZ;
		bulk = (usbLink & PLSR_USB_SS) ? 0 : (usbLink & PLSR_USB_HS) ? 1 : 3;
	} else if (modes[mode].mbps == 100) {
		msr |= MSR_PS;
		bulk = (usbLink & (PLSR_USB_SS | PLSR_USB_HS)) ? 2 : 3;
	}
	uint8_t qctrl[5];
	bcopy(&axge_bulk_size[bulk], qctrl, sizeof(qctrl));
	ctl(true, AXGE_ACCESS_MAC, AXGE_RX_BULKIN_QCTRL, sizeof(qctrl), qctrl, sizeof(qctrl));
	write2(AXGE_MSR, msr);
	if (gone) {
		return;
	}
	linkUp = true;
	if (!shortLog()) {
		IOLog("AXUSBEthernet: link up, %u Mb/s, %s duplex\n", modes[mode].mbps, modes[mode].full ? "full" : "half");
	}
	setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, mediums[mode], (UInt64)modes[mode].mbps * 1000000ULL);
}

#pragma mark Transfers

static uint64_t
uptime_ms(void)
{
	uint64_t abs, ns;
	clock_get_uptime(&abs);
	absolutetime_to_nanoseconds(abs, &ns);
	return ns / 1000000;
}

void
AXUSBEthernet::halted(AXPipe *pipe)
{
	if (!pipe->halted) {
		pipe->haltedAt = uptime_ms();
		pipe->halted = true;
	}
	recoverSource->interruptOccurred(NULL, NULL, 0);
}

void
AXUSBEthernet::rxDone(OSObject *target, void *data, uint32_t length, IOReturn status)
{
	AXUSBEthernet *self = (AXUSBEthernet *)target;
	if (status != kIOReturnSuccess) {
		self->halted(&self->rx);
		return;
	}
	self->rx.worked = true;
	if (!self->enabled || length == 0) {
		return;
	}
	const uint8_t *buf = (const uint8_t *)data;
	struct axge_rx_walk walk;
	uint32_t offset, frame, rxstatus, errors = 0;
	bool any = false;
	if (!axge_rx_begin(&walk, buf, length)) {
		if (self->netStats != NULL) {
			self->netStats->inputErrors++;
		}
		return;
	}
	while (axge_rx_next(&walk, &offset, &frame, &rxstatus)) {
		mbuf_t m = NULL;
		if (!AXGE_RX_ERR(rxstatus) && frame >= 14 && frame <= FRAME_MAX) {
			m = self->allocatePacketNoWait(frame);
		}
		if (m != NULL && mbuf_copyback(m, 0, frame, buf + offset, MBUF_DONTWAIT) == 0) {
			self->netif->inputPacket(m, frame, IONetworkInterface::kInputOptionQueuePacket);
			any = true;
		} else {
			if (m != NULL) {
				self->freePacket(m);
			}
			errors++;
		}
	}
	if (errors != 0 && self->netStats != NULL) {
		self->netStats->inputErrors += errors;
	}
	if (any) {
		self->netif->flushInputQueue();
	}
}

void
AXUSBEthernet::txDone(OSObject *target, void *data, uint32_t length, IOReturn status)
{
	(void)data;
	(void)length;
	AXUSBEthernet *self = (AXUSBEthernet *)target;
	if (status != kIOReturnSuccess) {
		if (self->netStats != NULL) {
			self->netStats->outputErrors++;
		}
		self->halted(&self->tx);
		return;
	}
	self->tx.worked = true;
	if (self->enabled) {
		self->txQueue->service(IOBasicOutputQueue::kServiceAsync);
	}
}

bool
AXUSBEthernet::startQueues(void)
{
	AXPipe *pipes[2] = { &rx, &tx };
	for (int i = 0; i < 2; i++) {
		AXPipe *p = pipes[i];
		p->halted = false;
		IOReturn ret = usb->startBulkQueue(p->endpoint, p->size, p->count, this, p->action);
		if (ret != kIOReturnSuccess) {
			IOLog("AXUSBEthernet: cannot start %s (0x%x)\n", p->name, ret);
			if (i > 0) {
				usb->stopBulkQueue(rx.endpoint);
			}
			if (ret == kIOReturnNoDevice) {
				lostDevice();
			}
			return false;
		}
	}
	queuesRunning = true;
	return true;
}

void
AXUSBEthernet::stopQueues(void)
{
	if (!queuesRunning) {
		return;
	}
	queuesRunning = false;
	usb->stopBulkQueue(rx.endpoint);
	usb->stopBulkQueue(tx.endpoint);
}

void
AXUSBEthernet::recover(IOInterruptEventSource *src, int count)
{
	(void)src;
	(void)count;
	if (gone) {
		lostDevice();
		return;
	}
	if (!enabled || !queuesRunning || gaveUp) {
		return;
	}
	AXPipe *pipes[2] = { &rx, &tx };
	uint32_t tries = 0;
	bool any = false;
	for (int i = 0; i < 2; i++) {
		AXPipe *p = pipes[i];
		if (!p->halted) {
			continue;
		}
		any = true;
		if (p->worked && p->haltedAt >= p->restarted && p->haltedAt - p->restarted >= RECOVER_GOOD_MS) {
			p->tries = 0;
		}
		p->worked = false;
		if (p->tries > tries) {
			tries = p->tries;
		}
	}
	if (!any) {
		return;
	}
	if (tries >= RECOVER_TRIES) {
		giveUp("transfers", "halted too often; giving up until the interface is brought up again");
		return;
	}
	recoverTimer->setTimeoutMS(100U << tries);
}

void
AXUSBEthernet::giveUp(const char *what, const char *why)
{
	IOLog("AXUSBEthernet: %s %s\n", what, why);
	gaveUp = true;
	recoverTimer->cancelTimeout();
	linkUp = false;
	setLinkStatus(kIONetworkLinkValid);
}

void
AXUSBEthernet::lostDevice(void)
{
	if (!lostLogged) {
		lostLogged = true;
		IOLog("AXUSBEthernet: the adapter does not answer\n");
	}
	gone = true;
	recoverTimer->cancelTimeout();
	linkTimer->cancelTimeout();
	linkUp = false;
	setLinkStatus(kIONetworkLinkValid);
}

bool
AXUSBEthernet::restart(AXPipe *p, bool *failed)
{
	IOLog("AXUSBEthernet: %s halted; starting it again\n", p->name);
	IOReturn ret = usb->stopBulkQueue(p->endpoint);
	if (ret == kIOReturnNoDevice) {
		lostDevice();
		return false;
	}
	if (ret != kIOReturnSuccess && ret != kIOReturnNotFound) {
		giveUp(p->name, "did not stop; giving up until the adapter is plugged in again");
		return false;
	}
	p->tries++;
	p->worked = false;
	p->halted = false;
	ret = usb->clearHalt(p->endpoint);
	bool cleared = ret == kIOReturnSuccess;
	if (cleared) {
		ret = usb->startBulkQueue(p->endpoint, p->size, p->count, this, p->action);
	}
	if (ret == kIOReturnNoDevice) {
		lostDevice();
		return false;
	}
	if (cleared && ret == kIOReturnTimeout) {
		giveUp(p->name, "did not start: the USB controller takes no more commands until a reboot");
		return false;
	}
	if (cleared && ret == kIOReturnBusy) {
		giveUp(p->name, "did not start; giving up until the adapter is plugged in again");
		return false;
	}
	if (ret != kIOReturnSuccess) {
		IOLog("AXUSBEthernet: cannot start %s again\n", p->name);
		p->halted = true;
		*failed = true;
	} else {
		p->restarted = uptime_ms();
	}
	return true;
}

void
AXUSBEthernet::recoverFired(IOTimerEventSource *src)
{
	(void)src;
	if (!enabled || gone || !queuesRunning || gaveUp) {
		return;
	}
	bool failed = false;
	if (rx.halted && !restart(&rx, &failed)) {
		return;
	}
	if (tx.halted) {
		if (!restart(&tx, &failed)) {
			return;
		}
		txQueue->service(IOBasicOutputQueue::kServiceAsync);
	}
	if (failed) {
		recover(NULL, 0);
	}
}

void
AXUSBEthernet::timerFired(IOTimerEventSource *src)
{
	if (enabled && !gone && !gaveUp) {
		checkLink();
		if (!gone) {
			src->setTimeoutMS(1000);
		}
	}
}

UInt32
AXUSBEthernet::outputPacket(mbuf_t m, void *param)
{
	(void)param;
	size_t len = mbuf_pkthdr_len(m);
	if (!linkUp || gone || tx.halted || len < 14 || len > FRAME_MAX - 4 ||
	    mbuf_copydata(m, 0, len, txFrame + TX_HDR) != 0) {
		freePacket(m);
		if (netStats != NULL) {
			netStats->outputErrors++;
		}
		return kIOReturnOutputDropped;
	}
	uint32_t frame = (uint32_t)len;
	if (frame < FRAME_MIN) {
		bzero(txFrame + TX_HDR + frame, FRAME_MIN - frame);
		frame = FRAME_MIN;
	}
	OSWriteLittleInt32(txFrame, 0, AXGE_TXBYTES(frame));
	OSWriteLittleInt32(txFrame, 4, 0);
	IOReturn ret = usb->queueBulkOut(tx.endpoint, txFrame, TX_HDR + frame);
	if (ret == kIOReturnNoResources) {
		return kIOReturnOutputStall;
	}
	freePacket(m);
	if (ret != kIOReturnSuccess) {
		if (ret == kIOReturnNoDevice && !gone) {
			gone = true;
			recoverSource->interruptOccurred(NULL, NULL, 0);
		}
		if (netStats != NULL) {
			netStats->outputErrors++;
		}
		return kIOReturnOutputDropped;
	}
	if (netStats != NULL) {
		netStats->outputPackets++;
	}
	return kIOReturnOutputSuccess;
}

#pragma mark IOService

bool
AXUSBEthernet::attach(void)
{
	rx.name = "receive";
	rx.size = RX_BUFFER;
	rx.count = RX_BUFFERS;
	rx.action = &AXUSBEthernet::rxDone;
	tx.name = "send";
	tx.size = TX_BUFFER;
	tx.count = TX_BUFFERS;
	tx.action = &AXUSBEthernet::txDone;
	for (unsigned i = 0; i < usb->numEndpoints; i++) {
		const struct PIEUSBEndpoint *ep = &usb->endpoints[i];
		if ((ep->attributes & 3) != 2) {
			continue;
		}
		if (ep->address & 0x80) {
			rx.endpoint = ep->address;
		} else {
			tx.endpoint = ep->address;
		}
	}
	if (rx.endpoint == 0 || tx.endpoint == 0) {
		IOLog("AXUSBEthernet: no bulk endpoints\n");
		return false;
	}
	OSNumber *speed = OSDynamicCast(OSNumber, usb->getProperty("speed"));
	usbSpeed = speed != NULL ? speed->unsigned32BitValue() : 0;

	uint8_t desc[18] = { 0 };
	if (usb->controlRequest(0x80, 6, 0x0100, 0, sizeof(desc), desc) != kIOReturnSuccess) {
		IOLog("AXUSBEthernet: no device descriptor\n");
		return false;
	}
	uint16_t vendor = OSReadLittleInt16(desc, 8);
	uint16_t product = OSReadLittleInt16(desc, 10);
	uint16_t version = OSReadLittleInt16(desc, 12);
	const char *name = "AX88179";
	if (vendor == USB_VENDOR_ASIX && product == USB_PRODUCT_AX88178A) {
		name = "AX88178A";
	} else if (vendor == USB_VENDOR_ASIX && product == USB_PRODUCT_AX88179 && version >= 0x0200) {
		name = "AX88179A";
		compat = true;
	}

	chipInit();
	uint8_t eaddr[6] = { 0 };
	IOReturn ret = ctl(false, AXGE_ACCESS_MAC, AXGE_NIDR, sizeof(eaddr), eaddr, sizeof(eaddr));
	uint16_t bmsr, extsr = 0;
	if (ret != kIOReturnSuccess || !phyRead(MII_BMSR, &bmsr) ||
	    ((bmsr & BMSR_EXTSTAT) && !phyRead(MII_EXTSR, &extsr))) {
		IOLog("AXUSBEthernet: the chip does not answer\n");
		return false;
	}
	bcopy(eaddr, mac.bytes, sizeof(eaddr));
	uint8_t any = 0, all = 0xff;
	for (int i = 0; i < 6; i++) {
		any |= mac.bytes[i];
		all &= mac.bytes[i];
	}
	if (any == 0 || all == 0xff || (mac.bytes[0] & 1)) {
		read_random(mac.bytes, sizeof(mac.bytes));
		mac.bytes[0] = (mac.bytes[0] & 0xfc) | 2;
		IOLog("AXUSBEthernet: the adapter has no valid address; using a random one\n");
	}
	capable = MODE_10 | MODE_10_FD | MODE_100 | MODE_100_FD;
	capable |= (extsr & EXTSR_1000THDX) ? MODE_1000 : 0;
	capable |= (extsr & EXTSR_1000TFDX) ? MODE_1000_FD : 0;
	advertised = capable;

	linkTimer = IOTimerEventSource::timerEventSource(this,
	    OSMemberFunctionCast(IOTimerEventSource::Action, this, &AXUSBEthernet::timerFired));
	recoverSource = IOInterruptEventSource::interruptEventSource(this,
	    OSMemberFunctionCast(IOInterruptEventAction, this, &AXUSBEthernet::recover));
	recoverTimer = IOTimerEventSource::timerEventSource(this,
	    OSMemberFunctionCast(IOTimerEventSource::Action, this, &AXUSBEthernet::recoverFired));
	if (linkTimer == NULL || recoverSource == NULL || recoverTimer == NULL ||
	    workLoop->addEventSource(linkTimer) != kIOReturnSuccess ||
	    workLoop->addEventSource(recoverSource) != kIOReturnSuccess ||
	    workLoop->addEventSource(recoverTimer) != kIOReturnSuccess) {
		return false;
	}
	recoverSource->enable();

	OSDictionary *dict = OSDictionary::withCapacity(7);
	mediumAuto = IONetworkMedium::medium(kIOMediumEthernetAuto, 0);
	if (dict == NULL || mediumAuto == NULL || !IONetworkMedium::addMedium(dict, mediumAuto)) {
		OSSafeReleaseNULL(dict);
		return false;
	}
	for (int i = 0; i < 6; i++) {
		if (!(capable & (1U << i))) {
			continue;
		}
		mediums[i] = IONetworkMedium::medium(modes[i].type, modes[i].mbps * 1000000ULL, 0, (UInt32)i);
		if (mediums[i] == NULL || !IONetworkMedium::addMedium(dict, mediums[i])) {
			dict->release();
			return false;
		}
	}
	bool published = publishMediumDictionary(dict);
	dict->release();
	if (!published) {
		return false;
	}
	setSelectedMedium(mediumAuto);

	if (!attachInterface((IONetworkInterface **)&netif, false)) {
		return false;
	}
	if (shortLog()) {
		IOLog("H700: Ethernet %s %04x, USB speed %u\n", name, version, usbSpeed);
	} else {
		IOLog("AXUSBEthernet: %s (0x%04x), %02x:%02x:%02x:%02x:%02x:%02x, USB %s speed\n", name, version,
		    mac.bytes[0], mac.bytes[1], mac.bytes[2], mac.bytes[3], mac.bytes[4], mac.bytes[5],
		    usbSpeed == USB_SPEED_SUPER ? "super" : usbSpeed == USB_SPEED_HIGH ? "high" : "full");
	}
	IONetworkData *stats = netif->getParameter(kIONetworkStatsKey);
	netStats = stats != NULL ? (IONetworkStats *)stats->getBuffer() : NULL;
	netif->registerService();
	return true;
}

bool
AXUSBEthernet::start(IOService *provider)
{
	PIEUSBInterface *intf = OSDynamicCast(PIEUSBInterface, provider);
	if (intf == NULL || intf->claim(this) != kIOReturnSuccess || !super::start(provider)) {
		return false;
	}
	usb = intf;
	usb->retain();
	if (txQueue == NULL || !attach()) {
		super::stop(provider);
		return false;
	}
	return true;
}

void
AXUSBEthernet::stop(IOService *provider)
{
	if (linkTimer != NULL) {
		linkTimer->cancelTimeout();
	}
	if (recoverTimer != NULL) {
		recoverTimer->cancelTimeout();
	}
	stopQueues();
	if (!provider->isInactive()) {
		write2(AXGE_EPPRCR, read2(AXGE_EPPRCR) | EPPRCR_BZ | EPPRCR_IPRL);
		write1(AXGE_CLK_SELECT, 0);
		write2(AXGE_RCR, RCR_STOP);
	}
	netStats = NULL;
	OSSafeReleaseNULL(netif);
	super::stop(provider);
}

void
AXUSBEthernet::free(void)
{
	if (workLoop != NULL) {
		if (linkTimer != NULL) {
			workLoop->removeEventSource(linkTimer);
		}
		if (recoverSource != NULL) {
			workLoop->removeEventSource(recoverSource);
		}
		if (recoverTimer != NULL) {
			workLoop->removeEventSource(recoverTimer);
		}
	}
	OSSafeReleaseNULL(linkTimer);
	OSSafeReleaseNULL(recoverSource);
	OSSafeReleaseNULL(recoverTimer);
	OSSafeReleaseNULL(netif);
	OSSafeReleaseNULL(txQueue);
	OSSafeReleaseNULL(mediumAuto);
	for (int i = 0; i < 6; i++) {
		OSSafeReleaseNULL(mediums[i]);
	}
	OSSafeReleaseNULL(workLoop);
	OSSafeReleaseNULL(usb);
	super::free();
}

#pragma mark IONetworkController

bool
AXUSBEthernet::createWorkLoop(void)
{
	workLoop = IOWorkLoop::workLoop();
	return workLoop != NULL;
}

IOWorkLoop *
AXUSBEthernet::getWorkLoop(void) const
{
	return workLoop;
}

IOOutputQueue *
AXUSBEthernet::createOutputQueue(void)
{
	txQueue = IOGatedOutputQueue::withTarget(this, getWorkLoop());
	if (txQueue != NULL) {
		txQueue->retain();
	}
	return txQueue;
}

IOReturn
AXUSBEthernet::enable(IONetworkInterface *interface)
{
	(void)interface;
	if (enabled) {
		return kIOReturnSuccess;
	}
	if (gone) {
		return kIOReturnNoDevice;
	}
	if (chipReset() != kIOReturnSuccess) {
		lostDevice();
		return kIOReturnNoDevice;
	}
	uint8_t eaddr[6];
	bcopy(mac.bytes, eaddr, sizeof(eaddr));
	ctl(true, AXGE_ACCESS_MAC, AXGE_NIDR, sizeof(eaddr), eaddr, sizeof(eaddr));
	write1(AXGE_PWLLR, 0x34);
	write1(AXGE_PWLHR, 0x52);
	write1(AXGE_CTCR, 0);
	write1(AXGE_CRCR, 0);
	promiscuous = allMulticast = false;
	bzero(multicastHash, sizeof(multicastHash));
	setRxFilter();
	write1(AXGE_MMSR, 0);
	read1(AXGE_MMSR);
	write2(AXGE_MSR, MSR_GM | MSR_FD | MSR_RFC | MSR_TFC | MSR_RE);

	linkUp = false;
	gaveUp = false;
	rx.tries = tx.tries = 0;
	rx.worked = tx.worked = false;
	IOReturn ret = usb->clearHalt(rx.endpoint);
	if (ret == kIOReturnSuccess) {
		ret = usb->clearHalt(tx.endpoint);
	}
	if (ret != kIOReturnSuccess) {
		IOLog("AXUSBEthernet: cannot clear the endpoint halts (0x%x)\n", ret);
		if (ret == kIOReturnNoDevice) {
			lostDevice();
			return kIOReturnNoDevice;
		}
		return kIOReturnIOError;
	}
	enabled = true;
	if (!startQueues()) {
		enabled = false;
		return gone ? kIOReturnNoDevice : kIOReturnIOError;
	}
	rx.restarted = tx.restarted = uptime_ms();
	startAutoneg();
	setLinkStatus(kIONetworkLinkValid);
	txQueue->setCapacity(TX_BUFFERS * 4);
	txQueue->start();
	linkTimer->setTimeoutMS(100);
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::disable(IONetworkInterface *interface)
{
	(void)interface;
	if (!enabled) {
		return kIOReturnSuccess;
	}
	linkTimer->cancelTimeout();
	recoverTimer->cancelTimeout();
	txQueue->stop();
	txQueue->flush();
	write2(AXGE_MSR, read2(AXGE_MSR) & ~MSR_RE);
	stopQueues();
	enabled = false;
	linkUp = false;
	setLinkStatus(kIONetworkLinkValid);
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::selectMedium(const IONetworkMedium *medium)
{
	uint32_t want;
	if (medium->getType() == kIOMediumEthernetAuto) {
		want = capable;
	} else {
		want = medium->getIndex() < 6 ? capable & (1U << medium->getIndex()) : 0;
	}
	if (want == 0) {
		return kIOReturnUnsupported;
	}
	advertised = want;
	setSelectedMedium(medium);
	if (enabled && !gone && !gaveUp) {
		startAutoneg();
	}
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::getHardwareAddress(IOEthernetAddress *addr)
{
	*addr = mac;
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::getPacketFilters(const OSSymbol *group, UInt32 *filters) const
{
	IOReturn ret = super::getPacketFilters(group, filters);
	if (ret == kIOReturnSuccess && group == gIONetworkFilterGroup) {
		*filters |= kIOPacketFilterMulticastAll;
	}
	return ret;
}

IOReturn
AXUSBEthernet::enablePacketFilter(const OSSymbol *group, UInt32 aFilter, UInt32 enabledFilters, IOOptionBits options)
{
	if (group == gIONetworkFilterGroup && aFilter == kIOPacketFilterMulticastAll) {
		allMulticast = true;
		if (enabled) {
			setRxFilter();
		}
		return kIOReturnSuccess;
	}
	return super::enablePacketFilter(group, aFilter, enabledFilters, options);
}

IOReturn
AXUSBEthernet::disablePacketFilter(const OSSymbol *group, UInt32 aFilter, UInt32 enabledFilters, IOOptionBits options)
{
	if (group == gIONetworkFilterGroup && aFilter == kIOPacketFilterMulticastAll) {
		allMulticast = false;
		if (enabled) {
			setRxFilter();
		}
		return kIOReturnSuccess;
	}
	return super::disablePacketFilter(group, aFilter, enabledFilters, options);
}

IOReturn
AXUSBEthernet::setPromiscuousMode(bool active)
{
	promiscuous = active;
	if (enabled) {
		setRxFilter();
	}
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::setMulticastMode(bool active)
{
	if (!active) {
		bzero(multicastHash, sizeof(multicastHash));
		if (enabled) {
			setRxFilter();
		}
	}
	return kIOReturnSuccess;
}

IOReturn
AXUSBEthernet::setMulticastList(IOEthernetAddress *addrs, UInt32 count)
{
	bzero(multicastHash, sizeof(multicastHash));
	for (UInt32 i = 0; i < count; i++) {
		uint32_t crc = 0xffffffff;
		for (int byte = 0; byte < 6; byte++) {
			for (int bit = 0; bit < 8; bit++) {
				uint32_t carry = (crc >> 31) ^ ((addrs[i].bytes[byte] >> bit) & 1);
				crc = (crc << 1) ^ (carry ? 0x04c11db7 : 0);
			}
		}
		crc >>= 26;
		multicastHash[crc / 8] |= (uint8_t)(1U << (crc % 8));
	}
	if (enabled) {
		setRxFilter();
	}
	return kIOReturnSuccess;
}
