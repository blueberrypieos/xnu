/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <libkern/OSByteOrder.h>

#include "../rpi/RPiPlatform.h"
#include "EHCIController.h"

/* EHCI capability and operational registers. */
enum {
	CAP_HCSPARAMS = 0x04, CAP_HCCPARAMS = 0x08,
	OP_USBCMD = 0x00, OP_USBSTS = 0x04, OP_USBINTR = 0x08, OP_CTRLDSSEGMENT = 0x10,
	OP_ASYNCLISTADDR = 0x18, OP_CONFIGFLAG = 0x40, OP_PORTSC = 0x44,
};

enum {
	CMD_RS = 1U << 0, CMD_HCRESET = 1U << 1, CMD_ASE = 1U << 5, CMD_IAAD = 1U << 6, CMD_ITC_SHIFT = 16,
	STS_INT = 1U << 0, STS_ERR = 1U << 1, STS_PCD = 1U << 2, STS_HSE = 1U << 4,
	STS_IAA = 1U << 5, STS_HCH = 1U << 12, STS_ASS = 1U << 15,
	HCS_PPC = 1U << 4, HCC_64BIT = 1U << 0,

	PORT_CCS = 1U << 0, PORT_CSC = 1U << 1, PORT_PE = 1U << 2, PORT_PEC = 1U << 3, PORT_OCC = 1U << 5,
	PORT_RESET = 1U << 8, PORT_LINE_SHIFT = 10, PORT_PP = 1U << 12, PORT_OWNER = 1U << 13,
	PORT_W1C = PORT_CSC | PORT_PEC | PORT_OCC, PORT_LINE_K = 1, PORT_FPR = 1U << 6, PORT_SUSP = 1U << 7,
};

#if defined(ARM64_BOARD_CONFIG_H700)
enum { PORT_OC = 1U << 4 };
#endif

/* Link pointers, queue heads and transfer descriptors. */
enum {
	LINK_T = 1U << 0, LINK_QH = 1U << 1,

	QH_EPS_HIGH = 2U << 12, QH_DTC = 1U << 14, QH_HEAD = 1U << 15, QH_RL_SHIFT = 28, QH_MULT1 = 1U << 30,

	TD_PING = 1U << 0, TD_SPLIT = 1U << 1, TD_MISSED = 1U << 2, TD_XACT = 1U << 3, TD_BABBLE = 1U << 4,
	TD_BUFFER = 1U << 5, TD_HALTED = 1U << 6, TD_ACTIVE = 1U << 7,
	TD_PID_OUT = 0U << 8, TD_PID_IN = 1U << 8, TD_PID_SETUP = 2U << 8,
	TD_CERR3 = 3U << 10, TD_IOC = 1U << 15, TD_BYTES_SHIFT = 16, TD_TOGGLE = 1U << 31,
};

#define TD_BYTES(tok)   (((tok) >> TD_BYTES_SHIFT) & 0x7fff)
#define TD_CERR(tok)    (((tok) >> 10) & 3)

struct QTD {
	uint32_t next, alt, token, buffer[5], bufferHigh[5];
	uint32_t pad[3];
};

struct QHW {
	uint32_t link, endpoint, caps, current;
	uint32_t next, alt, token, buffer[5], bufferHigh[5];
	uint32_t pad[7];
};

/* Queue heads are aligned on 128 bytes, so that none spans a 4 KiB page (EHCI 1.0 section 3). */
#define QH_ALIGN        128

#define MAX_DEVICES     16
#define HUB_PORTS       15
#define POOL_SIZE       (1024 * 1024)
#define CHUNK           16384
#define BULK_MAX        65536
#define BULK_TDS        (BULK_MAX / CHUNK)
#define QUEUE_BUFFERS_MAX      32
#define QUEUE_BYTES_MAX        (256 * 1024)
#define TDS_MAX         (2 * QUEUE_BUFFERS_MAX * 4 + 1)
#define OWNER_NONE      0xff
#define CTL_TIMEOUT_MS  2000
#define BULK_TIMEOUT_MS 10000
#define SPEED_HIGH      3
#define PORT_RESETS     4
#define PORT_RESET_PAUSE_MS 250
#define REQUEST_BUFFERS_MAX    8
#define REQUEST_BYTES_MAX      (1024 * 1024)
#define REQUEST_SIZE_MAX       (256 * 1024)
#define REQUEST_CONTROL_MAX    65536
/* Every request's parts and empty packet, and one descriptor that is never active. */
#define REQUEST_TDS     (REQUEST_BYTES_MAX / CHUNK + REQUEST_BUFFERS_MAX + 1)
#define CONTROL_TDS     (REQUEST_CONTROL_MAX / CHUNK + 2)
/* The descriptors, and the setup packet. */
#define CONTROL_BYTES   ((CONTROL_TDS + 1) * sizeof(struct QTD))

struct EHCIQH {
	volatile struct QHW *hw;
	uint32_t phys;
	struct EHCIQH *next;
	bool linked;
};

struct EHCIPipe {
	struct EHCIQH *qh;
	struct PIEUSBEndpoint ep;
	uint32_t slot, generation, index;
	bool in, queue, halted;
	IOBufferMemoryDescriptor *mem;
	IOMemoryMap *map;
	uint8_t *buffers;
	uint32_t buffersPhys;
	uint32_t size, count, chunk, chunks;
	volatile struct QTD *tds;
	uint32_t tdsPhys, ntds;
	uint32_t head, tail, busy;
	uint8_t owner[TDS_MAX];
	uint32_t lengths[QUEUE_BUFFERS_MAX];
	OSObject *target;
	PIEUSBQueueAction action;
	struct EHCIPipe *nextActive;
	/* A pipe of requests has requestAction. Its descriptors from head to tail are the requests in their order. */
	PIEUSBRequestAction requestAction;
	uint32_t done[REQUEST_BUFFERS_MAX];     /* bytes that were transferred before its descriptors were written */
	uint32_t parts[REQUEST_BUFFERS_MAX];    /* descriptors, with the one of an empty packet at the end */
	uint32_t zero;                          /* these end with an empty packet */
	uint32_t cancelling;                    /* these, as long as they have not ended by themselves */
};

/* The requests on endpoint 0, one at a time. controlTransfer waits for it, or cancels it. */
struct EHCIControl {
	IOBufferMemoryDescriptor *mem;
	uint32_t bufferPhys, size, length, moved;
	volatile struct QTD *tds;
	uint32_t tdsPhys, parts;                /* parts: of the data stage */
	OSObject *target;
	PIEUSBRequestAction action;
	bool busy;                              /* changes in the gate and under waitLock */
	bool halted;                            /* endpoint 0 is started anew before its next use */
};

struct EHCIDevice {
	bool used, gone;
	bool renew;                             /* a reset was asked for */
	uint32_t generation;
	uint8_t address, port, depth;
	uint32_t route;
	bool isHub;
	uint8_t hubPorts;
	uint8_t hubChild[HUB_PORTS + 1];
	struct EHCIQH *ep0;
	volatile struct QTD *ctl;
	uint32_t ctlPhys;
	uint8_t *setup, *buf;
	uint32_t setupPhys, bufPhys;
	struct EHCIPipe *pipes[32];
	struct EHCIControl *control;
};

static inline uint32_t
pipe_index(uint8_t endpointAddress)
{
	return (endpointAddress & 0xfU) | ((endpointAddress & 0x80) ? 16U : 0U);
}

static void
td_buffers(volatile struct QTD *td, uint32_t phys)
{
	td->buffer[0] = phys;
	for (int i = 1; i < 5; i++) {
		td->buffer[i] = (phys & ~0xfffU) + 0x1000U * (uint32_t)i;
	}
	for (int i = 0; i < 5; i++) {
		td->bufferHigh[i] = 0;
	}
}

static inline uint32_t
td_token(uint32_t pid, uint32_t bytes, uint32_t toggle)
{
	return TD_ACTIVE | pid | TD_CERR3 | TD_IOC | bytes << TD_BYTES_SHIFT | (toggle ? TD_TOGGLE : 0);
}

static IOReturn
td_error(uint32_t token)
{
	return (token & (TD_XACT | TD_BABBLE | TD_BUFFER)) ? kIOReturnIOError : kIOReturnNotResponding;
}

/*
 * A chain of transfer descriptors: kIOReturnSuccess once all of them are
 * done, or with shortEnds once one came back short, kIOReturnNotReady
 * while one is active, or the error of one that halted.
 */
static IOReturn
chain_state(volatile struct QTD *tds, uint32_t count, bool shortEnds)
{
	for (uint32_t i = 0; i < count; i++) {
		uint32_t tok = tds[i].token;
		if (tok & TD_HALTED) {
			return td_error(tok);
		}
		if (tok & TD_ACTIVE) {
			return kIOReturnNotReady;
		}
		if (shortEnds && TD_BYTES(tok) != 0) {
			break;
		}
	}
	return kIOReturnSuccess;
}

/*
 * Starts a chain on a queue head in the schedule that is neither active nor
 * halted, with one store to the pointer the controller takes: the
 * alternate pointer after a short packet, the next pointer otherwise
 * (EHCI 1.0 section 4.10.2).
 */
static void
qh_start(volatile struct QHW *hw, uint32_t first)
{
	__builtin_arm_dmb(0xf);
	if (TD_BYTES(hw->token) != 0 && !(hw->alt & LINK_T)) {
		hw->alt = first;
	} else {
		hw->next = first;
	}
	__builtin_arm_dmb(0xf);
}

#define super PIEUSBHost
OSDefineMetaClassAndStructors(EHCIController, PIEUSBHost);

#pragma mark DMA memory and queue heads

/* size bytes of the pool, zeroed, at a bus address that is a multiple of align. */
void *
EHCIController::allocDMA(size_t size, size_t align, uint32_t *phys)
{
	void *virt = NULL;
	IOLockLock(dmaLock);
	for (uint32_t i = 0; i <= dmaFreeCount; i++) {
		bool top = i == dmaFreeCount;
		uint32_t base = top ? poolPhys + (uint32_t)poolUsed : dmaFree[i].phys;
		size_t space = top ? POOL_SIZE - poolUsed : dmaFree[i].size;
		size_t pad = -base & (uint32_t)(align - 1);
		if (pad + size > space) {
			continue;
		}
		if (pad && (top || pad + size < space) && dmaFreeCount == sizeof(dmaFree) / sizeof(dmaFree[0])) {
			continue;
		}
		*phys = base + (uint32_t)pad;
		virt = pool + (*phys - poolPhys);
		if (top) {
			poolUsed += pad + size;
		} else if (pad + size < space) {
			dmaFree[i].phys = *phys + (uint32_t)size;
			dmaFree[i].size -= (uint32_t)(pad + size);
		} else {
			dmaFree[i] = dmaFree[--dmaFreeCount];
		}
		if (pad) {
			dmaFree[dmaFreeCount++] = { base, (uint32_t)pad };
		}
		break;
	}
	IOLockUnlock(dmaLock);
	if (virt != NULL) {
		bzero(virt, size);
	}
	return virt;
}

void
EHCIController::freeDMA(void *virt, uint32_t phys, size_t size)
{
	if (virt == NULL) {
		return;
	}
	IOLockLock(dmaLock);
	for (uint32_t i = 0; i < dmaFreeCount;) {
		if (dmaFree[i].phys + dmaFree[i].size == phys) {
			phys = dmaFree[i].phys;
		} else if (phys + size != dmaFree[i].phys) {
			i++;
			continue;
		}
		size += dmaFree[i].size;
		dmaFree[i] = dmaFree[--dmaFreeCount];
	}
	if (phys - poolPhys + size == poolUsed) {
		poolUsed -= size;
	} else if (dmaFreeCount < sizeof(dmaFree) / sizeof(dmaFree[0])) {
		dmaFree[dmaFreeCount++] = { phys, (uint32_t)size };
	} else if (!dmaLost) {
		dmaLost = true;
		IOLog("EHCI: DMA free list full, block lost\n");
	}
	IOLockUnlock(dmaLock);
}

struct EHCIQH *
EHCIController::newQH(uint8_t address, uint8_t endpoint, uint16_t maxPacket, bool control)
{
	struct EHCIQH *qh = IOMallocType(struct EHCIQH);
	qh->hw = (volatile struct QHW *)allocDMA(sizeof(struct QHW), QH_ALIGN, &qh->phys);
	if (qh->hw == NULL) {
		IOFreeType(qh, struct EHCIQH);
		return NULL;
	}
	qh->hw->link = LINK_T;
	qh->hw->endpoint = (uint32_t)(address & 0x7f) | (uint32_t)(endpoint & 0xf) << 8 | QH_EPS_HIGH |
	    (control ? QH_DTC : 0) | (uint32_t)(maxPacket & 0x7ff) << 16 | 4U << QH_RL_SHIFT;
	qh->hw->caps = QH_MULT1;
	qh->hw->next = LINK_T;
	qh->hw->alt = LINK_T;
	qh->hw->token = 0;
	return qh;
}

void
EHCIController::freeQH(struct EHCIQH *qh)
{
	if (qh != NULL) {
		freeDMA((void *)(uintptr_t)qh->hw, qh->phys, sizeof(struct QHW));
		IOFreeType(qh, struct EHCIQH);
	}
}

/* Into the asynchronous schedule, after its head. With lock held. */
void
EHCIController::linkQH(struct EHCIQH *qh)
{
	qh->hw->link = asyncHead->hw->link;
	__builtin_arm_dmb(0xf);
	asyncHead->hw->link = qh->phys | LINK_QH;
	__builtin_arm_dmb(0xf);
	qh->next = asyncHead->next;
	asyncHead->next = qh;
	qh->linked = true;
}

/* Out of the schedule's list, the link kept consistent. With lock held. */
void
EHCIController::unlinkEntry(struct EHCIQH *qh)
{
	if (qh == NULL || !qh->linked) {
		return;
	}
	struct EHCIQH *prev = asyncHead;
	while (prev->next != NULL && prev->next != qh) {
		prev = prev->next;
	}
	if (prev->next == qh) {
		prev->hw->link = qh->hw->link;
		__builtin_arm_dmb(0xf);
		prev->next = qh->next;
	}
	qh->next = NULL;
	qh->linked = false;
}

/*
 * Waits up to 20 ms for the asynchronous schedule's status to read on.
 * False, and the controller dead, if it does not, or if the controller has
 * halted or reports a host system error. dead is read after USBSTS: the
 * interrupt handler sets it before it acknowledges a host system error.
 */
bool
EHCIController::waitAsync(bool on)
{
	for (int i = 0; i < 400; i++) {
		uint32_t sts = r32(op, OP_USBSTS);
		__builtin_arm_dmb(0xf);
		if (dead) {
			return false;
		}
		if (sts & (STS_HCH | STS_HSE)) {
			haltDied(sts);
			return false;
		}
		if (((sts & STS_ASS) != 0) == on) {
			return true;
		}
		IODelay(50);
	}
	controllerDied(on ? "the asynchronous schedule did not start" : "the asynchronous schedule did not stop",
	    r32(op, OP_USBSTS));
	return false;
}

/*
 * The asynchronous schedule stopped: once its status reads 0, the
 * controller holds no pointer into it and reads none of its queue heads or
 * descriptors until resumeAsync (EHCI 1.0 sections 4.8 and 4.8.2). Its
 * enable bit changes only while the status equals it. False once the
 * controller has stopped working. With lock held.
 */
bool
EHCIController::pauseAsync(void)
{
	if (dead || !waitAsync(true)) {
		return false;
	}
	w32(op, OP_USBCMD, r32(op, OP_USBCMD) & ~(CMD_ASE | CMD_IAAD));
	return waitAsync(false);
}

/*
 * The schedule started again at its head, which never leaves it: the
 * controller would otherwise start at the queue head it stopped before,
 * which may be one that has left. False, and the controller dead, if the
 * schedule's status does not read 1 within 20 ms. With lock held.
 */
bool
EHCIController::resumeAsync(void)
{
	w32(op, OP_ASYNCLISTADDR, asyncHead->phys);
	w32(op, OP_USBCMD, (r32(op, OP_USBCMD) & ~CMD_IAAD) | CMD_ASE);
	return waitAsync(true);
}

/*
 * Out of the asynchronous schedule, while the schedule is stopped, so that
 * the controller holds no pointer to the queue head or its descriptors
 * once this returns true, whether the queue head was active or not. False
 * once the controller has stopped working, or the schedule does not start
 * again: then the queue head's memory must be kept. With lock held.
 */
bool
EHCIController::unlinkQH(struct EHCIQH *qh)
{
	if (qh == NULL) {
		return true;
	}
	if (!qh->linked) {
		return !dead;
	}
	if (!pauseAsync()) {
		return false;
	}
	unlinkEntry(qh);
	return resumeAsync();
}

/*
 * The advance doorbell, rung twice: after its answer the controller holds
 * nothing of a queue head that left the list before (EHCI 1.0 section
 * 4.8.2), some only after the second one. The schedule goes on meanwhile.
 * False without an answer within 5 ms, in which the schedule goes on too, or
 * once the controller has stopped working. With lock held.
 */
bool
EHCIController::advanceAsync(void)
{
	for (int ring = 0; ring < 2; ring++) {
		bool rung = false;
		for (int i = 0;; i++) {
			uint32_t sts = r32(op, OP_USBSTS), cmd = r32(op, OP_USBCMD);
			__builtin_arm_dmb(0xf);
			if (dead) {
				return false;
			}
			if (sts & (STS_HCH | STS_HSE)) {
				haltDied(sts);
				return false;
			}
			if (!(cmd & CMD_IAAD) && !rung) {
				w32(op, OP_USBSTS, STS_IAA);
				w32(op, OP_USBCMD, cmd | CMD_IAAD);
				rung = true;
			} else if (!(cmd & CMD_IAAD) && (sts & STS_IAA)) {
				break;
			}
			if (i == 500) {
				return false;
			}
			IODelay(10);
		}
	}
	w32(op, OP_USBSTS, STS_IAA);
	return true;
}

/*
 * As unlinkQH, while the transfers of others go on. Only if the controller
 * does not answer the doorbell is the schedule stopped.
 */
bool
EHCIController::withdrawQH(struct EHCIQH *qh)
{
	if (qh == NULL) {
		return true;
	}
	if (!qh->linked) {
		return !dead;
	}
	if (dead || !waitAsync(true)) {
		return false;
	}
	unlinkEntry(qh);
	return advanceAsync() || (pauseAsync() && resumeAsync());
}

/*
 * A queue head stopped in the schedule, its overlay emptied but for the
 * token bits in keep, while the schedule is stopped. False if the
 * controller may still hold it.
 */
bool
EHCIController::quiesce(struct EHCIQH *qh, uint32_t keep)
{
	if (!pauseAsync()) {
		return false;
	}
	qh->hw->next = LINK_T;
	qh->hw->alt = LINK_T;
	qh->hw->token &= keep;
	__builtin_arm_dmb(0xf);
	return resumeAsync();
}

/*
 * The controller stopped working: every call then returns
 * kIOReturnNoDevice, waits end, and no memory it may hold is freed.
 */
void
EHCIController::controllerDied(const char *why, uint32_t sts)
{
	IOLockLock(waitLock);
	bool first = !dead;
	dead = true;
	waitEvents++;
	IOLockWakeup(waitLock, &waitEvents, false);
	IOLockUnlock(waitLock);
	if (first && !stopping) {
#if defined(ARM64_BOARD_CONFIG_H700)
		IOLog("H700: EHCI %s\n", why);
		IOLog("H700: EHCI stopped USBSTS %08x DMA kept\n", sts);
#else
		IOLog("EHCI: %s, USBSTS 0x%08x; the controller takes no more requests, and its memory is kept\n", why, sts);
#endif
	}
}

void
EHCIController::haltDied(uint32_t sts)
{
	controllerDied((sts & STS_HSE) ? "host system error" : "the controller has halted", sts);
}

void
EHCIController::freePipe(struct EHCIPipe *p)
{
	if (p == NULL) {
		return;
	}
	freeQH(p->qh);
	freeDMA((void *)(uintptr_t)p->tds, p->tdsPhys, p->ntds * sizeof(struct QTD));
	OSSafeReleaseNULL(p->map);
	OSSafeReleaseNULL(p->mem);
	IOFreeType(p, struct EHCIPipe);
}

#pragma mark Transfers

/*
 * The controller still working, as a request is admitted: a halt or a host
 * system error makes it dead at once. None is admitted once stop has begun.
 */
bool
EHCIController::working(void)
{
	if (dead || op == 0 || stopping) {
		return false;
	}
	uint32_t sts = r32(op, OP_USBSTS);
	if (suspended && !(sts & STS_HSE)) {
		return true;
	}
	if (sts & (STS_HCH | STS_HSE)) {
		haltDied(sts);
		return false;
	}
	return true;
}

/*
 * A program can make its calls again and again. If one of the kernel's
 * drivers waits for the lock, it is its turn before the program's next call.
 */
void
EHCIController::lockForDriver(void)
{
	OSIncrementAtomic(&driversWaiting);
	IOLockLock(lock);
	OSDecrementAtomic(&driversWaiting);
}

void
EHCIController::unlockProgram(void)
{
	IOLockUnlock(lock);
	if (driversWaiting != 0) {
		IOSleep(1);
	}
}

bool
EHCIController::current(uint32_t slot, uint32_t generation)
{
	return slot < MAX_DEVICES && devices[slot].used && !devices[slot].gone &&
	       (generation == 0 || devices[slot].generation == generation) && working();
}

/*
 * Waits until a chain of transfer descriptors has finished, as chain_state
 * says. A device that goes, or a controller that halts or stops working,
 * ends the wait.
 */
IOReturn
EHCIController::waitTransfer(uint32_t slot, volatile void *chain, uint32_t count, bool shortEnds, uint32_t timeoutMS)
{
	volatile struct QTD *tds = (volatile struct QTD *)chain;
	uint64_t deadline;
	clock_interval_to_deadline(timeoutMS, kMillisecondScale, &deadline);
	IOLockLock(waitLock);
	for (;;) {
		__builtin_arm_dmb(0xf);
		IOReturn ret = chain_state(tds, count, shortEnds);
		if (ret != kIOReturnNotReady) {
			IOLockUnlock(waitLock);
			return ret;
		}
		if (devices[slot].gone || dead || stopping) {
			IOLockUnlock(waitLock);
			return kIOReturnNoDevice;
		}
		uint32_t sts = r32(op, OP_USBSTS);
		if ((sts & (STS_HCH | STS_HSE)) && !(suspended && !(sts & STS_HSE))) {
			IOLockUnlock(waitLock);
			haltDied(sts);
			return kIOReturnNoDevice;
		}
		if (mach_absolute_time() >= deadline) {
			IOLockUnlock(waitLock);
			return kIOReturnTimeout;
		}
		uint64_t wake;
		clock_interval_to_deadline(10, kMillisecondScale, &wake);
		IOLockSleepDeadline(waitLock, &waitEvents, wake < deadline ? wake : deadline, THREAD_UNINT);
	}
}

/* One control transfer on a device's endpoint 0, with lock held. */
IOReturn
EHCIController::controlLocked(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
    uint16_t wIndex, uint16_t wLength, void *data, uint32_t *actual)
{
	struct EHCIDevice *d = &devices[slot];
	if (wLength > 4096 || d->ep0 == NULL) {
		return kIOReturnBadArgument;
	}
	bool in = (bmRequestType & 0x80) != 0;
	d->setup[0] = bmRequestType;
	d->setup[1] = bRequest;
	OSWriteLittleInt16(d->setup, 2, wValue);
	OSWriteLittleInt16(d->setup, 4, wIndex);
	OSWriteLittleInt16(d->setup, 6, wLength);
	if (!in && wLength > 0) {
		bcopy(data, d->buf, wLength);
	}
	volatile struct QTD *setup = &d->ctl[0];
	volatile struct QTD *dataTD = wLength > 0 ? &d->ctl[1] : NULL;
	volatile struct QTD *status = &d->ctl[wLength > 0 ? 2 : 1];
	uint32_t count = wLength > 0 ? 3 : 2;
	uint32_t statusPhys = d->ctlPhys + (count - 1) * (uint32_t)sizeof(struct QTD);

	setup->token = 0;
	status->token = 0;
	setup->next = dataTD != NULL ? d->ctlPhys + (uint32_t)sizeof(struct QTD) : statusPhys;
	setup->alt = LINK_T;
	td_buffers(setup, d->setupPhys);
	if (dataTD != NULL) {
		dataTD->token = 0;
		dataTD->next = statusPhys;
		dataTD->alt = statusPhys;
		td_buffers(dataTD, d->bufPhys);
	}
	status->next = LINK_T;
	status->alt = LINK_T;
	td_buffers(status, d->bufPhys);
	__builtin_arm_dmb(0xf);
	status->token = td_token((in && wLength > 0) ? TD_PID_OUT : TD_PID_IN, 0, 1);
	if (dataTD != NULL) {
		dataTD->token = td_token(in ? TD_PID_IN : TD_PID_OUT, wLength, 1);
	}
	setup->token = td_token(TD_PID_SETUP, 8, 0);
	qh_start(d->ep0->hw, d->ctlPhys);

	IOReturn ret = waitTransfer(slot, d->ctl, count, false, CTL_TIMEOUT_MS);
	if (ret != kIOReturnSuccess && ret != kIOReturnNoDevice) {
		if (!quiesce(d->ep0, TD_TOGGLE)) {
			ret = kIOReturnNoDevice;
		} else if (ret == kIOReturnTimeout) {
			ret = chain_state(d->ctl, count, false);
		}
		if (ret == kIOReturnNotReady) {
			ret = kIOReturnTimeout;
		}
	}
	if (ret != kIOReturnSuccess) {
		return ret;
	}
	uint32_t moved = dataTD != NULL ? wLength - TD_BYTES(dataTD->token) : 0;
	if (moved > wLength) {
		moved = 0;
	}
	if (in && wLength > 0) {
		bcopy(d->buf, data, moved);
		bzero((uint8_t *)data + moved, wLength - moved);
	}
	if (actual != NULL) {
		*actual = moved;
	}
	return kIOReturnSuccess;
}

IOReturn
EHCIController::controlTransfer(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
    uint16_t wIndex, uint16_t wLength, void *data, uint32_t *actual, uint32_t generation)
{
	lockForDriver();
	IOReturn ret = current(slot, generation) && takeControlLocked(slot) ?
	    controlLocked(slot, bmRequestType, bRequest, wValue, wIndex, wLength, data, actual) : kIOReturnNoDevice;
	IOLockUnlock(lock);
	return ret;
}

IOReturn
EHCIController::startInterruptIn(uint32_t slot, const struct PIEUSBEndpoint *ep, OSObject *target,
    PIEUSBInterruptAction action, uint32_t generation)
{
	(void)ep;
	(void)target;
	(void)action;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
EHCIController::bulkTransfer(uint32_t slot, const struct PIEUSBEndpoint *ep, void *data, uint32_t length,
    uint32_t *actual, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (length > BULK_MAX || (ep->address & 0xf) == 0 || (ep->attributes & 3) != 2 || (ep->maxPacket & 0x7ff) == 0) {
		return kIOReturnBadArgument;
	}
	bool in = (ep->address & 0x80) != 0;
	uint32_t index = pipe_index(ep->address);
	lockForDriver();
	if (!current(slot, generation)) {
		IOLockUnlock(lock);
		return kIOReturnNoDevice;
	}
	struct EHCIDevice *d = &devices[slot];
	struct EHCIPipe *p = d->pipes[index];
	if (p != NULL && p->queue) {
		IOLockUnlock(lock);
		return kIOReturnBusy;
	}
	if (p == NULL) {
		p = IOMallocType(struct EHCIPipe);
		p->ep = *ep;
		p->slot = slot;
		p->index = index;
		p->in = in;
		p->ntds = BULK_TDS + 1;
		p->tds = (volatile struct QTD *)allocDMA(p->ntds * sizeof(struct QTD), 64, &p->tdsPhys);
		p->mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, BULK_MAX, 0x7fff0000ULL);
		if (p->mem != NULL) {
			p->mem->performOperation(kIOMemoryIncoherentIOFlush, 0, BULK_MAX);
			p->map = p->mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
		}
		uint64_t bus = 0;
		p->qh = newQH(d->address, ep->address & 0xf, ep->maxPacket & 0x7ff, false);
		if (p->tds == NULL || p->map == NULL || p->qh == NULL || !RPiDMAAddress(nub,
		    p->mem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &bus) || bus + BULK_MAX > (1ULL << 32)) {
			IOLockUnlock(lock);
			freePipe(p);
			return kIOReturnNoMemory;
		}
		p->buffers = (uint8_t *)p->map->getVirtualAddress();
		p->buffersPhys = (uint32_t)bus;
		d->pipes[index] = p;
		linkQH(p->qh);
	}

	uint32_t n = length == 0 ? 1 : (length + CHUNK - 1) / CHUNK;
	uint32_t stopPhys = p->tdsPhys + BULK_TDS * (uint32_t)sizeof(struct QTD);
	volatile struct QTD *stopTD = &p->tds[BULK_TDS];
	stopTD->next = LINK_T;
	stopTD->alt = LINK_T;
	stopTD->token = 0;
	if (!in && length > 0) {
		bcopy(data, p->buffers, length);
	}
	for (uint32_t i = 0; i < n; i++) {
		volatile struct QTD *td = &p->tds[i];
		td->token = 0;
		td->next = i + 1 < n ? p->tdsPhys + (i + 1) * (uint32_t)sizeof(struct QTD) : stopPhys;
		td->alt = stopPhys;
		td_buffers(td, p->buffersPhys + i * CHUNK);
	}
	__builtin_arm_dmb(0xf);
	for (uint32_t i = n; i-- > 0;) {
		uint32_t len = length - i * CHUNK < CHUNK ? length - i * CHUNK : CHUNK;
		p->tds[i].token = td_token(in ? TD_PID_IN : TD_PID_OUT, length == 0 ? 0 : len, 0) & ~TD_TOGGLE;
		__builtin_arm_dmb(0xf);
	}
	qh_start(p->qh->hw, p->tdsPhys);

	IOReturn ret = waitTransfer(slot, p->tds, n, in, BULK_TIMEOUT_MS);
	if (ret != kIOReturnSuccess && ret != kIOReturnNoDevice) {
		if (!quiesce(p->qh, TD_TOGGLE)) {
			ret = kIOReturnNoDevice;
		} else if (ret == kIOReturnTimeout) {
			ret = chain_state(p->tds, n, in);
		}
		if (ret == kIOReturnNotReady) {
			ret = kIOReturnTimeout;
		}
	}
	uint32_t moved = 0;
	if (ret == kIOReturnSuccess) {
		for (uint32_t i = 0; i < n; i++) {
			uint32_t len = length - i * CHUNK < CHUNK ? length - i * CHUNK : CHUNK;
			uint32_t left = TD_BYTES(p->tds[i].token);
			moved += left <= len ? len - left : 0;
			if (left != 0) {
				break;
			}
		}
		if (in && moved > 0) {
			bcopy(p->buffers, data, moved);
		}
		if (actual != NULL) {
			*actual = moved;
		}
	}
	IOLockUnlock(lock);
	return ret;
}

IOReturn
EHCIController::resetPipe(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	lockForDriver();
	if (!current(slot, generation)) {
		IOLockUnlock(lock);
		return kIOReturnNoDevice;
	}
	if ((endpointAddress & 0xf) == 0) {
		IOLockUnlock(lock);
		return kIOReturnBadArgument;
	}
	IOReturn ret = kIOReturnSuccess;
	struct EHCIPipe *p = devices[slot].pipes[pipe_index(endpointAddress)];
	if (p != NULL && !p->queue && !quiesce(p->qh, 0)) {
		ret = kIOReturnNoDevice;
	}
	IOLockUnlock(lock);
	return ret;
}

#pragma mark Bulk queues

/* Buffer b of an IN queue queued again: its descriptors, the first last. */
void
EHCIController::armIn(struct EHCIPipe *p, uint32_t b)
{
	for (uint32_t c = p->chunks; c-- > 0;) {
		volatile struct QTD *td = &p->tds[b * p->chunks + c];
		td_buffers(td, p->buffersPhys + b * p->size + c * p->chunk);
		__builtin_arm_dmb(0xf);
		td->token = td_token(TD_PID_IN, p->chunk, 0) & ~TD_TOGGLE;
	}
	__builtin_arm_dmb(0xf);
}

/*
 * Completions in order, on the work loop. An IN buffer has finished when
 * a descriptor came back short or its last one is done; the controller
 * has then moved on to the next buffer.
 */
void
EHCIController::processQueue(struct EHCIPipe *p)
{
	while (!p->halted && p->in) {
		uint32_t b = p->head, total = 0;
		bool complete = false;
		uint32_t bad = 0;
		for (uint32_t c = 0; c < p->chunks; c++) {
			volatile struct QTD *td = &p->tds[b * p->chunks + c];
			uint32_t tok = td->token;
			if (tok & TD_HALTED) {
				bad = tok;
				break;
			}
			if (tok & TD_ACTIVE) {
				break;
			}
			uint32_t left = TD_BYTES(tok);
			total += left <= p->chunk ? p->chunk - left : 0;
			if (left != 0 || c + 1 == p->chunks) {
				for (uint32_t rest = c + 1; rest < p->chunks; rest++) {
					p->tds[b * p->chunks + rest].token = 0;
				}
				complete = true;
				break;
			}
		}
		if (bad != 0) {
			p->halted = true;
			IOLog("EHCI: address %u endpoint 0x%x: bulk queue halted, status 0x%02x\n",
			    devices[p->slot].address, p->ep.address, bad & 0xff);
			p->action(p->target, NULL, 0, td_error(bad));
			return;
		}
		if (!complete) {
			return;
		}
		p->action(p->target, p->buffers + (size_t)b * p->size, total, kIOReturnSuccess);
		armIn(p, b);
		p->head = (b + 1) % p->count;
	}
	while (!p->halted && !p->in && p->head != p->tail) {
		uint32_t tok = p->tds[p->head].token;
		if (tok & TD_ACTIVE) {
			return;
		}
		uint8_t owner = p->owner[p->head];
		if (tok & TD_HALTED) {
			p->halted = true;
			IOLog("EHCI: address %u endpoint 0x%x: bulk queue halted, status 0x%02x\n",
			    devices[p->slot].address, p->ep.address, tok & 0xff);
			p->action(p->target, NULL, 0, td_error(tok));
			return;
		}
		p->owner[p->head] = OWNER_NONE;
		p->head = (p->head + 1) % p->ntds;
		if (owner != OWNER_NONE && (p->busy & (1U << owner))) {
			p->busy &= ~(1U << owner);
			p->action(p->target, NULL, p->lengths[owner], kIOReturnSuccess);
		}
	}
}

IOReturn
EHCIController::gatedQueueAdd(OSObject *owner, void *pipe, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIPipe *p = (struct EHCIPipe *)pipe;
	self->devices[p->slot].pipes[p->index] = p;
	p->nextActive = self->activeQueues;
	self->activeQueues = p;
	return kIOReturnSuccess;
}

IOReturn
EHCIController::gatedQueueTake(OSObject *owner, void *slotArg, void *indexArg, void *generationArg, void *out)
{
	EHCIController *self = (EHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg, index = (uint32_t)(uintptr_t)indexArg;
	if (slot == 0 || slot >= MAX_DEVICES) {
		return kIOReturnNoDevice;
	}
	struct EHCIDevice *d = &self->devices[slot];
	if (!d->used || d->generation != (uint32_t)(uintptr_t)generationArg) {
		return kIOReturnNoDevice;
	}
	struct EHCIPipe *p = d->pipes[index];
	*(struct EHCIPipe **)out = NULL;
	if (p == NULL || !p->queue) {
		return kIOReturnSuccess;
	}
	d->pipes[index] = NULL;
	for (struct EHCIPipe **link = &self->activeQueues; *link != NULL; link = &(*link)->nextActive) {
		if (*link == p) {
			*link = p->nextActive;
			break;
		}
	}
	*(struct EHCIPipe **)out = p;
	return kIOReturnSuccess;
}

IOReturn
EHCIController::gatedDeviceTake(OSObject *owner, void *slotArg, void *out, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIDevice *d = &self->devices[(uint32_t)(uintptr_t)slotArg];
	struct EHCIPipe **pipes = (struct EHCIPipe **)out;
	for (uint32_t i = 0; i < 32; i++) {
		pipes[i] = d->pipes[i];
		d->pipes[i] = NULL;
		if (pipes[i] == NULL || !pipes[i]->queue) {
			continue;
		}
		for (struct EHCIPipe **link = &self->activeQueues; *link != NULL; link = &(*link)->nextActive) {
			if (*link == pipes[i]) {
				*link = pipes[i]->nextActive;
				break;
			}
		}
	}
	return kIOReturnSuccess;
}

IOReturn
EHCIController::startQueue(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
    OSObject *target, PIEUSBQueueAction action, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (action == NULL || count < 1 || count > QUEUE_BUFFERS_MAX || size < 512 || size > 65536 ||
	    (size & (size - 1)) != 0 || (uint64_t)size * count > QUEUE_BYTES_MAX || (ep->address & 0xf) == 0 ||
	    (ep->attributes & 3) != 2 || (ep->maxPacket & 0x7ff) == 0) {
		return kIOReturnBadArgument;
	}
	bool in = (ep->address & 0x80) != 0;
	if (in && size % (ep->maxPacket & 0x7ffU) != 0) {
		return kIOReturnBadArgument;
	}
	uint32_t index = pipe_index(ep->address);
	lockForDriver();
	if (!current(slot, generation)) {
		IOLockUnlock(lock);
		return kIOReturnNoDevice;
	}
	struct EHCIDevice *d = &devices[slot];
	if (d->pipes[index] != NULL) {
		IOLockUnlock(lock);
		return kIOReturnBusy;
	}
	struct EHCIPipe *p = IOMallocType(struct EHCIPipe);
	p->ep = *ep;
	p->slot = slot;
	p->generation = d->generation;
	p->index = index;
	p->in = in;
	p->queue = true;
	p->size = size;
	p->count = count;
	p->chunk = size < CHUNK ? size : CHUNK;
	p->chunks = size / p->chunk;
	p->ntds = in ? count * p->chunks : 2 * count * p->chunks + 1;
	p->target = target;
	p->action = action;
	memset(p->owner, OWNER_NONE, sizeof(p->owner));
	p->tds = (volatile struct QTD *)allocDMA(p->ntds * sizeof(struct QTD), 64, &p->tdsPhys);
	p->mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, (size_t)size * count,
	    0x7fff0000ULL);
	if (p->mem != NULL) {
		p->mem->performOperation(kIOMemoryIncoherentIOFlush, 0, (size_t)size * count);
		p->map = p->mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
	}
	uint64_t bus = 0;
	p->qh = newQH(d->address, ep->address & 0xf, ep->maxPacket & 0x7ff, false);
	if (p->tds == NULL || p->map == NULL || p->qh == NULL || !RPiDMAAddress(nub,
	    p->mem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &bus) ||
	    bus + (uint64_t)size * count > (1ULL << 32)) {
		IOLockUnlock(lock);
		freePipe(p);
		return kIOReturnNoMemory;
	}
	p->buffers = (uint8_t *)p->map->getVirtualAddress();
	p->buffersPhys = (uint32_t)bus;

	for (uint32_t i = 0; i < p->ntds; i++) {
		volatile struct QTD *td = &p->tds[i];
		td->token = 0;
		if (in) {
			uint32_t b = i / p->chunks, c = i % p->chunks;
			uint32_t nextBuffer = p->tdsPhys + ((b + 1) % count) * p->chunks * (uint32_t)sizeof(struct QTD);
			td->next = c + 1 < p->chunks ? p->tdsPhys + (i + 1) * (uint32_t)sizeof(struct QTD) : nextBuffer;
			td->alt = nextBuffer;
		} else {
			td->next = p->tdsPhys + ((i + 1) % p->ntds) * (uint32_t)sizeof(struct QTD);
			td->alt = LINK_T;
		}
	}
	if (in) {
		for (uint32_t b = count; b-- > 0;) {
			armIn(p, b);
		}
	}
	p->qh->hw->next = p->tdsPhys;
	p->qh->hw->alt = LINK_T;
	p->qh->hw->token = 0;
	__builtin_arm_dmb(0xf);
	workLoop->runAction(&EHCIController::gatedQueueAdd, this, p);
	linkQH(p->qh);
	IOLockUnlock(lock);
	return kIOReturnSuccess;
}

struct EHCIQueueOutArgs {
	uint32_t slot, generation, index;
	const void *data;
	uint32_t length;
};

IOReturn
EHCIController::gatedQueueOut(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIQueueOutArgs *a = (struct EHCIQueueOutArgs *)args;
	if (!self->current(a->slot, a->generation)) {
		return kIOReturnNoDevice;
	}
	struct EHCIPipe *p = self->devices[a->slot].pipes[a->index];
	if (p == NULL || !p->queue || p->in || p->requestAction != NULL) {
		return kIOReturnNotFound;
	}
	if (p->halted) {
		return kIOReturnNotResponding;
	}
	if (a->length > p->size) {
		return kIOReturnBadArgument;
	}
	uint32_t all = p->count == 32 ? 0xffffffffU : (1U << p->count) - 1;
	uint32_t idle = ~p->busy & all;
	if (idle == 0) {
		return kIOReturnNoResources;
	}
	uint32_t mps = p->ep.maxPacket & 0x7ff;
	uint32_t data = a->length == 0 ? 1 : (a->length + p->chunk - 1) / p->chunk;
	uint32_t k = data + ((a->length > 0 && a->length % mps == 0) ? 1 : 0);
	uint32_t used = (p->tail + p->ntds - p->head) % p->ntds;
	if (used + k >= p->ntds) {
		return kIOReturnNoResources;
	}
	uint32_t b = (uint32_t)__builtin_ctz(idle);
	uint32_t buffer = p->buffersPhys + b * p->size;
	bcopy(a->data, p->buffers + (size_t)b * p->size, a->length);
	uint32_t tokens[8];
	for (uint32_t i = 0; i < k; i++) {
		uint32_t slotTD = (p->tail + i) % p->ntds;
		volatile struct QTD *td = &p->tds[slotTD];
		uint32_t off = i < data ? i * p->chunk : a->length;
		uint32_t len = i < data ? (a->length - off < p->chunk ? a->length - off : p->chunk) : 0;
		td->token = 0;
		td_buffers(td, buffer + (off < p->size ? off : 0));
		tokens[i] = td_token(TD_PID_OUT, len, 0) & ~TD_TOGGLE;
		if (i + 1 < k) {
			tokens[i] &= ~TD_IOC;
		}
		p->owner[slotTD] = i + 1 == k ? (uint8_t)b : OWNER_NONE;
	}
	__builtin_arm_dmb(0xf);
	for (uint32_t i = k; i-- > 0;) {
		p->tds[(p->tail + i) % p->ntds].token = tokens[i];
		__builtin_arm_dmb(0xf);
	}
	p->tail = (p->tail + k) % p->ntds;
	p->lengths[b] = a->length;
	p->busy |= 1U << b;
	return kIOReturnSuccess;
}

IOReturn
EHCIController::queueOut(uint32_t slot, uint8_t endpointAddress, const void *data, uint32_t length,
    uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if ((endpointAddress & 0x80) || (endpointAddress & 0xf) == 0) {
		return kIOReturnBadArgument;
	}
	struct EHCIQueueOutArgs a = { slot, generation, pipe_index(endpointAddress), data, length };
	return workLoop->runAction(&EHCIController::gatedQueueOut, this, &a);
}

/*
 * The queue taken off under the gate before anything else, so that its
 * action is not called once this returns, also for a device that has gone.
 * Once stop has begun, the schedule is left as it is and the queue's memory
 * kept, as on a controller that has stopped working.
 */
IOReturn
EHCIController::stopQueue(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	if ((endpointAddress & 0xf) == 0) {
		return current(slot, generation) ? kIOReturnBadArgument : kIOReturnNoDevice;
	}
	struct EHCIPipe *p = NULL;
	lockForDriver();
	IOReturn ret = workLoop->runAction(&EHCIController::gatedQueueTake, this, (void *)(uintptr_t)slot,
	    (void *)(uintptr_t)pipe_index(endpointAddress), (void *)(uintptr_t)generation, &p);
	bool unlinked = ret == kIOReturnSuccess && p != NULL && !stopRequested() &&
	    (p->requestAction != NULL ? withdrawQH(p->qh) : unlinkQH(p->qh));
	bool live = current(slot, generation);
	if (p != NULL && p->requestAction != NULL) {
		unlockProgram();
	} else {
		IOLockUnlock(lock);
	}
	if (ret != kIOReturnSuccess) {
		return ret;
	}
	if (p == NULL) {
		return live ? kIOReturnNotFound : kIOReturnNoDevice;
	}
	if (unlinked) {
		freePipe(p);
	}
	return !live ? kIOReturnNoDevice : unlinked ? kIOReturnSuccess : kIOReturnTimeout;
}

#pragma mark Requests

/* Babble and a stall halt the queue head at once. Other errors halt it when their count reaches 0 (EHCI 1.0 table 3-16). */
static IOReturn
request_status(uint32_t token)
{
	return (token & TD_BABBLE) ? kIOReturnOverrun : TD_CERR(token) != 0 ? kIOReturnNotResponding : kIOReturnIOError;
}

/* What a descriptor for bytes bytes has transferred. */
static inline uint32_t
td_moved(uint32_t token, uint32_t bytes)
{
	return TD_BYTES(token) <= bytes ? bytes - TD_BYTES(token) : 0;
}

/* The bytes of a request's descriptor n. */
static inline uint32_t
part_bytes(uint32_t length, uint32_t n)
{
	uint32_t before = n * CHUNK;
	return length <= before ? 0 : length - before < CHUNK ? length - before : CHUNK;
}

/*
 * No requests, and the queue head before the first descriptor, but for the
 * token bits in keep. The queue head is not in the schedule.
 */
void
EHCIController::emptyRing(struct EHCIPipe *p, uint32_t keep)
{
	for (uint32_t i = 0; i < p->ntds; i++) {
		p->tds[i].token = 0;
	}
	p->head = p->tail = 0;
	p->qh->hw->next = p->tdsPhys;
	p->qh->hw->alt = LINK_T;
	p->qh->hw->token &= keep;
	__builtin_arm_dmb(0xf);
}

/*
 * What remains of a buffer's request, behind the others. The controller waits
 * at the first of its descriptors, so that one becomes active last. The one
 * behind them stays inactive.
 */
void
EHCIController::putRequest(struct EHCIPipe *p, uint32_t b)
{
	uint32_t left = p->lengths[b] - p->done[b], buffer = p->buffersPhys + b * p->size + p->done[b];
	uint32_t zero = (p->zero >> b) & 1;
	uint32_t n = (left + CHUNK - 1) / CHUNK + zero;
	n = n == 0 ? 1 : n;
	uint32_t after = p->tdsPhys + (p->tail + n) % p->ntds * (uint32_t)sizeof(struct QTD);
	for (uint32_t i = n; i-- > 0;) {
		uint32_t at = (p->tail + i) % p->ntds, bytes = part_bytes(left, i);
		volatile struct QTD *td = &p->tds[at];
		td->alt = p->in ? after : LINK_T;
		td_buffers(td, bytes != 0 ? buffer + i * CHUNK : p->buffersPhys);
		p->owner[at] = (uint8_t)b;
		__builtin_arm_dmb(0xf);
		uint32_t token = td_token(p->in ? TD_PID_IN : TD_PID_OUT, bytes, 0);
		td->token = p->in || i + 1 == n ? token : token & ~TD_IOC;
	}
	__builtin_arm_dmb(0xf);
	p->parts[b] = n;
	p->tail = (p->tail + n) % p->ntds;
}

void
EHCIController::requestEnd(struct EHCIPipe *p, uint32_t b, uint32_t moved, IOReturn status)
{
	p->busy &= ~(1U << b);
	p->cancelling &= ~(1U << b);
	p->requestAction(p->target, p->ep.address, b, moved, status);
}

/*
 * The requests that have ended, in their order. One that an action starts
 * gets an interrupt of its own, so that none keeps the others waiting. In
 * the gate.
 */
void
EHCIController::processRequests(struct EHCIPipe *p)
{
	uint32_t end = p->tail;
	while (!p->halted && p->head != end) {
		uint32_t b = p->owner[p->head], n = p->parts[b], left = p->lengths[b] - p->done[b], moved = p->done[b];
		uint32_t tok = 0, i = 0;
		for (; i < n; i++) {
			tok = p->tds[(p->head + i) % p->ntds].token;
			if (!(tok & TD_HALTED) && (tok & TD_ACTIVE)) {
				return;
			}
			moved += td_moved(tok, part_bytes(left, i));
			if ((tok & TD_HALTED) || TD_BYTES(tok) != 0) {
				break;
			}
		}
		__builtin_arm_dmb(0xf);
		if (tok & TD_HALTED) {
			p->halted = true;
			IOReturn status = request_status(tok);
			if (status != kIOReturnNotResponding) {
				IOLog("EHCI: address %u endpoint 0x%x: a request failed, status 0x%02x\n", p->slot, p->ep.address,
				    tok & 0xff);
			}
			requestEnd(p, b, moved, status);
			for (uint32_t other = 0; other < p->count; other++) {
				if (p->busy & (1U << other)) {
					requestEnd(p, other, 0, kIOReturnAborted);
				}
			}
			return;
		}
		/* After a short packet the controller has gone past the rest. */
		for (i++; i < n; i++) {
			p->tds[(p->head + i) % p->ntds].token = 0;
		}
		p->head = (p->head + n) % p->ntds;
		requestEnd(p, b, moved, kIOReturnSuccess);
	}
}

/*
 * The requests written anew without those in cancelling. The oldest one goes
 * on where it stands, which the queue head's token says for the descriptor
 * that is active in it. The queue head is not in the schedule, and no request
 * is there that has ended.
 */
void
EHCIController::repackRequests(struct EHCIPipe *p)
{
	uint32_t first = p->owner[p->head], left = p->lengths[first] - p->done[first];
	for (uint32_t i = 0; i < p->parts[first]; i++) {
		uint32_t at = (p->head + i) % p->ntds, tok = p->tds[at].token;
		if (tok & TD_ACTIVE) {
			tok = p->qh->hw->token;
			if (!(tok & TD_ACTIVE) || (p->qh->hw->current & ~0x1fU) != p->tdsPhys + at * sizeof(struct QTD)) {
				break;
			}
			p->done[first] += td_moved(tok, part_bytes(left, i));
			break;
		}
		p->done[first] += part_bytes(left, i);
	}
	uint8_t order[REQUEST_BUFFERS_MAX];
	uint32_t n = 0;
	for (uint32_t at = p->head; at != p->tail;) {
		uint32_t b = p->owner[at];
		if (!(p->cancelling & (1U << b))) {
			order[n++] = (uint8_t)b;
		}
		at = (at + p->parts[b]) % p->ntds;
	}
	emptyRing(p, TD_TOGGLE);
	for (uint32_t i = 0; i < n; i++) {
		putRequest(p, order[i]);
	}
}

struct EHCIRequestArgs {
	uint32_t slot, generation, index, buffer, length;
	const uint8_t *setup;
	bool zeroPacket;
};

IOReturn
EHCIController::gatedRequest(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIRequestArgs *a = (struct EHCIRequestArgs *)args;
	if (!self->current(a->slot, a->generation)) {
		return kIOReturnNoDevice;
	}
	struct EHCIPipe *p = self->devices[a->slot].pipes[a->index];
	if (p == NULL || p->requestAction == NULL) {
		return kIOReturnNotFound;
	}
	if (a->buffer >= p->count || a->length > p->size) {
		return kIOReturnBadArgument;
	}
	if (p->halted) {
		return kIOReturnNotResponding;
	}
	uint32_t bit = 1U << a->buffer;
	if (p->busy & bit) {
		return kIOReturnBusy;
	}
	bool zero = a->zeroPacket && !p->in && a->length > 0 && a->length % (p->ep.maxPacket & 0x7ffU) == 0;
	p->busy |= bit;
	p->zero = zero ? p->zero | bit : p->zero & ~bit;
	p->lengths[a->buffer] = a->length;
	p->done[a->buffer] = 0;
	self->putRequest(p, a->buffer);
	return kIOReturnSuccess;
}

IOReturn
EHCIController::gatedCancel(OSObject *owner, void *pipe, void *buffers, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	struct EHCIPipe *p = (struct EHCIPipe *)pipe;
	p->cancelling = p->busy & (uint32_t)(uintptr_t)buffers;
	((EHCIController *)owner)->processRequests(p);
	return p->cancelling != 0 ? kIOReturnSuccess : kIOReturnNotFound;
}

/*
 * The queue head has left the schedule, and goes back without the requests in
 * cancelling. A buffer whose request ended by itself may have a new one,
 * which stays.
 */
IOReturn
EHCIController::gatedCancelled(OSObject *owner, void *pipe, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIPipe *p = (struct EHCIPipe *)pipe;
	self->processRequests(p);
	uint32_t which = p->cancelling;
	if (which != 0) {
		self->repackRequests(p);
	}
	self->linkQH(p->qh);
	for (uint32_t b = 0; b < p->count; b++) {
		if (which & (1U << b)) {
			self->requestEnd(p, b, p->done[b], kIOReturnAborted);
		}
	}
	return kIOReturnSuccess;
}

IOReturn
EHCIController::gatedHalt(OSObject *owner, void *pipe, void *arg1, void *arg2, void *arg3)
{
	(void)owner;
	(void)arg1;
	(void)arg2;
	(void)arg3;
	struct EHCIPipe *p = (struct EHCIPipe *)pipe;
	if (p->busy != 0) {
		return kIOReturnBusy;
	}
	p->halted = true;
	return kIOReturnSuccess;
}

/* The queue head has left the schedule, and goes back with a data toggle of zero. */
IOReturn
EHCIController::gatedReset(OSObject *owner, void *pipe, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIPipe *p = (struct EHCIPipe *)pipe;
	self->emptyRing(p, 0);
	self->linkQH(p->qh);
	p->halted = false;
	return kIOReturnSuccess;
}

#pragma mark Requests on endpoint 0

void
EHCIController::freeControl(struct EHCIControl *c)
{
	if (c == NULL) {
		return;
	}
	freeDMA((void *)(uintptr_t)c->tds, c->tdsPhys, CONTROL_BYTES);
	OSSafeReleaseNULL(c->mem);
	IOFreeType(c, struct EHCIControl);
}

/* In the gate. */
void
EHCIController::setControlBusy(struct EHCIControl *c, bool busy)
{
	IOLockLock(waitLock);
	c->busy = busy;
	IOLockWakeup(waitLock, &waitEvents, false);
	IOLockUnlock(waitLock);
}

void
EHCIController::controlEnd(struct EHCIControl *c, IOReturn status)
{
	setControlBusy(c, false);
	c->action(c->target, 0, 0, c->moved, status);
}

/* A device's request on endpoint 0, if it has ended. moved is what is known until then. In the gate. */
void
EHCIController::processControl(uint32_t slot)
{
	struct EHCIControl *c = devices[slot].control;
	if (c == NULL || !c->busy) {
		return;
	}
	uint32_t moved = 0, tok = c->tds[0].token;
	for (uint32_t i = 0; i < c->parts && !(tok & (TD_HALTED | TD_ACTIVE)); i++) {
		tok = c->tds[1 + i].token;
		if ((tok & TD_HALTED) || !(tok & TD_ACTIVE)) {
			moved += td_moved(tok, part_bytes(c->length, i));
		}
		if (TD_BYTES(tok) != 0) {
			break;
		}
	}
	c->moved = moved;
	if (!(tok & (TD_HALTED | TD_ACTIVE))) {
		tok = c->tds[1 + c->parts].token;
	}
	__builtin_arm_dmb(0xf);
	if (tok & TD_HALTED) {
		c->halted = true;
		controlEnd(c, request_status(tok));
	} else if (!(tok & TD_ACTIVE)) {
		controlEnd(c, kIOReturnSuccess);
	}
}

/* A queue head of an endpoint 0 back into the schedule, with nothing to do and no halt. */
void
EHCIController::emptyControl(struct EHCIQH *qh)
{
	qh->hw->next = LINK_T;
	qh->hw->alt = LINK_T;
	qh->hw->token = 0;
	__builtin_arm_dmb(0xf);
	linkQH(qh);
}

/* Endpoint 0 without its halt, before its next use. No request is on it. False once the controller has stopped working. */
bool
EHCIController::restartControlLocked(uint32_t slot)
{
	struct EHCIDevice *d = &devices[slot];
	if (d->control == NULL || !d->control->halted) {
		return true;
	}
	if (!withdrawQH(d->ep0)) {
		return false;
	}
	emptyControl(d->ep0);
	d->control->halted = false;
	return true;
}

IOReturn
EHCIController::gatedControl(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIRequestArgs *a = (struct EHCIRequestArgs *)args;
	struct EHCIDevice *d = &self->devices[a->slot];
	struct EHCIControl *c = d->control;
	bool in = (a->setup[0] & 0x80) != 0;
	volatile uint8_t *setup = (volatile uint8_t *)&c->tds[CONTROL_TDS];
	for (int i = 0; i < 8; i++) {
		setup[i] = a->setup[i];
	}
	c->length = a->length;
	c->moved = 0;
	c->parts = (a->length + CHUNK - 1) / CHUNK;
	uint32_t last = 1 + c->parts, status = c->tdsPhys + last * (uint32_t)sizeof(struct QTD);
	for (uint32_t i = last + 1; i-- > 0;) {
		volatile struct QTD *td = &c->tds[i];
		bool data = i > 0 && i < last;
		td->token = 0;
		td->next = i == last ? LINK_T : c->tdsPhys + (i + 1) * (uint32_t)sizeof(struct QTD);
		td->alt = data ? status : LINK_T;
		td_buffers(td, i == 0 ? c->tdsPhys + CONTROL_TDS * (uint32_t)sizeof(struct QTD) :
		    c->bufferPhys + (data ? (i - 1) * CHUNK : 0));
		__builtin_arm_dmb(0xf);
		td->token = i == 0 ? td_token(TD_PID_SETUP, 8, 0) :
		    data ? td_token(in ? TD_PID_IN : TD_PID_OUT, part_bytes(a->length, i - 1), 1) :
		    td_token(in && a->length > 0 ? TD_PID_OUT : TD_PID_IN, 0, 1);
	}
	self->setControlBusy(c, true);
	qh_start(d->ep0->hw, c->tdsPhys);
	return kIOReturnSuccess;
}

/*
 * Whether a device's endpoint 0 has a request. In the gate no action is
 * running, so one that has cleared busy has also returned.
 */
IOReturn
EHCIController::gatedControlBusy(OSObject *owner, void *slotArg, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	self->processControl(slot);
	return self->devices[slot].control->busy ? kIOReturnBusy : kIOReturnSuccess;
}

/* As gatedCancelled. */
IOReturn
EHCIController::gatedControlCancelled(OSObject *owner, void *slotArg, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	struct EHCIQH *qh = self->devices[slot].ep0;
	struct EHCIControl *c = self->devices[slot].control;
	self->processControl(slot);
	uint32_t at = (qh->hw->current & ~0x1fU) - c->tdsPhys, tok = qh->hw->token;
	if (c->busy && (tok & TD_ACTIVE) && at >= sizeof(struct QTD) && at <= c->parts * sizeof(struct QTD)) {
		c->moved += td_moved(tok, part_bytes(c->length, at / (uint32_t)sizeof(struct QTD) - 1));
	}
	self->emptyControl(qh);
	c->halted = false;
	if (c->busy) {
		self->controlEnd(c, kIOReturnAborted);
	}
	return kIOReturnSuccess;
}

/* The request on endpoint 0 ended, and its action called. */
IOReturn
EHCIController::cancelControlLocked(uint32_t slot)
{
	void *arg = (void *)(uintptr_t)slot;
	if (workLoop->runAction(&EHCIController::gatedControlBusy, this, arg) == kIOReturnSuccess) {
		return kIOReturnSuccess;
	}
	return withdrawQH(devices[slot].ep0) ? workLoop->runAction(&EHCIController::gatedControlCancelled, this, arg) :
	           kIOReturnNoDevice;
}

IOReturn
EHCIController::gatedControlSilence(OSObject *owner, void *control, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	((EHCIController *)owner)->setControlBusy((struct EHCIControl *)control, false);
	return kIOReturnSuccess;
}

/* A device's control pipe, and in out the one before, which is silent from then on. */
IOReturn
EHCIController::gatedControlSet(OSObject *owner, void *slotArg, void *control, void *out, void *arg3)
{
	(void)arg3;
	EHCIController *self = (EHCIController *)owner;
	struct EHCIDevice *d = &self->devices[(uint32_t)(uintptr_t)slotArg];
	IOLockLock(self->waitLock);
	*(struct EHCIControl **)out = d->control;
	d->control = (struct EHCIControl *)control;
	IOLockWakeup(self->waitLock, &self->waitEvents, false);
	IOLockUnlock(self->waitLock);
	return kIOReturnSuccess;
}

/*
 * Endpoint 0 for the kernel's own use: a program's request on it has up to
 * 2 s to end, in which others get the lock, and is then cancelled. False if
 * the device has gone or the controller has stopped working.
 */
bool
EHCIController::takeControlLocked(uint32_t slot)
{
	struct EHCIDevice *d = &devices[slot];
	if (d->control == NULL) {
		return true;
	}
	uint32_t generation = d->generation;
	uint64_t deadline;
	clock_interval_to_deadline(CTL_TIMEOUT_MS, kMillisecondScale, &deadline);
	bool late = false;
	for (;;) {
		bool waited = false;
		IOLockLock(waitLock);
		while (!late && d->generation == generation && !d->gone && !dead && !stopping && d->control != NULL &&
		    d->control->busy) {
			if (!waited) {
				IOLockUnlock(lock);
				waited = true;
			}
			late = IOLockSleepDeadline(waitLock, &waitEvents, deadline, THREAD_UNINT) == THREAD_TIMED_OUT;
		}
		IOLockUnlock(waitLock);
		if (!waited) {
			break;
		}
		lockForDriver();
		if (!current(slot, generation)) {
			return false;
		}
	}
	return d->control == NULL || (cancelControlLocked(slot) == kIOReturnSuccess && restartControlLocked(slot));
}

#pragma mark Requests of PIEUSBDevice

IOReturn
EHCIController::openRequests(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
    OSObject *target, PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	bool control = (ep->address & 0xf) == 0;
	if (action == NULL || buffers == NULL || count < 1 || count > REQUEST_BUFFERS_MAX || size < 64 ||
	    size > REQUEST_SIZE_MAX || (size & (size - 1)) != 0 || size * count > REQUEST_BYTES_MAX ||
	    (control && (ep->address != 0 || count != 1 || size > REQUEST_CONTROL_MAX))) {
		return kIOReturnBadArgument;
	}
	if (!control && (ep->attributes & 3) == 3) {
		return kIOReturnUnsupported;
	}
	uint32_t mps = ep->maxPacket & 0x7ff;
	if (!control && ((ep->attributes & 3) != 2 || mps == 0 || CHUNK % mps != 0)) {
		return kIOReturnBadArgument;
	}
	/* Before the lock is taken: a disk of this controller may have to make room for it. */
	uint32_t bytes = (uint32_t)round_page_32(size * count);
	IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut |
	    kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache | kIOMemoryKernelUserShared, bytes, 0x7fff0000ULL);
	if (mem == NULL) {
		return kIOReturnNoMemory;
	}
	mem->performOperation(kIOMemoryIncoherentIOFlush, 0, bytes);
	uint64_t bus = 0;
	if (!RPiDMAAddress(nub, mem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &bus) ||
	    bus + bytes > (1ULL << 32)) {
		mem->release();
		return kIOReturnNoMemory;
	}
	struct EHCIDevice *d = &devices[slot];
	if (control) {
		struct EHCIControl *c = IOMallocType(struct EHCIControl), *before = NULL;
		c->mem = mem;
		c->bufferPhys = (uint32_t)bus;
		c->size = size;
		c->target = target;
		c->action = action;
		c->tds = (volatile struct QTD *)allocDMA(CONTROL_BYTES, sizeof(struct QTD), &c->tdsPhys);
		IOLockLock(lock);
		IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : c->tds == NULL ? kIOReturnNoMemory :
		    d->control != NULL ? kIOReturnBusy : kIOReturnSuccess;
		if (ret == kIOReturnSuccess) {
			mem->retain();
			*buffers = mem;
			workLoop->runAction(&EHCIController::gatedControlSet, this, (void *)(uintptr_t)slot, c, &before);
		}
		unlockProgram();
		if (ret != kIOReturnSuccess) {
			freeControl(c);
		}
		return ret;
	}
	struct EHCIPipe *p = IOMallocType(struct EHCIPipe), *old = NULL;
	p->ep = *ep;
	p->slot = slot;
	p->generation = generation;
	p->index = pipe_index(ep->address);
	p->in = (ep->address & 0x80) != 0;
	p->queue = true;
	p->size = size;
	p->count = count;
	p->target = target;
	p->requestAction = action;
	p->mem = mem;
	p->buffersPhys = (uint32_t)bus;
	p->ntds = REQUEST_TDS;
	p->tds = (volatile struct QTD *)allocDMA(p->ntds * sizeof(struct QTD), 64, &p->tdsPhys);
	p->qh = newQH((uint8_t)slot, ep->address & 0xf, (uint16_t)mps, false);
	if (p->tds == NULL || p->qh == NULL) {
		freePipe(p);
		return kIOReturnNoMemory;
	}
	for (uint32_t i = 0; i < p->ntds; i++) {
		p->tds[i].next = p->tdsPhys + (i + 1) % p->ntds * (uint32_t)sizeof(struct QTD);
	}
	emptyRing(p, 0);
	IOLockLock(lock);
	IOReturn ret = kIOReturnNoDevice;
	if (current(slot, generation)) {
		/* One without a queue was left by a driver that did not stay: whoever opens requests holds the interface. */
		old = d->pipes[p->index];
		ret = old != NULL && old->queue ? kIOReturnBusy : withdrawQH(old != NULL ? old->qh : NULL) ? kIOReturnSuccess :
		    kIOReturnNoDevice;
	}
	if (ret == kIOReturnSuccess) {
		mem->retain();
		*buffers = mem;
		workLoop->runAction(&EHCIController::gatedQueueAdd, this, p);
		linkQH(p->qh);
	}
	unlockProgram();
	freePipe(ret == kIOReturnSuccess ? old : p);
	return ret;
}

IOReturn
EHCIController::request(uint32_t slot, uint8_t endpointAddress, uint32_t buffer, uint32_t length,
    const uint8_t *setup, bool zeroPacket, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	struct EHCIRequestArgs a = { slot, generation, pipe_index(endpointAddress), buffer, length, setup, zeroPacket };
	if ((endpointAddress & 0xf) != 0) {
		return setup != NULL ? kIOReturnBadArgument : workLoop->runAction(&EHCIController::gatedRequest, this, &a);
	}
	if (setup == NULL || buffer != 0 || OSReadLittleInt16(setup, 6) != length) {
		return kIOReturnBadArgument;
	}
	IOLockLock(lock);
	struct EHCIControl *c = devices[slot].control;
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : c == NULL ? kIOReturnNotFound :
	    length > c->size ? kIOReturnBadArgument :
	    workLoop->runAction(&EHCIController::gatedControlBusy, this, (void *)(uintptr_t)slot);
	if (ret == kIOReturnSuccess) {
		ret = restartControlLocked(slot) ? workLoop->runAction(&EHCIController::gatedControl, this, &a) :
		    kIOReturnNoDevice;
	}
	unlockProgram();
	return ret;
}

IOReturn
EHCIController::cancelRequests(uint32_t slot, uint8_t endpointAddress, uint32_t buffers, uint32_t generation)
{
	IOLockLock(lock);
	IOReturn ret = kIOReturnNoDevice;
	if (current(slot, generation)) {
		struct EHCIPipe *p = devices[slot].pipes[pipe_index(endpointAddress)];
		if ((endpointAddress & 0xf) == 0) {
			ret = devices[slot].control == NULL ? kIOReturnNotFound : (buffers & 1) == 0 ? kIOReturnSuccess :
			    cancelControlLocked(slot);
		} else if (p == NULL || p->requestAction == NULL) {
			ret = kIOReturnNotFound;
		} else if (workLoop->runAction(&EHCIController::gatedCancel, this, p, (void *)(uintptr_t)buffers) !=
		    kIOReturnSuccess) {
			ret = kIOReturnSuccess;
		} else if (withdrawQH(p->qh)) {
			ret = workLoop->runAction(&EHCIController::gatedCancelled, this, p);
		}
	}
	unlockProgram();
	return ret;
}

IOReturn
EHCIController::resetRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	IOLockLock(lock);
	IOReturn ret = kIOReturnNoDevice;
	if (current(slot, generation)) {
		struct EHCIPipe *p = devices[slot].pipes[pipe_index(endpointAddress)];
		if ((endpointAddress & 0xf) == 0) {
			ret = devices[slot].control == NULL ? kIOReturnNotFound :
			    workLoop->runAction(&EHCIController::gatedControlBusy, this, (void *)(uintptr_t)slot);
		} else {
			ret = p == NULL || p->requestAction == NULL ? kIOReturnNotFound :
			    workLoop->runAction(&EHCIController::gatedHalt, this, p);
			if (ret == kIOReturnSuccess) {
				ret = withdrawQH(p->qh) ? workLoop->runAction(&EHCIController::gatedReset, this, p) :
				    kIOReturnNoDevice;
			}
		}
	}
	unlockProgram();
	return ret;
}

IOReturn
EHCIController::closeRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	if ((endpointAddress & 0xf) != 0) {
		return stopQueue(slot, endpointAddress, generation);
	}
	if (slot == 0 || slot >= MAX_DEVICES) {
		return kIOReturnNoDevice;
	}
	IOLockLock(lock);
	struct EHCIDevice *d = &devices[slot];
	struct EHCIControl *c = d->used && d->generation == generation ? d->control : NULL;
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : c == NULL ? kIOReturnNotFound :
	    cancelControlLocked(slot);
	if (ret == kIOReturnSuccess && !restartControlLocked(slot)) {
		ret = kIOReturnNoDevice;
	}
	if (ret == kIOReturnSuccess) {
		workLoop->runAction(&EHCIController::gatedControlSet, this, (void *)(uintptr_t)slot, NULL, &c);
		freeControl(c);
	} else if (c != NULL) {
		/* The controller may still use the buffer, which is freed with the device. */
		workLoop->runAction(&EHCIController::gatedControlSilence, this, c);
	}
	unlockProgram();
	return ret;
}

IOReturn
EHCIController::resetDevice(uint32_t slot, uint32_t generation)
{
	/* The port thread takes a device away under the lock, so this one stays until then. */
	IOLockLock(lock);
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : devices[slot].isHub ? kIOReturnUnsupported :
	    holdHub != 0 || holdPort != 0 ? kIOReturnNotResponding : kIOReturnSuccess;
	if (ret == kIOReturnSuccess) {
		devices[slot].renew = true;
	}
	unlockProgram();
	if (ret == kIOReturnSuccess) {
		IOLockLock(portLock);
		portsChanged = true;
		IOLockWakeup(portLock, &portsChanged, true);
		IOLockUnlock(portLock);
	}
	return ret;
}

#pragma mark Interrupts

void
EHCIController::interruptOccurred(IOInterruptEventSource *src, int count)
{
	(void)src;
	(void)count;
	uint32_t sts = r32(op, OP_USBSTS);
	uint32_t ack = sts & (STS_INT | STS_ERR | STS_PCD | STS_HSE);
	if (ack == 0) {
		return;
	}
	if (sts & STS_HSE) {
		controllerDied("host system error", sts);
		__builtin_arm_dmb(0xf);
	}
	w32(op, OP_USBSTS, ack);
	if (sts & STS_PCD) {
		IOLockLock(portLock);
		portsChanged = true;
		IOLockWakeup(portLock, &portsChanged, true);
		IOLockUnlock(portLock);
	}
	if (sts & (STS_INT | STS_ERR)) {
		__builtin_arm_dmb(0xf);
		for (struct EHCIPipe *p = activeQueues; p != NULL; p = p->nextActive) {
			if (p->requestAction != NULL) {
				processRequests(p);
			} else {
				processQueue(p);
			}
		}
		for (uint32_t slot = 1; slot < MAX_DEVICES; slot++) {
			processControl(slot);
		}
		IOLockLock(waitLock);
		waitEvents++;
		IOLockWakeup(waitLock, &waitEvents, false);
		IOLockUnlock(waitLock);
	}
}

#pragma mark Enumeration

enum {
	HUB_PORT_CONNECTION = 1U << 0, HUB_PORT_ENABLE = 1U << 1, HUB_PORT_HIGH_SPEED = 1U << 10,
	HUB_C_PORT_CONNECTION = 1U << 0, HUB_C_PORT_RESET = 1U << 4,
	FEAT_PORT_ENABLE = 1, FEAT_PORT_RESET = 4, FEAT_PORT_POWER = 8, FEAT_C_PORT_CONNECTION = 16,
	FEAT_C_PORT_ENABLE = 17, FEAT_C_PORT_RESET = 20,
};

IOReturn
EHCIController::controlReadExact(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
    uint16_t wIndex, uint16_t wLength, void *data)
{
	uint32_t got = 0;
	IOReturn ret = controlTransfer(slot, bmRequestType, bRequest, wValue, wIndex, wLength, data, &got);
	return ret == kIOReturnSuccess && got != wLength ? kIOReturnUnderrun : ret;
}

static uint32_t
valid_descriptors(const uint8_t *cfg, uint32_t length)
{
	uint32_t off = 0;
	while (off + 2 <= length && cfg[off] >= 2 && cfg[off] <= length - off) {
		off += cfg[off];
	}
	return off;
}

/*
 * A new high-speed device at address 0: its address is its slot. The
 * first configuration is set without a look at its power budget. Each
 * descriptor is read in full, with its type and length checked, and the
 * configuration is used up to its first broken descriptor. 0 if the
 * device was not attached: its port is then disabled by the caller.
 */
uint32_t
EHCIController::attachDevice(uint8_t rootPort, uint32_t route, uint8_t depth)
{
	uint32_t slot = 0;
	for (uint32_t s = 1; s < MAX_DEVICES; s++) {
		if (!devices[s].used) {
			slot = s;
			break;
		}
	}
	if (slot == 0) {
		IOLog("EHCI: no free device slot\n");
		return 0;
	}
	uint8_t dev[18];
	if (controlReadExact(0, 0x80, 6, 0x0100, 0, 8, dev) != kIOReturnSuccess || dev[0] < 18 || dev[1] != 1) {
		IOLog("EHCI: port %u depth %u: no device descriptor\n", rootPort, depth);
		return 0;
	}
	uint16_t mps0 = dev[7] == 8 || dev[7] == 16 || dev[7] == 32 || dev[7] == 64 ? dev[7] : 64;
	if (controlTransfer(0, 0x00, 5, (uint16_t)slot, 0, 0, NULL, NULL) != kIOReturnSuccess) {
		IOLog("EHCI: port %u depth %u: no address\n", rootPort, depth);
		return 0;
	}
	IOSleep(10);

	struct EHCIDevice *d = &devices[slot];
	lockForDriver();
	bzero(d, sizeof(*d));
	if (++nextGeneration == 0) {
		nextGeneration = 1;
	}
	d->generation = nextGeneration;
	d->address = (uint8_t)slot;
	d->port = rootPort;
	d->route = route;
	d->depth = depth;
	d->ctl = (volatile struct QTD *)allocDMA(3 * sizeof(struct QTD), 64, &d->ctlPhys);
	d->setup = (uint8_t *)allocDMA(64, 64, &d->setupPhys);
	d->buf = (uint8_t *)allocDMA(4096, 4096, &d->bufPhys);
	d->ep0 = newQH(d->address, 0, mps0, true);
	bool ok = d->ctl != NULL && d->setup != NULL && d->buf != NULL && d->ep0 != NULL;
	if (ok) {
		linkQH(d->ep0);
		d->used = true;
	}
	IOLockUnlock(lock);
	if (!ok) {
		IOLog("EHCI: out of DMA memory\n");
		freeDMA((void *)(uintptr_t)d->ctl, d->ctlPhys, 3 * sizeof(struct QTD));
		freeDMA(d->setup, d->setupPhys, 64);
		freeDMA(d->buf, d->bufPhys, 4096);
		freeQH(d->ep0);
		bzero(d, sizeof(*d));
		return 0;
	}

	uint8_t cfgHead[9];
	uint16_t total = 0;
	if (controlReadExact(slot, 0x80, 6, 0x0100, 0, 18, dev) == kIOReturnSuccess && dev[0] >= 18 && dev[1] == 1 &&
	    controlReadExact(slot, 0x80, 6, 0x0200, 0, 9, cfgHead) == kIOReturnSuccess && cfgHead[0] >= 9 &&
	    cfgHead[1] == 2) {
		total = OSReadLittleInt16(cfgHead, 2);
	}
	if (total > 4096) {
		IOLog("EHCI: address %u: configuration of %u bytes is longer than 4096\n", slot, total);
		detachDevice(slot);
		return 0;
	}
	if (total < 9) {
		IOLog("EHCI: address %u: descriptors unreadable\n", slot);
		detachDevice(slot);
		return 0;
	}
	uint8_t *cfg = (uint8_t *)IOMallocZeroData(total);
	if (cfg == NULL) {
		detachDevice(slot);
		return 0;
	}
	uint32_t length = 0;
	if (controlReadExact(slot, 0x80, 6, 0x0200, 0, total, cfg) == kIOReturnSuccess && cfg[0] >= 9 && cfg[1] == 2) {
		length = valid_descriptors(cfg, total);
	}
	bool configured = false;
	if (length < 9) {
		IOLog("EHCI: address %u: configuration unreadable\n", slot);
	} else if (controlTransfer(slot, 0x00, 9, cfg[5], 0, 0, NULL, NULL) == kIOReturnSuccess) {
		configured = true;
#if !defined(ARM64_BOARD_CONFIG_H700)
		IOLog("EHCI: port %u depth %u: %04x:%04x, class %02x, high speed, address %u\n", rootPort, depth,
		    OSReadLittleInt16(dev, 8), OSReadLittleInt16(dev, 10), dev[4], slot);
#endif
		if (dev[4] == 9) {
			setupHub(slot);
		}
		publishInterfaces(slot, d->generation, rootPort, d->route, SPEED_HIGH, dev, cfg, length);
	} else {
		IOLog("EHCI: address %u: configuration not set\n", slot);
	}
	IOFreeData(cfg, total);
	if (!configured) {
		detachDevice(slot);
		return 0;
	}
	return slot;
}

void
EHCIController::detachDevice(uint32_t slot)
{
	if (slot == 0 || slot >= MAX_DEVICES || !devices[slot].used) {
		return;
	}
	struct EHCIDevice *d = &devices[slot];
	if (d->isHub) {
		for (uint8_t p = 1; p <= d->hubPorts; p++) {
			uint8_t child = d->hubChild[p];
			d->hubChild[p] = 0;
			if (child != 0 && child != 0xff) {
				detachDevice(child);
			}
		}
	}
	IOLockLock(waitLock);
	d->gone = true;
	waitEvents++;
	IOLockWakeup(waitLock, &waitEvents, false);
	IOLockUnlock(waitLock);

	struct EHCIPipe *pipes[32];
	struct EHCIControl *control = NULL;
	lockForDriver();
	workLoop->runAction(&EHCIController::gatedDeviceTake, this, (void *)(uintptr_t)slot, pipes);
	workLoop->runAction(&EHCIController::gatedControlSet, this, (void *)(uintptr_t)slot, NULL, &control);
	bool clean = pauseAsync();
	if (clean) {
		for (uint32_t i = 0; i < 32; i++) {
			if (pipes[i] != NULL) {
				unlinkEntry(pipes[i]->qh);
			}
		}
		unlinkEntry(d->ep0);
		clean = resumeAsync();
	}
	IOLockUnlock(lock);
	terminateInterfaces(slot, d->generation);
	for (uint32_t i = 0; i < 32 && clean; i++) {
		freePipe(pipes[i]);
	}
	if (clean) {
		freeControl(control);
		freeQH(d->ep0);
		freeDMA((void *)(uintptr_t)d->ctl, d->ctlPhys, 3 * sizeof(struct QTD));
		freeDMA(d->setup, d->setupPhys, 64);
		freeDMA(d->buf, d->bufPhys, 4096);
	}
	lockForDriver();
	bzero(d, sizeof(*d));
	IOLockUnlock(lock);
	if (holdHub == slot) {
		holdHub = 0;
#if !defined(ARM64_BOARD_CONFIG_H700)
		IOLog("EHCI: address %u: gone; enumeration resumes\n", slot);
#endif
	}
}

void
EHCIController::setupHub(uint32_t slot)
{
	struct EHCIDevice *d = &devices[slot];
	uint8_t desc[9];
	if (controlReadExact(slot, 0xa0, 6, 0x2900, 0, sizeof(desc), desc) != kIOReturnSuccess || desc[0] < sizeof(desc) ||
	    desc[1] != 0x29) {
		IOLog("EHCI: address %u: no hub descriptor\n", slot);
		return;
	}
	uint8_t ports = desc[2] < HUB_PORTS ? desc[2] : HUB_PORTS;
	uint32_t powerDelay = desc[5] * 2U;
	for (uint8_t p = 1; p <= ports; p++) {
		controlTransfer(slot, 0x23, 3, FEAT_PORT_POWER, p, 0, NULL, NULL);
	}
	IOSleep(powerDelay > 100 ? powerDelay : 100);
	d->hubPorts = ports;
	d->isHub = true;
#if !defined(ARM64_BOARD_CONFIG_H700)
	IOLog("EHCI: address %u: hub, %u ports, polled\n", slot, ports);
#endif
}

/*
 * A hub port disabled, as a status read after the request shows, whatever
 * the request returned; three tries.
 */
bool
EHCIController::disableHubPort(uint32_t slot, uint8_t port)
{
	for (int i = 0; i < 3; i++) {
		uint16_t status, change;
		controlTransfer(slot, 0x23, 1, FEAT_PORT_ENABLE, port, 0, NULL, NULL);
		if (hubPortStatus(slot, port, &status, &change) && !(status & HUB_PORT_ENABLE)) {
			return true;
		}
	}
	return false;
}

/* A hub port's status and change bits, from a GET_STATUS that returned all four bytes. */
bool
EHCIController::hubPortStatus(uint32_t slot, uint8_t port, uint16_t *status, uint16_t *change)
{
	uint8_t st[4];
	if (controlReadExact(slot, 0xa3, 0, 0, port, 4, st) != kIOReturnSuccess) {
		return false;
	}
	*status = OSReadLittleInt16(st, 0);
	*change = OSReadLittleInt16(st, 2);
	return true;
}

void
EHCIController::scanHub(uint32_t slot)
{
	struct EHCIDevice *d = &devices[slot];
	for (uint8_t p = 1; p <= d->hubPorts; p++) {
		uint16_t status, change;
		if (!hubPortStatus(slot, p, &status, &change)) {
			continue;
		}
		if (change & HUB_C_PORT_CONNECTION) {
			controlTransfer(slot, 0x23, 1, FEAT_C_PORT_CONNECTION, p, 0, NULL, NULL);
		}
		bool renew = holdHub == 0 && holdPort == 0 && d->hubChild[p] != 0 && d->hubChild[p] != 0xff &&
		    devices[d->hubChild[p]].renew;
		if (d->hubChild[p] != 0 && (!(status & HUB_PORT_CONNECTION) || (change & HUB_C_PORT_CONNECTION) || renew)) {
			uint8_t child = d->hubChild[p];
			d->hubChild[p] = 0;
			if (child != 0xff) {
#if !defined(ARM64_BOARD_CONFIG_H700)
				IOLog("EHCI: address %u port %u: %s\n", slot, p, renew ? "reset" : "disconnected");
#endif
				detachDevice(child);
			}
		}
		if (!(status & HUB_PORT_CONNECTION) || d->hubChild[p] != 0 || d->depth >= 5 || holdHub != 0 ||
		    holdPort != 0) {
			continue;
		}
		IOSleep(100);
		bool answer;
		for (int tries = 1;; tries++) {
			controlTransfer(slot, 0x23, 3, FEAT_PORT_RESET, p, 0, NULL, NULL);
			for (int i = 0; i < 50; i++) {
				IOSleep(10);
				if (hubPortStatus(slot, p, &status, &change) && (change & HUB_C_PORT_RESET)) {
					break;
				}
			}
			controlTransfer(slot, 0x23, 1, FEAT_C_PORT_RESET, p, 0, NULL, NULL);
			controlTransfer(slot, 0x23, 1, FEAT_C_PORT_ENABLE, p, 0, NULL, NULL);
			IOSleep(10);
			answer = hubPortStatus(slot, p, &status, &change);
			/* A device that was there before does not stay away because of one reset. */
			if (!renew || !answer || (status & HUB_PORT_ENABLE) || !(status & HUB_PORT_CONNECTION) ||
			    tries == PORT_RESETS) {
				break;
			}
			IOSleep(PORT_RESET_PAUSE_MS);
		}
		uint32_t child = 0;
		if (!answer || !(status & HUB_PORT_ENABLE)) {
			IOLog("EHCI: address %u port %u: not enabled after reset\n", slot, p);
		} else if (!(status & HUB_PORT_HIGH_SPEED)) {
			IOLog("EHCI: address %u port %u: a full- or low-speed device; not supported\n", slot, p);
		} else {
			child = attachDevice(d->port, d->route | (uint32_t)(p < 15 ? p : 15) << (4 * d->depth),
			    (uint8_t)(d->depth + 1));
		}
		if (child == 0 && !disableHubPort(slot, p)) {
			IOLog("EHCI: address %u port %u: still enabled; nothing is enumerated until the hub goes\n", slot, p);
			holdHub = slot;
		}
		d->hubChild[p] = child != 0 ? (uint8_t)child : 0xff;
	}
}

/*
 * A root port's device, 100 ms after it connected, and after its reset: a
 * high-speed one stays, a full- or low-speed one goes to the companion
 * controller. The port's change bits are cleared before the reset, so a
 * later one is a new change. With renew it is a high-speed device that was
 * there before: its port is still enabled, and the reset has more tries.
 */
void
EHCIController::attachPort(uint32_t port, bool renew)
{
	uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
	if (holdHub != 0 || holdPort != 0) {
		return;
	}
	IOSleep(100);
	uint32_t ps = r32(sc, 0);
	if (!(ps & PORT_CCS)) {
		return;
	}
#if defined(ARM64_BOARD_CONFIG_H700)
	if (stopRequested() || (ps & (PORT_OC | PORT_OWNER))) {
		return;
	}
#endif
	if (ps & (PORT_CSC | PORT_PEC)) {
		w32(sc, 0, (ps & ~PORT_W1C) | (ps & (PORT_CSC | PORT_PEC)));
	}
	if (!renew && ((ps >> PORT_LINE_SHIFT) & 3) == PORT_LINE_K) {
#if !defined(ARM64_BOARD_CONFIG_H700)
		IOLog("EHCI: port %u: a low-speed device; left to the companion\n", port);
#endif
		w32(sc, 0, (ps & ~PORT_W1C) | PORT_OWNER);
		portDevice[port] = 0xffffffff;
		return;
	}
	for (int tries = 1;; tries++) {
		w32(sc, 0, (ps & ~(PORT_W1C | PORT_PE)) | PORT_RESET);
		IOSleep(50);
		w32(sc, 0, r32(sc, 0) & ~(PORT_W1C | PORT_RESET));
		for (int i = 0; i < 20 && (r32(sc, 0) & PORT_RESET); i++) {
			IOSleep(1);
		}
		IOSleep(10);
		ps = r32(sc, 0);
		if (!renew || (ps & PORT_PE) || tries == PORT_RESETS) {
			break;
		}
		IOSleep(PORT_RESET_PAUSE_MS);
		ps = r32(sc, 0);
		if (!(ps & PORT_CCS) || (ps & PORT_CSC)) {
			return;
		}
	}
#if defined(ARM64_BOARD_CONFIG_H700)
	if (stopRequested() || !(ps & PORT_CCS) || (ps & PORT_OC)) {
		return;
	}
	if (ps & PORT_RESET) {
		IOLog("H700: EHCI port %u reset timed out\n", port);
		portDevice[port] = 0xffffffff;
		return;
	}
#endif
	if (!(ps & PORT_PE)) {
#if !defined(ARM64_BOARD_CONFIG_H700)
		IOLog("EHCI: port %u: a full-speed device; left to the companion\n", port);
#endif
		w32(sc, 0, (ps & ~PORT_W1C) | PORT_OWNER);
		portDevice[port] = 0xffffffff;
		return;
	}
	uint32_t slot = attachDevice((uint8_t)port, 0, 0);
	if (slot == 0) {
		w32(sc, 0, r32(sc, 0) & ~(PORT_W1C | PORT_PE));
		for (int i = 0; i < 10 && (r32(sc, 0) & PORT_PE); i++) {
			IOSleep(1);
		}
		if (r32(sc, 0) & PORT_PE) {
#if defined(ARM64_BOARD_CONFIG_H700)
			IOLog("H700: EHCI port %u still enabled; held\n", port);
#else
			IOLog("EHCI: port %u: still enabled; nothing is enumerated until it is disconnected\n", port);
#endif
			holdPort = port;
		}
	}
	portDevice[port] = slot != 0 ? slot : 0xffffffff;
}

/*
 * The root ports: a disconnect, or a port the controller has disabled with
 * its device still connected, detaches the device, and a connected port
 * with none attaches one.
 */
void
EHCIController::scanPorts(void)
{
	for (uint32_t port = 1; port <= nPorts; port++) {
		uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
		uint32_t ps = r32(sc, 0);
#if defined(ARM64_BOARD_CONFIG_H700)
		bool overCurrent = (ps & PORT_OC) != 0;
		if ((overCurrent && !portOverCurrent[port]) || (ps & PORT_OCC)) {
			IOLog("H700: EHCI port %u over-current event\n", port);
		}
		portOverCurrent[port] = overCurrent;
		if (ps & PORT_W1C) {
			w32(sc, 0, ps);
		}
#else
		if (ps & (PORT_CSC | PORT_PEC)) {
			w32(sc, 0, (ps & ~PORT_W1C) | (ps & (PORT_CSC | PORT_PEC)));
		}
#endif
		bool attached = portDevice[port] != 0 && portDevice[port] != 0xffffffff;
		bool renew = holdHub == 0 && holdPort == 0 && attached && devices[portDevice[port]].renew &&
		    (ps & (PORT_CCS | PORT_CSC | PORT_PE)) == (PORT_CCS | PORT_PE);
		if (portDevice[port] != 0 && (!(ps & PORT_CCS) || (ps & PORT_CSC) || (attached && !(ps & PORT_PE)) || renew)) {
			if (attached) {
#if defined(ARM64_BOARD_CONFIG_H700)
				if (!renew && (ps & (PORT_CCS | PORT_CSC)) == PORT_CCS) { IOLog("H700: EHCI port %u disabled\n", port); }
#else
				IOLog("EHCI: port %u: %s\n", port, renew ? "reset" :
				    (ps & (PORT_CCS | PORT_CSC)) == PORT_CCS ? "disabled" : "disconnected");
#endif
				detachDevice(portDevice[port]);
			}
			portDevice[port] = 0;
			if (holdPort == port) {
				holdPort = 0;
#if !defined(ARM64_BOARD_CONFIG_H700)
				IOLog("EHCI: port %u: disconnected; enumeration resumes\n", port);
#endif
			}
		}
#if defined(ARM64_BOARD_CONFIG_H700)
		if (ps & PORT_OC) {
			continue;
		}
#endif
		if ((ps & PORT_CCS) && !(ps & PORT_OWNER) && portDevice[port] == 0) {
			attachPort(port, renew);
		}
	}
	for (uint32_t slot = 1; slot < MAX_DEVICES; slot++) {
		if (devices[slot].used && !devices[slot].gone && devices[slot].isHub) {
			scanHub(slot);
		}
	}
}

#pragma mark Controller

bool
EHCIController::platformStart(IOService *provider)
{
	(void)provider;
	return true;
}

/* True once stop has begun: platformStart then gives up. */
bool
EHCIController::stopRequested(void)
{
	IOLockLock(portLock);
	bool s = stopping;
	IOLockUnlock(portLock);
	return s;
}

/*
 * Run/Stop cleared, and true once the controller has halted, which it must
 * do within 16 micro-frames (EHCI 1.0 section 2.3.1): waited for up to
 * 20 ms.
 */
bool
EHCIController::haltController(void)
{
	w32(op, OP_USBCMD, r32(op, OP_USBCMD) & ~(CMD_RS | CMD_IAAD));
	for (int i = 0; i < 200; i++) {
		if (r32(op, OP_USBSTS) & STS_HCH) {
			return true;
		}
		IODelay(100);
	}
	return (r32(op, OP_USBSTS) & STS_HCH) != 0;
}

bool
EHCIController::resetController(void)
{
#if defined(ARM64_BOARD_CONFIG_H700)
	if (!haltController()) {
		return false;
	}
#else
	haltController();
#endif
	w32(op, OP_USBCMD, CMD_HCRESET);
	for (int i = 0; i < 250; i++) {
		if (!(r32(op, OP_USBCMD) & CMD_HCRESET)) {
			return true;
		}
		IOSleep(1);
	}
	return false;
}

bool
EHCIController::startController(void)
{
	uint32_t capWord = r32(cap, 0);
	uint32_t capLength = capWord & 0xff, version = capWord >> 16;
	if (capWord == 0xffffffff || capLength < 0x10 || version < 0x0095 || version > 0x0110) {
#if defined(ARM64_BOARD_CONFIG_H700)
		IOLog("H700: EHCI invalid capability %08x\n", capWord);
#else
		IOLog("EHCI: no EHCI at 0x%llx (capability register 0x%08x)\n", regsMap->getPhysicalAddress(), capWord);
#endif
		return false;
	}
	op = cap + capLength;
	uint32_t hcs = r32(cap, CAP_HCSPARAMS), hcc = r32(cap, CAP_HCCPARAMS);
	nPorts = hcs & 0xf;
#if defined(ARM64_BOARD_CONFIG_H700)
	if (nPorts == 0 || capLength + OP_PORTSC + 4 * nPorts > regsMap->getLength()) {
		IOLog("H700: EHCI refuses port register range\n");
		IOLog("H700: EHCI HCS %08x HCC %08x\n", hcs, hcc);
		op = 0;
		return false;
	}
#endif
	if (nPorts >= sizeof(portDevice) / sizeof(portDevice[0])) {
		nPorts = sizeof(portDevice) / sizeof(portDevice[0]) - 1;
	}
	portPower = (hcs & HCS_PPC) != 0;
	if (!resetController()) {
#if defined(ARM64_BOARD_CONFIG_H700)
		IOLog("H700: EHCI halt or reset timed out\n");
#else
		IOLog("EHCI: controller reset timed out\n");
#endif
		return false;
	}
	if (hcc & HCC_64BIT) {
		w32(op, OP_CTRLDSSEGMENT, 0);
	}
	w32(op, OP_USBINTR, 0);

	poolMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, POOL_SIZE, 0x7ffff000ULL);
	if (poolMem == NULL) {
		IOLog("EHCI: no DMA memory\n");
		return false;
	}
	poolMem->performOperation(kIOMemoryIncoherentIOFlush, 0, POOL_SIZE);
	poolMap = poolMem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
	uint64_t bus = 0;
	if (poolMap == NULL || !RPiDMAAddress(nub, poolMem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &bus) ||
	    bus + POOL_SIZE > (1ULL << 32)) {
		IOLog("EHCI: the controller cannot reach its DMA memory\n");
		return false;
	}
	pool = (uint8_t *)poolMap->getVirtualAddress();
	poolPhys = (uint32_t)bus;
	poolUsed = 0;

	asyncHead = IOMallocType(struct EHCIQH);
	asyncHead->hw = (volatile struct QHW *)allocDMA(sizeof(struct QHW), QH_ALIGN, &asyncHead->phys);
	struct EHCIDevice *d0 = &devices[0];
	d0->ctl = (volatile struct QTD *)allocDMA(3 * sizeof(struct QTD), 64, &d0->ctlPhys);
	d0->setup = (uint8_t *)allocDMA(64, 64, &d0->setupPhys);
	d0->buf = (uint8_t *)allocDMA(4096, 4096, &d0->bufPhys);
	d0->ep0 = newQH(0, 0, 64, true);
	if (asyncHead->hw == NULL || d0->ctl == NULL || d0->setup == NULL || d0->buf == NULL || d0->ep0 == NULL) {
		return false;
	}
	asyncHead->hw->link = asyncHead->phys | LINK_QH;
	asyncHead->hw->endpoint = QH_HEAD | QH_EPS_HIGH | 64U << 16;
	asyncHead->hw->caps = QH_MULT1;
	asyncHead->hw->next = LINK_T;
	asyncHead->hw->alt = LINK_T;
	asyncHead->hw->token = TD_HALTED;
	asyncHead->linked = true;
	__builtin_arm_dmb(0xf);
	linkQH(d0->ep0);
	d0->used = true;
	w32(op, OP_ASYNCLISTADDR, asyncHead->phys);

	workLoop = IOWorkLoop::workLoop();
	intSource = IOInterruptEventSource::interruptEventSource(this,
	    OSMemberFunctionCast(IOInterruptEventAction, this, &EHCIController::interruptOccurred), nub, 0);
	if (workLoop == NULL || intSource == NULL || workLoop->addEventSource(intSource) != kIOReturnSuccess) {
		IOLog("EHCI: no interrupt\n");
		return false;
	}
	intSource->enable();

	IOLockLock(lock);
	IOLockLock(portLock);
	bool cancelled = stopping;
	if (!cancelled) {
		w32(op, OP_USBCMD, 1U << CMD_ITC_SHIFT | CMD_ASE | CMD_RS);
	}
	IOLockUnlock(portLock);
	IOLockUnlock(lock);
	if (cancelled) {
		return false;
	}
	for (int i = 0; i < 100 && (r32(op, OP_USBSTS) & STS_HCH); i++) {
		IODelay(100);
	}
	for (int i = 0; i < 100 && !(r32(op, OP_USBSTS) & STS_ASS); i++) {
		IODelay(100);
	}
#if defined(ARM64_BOARD_CONFIG_H700)
	uint32_t sts = r32(op, OP_USBSTS);
	if ((sts & (STS_HCH | STS_HSE | STS_ASS)) != STS_ASS) {
		IOLog("H700: EHCI run failed USBSTS %08x\n", sts);
		return false;
	}
#endif
	w32(op, OP_CONFIGFLAG, 1);
	IOSleep(5);
	for (uint32_t port = 1; port <= nPorts && portPower; port++) {
		uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
		w32(sc, 0, (r32(sc, 0) & ~PORT_W1C) | PORT_PP);
	}
	IOSleep(20);
	w32(op, OP_USBINTR, STS_INT | STS_ERR | STS_PCD | STS_HSE);
#if defined(ARM64_BOARD_CONFIG_H700)
	IOLog("H700: EHCI %x.%02x ports %u\n", version >> 8, version & 0xff, nPorts);
#else
	IOLog("EHCI: controller at 0x%llx, EHCI %x.%02x, %u ports, USBSTS 0x%08x\n", regsMap->getPhysicalAddress(),
	    version >> 8, version & 0xff, nPorts, r32(op, OP_USBSTS));
#endif
	return true;
}

void
EHCIController::bringUp(void *arg, wait_result_t wr)
{
	(void)wr;
	EHCIController *self = (EHCIController *)arg;
	if (self->platformStart(self->nub) && !self->stopRequested() && self->startController()) {
		IOSleep(50);
		for (;;) {
			IOLockLock(self->scanLock);
			self->scanPorts();
			IOLockUnlock(self->scanLock);
			IOLockLock(self->portLock);
			if (!self->portsChanged && !self->stopping) {
				uint64_t deadline;
				clock_interval_to_deadline(250, kMillisecondScale, &deadline);
				IOLockSleepDeadline(self->portLock, &self->portsChanged, deadline, THREAD_UNINT);
			}
			self->portsChanged = false;
			bool stop = self->stopping;
			IOLockUnlock(self->portLock);
			if (stop) {
				break;
			}
		}
	} else if (!self->stopRequested()) {
#if defined(ARM64_BOARD_CONFIG_H700)
		IOLog("H700: EHCI not started\n");
#else
		IOLog("EHCI: not started\n");
#endif
	}
	IOLockLock(self->portLock);
	self->threadRunning = false;
	IOLockWakeup(self->portLock, &self->threadRunning, false);
	IOLockUnlock(self->portLock);
	self->release();
}

bool
EHCIController::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	nub = provider;
	regsMap = provider->mapDeviceMemoryWithIndex(0);
	if (regsMap == NULL) {
		IOLog("EHCI: cannot map the registers\n");
		return false;
	}
	cap = (uintptr_t)regsMap->getVirtualAddress();
	lock = IOLockAlloc();
	waitLock = IOLockAlloc();
	portLock = IOLockAlloc();
	dmaLock = IOLockAlloc();
	scanLock = IOLockAlloc();
	devices = IONewZero(struct EHCIDevice, MAX_DEVICES);
	if (lock == NULL || waitLock == NULL || portLock == NULL || dmaLock == NULL || scanLock == NULL ||
	    devices == NULL) {
		return false;
	}
	setProperty("IOPlatformSleepAction", 100ULL, 32);
	setProperty("IOPlatformWakeAction", 100ULL, 32);
	registerService();
	thread_t thread;
	retain();
	threadRunning = true;
	if (kernel_thread_start(&EHCIController::bringUp, this, &thread) != KERN_SUCCESS) {
		threadRunning = false;
		release();
		return false;
	}
	thread_set_thread_name(thread, "EHCI ports");
	thread_deallocate(thread);
	return true;
}

/*
 * No more requests, the controller's thread cancelled and waited for, then
 * the controller halted. Its DMA memory is released in free only if it
 * halted here, had not stopped working before, and is still halted then.
 */
void
EHCIController::stop(IOService *provider)
{
	IOLockLock(portLock);
	stopping = true;
	IOLockWakeup(portLock, &portsChanged, false);
	while (threadRunning) {
		IOLockSleep(portLock, &threadRunning, THREAD_UNINT);
	}
	IOLockUnlock(portLock);
	if (op != 0) {
		lockForDriver();
		bool wasDead = dead;
		halted = haltController() && !wasDead;
		IOLockUnlock(lock);
		if (!halted && poolMem != NULL) {
			IOLog("EHCI: the controller %s; its DMA memory is kept\n", wasDead ? "had stopped working" :
			    "did not halt");
		}
	}
	if (intSource != NULL) {
		intSource->disable();
		workLoop->removeEventSource(intSource);
	}
	super::stop(provider);
}

void
EHCIController::free(void)
{
	OSSafeReleaseNULL(intSource);
	OSSafeReleaseNULL(workLoop);
	if (halted && (r32(op, OP_USBSTS) & STS_HCH)) {
		OSSafeReleaseNULL(poolMap);
		OSSafeReleaseNULL(poolMem);
	}
	OSSafeReleaseNULL(regsMap);
	if (devices != NULL) {
		IODelete(devices, struct EHCIDevice, MAX_DEVICES);
		devices = NULL;
	}
	IOLock **locks[] = {&lock, &waitLock, &portLock, &dmaLock, &scanLock};
	for (IOLock **l : locks) {
		if (*l != NULL) {
			IOLockFree(*l);
			*l = NULL;
		}
	}
	super::free();
}

#pragma mark Sleep

/*
 * Sleep: with the port scan and requests held off until the wake action,
 * the asynchronous schedule stops, each enabled root port is suspended and
 * the controller halts, its interrupts off. While suspended, a halted
 * controller is not taken for a dead one. Wake: the controller runs again,
 * each port suspended here is resumed as EHCI 1.0 section 4.3.1 says, then
 * the schedule and the interrupts start again.
 */
void
EHCIController::sleepAction(void)
{
	IOLockLock(scanLock);
	lockForDriver();
	sleepHeld = true;
	suspendedPorts = 0;
	if (op == 0 || dead || stopping || !pauseAsync()) {
		return;
	}
	for (uint32_t port = 1; port <= nPorts; port++) {
		uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
		uint32_t ps = r32(sc, 0);
		if ((ps & (PORT_CCS | PORT_PE)) == (PORT_CCS | PORT_PE) && !(ps & PORT_OWNER)) {
			w32(sc, 0, (ps & ~PORT_W1C) | PORT_SUSP);
			suspendedPorts |= 1U << port;
		}
	}
	IODelay(5000);
	suspended = true;
	__builtin_arm_dmb(0xf);
	w32(op, OP_USBINTR, 0);
	bool halt = haltController();
	if (!halt) {
		IOLog("EHCI: sleep: the controller did not halt\n");
	}
}

void
EHCIController::wakeAction(void)
{
	if (!sleepHeld) {
		return;
	}
	sleepHeld = false;
	if (suspended && !dead) {
		uint32_t sts = r32(op, OP_USBSTS), cmd = r32(op, OP_USBCMD), cf = r32(op, OP_CONFIGFLAG);
		if (cf == 0 || (sts & STS_HSE)) {
			suspended = false;
			controllerDied(cf == 0 ? "the controller lost its state in sleep" : "host system error in sleep", sts);
		} else {
			w32(op, OP_USBSTS, sts & (STS_INT | STS_ERR | STS_PCD));
			w32(op, OP_ASYNCLISTADDR, asyncHead->phys);
			w32(op, OP_USBCMD, (cmd & ~(CMD_ASE | CMD_IAAD)) | CMD_RS);
			for (int i = 0; i < 100 && (r32(op, OP_USBSTS) & STS_HCH); i++) {
				IODelay(100);
			}
			for (uint32_t port = 1; port <= nPorts; port++) {
				uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
				uint32_t ps = r32(sc, 0);
				if ((suspendedPorts & (1U << port)) && (ps & PORT_SUSP)) {
					w32(sc, 0, (ps & ~PORT_W1C) | PORT_FPR);
				}
			}
			IOSleep(20);
			for (uint32_t port = 1; port <= nPorts; port++) {
				uintptr_t sc = op + OP_PORTSC + 4 * (port - 1);
				if (suspendedPorts & (1U << port)) {
					w32(sc, 0, r32(sc, 0) & ~(PORT_W1C | PORT_FPR));
					for (int i = 0; i < 10 && (r32(sc, 0) & PORT_SUSP); i++) {
						IOSleep(1);
					}
				}
			}
			IOSleep(10);
			suspended = false;
			__builtin_arm_dmb(0xf);
			w32(op, OP_USBINTR, STS_INT | STS_ERR | STS_PCD | STS_HSE);
			if (!resumeAsync()) {
				IOLog("EHCI: wake: the schedule did not start\n");
			}
		}
	}
	suspended = false;
	IOLockUnlock(lock);
	IOLockLock(waitLock);
	waitEvents++;
	IOLockWakeup(waitLock, &waitEvents, false);
	IOLockUnlock(waitLock);
	IOLockUnlock(scanLock);
}

IOReturn
EHCIController::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
	if (name == gIOPlatformSleepActionKey) {
		sleepAction();
		return kIOReturnSuccess;
	}
	if (name == gIOPlatformWakeActionKey) {
		wakeAction();
		return kIOReturnSuccess;
	}
	return super::callPlatformFunction(name, wait, p1, p2, p3, p4);
}
