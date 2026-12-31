/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSByteOrder.h>
#include <pexpert/arm64/board_config.h>

#include "../rpi/RPiPlatform.h"
#include "PIEUSB.h"
#if MT8189
#include "../mediatek/MTKUSB.h"
#else
#define PIE_XHCI_IMOD 160
#endif

enum {
	CAP_CAPLENGTH = 0x00, CAP_HCSPARAMS1 = 0x04, CAP_HCSPARAMS2 = 0x08,
	CAP_HCCPARAMS1 = 0x10, CAP_DBOFF = 0x14, CAP_RTSOFF = 0x18,

	OP_USBCMD = 0x00, OP_USBSTS = 0x04, OP_PAGESIZE = 0x08, OP_CRCR = 0x18,
	OP_DCBAAP = 0x30, OP_CONFIG = 0x38, OP_PORTSC = 0x400,

	RT_IMAN = 0x20, RT_IMOD = 0x24, RT_ERSTSZ = 0x28, RT_ERSTBA = 0x30, RT_ERDP = 0x38,
};

enum {
	USBCMD_RS = 1U << 0, USBCMD_HCRST = 1U << 1, USBCMD_INTE = 1U << 2,
	CRCR_CA = 1U << 2, CRCR_CRR = 1U << 3, CRCR_RSVD = 3U << 4,
	USBSTS_HCH = 1U << 0, USBSTS_EINT = 1U << 3, USBSTS_PCD = 1U << 4, USBSTS_CNR = 1U << 11,
	IMAN_IP = 1U << 0, IMAN_IE = 1U << 1,
	ERDP_EHB = 1U << 3,

	PORTSC_CCS = 1U << 0, PORTSC_PED = 1U << 1, PORTSC_PR = 1U << 4, PORTSC_PP = 1U << 9,
	PORTSC_SPEED_SHIFT = 10, PORTSC_CSC = 1U << 17, PORTSC_PEC = 1U << 18, PORTSC_PRC = 1U << 21,
	PORTSC_CHANGES = 0x00fe0000,
};

enum {
	TRB_CYCLE = 1U << 0, TRB_TOGGLE = 1U << 1, TRB_ISP = 1U << 2, TRB_IOC = 1U << 5,
	TRB_CHAIN = 1U << 4, TRB_IDT = 1U << 6, TRB_BSR = 1U << 9, TRB_DIR_IN = 1U << 16,
	TRB_BEI = 1U << 9, TRB_TLBPC_SHIFT = 16, TRB_SIA = 1U << 31,
	TRB_TYPE_SHIFT = 10,

	TRB_NORMAL = 1, TRB_SETUP = 2, TRB_DATA = 3, TRB_STATUS = 4, TRB_ISOCH = 5, TRB_LINK = 6, TRB_NOOP = 8,
	TRB_ENABLE_SLOT = 9, TRB_ADDRESS_DEVICE = 11, TRB_CONFIGURE_EP = 12, TRB_EVALUATE_CONTEXT = 13,
	TRB_EV_TRANSFER = 32, TRB_EV_COMMAND = 33, TRB_EV_PORT = 34,

	TRB_DISABLE_SLOT = 10, TRB_RESET_EP = 14, TRB_STOP_EP = 15, TRB_SET_TR_DEQUEUE = 16, TRB_NOOP_CMD = 23,
	CC_SUCCESS = 1, CC_BABBLE = 3, CC_STALL = 6, CC_SHORT_PACKET = 13, CC_RING_UNDERRUN = 14, CC_RING_OVERRUN = 15,
	CC_CONTEXT_STATE = 19, CC_MISSED_SERVICE = 23, CC_RING_STOPPED = 24, CC_COMMAND_ABORTED = 25, CC_STOPPED = 26, CC_STOPPED_SHORT = 28,
	CC_GONE = 0x100,

	EP_STATE_RUNNING = 1, EP_STATE_HALTED = 2, EP_STATE_STOPPED = 3,

	EP_ISOCH_OUT = 1, EP_BULK_OUT = 2, EP_INTERRUPT_OUT = 3, EP_CONTROL = 4, EP_ISOCH_IN = 5, EP_BULK_IN = 6, EP_INTERRUPT_IN = 7,
	SPEED_FULL = 1, SPEED_LOW = 2, SPEED_HIGH = 3, SPEED_SUPER = 4,
};

struct TRB {
	uint64_t param;
	uint32_t status;
	uint32_t control;
};

#define DWC3_GCTL               0xc110
#define DWC3_GCTL_PRTCAP_HOST   1U
#define DWC3_GSNPSID            0xc120

#define RING_TRBS       256
#define POOL_SIZE       (2 * 1024 * 1024)
#define MAX_SLOTS       32
#define MAX_DCI         32
#define CMD_TIMEOUT_MS  2000
#define ABORT_TIMEOUT_MS 5000
#define WAIT_RING_STOPPED 1
#define BULK_TIMEOUT_MS 10000
#define DMA_FREE_MAX    128
#define PORT_RESETS     4
#define PORT_RESET_PAUSE_MS 250
#define PORT_RETRY_MS   5000

struct Ring {
	volatile struct TRB *trbs;
	uint64_t phys;
	uint32_t enqueue;
	uint32_t cycle;
};

struct InterruptPipe {
	struct Ring ring;
	uint8_t *buffer;
	uint64_t bufferPhys;
	uint16_t length;
	OSObject *target;
	PIEUSBInterruptAction action;
};

#define INTERRUPT_BUFFER(pipe)  ((pipe)->length ? (pipe)->length : 64U)

#define HUB_PORTS       15

#define BULK_MAX        65536
struct BulkPipe {
	struct Ring ring;
	uint8_t *buffer;
	uint64_t bufferPhys;
	struct PIEUSBEndpoint ep;
};

#define QUEUE_BUFFERS_MAX      32
#define QUEUE_BYTES_MAX        (256 * 1024)
#define QUEUE_NONE             0xff
#define QUEUE_NO_EVENT         0x80
#define ISOCH_PACKETS_MAX      128
#define ISOCH_CHECK_MS         100
#define ISOCH_EVENTS_MAX       192             /* of all queues together: fewer than the event ring holds */

struct BulkQueue {
	struct Ring ring;
	IOBufferMemoryDescriptor *mem;
	IOMemoryMap *map;
	uint8_t *buffers;
	uint64_t buffersPhys;
	uint32_t size, count, dci;
	uint32_t busy;
	bool in, halted;
	struct PIEUSBEndpoint ep;
	OSObject *target;
	PIEUSBQueueAction action;
	uint32_t lengths[QUEUE_BUFFERS_MAX];
	uint8_t owner[RING_TRBS];
	/* An isochronous queue has isochAction, packets in place of transfers, and one TRB for each. */
	PIEUSBIsochAction isochAction;
	uint32_t packets, packetSize;           /* in a buffer; bytes in one at most. size is the room for one */
	uint32_t first, waiting;                /* the oldest TRB without an answer, and how many */
	uint32_t buffer, packet;                /* what the oldest one belongs to */
	uint32_t ended;                         /* packets in all, to see that it goes on */
	uint32_t span;                          /* ms that all of its packets take */
	uint64_t check;                         /* when to look whether it stands still; 0: not */
	uint32_t endedThen;                     /* ended when the wait for check began */
	bool stands;                            /* no event counts until restartQueues has stopped the endpoint */
	uint32_t packetLengths[ISOCH_PACKETS_MAX];
	/* A queue of requests has requestAction. A buffer's request is the TRBs that it owns, 64 KB in each. */
	PIEUSBRequestAction requestAction;
	uint8_t part[RING_TRBS];
	uint32_t moved[QUEUE_BUFFERS_MAX];
	bool paused;                            /* no doorbell: requests are being cancelled */
	uint32_t cancelling;                    /* these, as long as they have not ended by themselves */
	uint32_t zero;                          /* these end with an empty packet */
	uint32_t consumer, used;                /* the first TRB that the controller may not have passed, and how many from there */
	bool begun;                             /* the endpoint was stopped inside a request, or nobody knows */
	IOBufferMemoryDescriptor **memOut;
	struct BulkQueue *next;
};

#define REQUEST_BUFFERS_MAX    8
#define REQUEST_BYTES_MAX      (1024 * 1024)
#define REQUEST_SIZE_MAX       (256 * 1024)
#define REQUEST_PART           65536U

/* The requests on endpoint 0, one at a time. controlTransfer waits for it, or cancels it. */
struct ControlPipe {
	IOBufferMemoryDescriptor *mem;
	uint64_t bufferPhys;
	uint32_t size, length, moved;
	bool counted;                           /* moved is known; else all of length once the status stage began */
	uint64_t dataTRB, statusTRB;
	OSObject *target;
	PIEUSBRequestAction action;
	bool busy;                              /* set under cmdLock in the gate, cleared in the gate */
	bool halted;                            /* endpoint 0 is started anew before its next use */
};

struct Device {
	bool used;
	bool gone;
	bool broken;
	bool timedOut;
	bool renew;                             /* a reset was asked for */
	volatile uint32_t rung;                 /* endpoints whose doorbell was rung since they were stopped */
	uint32_t generation;
	uint8_t port, speed;
	uint32_t route;
	uint32_t parent;                        /* the slot of its hub, or 0 */
	uint8_t depth;
	uint8_t ttSlot, ttPort;
	bool isHub;
	uint8_t hubPorts;
	uint8_t hubChild[HUB_PORTS + 1];
	struct PIEUSBEndpoint hubStatus;
	uint8_t *outCtx;
	uint8_t *inCtx;
	uint64_t outPhys, inPhys;
	struct Ring ep0;
	uint8_t *ep0Buf;
	uint64_t ep0BufPhys;
	struct InterruptPipe *pipes[MAX_DCI];
	struct BulkPipe *bulk[MAX_DCI];
	struct BulkQueue *queues[MAX_DCI];
	struct BulkQueue *dead;
	struct ControlPipe *control;
	uint8_t maxDCI;
};

/* Transactions in an interval after the first one, at high speed. */
static uint32_t
isoch_burst(const struct PIEUSBEndpoint *ep)
{
	return (ep->maxPacket >> 11) & 3;
}

static bool
kept_queue(const struct Device *d, uint32_t dci)
{
	for (const struct BulkQueue *s = d->dead; s != NULL; s = s->next) {
		if (s->dci == dci) {
			return true;
		}
	}
	return false;
}

/* Events that wait at most, if nobody reads them: a packet that fails has one without asking for it, and so has an underrun. */
static uint32_t
isoch_events(const struct BulkQueue *s)
{
	return s == NULL || s->isochAction == NULL ? 0 : s->packets * s->count + 1;
}

/* Whether a pipe or a queue has the endpoint. Under cmdLock. */
static bool
endpoint_taken(const struct Device *d, uint32_t dci)
{
	return d->pipes[dci] != NULL || d->bulk[dci] != NULL || d->queues[dci] != NULL || kept_queue(d, dci);
}

class XHCIController : public PIEUSBHost
{
	OSDeclareDefaultStructors(XHCIController);

	IOService *nub;
	IOMemoryMap *regsMap;
	uintptr_t cap, op, rt, db;
	uint32_t maxSlots, maxPorts, ctxSize;
	IOWorkLoop *workLoop;
	IOInterruptEventSource *intSource;
	IOTimerEventSource *isochTimer;         /* in the gate, as isochPending */
	bool isochPending;                      /* the timer is set */

	IOBufferMemoryDescriptor *poolMem;
	IOMemoryMap *poolMap;
	uint8_t *pool;
	uint64_t poolPhys;
	size_t poolUsed;
	IOLock *dmaLock;
	struct {
		void *virt;
		uint64_t phys;
		size_t size;
	} dmaFree[DMA_FREE_MAX];
	uint32_t dmaFreeCount;
	uint32_t nextGeneration;

	uint64_t *dcbaa;
	struct Ring cmdRing;
	volatile struct TRB *events;
	uint64_t eventsPhys;
	uint32_t eventDequeue, eventCycle;

	struct Device *devices;

	IOLock *waitLock;
	IOLock *cmdLock;
	uint64_t waitTRB, waitData;
	uint32_t waitOnSlot, waitOnDCI;
	bool waitDone;
	uint32_t waitCode, waitResidual, waitDataResidual;
	uint64_t cmdTRB;
	uint32_t cmdCode, cmdSlot, cmdConsumer;
	bool cmdDone;
	bool cmdDead;

	IOLock *portLock;
	bool portsChanged;
	bool queuesStand;                       /* restartQueues has work */
	bool stopping;
	uint32_t portSlot[256];
	uint64_t portRetry[256];

	uint32_t r32(uintptr_t base, uint32_t off) { return *(volatile uint32_t *)(base + off); }
	void w32(uintptr_t base, uint32_t off, uint32_t v) { *(volatile uint32_t *)(base + off) = v; }
	void w64(uintptr_t base, uint32_t off, uint64_t v)
	{
		w32(base, off, (uint32_t)v);
		w32(base, off + 4, (uint32_t)(v >> 32));
	}

	void ringDoorbell(uint32_t slot, uint32_t dci)
	{
		OSBitOrAtomic(1U << dci, &devices[slot].rung);
		w32(db, 4 * slot, dci);
	}

	void *allocDMA(size_t size, size_t align, uint64_t *phys);
	void freeDMA(void *virt, uint64_t phys, size_t size);
	void freePipe(struct InterruptPipe *pipe);
	void freeBulk(struct BulkPipe *pipe);
	void freeQueue(struct BulkQueue *s);
	static IOReturn gatedQueueKeep(OSObject *owner, void *queue, void *slot, void *arg2, void *arg3);
	static IOReturn gatedPipeStart(OSObject *owner, void *pipe, void *slot, void *dci, void *arg3);
	void queueIn(struct BulkQueue *s, uint32_t b);
	void queueEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual);
	void isochCall(struct BulkQueue *s, uint32_t b);
	void isochBuffer(struct BulkQueue *s, uint32_t b);
	void isochEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual);
	void isochWatch(struct BulkQueue *s);
	void isochEnd(uint32_t slot, struct BulkQueue *s, uint32_t ended, uint32_t length);
	static void isochCheck(OSObject *owner, IOTimerEventSource *timer);
	static IOReturn gatedStanding(OSObject *owner, void *slot, void *dci, void *out, void *arg3);
	static IOReturn gatedIsochAgain(OSObject *owner, void *queue, void *slot, void *arg2, void *arg3);
	void restartQueues(void);
	static IOReturn gatedTimerTake(OSObject *owner, void *out, void *arg1, void *arg2, void *arg3);
	IOReturn openQueue(uint32_t slot, struct BulkQueue *s, uint32_t bytes, uint32_t type, uint32_t interval,
	    uint32_t avgTRB, uint32_t generation);
	bool roomForEventsLocked(const struct BulkQueue *s);
	static IOReturn gatedEventCount(OSObject *owner, void *total, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedQueueStart(OSObject *owner, void *queue, void *slot, void *arg2, void *arg3);
	static IOReturn gatedQueueTake(OSObject *owner, void *slot, void *dci, void *generation, void *out);
	static IOReturn gatedQueueOut(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3);
	uint32_t ringRoom(const struct BulkQueue *s);
	void ringPassed(struct BulkQueue *s, uint32_t index);
	void ringStands(struct BulkQueue *s, uint32_t index);
	void packRing(struct BulkQueue *s, uint32_t from);
	void putRequest(struct BulkQueue *s, uint32_t b, uint32_t length, bool zeroPacket);
	void requestEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual);
	void requestEnd(struct BulkQueue *s, uint32_t b, IOReturn status);
	void controlEvent(uint32_t slot, struct ControlPipe *c, uint64_t trb, uint32_t code, uint32_t residual);
	void controlEnd(uint32_t slot, struct ControlPipe *c, IOReturn status);
	bool restartControlLocked(uint32_t slot);
	IOReturn cancelControlLocked(uint32_t slot);
	IOReturn controlRequest(uint32_t slot, uint32_t buffer, uint32_t length, const uint8_t *setup, uint32_t generation);
	void freeControl(struct ControlPipe *c);
	static IOReturn gatedRequest(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedPause(OSObject *owner, void *queue, void *buffers, void *arg2, void *arg3);
	static IOReturn gatedHalt(OSObject *owner, void *queue, void *halted, void *arg2, void *arg3);
	static IOReturn gatedCancel(OSObject *owner, void *queue, void *slot, void *dequeue, void *arg3);
	static IOReturn gatedCancelled(OSObject *owner, void *queue, void *slot, void *arg2, void *arg3);
	static IOReturn gatedControl(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedControlSilence(OSObject *owner, void *control, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedControlBusy(OSObject *owner, void *control, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedControlTake(OSObject *owner, void *slot, void *out, void *arg2, void *arg3);
	static IOReturn gatedControlEnd(OSObject *owner, void *slot, void *arg1, void *arg2, void *arg3);
	static IOReturn gatedEvents(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3);
	void initRing(struct Ring *ring);
	uint64_t ringPut(struct Ring *ring, uint64_t param, uint32_t status, uint32_t control, bool hold = false);
	IOReturn command(uint64_t param, uint32_t status, uint32_t control, uint32_t *slotOut);
	IOReturn commandLocked(uint64_t param, uint32_t status, uint32_t control, uint32_t *slotOut);
	IOReturn addEndpointLocked(uint32_t slot, uint32_t dci, uint32_t type, const struct PIEUSBEndpoint *ep,
	    uint64_t dequeue, uint32_t interval, uint32_t avgTRB, bool replace);
	IOReturn waitFor(uint32_t timeoutMS, uint32_t *code, uint32_t *residual, uint32_t *dataResidual = NULL);
	IOReturn abortCommandLocked(uint64_t trb);
	void noOpCommand(uint32_t index);
	bool roomForCommandLocked(void);
	IOReturn stopEndpointLocked(uint32_t slot, uint32_t dci);
	void dropEndpointLocked(uint32_t slot, uint32_t dci);
	void expect(uint64_t trb, uint32_t slot, uint32_t dci, uint64_t data = 0);
	uint32_t *slotContext(uint8_t *ctx, bool input) { return (uint32_t *)(void *)(ctx + (input ? ctxSize : 0)); }
	uint32_t *endpointContext(uint8_t *ctx, bool input, unsigned dci)
	{
		return (uint32_t *)(void *)(ctx + (input ? ctxSize : 0) + dci * ctxSize);
	}

	bool resetController(void);
	void interruptOccurred(IOInterruptEventSource *src, int count);
	static void enumerationThread(void *arg, wait_result_t wr);
	static void hubStatusChanged(OSObject *target, const uint8_t *data, uint32_t length);
	void scanPorts(void);
	void attachPort(uint32_t port, bool reset);
	uint32_t attachDevice(uint8_t rootPort, uint32_t route, uint8_t depth, uint8_t speed, uint32_t parentSlot,
	    uint8_t parentPort);
	void detachDevice(uint32_t slot);
	IOReturn controlReadExact(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
	    uint16_t wIndex, uint16_t wLength, void *data);
	void setupHub(uint32_t slot, const uint8_t *cfg, uint32_t cfgLength);
	void sleepAndMindQueues(uint32_t ms);
	bool readHubPort(uint32_t slot, uint8_t port, uint16_t *status, uint16_t *change);
	bool resetHubPort(uint32_t slot, uint8_t port, bool super, uint16_t *status, uint16_t *change);
	void scanHub(uint32_t slot);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;

	virtual bool current(uint32_t slot, uint32_t generation) APPLE_KEXT_OVERRIDE
	{
		return slot >= 1 && slot <= MAX_SLOTS && devices[slot].used && !devices[slot].gone &&
		       !devices[slot].broken && (generation == 0 || devices[slot].generation == generation);
	}

	virtual IOReturn controlTransfer(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
	    uint16_t wIndex, uint16_t wLength, void *data, uint32_t *actual, uint32_t generation = 0) APPLE_KEXT_OVERRIDE;
	virtual IOReturn startInterruptIn(uint32_t slot, const struct PIEUSBEndpoint *ep, OSObject *target,
	    PIEUSBInterruptAction action, uint32_t generation = 0) APPLE_KEXT_OVERRIDE;
	virtual IOReturn bulkTransfer(uint32_t slot, const struct PIEUSBEndpoint *ep, void *data, uint32_t length,
	    uint32_t *actual, uint32_t generation = 0) APPLE_KEXT_OVERRIDE;
	virtual IOReturn resetPipe(uint32_t slot, uint8_t endpointAddress, uint32_t generation = 0) APPLE_KEXT_OVERRIDE;
	virtual IOReturn startQueue(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
	    OSObject *target, PIEUSBQueueAction action, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn queueOut(uint32_t slot, uint8_t endpointAddress, const void *data, uint32_t length,
	    uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn stopQueue(uint32_t slot, uint8_t endpointAddress, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual bool isochronous(uint8_t speed) const APPLE_KEXT_OVERRIDE { return speed == SPEED_FULL || speed == SPEED_HIGH; }
	virtual IOReturn startIsoch(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t packets, uint32_t count,
	    OSObject *target, PIEUSBIsochAction action, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn openRequests(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
	    OSObject *target, PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers,
	    uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn request(uint32_t slot, uint8_t endpointAddress, uint32_t buffer, uint32_t length,
	    const uint8_t *setup, bool zeroPacket, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn cancelRequests(uint32_t slot, uint8_t endpointAddress, uint32_t buffers,
	    uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn resetRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn closeRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation) APPLE_KEXT_OVERRIDE;
	virtual IOReturn resetDevice(uint32_t slot, uint32_t generation) APPLE_KEXT_OVERRIDE;
};

#define super PIEUSBHost
OSDefineMetaClassAndStructors(XHCIController, PIEUSBHost);

#pragma mark DMA pool and rings

void *
XHCIController::allocDMA(size_t size, size_t align, uint64_t *phys)
{
	void *virt = NULL;
	IOLockLock(dmaLock);
	for (uint32_t i = 0; i < dmaFreeCount; i++) {
		if (dmaFree[i].size == size && (dmaFree[i].phys & (align - 1)) == 0) {
			virt = dmaFree[i].virt;
			*phys = dmaFree[i].phys;
			dmaFree[i] = dmaFree[--dmaFreeCount];
			break;
		}
	}
	if (virt == NULL) {
		size_t start = (size_t)(((poolPhys + poolUsed + align - 1) & ~(uint64_t)(align - 1)) - poolPhys);
		if (start + size <= POOL_SIZE) {
			poolUsed = start + size;
			virt = pool + start;
			*phys = poolPhys + start;
		}
	}
	IOLockUnlock(dmaLock);
	if (virt != NULL) {
		bzero(virt, size);
	}
	return virt;
}

void
XHCIController::freeDMA(void *virt, uint64_t phys, size_t size)
{
	if (virt == NULL) {
		return;
	}
	IOLockLock(dmaLock);
	if (dmaFreeCount < DMA_FREE_MAX) {
		dmaFree[dmaFreeCount].virt = virt;
		dmaFree[dmaFreeCount].phys = phys;
		dmaFree[dmaFreeCount].size = size;
		dmaFreeCount++;
	}
	IOLockUnlock(dmaLock);
}

void
XHCIController::initRing(struct Ring *ring)
{
	ring->enqueue = 0;
	ring->cycle = 1;
	volatile struct TRB *link = &ring->trbs[RING_TRBS - 1];
	link->param = ring->phys;
	link->status = 0;
	link->control = TRB_LINK << TRB_TYPE_SHIFT | TRB_TOGGLE;
}

uint64_t
/* With hold the controller does not take the TRB until its cycle bit is turned. */
XHCIController::ringPut(struct Ring *ring, uint64_t param, uint32_t status, uint32_t control, bool hold)
{
	volatile struct TRB *t = &ring->trbs[ring->enqueue];
	uint64_t phys = ring->phys + ring->enqueue * sizeof(struct TRB);
	t->param = param;
	t->status = status;
	__builtin_arm_dmb(0xf);
	t->control = (control & ~TRB_CYCLE) | (hold ? ring->cycle ^ 1 : ring->cycle);
	__builtin_arm_dmb(0xf);
	if (++ring->enqueue == RING_TRBS - 1) {
		volatile struct TRB *link = &ring->trbs[RING_TRBS - 1];
		link->control = (link->control & ~(TRB_CYCLE | TRB_CHAIN)) | (control & TRB_CHAIN) | ring->cycle;
		ring->cycle ^= 1;
		ring->enqueue = 0;
	}
	return phys;
}

#pragma mark Commands and completions

void
XHCIController::expect(uint64_t trb, uint32_t slot, uint32_t dci, uint64_t data)
{
	waitDone = false;
	waitTRB = trb;
	waitOnSlot = slot;
	waitOnDCI = dci;
	waitData = data;
	waitDataResidual = 0;
}

IOReturn
XHCIController::waitFor(uint32_t timeoutMS, uint32_t *code, uint32_t *residual, uint32_t *dataResidual)
{
	IOLockLock(waitLock);
	uint64_t deadline;
	clock_interval_to_deadline(timeoutMS, kMillisecondScale, &deadline);
	while (!waitDone) {
		if (IOLockSleepDeadline(waitLock, &waitDone, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
			break;
		}
	}
	bool done = waitDone;
	*code = waitCode;
	if (residual != NULL) {
		*residual = waitResidual;
	}
	if (dataResidual != NULL) {
		*dataResidual = waitDataResidual;
	}
	waitTRB = 0;
	waitData = 0;
	waitDone = false;
	IOLockUnlock(waitLock);
	return done ? kIOReturnSuccess : kIOReturnTimeout;
}

IOReturn
XHCIController::command(uint64_t param, uint32_t status, uint32_t control, uint32_t *slotOut)
{
	IOLockLock(cmdLock);
	IOReturn ret = commandLocked(param, status, control, slotOut);
	IOLockUnlock(cmdLock);
	return ret;
}

IOReturn
XHCIController::commandLocked(uint64_t param, uint32_t status, uint32_t control, uint32_t *slotOut)
{
	if (cmdDead) {
		return kIOReturnNotResponding;
	}
	if (!roomForCommandLocked()) {
		IOLog("XHCI: the command ring is full\n");
		return kIOReturnNoResources;
	}
	IOLockLock(waitLock);
	uint64_t trb = ringPut(&cmdRing, param, status, control);
	cmdTRB = trb;
	cmdDone = false;
	expect(trb, 0, 0);
	IOLockUnlock(waitLock);
	w32(db, 0, 0);
	uint32_t code = 0;
	IOReturn ret = waitFor(CMD_TIMEOUT_MS, &code, NULL);
	if (ret != kIOReturnSuccess) {
		workLoop->runAction(&XHCIController::gatedEvents, this);
		IOLockLock(waitLock);
		if (cmdDone) {
			ret = kIOReturnSuccess;
		}
		IOLockUnlock(waitLock);
	}
	if (ret != kIOReturnSuccess) {
		uint32_t slot = control >> 24;
		IOLog("XHCI: command type %u timed out\n", (control >> TRB_TYPE_SHIFT) & 0x3f);
		ret = abortCommandLocked(trb);
		if (ret == kIOReturnNotResponding) {
			IOLog("XHCI: the command ring did not stop; the controller takes no more commands\n");
			cmdDead = true;
			for (uint32_t i = 1; i <= MAX_SLOTS; i++) {
				devices[i].broken = devices[i].broken || devices[i].used;
			}
			if (slot >= 1 && slot <= MAX_SLOTS && devices[slot].used) {
				devices[slot].timedOut = true;
			}
			return kIOReturnTimeout;
		}
		if (ret != kIOReturnSuccess) {
			return ret;
		}
	}
	IOLockLock(waitLock);
	code = cmdCode;
	if (slotOut != NULL) {
		*slotOut = cmdSlot;
	}
	IOLockUnlock(waitLock);
	if (code == CC_CONTEXT_STATE && ((control >> TRB_TYPE_SHIFT) & 0x3f) == TRB_STOP_EP) {
		return kIOReturnNotReady;
	}
	if (code != CC_SUCCESS) {
		IOLog("XHCI: command type %u failed, completion code %u\n", (control >> TRB_TYPE_SHIFT) & 0x3f, code);
		return kIOReturnError;
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::abortCommandLocked(uint64_t trb)
{
	if (r32(op, OP_USBSTS) & USBSTS_HCH) {
		return kIOReturnNotResponding;
	}
	uint32_t crcr = r32(op, OP_CRCR);
	if (crcr & CRCR_CRR) {
		IOLockLock(waitLock);
		expect(WAIT_RING_STOPPED, 0, 0);
		IOLockUnlock(waitLock);
		w64(op, OP_CRCR, (cmdRing.phys + (cmdRing.enqueue & ~3U) * sizeof(struct TRB)) | (crcr & CRCR_RSVD) |
		    cmdRing.cycle | CRCR_CA);
		for (uint32_t ms = 0; (r32(op, OP_CRCR) & CRCR_CRR) && ms < ABORT_TIMEOUT_MS; ms++) {
			IOSleep(1);
		}
		if ((r32(op, OP_CRCR) & CRCR_CRR) || (r32(op, OP_USBSTS) & USBSTS_HCH)) {
			IOLockLock(waitLock);
			waitTRB = 0;
			IOLockUnlock(waitLock);
			return kIOReturnNotResponding;
		}
		uint32_t code = 0;
		waitFor(CMD_TIMEOUT_MS, &code, NULL);
		if (r32(op, OP_USBSTS) & USBSTS_HCH) {
			return kIOReturnNotResponding;
		}
	}
	workLoop->runAction(&XHCIController::gatedEvents, this);
	IOLockLock(waitLock);
	bool done = cmdDone && cmdCode != CC_COMMAND_ABORTED;
	if (!cmdDone) {
		noOpCommand((uint32_t)((trb - cmdRing.phys) / sizeof(struct TRB)));
	}
	for (uint32_t i = cmdRing.enqueue & ~3U; i < cmdRing.enqueue; i++) {
		noOpCommand(i);
	}
	IOLockUnlock(waitLock);
	return done ? kIOReturnSuccess : kIOReturnAborted;
}

bool
XHCIController::roomForCommandLocked(void)
{
	for (int pass = 0; pass < 2; pass++) {
		IOLockLock(waitLock);
		bool room = (cmdRing.enqueue + 1) % (RING_TRBS - 1) != cmdConsumer;
		IOLockUnlock(waitLock);
		if (room) {
			return true;
		}
		if (pass == 0) {
			workLoop->runAction(&XHCIController::gatedEvents, this);
		}
	}
	uint32_t crcr = r32(op, OP_CRCR);
	if ((crcr & CRCR_CRR) || (r32(op, OP_USBSTS) & USBSTS_HCH)) {
		return false;
	}
	IOLockLock(waitLock);
	bzero((void *)(uintptr_t)cmdRing.trbs, RING_TRBS * sizeof(struct TRB));
	initRing(&cmdRing);
	cmdConsumer = 0;
	IOLockUnlock(waitLock);
	__builtin_arm_dmb(0xf);
	w64(op, OP_CRCR, cmdRing.phys | (crcr & CRCR_RSVD) | cmdRing.cycle);
	return true;
}

void
XHCIController::noOpCommand(uint32_t index)
{
	volatile struct TRB *t = &cmdRing.trbs[index];
	t->param = 0;
	t->status = 0;
	__builtin_arm_dmb(0xf);
	t->control = (t->control & TRB_CYCLE) | TRB_NOOP_CMD << TRB_TYPE_SHIFT;
	__builtin_arm_dmb(0xf);
}

/*
 * The state in memory may be older than the last doorbell. An endpoint that
 * was rung is stopped even if it seems to stand, and the controller is asked
 * again as long as it says that the endpoint is not running yet.
 */
#define STOP_TRIES      100
IOReturn
XHCIController::stopEndpointLocked(uint32_t slot, uint32_t dci)
{
	struct Device *d = &devices[slot];
	IOReturn ret = kIOReturnNotResponding;
	bool rung = (OSBitAndAtomic(~(1U << dci), &d->rung) & (1U << dci)) != 0;
	int failed = 0;
	for (int tries = 0; tries < STOP_TRIES && failed < 3; tries++) {
		uint32_t state = endpointContext(d->outCtx, false, dci)[0] & 7;
		if (state == EP_STATE_HALTED) {
			ret = commandLocked(0, 0, TRB_RESET_EP << TRB_TYPE_SHIFT | slot << 24 | dci << 16, NULL);
		} else if (state == EP_STATE_RUNNING || (rung && state == EP_STATE_STOPPED)) {
			ret = commandLocked(0, 0, TRB_STOP_EP << TRB_TYPE_SHIFT | slot << 24 | dci << 16, NULL);
		} else {
			return kIOReturnSuccess;
		}
		if (ret == kIOReturnSuccess) {
			return kIOReturnSuccess;
		}
		if (ret == kIOReturnNotReady) {
			IOSleep(1);
		} else {
			failed++;
		}
	}
	if (ret == kIOReturnNotReady && (endpointContext(d->outCtx, false, dci)[0] & 7) == EP_STATE_STOPPED) {
		return kIOReturnSuccess;
	}
	OSBitOrAtomic(1U << dci, &d->rung);
	return ret;
}

void
XHCIController::interruptOccurred(IOInterruptEventSource *src, int count)
{
	(void)src;
	(void)count;
	w32(op, OP_USBSTS, USBSTS_EINT | USBSTS_PCD);
	w32(rt, RT_IMAN, IMAN_IE | IMAN_IP);

	bool any = false;
	for (;;) {
		volatile struct TRB *e = &events[eventDequeue];
		uint32_t control = e->control;
		if ((control & TRB_CYCLE) != eventCycle) {
			break;
		}
		__builtin_arm_dmb(0xf);
		uint32_t type = (control >> TRB_TYPE_SHIFT) & 0x3f;
		uint32_t code = e->status >> 24;
		uint32_t slot = control >> 24;
		uint32_t dci = (control >> 16) & 0x1f;

		if (type == TRB_EV_COMMAND || type == TRB_EV_TRANSFER) {
			struct InterruptPipe *pipe = NULL;
			struct BulkQueue *queue = NULL;
			if (type == TRB_EV_TRANSFER && slot <= MAX_SLOTS && dci < MAX_DCI && dci > 1) {
				pipe = devices[slot].pipes[dci];
				queue = devices[slot].queues[dci];
			}
			struct ControlPipe *ctl = type == TRB_EV_TRANSFER && slot >= 1 && slot <= MAX_SLOTS && dci == 1 ?
			    devices[slot].control : NULL;
			if (ctl != NULL && ctl->busy) {
				controlEvent(slot, ctl, e->param, code, e->status & 0xffffff);
			} else if (queue != NULL && queue->requestAction != NULL) {
				requestEvent(slot, queue, e->param, code, e->status & 0xffffff);
			} else if (queue != NULL && queue->isochAction != NULL) {
				isochEvent(slot, queue, e->param, code, e->status & 0xffffff);
			} else if (queue != NULL) {
				queueEvent(slot, queue, e->param, code, e->status & 0xffffff);
			} else if (pipe != NULL && pipe->action != NULL && code >= CC_STOPPED && code <= CC_STOPPED_SHORT) {
				/* The endpoint was stopped: its doorbell would start it again. */
			} else if (pipe != NULL && pipe->action != NULL) {
				uint32_t residual = e->status & 0xffffff;
				if ((code == CC_SUCCESS || code == CC_SHORT_PACKET) && residual <= pipe->length) {
					pipe->action(pipe->target, pipe->buffer, pipe->length - residual);
				}
				ringPut(&pipe->ring, pipe->bufferPhys, pipe->length, TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC | TRB_ISP);
				ringDoorbell(slot, dci);
			} else {
				IOLockLock(waitLock);
				bool match;
				if (type == TRB_EV_COMMAND) {
					uint64_t off = e->param - cmdRing.phys;
					if (code != CC_RING_STOPPED && off < (RING_TRBS - 1) * sizeof(struct TRB)) {
						cmdConsumer = (uint32_t)(off / sizeof(struct TRB) + 1) % (RING_TRBS - 1);
					}
					if (code != CC_RING_STOPPED && e->param == cmdTRB) {
						cmdDone = true;
						cmdCode = code;
						cmdSlot = slot;
					}
					match = waitOnDCI == 0 && (waitTRB == WAIT_RING_STOPPED ? code == CC_RING_STOPPED :
					    code != CC_RING_STOPPED && e->param == waitTRB);
				} else {
					bool waiter = waitOnDCI != 0 && slot == waitOnSlot && dci == waitOnDCI;
					if (waiter && waitData != 0 && e->param == waitData &&
					    (code == CC_SUCCESS || code == CC_SHORT_PACKET)) {
						waitDataResidual = e->status & 0xffffff;
					}
					match = waiter && (e->param == waitTRB || (code != CC_SUCCESS && code != CC_SHORT_PACKET));
				}
				if (waitTRB != 0 && match) {
					waitCode = code;
					waitResidual = e->status & 0xffffff;
					waitDone = true;
					IOLockWakeup(waitLock, &waitDone, true);
				}
				IOLockUnlock(waitLock);
			}
		} else if (type == TRB_EV_PORT) {
			IOLockLock(portLock);
			portsChanged = true;
			IOLockWakeup(portLock, &portsChanged, true);
			IOLockUnlock(portLock);
		}
		any = true;
		if (++eventDequeue == RING_TRBS) {
			eventDequeue = 0;
			eventCycle ^= 1;
		}
		if (eventDequeue % 32 == 0) {
			/* Give the room back while more events come. */
			w64(rt, RT_ERDP, eventsPhys + eventDequeue * sizeof(struct TRB));
		}
	}
	if (any) {
		w64(rt, RT_ERDP, (eventsPhys + eventDequeue * sizeof(struct TRB)) | ERDP_EHB);
	}
}

IOReturn
XHCIController::gatedEvents(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3)
{
	(void)arg0;
	(void)arg1;
	(void)arg2;
	(void)arg3;
	((XHCIController *)owner)->interruptOccurred(NULL, 0);
	return kIOReturnSuccess;
}

#pragma mark Transfers

IOReturn
XHCIController::controlTransfer(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
    uint16_t wIndex, uint16_t wLength, void *data, uint32_t *actual, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (wLength > 4096) {
		return kIOReturnBadArgument;
	}
	struct Device *d = &devices[slot];
	bool in = (bmRequestType & 0x80) != 0;
	uint64_t setup = (uint64_t)bmRequestType | (uint64_t)bRequest << 8 | (uint64_t)wValue << 16 |
	    (uint64_t)wIndex << 32 | (uint64_t)wLength << 48;
	uint32_t trt = wLength == 0 ? 0 : (in ? 3U : 2U);

	IOLockLock(cmdLock);
	if (d->control != NULL && current(slot, generation)) {
		uint64_t deadline;
		clock_interval_to_deadline(CMD_TIMEOUT_MS, kMillisecondScale, &deadline);
		bool late = false;
		while (current(slot, generation) && d->control != NULL && d->control->busy) {
			if (late) {
				cancelControlLocked(slot);
				break;
			}
			/* Lets others give commands in the meantime. */
			IOLockLock(waitLock);
			bool busy = d->control->busy && !d->gone;
			IOLockUnlock(cmdLock);
			if (busy) {
				late = IOLockSleepDeadline(waitLock, d, deadline, THREAD_UNINT) == THREAD_TIMED_OUT;
			}
			IOLockUnlock(waitLock);
			IOLockLock(cmdLock);
		}
		if (current(slot, generation) && !restartControlLocked(slot)) {
			IOLockUnlock(cmdLock);
			return kIOReturnNoDevice;
		}
	}
	if (!current(slot, generation)) {
		IOLockUnlock(cmdLock);
		return kIOReturnNoDevice;
	}
	if (!in && wLength > 0) {
		bcopy(data, d->ep0Buf, wLength);
	}
	IOLockLock(waitLock);
	ringPut(&d->ep0, setup, 8, TRB_SETUP << TRB_TYPE_SHIFT | TRB_IDT | trt << 16);
	uint64_t dataTRB = 0;
	if (wLength > 0) {
		dataTRB = ringPut(&d->ep0, d->ep0BufPhys, wLength,
		    TRB_DATA << TRB_TYPE_SHIFT | (in ? TRB_DIR_IN | TRB_ISP : 0));
	}
	uint64_t status = ringPut(&d->ep0, 0, 0,
	    TRB_STATUS << TRB_TYPE_SHIFT | TRB_IOC | ((in && wLength > 0) ? 0 : TRB_DIR_IN));
	expect(status, slot, 1, dataTRB);
	IOLockUnlock(waitLock);
	ringDoorbell(slot, 1);

	uint32_t code = 0, residual = 0;
	IOReturn ret = waitFor(CMD_TIMEOUT_MS, &code, NULL, &residual);
	uint32_t moved = residual <= wLength ? wLength - residual : 0;
	if (current(slot, generation) && (ret != kIOReturnSuccess || code == CC_STALL ||
	    (endpointContext(d->outCtx, false, 1)[0] & 7) == EP_STATE_HALTED)) {
		uint64_t deq = d->ep0.phys + d->ep0.enqueue * sizeof(struct TRB);
		if (stopEndpointLocked(slot, 1) != kIOReturnSuccess ||
		    commandLocked(deq | d->ep0.cycle, 0, TRB_SET_TR_DEQUEUE << TRB_TYPE_SHIFT | slot << 24 | 1U << 16,
		    NULL) != kIOReturnSuccess) {
			d->broken = true;
			IOLog("XHCI: slot %u: ep0 did not stop; the device takes no more requests\n", slot);
		}
	} else if (ret == kIOReturnSuccess && (code == CC_SUCCESS || code == CC_SHORT_PACKET) && in && wLength > 0) {
		bcopy(d->ep0Buf, data, moved);
		bzero((uint8_t *)data + moved, wLength - moved);
	}
	IOLockUnlock(cmdLock);
	if (ret != kIOReturnSuccess) {
		return ret;
	}
	if (code == CC_GONE) {
		return kIOReturnNoDevice;
	}
	if (code == CC_STALL) {
		return kIOReturnNotResponding;
	}
	if (code != CC_SUCCESS && code != CC_SHORT_PACKET) {
		return kIOReturnError;
	}
	if (actual != NULL) {
		*actual = moved;
	}
	return kIOReturnSuccess;
}

static uint32_t
interrupt_interval(uint8_t speed, uint8_t bInterval)
{
	if (speed == SPEED_HIGH || speed == SPEED_SUPER) {
		return bInterval >= 1 && bInterval <= 16 ? bInterval - 1U : 3U;
	}
	uint32_t frames = bInterval ? bInterval : 1, exp = 3;
	while ((1U << (exp + 1)) <= frames * 8 && exp < 10) {
		exp++;
	}
	return exp;
}

IOReturn
XHCIController::startInterruptIn(uint32_t slot, const struct PIEUSBEndpoint *ep, OSObject *target,
    PIEUSBInterruptAction action, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (!(ep->address & 0x80) || (ep->address & 0xf) == 0) {
		return kIOReturnBadArgument;
	}
	struct Device *d = &devices[slot];
	uint32_t dci = (ep->address & 0xf) * 2U + 1;
	if (dci >= MAX_DCI || d->pipes[dci] != NULL) {
		return kIOReturnBadArgument;
	}
	struct InterruptPipe *pipe = IOMallocType(struct InterruptPipe);
	pipe->ring.trbs = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &pipe->ring.phys);
	pipe->length = ep->maxPacket & 0x7ff;
	size_t align = 64;
	while (align < INTERRUPT_BUFFER(pipe)) {
		align <<= 1;
	}
	pipe->buffer = (uint8_t *)allocDMA(INTERRUPT_BUFFER(pipe), align, &pipe->bufferPhys);
	if (pipe->ring.trbs == NULL || pipe->buffer == NULL || pipe->length == 0) {
		freePipe(pipe);
		return kIOReturnNoMemory;
	}
	initRing(&pipe->ring);
	pipe->target = target;
	pipe->action = action;

	IOReturn ret;
	IOLockLock(cmdLock);
	if (!current(slot, generation)) {
		ret = kIOReturnNoDevice;
	} else if (d->pipes[dci] != NULL) {
		ret = kIOReturnBadArgument;
	} else if (endpoint_taken(d, dci)) {
		ret = kIOReturnBusy;
	} else {
		ret = addEndpointLocked(slot, dci, EP_INTERRUPT_IN, ep, pipe->ring.phys | 1,
		    interrupt_interval(d->speed, ep->interval), pipe->length, false);
		if (ret == kIOReturnTimeout) {
			pipe->action = NULL;
		}
		if (ret == kIOReturnSuccess || ret == kIOReturnTimeout) {
			workLoop->runAction(&XHCIController::gatedPipeStart, this, pipe, (void *)(uintptr_t)slot,
			    (void *)(uintptr_t)dci);
		}
	}
	IOLockUnlock(cmdLock);
	if (ret != kIOReturnSuccess && ret != kIOReturnTimeout) {
		freePipe(pipe);
	}
	return ret;
}

IOReturn
XHCIController::gatedPipeStart(OSObject *owner, void *pipeArg, void *slotArg, void *dciArg, void *arg3)
{
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct InterruptPipe *pipe = (struct InterruptPipe *)pipeArg;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg, dci = (uint32_t)(uintptr_t)dciArg;
	self->devices[slot].pipes[dci] = pipe;
	if (pipe->action != NULL) {
		self->ringPut(&pipe->ring, pipe->bufferPhys, pipe->length, TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC | TRB_ISP);
		self->ringDoorbell(slot, dci);
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::addEndpointLocked(uint32_t slot, uint32_t dci, uint32_t type, const struct PIEUSBEndpoint *ep,
    uint64_t dequeue, uint32_t interval, uint32_t avgTRB, bool replace)
{
	struct Device *d = &devices[slot];
	bzero(d->inCtx, ctxSize * 33);
	uint32_t *icc = (uint32_t *)(void *)d->inCtx;
	icc[0] = replace ? 1U << dci : 0;
	icc[1] = 1U << 0 | 1U << dci;
	if (dci > d->maxDCI) {
		d->maxDCI = (uint8_t)dci;
	}
	uint32_t *slotIn = slotContext(d->inCtx, true);
	uint32_t *slotOut = slotContext(d->outCtx, false);
	for (int i = 0; i < 8; i++) {
		slotIn[i] = slotOut[i];
	}
	slotIn[0] = (slotIn[0] & ~(0x1fU << 27)) | (uint32_t)d->maxDCI << 27;
	uint32_t *epc = endpointContext(d->inCtx, true, dci);
	epc[0] = interval << 16;
	epc[1] = 3U << 1 | type << 3 | (uint32_t)(ep->maxPacket & 0x7ff) << 16;
	bool isoch = type == EP_ISOCH_OUT || type == EP_ISOCH_IN;
	if (isoch) {
		/* No retries, and up to three transactions in an interval. */
		epc[1] = isoch_burst(ep) << 8 | type << 3 | (uint32_t)(ep->maxPacket & 0x7ff) << 16;
	}
	epc[2] = (uint32_t)dequeue;
	epc[3] = (uint32_t)(dequeue >> 32);
	epc[4] = avgTRB | (type == EP_INTERRUPT_IN || type == EP_INTERRUPT_OUT || isoch ? avgTRB << 16 : 0);
#if MT8189
	if (type == EP_INTERRUPT_IN || type == EP_INTERRUPT_OUT || isoch) {
		epc[5] = MTKUSBPeriodicWord5(d->speed >= SPEED_SUPER, d->ttSlot != 0, isoch ? isoch_burst(ep) : 0);
		epc[6] = 0;
	}
#endif
	return commandLocked(d->inPhys, 0, TRB_CONFIGURE_EP << TRB_TYPE_SHIFT | slot << 24, NULL);
}

IOReturn
XHCIController::bulkTransfer(uint32_t slot, const struct PIEUSBEndpoint *ep, void *data, uint32_t length,
    uint32_t *actual, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (length > BULK_MAX) {
		return kIOReturnBadArgument;
	}
	struct Device *d = &devices[slot];
	bool in = (ep->address & 0x80) != 0;
	uint32_t dci = (ep->address & 0xf) * 2U + (in ? 1 : 0);
	if (dci < 2 || dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	IOLockLock(cmdLock);
	if (!current(slot, generation)) {
		IOLockUnlock(cmdLock);
		return kIOReturnNoDevice;
	}
	if (d->bulk[dci] == NULL && endpoint_taken(d, dci)) {
		IOLockUnlock(cmdLock);
		return kIOReturnBusy;
	}
	if (d->bulk[dci] == NULL) {
		struct BulkPipe *pipe = IOMallocType(struct BulkPipe);
		pipe->ring.trbs = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &pipe->ring.phys);
		pipe->buffer = (uint8_t *)allocDMA(BULK_MAX, BULK_MAX, &pipe->bufferPhys);
		if (pipe->ring.trbs == NULL || pipe->buffer == NULL) {
			IOLockUnlock(cmdLock);
			freeBulk(pipe);
			return kIOReturnNoMemory;
		}
		pipe->ep = *ep;
		initRing(&pipe->ring);
		IOReturn ret = addEndpointLocked(slot, dci, in ? EP_BULK_IN : EP_BULK_OUT, ep, pipe->ring.phys | 1, 0,
		    3072, false);
		if (ret != kIOReturnSuccess && ret != kIOReturnTimeout) {
			IOLockUnlock(cmdLock);
			freeBulk(pipe);
			return ret;
		}
		d->bulk[dci] = pipe;
		if (ret != kIOReturnSuccess) {
			IOLockUnlock(cmdLock);
			return ret;
		}
	}
	struct BulkPipe *pipe = d->bulk[dci];
	if (!in && length > 0) {
		bcopy(data, pipe->buffer, length);
	}
	IOLockLock(waitLock);
	expect(ringPut(&pipe->ring, pipe->bufferPhys, length,
	    TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC | (in ? TRB_ISP : 0)), slot, dci);
	IOLockUnlock(waitLock);
	ringDoorbell(slot, dci);
	uint32_t code = 0, residual = 0;
	IOReturn ret = waitFor(BULK_TIMEOUT_MS, &code, &residual);
	uint32_t moved = residual <= length ? length - residual : 0;
	if (ret == kIOReturnSuccess && (code == CC_SUCCESS || code == CC_SHORT_PACKET) && in && moved > 0) {
		bcopy(pipe->buffer, data, moved);
	}
	IOLockUnlock(cmdLock);
	if (ret != kIOReturnSuccess) {
		resetPipe(slot, ep->address, generation);
		return ret;
	}
	if (code == CC_GONE) {
		return kIOReturnNoDevice;
	}
	if (code == CC_STALL) {
		return kIOReturnNotResponding;
	}
	if (code != CC_SUCCESS && code != CC_SHORT_PACKET) {
		IOLog("XHCI: slot %u endpoint 0x%x: completion code %u\n", slot, ep->address, code);
		resetPipe(slot, ep->address, generation);
		return kIOReturnIOError;
	}
	if (actual != NULL) {
		*actual = moved;
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::resetPipe(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	uint32_t dci = (endpointAddress & 0xf) * 2U + ((endpointAddress & 0x80) ? 1 : 0);
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (dci < 2 || dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	IOLockLock(cmdLock);
	if (!current(slot, generation)) {
		IOLockUnlock(cmdLock);
		return kIOReturnNoDevice;
	}
	struct Device *d = &devices[slot];
	struct BulkPipe *pipe = d->bulk[dci];
	IOReturn ret = kIOReturnSuccess;
	if (pipe != NULL) {
		ret = stopEndpointLocked(slot, dci);
		if (ret == kIOReturnSuccess) {
			uint64_t deq = pipe->ring.phys + pipe->ring.enqueue * sizeof(struct TRB);
			ret = addEndpointLocked(slot, dci, (endpointAddress & 0x80) ? EP_BULK_IN : EP_BULK_OUT, &pipe->ep,
			    deq | pipe->ring.cycle, 0, 3072, true);
		}
		if (ret != kIOReturnSuccess) {
			d->broken = true;
			IOLog("XHCI: slot %u endpoint 0x%x did not reset; the device takes no more requests\n", slot,
			    endpointAddress);
		}
	}
	IOLockUnlock(cmdLock);
	return ret;
}

void
XHCIController::freePipe(struct InterruptPipe *pipe)
{
	freeDMA((void *)(uintptr_t)pipe->ring.trbs, pipe->ring.phys, RING_TRBS * sizeof(struct TRB));
	freeDMA(pipe->buffer, pipe->bufferPhys, INTERRUPT_BUFFER(pipe));
	IOFreeType(pipe, struct InterruptPipe);
}

void
XHCIController::freeBulk(struct BulkPipe *pipe)
{
	freeDMA((void *)(uintptr_t)pipe->ring.trbs, pipe->ring.phys, RING_TRBS * sizeof(struct TRB));
	freeDMA(pipe->buffer, pipe->bufferPhys, BULK_MAX);
	IOFreeType(pipe, struct BulkPipe);
}

#pragma mark Bulk queues

void
XHCIController::freeQueue(struct BulkQueue *s)
{
	freeDMA((void *)(uintptr_t)s->ring.trbs, s->ring.phys, RING_TRBS * sizeof(struct TRB));
	OSSafeReleaseNULL(s->map);
	OSSafeReleaseNULL(s->mem);
	IOFreeType(s, struct BulkQueue);
}

IOReturn
XHCIController::gatedQueueKeep(OSObject *owner, void *queue, void *slotArg, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct Device *d = &self->devices[(uint32_t)(uintptr_t)slotArg];
	struct BulkQueue *s = (struct BulkQueue *)queue;
	s->next = d->dead;
	d->dead = s;
	return kIOReturnSuccess;
}

void
XHCIController::queueIn(struct BulkQueue *s, uint32_t b)
{
	uint64_t trb = ringPut(&s->ring, s->buffersPhys + (uint64_t)b * s->size, s->size,
	    TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC | TRB_ISP);
	s->owner[(trb - s->ring.phys) / sizeof(struct TRB)] = (uint8_t)b;
}

void
XHCIController::queueEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual)
{
	uint64_t off = trb - s->ring.phys;
	if (off >= (RING_TRBS - 1) * sizeof(struct TRB) || (off % sizeof(struct TRB)) != 0) {
		return;
	}
	uint32_t index = (uint32_t)(off / sizeof(struct TRB));
	uint8_t owner = s->owner[index];
	if (owner == QUEUE_NONE) {
		return;
	}
	s->owner[index] = QUEUE_NONE;
	uint32_t b = owner & (QUEUE_BUFFERS_MAX - 1);
	bool ok = (code == CC_SUCCESS || code == CC_SHORT_PACKET) && residual <= s->size;
	IOReturn status = ok ? kIOReturnSuccess : code == CC_STALL ? kIOReturnNotResponding : kIOReturnIOError;
	if (!ok && !s->halted) {
		s->halted = true;
		IOLog("XHCI: slot %u endpoint 0x%x: bulk queue halted, completion code %u\n", slot, s->ep.address, code);
	}
	if (s->in) {
		if (ok) {
			s->action(s->target, s->buffers + (size_t)b * s->size, s->size - residual, kIOReturnSuccess);
			if (!s->halted) {
				queueIn(s, b);
				ringDoorbell(slot, s->dci);
			}
		} else {
			s->action(s->target, NULL, 0, status);
		}
		return;
	}
	if ((owner & QUEUE_NO_EVENT) && ok) {
		return;
	}
	if (!(s->busy & (1U << b))) {
		return;
	}
	s->busy &= ~(1U << b);
	s->action(s->target, NULL, ok ? s->lengths[b] : 0, status);
}

IOReturn
XHCIController::gatedQueueStart(OSObject *owner, void *queue, void *slotArg, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	struct Device *d = &self->devices[slot];
	d->queues[s->dci] = s;
	if (s->isochAction != NULL) {
		for (uint32_t b = 0; b < s->count; b++) {
			if (!s->in) {
				self->isochCall(s, b);
			}
			self->isochBuffer(s, b);
		}
		self->ringDoorbell(slot, s->dci);
	} else if (s->requestAction == NULL && s->in) {
		for (uint32_t b = 0; b < s->count; b++) {
			self->queueIn(s, b);
		}
		self->ringDoorbell(slot, s->dci);
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::startQueue(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
    OSObject *target, PIEUSBQueueAction action, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (action == NULL || count < 1 || count > QUEUE_BUFFERS_MAX || size < 512 || size > 65536 ||
	    (size & (size - 1)) != 0 || (uint64_t)size * count > QUEUE_BYTES_MAX || (ep->attributes & 3) != 2 ||
	    (ep->maxPacket & 0x7ff) == 0) {
		return kIOReturnBadArgument;
	}
	bool in = (ep->address & 0x80) != 0;
	if (in && size % (ep->maxPacket & 0x7ffU) != 0) {
		return kIOReturnBadArgument;
	}
	uint32_t dci = (ep->address & 0xf) * 2U + (in ? 1 : 0);
	if (dci < 2 || dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	struct BulkQueue *s = IOMallocType(struct BulkQueue);
	s->size = size;
	s->count = count;
	s->dci = dci;
	s->in = in;
	s->ep = *ep;
	s->target = target;
	s->action = action;
	return openQueue(slot, s, size * count, in ? EP_BULK_IN : EP_BULK_OUT, 0, 3072, generation);
}

/* Queues start under cmdLock only, and one that ends meanwhile makes more room. */
bool
XHCIController::roomForEventsLocked(const struct BulkQueue *s)
{
	uint32_t sum = isoch_events(s);
	if (sum == 0) {
		return true;
	}
	return workLoop->runAction(&XHCIController::gatedEventCount, this, &sum) == kIOReturnSuccess &&
	       sum <= ISOCH_EVENTS_MAX;
}

IOReturn
XHCIController::gatedEventCount(OSObject *owner, void *total, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	if (self->isochTimer == NULL) {
		/* A queue could not start again after missed packets. */
		return kIOReturnNoResources;
	}
	for (uint32_t slot = 1; slot <= MAX_SLOTS; slot++) {
		for (uint32_t dci = 2; dci < MAX_DCI; dci++) {
			*(uint32_t *)total += isoch_events(self->devices[slot].queues[dci]);
		}
		/* Their endpoints may still run. */
		for (const struct BulkQueue *s = self->devices[slot].dead; s != NULL; s = s->next) {
			*(uint32_t *)total += isoch_events(s);
		}
	}
	return kIOReturnSuccess;
}

/* Takes s, whose buffers need bytes bytes. */
IOReturn
XHCIController::openQueue(uint32_t slot, struct BulkQueue *s, uint32_t bytes, uint32_t type, uint32_t interval,
    uint32_t avgTRB, uint32_t generation)
{
	struct Device *d = &devices[slot];
	uint32_t dci = s->dci;
	if (d->pipes[dci] != NULL || d->queues[dci] != NULL || (d->bulk[dci] != NULL && s->requestAction == NULL)) {
		freeQueue(s);
		return kIOReturnBusy;
	}
	s->ring.trbs = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &s->ring.phys);
	bytes = s->requestAction != NULL ? (uint32_t)round_page_32(bytes) : bytes;
	s->mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut |
	    kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache |
	    (s->requestAction != NULL ? kIOMemoryKernelUserShared : 0), bytes, PIE_DMA_MASK & ~0xffffULL);
	if (s->mem != NULL) {
		s->mem->performOperation(kIOMemoryIncoherentIOFlush, 0, bytes);
		s->map = s->mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
	}
	uint64_t phys = s->mem != NULL ? s->mem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone) : 0;
	if (s->ring.trbs == NULL || s->map == NULL || !RPiDMAAddress(nub, phys, &s->buffersPhys)) {
		freeQueue(s);
		return kIOReturnNoMemory;
	}
	s->buffers = (uint8_t *)s->map->getVirtualAddress();
	memset(s->owner, QUEUE_NONE, sizeof(s->owner));
	initRing(&s->ring);

	IOReturn ret;
	IOLockLock(cmdLock);
	if (s->requestAction != NULL && current(slot, generation) && d->bulk[dci] != NULL &&
	    stopEndpointLocked(slot, dci) == kIOReturnSuccess) {
		/* Left by a driver that did not stay: whoever opens requests holds the interface. */
		freeBulk(d->bulk[dci]);
		d->bulk[dci] = NULL;
	}
	if (!current(slot, generation)) {
		ret = kIOReturnNoDevice;
	} else if (endpoint_taken(d, dci)) {
		ret = kIOReturnBusy;
	} else if (!roomForEventsLocked(s)) {
		ret = kIOReturnNoResources;
	} else {
		bool configured = (endpointContext(d->outCtx, false, dci)[0] & 7) != 0;
		ret = addEndpointLocked(slot, dci, type, &s->ep, s->ring.phys | 1, interval, avgTRB, configured);
		if (ret == kIOReturnSuccess) {
			if (s->memOut != NULL) {
				s->mem->retain();
				*s->memOut = s->mem;
			}
			workLoop->runAction(&XHCIController::gatedQueueStart, this, s, (void *)(uintptr_t)slot);
		}
	}
	if (ret == kIOReturnTimeout) {
		IOLog("XHCI: slot %u endpoint 0x%x: no answer to configuring a queue; its memory is kept\n", slot,
		    s->ep.address);
		workLoop->runAction(&XHCIController::gatedQueueKeep, this, s, (void *)(uintptr_t)slot);
	}
	IOLockUnlock(cmdLock);
	if (ret != kIOReturnSuccess && ret != kIOReturnTimeout) {
		freeQueue(s);
	}
	return ret;
}

IOReturn
XHCIController::gatedQueueTake(OSObject *owner, void *slotArg, void *dciArg, void *generationArg, void *out)
{
	XHCIController *self = (XHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg, dci = (uint32_t)(uintptr_t)dciArg;
	if (slot == 0 || slot > MAX_SLOTS) {
		return kIOReturnNoDevice;
	}
	struct Device *d = &self->devices[slot];
	if (!d->used || d->generation != (uint32_t)(uintptr_t)generationArg) {
		return kIOReturnNoDevice;
	}
	*(struct BulkQueue **)out = d->queues[dci];
	d->queues[dci] = NULL;
	return kIOReturnSuccess;
}

/* Gives the bandwidth of a stopped endpoint back. Under cmdLock. */
void
XHCIController::dropEndpointLocked(uint32_t slot, uint32_t dci)
{
	struct Device *d = &devices[slot];
	uint8_t last = 1;
	for (uint32_t i = 2; i < MAX_DCI; i++) {
		if (i != dci && (endpointContext(d->outCtx, false, i)[0] & 7) != 0) {
			last = (uint8_t)i;
		}
	}
	bzero(d->inCtx, ctxSize * 33);
	uint32_t *icc = (uint32_t *)(void *)d->inCtx;
	icc[0] = 1U << dci;
	icc[1] = 1U << 0;
	uint32_t *slotIn = slotContext(d->inCtx, true);
	uint32_t *slotOut = slotContext(d->outCtx, false);
	for (int i = 0; i < 8; i++) {
		slotIn[i] = slotOut[i];
	}
	slotIn[0] = (slotIn[0] & ~(0x1fU << 27)) | (uint32_t)last << 27;
	if (commandLocked(d->inPhys, 0, TRB_CONFIGURE_EP << TRB_TYPE_SHIFT | slot << 24, NULL) == kIOReturnSuccess) {
		d->maxDCI = last;
	}
}

IOReturn
XHCIController::stopQueue(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	uint32_t dci = (endpointAddress & 0xf) * 2U + ((endpointAddress & 0x80) ? 1 : 0);
	if (dci < 2 || dci >= MAX_DCI) {
		return current(slot, generation) ? kIOReturnBadArgument : kIOReturnNoDevice;
	}
	struct BulkQueue *s = NULL;
	IOLockLock(cmdLock);
	IOReturn ret = workLoop->runAction(&XHCIController::gatedQueueTake, this, (void *)(uintptr_t)slot,
	    (void *)(uintptr_t)dci, (void *)(uintptr_t)generation, &s);
	if (ret != kIOReturnSuccess || s == NULL) {
		IOLockUnlock(cmdLock);
		return ret != kIOReturnSuccess ? ret : current(slot, generation) ? kIOReturnNotFound : kIOReturnNoDevice;
	}
	ret = stopEndpointLocked(slot, dci);
	bool stopped = ret == kIOReturnSuccess;
	bool live = current(slot, generation);
	if (stopped && live && (s->isochAction != NULL || (s->requestAction != NULL && (s->ep.attributes & 3) == 3))) {
		dropEndpointLocked(slot, dci);
	}
	if (!stopped) {
		if (live) {
			IOLog("XHCI: slot %u endpoint 0x%x: the bulk queue did not stop; it is freed when the device goes\n",
			    slot, endpointAddress);
		}
		workLoop->runAction(&XHCIController::gatedQueueKeep, this, s, (void *)(uintptr_t)slot);
	}
	IOLockUnlock(cmdLock);
	if (stopped) {
		freeQueue(s);
	}
	return !live ? kIOReturnNoDevice : stopped ? kIOReturnSuccess : ret;
}

struct QueueOutArgs {
	uint32_t slot, generation, dci;
	const void *data;
	uint32_t length;
};

IOReturn
XHCIController::gatedQueueOut(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct QueueOutArgs *a = (struct QueueOutArgs *)args;
	if (!self->current(a->slot, a->generation)) {
		return kIOReturnNoDevice;
	}
	struct BulkQueue *s = self->devices[a->slot].queues[a->dci];
	if (s == NULL || s->in || s->isochAction != NULL || s->requestAction != NULL) {
		return kIOReturnNotFound;
	}
	if (s->halted) {
		return kIOReturnNotResponding;
	}
	if (a->length > s->size) {
		return kIOReturnBadArgument;
	}
	uint32_t all = s->count == 32 ? 0xffffffffU : (1U << s->count) - 1;
	uint32_t idle = ~s->busy & all;
	if (idle == 0) {
		return kIOReturnNoResources;
	}
	uint32_t b = (uint32_t)__builtin_ctz(idle);
	uint64_t buffer = s->buffersPhys + (uint64_t)b * s->size;
	bcopy(a->data, s->buffers + (size_t)b * s->size, a->length);
	uint32_t mps = s->ep.maxPacket & 0x7ff;
	uint64_t trb;
	if (a->length > 0 && a->length % mps == 0) {
		trb = self->ringPut(&s->ring, buffer, a->length, TRB_NORMAL << TRB_TYPE_SHIFT);
		s->owner[(trb - s->ring.phys) / sizeof(struct TRB)] = (uint8_t)(b | QUEUE_NO_EVENT);
		trb = self->ringPut(&s->ring, buffer, 0, TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC);
	} else {
		trb = self->ringPut(&s->ring, buffer, a->length, TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC);
	}
	s->owner[(trb - s->ring.phys) / sizeof(struct TRB)] = (uint8_t)b;
	s->lengths[b] = a->length;
	s->busy |= 1U << b;
	self->ringDoorbell(a->slot, a->dci);
	return kIOReturnSuccess;
}

IOReturn
XHCIController::queueOut(uint32_t slot, uint8_t endpointAddress, const void *data, uint32_t length,
    uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (endpointAddress & 0x80) {
		return kIOReturnBadArgument;
	}
	struct QueueOutArgs a = { slot, generation, (endpointAddress & 0xfU) * 2U, data, length };
	if (a.dci < 2 || a.dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	return workLoop->runAction(&XHCIController::gatedQueueOut, this, &a);
}

#pragma mark Requests

#define PART_ZERO       0xff            /* the empty packet at the end */
#define NOOP_EVENT      32              /* one empty TRB in so many has an event */

static IOReturn
request_status(uint32_t code)
{
	return code == CC_STALL ? kIOReturnNotResponding : code == CC_BABBLE ? kIOReturnOverrun : kIOReturnIOError;
}

static uint32_t
endpoint_dci(uint8_t address)
{
	return (address & 0xfU) * 2U + ((address & 0x80) ? 1 : 0);
}

/*
 * A TRB is free once the controller has passed it, not when its request has
 * ended: the TRBs of cancelled requests stay in its way as empty ones.
 */
uint32_t
XHCIController::ringRoom(const struct BulkQueue *s)
{
	return RING_TRBS - 2 - s->used;
}

/* The controller is done with this TRB and with those before it. */
void
XHCIController::ringPassed(struct BulkQueue *s, uint32_t index)
{
	uint32_t n = (index + RING_TRBS - 1 - s->consumer) % (RING_TRBS - 1) + 1;
	if (n <= s->used) {
		s->consumer = (index + 1) % (RING_TRBS - 1);
		s->used -= n;
	}
}

/* The endpoint is stopped, or stands before this TRB. */
void
XHCIController::ringStands(struct BulkQueue *s, uint32_t index)
{
	s->consumer = index;
	s->used = (s->ring.enqueue + RING_TRBS - 1 - index) % (RING_TRBS - 1);
}

/* Writes the requests anew at the start of an empty ring, in their order. The endpoint stands before all of them. */
void
XHCIController::packRing(struct BulkQueue *s, uint32_t from)
{
	uint8_t order[QUEUE_BUFFERS_MAX];
	uint32_t n = 0, seen = 0;
	for (uint32_t k = 0, i = from; k < RING_TRBS - 1; k++, i = i + 1 == RING_TRBS - 1 ? 0 : i + 1) {
		uint32_t b = s->owner[i];
		if (b != QUEUE_NONE && !(seen & (1U << b)) && !(s->cancelling & (1U << b))) {
			seen |= 1U << b;
			order[n++] = (uint8_t)b;
		}
	}
	bzero((void *)(uintptr_t)s->ring.trbs, RING_TRBS * sizeof(struct TRB));
	memset(s->owner, QUEUE_NONE, sizeof(s->owner));
	initRing(&s->ring);
	s->consumer = s->used = 0;
	for (uint32_t i = 0; i < n; i++) {
		putRequest(s, order[i], s->lengths[order[i]], (s->zero & (1U << order[i])) != 0);
	}
}

void
XHCIController::putRequest(struct BulkQueue *s, uint32_t b, uint32_t length, bool zeroPacket)
{
	uint32_t mps = s->ep.maxPacket & 0x7ff, parts = length > REQUEST_PART ? (length + REQUEST_PART - 1) / REQUEST_PART : 1;
	uint64_t buffer = s->buffersPhys + (uint64_t)b * s->size;
	volatile struct TRB *first = NULL;
	for (uint32_t p = 0; p < parts; p++) {
		uint32_t left = length - p * REQUEST_PART, bytes = left > REQUEST_PART ? REQUEST_PART : left;
		bool last = p + 1 == parts;
		uint32_t packets = last ? 0 : (left - bytes + mps - 1) / mps;
		uint64_t trb = ringPut(&s->ring, buffer + p * REQUEST_PART, bytes | (packets < 31 ? packets : 31) << 17,
		    TRB_NORMAL << TRB_TYPE_SHIFT | (last ? 0 : TRB_CHAIN) | (s->in ? TRB_ISP : 0) |
		    (last && !zeroPacket ? TRB_IOC : 0), p == 0);
		uint32_t index = (uint32_t)((trb - s->ring.phys) / sizeof(struct TRB));
		s->owner[index] = (uint8_t)b;
		s->part[index] = (uint8_t)p;
		s->used++;
		if (p == 0) {
			first = &s->ring.trbs[index];
		}
	}
	if (zeroPacket) {
		uint64_t trb = ringPut(&s->ring, buffer, 0, TRB_NORMAL << TRB_TYPE_SHIFT | TRB_IOC);
		uint32_t index = (uint32_t)((trb - s->ring.phys) / sizeof(struct TRB));
		s->owner[index] = (uint8_t)b;
		s->part[index] = PART_ZERO;
		s->used++;
	}
	s->lengths[b] = length;
	s->moved[b] = 0;
	s->busy |= 1U << b;
	s->zero = zeroPacket ? s->zero | 1U << b : s->zero & ~(1U << b);
	__builtin_arm_dmb(0xf);
	first->control = first->control ^ TRB_CYCLE;
	__builtin_arm_dmb(0xf);
}

void
XHCIController::requestEnd(struct BulkQueue *s, uint32_t b, IOReturn status)
{
	if (!(s->busy & (1U << b))) {
		return;
	}
	s->busy &= ~(1U << b);
	s->cancelling &= ~(1U << b);
	for (uint32_t i = 0; i < RING_TRBS; i++) {
		if (s->owner[i] == b) {
			s->owner[i] = QUEUE_NONE;
		}
	}
	s->requestAction(s->target, s->ep.address, b, s->moved[b], status);
}

void
XHCIController::requestEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual)
{
	uint64_t off = trb - s->ring.phys;
	if (off >= (RING_TRBS - 1) * sizeof(struct TRB) || (off % sizeof(struct TRB)) != 0) {
		return;
	}
	uint32_t index = (uint32_t)(off / sizeof(struct TRB)), b = s->owner[index];
	if (code < CC_STOPPED || code > CC_STOPPED_SHORT) {
		ringPassed(s, index);
	}
	if (b == QUEUE_NONE) {
		return;
	}
	bool zero = s->part[index] == PART_ZERO;
	uint32_t before = zero ? s->lengths[b] : s->part[index] * REQUEST_PART;
	uint32_t bytes = zero ? 0 : s->lengths[b] - before > REQUEST_PART ? REQUEST_PART : s->lengths[b] - before;
	if (code >= CC_STOPPED && code <= CC_STOPPED_SHORT) {
		if (code == CC_STOPPED_SHORT) {
			s->moved[b] = residual <= s->lengths[b] ? residual : 0;
		} else {
			s->moved[b] = before + (code == CC_STOPPED && residual <= bytes ? bytes - residual : 0);
		}
		s->begun = code != CC_STOPPED || s->moved[b] != 0;
		return;
	}
	if ((code == CC_SUCCESS || code == CC_SHORT_PACKET) && residual <= bytes) {
		s->moved[b] = before + bytes - residual;
		requestEnd(s, b, kIOReturnSuccess);
		return;
	}
	s->halted = true;
	s->moved[b] = before + (residual <= bytes ? bytes - residual : 0);
	if (code != CC_STALL) {
		IOLog("XHCI: slot %u endpoint 0x%x: a request failed, completion code %u\n", slot, s->ep.address, code);
	}
	requestEnd(s, b, request_status(code));
	for (uint32_t i = 0; i < s->count; i++) {
		requestEnd(s, i, kIOReturnAborted);
	}
}

struct RequestArgs {
	uint32_t slot, generation, dci, buffer, length;
	const uint8_t *setup;
	bool zeroPacket;
};

IOReturn
XHCIController::gatedRequest(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct RequestArgs *a = (struct RequestArgs *)args;
	if (!self->current(a->slot, a->generation)) {
		return kIOReturnNoDevice;
	}
	struct BulkQueue *s = self->devices[a->slot].queues[a->dci];
	if (s == NULL || s->requestAction == NULL) {
		return kIOReturnNotFound;
	}
	if (a->buffer >= s->count || a->length > s->size) {
		return kIOReturnBadArgument;
	}
	if (s->halted) {
		return kIOReturnNotResponding;
	}
	if (s->busy & (1U << a->buffer)) {
		return kIOReturnBusy;
	}
	/* One more than its parts for the empty packet, and one that stays free. */
	if (self->ringRoom(s) < a->length / REQUEST_PART + 3) {
		return kIOReturnNoResources;
	}
	uint32_t mps = s->ep.maxPacket & 0x7ff;
	self->putRequest(s, a->buffer, a->length, a->zeroPacket && !s->in && a->length > 0 && a->length % mps == 0);
	if (!s->paused) {
		self->ringDoorbell(a->slot, a->dci);
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::gatedPause(OSObject *owner, void *queue, void *buffers, void *arg2, void *arg3)
{
	(void)owner;
	(void)arg2;
	(void)arg3;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	s->cancelling = s->busy & (uint32_t)(uintptr_t)buffers;
	if (s->cancelling == 0) {
		return kIOReturnNotFound;
	}
	s->paused = true;
	s->begun = false;
	return kIOReturnSuccess;
}

/*
 * The endpoint is stopped. The TRBs of the requests in cancelling become empty
 * ones. If the endpoint stood in one of them, dequeue is where it goes on. A
 * buffer whose request ended by itself may have a new one, which stays.
 */
IOReturn
XHCIController::gatedCancel(OSObject *owner, void *queue, void *slotArg, void *dequeue, void *arg3)
{
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	self->interruptOccurred(NULL, 0);
	uint32_t which = s->cancelling;
	const uint32_t *epc = self->endpointContext(self->devices[(uint32_t)(uintptr_t)slotArg].outCtx, false, s->dci);
	uint64_t off = (((uint64_t)epc[3] << 32 | epc[2]) & ~0xfULL) - s->ring.phys;
	bool known = off < RING_TRBS * sizeof(struct TRB);
	uint32_t index = known ? (uint32_t)(off / sizeof(struct TRB)) : 0;
	if (index == RING_TRBS - 1) {
		index = 0;
	}
	uint32_t b = s->owner[index], part = s->part[index];
	if (b != QUEUE_NONE && part != 0) {
		/* Stopped between two parts: those before are done. */
		s->begun = true;
		if (part != PART_ZERO && s->moved[b] < part * REQUEST_PART) {
			s->moved[b] = part * REQUEST_PART;
		}
	}
	bool inside = b != QUEUE_NONE && !(which & (1U << b)) && s->begun;
	if (known && !inside && !s->halted && self->ringRoom(s) < RING_TRBS / 2) {
		/* Cancelled requests behind one that waits would fill the ring. */
		self->packRing(s, index);
		*(uint64_t *)dequeue = s->ring.phys | 1;
		return kIOReturnSuccess;
	}
	if (b != QUEUE_NONE && (which & (1U << b))) {
		while (s->owner[index] == b) {
			index = index + 1 == RING_TRBS - 1 ? 0 : index + 1;
			if (index == s->ring.enqueue) {
				break;
			}
		}
		uint32_t cycle = index == s->ring.enqueue ? s->ring.cycle : s->ring.trbs[index].control & TRB_CYCLE;
		*(uint64_t *)dequeue = (s->ring.phys + index * sizeof(struct TRB)) | cycle;
	}
	if (known) {
		self->ringStands(s, index);
	}
	for (uint32_t i = 0; i < RING_TRBS - 1; i++) {
		if (s->owner[i] != QUEUE_NONE && (which & (1U << s->owner[i]))) {
			volatile struct TRB *t = &s->ring.trbs[i];
			t->param = 0;
			t->status = 0;
			/* A few of them tell when they were passed, so that their room comes back without a request. */
			t->control = (t->control & TRB_CYCLE) | TRB_NOOP << TRB_TYPE_SHIFT |
			    (i % NOOP_EVENT == NOOP_EVENT - 1 ? TRB_IOC : 0);
			if (i == RING_TRBS - 2) {
				/* A request that went on after the link. */
				s->ring.trbs[i + 1].control = s->ring.trbs[i + 1].control & ~(uint32_t)TRB_CHAIN;
			}
		}
	}
	__builtin_arm_dmb(0xf);
	return kIOReturnSuccess;
}

IOReturn
XHCIController::gatedCancelled(OSObject *owner, void *queue, void *slotArg, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	uint32_t which = s->cancelling;
	s->paused = false;
	if ((s->busy & ~which) && !s->halted) {
		self->ringDoorbell((uint32_t)(uintptr_t)slotArg, s->dci);
	}
	for (uint32_t b = 0; b < s->count; b++) {
		if (which & (1U << b)) {
			self->requestEnd(s, b, kIOReturnAborted);
		}
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::gatedHalt(OSObject *owner, void *queue, void *halted, void *arg2, void *arg3)
{
	(void)owner;
	(void)arg2;
	(void)arg3;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	if (s->busy != 0) {
		return kIOReturnBusy;
	}
	s->halted = halted != NULL;
	return kIOReturnSuccess;
}

#pragma mark Requests on endpoint 0

void
XHCIController::freeControl(struct ControlPipe *c)
{
	OSSafeReleaseNULL(c->mem);
	IOFreeType(c, struct ControlPipe);
}

void
XHCIController::controlEnd(uint32_t slot, struct ControlPipe *c, IOReturn status)
{
	PIEUSBRequestAction action = c->action;
	OSObject *target = c->target;
	uint32_t moved = c->moved;
	IOLockLock(waitLock);
	c->busy = false;
	IOLockWakeup(waitLock, &devices[slot], false);
	IOLockUnlock(waitLock);
	action(target, 0, 0, moved, status);
}

void
XHCIController::controlEvent(uint32_t slot, struct ControlPipe *c, uint64_t trb, uint32_t code, uint32_t residual)
{
	bool stopped = code >= CC_STOPPED && code <= CC_STOPPED_SHORT;
	if (c->dataTRB != 0 && trb == c->dataTRB) {
		if (code == CC_STOPPED_SHORT) {
			c->moved = residual <= c->length ? residual : 0;
		} else {
			c->moved = code != CC_STOPPED + 1 && residual <= c->length ? c->length - residual : 0;
		}
		c->counted = true;
	} else if (trb == c->statusTRB && !c->counted) {
		c->moved = c->length;
		c->counted = true;
	}
	if (stopped) {
		return;
	}
	if (code == CC_SUCCESS || code == CC_SHORT_PACKET) {
		if (trb == c->statusTRB) {
			controlEnd(slot, c, kIOReturnSuccess);
		}
		return;
	}
	c->halted = true;
	controlEnd(slot, c, request_status(code));
}

bool
XHCIController::restartControlLocked(uint32_t slot)
{
	struct Device *d = &devices[slot];
	bool halted = d->control != NULL && d->control->halted;
	if (!halted && (endpointContext(d->outCtx, false, 1)[0] & 7) != EP_STATE_HALTED) {
		return true;
	}
	uint64_t deq = d->ep0.phys + d->ep0.enqueue * sizeof(struct TRB);
	if (stopEndpointLocked(slot, 1) != kIOReturnSuccess ||
	    commandLocked(deq | d->ep0.cycle, 0, TRB_SET_TR_DEQUEUE << TRB_TYPE_SHIFT | slot << 24 | 1U << 16,
	    NULL) != kIOReturnSuccess) {
		d->broken = true;
		IOLog("XHCI: slot %u: ep0 did not stop; the device takes no more requests\n", slot);
		return false;
	}
	if (d->control != NULL) {
		d->control->halted = false;
	}
	return true;
}

IOReturn
XHCIController::gatedControlEnd(OSObject *owner, void *slotArg, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	self->interruptOccurred(NULL, 0);
	struct ControlPipe *c = self->devices[slot].control;
	if (c->busy) {
		c->halted = true;
		self->controlEnd(slot, c, kIOReturnAborted);
	}
	return kIOReturnSuccess;
}

IOReturn
XHCIController::gatedControlSilence(OSObject *owner, void *control, void *arg1, void *arg2, void *arg3)
{
	(void)owner;
	(void)arg1;
	(void)arg2;
	(void)arg3;
	((struct ControlPipe *)control)->busy = false;
	return kIOReturnSuccess;
}

/* In the gate no action is running, so one that has cleared busy has also returned. */
IOReturn
XHCIController::gatedControlBusy(OSObject *owner, void *control, void *arg1, void *arg2, void *arg3)
{
	(void)owner;
	(void)arg1;
	(void)arg2;
	(void)arg3;
	return ((struct ControlPipe *)control)->busy ? kIOReturnBusy : kIOReturnSuccess;
}

IOReturn
XHCIController::gatedControlTake(OSObject *owner, void *slotArg, void *out, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	struct ControlPipe *c = self->devices[slot].control;
	self->devices[slot].control = NULL;
	if (c != NULL) {
		IOLockLock(self->waitLock);
		c->busy = false;
		IOLockWakeup(self->waitLock, &self->devices[slot], false);
		IOLockUnlock(self->waitLock);
	}
	*(struct ControlPipe **)out = c;
	return kIOReturnSuccess;
}

IOReturn
XHCIController::cancelControlLocked(uint32_t slot)
{
	struct Device *d = &devices[slot];
	if (workLoop->runAction(&XHCIController::gatedControlBusy, this, d->control) == kIOReturnSuccess) {
		return kIOReturnSuccess;
	}
	if (stopEndpointLocked(slot, 1) != kIOReturnSuccess) {
		d->broken = true;
		IOLog("XHCI: slot %u: ep0 did not stop; the device takes no more requests\n", slot);
		return kIOReturnNotResponding;
	}
	workLoop->runAction(&XHCIController::gatedControlEnd, this, (void *)(uintptr_t)slot);
	return restartControlLocked(slot) ? kIOReturnSuccess : kIOReturnNotResponding;
}

IOReturn
XHCIController::gatedControl(OSObject *owner, void *args, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	struct RequestArgs *a = (struct RequestArgs *)args;
	struct Device *d = &self->devices[a->slot];
	struct ControlPipe *c = d->control;
	bool in = (a->setup[0] & 0x80) != 0;
	uint64_t setup = 0;
	for (int i = 0; i < 8; i++) {
		setup |= (uint64_t)a->setup[i] << (8 * i);
	}
	c->length = a->length;
	c->moved = 0;
	c->counted = false;
	c->dataTRB = 0;
	IOLockLock(self->waitLock);
	self->ringPut(&d->ep0, setup, 8, TRB_SETUP << TRB_TYPE_SHIFT | TRB_IDT | (a->length == 0 ? 0 : in ? 3U : 2U) << 16);
	if (a->length > 0) {
		c->dataTRB = self->ringPut(&d->ep0, c->bufferPhys, a->length,
		    TRB_DATA << TRB_TYPE_SHIFT | (in ? TRB_DIR_IN | TRB_ISP : 0));
	}
	c->statusTRB = self->ringPut(&d->ep0, 0, 0,
	    TRB_STATUS << TRB_TYPE_SHIFT | TRB_IOC | ((in && a->length > 0) ? 0 : TRB_DIR_IN));
	c->busy = true;
	IOLockUnlock(self->waitLock);
	self->ringDoorbell(a->slot, 1);
	return kIOReturnSuccess;
}

#pragma mark Requests of PIEUSBDevice

IOReturn
XHCIController::openRequests(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
    OSObject *target, PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	if (action == NULL || buffers == NULL || count < 1 || count > REQUEST_BUFFERS_MAX || size < 64 ||
	    size > REQUEST_SIZE_MAX || (size & (size - 1)) != 0 || size * count > REQUEST_BYTES_MAX) {
		return kIOReturnBadArgument;
	}
	struct Device *d = &devices[slot];
	if ((ep->address & 0xf) == 0) {
		if (ep->address != 0 || count != 1 || size > REQUEST_PART) {
			return kIOReturnBadArgument;
		}
		struct ControlPipe *c = IOMallocType(struct ControlPipe);
		c->size = size;
		c->target = target;
		c->action = action;
		c->mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut |
		    kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache | kIOMemoryKernelUserShared,
		    round_page_32(size), PIE_DMA_MASK & ~0xffffULL);
		uint64_t phys = 0;
		if (c->mem != NULL) {
			c->mem->performOperation(kIOMemoryIncoherentIOFlush, 0, round_page_32(size));
			phys = c->mem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone);
		}
		if (c->mem == NULL || !RPiDMAAddress(nub, phys, &c->bufferPhys)) {
			freeControl(c);
			return kIOReturnNoMemory;
		}
		IOLockLock(cmdLock);
		IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice :
		    d->control != NULL ? kIOReturnBusy : kIOReturnSuccess;
		if (ret == kIOReturnSuccess) {
			c->mem->retain();
			*buffers = c->mem;
			d->control = c;
		}
		IOLockUnlock(cmdLock);
		if (ret != kIOReturnSuccess) {
			freeControl(c);
		}
		return ret;
	}
	bool in = (ep->address & 0x80) != 0, bulk = (ep->attributes & 3) == 2;
	uint32_t mps = ep->maxPacket & 0x7ff, dci = endpoint_dci(ep->address);
	if ((!bulk && (ep->attributes & 3) != 3) || mps == 0 || mps > 1024 || dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	struct BulkQueue *s = IOMallocType(struct BulkQueue);
	s->size = size;
	s->count = count;
	s->dci = dci;
	s->in = in;
	s->ep = *ep;
	s->target = target;
	s->requestAction = action;
	s->memOut = buffers;
	return openQueue(slot, s, size * count, bulk ? (in ? EP_BULK_IN : EP_BULK_OUT) :
	           (in ? EP_INTERRUPT_IN : EP_INTERRUPT_OUT), bulk ? 0 : interrupt_interval(d->speed, ep->interval),
	           bulk ? 3072 : mps, generation);
}

IOReturn
XHCIController::request(uint32_t slot, uint8_t endpointAddress, uint32_t buffer, uint32_t length,
    const uint8_t *setup, bool zeroPacket, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	struct RequestArgs a = { slot, generation, endpoint_dci(endpointAddress), buffer, length, setup, zeroPacket };
	if ((endpointAddress & 0xf) != 0) {
		return setup != NULL ? kIOReturnBadArgument : workLoop->runAction(&XHCIController::gatedRequest, this, &a);
	}
	if (setup == NULL || buffer != 0 || OSReadLittleInt16(setup, 6) != length) {
		return kIOReturnBadArgument;
	}
	IOLockLock(cmdLock);
	struct ControlPipe *c = devices[slot].control;
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : c == NULL ? kIOReturnNotFound :
	    length > c->size ? kIOReturnBadArgument : c->busy ? kIOReturnBusy : kIOReturnSuccess;
	if (ret == kIOReturnSuccess) {
		ret = restartControlLocked(slot) ? workLoop->runAction(&XHCIController::gatedControl, this, &a) :
		    kIOReturnNoDevice;
	}
	IOLockUnlock(cmdLock);
	return ret;
}

IOReturn
XHCIController::cancelRequests(uint32_t slot, uint8_t endpointAddress, uint32_t buffers, uint32_t generation)
{
	uint32_t dci = endpoint_dci(endpointAddress);
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	IOLockLock(cmdLock);
	struct Device *d = &devices[slot];
	if (!current(slot, generation)) {
		IOLockUnlock(cmdLock);
		return kIOReturnNoDevice;
	}
	if ((endpointAddress & 0xf) == 0) {
		IOReturn ret = d->control == NULL ? kIOReturnNotFound :
		    (buffers & 1) == 0 ? kIOReturnSuccess : cancelControlLocked(slot);
		IOLockUnlock(cmdLock);
		return ret;
	}
	struct BulkQueue *s = d->queues[dci];
	if (s == NULL || s->requestAction == NULL) {
		IOLockUnlock(cmdLock);
		return kIOReturnNotFound;
	}
	IOReturn ret = kIOReturnSuccess;
	if (workLoop->runAction(&XHCIController::gatedPause, this, s, (void *)(uintptr_t)buffers) == kIOReturnSuccess) {
		uint64_t deq = 0;
		ret = stopEndpointLocked(slot, dci);
		if (ret == kIOReturnSuccess) {
			workLoop->runAction(&XHCIController::gatedCancel, this, s, (void *)(uintptr_t)slot, &deq);
		}
		if (ret == kIOReturnSuccess && deq != 0) {
			ret = commandLocked(deq, 0, TRB_SET_TR_DEQUEUE << TRB_TYPE_SHIFT | slot << 24 | dci << 16, NULL);
		}
		if (ret == kIOReturnSuccess) {
			workLoop->runAction(&XHCIController::gatedCancelled, this, s, (void *)(uintptr_t)slot);
		} else {
			d->broken = true;
			IOLog("XHCI: slot %u endpoint 0x%x did not stop; the device takes no more requests\n", slot,
			    endpointAddress);
			ret = kIOReturnNotResponding;
		}
	}
	IOLockUnlock(cmdLock);
	return ret;
}

IOReturn
XHCIController::resetRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	uint32_t dci = endpoint_dci(endpointAddress);
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	IOLockLock(cmdLock);
	struct Device *d = &devices[slot];
	if ((endpointAddress & 0xf) == 0) {
		IOReturn state = !current(slot, generation) ? kIOReturnNoDevice : d->control == NULL ? kIOReturnNotFound :
		    workLoop->runAction(&XHCIController::gatedControlBusy, this, d->control);
		IOLockUnlock(cmdLock);
		return state;
	}
	struct BulkQueue *s = current(slot, generation) ? d->queues[dci] : NULL;
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice :
	    s == NULL || s->requestAction == NULL ? kIOReturnNotFound :
	    workLoop->runAction(&XHCIController::gatedHalt, this, s, s);
	if (ret == kIOReturnSuccess) {
		bool bulk = (s->ep.attributes & 3) == 2;
		ret = stopEndpointLocked(slot, dci);
		if (ret == kIOReturnSuccess) {
			bzero((void *)(uintptr_t)s->ring.trbs, RING_TRBS * sizeof(struct TRB));
			memset(s->owner, QUEUE_NONE, sizeof(s->owner));
			initRing(&s->ring);
			s->consumer = s->used = 0;
			__builtin_arm_dmb(0xf);
			ret = addEndpointLocked(slot, dci, bulk ? (s->in ? EP_BULK_IN : EP_BULK_OUT) :
			    (s->in ? EP_INTERRUPT_IN : EP_INTERRUPT_OUT), &s->ep, s->ring.phys | 1,
			    bulk ? 0 : interrupt_interval(d->speed, s->ep.interval), bulk ? 3072 : s->ep.maxPacket & 0x7ff, true);
		}
		if (ret == kIOReturnSuccess) {
			workLoop->runAction(&XHCIController::gatedHalt, this, s, NULL);
		} else {
			d->broken = true;
			IOLog("XHCI: slot %u endpoint 0x%x did not reset; the device takes no more requests\n", slot,
			    endpointAddress);
			ret = kIOReturnNotResponding;
		}
	}
	IOLockUnlock(cmdLock);
	return ret;
}

IOReturn
XHCIController::closeRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	if ((endpointAddress & 0xf) != 0) {
		return stopQueue(slot, endpointAddress, generation);
	}
	if (slot < 1 || slot > MAX_SLOTS) {
		return kIOReturnNoDevice;
	}
	IOLockLock(cmdLock);
	struct Device *d = &devices[slot];
	struct ControlPipe *c = d->used && d->generation == generation ? d->control : NULL;
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice : c == NULL ? kIOReturnNotFound :
	    cancelControlLocked(slot);
	if (ret == kIOReturnSuccess && !restartControlLocked(slot)) {
		ret = kIOReturnNotResponding;
	}
	if (ret == kIOReturnSuccess) {
		workLoop->runAction(&XHCIController::gatedControlTake, this, (void *)(uintptr_t)slot, &c);
		freeControl(c);
	} else if (c != NULL) {
		/* The controller may still use the buffer, which is freed with the device. */
		workLoop->runAction(&XHCIController::gatedControlSilence, this, c);
	}
	IOLockUnlock(cmdLock);
	return ret;
}

IOReturn
XHCIController::resetDevice(uint32_t slot, uint32_t generation)
{
	/* The enumeration thread takes a device away under cmdLock, so this one stays until then. */
	IOLockLock(cmdLock);
	IOReturn ret = !current(slot, generation) ? kIOReturnNoDevice :
	    devices[slot].isHub ? kIOReturnUnsupported : kIOReturnSuccess;
	for (uint32_t hub = devices[slot].parent; ret == kIOReturnSuccess && hub != 0; hub = devices[hub].parent) {
		/* The reset is a request to the hub. */
		ret = current(hub, 0) ? kIOReturnSuccess : kIOReturnNotResponding;
	}
	if (ret == kIOReturnSuccess) {
		devices[slot].renew = true;
	}
	IOLockUnlock(cmdLock);
	if (ret == kIOReturnSuccess) {
		IOLockLock(portLock);
		portsChanged = true;
		IOLockWakeup(portLock, &portsChanged, true);
		IOLockUnlock(portLock);
	}
	return ret;
}

#pragma mark Isochronous queues

void
XHCIController::isochCall(struct BulkQueue *s, uint32_t b)
{
	struct PIEUSBIsochBuffer buffer = {
		.data = s->buffers + (size_t)b * s->packets * s->size, .lengths = &s->packetLengths[b * s->packets],
		.packets = s->packets, .stride = s->size, .size = s->packetSize,
	};
	s->isochAction(s->target, &buffer);
}

/* Queues the packets of a buffer. Its last one raises an interrupt. */
void
XHCIController::isochBuffer(struct BulkQueue *s, uint32_t b)
{
	uint32_t mps = s->ep.maxPacket & 0x7ff;
	for (uint32_t p = 0; p < s->packets; p++) {
		uint32_t index = b * s->packets + p;
		uint32_t length = s->in || s->packetLengths[index] > s->packetSize ? s->packetSize : s->packetLengths[index];
		/* All of its transactions are one burst, of which the last has this many less one. */
		uint32_t last = length > mps ? (length - 1) / mps : 0;
		uint32_t control = TRB_ISOCH << TRB_TYPE_SHIFT | TRB_SIA | last << TRB_TLBPC_SHIFT;
		if (p + 1 == s->packets) {
			control |= TRB_IOC;
		} else if (s->in) {
			control |= TRB_IOC | TRB_BEI;
		}
		ringPut(&s->ring, s->buffersPhys + (uint64_t)index * s->size, length, control | (s->in ? TRB_ISP : 0));
	}
	s->waiting += s->packets;
}

/*
 * Packets end in order. One before the event's without an event of its own
 * was sent, or did not arrive.
 */
void
XHCIController::isochEvent(uint32_t slot, struct BulkQueue *s, uint64_t trb, uint32_t code, uint32_t residual)
{
	uint64_t off = trb - s->ring.phys;
	if (s->stands) {
		return;
	}
	if (code == CC_RING_UNDERRUN || code == CC_RING_OVERRUN) {
		/*
		 * The ring was empty. Either that is older than the last refill and
		 * the queue goes on, or packets were missed without an event and it
		 * stands still. isochCheck tells which.
		 */
		isochWatch(s);
		return;
	}
	if (off >= (RING_TRBS - 1) * sizeof(struct TRB)) {
		/* Packets were missed, and it does not say which. */
		isochWatch(s);
		return;
	}
	uint32_t ended = ((uint32_t)(off / sizeof(struct TRB)) + RING_TRBS - 1 - s->first) % (RING_TRBS - 1) + 1;
	if (ended <= s->waiting) {
		bool ok = (code == CC_SUCCESS || code == CC_SHORT_PACKET) && residual <= s->packetSize;
		isochEnd(slot, s, ended, ok ? s->packetSize - residual : 0);
	}
}

/* Looks later whether the queue stands still. More events do not put that off while no packet ends. */
void
XHCIController::isochWatch(struct BulkQueue *s)
{
	if (s->waiting == 0 || isochTimer == NULL) {
		return;
	}
	if (s->check == 0 || s->ended != s->endedThen) {
		clock_interval_to_deadline(2 * s->span + ISOCH_CHECK_MS, kMillisecondScale, &s->check);
		s->endedThen = s->ended;
	}
	if (!isochPending) {
		isochPending = true;
		isochTimer->setTimeoutMS(ISOCH_CHECK_MS);
	}
}

/* Ends the oldest packets. The last of them has length bytes. One doorbell for all new ones keeps the events few. */
void
XHCIController::isochEnd(uint32_t slot, struct BulkQueue *s, uint32_t ended, uint32_t length)
{
	bool filled = false;
	s->ended += ended;
	while (ended-- > 0) {
		uint32_t b = s->buffer;
		if (s->in) {
			s->packetLengths[b * s->packets + s->packet] = ended == 0 ? length : 0;
		}
		s->first = (s->first + 1) % (RING_TRBS - 1);
		s->waiting--;
		if (++s->packet == s->packets) {
			s->packet = 0;
			s->buffer = (b + 1) % s->count;
			isochCall(s, b);
			isochBuffer(s, b);
			filled = true;
		}
	}
	if (filled) {
		ringDoorbell(slot, s->dci);
	}
}

/*
 * A queue that ended no packet for longer than all of its packets take, after
 * an underrun or packets that were missed, seems to stand still. The time is
 * taken before the events are read, so that a thread that was held up does
 * not count it. The controller may still have the packets: restartQueues
 * takes them back.
 */
void
XHCIController::isochCheck(OSObject *owner, IOTimerEventSource *timer)
{
	XHCIController *self = (XHCIController *)owner;
	bool more = false, stands = false;
	uint64_t now = mach_absolute_time();
	self->isochPending = true;              /* so that no underrun sets the timer now */
	self->interruptOccurred(NULL, 0);
	for (uint32_t slot = 1; slot <= MAX_SLOTS; slot++) {
		for (uint32_t dci = 2; dci < MAX_DCI; dci++) {
			struct BulkQueue *s = self->devices[slot].queues[dci];
			if (s == NULL || s->isochAction == NULL || s->check == 0) {
				continue;
			}
			if (s->ended != s->endedThen) {
				s->check = 0;
			} else if (now >= s->check) {
				s->check = 0;
				s->stands = stands = true;
			} else {
				more = true;
			}
		}
	}
	self->isochPending = more;
	if (more) {
		timer->setTimeoutMS(ISOCH_CHECK_MS);
	}
	if (stands) {
		IOLockLock(self->portLock);
		self->queuesStand = true;
		IOLockWakeup(self->portLock, &self->portsChanged, true);
		IOLockUnlock(self->portLock);
	}
}

IOReturn
XHCIController::gatedStanding(OSObject *owner, void *slotArg, void *dciArg, void *out, void *arg3)
{
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	uint32_t slot = (uint32_t)(uintptr_t)slotArg;
	struct BulkQueue *s = self->devices[slot].queues[(uint32_t)(uintptr_t)dciArg];
	*(struct BulkQueue **)out = s != NULL && s->stands && self->current(slot, 0) ? s : NULL;
	return kIOReturnSuccess;
}

IOReturn
XHCIController::gatedIsochAgain(OSObject *owner, void *queue, void *slotArg, void *arg2, void *arg3)
{
	(void)arg2;
	(void)arg3;
	struct BulkQueue *s = (struct BulkQueue *)queue;
	s->stands = false;
	((XHCIController *)owner)->isochEnd((uint32_t)(uintptr_t)slotArg, s, s->waiting, 0);
	return kIOReturnSuccess;
}

/*
 * Starts timed queues that stand still again. The endpoint is stopped first,
 * and goes on behind the old packets. So the controller has none of them, and
 * their events were read, before their buffers are used again. Under cmdLock
 * nobody else takes the queue.
 */
void
XHCIController::restartQueues(void)
{
	for (uint32_t slot = 1; slot <= MAX_SLOTS; slot++) {
		for (uint32_t dci = 2; dci < MAX_DCI; dci++) {
			struct BulkQueue *s = NULL;
			IOLockLock(cmdLock);
			workLoop->runAction(&XHCIController::gatedStanding, this, (void *)(uintptr_t)slot,
			    (void *)(uintptr_t)dci, &s);
			if (s != NULL) {
				uint64_t next = (s->ring.phys + s->ring.enqueue * sizeof(struct TRB)) | s->ring.cycle;
				bool ok = stopEndpointLocked(slot, dci) == kIOReturnSuccess &&
				    commandLocked(next, 0, TRB_SET_TR_DEQUEUE << TRB_TYPE_SHIFT | slot << 24 | dci << 16,
				    NULL) == kIOReturnSuccess;
				if (ok) {
					workLoop->runAction(&XHCIController::gatedIsochAgain, this, s, (void *)(uintptr_t)slot);
				}
				IOLog("XHCI: slot %u endpoint 0x%x: packets missed, the queue %s\n", slot, s->ep.address,
				    ok ? "starts again" : "did not stop and stays still");
			}
			IOLockUnlock(cmdLock);
		}
	}
}

IOReturn
XHCIController::startIsoch(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t packets, uint32_t count,
    OSObject *target, PIEUSBIsochAction action, uint32_t generation)
{
	if (!current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	uint8_t speed = devices[slot].speed;
	if (!isochronous(speed)) {
		return kIOReturnUnsupported;
	}
	bool in = (ep->address & 0x80) != 0;
	uint32_t dci = (ep->address & 0xf) * 2U + (in ? 1 : 0), mps = ep->maxPacket & 0x7ff;
	uint32_t bytes = mps * (isoch_burst(ep) + 1), room = 64;
	if (action == NULL || packets < 1 || count < 2 || count > QUEUE_BUFFERS_MAX || packets > ISOCH_PACKETS_MAX / count ||
	    (ep->attributes & 3) != 1 || mps == 0 || mps > 1024 || isoch_burst(ep) > (speed == SPEED_HIGH ? 2U : 0U) ||
	    ep->interval < 1 || ep->interval > 16 || dci < 2 || dci >= MAX_DCI) {
		return kIOReturnBadArgument;
	}
	/* A power of two, so that no packet crosses 64 KB. */
	while (room < bytes) {
		room <<= 1;
	}
	if (room * packets * count > QUEUE_BYTES_MAX) {
		return kIOReturnBadArgument;
	}
	struct BulkQueue *s = IOMallocType(struct BulkQueue);
	s->size = room;
	s->packetSize = bytes;
	s->packets = packets;
	s->count = count;
	s->dci = dci;
	s->in = in;
	s->ep = *ep;
	s->target = target;
	s->isochAction = action;
	s->span = (packets * count << (ep->interval - 1U + (speed == SPEED_HIGH ? 0 : 3))) / 8;
	/* In units of 125 us, as a power of two: a full-speed interval counts in ms. */
	return openQueue(slot, s, room * packets * count, in ? EP_ISOCH_IN : EP_ISOCH_OUT,
	           ep->interval - 1U + (speed == SPEED_HIGH ? 0 : 3), bytes, generation);
}

#pragma mark Enumeration

IOReturn
XHCIController::controlReadExact(uint32_t slot, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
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

void
XHCIController::attachPort(uint32_t port, bool reset)
{
	uintptr_t sc = op + OP_PORTSC + 0x10 * (port - 1);
	uint32_t portsc = r32(sc, 0);
	bool again = portRetry[port] != 0;
	portRetry[port] = 0;
	for (int i = 1; reset || !(portsc & PORTSC_PED); i++) {
		reset = false;
		w32(sc, 0, (portsc & ~(PORTSC_PED | PORTSC_CHANGES)) | PORTSC_PR);
		for (int j = 0; j < 100 && !(r32(sc, 0) & PORTSC_PRC); j++) {
			sleepAndMindQueues(5);
		}
		portsc = r32(sc, 0);
		w32(sc, 0, (portsc & ~(PORTSC_PED | PORTSC_CHANGES)) | PORTSC_PRC);
		sleepAndMindQueues(10);
		portsc = r32(sc, 0);
		if (portsc & PORTSC_CSC) {
			return;
		}
		if (!(portsc & PORTSC_PED)) {
			if (!again) {
				IOLog("XHCI: port %u: not enabled after reset %d of %d (0x%08x)%s\n", port, i, PORT_RESETS, portsc,
				    i == PORT_RESETS ? ", now one every 5 s" : "");
			}
			if (again || i == PORT_RESETS) {
				portSlot[port] = 0xffffffff;
				clock_interval_to_deadline(PORT_RETRY_MS, kMillisecondScale, &portRetry[port]);
				return;
			}
			sleepAndMindQueues(PORT_RESET_PAUSE_MS);
			portsc = r32(sc, 0);
			if (!(portsc & PORTSC_CCS) || (portsc & PORTSC_CSC)) {
				return;
			}
		}
	}
	uint8_t speed = (uint8_t)((portsc >> PORTSC_SPEED_SHIFT) & 0xf);
	portSlot[port] = attachDevice((uint8_t)port, 0, 0, speed, 0, 0);
	if (portSlot[port] == 0) {
		portSlot[port] = 0xffffffff;
	}
}

uint32_t
XHCIController::attachDevice(uint8_t rootPort, uint32_t route, uint8_t depth, uint8_t speed, uint32_t parentSlot,
    uint8_t parentPort)
{
	uint32_t slot = 0;
	if (command(0, 0, TRB_ENABLE_SLOT << TRB_TYPE_SHIFT, &slot) != kIOReturnSuccess || slot == 0 ||
	    slot > MAX_SLOTS) {
		return 0;
	}
	struct Device *d = &devices[slot];
	bzero(d, sizeof(*d));
	d->used = true;
	if (++nextGeneration == 0) {
		nextGeneration = 1;
	}
	d->generation = nextGeneration;
	d->port = rootPort;
	d->speed = speed;
	d->route = route;
	d->depth = depth;
	d->parent = parentSlot;
	if (parentSlot != 0) {
		struct Device *parent = &devices[parentSlot];
		if ((speed == SPEED_LOW || speed == SPEED_FULL) && parent->speed == SPEED_HIGH) {
			d->ttSlot = (uint8_t)parentSlot;
			d->ttPort = parentPort;
		} else {
			d->ttSlot = parent->ttSlot;
			d->ttPort = parent->ttPort;
		}
	}
	d->outCtx = (uint8_t *)allocDMA(ctxSize * 32, ctxSize * 32, &d->outPhys);
	d->inCtx = (uint8_t *)allocDMA(ctxSize * 33, 4096, &d->inPhys);
	d->ep0.trbs = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &d->ep0.phys);
	d->ep0Buf = (uint8_t *)allocDMA(4096, 4096, &d->ep0BufPhys);
	if (d->outCtx == NULL || d->inCtx == NULL || d->ep0.trbs == NULL || d->ep0Buf == NULL) {
		IOLog("XHCI: out of DMA memory\n");
		detachDevice(slot);
		return 0;
	}
	initRing(&d->ep0);
	d->maxDCI = 1;
	dcbaa[slot] = d->outPhys;

	uint16_t mps0 = speed == SPEED_SUPER ? 512 : speed == SPEED_HIGH ? 64 : 8;
	uint32_t *icc = (uint32_t *)(void *)d->inCtx;
	icc[1] = 1U << 0 | 1U << 1;
	uint32_t *slotIn = slotContext(d->inCtx, true);
	slotIn[0] = (route & 0xfffff) | (uint32_t)speed << 20 | 1U << 27;
	slotIn[1] = (uint32_t)rootPort << 16;
	slotIn[2] = (uint32_t)d->ttSlot | (uint32_t)d->ttPort << 8;
	uint32_t *ep0 = endpointContext(d->inCtx, true, 1);
	ep0[1] = 3U << 1 | (uint32_t)EP_CONTROL << 3 | (uint32_t)mps0 << 16;
	ep0[2] = (uint32_t)d->ep0.phys | 1;
	ep0[3] = (uint32_t)(d->ep0.phys >> 32);
	ep0[4] = 8;
	if (command(d->inPhys, 0, TRB_ADDRESS_DEVICE << TRB_TYPE_SHIFT | slot << 24, NULL) != kIOReturnSuccess) {
		detachDevice(slot);
		return 0;
	}

	uint8_t dev[18];
	if (controlReadExact(slot, 0x80, 6, 0x0100, 0, 8, dev) != kIOReturnSuccess || dev[0] < 18 || dev[1] != 1) {
		IOLog("XHCI: port %u route %x: no device descriptor\n", rootPort, route);
		detachDevice(slot);
		return 0;
	}
	uint16_t realMPS = dev[7];
	if (speed == SPEED_SUPER) {
		realMPS = dev[7] < 16 ? (uint16_t)(1U << dev[7]) : 0;
	}
	if (realMPS != mps0 && realMPS != 0) {
		bzero(d->inCtx, ctxSize * 33);
		icc[1] = 1U << 1;
		ep0 = endpointContext(d->inCtx, true, 1);
		ep0[1] = 3U << 1 | (uint32_t)EP_CONTROL << 3 | (uint32_t)realMPS << 16;
		command(d->inPhys, 0, TRB_EVALUATE_CONTEXT << TRB_TYPE_SHIFT | slot << 24, NULL);
	}
	uint8_t cfgHead[9];
	uint16_t total = 0;
	if (controlReadExact(slot, 0x80, 6, 0x0100, 0, 18, dev) == kIOReturnSuccess && dev[0] >= 18 && dev[1] == 1 &&
	    controlReadExact(slot, 0x80, 6, 0x0200, 0, 9, cfgHead) == kIOReturnSuccess && cfgHead[0] >= 9 &&
	    cfgHead[1] == 2) {
		total = OSReadLittleInt16(cfgHead, 2);
	}
	if (total > 4096) {
		IOLog("XHCI: port %u route %x: configuration of %u bytes is longer than 4096\n", rootPort, route, total);
		detachDevice(slot);
		return 0;
	}
	if (total < 9) {
		IOLog("XHCI: port %u route %x: descriptors unreadable\n", rootPort, route);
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
	bool ok = false;
	if (length < 9) {
		IOLog("XHCI: port %u route %x: configuration unreadable\n", rootPort, route);
	} else if (controlTransfer(slot, 0x00, 9, cfg[5], 0, 0, NULL, NULL) == kIOReturnSuccess) {
		static const char *const speeds[] = { "?", "full", "low", "high", "super" };
		char where[32];
		if (route != 0) {
			snprintf(where, sizeof(where), "port %u route %x", rootPort, route);
		} else {
			snprintf(where, sizeof(where), "port %u", rootPort);
		}
		IOLog("XHCI: %s: %04x:%04x, class %02x, %s speed, slot %u\n", where,
		    OSReadLittleInt16(dev, 8), OSReadLittleInt16(dev, 10), dev[4],
		    speeds[speed <= 4 ? speed : 0], slot);
		ok = true;
		if (dev[4] == 9) {
			setupHub(slot, cfg, length);
		}
		publishInterfaces(slot, d->generation, d->port, d->route, d->speed, dev, cfg, length);
	}
	IOFreeData(cfg, total);
	if (!ok) {
		detachDevice(slot);
	}
	return ok ? slot : 0;
}

static IOReturn
take_pipes(OSObject *owner, void *device, void *out, void *queuesOut, void *deadOut)
{
	(void)owner;
	struct Device *d = (struct Device *)device;
	struct InterruptPipe **pipes = (struct InterruptPipe **)out;
	struct BulkQueue **queues = (struct BulkQueue **)queuesOut;
	for (uint32_t dci = 0; dci < MAX_DCI; dci++) {
		pipes[dci] = d->pipes[dci];
		d->pipes[dci] = NULL;
		queues[dci] = d->queues[dci];
		d->queues[dci] = NULL;
	}
	*(struct BulkQueue **)deadOut = d->dead;
	d->dead = NULL;
	return kIOReturnSuccess;
}

static IOReturn
keep_pipes(OSObject *owner, void *device, void *in, void *queuesIn, void *deadIn)
{
	(void)owner;
	struct Device *d = (struct Device *)device;
	struct InterruptPipe **pipes = (struct InterruptPipe **)in;
	struct BulkQueue **queues = (struct BulkQueue **)queuesIn;
	struct BulkQueue *dead = (struct BulkQueue *)deadIn;
	for (uint32_t dci = 0; dci < MAX_DCI; dci++) {
		if (pipes[dci] != NULL) {
			pipes[dci]->action = NULL;
			d->pipes[dci] = pipes[dci];
		}
		if (queues[dci] != NULL) {
			queues[dci]->next = dead;
			dead = queues[dci];
		}
	}
	d->dead = dead;
	return kIOReturnSuccess;
}

void
XHCIController::detachDevice(uint32_t slot)
{
	if (slot == 0 || slot > MAX_SLOTS || !devices[slot].used) {
		return;
	}
	struct Device *d = &devices[slot];
	bool again = d->gone;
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
	if (waitTRB != 0 && waitOnDCI != 0 && waitOnSlot == slot) {
		waitCode = CC_GONE;
		waitResidual = 0;
		waitDone = true;
		IOLockWakeup(waitLock, &waitDone, true);
	}
	IOLockWakeup(waitLock, d, false);
	IOLockUnlock(waitLock);
	struct InterruptPipe *pipes[MAX_DCI];
	struct BulkQueue *queues[MAX_DCI];
	struct BulkQueue *dead = NULL;
	IOLockLock(cmdLock);
	workLoop->runAction(&take_pipes, this, d, pipes, queues, &dead);
	struct ControlPipe *control = NULL;
	workLoop->runAction(&XHCIController::gatedControlTake, this, (void *)(uintptr_t)slot, &control);
	bool quiet = !d->timedOut;
	for (uint32_t dci = 1; dci <= d->maxDCI && dci < MAX_DCI && d->outCtx != NULL; dci++) {
		uint32_t state = endpointContext(d->outCtx, false, dci)[0] & 7;
		if ((state == EP_STATE_RUNNING || state == EP_STATE_HALTED || (d->rung & (1U << dci)) != 0) &&
		    stopEndpointLocked(slot, dci) != kIOReturnSuccess) {
			quiet = false;
		}
	}
	IOReturn ret = kIOReturnNotReady;
	if (quiet) {
		workLoop->runAction(&XHCIController::gatedEvents, this);
		ret = commandLocked(0, 0, TRB_DISABLE_SLOT << TRB_TYPE_SHIFT | slot << 24, NULL);
		if (ret == kIOReturnAborted) {
			ret = commandLocked(0, 0, TRB_DISABLE_SLOT << TRB_TYPE_SHIFT | slot << 24, NULL);
		}
	}
	bool disabled = ret == kIOReturnSuccess;
	if (disabled) {
		dcbaa[slot] = 0;
	}
	bool clean = disabled && !d->timedOut;
	bool controllerDead = cmdDead;
	IOLockUnlock(cmdLock);
	if (!clean && !again) {
		IOLog("XHCI: slot %u did not stop cleanly; its memory is kept %s\n", slot,
		    controllerDead ? "because the controller takes no more commands" : "until it does");
	} else if (clean && again) {
		IOLog("XHCI: slot %u stopped; its memory is freed\n", slot);
	}
	while (clean && dead != NULL) {
		struct BulkQueue *next = dead->next;
		freeQueue(dead);
		dead = next;
	}

	terminateInterfaces(slot, d->generation);

	for (uint32_t dci = 0; dci < MAX_DCI && clean; dci++) {
		if (pipes[dci] != NULL) {
			freePipe(pipes[dci]);
		}
		if (queues[dci] != NULL) {
			freeQueue(queues[dci]);
		}
		if (d->bulk[dci] != NULL) {
			freeBulk(d->bulk[dci]);
			d->bulk[dci] = NULL;
		}
	}
	if (clean) {
		freeDMA(d->outCtx, d->outPhys, ctxSize * 32);
		freeDMA(d->inCtx, d->inPhys, ctxSize * 33);
		freeDMA((void *)(uintptr_t)d->ep0.trbs, d->ep0.phys, RING_TRBS * sizeof(struct TRB));
		freeDMA(d->ep0Buf, d->ep0BufPhys, 4096);
		if (control != NULL) {
			freeControl(control);
		}
	}
	IOLockLock(cmdLock);
	if (clean || cmdDead) {
		bzero(d, sizeof(*d));
	} else {
		workLoop->runAction(&keep_pipes, this, d, pipes, queues, dead);
		d->control = control;
		d->isHub = false;
	}
	IOLockUnlock(cmdLock);
}

#pragma mark Hubs

enum {
	HUB_PORT_CONNECTION = 1U << 0, HUB_PORT_ENABLE = 1U << 1, HUB_PORT_LOW_SPEED = 1U << 9,
	HUB_PORT_HIGH_SPEED = 1U << 10,
	HUB_C_PORT_CONNECTION = 1U << 0, HUB_C_PORT_RESET = 1U << 4,
	FEAT_PORT_RESET = 4, FEAT_PORT_POWER = 8, FEAT_C_PORT_CONNECTION = 16, FEAT_C_PORT_ENABLE = 17,
	FEAT_C_PORT_RESET = 20,

	SS_HUB_DESCRIPTOR = 0x2a, SS_SET_HUB_DEPTH = 12,
	SS_C_BH_PORT_RESET = 1U << 5, SS_C_PORT_LINK_STATE = 1U << 6, SS_C_PORT_CONFIG_ERROR = 1U << 7,
	FEAT_C_PORT_LINK_STATE = 25, FEAT_C_PORT_CONFIG_ERROR = 26, FEAT_C_BH_PORT_RESET = 29,
};

void
XHCIController::hubStatusChanged(OSObject *target, const uint8_t *data, uint32_t length)
{
	(void)data;
	(void)length;
	XHCIController *self = OSDynamicCast(XHCIController, target);
	if (self == NULL) {
		return;
	}
	IOLockLock(self->portLock);
	self->portsChanged = true;
	IOLockWakeup(self->portLock, &self->portsChanged, true);
	IOLockUnlock(self->portLock);
}

void
XHCIController::setupHub(uint32_t slot, const uint8_t *cfg, uint32_t cfgLength)
{
	struct Device *d = &devices[slot];
	bool super = d->speed == SPEED_SUPER;
	uint8_t desc[12];
	uint16_t type = super ? SS_HUB_DESCRIPTOR : 0x29;
	uint16_t length = super ? 12 : 9;
	if (controlReadExact(slot, 0xa0, 6, (uint16_t)(type << 8), 0, length, desc) != kIOReturnSuccess ||
	    desc[0] < length || desc[1] != type) {
		IOLog("XHCI: slot %u: no hub descriptor\n", slot);
		return;
	}
	uint8_t ports = desc[2] < HUB_PORTS ? desc[2] : HUB_PORTS;
	uint16_t characteristics = OSReadLittleInt16(desc, 3);
	uint32_t powerDelay = desc[5] * 2U;
	if (super && controlTransfer(slot, 0x20, SS_SET_HUB_DEPTH, d->depth, 0, 0, NULL, NULL) != kIOReturnSuccess) {
		IOLog("XHCI: slot %u: USB 3 hub refused its depth\n", slot);
		return;
	}

	for (uint32_t off = 0; off + 2 <= cfgLength && cfg[off] >= 2; off += cfg[off]) {
		const uint8_t *e = cfg + off;
		if (e[1] == 5 && e[0] >= 7 && (e[2] & 0x80) && (e[2] & 0xf) != 0 && (e[3] & 3) == 3) {
			d->hubStatus.address = e[2];
			d->hubStatus.attributes = e[3];
			d->hubStatus.maxPacket = OSReadLittleInt16(e, 4);
			d->hubStatus.interval = e[6];
			break;
		}
	}

	bzero(d->inCtx, ctxSize * 33);
	uint32_t *icc = (uint32_t *)(void *)d->inCtx;
	icc[1] = 1U << 0;
	uint32_t *slotIn = slotContext(d->inCtx, true);
	uint32_t *slotOut = slotContext(d->outCtx, false);
	for (int i = 0; i < 8; i++) {
		slotIn[i] = slotOut[i];
	}
	slotIn[0] |= 1U << 26;
	slotIn[1] = (slotIn[1] & 0x00ffffffU) | (uint32_t)ports << 24;
	if (d->speed == SPEED_HIGH) {
		slotIn[2] = (slotIn[2] & ~(3U << 16)) | ((characteristics >> 5) & 3U) << 16;
	}
	if (command(d->inPhys, 0, TRB_CONFIGURE_EP << TRB_TYPE_SHIFT | slot << 24, NULL) != kIOReturnSuccess) {
		return;
	}
	for (uint8_t p = 1; p <= ports; p++) {
		controlTransfer(slot, 0x23, 3, FEAT_PORT_POWER, p, 0, NULL, NULL);
	}
	IOSleep(powerDelay > 100 ? powerDelay : 100);
	d->hubPorts = ports;
	d->isHub = true;
	IOLog("XHCI: slot %u: %shub, %u ports\n", slot, super ? "USB 3 " : "", ports);
	if (d->hubStatus.address != 0) {
		startInterruptIn(slot, &d->hubStatus, this, &XHCIController::hubStatusChanged);
	}
}

/* On the enumeration thread, so that a port that needs time does not keep the standing queues of other devices waiting. */
void
XHCIController::sleepAndMindQueues(uint32_t ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
	IOLockLock(portLock);
	for (;;) {
		if (queuesStand && !stopping) {
			queuesStand = false;
			IOLockUnlock(portLock);
			restartQueues();
			IOLockLock(portLock);
		} else if (IOLockSleepDeadline(portLock, &portsChanged, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
			break;
		}
	}
	IOLockUnlock(portLock);
}

bool
XHCIController::readHubPort(uint32_t slot, uint8_t port, uint16_t *status, uint16_t *change)
{
	uint8_t st[4];
	*status = *change = 0;
	if (controlReadExact(slot, 0xa3, 0, 0, port, 4, st) != kIOReturnSuccess) {
		return false;
	}
	*status = OSReadLittleInt16(st, 0);
	*change = OSReadLittleInt16(st, 2);
	return true;
}

bool
XHCIController::resetHubPort(uint32_t slot, uint8_t port, bool super, uint16_t *status, uint16_t *change)
{
	controlTransfer(slot, 0x23, 3, FEAT_PORT_RESET, port, 0, NULL, NULL);
	for (int i = 0; i < 50; i++) {
		sleepAndMindQueues(10);
		if (readHubPort(slot, port, status, change) && (*change & HUB_C_PORT_RESET)) {
			break;
		}
	}
	controlTransfer(slot, 0x23, 1, FEAT_C_PORT_RESET, port, 0, NULL, NULL);
	if (super) {
		controlTransfer(slot, 0x23, 1, FEAT_C_BH_PORT_RESET, port, 0, NULL, NULL);
		controlTransfer(slot, 0x23, 1, FEAT_C_PORT_LINK_STATE, port, 0, NULL, NULL);
	} else {
		controlTransfer(slot, 0x23, 1, FEAT_C_PORT_ENABLE, port, 0, NULL, NULL);
	}
	sleepAndMindQueues(10);
	return readHubPort(slot, port, status, change);
}

void
XHCIController::scanHub(uint32_t slot)
{
	struct Device *d = &devices[slot];
	bool super = d->speed == SPEED_SUPER;
	for (uint8_t p = 1; p <= d->hubPorts; p++) {
		uint8_t st[4];
		if (controlReadExact(slot, 0xa3, 0, 0, p, 4, st) != kIOReturnSuccess) {
			uint8_t child = d->hubChild[p];
			if (child != 0 && child != 0xff && devices[child].renew) {
				if (current(slot, 0)) {
					IOLockLock(portLock);
					portsChanged = true;
					IOLockUnlock(portLock);
				} else {
					/* The hub cannot reset it any more, but its holder was told that it goes. */
					IOLog("XHCI: slot %u port %u: no reset, the hub takes no more requests\n", slot, p);
					d->hubChild[p] = 0;
					detachDevice(child);
				}
			}
			continue;
		}
		uint16_t status = OSReadLittleInt16(st, 0), change = OSReadLittleInt16(st, 2);
		if (change & HUB_C_PORT_CONNECTION) {
			controlTransfer(slot, 0x23, 1, FEAT_C_PORT_CONNECTION, p, 0, NULL, NULL);
		}
		if (super) {
			if (change & SS_C_PORT_LINK_STATE) {
				controlTransfer(slot, 0x23, 1, FEAT_C_PORT_LINK_STATE, p, 0, NULL, NULL);
			}
			if (change & SS_C_PORT_CONFIG_ERROR) {
				controlTransfer(slot, 0x23, 1, FEAT_C_PORT_CONFIG_ERROR, p, 0, NULL, NULL);
			}
			if (change & SS_C_BH_PORT_RESET) {
				controlTransfer(slot, 0x23, 1, FEAT_C_BH_PORT_RESET, p, 0, NULL, NULL);
			}
		}
		bool renew = d->hubChild[p] != 0 && d->hubChild[p] != 0xff && devices[d->hubChild[p]].renew;
		if (d->hubChild[p] != 0 && (!(status & HUB_PORT_CONNECTION) || (change & HUB_C_PORT_CONNECTION) || renew)) {
			uint8_t child = d->hubChild[p];
			d->hubChild[p] = 0;
			if (child != 0xff) {
				IOLog("XHCI: slot %u port %u: %s\n", slot, p, renew ? "reset" : "disconnected");
				detachDevice(child);
			}
		}
		if (!(status & HUB_PORT_CONNECTION)) {
			continue;
		}
		if (d->hubChild[p] != 0 || d->depth >= 5) {
			continue;
		}
		bool enabled = false;
		for (int i = 1;; i++) {
			bool answer = resetHubPort(slot, p, super, &status, &change);
			if (answer && (!(status & HUB_PORT_CONNECTION) || (change & HUB_C_PORT_CONNECTION))) {
				break;
			}
			if (answer && (status & HUB_PORT_ENABLE)) {
				enabled = true;
				break;
			}
			IOLog("XHCI: slot %u port %u: not enabled after reset %d of %d (0x%04x)\n", slot, p, i, PORT_RESETS, status);
			if (!answer || i == PORT_RESETS) {
				d->hubChild[p] = 0xff;
				break;
			}
			sleepAndMindQueues(PORT_RESET_PAUSE_MS);
			if (!readHubPort(slot, p, &status, &change)) {
				d->hubChild[p] = 0xff;
				break;
			}
			if (!(status & HUB_PORT_CONNECTION) || (change & HUB_C_PORT_CONNECTION)) {
				break;
			}
		}
		if (!enabled) {
			continue;
		}
		uint8_t speed = super ? SPEED_SUPER : (status & HUB_PORT_LOW_SPEED) ? SPEED_LOW :
		    (status & HUB_PORT_HIGH_SPEED) ? SPEED_HIGH : SPEED_FULL;
		uint32_t route = d->route | (uint32_t)(p < 15 ? p : 15) << (4 * d->depth);
		uint32_t child = attachDevice(d->port, route, (uint8_t)(d->depth + 1), speed, slot, p);
		d->hubChild[p] = child != 0 ? (uint8_t)child : 0xff;
	}
}

void
XHCIController::scanPorts(void)
{
	for (uint32_t slot = 1; slot <= MAX_SLOTS; slot++) {
		if (devices[slot].used && devices[slot].gone) {
			detachDevice(slot);
		}
	}
	for (uint32_t port = 1; port <= maxPorts && port < 256; port++) {
		uintptr_t sc = op + OP_PORTSC + 0x10 * (port - 1);
		uint32_t portsc = r32(sc, 0);
		if (portsc & PORTSC_CSC) {
			w32(sc, 0, (portsc & ~(PORTSC_PED | PORTSC_CHANGES)) | PORTSC_CSC);
		}
		bool renew = portSlot[port] != 0 && portSlot[port] != 0xffffffff && devices[portSlot[port]].renew;
		if (portSlot[port] != 0 && (!(portsc & PORTSC_CCS) || (portsc & PORTSC_CSC) || renew)) {
			if (portSlot[port] != 0xffffffff) {
				IOLog("XHCI: port %u: %s\n", port, renew ? "reset" : "disconnected");
				detachDevice(portSlot[port]);
			}
			portSlot[port] = 0;
			portRetry[port] = 0;
		}
		bool retry = portRetry[port] != 0 && mach_absolute_time() >= portRetry[port];
		if ((portsc & PORTSC_CCS) && (portSlot[port] == 0 || retry)) {
			attachPort(port, renew);
		}
	}
	for (uint32_t slot = 1; slot <= MAX_SLOTS; slot++) {
		if (devices[slot].used && devices[slot].isHub) {
			scanHub(slot);
		}
	}
}

void
XHCIController::enumerationThread(void *arg, wait_result_t wr)
{
	(void)wr;
	XHCIController *self = (XHCIController *)arg;
	IOSleep(50);
	for (;;) {
		self->scanPorts();
		IOLockLock(self->portLock);
		while (!self->portsChanged && !self->stopping) {
			if (self->queuesStand) {
				self->queuesStand = false;
				IOLockUnlock(self->portLock);
				self->restartQueues();
				IOLockLock(self->portLock);
			} else {
				uint64_t retry = 0;
				for (uint32_t port = 1; port < 256; port++) {
					if (self->portRetry[port] != 0 && (retry == 0 || self->portRetry[port] < retry)) {
						retry = self->portRetry[port];
					}
				}
				if (retry == 0) {
					IOLockSleep(self->portLock, &self->portsChanged, THREAD_UNINT);
				} else if (IOLockSleepDeadline(self->portLock, &self->portsChanged, retry, THREAD_UNINT) == THREAD_TIMED_OUT) {
					self->portsChanged = true;
				}
			}
		}
		self->portsChanged = false;
		bool stop = self->stopping;
		IOLockUnlock(self->portLock);
		if (stop) {
			break;
		}
		IOSleep(100);
	}
	self->release();
}

#pragma mark Controller

bool
XHCIController::resetController(void)
{
	w32(op, OP_USBCMD, r32(op, OP_USBCMD) & ~USBCMD_RS);
	for (int i = 0; i < 200 && !(r32(op, OP_USBSTS) & USBSTS_HCH); i++) {
		IODelay(100);
	}
	w32(op, OP_USBCMD, USBCMD_HCRST);
	for (int i = 0; i < 1000; i++) {
		if (!(r32(op, OP_USBCMD) & USBCMD_HCRST) && !(r32(op, OP_USBSTS) & USBSTS_CNR)) {
			return true;
		}
		IODelay(1000);
	}
	return false;
}

bool
XHCIController::start(IOService *provider)
{
	if (IODTMatchNubWithKeys(provider, "'rockchip,rk3568-dwc3'")) {
		IOLog("XHCI: the RK3566's DWC3 needs its PHY and clocks set up first; not started\n");
		return false;
	}
	if (!super::start(provider)) {
		return false;
	}
	nub = provider;
#if MT8189
	MTKUSBStart usb;
	if (!usb.prepare(provider)) {
		return false;
	}
#endif
	regsMap = provider->mapDeviceMemoryWithIndex(0);
	if (regsMap == NULL) {
		IOLog("XHCI: cannot map the registers\n");
		return false;
	}
	cap = (uintptr_t)regsMap->getVirtualAddress();

	uint32_t capWord = r32(cap, CAP_CAPLENGTH);
	uint32_t capLength = capWord & 0xff, hciVersion = capWord >> 16;
	if (capWord == 0xffffffff || capLength < 0x20 || (capLength & 3) || hciVersion < 0x90 || hciVersion > 0x200) {
		IOLog("XHCI: no xHCI at 0x%llx (capability register 0x%08x)\n", regsMap->getPhysicalAddress(), capWord);
		return false;
	}
	if (IODTMatchNubWithKeys(provider, "'snps,dwc3'") && regsMap->getLength() > DWC3_GCTL + 4) {
		uint32_t gctl = r32(cap, DWC3_GCTL);
		if (((gctl >> 12) & 3) != DWC3_GCTL_PRTCAP_HOST) {
			w32(cap, DWC3_GCTL, (gctl & ~(3U << 12)) | DWC3_GCTL_PRTCAP_HOST << 12);
			IODelay(1000);
		}
		IOLog("XHCI: DWC3 core 0x%08x in host mode\n", r32(cap, DWC3_GSNPSID));
	}
	op = cap + (r32(cap, CAP_CAPLENGTH) & 0xff);
	rt = cap + (r32(cap, CAP_RTSOFF) & ~0x1fU);
	db = cap + (r32(cap, CAP_DBOFF) & ~0x3U);
	uint32_t hcs1 = r32(cap, CAP_HCSPARAMS1), hcs2 = r32(cap, CAP_HCSPARAMS2), hcc1 = r32(cap, CAP_HCCPARAMS1);
	maxSlots = hcs1 & 0xff;
	if (maxSlots > MAX_SLOTS) {
		maxSlots = MAX_SLOTS;
	}
	maxPorts = hcs1 >> 24;
	ctxSize = (hcc1 & (1U << 2)) ? 64 : 32;
	uint32_t scratchpads = ((hcs2 >> 21) & 0x1f) << 5 | (hcs2 >> 27);

	waitLock = IOLockAlloc();
	cmdLock = IOLockAlloc();
	portLock = IOLockAlloc();
	dmaLock = IOLockAlloc();
	devices = IONewZero(struct Device, MAX_SLOTS + 1);
	if (waitLock == NULL || cmdLock == NULL || portLock == NULL || dmaLock == NULL || devices == NULL) {
		return false;
	}

	poolMem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
	    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, POOL_SIZE,
	    PIE_DMA_MASK & ~0xfffULL);
	if (poolMem == NULL) {
		IOLog("XHCI: no DMA memory\n");
		return false;
	}
	poolMem->performOperation(kIOMemoryIncoherentIOFlush, 0, POOL_SIZE);
	poolMap = poolMem->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
	if (poolMap == NULL) {
		return false;
	}
	pool = (uint8_t *)poolMap->getVirtualAddress();
	if (!RPiDMAAddress(provider, poolMem->getPhysicalSegment(0, NULL, kIOMemoryMapperNone), &poolPhys)) {
		IOLog("XHCI: the controller cannot reach its DMA memory\n");
		return false;
	}
	if (poolPhys + POOL_SIZE > (1ULL << 32) && !(hcc1 & 1)) {
		IOLog("XHCI: DMA address 0x%llx needs 64-bit addressing, which the controller lacks\n", poolPhys);
		return false;
	}
	poolUsed = 0;

	if (!resetController()) {
		IOLog("XHCI: controller reset timed out\n");
		return false;
	}

	uint64_t phys;
	dcbaa = (uint64_t *)allocDMA((maxSlots + 1) * sizeof(uint64_t), 64, &phys);
	w64(op, OP_DCBAAP, phys);
	if (scratchpads > 0) {
		uint64_t arrayPhys;
		uint64_t *array = (uint64_t *)allocDMA(scratchpads * sizeof(uint64_t), 64, &arrayPhys);
		for (uint32_t i = 0; array != NULL && i < scratchpads; i++) {
			allocDMA(4096, 4096, &array[i]);
		}
		dcbaa[0] = arrayPhys;
	}
	w32(op, OP_CONFIG, maxSlots);

	cmdRing.trbs = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &cmdRing.phys);
	initRing(&cmdRing);
	w64(op, OP_CRCR, cmdRing.phys | 1);

	events = (volatile struct TRB *)allocDMA(RING_TRBS * sizeof(struct TRB), 4096, &eventsPhys);
	uint64_t erstPhys;
	uint64_t *erst = (uint64_t *)allocDMA(16, 64, &erstPhys);
	if (dcbaa == NULL || cmdRing.trbs == NULL || events == NULL || erst == NULL) {
		return false;
	}
	erst[0] = eventsPhys;
	erst[1] = RING_TRBS;
	eventDequeue = 0;
	eventCycle = 1;
	w32(rt, RT_ERSTSZ, 1);
	w64(rt, RT_ERDP, eventsPhys);
	w64(rt, RT_ERSTBA, erstPhys);
	w32(rt, RT_IMOD, PIE_XHCI_IMOD);
	w32(rt, RT_IMAN, IMAN_IE | IMAN_IP);

	workLoop = IOWorkLoop::workLoop();
	intSource = IOInterruptEventSource::interruptEventSource(this,
	    OSMemberFunctionCast(IOInterruptEventAction, this, &XHCIController::interruptOccurred), provider, 0);
	if (workLoop == NULL || intSource == NULL || workLoop->addEventSource(intSource) != kIOReturnSuccess) {
		IOLog("XHCI: no interrupt\n");
		return false;
	}
	isochTimer = IOTimerEventSource::timerEventSource(this, &XHCIController::isochCheck);
	if (isochTimer != NULL && workLoop->addEventSource(isochTimer) != kIOReturnSuccess) {
		OSSafeReleaseNULL(isochTimer);
	}
	intSource->enable();

	w32(op, OP_USBCMD, USBCMD_RS | USBCMD_INTE);
	IOLog("XHCI: xHCI %x.%02x, %u slots, %u ports, %u-byte contexts, %u scratchpad pages\n",
	    r32(cap, CAP_CAPLENGTH) >> 24, (r32(cap, CAP_CAPLENGTH) >> 16) & 0xff, maxSlots, maxPorts,
	    ctxSize, scratchpads);

	for (uint32_t port = 1; port <= maxPorts; port++) {
		uintptr_t sc = op + OP_PORTSC + 0x10 * (port - 1);
		uint32_t portsc = r32(sc, 0);
		if (!(portsc & PORTSC_PP)) {
			w32(sc, 0, (portsc & ~(PORTSC_PED | PORTSC_CHANGES)) | PORTSC_PP);
		}
	}

	registerService();
	thread_t thread;
	retain();
	if (kernel_thread_start(&XHCIController::enumerationThread, this, &thread) != KERN_SUCCESS) {
		release();
		return false;
	}
	thread_set_thread_name(thread, "XHCI ports");
	thread_deallocate(thread);
#if MT8189
	usb.commit();
#endif
	return true;
}

IOReturn
XHCIController::gatedTimerTake(OSObject *owner, void *out, void *arg1, void *arg2, void *arg3)
{
	(void)arg1;
	(void)arg2;
	(void)arg3;
	XHCIController *self = (XHCIController *)owner;
	*(IOTimerEventSource **)out = self->isochTimer;
	self->isochTimer = NULL;
	return kIOReturnSuccess;
}

void
XHCIController::stop(IOService *provider)
{
	IOLockLock(portLock);
	stopping = true;
	IOLockWakeup(portLock, &portsChanged, false);
	IOLockUnlock(portLock);
	/* Before the controller stops: a queue must not be taken for one that stands still. */
	IOTimerEventSource *timer = NULL;
	if (workLoop != NULL) {
		workLoop->runAction(&XHCIController::gatedTimerTake, this, &timer);
	}
	if (timer != NULL) {
		timer->cancelTimeout();
		workLoop->removeEventSource(timer);
		timer->release();
	}
	w32(op, OP_USBCMD, r32(op, OP_USBCMD) & ~USBCMD_RS);
	if (intSource != NULL) {
		intSource->disable();
		workLoop->removeEventSource(intSource);
	}
	super::stop(provider);
}
