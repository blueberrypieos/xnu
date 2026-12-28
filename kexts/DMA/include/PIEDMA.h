/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <PIEDMA.h>: PIEDMA.kext's DMA controllers, for kernel drivers whose
 * device tree nodes name a channel (dmas = <&controller cell>, dma-names).
 *
 * Each controller is a PIEDMAController service whose
 * kPIEDMAPHandleKey property is its device tree node's phandle. A
 * driver calls its platform functions (IOService::callPlatformFunction;
 * <PIEDMAKernel.h> has inline helpers, so no link-time dependency):
 *
 * - kPIEDMAAllocate (PIEDMARequest *): a channel for one direction
 *   between memory and the device's register, paced by the device's
 *   request line (the dmas cell); r->channel is set. kIOReturnNoResources
 *   if every channel is taken.
 * - kPIEDMAStart (channel, uint64_t *pa, uint32_t *length, IOBufferMemoryDescriptor *memory): one
 *   transfer of length bytes from or to CPU physical address pa.
 *   memory is retained until confirmed idle; pa must lie in its physical segment.
 *   pa: physically contiguous, below r->maxAddress, not in the CPU's cache
 *   (an uncached or write-combined mapping, flushed once: the controllers
 *   are not coherent), length at most r->maxLength and a multiple of the
 *   register's width.
 * - kPIEDMAWait (channel, uint64_t *timeoutNs): until it ends:
 *   kIOReturnSuccess, kIOReturnIOError (the controller's error), or
 *   kIOReturnTimeout (it is aborted). Not from the controller's work loop.
 *   kIOReturnNotResponding means unconfirmed quiescence: channel, CBs and
 *   payload pages are quarantined until reboot; do not reuse the peripheral.
 * - kPIEDMARelease (channel): the channel free again (aborted if running).
 *
 * A transfer's channel is the caller's alone: Start and Wait in turn, from
 * one thread at a time.
 *
 * A ring is a transfer to the device without end: the same memory again and
 * again, for sound. A channel has a ring or a transfer, never both: the
 * second is kIOReturnBusy. Release stops a ring as StopRing does, with
 * 50 ms, and fails as it does. A channel that has had a ring keeps to that
 * time also when an action does not return: kIOReturnTimeout. After that,
 * and after kIOReturnNotResponding, channel and memory are still the
 * caller's: call again. While Release is at work a StartRing is
 * kIOReturnBusy.
 *
 * - kPIEDMAStartRing (channel, PIEDMARing *): starts at the memory's first
 *   byte. 2 to 256 periods, 256 KB at most, in whole registers; the memory
 *   as for Start. A small channel takes periods up to 65532 bytes.
 *   kIOReturnUnsupported if the controller, the direction or that channel
 *   cannot do it. memory is retained until the channel is proved idle.
 *   kIOReturnNotResponding: the channel was not idle before it. It is left as
 *   it is, in a quarantine as after StopRing.
 * - kPIEDMARingPosition (channel, uint32_t *offset): the offset in the ring
 *   that the controller reads next, exact to a burst. The device is behind
 *   by what the controller holds. From action or any thread, not from
 *   primary interrupt context. kIOReturnNotOpen if no ring runs, and
 *   kIOReturnUnsupported if the controller or the direction has none: a
 *   driver can ask that before it starts one. A driver that writes into a
 *   ring asks just before it: action may have come late.
 * - kPIEDMAStopRing (channel, uint64_t *timeoutNs): stops at once, not at a
 *   period's end, and answers within timeoutNs, 5 ms or more. The device's
 *   request line may be silent, but the proof then rests on the channel's
 *   HALT or ABORT, which has to end without that line: keep the line alive
 *   until the answer, if you can. The time is not exact: a stop that is not
 *   proved by then takes 0.1 ms more for its last steps, and all of it is
 *   longer if the calling thread loses the CPU. That alone never brings a
 *   quarantine.
 *   kIOReturnSuccess: the channel is proved idle, memory is released, and
 *   action does not run and will not. Also if no ring ran.
 *   kIOReturnNotResponding: not proved, and not reset either. This channel
 *   and its peripheral are in quarantine until reboot; the controller's other
 *   channels go on. Call again: the channel may be idle later, and memory is
 *   then released, but the quarantine stays.
 *   kIOReturnTimeout: action did not return, or another thread's start or
 *   stop did not. Call again.
 *   kIOReturnNotPermitted: from action. Release from there too.
 *
 * action runs on the controller's work loop, a thread that all of its
 * channels share. It may take a lock and wake a thread. It must be short,
 * and not sleep for long or wait for what the thread in StopRing holds.
 * periods is how many ended since the last call, at least 1. A period has
 * ended when its last write is answered. None is forgotten unless the work
 * loop is held up for a whole ring, but one may be counted a call later:
 * RingPosition says where the ring is. If status is kIOReturnIOError the
 * ring has failed: periods is 0, no call follows, and StopRing must still be
 * called.
 */

#ifndef _PIEDMA_H_
#define _PIEDMA_H_

#include <stdint.h>

#define kPIEDMAControllerClass        "PIEDMAController"
#define kPIEDMAPHandleKey             "IODMAPHandle"

#define kPIEDMAAllocate               "PIEDMAAllocate"
#define kPIEDMAControllerQuarantineKey "PIEDMAControllerQuarantined"
#define kPIEDMAPeripheralQuarantineKey "PIEDMAPeripheralQuarantined"
#define kPIEDMAStart                  "PIEDMAStart"
#define kPIEDMAWait                   "PIEDMAWait"
#define kPIEDMARelease                "PIEDMARelease"
#define kPIEDMAStartRing              "PIEDMAStartRing"
#define kPIEDMARingPosition           "PIEDMARingPosition"
#define kPIEDMAStopRing               "PIEDMAStopRing"

#ifdef KERNEL
#include <IOKit/IOReturn.h>

class IOBufferMemoryDescriptor;
class IORegistryEntry;

typedef struct PIEDMARequest {
	/* In. */
	IORegistryEntry *client;        /* the device's node: its reg (its registers' first range) */
	uint32_t cell;                  /* its dmas cell for this direction (the request line; a ring's priorities) */
	uint32_t registerOffset;        /* the data register's offset in the device's registers */
	uint32_t width;                 /* the data register's width in bytes: 1, 2 or 4 */
	uint32_t burst;                 /* the device's burst, in registers' widths (0: 1) */
	bool toDevice;                  /* memory to the device; else the device to memory */
	/* Out. */
	void *channel;
	uint64_t maxAddress;            /* the highest CPU physical address the controller reaches */
	uint32_t maxLength;             /* the longest transfer */
} PIEDMARequest;

typedef void (*PIEDMARingAction)(void *argument, uint32_t periods, IOReturn status);

typedef struct PIEDMARing {
	uint64_t pa;                    /* CPU physical */
	uint32_t length;                /* the whole ring's bytes: a multiple of period */
	uint32_t period;                /* bytes from one call of action to the next */
	IOBufferMemoryDescriptor *memory;       /* holds pa and length */
	PIEDMARingAction action;
	void *argument;
} PIEDMARing;
#endif

#endif /* _PIEDMA_H_ */
