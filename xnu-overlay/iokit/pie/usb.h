/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/usb.h>: the kernel's USB interfaces, for USB drivers in kexts, from
 * the com.blueberrypieos.kpi.platform symbol set (config/PIE.exports).
 * iokit/Drivers/usb/PIEUSB.cpp implements them for both host controllers.
 *
 * The host controller drivers configure each device's first configuration
 * and publish a PIEUSBInterface for each of its interfaces, alternate
 * setting 0. A driver matches one with IOProviderClass PIEUSBInterface and
 * the properties idVendor, idProduct, bInterfaceNumber, bInterfaceClass,
 * bInterfaceSubClass and bInterfaceProtocol. port and speed say where the
 * device is: speed 1 is full, 2 low, 3 high and 4 super speed. When the
 * device goes, the interface terminates, and every call returns
 * kIOReturnNoDevice. Every call also returns it once ep0 cannot be reset
 * after a failed request, once an endpoint that bulkTransfer uses does not
 * reset, and once the controller takes no more commands: an xHCI
 * controller when a command could neither finish nor be aborted, an EHCI
 * controller when it halts, reports a host system error, or does not stop
 * or start its asynchronous schedule.
 *
 * A kext may call controlRequest, clearHalt, and the bulk and isochronous
 * queue calls.
 * startInterruptIn and bulkTransfer are for the kernel's own drivers; on
 * the EHCI driver's devices startInterruptIn returns kIOReturnUnsupported.
 * startIsochQueue does so too, and for a device faster than high speed. An
 * interface where it works has the property isochronous.
 * Every call but queueBulkOut waits for the device or the controller, so
 * a driver makes them from its own threads, never from an action.
 */

#ifndef _PIE_USB_H_
#define _PIE_USB_H_

#include <IOKit/IOService.h>

class PIEUSBHost;

typedef void (*PIEUSBInterruptAction)(OSObject *target, const uint8_t *data, uint32_t length);

/*
 * A bulk queue's action, on the controller's work loop. On an IN endpoint
 * data holds the length bytes received, until the action returns. On an
 * OUT endpoint data is NULL, and length is the transfer's. A status other
 * than kIOReturnSuccess means the queue has halted. A controller runs one
 * action at a time, under its work loop's gate, whichever thread it runs
 * on. That can be the thread of any call that waits for the device, so an
 * action must not block, wait for the device or take a lock that a driver
 * holds around a call.
 */
typedef void (*PIEUSBQueueAction)(OSObject *target, void *data, uint32_t length, IOReturn status);

/*
 * A buffer of an isochronous queue: packets packets, one for each of the
 * endpoint's service intervals. Packet n starts stride * n bytes into data,
 * holds lengths[n] bytes, and has room for size bytes.
 */
struct PIEUSBIsochBuffer {
	uint8_t *data;
	uint32_t *lengths;
	uint32_t packets, stride, size;
};

/*
 * An isochronous queue's action, under the same rules as a bulk queue's. On
 * an OUT endpoint it writes the next packets and their lengths, for each
 * buffer before the queue starts and again once the buffer was sent. On an
 * IN endpoint the buffer holds what arrived, until the action returns; the
 * length of a packet that was lost is 0.
 */
typedef void (*PIEUSBIsochAction)(OSObject *target, const struct PIEUSBIsochBuffer *buffer);

struct PIEUSBEndpoint {
	uint8_t address;
	uint8_t attributes;
	uint8_t interval;
	uint16_t maxPacket;
};

class PIEUSBInterface : public IOService
{
	OSDeclareDefaultStructors(PIEUSBInterface);

public:
	PIEUSBHost *controller;
	uint32_t slot;
	uint32_t generation;
	uint8_t number;
	uint8_t numEndpoints;
	struct PIEUSBEndpoint endpoints[16];

	/*
	 * After an IN request that returns kIOReturnSuccess, data holds the
	 * bytes the device sent, and the rest of its wLength bytes are zero.
	 */
	IOReturn controlRequest(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
	    uint16_t wIndex, uint16_t wLength, void *data);

	IOReturn startInterruptIn(uint8_t endpointAddress, OSObject *target, PIEUSBInterruptAction action);

	IOReturn bulkTransfer(uint8_t endpointAddress, void *data, uint32_t length, uint32_t *actual);
	IOReturn clearHalt(uint8_t endpointAddress);

	/*
	 * A bulk queue on a bulk endpoint: count buffers, 1 to 32, of size
	 * bytes, a power of two from 512 to 65536, at most 256 KiB in all. On
	 * an IN endpoint size must be a whole number of the endpoint's packets;
	 * each buffer is queued at once and again after its action returns. On
	 * an OUT endpoint queueBulkOut copies a transfer into a free buffer and
	 * queues it, or returns kIOReturnNoResources if all are queued; a
	 * transfer that is a whole number of packets ends with a zero-length
	 * packet. Once stopBulkQueue returns, whatever it returns, the queue's
	 * action is not called again. It returns kIOReturnNotFound when the
	 * endpoint has no queue and the device is present: that is not a
	 * failure, and the endpoint takes a new queue unless an earlier
	 * stopBulkQueue on it failed. After a failed stopBulkQueue the endpoint
	 * takes no new queue until the device goes, and startBulkQueue returns
	 * kIOReturnBusy. kIOReturnTimeout from startBulkQueue means the
	 * controller takes no more commands: every call then returns
	 * kIOReturnNoDevice until a reboot. After any other failure
	 * startBulkQueue may be called again. A restart, after a halt or any
	 * other stop, is always stopBulkQueue, then clearHalt, then
	 * startBulkQueue: startBulkQueue starts the host's data toggle or
	 * sequence number at zero, and clearHalt resets the device's. One queue
	 * per endpoint, and not on an endpoint bulkTransfer uses. target is not
	 * retained: a driver stops its queues before it is freed, and its kext
	 * before it unloads.
	 */
	IOReturn startBulkQueue(uint8_t endpointAddress, uint32_t size, uint32_t count, OSObject *target,
	    PIEUSBQueueAction action);
	IOReturn queueBulkOut(uint8_t endpointAddress, const void *data, uint32_t length);
	IOReturn stopBulkQueue(uint8_t endpointAddress);

	/*
	 * An isochronous queue: count buffers, 2 to 32, of packets packets, at
	 * most 128 packets and 256 KiB in all. A packet takes the endpoint's
	 * size rounded up to a power of two. The endpoint is usually one of an
	 * alternate setting, which endpoints above does not have: the driver
	 * reads it from the configuration descriptor, and sets the alternate
	 * setting before it starts the queue. Such a queue does not halt. What
	 * stopBulkQueue promises holds for stopIsochQueue, and no clearHalt is
	 * needed before the next start. An endpoint that another queue or pipe
	 * has gives kIOReturnBusy, and too many packets in the queues of all
	 * devices together give kIOReturnNoResources.
	 */
	IOReturn startIsochQueue(const struct PIEUSBEndpoint *endpoint, uint32_t packets, uint32_t count,
	    OSObject *target, PIEUSBIsochAction action);
	IOReturn stopIsochQueue(uint8_t endpointAddress);
};

#endif /* _PIE_USB_H_ */
