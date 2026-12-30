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
 * device is: speed 1 is full, 2 low, 3 high and 4 super speed. session is
 * the same number for all interfaces of a device. When the
 * device goes, the interface terminates, and every call returns
 * kIOReturnNoDevice. Every call also returns it once ep0 cannot be reset
 * after a failed request, once an endpoint that bulkTransfer uses does not
 * reset, and once the controller takes no more commands: an xHCI
 * controller when a command could neither finish nor be aborted, an EHCI
 * controller when it halts, reports a host system error, or does not stop
 * or start its asynchronous schedule.
 *
 * A driver claims its interface in start, before its first request, and
 * does not start if that fails. One that also uses other interfaces of the
 * device finds them with copyInterface and claims them too.
 *
 * A kext may call claim, unclaim, copyInterface, isHeld, getEndpoints,
 * setAlternate, controlRequest, clearHalt, and the bulk and isochronous queue calls.
 * startInterruptIn and bulkTransfer are for the kernel's own drivers; on
 * the EHCI driver's devices startInterruptIn returns kIOReturnUnsupported,
 * and so does PIEUSBDevice::openRequests for an interrupt endpoint.
 * startIsochQueue does so too, and for a device faster than high speed. An
 * interface where it works has the property isochronous.
 * Every call but queueBulkOut waits for the device or the controller, so
 * a driver makes them from its own threads, never from an action.
 */

#ifndef _PIE_USB_H_
#define _PIE_USB_H_

#include <IOKit/IOBufferMemoryDescriptor.h>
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
	 * Makes driver the holder of the interface. It returns
	 * kIOReturnExclusiveAccess when there is another holder, or when a
	 * driver other than this one is attached, and kIOReturnNoDevice once
	 * the interface terminates. A second claim of the holder succeeds. The
	 * claim ends with unclaim, and when driver detaches from the interface,
	 * so a driver need not unclaim the interface that it matched. unclaim
	 * does nothing for anyone but the holder.
	 */
	IOReturn claim(IOService *driver);
	void unclaim(IOService *driver);

	/* Whether anyone but driver holds the interface, or a driver other than this one is attached. */
	bool isHeld(IOService *driver);

	/*
	 * The interface of the same device with this bInterfaceNumber, retained,
	 * or NULL. All interfaces of a device are there before a driver starts.
	 */
	PIEUSBInterface *copyInterface(uint8_t interfaceNumber);

	/*
	 * The endpoints of an alternate setting, from the configuration
	 * descriptor. count is the room in list, and then the number of
	 * endpoints in it. It returns kIOReturnNotFound when the interface has no
	 * such setting. setAlternate also makes the device use the setting.
	 * The caller has stopped its queues and closed its pipes on the
	 * interface before.
	 */
	IOReturn getEndpoints(uint8_t alternate, struct PIEUSBEndpoint *list, uint8_t *count);
	IOReturn setAlternate(uint8_t alternate, struct PIEUSBEndpoint *list, uint8_t *count);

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

	virtual void detachFromChild(IORegistryEntry *child, const IORegistryPlane *plane) APPLE_KEXT_OVERRIDE;

private:
	friend class PIEUSBHost;
	IOService *holder;
};

/*
 * A request's action, on the controller's work loop, under the same rules as a
 * bulk queue's. It is called once for each request that was taken, unless
 * the pipe is closed or the device goes first. length is what was
 * transferred. A status of kIOReturnNotResponding means a stall,
 * kIOReturnOverrun that the device sent more than there was room for,
 * kIOReturnAborted that the request was cancelled, and anything else but
 * kIOReturnSuccess that the transfer failed.
 */
typedef void (*PIEUSBRequestAction)(OSObject *target, uint8_t endpointAddress, uint32_t buffer, uint32_t length,
    IOReturn status);

/*
 * A device, beside its interfaces. Its properties say what it is and where:
 * idVendor, idProduct, bcdDevice, bDeviceClass, bDeviceSubClass,
 * bDeviceProtocol, port, route, speed, address, session, DeviceDescriptor
 * and ConfigurationDescriptor. route has four bits for each hub on the way,
 * the one next to the controller lowest: the port of that hub, 15 for a
 * higher one. A controller gives each device that it finds a new session.
 *
 * Its calls are for requests with a length and an end of their own. They wait
 * for the controller, but never for the device, so a silent device
 * holds up nobody else. request on another endpoint than 0 does not wait
 * at all, and an action may call it. The other calls take their turn with
 * bulkTransfer and controlRequest of the kernel's drivers, which do wait for
 * their device, up to 10 and 2 seconds. A controlRequest for this device
 * waits up to 2 seconds for a request on endpoint 0, and then cancels it.
 */
class PIEUSBDevice : public IOService
{
	OSDeclareDefaultStructors(PIEUSBDevice);

public:
	PIEUSBHost *controller;
	uint32_t slot;
	uint32_t generation;

	/* As PIEUSBInterface::copyInterface. */
	PIEUSBInterface *copyInterface(uint8_t interfaceNumber);

	/*
	 * Opens a pipe on a control, bulk or interrupt endpoint, with count
	 * buffers, 1 to 8, of size bytes, a power of two from 64 to 262144, at
	 * most 1 MiB in all. They are in buffers, one after the other, which the
	 * caller releases and may map into a program. Endpoint 0 has one buffer of at
	 * most 65536 bytes. kIOReturnBusy means that the endpoint has a pipe or
	 * a queue already. The caller has claimed the endpoint's interface.
	 * The host's data toggle or sequence number starts at zero: on an
	 * endpoint that was used before, the caller first clears the device's halt.
	 */
	IOReturn openRequests(const struct PIEUSBEndpoint *endpoint, uint32_t size, uint32_t count, OSObject *target,
	    PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers);

	/*
	 * Starts a request with a buffer that has none. On an IN endpoint length
	 * should be a whole number of the endpoint's packets. zeroPacket ends an
	 * OUT transfer that is a whole number of packets with an empty one. setup
	 * is the setup packet for endpoint 0, and NULL for others; its wLength is
	 * length. After a request that failed the pipe is halted: the other
	 * requests end with kIOReturnAborted, and request returns
	 * kIOReturnNotResponding until resetRequests. Endpoint 0 does not need that.
	 * kIOReturnNoResources means that too many cancelled requests stand before
	 * this one; it passes when the controller has gone over them.
	 */
	IOReturn request(uint8_t endpointAddress, uint32_t buffer, uint32_t length, const uint8_t *setup,
	    bool zeroPacket);

	/*
	 * Ends the requests of these buffers, one bit for each. When it returns
	 * kIOReturnSuccess, each has ended, and its action was called. The other
	 * requests of the pipe go on.
	 */
	IOReturn cancelRequests(uint8_t endpointAddress, uint32_t buffers);

	/*
	 * Starts the host's data toggle or sequence number at zero and ends the
	 * halt. The caller clears the device's halt with a request. It returns
	 * kIOReturnBusy while the pipe has requests.
	 */
	IOReturn resetRequests(uint8_t endpointAddress);

	/* Once it returns, whatever it returns, the action is not called again. */
	IOReturn closeRequests(uint8_t endpointAddress);

	/*
	 * Resets the device: it goes, with its interfaces, and is then found as a
	 * new one. driver must hold every interface that has a holder or an
	 * attached driver, else it returns kIOReturnExclusiveAccess. A hub is not
	 * reset, nor is a device whose hub takes no more requests
	 * (kIOReturnNotResponding). The reset begins after the return, and driver then holds all
	 * interfaces. After a failure it holds those that it held before.
	 */
	IOReturn resetDevice(IOService *driver);
};

#endif /* _PIE_USB_H_ */
