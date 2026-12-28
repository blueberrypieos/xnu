/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/OSByteOrder.h>

#include "PIEUSB.h"

#pragma mark PIEUSBHost

#undef super
#define super IOService
OSDefineMetaClassAndAbstractStructors(PIEUSBHost, IOService);

IOReturn
PIEUSBHost::startIsoch(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t packets, uint32_t count,
    OSObject *target, PIEUSBIsochAction action, uint32_t generation)
{
	(void)ep;
	(void)packets;
	(void)count;
	(void)target;
	(void)action;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

void
PIEUSBHost::publishInterfaces(uint32_t slot, uint32_t generation, uint8_t port, uint8_t speed, const uint8_t *dev,
    const uint8_t *cfg, uint32_t cfgLength)
{
	PIEUSBInterface *intf = NULL;
	for (uint32_t off = 0; off + 2 <= cfgLength && cfg[off] >= 2; off += cfg[off]) {
		const uint8_t *desc = cfg + off;
		if (off + desc[0] > cfgLength) {
			break;
		}
		if (desc[1] == 4 && desc[0] >= 9) {
			if (intf != NULL) {
				if (intf->attach(this)) {
					intf->registerService();
				}
				OSSafeReleaseNULL(intf);
			}
			if (desc[3] != 0) {
				continue;
			}
			intf = OSTypeAlloc(PIEUSBInterface);
			if (intf == NULL || !intf->init()) {
				OSSafeReleaseNULL(intf);
				continue;
			}
			intf->controller = this;
			intf->slot = slot;
			intf->generation = generation;
			intf->number = desc[2];
			intf->setProperty("idVendor", OSReadLittleInt16(dev, 8), 32);
			intf->setProperty("idProduct", OSReadLittleInt16(dev, 10), 32);
			intf->setProperty("bInterfaceNumber", desc[2], 32);
			intf->setProperty("bInterfaceClass", desc[5], 32);
			intf->setProperty("bInterfaceSubClass", desc[6], 32);
			intf->setProperty("bInterfaceProtocol", desc[7], 32);
			intf->setProperty("port", port, 32);
			intf->setProperty("speed", speed, 32);
			if (isochronous(speed)) {
				intf->setProperty("isochronous", true);
			}
			char loc[8];
			snprintf(loc, sizeof(loc), "%u", desc[2]);
			intf->setLocation(loc);
		} else if (desc[1] == 0x21 && desc[0] >= 9 && intf != NULL && desc[6] == 0x22) {
			intf->setProperty("HIDReportDescriptorLength", OSReadLittleInt16(desc, 7), 32);
		} else if (desc[1] == 5 && desc[0] >= 7 && (desc[2] & 0xf) != 0 && intf != NULL &&
		    intf->numEndpoints < sizeof(intf->endpoints) / sizeof(intf->endpoints[0])) {
			struct PIEUSBEndpoint *ep = &intf->endpoints[intf->numEndpoints++];
			ep->address = desc[2];
			ep->attributes = desc[3];
			ep->maxPacket = OSReadLittleInt16(desc, 4);
			ep->interval = desc[6];
		}
	}
	if (intf != NULL) {
		if (intf->attach(this)) {
			intf->registerService();
		}
		intf->release();
	}
}

void
PIEUSBHost::terminateInterfaces(uint32_t slot, uint32_t generation)
{
	OSIterator *children = getChildIterator(gIOServicePlane);
	OSArray *gone = OSArray::withCapacity(4);
	if (children != NULL && gone != NULL) {
		while (OSObject *child = children->getNextObject()) {
			PIEUSBInterface *intf = OSDynamicCast(PIEUSBInterface, child);
			if (intf != NULL && intf->slot == slot && intf->generation == generation) {
				gone->setObject(intf);
			}
		}
	}
	OSSafeReleaseNULL(children);
	if (gone != NULL) {
		for (unsigned i = 0; i < gone->getCount(); i++) {
			((IOService *)gone->getObject(i))->terminate();
		}
		gone->release();
	}
}

#pragma mark PIEUSBInterface

#undef super
#define super IOService
OSDefineMetaClassAndStructors(PIEUSBInterface, IOService);

IOReturn
PIEUSBInterface::controlRequest(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
    uint16_t wIndex, uint16_t wLength, void *data)
{
	return controller->controlTransfer(slot, bmRequestType, bRequest, wValue, wIndex, wLength, data, NULL,
	           generation);
}

IOReturn
PIEUSBInterface::bulkTransfer(uint8_t endpointAddress, void *data, uint32_t length, uint32_t *actual)
{
	for (unsigned i = 0; i < numEndpoints; i++) {
		if (endpoints[i].address == endpointAddress && (endpoints[i].attributes & 3) == 2) {
			return controller->bulkTransfer(slot, &endpoints[i], data, length, actual, generation);
		}
	}
	return controller->current(slot, generation) ? kIOReturnNotFound : kIOReturnNoDevice;
}

IOReturn
PIEUSBInterface::clearHalt(uint8_t endpointAddress)
{
	IOReturn ret = controlRequest(0x02, 1, 0, endpointAddress, 0, NULL);
	IOReturn reset = controller->resetPipe(slot, endpointAddress, generation);
	return ret != kIOReturnSuccess ? ret : reset;
}

IOReturn
PIEUSBInterface::startInterruptIn(uint8_t endpointAddress, OSObject *target, PIEUSBInterruptAction action)
{
	for (unsigned i = 0; i < numEndpoints; i++) {
		if (endpoints[i].address == endpointAddress && (endpoints[i].attributes & 3) == 3) {
			return controller->startInterruptIn(slot, &endpoints[i], target, action, generation);
		}
	}
	return controller->current(slot, generation) ? kIOReturnNotFound : kIOReturnNoDevice;
}

IOReturn
PIEUSBInterface::startBulkQueue(uint8_t endpointAddress, uint32_t size, uint32_t count, OSObject *target,
    PIEUSBQueueAction action)
{
	for (unsigned i = 0; i < numEndpoints; i++) {
		if (endpoints[i].address == endpointAddress && (endpoints[i].attributes & 3) == 2) {
			return controller->startQueue(slot, &endpoints[i], size, count, target, action, generation);
		}
	}
	return controller->current(slot, generation) ? kIOReturnNotFound : kIOReturnNoDevice;
}

IOReturn
PIEUSBInterface::queueBulkOut(uint8_t endpointAddress, const void *data, uint32_t length)
{
	return controller->queueOut(slot, endpointAddress, data, length, generation);
}

IOReturn
PIEUSBInterface::stopBulkQueue(uint8_t endpointAddress)
{
	return controller->stopQueue(slot, endpointAddress, generation);
}

IOReturn
PIEUSBInterface::startIsochQueue(const struct PIEUSBEndpoint *endpoint, uint32_t packets, uint32_t count,
    OSObject *target, PIEUSBIsochAction action)
{
	if ((endpoint->attributes & 3) != 1) {
		return controller->current(slot, generation) ? kIOReturnBadArgument : kIOReturnNoDevice;
	}
	return controller->startIsoch(slot, endpoint, packets, count, target, action, generation);
}

IOReturn
PIEUSBInterface::stopIsochQueue(uint8_t endpointAddress)
{
	return controller->stopQueue(slot, endpointAddress, generation);
}
