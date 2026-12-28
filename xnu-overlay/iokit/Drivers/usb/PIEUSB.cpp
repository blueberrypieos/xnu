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

IOReturn
PIEUSBHost::openRequests(uint32_t slot, const struct PIEUSBEndpoint *ep, uint32_t size, uint32_t count,
    OSObject *target, PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers, uint32_t generation)
{
	(void)ep;
	(void)size;
	(void)count;
	(void)target;
	(void)action;
	(void)buffers;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
PIEUSBHost::request(uint32_t slot, uint8_t endpointAddress, uint32_t buffer, uint32_t length, const uint8_t *setup,
    bool zeroPacket, uint32_t generation)
{
	(void)endpointAddress;
	(void)buffer;
	(void)length;
	(void)setup;
	(void)zeroPacket;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
PIEUSBHost::cancelRequests(uint32_t slot, uint8_t endpointAddress, uint32_t buffers, uint32_t generation)
{
	(void)endpointAddress;
	(void)buffers;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
PIEUSBHost::resetRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	(void)endpointAddress;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
PIEUSBHost::closeRequests(uint32_t slot, uint8_t endpointAddress, uint32_t generation)
{
	(void)endpointAddress;
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

IOReturn
PIEUSBHost::resetDevice(uint32_t slot, uint32_t generation)
{
	return current(slot, generation) ? kIOReturnUnsupported : kIOReturnNoDevice;
}

/* Claims every interface of the device for driver, or none more than it had. claimed gets the new ones. */
IOReturn
PIEUSBHost::claimAll(uint32_t slot, uint32_t generation, IOService *driver, OSArray *claimed)
{
	OSIterator *children = getChildIterator(gIOServicePlane);
	IOReturn ret = children != NULL ? kIOReturnSuccess : kIOReturnNoMemory;
	while (ret == kIOReturnSuccess) {
		OSObject *child = children->getNextObject();
		if (child == NULL) {
			break;
		}
		PIEUSBInterface *intf = OSDynamicCast(PIEUSBInterface, child);
		if (intf == NULL || intf->slot != slot || intf->generation != generation || intf->holder == driver) {
			continue;
		}
		ret = intf->claim(driver);
		if (ret == kIOReturnSuccess && !claimed->setObject(intf)) {
			intf->unclaim(driver);
			ret = kIOReturnNoMemory;
		}
	}
	OSSafeReleaseNULL(children);
	if (ret != kIOReturnSuccess) {
		unclaimAll(claimed, driver);
	}
	return ret;
}

void
PIEUSBHost::unclaimAll(OSArray *claimed, IOService *driver)
{
	for (unsigned i = 0; i < claimed->getCount(); i++) {
		((PIEUSBInterface *)claimed->getObject(i))->unclaim(driver);
	}
	claimed->flushCollection();
}

/* Attached, not registered, and retained; or NULL. */
PIEUSBDevice *
PIEUSBHost::publishDevice(uint32_t slot, uint32_t generation, uint8_t port, uint32_t route, uint8_t speed,
    const uint8_t *dev, const uint8_t *cfg, uint32_t cfgLength)
{
	PIEUSBDevice *device = OSTypeAlloc(PIEUSBDevice);
	if (device == NULL || !device->init()) {
		OSSafeReleaseNULL(device);
		return NULL;
	}
	device->controller = this;
	device->slot = slot;
	device->generation = generation;
	device->setProperty("idVendor", OSReadLittleInt16(dev, 8), 32);
	device->setProperty("idProduct", OSReadLittleInt16(dev, 10), 32);
	device->setProperty("bcdDevice", OSReadLittleInt16(dev, 12), 32);
	device->setProperty("bDeviceClass", dev[4], 32);
	device->setProperty("bDeviceSubClass", dev[5], 32);
	device->setProperty("bDeviceProtocol", dev[6], 32);
	device->setProperty("port", port, 32);
	device->setProperty("route", route, 32);
	device->setProperty("speed", speed, 32);
	device->setProperty("address", slot, 32);
	device->setProperty("session", generation, 32);
	device->setProperty("DeviceDescriptor", const_cast<uint8_t *>(dev), 18);
	device->setProperty("ConfigurationDescriptor", const_cast<uint8_t *>(cfg), cfgLength);
	char loc[8];
	snprintf(loc, sizeof(loc), "%u", slot);
	device->setLocation(loc);
	if (!device->attach(this)) {
		OSSafeReleaseNULL(device);
	}
	return device;
}

void
PIEUSBHost::publishInterfaces(uint32_t slot, uint32_t generation, uint8_t port, uint32_t route, uint8_t speed,
    const uint8_t *dev, const uint8_t *cfg, uint32_t cfgLength)
{
	OSArray *interfaces = OSArray::withCapacity(4);
	if (interfaces == NULL) {
		return;
	}
	PIEUSBDevice *device = publishDevice(slot, generation, port, route, speed, dev, cfg, cfgLength);
	PIEUSBInterface *intf = NULL;
	for (uint32_t off = 0; off + 2 <= cfgLength && cfg[off] >= 2; off += cfg[off]) {
		const uint8_t *desc = cfg + off;
		if (off + desc[0] > cfgLength) {
			break;
		}
		if (desc[1] == 4 && desc[0] >= 9) {
			if (intf != NULL) {
				if (intf->attach(this)) {
					interfaces->setObject(intf);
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
			intf->setProperty("session", generation, 32);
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
			interfaces->setObject(intf);
		}
		intf->release();
	}
	if (device != NULL) {
		device->registerService();
		device->release();
	}
	for (unsigned i = 0; i < interfaces->getCount(); i++) {
		((IOService *)interfaces->getObject(i))->registerService();
	}
	interfaces->release();
}

void
PIEUSBHost::terminateInterfaces(uint32_t slot, uint32_t generation)
{
	OSIterator *children = getChildIterator(gIOServicePlane);
	OSArray *gone = OSArray::withCapacity(4);
	if (children != NULL && gone != NULL) {
		while (OSObject *child = children->getNextObject()) {
			PIEUSBInterface *intf = OSDynamicCast(PIEUSBInterface, child);
			PIEUSBDevice *device = OSDynamicCast(PIEUSBDevice, child);
			if ((intf != NULL && intf->slot == slot && intf->generation == generation) ||
			    (device != NULL && device->slot == slot && device->generation == generation)) {
				gone->setObject(child);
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

PIEUSBInterface *
PIEUSBHost::copyInterface(uint32_t slot, uint32_t generation, uint8_t number)
{
	PIEUSBInterface *found = NULL;
	OSIterator *children = getChildIterator(gIOServicePlane);
	if (children == NULL) {
		return NULL;
	}
	while (OSObject *child = children->getNextObject()) {
		PIEUSBInterface *intf = OSDynamicCast(PIEUSBInterface, child);
		if (intf != NULL && intf->slot == slot && intf->generation == generation && intf->number == number) {
			intf->retain();
			found = intf;
			break;
		}
	}
	children->release();
	return found;
}

PIEUSBDevice *
PIEUSBHost::copyDevice(uint32_t slot, uint32_t generation)
{
	PIEUSBDevice *found = NULL;
	OSIterator *children = getChildIterator(gIOServicePlane);
	if (children == NULL) {
		return NULL;
	}
	while (OSObject *child = children->getNextObject()) {
		PIEUSBDevice *device = OSDynamicCast(PIEUSBDevice, child);
		if (device != NULL && device->slot == slot && device->generation == generation) {
			device->retain();
			found = device;
			break;
		}
	}
	children->release();
	return found;
}

#pragma mark PIEUSBDevice

#undef super
#define super IOService
OSDefineMetaClassAndStructors(PIEUSBDevice, IOService);

PIEUSBInterface *
PIEUSBDevice::copyInterface(uint8_t interfaceNumber)
{
	return controller->copyInterface(slot, generation, interfaceNumber);
}

IOReturn
PIEUSBDevice::openRequests(const struct PIEUSBEndpoint *endpoint, uint32_t size, uint32_t count, OSObject *target,
    PIEUSBRequestAction action, IOBufferMemoryDescriptor **buffers)
{
	return controller->openRequests(slot, endpoint, size, count, target, action, buffers, generation);
}

IOReturn
PIEUSBDevice::request(uint8_t endpointAddress, uint32_t buffer, uint32_t length, const uint8_t *setup, bool zeroPacket)
{
	return controller->request(slot, endpointAddress, buffer, length, setup, zeroPacket, generation);
}

IOReturn
PIEUSBDevice::cancelRequests(uint8_t endpointAddress, uint32_t buffers)
{
	return controller->cancelRequests(slot, endpointAddress, buffers, generation);
}

IOReturn
PIEUSBDevice::resetRequests(uint8_t endpointAddress)
{
	return controller->resetRequests(slot, endpointAddress, generation);
}

IOReturn
PIEUSBDevice::closeRequests(uint8_t endpointAddress)
{
	return controller->closeRequests(slot, endpointAddress, generation);
}

IOReturn
PIEUSBDevice::resetDevice(IOService *driver)
{
	OSArray *claimed = OSArray::withCapacity(4);
	if (claimed == NULL) {
		return kIOReturnNoMemory;
	}
	IOReturn ret = controller->claimAll(slot, generation, driver, claimed);
	if (ret == kIOReturnSuccess) {
		ret = controller->resetDevice(slot, generation);
		if (ret != kIOReturnSuccess) {
			controller->unclaimAll(claimed, driver);
		}
	}
	claimed->release();
	return ret;
}

#pragma mark PIEUSBInterface

#undef super
#define super IOService
OSDefineMetaClassAndStructors(PIEUSBInterface, IOService);

IOReturn
PIEUSBInterface::claim(IOService *driver)
{
	if (driver == NULL) {
		return kIOReturnBadArgument;
	}
	if (holder != driver && (isHeld(driver) || !OSCompareAndSwapPtr(NULL, driver, &holder))) {
		return kIOReturnExclusiveAccess;
	}
	if (isInactive()) {
		unclaim(driver);
		return kIOReturnNoDevice;
	}
	return kIOReturnSuccess;
}

bool
PIEUSBInterface::isHeld(IOService *driver)
{
	IOService *now = holder;
	bool held = now != NULL && now != driver;
	OSIterator *children = getChildIterator(gIOServicePlane);
	if (children == NULL) {
		return true;
	}
	while (OSObject *child = children->getNextObject()) {
		held = held || child != driver;
	}
	children->release();
	return held;
}

void
PIEUSBInterface::unclaim(IOService *driver)
{
	if (driver != NULL) {
		OSCompareAndSwapPtr(driver, NULL, &holder);
	}
}

void
PIEUSBInterface::detachFromChild(IORegistryEntry *child, const IORegistryPlane *plane)
{
	super::detachFromChild(child, plane);
	if (plane == gIOServicePlane) {
		unclaim(OSDynamicCast(IOService, child));
	}
}

PIEUSBInterface *
PIEUSBInterface::copyInterface(uint8_t interfaceNumber)
{
	return controller->copyInterface(slot, generation, interfaceNumber);
}

IOReturn
PIEUSBInterface::getEndpoints(uint8_t alternate, struct PIEUSBEndpoint *list, uint8_t *count)
{
	uint8_t room = *count;
	*count = 0;
	if (isInactive() || !controller->current(slot, generation)) {
		return kIOReturnNoDevice;
	}
	PIEUSBDevice *device = controller->copyDevice(slot, generation);
	if (device == NULL) {
		return kIOReturnNoDevice;
	}
	OSObject *property = device->copyProperty("ConfigurationDescriptor");
	device->release();
	OSData *data = OSDynamicCast(OSData, property);
	const uint8_t *cfg = data != NULL ? (const uint8_t *)data->getBytesNoCopy() : NULL;
	uint32_t length = data != NULL ? data->getLength() : 0;
	bool found = false, inside = false;
	for (uint32_t off = 0; off + 2 <= length && cfg[off] >= 2 && off + cfg[off] <= length; off += cfg[off]) {
		const uint8_t *desc = cfg + off;
		if (desc[1] == 4 && desc[0] >= 9) {
			inside = !found && desc[2] == number && desc[3] == alternate;
			found = found || inside;
		} else if (inside && desc[1] == 5 && desc[0] >= 7 && (desc[2] & 0xf) != 0 && *count < room) {
			struct PIEUSBEndpoint *ep = &list[(*count)++];
			ep->address = desc[2];
			ep->attributes = desc[3];
			ep->maxPacket = OSReadLittleInt16(desc, 4);
			ep->interval = desc[6];
		}
	}
	OSSafeReleaseNULL(property);
	return found ? kIOReturnSuccess : kIOReturnNotFound;
}

IOReturn
PIEUSBInterface::setAlternate(uint8_t alternate, struct PIEUSBEndpoint *list, uint8_t *count)
{
	IOReturn ret = getEndpoints(alternate, list, count);
	return ret != kIOReturnSuccess ? ret : controlRequest(0x01, 11, alternate, number, 0, NULL);
}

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
