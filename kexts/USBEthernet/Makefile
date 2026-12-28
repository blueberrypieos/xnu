# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors
#
# PIEUSBEthernet.kext: USB Ethernet adapters, on the kernel's USB interfaces
# (<pie/usb.h>, com.blueberrypieos.kpi.platform) and IONetworkingFamily.
# RTLUSBEthernet drives the Realtek RTL8152, RTL8153 and RTL8153B. It is
# OpenBSD's if_ure. AXUSBEthernet drives the ASIX AX88178A, AX88179 and
# AX88179A. It is FreeBSD's if_axge. One binary for all the kernels, checked
# against each one's symbol set.
#
# The kernel package carries it in /System/Library/Extensions. It is not an
# early kext: kextd loads it when an adapter appears.
#
# AXUSBEthernet: after the link changes between 1000 and 100 or 10 Mbit/s, the
# adapter sends nothing until the interface has been down and up once:
#
#   ifconfig enN down
#   ifconfig enN up
#
#   make -C kexts/USBEthernet [KERNEL_BUILD=DIR] [IONETWORKING_KEXT_DIR=DIR] install

PROJECT := USBEthernet
include ../common.mk

IONETWORKING_KEXT_DIR ?= $(PIE)/build/kexts/IONetworkingFamily

KEXT := PIEUSBEthernet
KEXT_SOURCES := AXUSBEthernet.cpp RTLUSBEthernet.cpp
KEXT_CXXFLAGS := -Wall -Werror -Wno-inconsistent-missing-override
KEXT_OBJ := $(OBJ)
KEXT_LIBDIRS := $(IONETWORKING_KEXT_DIR)
include $(TOOLCHAIN)/kext.mk

install: all

.PHONY: install
