# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 The Blueberry Pie OS Authors

export MakeInc_cmd=${SRCROOT}/makedefs/MakeInc.cmd
export MakeInc_def=${SRCROOT}/makedefs/MakeInc.def
export MakeInc_rule=${SRCROOT}/makedefs/MakeInc.rule
export MakeInc_dir=${SRCROOT}/makedefs/MakeInc.dir

include $(MakeInc_cmd)
include $(MakeInc_def)

INSTINC_SUBDIRS = linux

DATAFILES = input.h input-event-codes.h uinput.h

INSTALL_MI_LIST = ${DATAFILES}

INSTALL_MI_DIR = dev/evdev

EXPORT_MI_DIR = dev/evdev

INSTALL_KF_MI_LCL_LIST = evdev.h input.h input-event-codes.h

include $(MakeInc_rule)
include $(MakeInc_dir)
