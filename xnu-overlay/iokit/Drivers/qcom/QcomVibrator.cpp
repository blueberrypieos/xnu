/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IOLib.h>
#include <os/atomic_private.h>
#include <sys/sysctl.h>

#include "../../../bsd/dev/evdev/evdev_motor.h"
#include "QcomGCC.h"
#include "QcomPins.h"
#include "QcomRegisters.h"
#include "QcomVibrator.h"

enum {
	MOTOR_CLOCK = 27,
	ENABLE_PIN  = 85,
	CLOCK_PIN   = 136,
	BANK_LINES  = 64,
	PERIOD_NS   = 100000,
	DUTY_LEAST  = 50,
	DUTY_MOST   = 254,
};

static const char kConsumer[] = "QcomVibrator";
static IOService *sEnableBank, *sClockBank;
static IORegistryEntry *sClockPins;
static PieGPIOWriter sEnable;
static QcomGCCState sClocks;
static uint32_t sDuty, sReady, sStopped;

static bool
power(bool on)
{
	return sEnable.write(&sEnable, sEnable.lines, on ? sEnable.lines : 0) == kIOReturnSuccess;
}

void
QcomVibratorOff(void)
{
	os_atomic_store(&sStopped, 1, seq_cst);
	if (os_atomic_load(&sReady, seq_cst)) {
		(void)power(false);
		QcomGCCMotorOff();
		os_atomic_store(&sDuty, 0, relaxed);
	}
}

static bool
output(IOService *bank, unsigned pin, bool high)
{
	return PieGPIOCall(bank, kPieGPIOSetOutput, (void *)(uintptr_t)(pin % BANK_LINES),
	    (void *)(uintptr_t)high, (void *)kConsumer) == kIOReturnSuccess;
}

static void
setMotor(void *, uint16_t level)
{
	unsigned duty = level == 0 ? 0 : DUTY_LEAST + level * (DUTY_MOST - DUTY_LEAST) / 0xFFFFU;
	unsigned previous = os_atomic_load(&sDuty, relaxed);
	if (duty == previous || os_atomic_load(&sStopped, seq_cst)) {
		return;
	}
	bool ok = duty != 0 && sClocks.motorDuty(duty);
	if (ok && previous == 0) {
		QcomGCCBranchEnable(GCC_GP1_CBCR);
		ok = (QcomGCCRead(GCC_GP1_CBCR) & 1) && QcomGCCBranchWait(GCC_GP1_CBCR) &&
		    PieGPIOCall(sClockBank, kPieGPIOSetPinctrl, sClockPins, (void *)kConsumer, NULL) == kIOReturnSuccess &&
		    !os_atomic_load(&sStopped, seq_cst) && power(true);
	}
	if (!ok || os_atomic_load(&sStopped, seq_cst)) {
		bool off = power(false);
		off = output(sClockBank, CLOCK_PIN, false) && off;
		QcomGCCMotorOff();
		sClocks.restore();
		if (!off || duty != 0) {
			IOLog("QcomVibrator: cannot %s motor\n", off ? "drive" : "stop");
		}
		duty = 0;
	}
	os_atomic_store(&sDuty, duty, relaxed);
}

static int
sysctl_vibrator SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int duty = (int)os_atomic_load(&sDuty, relaxed);
	return sysctl_io_number(req, duty, sizeof(duty), NULL, NULL);
}

SYSCTL_DECL(_hw);
SYSCTL_NODE_MANUAL(_hw, OID_AUTO, vibrator, CTLFLAG_RD | CTLFLAG_LOCKED, NULL, "the vibration motor");
SYSCTL_OID_MANUAL(_hw_vibrator, OID_AUTO, duty, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_vibrator, "I", "motor duty out of 255");

static bool
readCells(IORegistryEntry *node, const char *name, uint32_t *cells, unsigned count)
{
	OSData *data = OSDynamicCast(OSData, node->getProperty(name));
	if (data == NULL || data->getLength() != count * 4) {
		return false;
	}
	for (unsigned i = 0; i < count; i++) {
		cells[i] = OSReadBigInt32(data->getBytesNoCopy(), i * 4);
	}
	return true;
}

static bool
readNodes(IORegistryEntry *motor, uint32_t *handle)
{
	IORegistryEntry *source = QcomCopyNode("clk-pwm");
	IORegistryEntry *tlmm = QcomCopyNode("qcom,sm8250-pinctrl");
	IORegistryEntry *gcc = QcomCopyNode("qcom,gcc-sm8250");
	if (gcc == NULL) {
		gcc = QcomCopyNode("qcom,gcc-kona");
	}
	uint32_t pwm[3], pin[3], clock[2], h;
	bool ok = PieGPIOReadPHandle(source, &h) && readCells(motor, "pwms", pwm, 3) &&
	    pwm[0] == h && pwm[1] == 0 && pwm[2] == PERIOD_NS &&
	    PieGPIOReadPHandle(gcc, &h) && readCells(source, "clocks", clock, 2) &&
	    clock[0] == h && clock[1] == MOTOR_CLOCK &&
	    PieGPIOReadPHandle(tlmm, handle) && readCells(motor, "enable-gpios", pin, 3) &&
	    pin[0] == *handle && pin[1] == ENABLE_PIN && pin[2] == 0;
	OSSafeReleaseNULL(source);
	OSSafeReleaseNULL(tlmm);
	OSSafeReleaseNULL(gcc);
	return ok;
}

static bool
startMotor(uint32_t handle)
{
	IOService *pins = PieGPIOCopyController(handle, UINT64_MAX);
	if (pins == NULL) {
		return false;
	}
	pins->release();
	if (!QcomGCCSetUp()) {
		return false;
	}
	sEnableBank = PieGPIOCopyBankController(handle, ENABLE_PIN / BANK_LINES, kPieGPIOWaitNs);
	sClockBank = PieGPIOCopyBankController(handle, CLOCK_PIN / BANK_LINES, kPieGPIOWaitNs);
	sClockPins = QcomPinGroup("gpio136", "gcc_gp1", 8);
	uint32_t enabled = 0;
	bool held = sEnableBank != NULL && sClockBank != NULL && sClockPins != NULL &&
	    !os_atomic_load(&sStopped, seq_cst) &&
	    PieGPIOCall(sEnableBank, kPieGPIOGetValue, (void *)(uintptr_t)(ENABLE_PIN % BANK_LINES),
	    &enabled, NULL) == kIOReturnSuccess && output(sEnableBank, ENABLE_PIN, false);
	if (held && PieGPIOGetWriter(sEnableBank, 1ULL << (ENABLE_PIN % BANK_LINES),
	    kConsumer, &sEnable) == kIOReturnSuccess) {
		bool running = (QcomGCCRead(GCC_GP1_CBCR) & 1) != 0;
		if (output(sClockBank, CLOCK_PIN, false)) {
			QcomGCCMotorOff();
			if (evdev_motor_register(setMotor, NULL)) {
				os_atomic_store(&sReady, 1, seq_cst);
				if (os_atomic_load(&sStopped, seq_cst)) {
					QcomVibratorOff();
				}
				return true;
			}
			if (running) {
				QcomGCCBranchEnable(GCC_GP1_CBCR);
			}
		}
		PieGPIOPutWriter(sEnableBank, &sEnable);
	}
	if (held) {
		if (enabled && !output(sEnableBank, ENABLE_PIN, true)) {
			IOLog("QcomVibrator: cannot restore motor power\n");
		}
		PieGPIOReleaseAll(kConsumer);
	}
	OSSafeReleaseNULL(sClockPins);
	OSSafeReleaseNULL(sEnableBank);
	OSSafeReleaseNULL(sClockBank);
	return false;
}

class QcomVibrator : public IOService
{
	OSDeclareDefaultStructors(QcomVibrator);

	static void startThread(void *arg, wait_result_t);

public:
	virtual bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(QcomVibrator, IOService);

bool
QcomVibrator::start(IOService *provider)
{
	static uint32_t started;
	if (!QcomNodeEnabled(provider) || !IOService::start(provider) ||
	    !os_atomic_cmpxchg(&started, 0, 1, acq_rel)) {
		return false;
	}
	if (!RKStartThread(this, startThread, kConsumer)) {
		os_atomic_store(&started, 0, release);
		IOLog("QcomVibrator: cannot start motor thread\n");
		return false;
	}
	return true;
}

void
QcomVibrator::startThread(void *arg, wait_result_t)
{
	QcomVibrator *self = (QcomVibrator *)arg;
	IOService *motor = self->getProvider();
	uint32_t handle;
	if (motor != NULL && readNodes(motor, &handle) && startMotor(handle)) {
		sysctl_register_oid(&sysctl__hw_vibrator);
		sysctl_register_oid(&sysctl__hw_vibrator_duty);
		self->registerService();
	} else {
		IOLog("QcomVibrator: cannot start motor\n");
	}
	self->release();
	thread_terminate(current_thread());
}
