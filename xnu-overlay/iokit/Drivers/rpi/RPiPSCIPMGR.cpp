/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <os/atomic_private.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "RPiPlatform.h"

extern "C" {
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
}

extern "C" char LowResetVectorBase[];
extern "C" void (*pie_cpu_suspend)(bool boot_cpu, uint64_t resume_pa);
extern "C" void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void IOCPUSleepKernel(void);

/*
 * debug.pie_suspend=2 (root), on the RG353V only: the secondary CPUs go
 * off with PSCI CPU_OFF and the system suspends with PSCI SYSTEM_SUSPEND,
 * resuming at the boot CPU's reset vector through pieboot's secondary
 * entry. It returns at once; the suspend runs on a kernel thread.
 * Reading debug.pie_suspend gives 1 from then until the wake is done.
 * debug.pie_suspend_result: the last SYSTEM_SUSPEND result, 1 when the
 * system resumed through the entry, -100 when the suspend did not start
 * because the clock or a driver was not ready, -101 when a wake source
 * fired before the system slept, -1 from an accepted write
 * until the run gives its result. debug.pie_suspend_features:
 * PSCI_FEATURES for SYSTEM_SUSPEND, negative when not supported.
 */
static uint64_t sResumeEntry;
static int sSuspendBusy;
static int64_t sSuspendResult = -1;
static int64_t sSuspendFeatures = PSCI_RET_NOT_SUPPORTED;
static uint32_t sAffinitySpins;
static int sWakeEvent;

#define SUSPEND_NOT_STARTED (-100)
#define SUSPEND_WOKEN       (-101)
#define AFFINITY_MS         1000

#define GICD_CTLR_RWP       (1U << 31)
#define GICD_TYPER          0x004
#define GICD_ISENABLER      0x100
#define GICD_ICENABLER      0x180
#define RK3566_GICD         0xfd400000ULL
#define RK3566_GPIO0_INTID  65
#define RK3566_PMUCRU       0xfdd00000ULL
#define PMUCRU_CLKSEL_CON0  0x100
#define CLK_32K_SEL         0x00c0U
#define RK3566_PMUGRF       0xfdc20000ULL
#define GPIO0A_IOMUX_L      0x000
#define GPIO0_A2_MUX        0x0700U

static volatile uint32_t *sGICD, *sPMUCRU, *sPMUGRF;
static uint32_t sGICDSaved[32];
static unsigned sGICDWords;
static bool sGICDMasked;

static void
gicd_wait(void)
{
	for (uint32_t n = 0; (sGICD[0] & GICD_CTLR_RWP) && n < 10000000; n++) {
	}
}

static void
gicd_mask_for_suspend(void)
{
	if (!sGICD || sGICDMasked) {
		return;
	}
	sGICDWords = (sGICD[GICD_TYPER / 4] & 0x1f) + 1;
	if (sGICDWords > 32) {
		sGICDWords = 32;
	}
	for (unsigned n = 1; n < sGICDWords; n++) {
		uint32_t keep = n == RK3566_GPIO0_INTID / 32 ? 1U << (RK3566_GPIO0_INTID % 32) : 0;
		sGICDSaved[n] = sGICD[GICD_ISENABLER / 4 + n];
		sGICD[GICD_ICENABLER / 4 + n] = sGICDSaved[n] & ~keep;
	}
	gicd_wait();
	sGICDMasked = true;
}

static void
gicd_restore(void)
{
	if (!sGICD || !sGICDMasked) {
		return;
	}
	for (unsigned n = 1; n < sGICDWords; n++) {
		sGICD[GICD_ISENABLER / 4 + n] = sGICDSaved[n];
	}
	gicd_wait();
	sGICDMasked = false;
}

static void
suspend_state_clean(void)
{
	CleanPoC_DcacheRegion((vm_offset_t)&sAffinitySpins, sizeof(sAffinitySpins));
	CleanPoC_DcacheRegion((vm_offset_t)sGICDSaved, sizeof(sGICDSaved));
	CleanPoC_DcacheRegion((vm_offset_t)&sGICDWords, sizeof(sGICDWords));
	CleanPoC_DcacheRegion((vm_offset_t)&sGICDMasked, sizeof(sGICDMasked));
	CleanPoC_DcacheRegion((vm_offset_t)&sSuspendResult, sizeof(sSuspendResult));
}

static bool
root_is(const char *compatible)
{
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	bool found = false;
	if (root) {
		OSData *data = OSDynamicCast(OSData, root->getProperty("compatible"));
		if (data) {
			const char *p = (const char *)data->getBytesNoCopy();
			unsigned len = data->getLength(), clen = (unsigned)strlen(compatible);
			for (unsigned i = 0; i + clen <= len; i++) {
				if ((i == 0 || p[i - 1] == 0) && strncmp(p + i, compatible, clen) == 0 &&
				    (i + clen == len || p[i + clen] == 0)) {
					found = true;
					break;
				}
			}
		}
		root->release();
	}
	return found;
}

static void
psci_cpu_suspend(bool boot_cpu, uint64_t resume_pa)
{
	if (!boot_cpu) {
		rpi_psci_call(PSCI_0_2_FN_CPU_OFF, 0, 0, 0);
		return;
	}

	const ml_topology_info *topology = ml_get_topology_info();
	uint32_t spins = 0;
	uint64_t deadline;
	nanoseconds_to_absolutetime((uint64_t)AFFINITY_MS * NSEC_PER_MSEC, &deadline);
	deadline += mach_absolute_time();
	for (unsigned i = 0; i < topology->num_cpus; i++) {
		if (topology->cpus[i].cpu_id == topology->boot_cpu->cpu_id) {
			continue;
		}
		while (rpi_psci_call(PSCI_0_2_FN64_AFFINITY_INFO, topology->cpus[i].phys_id, 0, 0) != PSCI_AFFINITY_OFF) {
			spins++;
			if (mach_absolute_time() >= deadline) {
				panic("RPiPSCIPMGR: CPU %u did not go off for a suspend", topology->cpus[i].cpu_id);
			}
		}
	}
	sAffinitySpins = spins;
	if (os_atomic_load(&sWakeEvent, acquire)) {
		sSuspendResult = SUSPEND_WOKEN;
		return;
	}

	uint64_t cntv = __builtin_arm_rsr64("CNTV_CTL_EL0"), cntp = __builtin_arm_rsr64("CNTP_CTL_EL0");
	__builtin_arm_wsr64("CNTV_CTL_EL0", 0);
	__builtin_arm_wsr64("CNTP_CTL_EL0", 0);
	__builtin_arm_isb(0xf);
	gicd_mask_for_suspend();
	__builtin_arm_dsb(0xf);
	__builtin_arm_isb(0xf);

	sSuspendResult = 1;
	suspend_state_clean();
	int64_t ret;
	if (sResumeEntry) {
		ret = rpi_psci_call(PSCI_1_0_FN64_SYSTEM_SUSPEND, sResumeEntry, resume_pa, 0);
	} else {
		ret = rpi_psci_call(PSCI_1_0_FN64_SYSTEM_SUSPEND, resume_pa, 0, 0);
	}
	__builtin_arm_isb(0xf);
	sSuspendResult = ret;
	gicd_restore();
	__builtin_arm_wsr64("CNTV_CTL_EL0", cntv);
	__builtin_arm_wsr64("CNTP_CTL_EL0", cntp);
	__builtin_arm_isb(0xf);
}

static void
suspend_run(void *, wait_result_t)
{
	IOLog("RPiPSCIPMGR: suspend\n");
	os_atomic_store(&sWakeEvent, 0, release);
	const char *refused = NULL;
	if (!rpi_suspend_hooks(true)) {
		refused = "a driver was not ready";
	} else if (!rpi_rtc_anchor()) {
		rpi_suspend_hooks(false);
		refused = "the board clock cannot be read";
	}
	if (refused != NULL) {
		IOLog("RPiPSCIPMGR: no suspend: %s\n", refused);
		sSuspendResult = SUSPEND_NOT_STARTED;
		os_atomic_store(&sSuspendBusy, 0, release);
		return;
	}
	IOSleep(1000);
	uint32_t clk32k = sPMUCRU ? sPMUCRU[PMUCRU_CLKSEL_CON0 / 4] : 0;
	uint32_t a2mux = sPMUGRF ? sPMUGRF[GPIO0A_IOMUX_L / 4] : 0;
	pie_cpu_suspend = psci_cpu_suspend;
	IOCPUSleepKernel();
	IOService::getPMRootDomain()->stop_watchdog_timer();
	pie_cpu_suspend = NULL;
	gicd_restore();
	if (sPMUCRU) {
		sPMUCRU[PMUCRU_CLKSEL_CON0 / 4] = CLK_32K_SEL << 16 | (clk32k & CLK_32K_SEL);
	}
	if (sPMUGRF) {
		sPMUGRF[GPIO0A_IOMUX_L / 4] = GPIO0_A2_MUX << 16 | (a2mux & GPIO0_A2_MUX);
	}
	clock_wakeup_calendar();
	if (!rpi_suspend_hooks(false)) {
		IOLog("RPiPSCIPMGR: a wake hook did not do its part\n");
	}
	IOLog("RPiPSCIPMGR: resumed: SYSTEM_SUSPEND %lld, %u spins\n", sSuspendResult, sAffinitySpins);
	os_atomic_store(&sSuspendBusy, 0, release);
}

void
rpi_suspend_wake(void)
{
	os_atomic_store(&sWakeEvent, 1, release);
}

static int
sysctl_suspend SYSCTL_HANDLER_ARGS
{
	int value = os_atomic_load(&sSuspendBusy, acquire), changed = 0;
	int err = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (err || !changed) {
		return err;
	}
	if (value != 2) {
		return EINVAL;
	}
	if (!sGICD || sSuspendFeatures < 0) {
		return ENOTSUP;
	}
	if (!os_atomic_cmpxchg(&sSuspendBusy, 0, 1, acq_rel)) {
		return EBUSY;
	}
	sSuspendResult = -1;
	thread_t thread;
	if (kernel_thread_start(suspend_run, NULL, &thread) != KERN_SUCCESS) {
		os_atomic_store(&sSuspendBusy, 0, release);
		return ENOMEM;
	}
	thread_set_thread_name(thread, "PIE suspend");
	thread_deallocate(thread);
	return 0;
}

static int
sysctl_suspend_value SYSCTL_HANDLER_ARGS
{
	int64_t value = arg2 ? sSuspendFeatures : sSuspendResult;
	return sysctl_io_number(req, value, sizeof(value), NULL, NULL);
}

SYSCTL_OID_MANUAL(_debug, OID_AUTO, pie_suspend, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_suspend, "I", "2 suspends the system");
SYSCTL_OID_MANUAL(_debug, OID_AUTO, pie_suspend_result, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_suspend_value, "Q", "last SYSTEM_SUSPEND result");
SYSCTL_OID_MANUAL(_debug, OID_AUTO, pie_suspend_features, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 1,
    sysctl_suspend_value, "Q", "PSCI_FEATURES for SYSTEM_SUSPEND");

enum { IDLE_LATENCY_NS = 50000 };

#undef super
#define super IOPMGR
OSDefineMetaClassAndStructors(RPiPSCIPMGR, IOPMGR);

bool
RPiPSCIPMGR::start(IOService *provider)
{
	if (!super::start(provider) || !rpi_psci_init()) {
		return false;
	}

	IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
	if (chosen) {
		OSData *entry = OSDynamicCast(OSData, chosen->getProperty("pieboot,secondary-entry"));
		if (entry && entry->getLength() == sizeof(uint64_t)) {
			secondaryEntry = *(const uint64_t *)entry->getBytesNoCopy();
		}
		chosen->release();
	}

	int64_t version = rpi_psci_call(PSCI_0_2_FN_PSCI_VERSION, 0, 0, 0);
	if (version >= 0x10000) {
		sSuspendFeatures = rpi_psci_call(PSCI_1_0_FN_PSCI_FEATURES, PSCI_1_0_FN64_SYSTEM_SUSPEND, 0, 0);
	}
	sResumeEntry = secondaryEntry;
	if (root_is("anbernic,rg353v")) {
		sGICD = (volatile uint32_t *)ml_io_map(RK3566_GICD, 0x10000);
		sPMUCRU = (volatile uint32_t *)ml_io_map(RK3566_PMUCRU, 0x1000);
		sPMUGRF = (volatile uint32_t *)ml_io_map(RK3566_PMUGRF, 0x1000);
		setProperty("IOPlatformActiveAction", 1000ULL, 32);
	}
	sysctl_register_oid(&sysctl__debug_pie_suspend);
	sysctl_register_oid(&sysctl__debug_pie_suspend_result);
	sysctl_register_oid(&sysctl__debug_pie_suspend_features);
	IOLog("RPiPSCIPMGR: SYSTEM_SUSPEND %s\n", sSuspendFeatures >= 0 ? "supported" : "not supported");

	registerService();
	return true;
}

void
RPiPSCIPMGR::enableCPUCore(unsigned int cpu_id, uint64_t entry_pa)
{
	const ml_topology_info *topology = ml_get_topology_info();
	uint64_t mpidr = topology->cpus[cpu_id].phys_id;

	if (entry_pa == 0) {
		entry_pa = ml_vtophys((vm_offset_t)LowResetVectorBase);
	}

	int64_t ret;
	if (secondaryEntry) {
		ret = rpi_psci_call(PSCI_0_2_FN64_CPU_ON, mpidr, secondaryEntry, entry_pa);
	} else {
		ret = rpi_psci_call(PSCI_0_2_FN64_CPU_ON, mpidr, entry_pa, 0);
	}
	if (ret != PSCI_RET_SUCCESS && ret != PSCI_RET_ALREADY_ON) {
		panic("RPiPSCIPMGR: CPU_ON(cpu %u, mpidr 0x%llx) failed: %lld", cpu_id, mpidr, ret);
	}
}

void
RPiPSCIPMGR::disableCPUCore(unsigned int  )
{
}

void
RPiPSCIPMGR::enableCPUCluster(unsigned int  )
{
}

void
RPiPSCIPMGR::disableCPUCluster(unsigned int  )
{
}

void
RPiPSCIPMGR::initCPUIdle(ml_processor_info_t *info)
{
	info->powergate_latency = IDLE_LATENCY_NS;
}

IOReturn
RPiPSCIPMGR::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
	if (name == gIOPlatformActiveActionKey) {
		gicd_restore();
		return kIOReturnSuccess;
	}
	return super::callPlatformFunction(name, wait, p1, p2, p3, p4);
}

void
RPiPSCIPMGR::enterCPUIdle(UInt64 *  )
{
}

void
RPiPSCIPMGR::exitCPUIdle(UInt64 *  )
{
}

void
RPiPSCIPMGR::updateCPUIdle(UInt64 *  )
{
}
