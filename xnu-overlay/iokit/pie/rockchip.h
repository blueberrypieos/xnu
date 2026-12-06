/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * <pie/rockchip.h>: the RK3566's clock units and general register files
 * for kernel modules, from the com.blueberrypieos.kpi.platform symbol set
 * (config/PIE.exports). iokit/Drivers/rockchip/RKSoC.cpp implements them.
 * C linkage, for C and C++ modules alike.
 *
 * unit is one of the PIE_RK_* below. offset is a byte offset into the
 * unit's first register range, a multiple of 4. pie_rk_read reads one
 * register. pie_rk_update writes the bits of mask, a 16-bit mask, to
 * value's, through the register's upper half of write enables; the bits
 * outside mask keep their values, so drivers need no shared lock. Only for
 * registers that have those write enables: the CRU's CLKSEL, GATE and
 * SOFTRST registers and the GRF's IOMUX, pull and drive registers.
 * kIOReturnNoDevice on a board without the unit, kIOReturnBadArgument for
 * an offset past its range or a mask wider than 16 bits. Any context but
 * a primary interrupt filter, and the first call for a unit may allocate.
 * Managed GPU clock fields reject updates with kIOReturnNotPermitted.
 * This includes all CLKSEL_CON6 fields and GATE_CON2 bits 0, 2, 3, 4, 5 and 11,
 * whether or not a client currently owns the GPU.
 */

#ifndef _PIE_ROCKCHIP_H_
#define _PIE_ROCKCHIP_H_

#include <sys/cdefs.h>
#include <stdint.h>
#include <IOKit/IOReturn.h>

enum {
	PIE_RK_CRU      = 0,    /* rockchip,rk3568-cru */
	PIE_RK_PMUCRU   = 1,    /* rockchip,rk3568-pmucru */
	PIE_RK_GRF      = 2,    /* rockchip,rk3568-grf */
	PIE_RK_PMUGRF   = 3,    /* rockchip,rk3568-pmugrf */
	PIE_RK_UNITS    = 4
};

#ifdef __cplusplus
class IOService;
#else
typedef struct IOService IOService;
#endif

enum {
    PIE_RK_PD_GPU = 0,
    PIE_RK_PD_VO = 1,
    PIE_RK_POWER_OFF = 0,
    PIE_RK_POWER_ON = 1,
    PIE_RK_POWER_UNKNOWN = 2,
    PIE_RK_POWER_QUIESCED = 1U << 0,
    PIE_RK_POWER_FAULTED = 1U << 0,
    PIE_RK_CLOCK_CURRENT_KNOWN = 1U << 0,
};
#define PIE_RK_GRAPHICS_VERSION 1U

typedef struct {
    uint32_t version, size, domain, state;
    uint32_t references, kernel_references, flags, reserved;
} pie_rk_power_domain_info_t;

typedef struct {
    uint32_t version, size;
    uint64_t current_hz, minimum_hz, maximum_hz, step_hz;
    uint32_t flags, reserved;
} pie_rk_gpu_clock_info_t;

enum {
    PIE_RK_SUSPEND_READY = 1U << 0,
    PIE_RK_SUSPEND_ADMITTED = 1U << 1,
    PIE_RK_SUSPEND_GPU_FAULTED = 1U << 2,
    PIE_RK_SUSPEND_VO_FAULTED = 1U << 3,
    PIE_RK_SUSPEND_VOTE_HELD = 1U << 4,
    PIE_RK_SUSPEND_CLOCK_OWNED = 1U << 5,
    PIE_RK_SUSPEND_STOPPING = 1U << 6,
    PIE_RK_SUSPEND_TERMINATING = 1U << 8,
};
typedef struct {
    uint32_t version, size;
    uint32_t gpu_references, vo_references;
    uint32_t gpu_kernel_references, vo_kernel_references;
    uint32_t flags, reserved;
} pie_rk_graphics_suspend_info_t;

__BEGIN_DECLS

/*
 * Before every structure-output call, initialize version to
 * PIE_RK_GRAPHICS_VERSION and size to sizeof(*info). Version 1 requires
 * 32 bytes for power state and suspend state, and 48 bytes for clock state.
 * BadArgument rejects NULL or a mismatched version or capacity without
 * changing the buffer. Other failures clear exactly the validated capacity.
 * Reinitialize both fields before retrying. Future layouts use a new version.
 * The scalar pie_rk_read output has no structure header.
 */
IOReturn pie_rk_read(unsigned unit, uint32_t offset, uint32_t *value);
IOReturn pie_rk_update(unsigned unit, uint32_t offset, uint32_t mask, uint32_t value);

/*
 * Managed RK3566 graphics power. Use thread context. Each successful on takes
 * one retained reference for client. Off releases exactly one reference from
 * that same client. Clients may nest references. There are 16 client slots.
 * No client can release another client's reference. Inactive clients keep
 * power and supply votes until an explicit quiesced release succeeds.
 * Lock order is the graphics manager lock, then the RK817 regulator lock.
 * Do not hold RK817 state when calling graphics or suspend functions.
 *
 * Off requires exactly PIE_RK_POWER_QUIESCED. First revoke writable mappings,
 * stop register writers, finish DMA and prove retirement. Only the final
 * reference requests bus idle, waits for ACK and ST, requests power off and
 * waits for the power status. Every wait is bounded by 100 ms. Boot users
 * hold kernel references. The inherited VO console remains powered. An
 * already active or uncertain inherited GPU is preserved and returns Busy
 * on acquisition. State includes these kernel references.
 * First-reference VO on requires GATE_CON20 bits 1 through 7 ungated before
 * power-up and bus de-idle. Gated clocks return NotReady without a clock write.
 *
 * GPU on selects the qualified 200 MHz profile before powering up. It holds
 * a retained BUCK2 vote from PieRegulator.h. The RG353V profile requires the
 * recorded 1.2 GHz GPLL configuration, a divider of six and enabled bus
 * clocks. Only CLKSEL_CON6 bits 7:6 and 3:0 and GATE_CON2 bits 3 and 0
 * change. Shared PLLs and bus clocks never change. Off restores the saved
 * local fields only after confirmed power off, then releases the vote.
 * All clients must use this manager for PD_GPU and PD_VO. Raw accesses to
 * its PMU fields and GPU clock fields must not race or bypass it.
 * The parent GPLL and its mux are shared and unguarded by pie_rk_update.
 * CRU 0x40, 0x44, 0x48 and 0xc0 bits 7:6 remain available to shared users.
 * A change while the GPU is owned latches a GPU fault when next validated.
 *
 * Success means the transition and readback finished. BadArgument rejects
 * domains, clients or flags. NoResources rejects exhausted counters or slots.
 * NoDevice means no RK3566 platform. Unsupported means an unqualified GPU
 * board or clock profile. Busy preserves an inherited GPU. A timeout or
 * changed control latches a fault. No later acquisition or clock raise is
 * allowed. Power and votes stay retained when safe shutdown is uncertain.
 * Off remains callable after the platform stops. State is Unknown on fault.
 */
IOReturn pie_rk_power_domain_on(unsigned domain, IOService *client);
IOReturn pie_rk_power_domain_off(unsigned domain, IOService *client, uint32_t flags);
IOReturn pie_rk_power_domain_state(unsigned domain, pie_rk_power_domain_info_t *info);

/*
 * Clock replies have version and size. The qualified range currently contains
 * only 200000000 Hz. minimum_hz equals maximum_hz and step_hz is zero. A range
 * query needs no owner. CURRENT_KNOWN selects current_hz, which is zero while
 * the GPU is confirmed off. An unavailable current rate fails get with
 * NotReady. Failed queries clear their output.
 * An owned parent, divider or gate mismatch latches the GPU fault and makes
 * get, set and range fail with NotReady. References and the vote stay held.
 *
 * Set requires this client's active GPU reference. Only 200000000 is accepted.
 * GPU on installs that rate. Set validates its parent, divider, local gates
 * and a fresh retained supply vote. It never retunes a shared PLL. Zero is
 * BadArgument. Other rates are Unsupported. Stop DMA and revoke mappings
 * before off. Clock calls do not reset the GPU or prove memory retirement.
 */
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info);
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz);
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info);

/*
 * Suspend coordination in thread context. Query returns a versioned snapshot.
 * Counts include inherited kernel references. READY is advisory until begin.
 * NoDevice means no RK3566 manager. Failed queries clear their output.
 *
 * Begin atomically admits a retained IOService caller only with zero graphics
 * references, no owned clock, no supply vote and no faults. Busy means held
 * resources or another admission. NotReady means a stopped manager, inactive
 * caller or fault. BadArgument rejects NULL. NoResources means termination
 * observation could not be installed. A refusal changes no references or
 * hardware. No reference is revoked or silently quiesced.
 *
 * While admitted, new domain acquisitions and clock calls return Busy. Query
 * remains available and reports ADMITTED. The caller must finish restoration
 * or cancel suspend before end. End requires the same caller and releases its
 * retained admission. Another caller or an unmatched end gets NotPermitted.
 * End remains available after stop. Failed restoration must keep admission.
 * The termination message adds TERMINATING to the admitted state. The owner
 * stays retained until a matching end, including after termination. The same
 * terminated owner may restore hardware and end from stop(). It must end
 * before its final release, normally from stop(). End removes the interest,
 * drops the retain and reopens admission without introducing a fault.
 * Without end, query keeps reporting ADMITTED | TERMINATING and acquisitions
 * stay Busy. This is an owner defect. The kernel does not repair it or infer
 * restoration from termination. Hardware faults keep their normal semantics.
 * These calls do not program suspend policy or prove DMA retirement. Suspend
 * must obey this gate before changing graphics power, clocks or rail policy.
 * An inherited VO reference also prevents admission until its kernel owner
 * participates in a coordinated retirement and restoration protocol.
 */
IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info);
IOReturn pie_rk_graphics_suspend_begin(IOService *client);
IOReturn pie_rk_graphics_suspend_end(IOService *client);

__END_DECLS

#endif /* _PIE_ROCKCHIP_H_ */
