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
    PIE_RK_PD_VPU = 2,
    PIE_RK_PD_RGA = 3,
    PIE_RK_PD_RKVDEC = 4,
    PIE_RK_PD_NPU = 5,
    PIE_RK_POWER_OFF = 0,
    PIE_RK_POWER_ON = 1,
    PIE_RK_POWER_UNKNOWN = 2,
    PIE_RK_POWER_QUIESCED = 1U << 0,
    PIE_RK_POWER_CUT = 1U << 1,
    PIE_RK_POWER_FAULTED = 1U << 0,
    PIE_RK_POWER_SUSPENDED = 1U << 1,
    PIE_RK_CLOCK_CURRENT_KNOWN = 1U << 0,
};
#define PIE_RK_GRAPHICS_VERSION 1U
#define PIE_RK_GPU_MESSAGE_SUSPEND 0xe3ff8a10U /* iokit_vendor_specific_msg(0xa10) */
#define PIE_RK_GPU_MESSAGE_RESUME 0xe3ff8a11U /* iokit_vendor_specific_msg(0xa11) */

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
 * Managed RK3566 graphics power and H700 GPU power. Use thread context.
 * Each successful on takes one retained reference for client. Off releases
 * exactly one reference from that same client. Clients may nest references. There are 16 client slots.
 * No client can release another client's reference. Inactive clients keep
 * power and supply votes until an explicit quiesced release succeeds.
 * On RK3566, lock order is the graphics manager lock, then the RK817 regulator lock.
 * Do not hold RK817 state when calling graphics or suspend functions.
 *
 * Off requires exactly PIE_RK_POWER_QUIESCED or PIE_RK_POWER_CUT. For QUIESCED, first revoke writable mappings,
 * stop register writers, finish DMA and prove retirement. Only the final
 * reference changes hardware. On RK3566 it requests bus idle, waits for ACK
 * and ST, requests power off and waits for the power status. Every wait is
 * bounded by 100 ms. Boot users
 * hold kernel references. The inherited VO console remains powered. An
 * already active or uncertain inherited GPU is preserved and returns Busy
 * on acquisition. State includes these kernel references.
 * First-reference VO on requires GATE_CON20 bits 1 through 7 ungated before
 * power-up and bus de-idle. Gated clocks return NotReady without a clock write.
 *
 * On RK3566, GPU on selects the board's qualified profile before powering
 * up: GPLL divided by six. It holds a retained BUCK2 vote from
 * PieRegulator.h. The profile requires the board's recorded GPLL
 * configuration and enabled bus clocks. The RG353V's GPLL is 1.2 GHz, so
 * its GPU runs at 200 MHz. The Miyoo Flip's GPLL is 1188 MHz, so its GPU
 * runs at 198 MHz. Only CLKSEL_CON6 bits 7:6 and 3:0 and GATE_CON2 bits 3
 * and 0 change. Shared PLLs and bus clocks never change. Off restores the
 * saved local fields only after confirmed power off, then releases the vote.
 * A first GPU on whose GPLL, CLKSEL_CON6 or GATE_CON2 does not match the
 * profile returns NotReady without a write; the GPU stays off. If the vote
 * is created and the select readback then fails, the select and the vote
 * are put back and the fault stays latched.
 * PD_VPU, PD_RGA and PD_RKVDEC follow PD_VO's rules without a display. They
 * are on at boot, and a kernel reference holds them until the boot tidy turns
 * them off. If a client holds one by then, the kernel drops its own reference,
 * and the client's final off turns the domain off. First-reference on needs
 * these gates open: GATE_CON22 bits 0 to 3 for the VPU, GATE_CON23 bits 0 to 3
 * and GATE_CON22 bits 12 and 13 for the RGA, GATE_CON25 bits 0 to 3 for the
 * RKVDEC. The client opens and closes them with pie_rk_update, and owns the
 * block's clock selects and resets. The boot tidy may close them once until
 * the client holds a reference. Open them again after a NotReady.
 *
 * PD_NPU belongs to whoever turned it on. The boot tidy leaves the domain and
 * its gates alone. The kernel does not touch PMU
 * domain bit 1, idle bit 2, CLKSEL_CON7 and 8, GATE_CON3 or SOFTRST_CON2 for
 * it until a client asks for the domain. If it is on already, on returns Busy
 * without a write, and it stays on. State reports it with no references. On
 * needs GATE_CON3 bits 0 and 2 to 6 open, PMU 0xa8 bit 1 set and the GPLL
 * locked. The client holds its own BUCK2 vote.
 *
 * PIE_RK_POWER_CUT is for these four domains and for a client whose block may
 * still use its bus. The caller leaves the block's clocks and address
 * translation as they are. The kernel makes the bus idle and turns the power
 * off, also when only the boot reference is left. Success proves that the
 * power is off. If another client holds the domain, the result is Busy and
 * nothing changes. After any other error the block was not stopped: the
 * caller keeps the reference and all memory in the block's reach.
 *
 * A client releases these four domains in its sleep action. After a wake the
 * kernel powers a domain that still has references on again if it is off. The
 * block has lost its registers then. A domain that does not come back is
 * logged and stays faulted.
 *
 * All clients must use this manager for PD_GPU and PD_VO. Raw accesses to
 * its PMU fields and GPU clock fields must not race or bypass it.
 * The parent GPLL and its mux are shared and unguarded by pie_rk_update.
 * CRU 0x40, 0x44, 0x48 and 0xc0 bits 7:6 remain available to shared users.
 * A change while the GPU is owned latches a GPU fault when next validated.
 *
 * On H700, only root compatible anbernic,rg40xx-h is qualified. GPU on powers
 * the PRCM GPU domain, programs PLL_GPU0 at N 36, M1 1 and M0 2 while
 * disabled, then enables it, enables lock detection, waits for lock and
 * delays 20 us. It configures GPU_CLK0 from PLL_GPU0 with divider 1 while
 * gated, opens the clock gate, releases reset and then passes the bus gate.
 * The fixed profile is 432 MHz. Final off closes the bus gate, asserts reset
 * and gates GPU_CLK0 before restoring its source and divider. A PLL enabled
 * by this platform is disabled first. Its saved controls, lock detection
 * included, are then restored. A PLL already enabled at the qualified
 * factors stays enabled. Its factors are preserved and its saved output
 * and lock controls are restored after gating the GPU.
 * If a first GPU on fails before the clock gate opens, GPU_CLK0, PLL_GPU0
 * and the PRCM domain are put back as they were, and the fault stays latched.
 * A changed PLL_GPU0_CTRL or GPU_CLK0_REG field, GPU_BGR_REG bit 16 or 0,
 * or PRCM 0x254 bit 0 latches a fault while owned. References stay held.
 * GPU_CLK1, other PRCM domains and regulators are never changed. DCDC2 is
 * a fixed shared 940 mV rail. There is no supply vote or VOTE_HELD flag.
 * Inherited reset de-assertion or an enabled GPU_CLK0 gate holds a kernel
 * reference and makes acquisition Busy. With both inactive the GPU is free
 * regardless of the PRCM gate. Calls for the other domains return NoDevice, and
 * their state clears the validated output. The boot display stays with pieboot and the console.
 * Missing CCU or PPU device-tree registers leave the manager unavailable.
 *
 * Success means the transition and readback finished. BadArgument rejects
 * domains, clients or flags. NoResources rejects exhausted counters or slots.
 * NoDevice means no graphics platform or no such domain. Unsupported means an unqualified GPU
 * board or a rate other than the board's. Busy preserves an inherited GPU. A timeout or
 * changed control latches a fault. No later acquisition or clock raise is
 * allowed. Power and votes stay retained when safe shutdown is uncertain.
 * Off remains callable after the platform stops. State is Unknown on fault.
 */
IOReturn pie_rk_power_domain_on(unsigned domain, IOService *client);
IOReturn pie_rk_power_domain_off(unsigned domain, IOService *client, uint32_t flags);
IOReturn pie_rk_power_domain_state(unsigned domain, pie_rk_power_domain_info_t *info);

/*
 * Clock replies have version and size. The qualified range contains only the
 * board's rate: 200000000 Hz on the RG353V, 198000000 Hz on the Miyoo Flip,
 * 432000000 Hz on the H700. minimum_hz equals maximum_hz and step_hz is
 * zero. A range
 * query needs no owner. CURRENT_KNOWN selects current_hz, which is zero while
 * the GPU is confirmed off. An unavailable current rate fails get with
 * NotReady. Failed queries clear their output.
 * An owned parent, divider or gate mismatch latches the GPU fault and makes
 * get, set and range fail with NotReady. References and the vote stay held.
 * A parent mismatch while the GPU is not owned fails get and range with
 * NotReady and latches nothing. Unsupported means an unqualified board.
 *
 * Set requires this client's active GPU reference. Only the board's rate is
 * accepted.
 * GPU on installs that rate. Set validates its parent, divider, local gates
 * and, on RK3566, a fresh retained supply vote. It never retunes a shared PLL. Zero is
 * BadArgument. Other rates are Unsupported. Stop DMA and revoke mappings
 * before off. Clock calls do not reset the GPU or prove memory retirement.
 * On the MT8189 the GPU may run below the requested rate while hot.
 * On the MT8189, during the five seconds after a refused raise, set can
 * succeed at the current rate. The next raise waits until the pause ends.
 */
IOReturn pie_rk_gpu_clock_get(pie_rk_gpu_clock_info_t *info);
IOReturn pie_rk_gpu_clock_set(IOService *client, uint64_t hz);
IOReturn pie_rk_gpu_clock_range(pie_rk_gpu_clock_info_t *info);

/*
 * Suspend coordination in thread context. Query returns a versioned snapshot.
 * Counts include inherited kernel references. READY is advisory until begin.
 * NoDevice means no graphics manager. Failed queries clear their output.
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
 * These calls do not program suspend policy or prove DMA retirement.
 * An inherited VO reference also prevents admission until its kernel owner
 * participates in a coordinated retirement and restoration protocol.
 *
 * The kernel's own suspend on RK3566 takes a GPU-only step instead, first
 * of its suspend steps. It refuses the suspend while the GPU is faulted or
 * an inherited GPU reference is held. Otherwise GPU on, clock set, clock
 * get, clock range and boot release return Busy until the wake. Each client
 * that holds a GPU reference then gets PIE_RK_GPU_MESSAGE_SUSPEND through
 * IOService::message, in thread context, with the platform's suspend lock
 * held. It returns success only when no GPU work is submitted or running,
 * Mali interrupts are masked and nothing touches the Mali registers until
 * PIE_RK_GPU_MESSAGE_RESUME. It keeps its references and vote. Any other
 * answer, the default one included, refuses the suspend. The client must
 * answer within 2 seconds. The kernel then powers PD_GPU off as the final off
 * does and puts the saved clock fields back. vdd_gpu is off in sleep. State
 * reports On with PIE_RK_POWER_SUSPENDED while references wait for the wake.
 * An off of the final reference meanwhile releases the vote and leaves the
 * GPU off. After the wake the kernel puts back PMU 0xa8 bits 1:0, which the
 * firmware clears in a suspend and PD_GPU needs set to power up, and the
 * managed CLKSEL_CON6 and GATE_CON2 fields that changed. It waits up to
 * 100 ms for the GPLL lock, observes the vote, selects the clock and powers
 * PD_GPU on. A failure
 * latches the GPU fault. Every client that got the suspend message then gets
 * PIE_RK_GPU_MESSAGE_RESUME, also when the suspend did not happen. Its
 * argument is nonzero when the kernel powered PD_GPU off and on again: the
 * Mali then kept no state, and the client sets it up again.
 * A VO domain with references that is off after the wake is powered on again.
 */
IOReturn pie_rk_graphics_suspend_query(pie_rk_graphics_suspend_info_t *info);
IOReturn pie_rk_graphics_suspend_begin(IOService *client);
IOReturn pie_rk_graphics_suspend_end(IOService *client);

__END_DECLS

#endif /* _PIE_ROCKCHIP_H_ */
