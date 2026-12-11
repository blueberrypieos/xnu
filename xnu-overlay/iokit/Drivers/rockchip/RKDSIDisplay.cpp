/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/thread_call.h>
#include <libkern/OSByteOrder.h>

#include "../../pie/console.h"
#include "../../pie/rpi.h"
#include "../rpi/RPiPlatform.h"
#include "RKSoC.h"

extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

namespace rkdsi {

#define CRU_VPLL_CON(n)                 (0x00a0 + 4 * (n))
#define  VPLL_CON0_BYPASS               (1u << 15)
#define  VPLL_CON0_POSTDIV1             (7u << 12)
#define  VPLL_CON0_FBDIV                0xfffu
#define  VPLL_CON1_PD                   ((1u << 14) | (1u << 13))
#define  VPLL_CON1_DSMPD                (1u << 12)
#define  VPLL_CON1_LOCK                 (1u << 10)
#define  VPLL_CON1_POSTDIV2             (7u << 6)
#define  VPLL_CON1_REFDIV               0x3fu
#define CRU_MODE_CON00                  0x00c0
#define  MODE_VPLL                      (3u << 12)
#define  MODE_VPLL_XIN24M               (0u << 12)
#define  MODE_VPLL_PLL                  (1u << 12)
#define CRU_CLKSEL(n)                   (0x0100 + 4 * (n))
#define  DCLK_VOP_SEL                   (3u << 10)
#define  DCLK_VOP_SEL_VPLL              (1u << 10)
#define  DCLK_VOP_DIV                   0xffu
#define CRU_GATE(n)                     (0x0300 + 4 * (n))
#define  GATE20_VO                      0x03feu
#define  GATE20_DCLK_VOP(n)             (1u << (10 + (n)))
#define  GATE21_DSITX0                  (1u << 6)
#define  GATE33_DSIPHY0                 (1u << 14)
#define CRU_SOFTRST(n)                  (0x0400 + 4 * (n))
#define  SOFTRST16_VO                   0x003fu
#define  SOFTRST16_DCLK_VOP1            (1u << 7)
#define  SOFTRST17_DSITX0               (1u << 0)
#define  SOFTRST27_DSIPHY0              (1u << 11)

#define PMUCRU_CLKSEL(n)                (0x0100 + 4 * (n))
#define  CLKSEL8_DSIPHY0_REF_OSC        (1u << 2)
#define PMUCRU_GATE(n)                  (0x0180 + 4 * (n))
#define  PMUGATE2_DSIPHY0_REF           (1u << 3)
#define PMUCRU_SOFTRST(n)               (0x0200 + 4 * (n))

#define PMU_BUS_IDLE_SFTCON0            0x0050
#define PMU_BUS_IDLE_ACK                0x0060
#define PMU_BUS_IDLE_ST                 0x0068
#define  BUS_IDLE_VO                    (1u << 4)
#define PMU_PWR_DWN_ST                  0x0098
#define PMU_PWR_GATE_SFTCON             0x00a0
#define  PWR_PD_VO                      (1u << 7)

#define GRF_IOMUX(bank, pin)            (0x20 * ((bank) - 1) + 4 * ((pin) / 4))
#define PMUGRF_IOMUX(pin)               (4 * ((pin) / 4))
#define  IOMUX_SHIFT(pin)               (4 * ((pin) % 4))
#define  IOMUX_FUNC                     7u
#define GRF_VO_CON0                     0x0360
#define  VO_CON0_DSI0                   0x0007u
#define GRF_VO_CON2                     0x0368
#define  VO_CON2_DSIPHY0                0x00f7u

#define GPIO_SWPORT_DR(pin)             ((pin) < 16 ? 0x0000u : 0x0004u)
#define GPIO_SWPORT_DDR(pin)            ((pin) < 16 ? 0x0008u : 0x000cu)
#define GPIO_EXT_PORT                   0x0070

#define DSI_PWR_UP                      0x0004
#define DSI_CLKMGR_CFG                  0x0008
#define DSI_DPI_VCID                    0x000c
#define DSI_DPI_COLOR_CODING            0x0010
#define  COLOR_CODING_24BIT             5u
#define DSI_DPI_CFG_POL                 0x0014
#define  CFG_POL_HSYNC_LOW              (1u << 2)
#define  CFG_POL_VSYNC_LOW              (1u << 1)
#define DSI_DPI_LP_CMD_TIM              0x0018
#define DSI_PCKHDL_CFG                  0x002c
#define  PCKHDL_CRC_RX                  (1u << 4)
#define  PCKHDL_ECC_RX                  (1u << 3)
#define  PCKHDL_BTA                     (1u << 2)
#define  PCKHDL_EOTP_TX                 (1u << 0)
#define DSI_GEN_VCID                    0x0030
#define DSI_MODE_CFG                    0x0034
#define  MODE_COMMAND                   1u
#define  MODE_VIDEO                     0u
#define DSI_VID_MODE_CFG                0x0038
#define  VID_LP_CMD_EN                  (1u << 15)
#define  VID_LP_ALL                     (0x3fu << 8)
#define  VID_SYNC_PULSES                0u
#define  VID_SYNC_EVENTS                1u
#define  VID_BURST                      2u
#define DSI_VID_PKT_SIZE                0x003c
#define DSI_VID_NUM_CHUNKS              0x0040
#define DSI_VID_NULL_SIZE               0x0044
#define DSI_VID_HSA_TIME                0x0048
#define DSI_VID_HBP_TIME                0x004c
#define DSI_VID_HLINE_TIME              0x0050
#define DSI_VID_VSA_LINES               0x0054
#define DSI_VID_VBP_LINES               0x0058
#define DSI_VID_VFP_LINES               0x005c
#define DSI_VID_VACTIVE_LINES           0x0060
#define DSI_CMD_MODE_CFG                0x0068
#define  CMD_MODE_ALL_LP                0x010f7f00u
#define DSI_GEN_HDR                     0x006c
#define DSI_GEN_PLD_DATA                0x0070
#define DSI_CMD_PKT_STATUS              0x0074
#define  PKT_GEN_RD_BUSY                (1u << 6)
#define  PKT_GEN_PLD_R_EMPTY            (1u << 4)
#define  PKT_GEN_PLD_W_FULL             (1u << 3)
#define  PKT_GEN_PLD_W_EMPTY            (1u << 2)
#define  PKT_GEN_CMD_FULL               (1u << 1)
#define  PKT_GEN_CMD_EMPTY              (1u << 0)
#define DSI_TO_CNT_CFG                  0x0078
#define DSI_HS_RD_TO_CNT                0x007c
#define DSI_LP_RD_TO_CNT                0x0080
#define DSI_HS_WR_TO_CNT                0x0084
#define DSI_LP_WR_TO_CNT                0x0088
#define DSI_BTA_TO_CNT                  0x008c
#define DSI_LPCLK_CTRL                  0x0094
#define  LPCLK_TXREQUESTCLKHS           (1u << 0)
#define DSI_PHY_TMR_LPCLK_CFG           0x0098
#define DSI_PHY_TMR_CFG                 0x009c
#define DSI_PHY_RSTZ                    0x00a0
#define  PHY_ENABLECLK                  (1u << 2)
#define  PHY_RSTZ                       (1u << 1)
#define  PHY_SHUTDOWNZ                  (1u << 0)
#define DSI_PHY_IF_CFG                  0x00a4
#define DSI_PHY_STATUS                  0x00b0
#define  PHY_STOP_CLK                   (1u << 2)
#define  PHY_LOCK                       (1u << 0)
#define DSI_INT_ST0                     0x00bc
#define DSI_INT_ST1                     0x00c0

#define DSI_TO_CLK_DIVISION             10u
#define DSI_ESC_MAX_KHZ                 20000u
#define DSI_LP_CMD_BYTES                4u
#define DSI_HSTX_TO                     1000u
#define DSI_LPRX_TO                     1000u
#define DSI_BTA_TO                      3328u
#define DSI_CLK_HS2LP                   64u
#define DSI_CLK_LP2HS                   64u
#define DSI_HS2LP                       20u
#define DSI_LP2HS                       16u
#define DSI_MAX_RD_TIME                 10000u
#define DSI_STOP_WAIT                   32u

#define DT_GEN_SHORT_0                  0x03
#define DT_GEN_SHORT_1                  0x13
#define DT_GEN_SHORT_2                  0x23
#define DT_DCS_SHORT_0                  0x05
#define DT_DCS_SHORT_1                  0x15
#define DT_DCS_READ_0                   0x06
#define DT_GEN_LONG                     0x29
#define DT_DCS_LONG                     0x39
#define DT_MAX_RETURN_SIZE              0x37
#define DCS_GET_DISPLAY_ID              0x04
#define DCS_EXIT_SLEEP_MODE             0x11
#define DCS_SET_DISPLAY_ON              0x29
#define ID_BYTES                        3u

#define DPHY_REG(n)                     (4u * (n))
#define DPHY_LANES                      0x00
#define  LANES_CLK                      (1u << 6)
#define  LANES_DATA(n)                  (((1u << (n)) - 1) << 2)
#define  LANES_POWER_WORK               (1u << 0)
#define DPHY_PLL                        0x01
#define  PLL_RESERVED                   0xe0u
#define  PLL_SYNRST                     (1u << 2)
#define DPHY_PREDIV                     0x03
#define  PREDIV_RESERVED                0x80u
#define  PREDIV_FBDIV8                  (1u << 5)
#define DPHY_FBDIV                      0x04
#define DPHY_POSTDIV                    0x08
#define  POSTDIV_ON                     0x6eu
#define DPHY_DIGITAL                    0x20
#define  DIGITAL_RESERVED               0x1eu
#define  DIGITAL_RSTN                   (1u << 0)
#define DPHY_ANALOG_FIRST               0x02
#define DPHY_CLOCK_LANE                 0x40
#define DPHY_DATA_LANE(n)               (0x60 + 0x20 * (n))
#define DPHY_PLL_PREDIV                 4u
#define DPHY_PLL_FBDIV                  111u
#define DPHY_LANE_KBPS                  (24000u * DPHY_PLL_FBDIV / DPHY_PLL_PREDIV / 2)
#define DPHY_ANALOG_RESET_US            100

#define VOP2_REG_CFG_DONE               0x0000
#define  CFG_DONE_VP1                   ((1u << 4) | (1u << 1))
#define  CFG_DONE_GLOBAL_EN             (1u << 15)
#define VOP2_AUTO_GATING                0x0008
#define  AUTO_GATING_EN                 (1u << 31)
#define VOP2_DSP_INFACE_EN              0x0028
#define  INFACE_EN_MIPI0_MUX            (3u << 16)
#define  INFACE_EN_MIPI0_MUX_VP1        (1u << 16)
#define  INFACE_EN_MIPI0                (1u << 4)
#define VOP2_DSP_INFACE_CTRL            0x002c
#define  INFACE_CTRL_REGDONE_IMD        (1u << 28)
#define VOP2_DSP_INFACE_POL             0x0030
#define  INFACE_POL_REGDONE_IMD         (1u << 28)
#define  INFACE_POL_MIPI                (0xfu << 16)
#define  INFACE_POL_MIPI_VSYNC          (1u << 17)
#define  INFACE_POL_MIPI_HSYNC          (1u << 16)
#define VOP2_OTP_WIN_EN                 0x0050
#define VOP2_STATUS(vp)                 (0x0060 + 4 * (vp))
#define VOP2_OVL_CTRL                   0x0600
#define  OVL_CTRL_REGDONE_IMD           (1u << 28)
#define  OVL_CTRL_VP1_YUV               (1u << 1)
#define VOP2_OVL_LAYER_SEL              0x0604
#define VOP2_OVL_PORT_SEL               0x0608
#define VOP2_OVL_DP_BG_MIX(vp)          (0x06e0 + 4 * (vp))
#define  DP_BG_DLY                      38u
#define VOP2_VP(n)                      (0x0c00 + 0x100 * (n))
#define  VP_DSP_CTRL                    0x00
#define   DSP_CTRL_STANDBY              (1u << 31)
#define   DSP_CTRL_PRE_DITHER_DOWN      (1u << 16)
#define   DSP_CTRL_OUT_P888             0u
#define  VP_MIPI_CTRL                   0x04
#define  VP_COLOR_CTRL                  0x08
#define  VP_DSP_BG                      0x2c
#define  VP_PRE_SCAN_HTIMING            0x30
#define  VP_POST_HACT_INFO              0x34
#define  VP_POST_VACT_INFO              0x38
#define  VP_POST_SCL_FACTOR             0x3c
#define   POST_SCL_FACTOR_1             0x10001000u
#define  VP_POST_SCL_CTRL               0x40
#define  VP_HTOTAL_HS_END               0x48
#define  VP_HACT_ST_END                 0x4c
#define  VP_VTOTAL_VS_END               0x50
#define  VP_VACT_ST_END                 0x54
#define  VP_BCSH_CTRL                   0x60

#define WIN_CTRL0                       0x00
#define WIN_CTRL1                       0x04
#define  CTRL1_YMIR                     (1u << 31)
#define WIN_REGION_MST_CTL(r)           (0x10 + 0x30 * (r))
#define  MST_CTL_ARGB8888               (0u << 1)
#define  MST_CTL_EN                     (1u << 0)
#define WIN_REGION0_MST_YRGB            0x14
#define WIN_REGION0_VIR                 0x1c
#define WIN_REGION0_ACT_INFO            0x20
#define WIN_REGION0_DSP_INFO            0x24
#define WIN_REGION0_DSP_OFFSET          0x28
#define WIN_REGION0_SCL_CTRL            0x30
#define CLUSTER_WIN_CTRL0(n)            (0x80 * (n))
#define  CLUSTER_WIN_EN                 (1u << 0)
#define CLUSTER_CTRL                    0x100
#define  CLUSTER_EN                     (1u << 0)

#define VOP2_CLUSTER0                   0
#define VOP2_CLUSTER1                   1
#define VOP2_ESMART0                    2
#define VOP2_SMART0                     3
#define VOP2_ESMART1                    6
#define VOP2_SMART1                     7

#define TIMEOUT_US                      10000
#define POWER_ON_MS                     20
#define RESET_MS                        20
#define RESET_DONE_MS                   120
#define SLEEP_OUT_MS                    120
#define DISPLAY_ON_MS                   20
#define MAX_PANELS                      4

#define MODE_CELLS                      9
#define REFRESH_MHZ                     60000u
#define MAX_CLOCK_KHZ                   600000u
#define MAX_DISPLAY                     4096u
#define MAX_TOTAL                       8191u
#define PLL_REF_KHZ                     24000u
#define PLL_VCO_MIN_KHZ                 950000u
#define PLL_VCO_MAX_KHZ                 3800000u
#define PLL_OUT_MAX_KHZ                 600000u
#define PLL_PFD_MIN_KHZ                 1000u
#define PLL_FBDIV_MIN                   16u
#define PLL_FBDIV_MAX                   2500u
#define PLL_POSTDIV_MAX                 7u
#define PLL_DIV_MAX                     256u

#define LAYERS                          6
#define PORT_SEL_SEL_MASK               0xff0f0000u
#define PORT_SEL_MUX_MASK               0x00000fffu
#define PORT0_NONE                      8

#define RKD_BIT(n)                          (1u << (n))
#define RKD_COUNT(a)                        (sizeof(a) / sizeof((a)[0]))

struct dsi_mode {
	uint32_t clock_khz;
	uint16_t hdisplay, hsync_start, hsync_end, htotal;
	uint16_t vdisplay, vsync_start, vsync_end, vtotal;
	bool hsync_low, vsync_low;
};

struct dsi_panel {
	uint8_t id[3];
	unsigned id_len;
	struct dsi_mode mode;
	unsigned lanes;
	bool burst, sync_pulses, no_eot, lp_commands;
	const uint8_t *init;
	size_t init_len;
};

struct dsi_prop {
	const uint8_t *val;
	uint32_t len;
};

struct dsi_props {
	struct dsi_prop id, modes, mode_flags, dsi_lanes, dsi_format, dsi_flags, bus_flags, init;
};

struct dsi_timing {
	uint32_t hsa, hbp, hline;
	uint32_t vsa, vbp, vfp, vactive;
};

struct rk_pll {
	uint8_t refdiv, postdiv1, postdiv2;
	uint16_t fbdiv, div;
};

struct vop2_ovl {
	uint32_t layer_sel, port_sel, off;
};

struct pin {
	uint64_t gpio;
	uint8_t bank, num;
	bool active_low, present;
};

struct panel_hw {
	uint64_t vop, cru, pmucru, pmu, grf, pmugrf, dsi, dphy;
	bool rk3566;
	struct pin reset, power, backlight;
};

static uint8_t sBacklightFunc = 0xff;

struct panel_entry {
	char name[32];
	struct dsi_panel panel;
};

struct gpio_bank {
	uint32_t base;
	bool pmu;
	uint16_t gate, rst;
	uint8_t gate_bit, rst_bit;
};

static const struct gpio_bank gpio_banks[5] = {
	{ 0xfdd60000, true, PMUCRU_GATE(1), PMUCRU_SOFTRST(0), 9, 9 },
	{ 0xfe740000, false, CRU_GATE(31), CRU_SOFTRST(21), 2, 10 },
	{ 0xfe750000, false, CRU_GATE(31), CRU_SOFTRST(21), 4, 12 },
	{ 0xfe760000, false, CRU_GATE(31), CRU_SOFTRST(21), 6, 14 },
	{ 0xfe770000, false, CRU_GATE(31), CRU_SOFTRST(22), 8, 0 },
};

struct win_info {
	uint16_t base, cfg_done;
};

static const struct win_info windows[8] = {
	{ 0x1000, 1u << 6 }, { 0x1200, 1u << 7 }, { 0x1800, 1u << 10 }, { 0x1c00, 1u << 12 },
	{ 0, 0 }, { 0, 0 }, { 0x1a00, 1u << 11 }, { 0x1e00, 1u << 13 },
};

static const uint8_t layer_windows[LAYERS] = {
	VOP2_CLUSTER0, VOP2_CLUSTER1, VOP2_ESMART0, VOP2_SMART0, VOP2_ESMART1, VOP2_SMART1,
};

static const uint32_t phy_stop_lane[4] = { 1u << 4, 1u << 7, 1u << 9, 1u << 11 };

static const uint8_t dphy_analog[32] = {
	0x7d, 0xe0, 0xa0, 0x84, 0x6f, 0x08, 0x00, 0x88,
	0x6e, 0xdd, 0x84, 0x5f, 0xf0, 0xc0, 0x36, 0xdb,
	0x03, 0x80, 0x10, 0x00, 0x00, 0x03, 0xff, 0x42,
	0x01, 0xc0, 0xc0, 0x78, 0x43, 0x23, 0x21, 0x00,
};

static const uint8_t dphy_clock_lane[32] = {
	0x4a, 0x05, 0x00, 0x40, 0xb0, 0xc3, 0x7e, 0x19,
	0x04, 0x45, 0x0a, 0x0f, 0x8b, 0xff, 0x81, 0x10,
	0x04, 0x02, 0x05, 0x80, 0x00, 0x00, 0x01, 0x60,
	0x1b, 0x18, 0x7f, 0x4b, 0x00, 0x03, 0x00, 0x00,
};

static const uint8_t dphy_data_lane[32] = {
	0x4a, 0x05, 0x00, 0x40, 0xb0, 0xc3, 0x7e, 0x07,
	0x04, 0x45, 0x0f, 0x0f, 0x8b, 0xff, 0x86, 0x10,
	0x04, 0x02, 0x05, 0x80, 0x00, 0x00, 0x01, 0x60,
	0x1b, 0x18, 0x7f, 0x4b, 0x00, 0x03, 0x00, 0x00,
};

static const char *const mode_words[] = { "hsync-low", "vsync-low", "hsync-high", "vsync-high" };
enum { MODE_HSYNC_LOW, MODE_VSYNC_LOW, MODE_HSYNC_HIGH, MODE_VSYNC_HIGH };
static const char *const dsi_words[] = { "video", "burst", "sync-pulse", "no-eot", "lp-commands" };
enum { DSI_VIDEO, DSI_BURST, DSI_SYNC_PULSE, DSI_NO_EOT, DSI_LP_COMMANDS };
static const char *const bus_words[] = { "de-low", "de-high", "pixdata-negedge", "pixdata-posedge" };

static uint32_t
rd(uint64_t addr)
{
	return *(volatile uint32_t *)(uintptr_t)addr;
}

static void
wr(uint64_t addr, uint32_t val)
{
	*(volatile uint32_t *)(uintptr_t)addr = val;
}

static void
wr_masked(uint64_t addr, uint32_t mask, uint32_t val)
{
	wr(addr, mask << 16 | (val & mask));
}

static void
dsb(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
mdelay(bool can_sleep, unsigned ms)
{
	if (can_sleep) {
		IOSleep(ms);
	} else {
		IODelay(ms * 1000);
	}
}

static bool
wait_bits(uint64_t addr, uint32_t mask, uint32_t want)
{
	for (unsigned us = 0; us < TIMEOUT_US; us++) {
		if ((rd(addr) & mask) == want) {
			return true;
		}
		IODelay(1);
	}
	return (rd(addr) & mask) == want;
}

/* Panel data, as the pie,panel-* nodes give it. */

static uint32_t
be(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static bool
same(const uint8_t *s, size_t len, const char *w)
{
	for (size_t i = 0; i < len; i++) {
		if (!w[i] || s[i] != (uint8_t)w[i]) {
			return false;
		}
	}
	return !w[len];
}

static bool
is_string(const struct dsi_prop *p, const char *w)
{
	return p->val && p->len && !p->val[p->len - 1] && same(p->val, p->len - 1, w);
}

static bool
words(const struct dsi_prop *p, const char *const *known, unsigned n, uint32_t *bits)
{
	*bits = 0;
	if (!p->val) {
		return true;
	}
	if (!p->len || p->val[p->len - 1]) {
		return false;
	}
	for (uint32_t i = 0; i < p->len;) {
		uint32_t j = i;
		while (p->val[j]) {
			j++;
		}
		unsigned k = 0;
		while (k < n && !same(p->val + i, j - i, known[k])) {
			k++;
		}
		if (k == n) {
			return false;
		}
		*bits |= RKD_BIT(k);
		i = j + 1;
	}
	return true;
}

static bool
mode_at(const uint8_t *p, struct dsi_mode *m)
{
	uint32_t c[MODE_CELLS];
	for (unsigned i = 0; i < MODE_CELLS; i++) {
		c[i] = be(p + 4 * i);
	}
	if (!c[0] || c[0] > MAX_CLOCK_KHZ || !c[1] || c[1] > MAX_DISPLAY || c[1] > c[2] || c[2] >= c[3] ||
	    c[3] >= c[4] || c[4] > MAX_TOTAL || !c[5] || c[5] > MAX_DISPLAY || c[5] > c[6] || c[6] >= c[7] ||
	    c[7] >= c[8] || c[8] > MAX_TOTAL) {
		return false;
	}
	m->clock_khz = c[0];
	m->hdisplay = (uint16_t)c[1];
	m->hsync_start = (uint16_t)c[2];
	m->hsync_end = (uint16_t)c[3];
	m->htotal = (uint16_t)c[4];
	m->vdisplay = (uint16_t)c[5];
	m->vsync_start = (uint16_t)c[6];
	m->vsync_end = (uint16_t)c[7];
	m->vtotal = (uint16_t)c[8];
	return true;
}

static uint64_t
refresh_mhz(const struct dsi_mode *m)
{
	return (uint64_t)m->clock_khz * 1000000u / ((uint32_t)m->htotal * m->vtotal);
}

static bool
init_ok(const uint8_t *p, size_t len)
{
	if (!len) {
		return false;
	}
	for (size_t off = 0; off < len;) {
		if (len - off < 2 || len - off - 2 < p[off + 1]) {
			return false;
		}
		uint8_t n = p[off + 1];
		bool ok;
		switch (p[off]) {
		case DT_GEN_SHORT_0:
			ok = n == 0;
			break;
		case DT_GEN_SHORT_1:
		case DT_DCS_SHORT_0:
			ok = n == 1;
			break;
		case DT_GEN_SHORT_2:
		case DT_DCS_SHORT_1:
			ok = n == 2;
			break;
		case DT_GEN_LONG:
			ok = true;
			break;
		case DT_DCS_LONG:
			ok = n >= 1;
			break;
		default:
			ok = false;
			break;
		}
		if (!ok) {
			return false;
		}
		off += 2 + (size_t)n;
	}
	return true;
}

static bool
dsi_panel_parse(const struct dsi_props *props, struct dsi_panel *out, const char **why)
{
	const struct dsi_prop *id = &props->id, *modes = &props->modes, *lanes = &props->dsi_lanes;
	const struct dsi_prop *format = &props->dsi_format, *init = &props->init;
	uint32_t mode_bits, dsi_bits, bus_bits;

	if (!id->val || !id->len || id->len > sizeof(out->id)) {
		*why = "pie,id";
		return false;
	}
	if (!modes->val || !modes->len || modes->len % (4 * MODE_CELLS)) {
		*why = "pie,modes";
		return false;
	}
	if (!lanes->val || lanes->len != 4 || !be(lanes->val) || be(lanes->val) > 4) {
		*why = "pie,dsi-lanes";
		return false;
	}
	if (!is_string(format, "rgb888")) {
		*why = "pie,dsi-format";
		return false;
	}
	if (!words(&props->mode_flags, mode_words, RKD_COUNT(mode_words), &mode_bits) ||
	    ((mode_bits & RKD_BIT(MODE_HSYNC_LOW)) && (mode_bits & RKD_BIT(MODE_HSYNC_HIGH))) ||
	    ((mode_bits & RKD_BIT(MODE_VSYNC_LOW)) && (mode_bits & RKD_BIT(MODE_VSYNC_HIGH)))) {
		*why = "pie,mode-flags";
		return false;
	}
	if (!words(&props->dsi_flags, dsi_words, RKD_COUNT(dsi_words), &dsi_bits) || !(dsi_bits & RKD_BIT(DSI_VIDEO)) ||
	    ((dsi_bits & RKD_BIT(DSI_BURST)) && (dsi_bits & RKD_BIT(DSI_SYNC_PULSE))) || !(dsi_bits & RKD_BIT(DSI_LP_COMMANDS))) {
		*why = "pie,dsi-flags";
		return false;
	}
	if (!words(&props->bus_flags, bus_words, RKD_COUNT(bus_words), &bus_bits)) {
		*why = "pie,bus-flags";
		return false;
	}
	if (!init->val || !init_ok(init->val, init->len)) {
		*why = "pie,init";
		return false;
	}

	bool found = false;
	uint64_t best = 0;
	for (uint32_t off = 0; off < modes->len; off += 4 * MODE_CELLS) {
		struct dsi_mode m;
		if (!mode_at(modes->val + off, &m)) {
			*why = "pie,modes";
			return false;
		}
		uint64_t r = refresh_mhz(&m), d = r > REFRESH_MHZ ? r - REFRESH_MHZ : REFRESH_MHZ - r;
		if (!found || d < best) {
			out->mode = m;
			best = d;
			found = true;
		}
	}
	out->mode.hsync_low = (mode_bits & RKD_BIT(MODE_HSYNC_LOW)) != 0;
	out->mode.vsync_low = (mode_bits & RKD_BIT(MODE_VSYNC_LOW)) != 0;
	for (unsigned i = 0; i < id->len; i++) {
		out->id[i] = id->val[i];
	}
	out->id_len = id->len;
	out->lanes = be(lanes->val);
	out->burst = (dsi_bits & RKD_BIT(DSI_BURST)) != 0;
	out->sync_pulses = (dsi_bits & RKD_BIT(DSI_SYNC_PULSE)) != 0;
	out->no_eot = (dsi_bits & RKD_BIT(DSI_NO_EOT)) != 0;
	out->lp_commands = (dsi_bits & RKD_BIT(DSI_LP_COMMANDS)) != 0;
	out->init = init->val;
	out->init_len = init->len;
	return true;
}

static bool
dsi_panel_matches(const struct dsi_panel *panel, const uint8_t *id, size_t n)
{
	if (n < panel->id_len) {
		return false;
	}
	for (unsigned i = 0; i < panel->id_len; i++) {
		if (id[i] != panel->id[i]) {
			return false;
		}
	}
	return true;
}

static uint32_t
byte_clocks(uint32_t pixels, uint32_t lane_kbps, uint32_t clock_khz)
{
	uint64_t den = 8ull * clock_khz;
	return (uint32_t)(((uint64_t)pixels * lane_kbps + den / 2) / den);
}

static bool
dsi_timing(const struct dsi_mode *mode, unsigned lanes, uint32_t lane_kbps, struct dsi_timing *t)
{
	if (!lanes || !mode->clock_khz || (uint64_t)lane_kbps * lanes < 24ull * mode->clock_khz) {
		return false;
	}
	t->hsa = byte_clocks(mode->hsync_end - mode->hsync_start, lane_kbps, mode->clock_khz);
	t->hbp = byte_clocks(mode->htotal - mode->hsync_end, lane_kbps, mode->clock_khz);
	t->hline = byte_clocks(mode->htotal, lane_kbps, mode->clock_khz);
	t->vsa = mode->vsync_end - mode->vsync_start;
	t->vbp = mode->vtotal - mode->vsync_end;
	t->vfp = mode->vsync_start - mode->vdisplay;
	t->vactive = mode->vdisplay;
	return t->hsa <= 0xfff && t->hbp <= 0xfff && t->hline <= 0x7fff && t->vsa <= 0x3ff && t->vbp <= 0x3ff &&
	    t->vfp <= 0x3ff && t->vactive <= 0x3fff;
}

static bool
rk_pll_exact(uint32_t khz, struct rk_pll *out)
{
	if (!khz || khz > PLL_OUT_MAX_KHZ) {
		return false;
	}
	for (uint32_t refdiv = 1; PLL_REF_KHZ / refdiv >= PLL_PFD_MIN_KHZ; refdiv++) {
		for (uint32_t p1 = 1; p1 <= PLL_POSTDIV_MAX; p1++) {
			for (uint32_t p2 = 1; p2 <= p1; p2++) {
				for (uint32_t div = 1; div <= PLL_DIV_MAX && (uint64_t)khz * div <= PLL_OUT_MAX_KHZ; div++) {
					uint64_t vco = (uint64_t)khz * div * p1 * p2;
					if (vco > PLL_VCO_MAX_KHZ) {
						break;
					}
					if (vco < PLL_VCO_MIN_KHZ || (vco * refdiv) % PLL_REF_KHZ) {
						continue;
					}
					uint64_t fbdiv = vco * refdiv / PLL_REF_KHZ;
					if (fbdiv < PLL_FBDIV_MIN || fbdiv > PLL_FBDIV_MAX) {
						continue;
					}
					out->refdiv = (uint8_t)refdiv;
					out->postdiv1 = (uint8_t)p1;
					out->postdiv2 = (uint8_t)p2;
					out->fbdiv = (uint16_t)fbdiv;
					out->div = (uint16_t)div;
					return true;
				}
			}
		}
	}
	return false;
}

/* The VOP2 overlay with one window as the only layer of video port 0 or 1. */

static bool
is_window(unsigned win)
{
	return win <= VOP2_SMART0 || win == VOP2_ESMART1 || win == VOP2_SMART1;
}

static unsigned
port_shift(unsigned win)
{
	switch (win) {
	case VOP2_CLUSTER0:
		return 16;
	case VOP2_CLUSTER1:
		return 18;
	case VOP2_ESMART0:
		return 24;
	case VOP2_ESMART1:
		return 26;
	case VOP2_SMART0:
		return 28;
	default:
		return 30;
	}
}

static unsigned
vop2_win_port(uint32_t port_sel, unsigned win)
{
	return (port_sel >> port_shift(win)) & 3;
}

static bool
in_place(const uint8_t *order, bool distinct, uint32_t layer_sel, uint32_t port_sel, unsigned vp, unsigned win,
    struct vop2_ovl *out)
{
	unsigned mux0 = port_sel & 0xf, mux1 = (port_sel >> 4) & 0xf;
	unsigned n0 = mux0 == PORT0_NONE ? 0 : mux0 + 1, first, count;
	if (!distinct || n0 > LAYERS) {
		return false;
	}
	if (vp == 0) {
		first = 0;
		count = n0;
	} else {
		if (mux1 >= LAYERS || mux1 + 1 <= n0) {
			return false;
		}
		first = n0;
		count = mux1 + 1 - n0;
	}
	if (count == 0) {
		return false;
	}
	bool mine = false, consistent = true;
	uint32_t off = 0;
	for (unsigned i = first; i < first + count; i++) {
		consistent = consistent && vop2_win_port(port_sel, order[i]) == vp;
		if (order[i] == win) {
			mine = true;
		} else {
			off |= 1u << order[i];
		}
	}
	if (!mine || !consistent) {
		return false;
	}
	out->layer_sel = layer_sel;
	out->port_sel = port_sel;
	out->off = off;
	return true;
}

static bool
vop2_overlay_vp(uint32_t layer_sel, uint32_t port_sel, unsigned vp, unsigned win, struct vop2_ovl *out)
{
	if (vp > 1 || !is_window(win)) {
		return false;
	}
	uint8_t order[LAYERS];
	unsigned n = 0;
	uint32_t seen = 0;
	for (unsigned i = 0; i < LAYERS; i++) {
		unsigned w = (layer_sel >> (4 * i)) & 7;
		if (is_window(w) && !(seen & (1u << w))) {
			order[n++] = (uint8_t)w;
			seen |= 1u << w;
		}
	}
	bool distinct = n == LAYERS && !(layer_sel & ~0x00777777u);
	for (unsigned i = 0; i < LAYERS; i++) {
		if (!(seen & (1u << layer_windows[i]))) {
			order[n++] = layer_windows[i];
			seen |= 1u << layer_windows[i];
		}
	}
	if (in_place(order, distinct, layer_sel, port_sel, vp, win, out)) {
		return true;
	}

	unsigned other = vp ^ 1;
	uint8_t keep[LAYERS], rest[LAYERS], spare[LAYERS];
	unsigned nk = 0, n2 = 0, ns = 0;
	uint32_t off = 0;
	for (unsigned i = 0; i < LAYERS; i++) {
		unsigned w = order[i], port = vop2_win_port(port_sel, w);
		if (w == win) {
			continue;
		}
		if (port == other) {
			keep[nk++] = (uint8_t)w;
		} else if (port == 2) {
			rest[n2++] = (uint8_t)w;
		} else {
			spare[ns++] = (uint8_t)w;
			off |= 1u << w;
		}
	}
	unsigned first_spare = 0;
	if (nk == 0) {
		if (ns == 0) {
			return false;
		}
		keep[nk++] = spare[first_spare++];
	}
	for (unsigned i = first_spare; i < ns; i++) {
		rest[n2++] = spare[i];
	}

	uint32_t layers = 0, sel = 0;
	unsigned slot = 0;
	if (vp == 0) {
		layers |= (uint32_t)win << (4 * slot++);
	}
	for (unsigned i = 0; i < nk; i++, slot++) {
		layers |= (uint32_t)keep[i] << (4 * slot);
		sel |= other << port_shift(keep[i]);
	}
	if (vp == 1) {
		layers |= (uint32_t)win << (4 * slot++);
		sel |= 1u << port_shift(win);
	}
	for (unsigned i = 0; i < n2; i++, slot++) {
		layers |= (uint32_t)rest[i] << (4 * slot);
		sel |= 2u << port_shift(rest[i]);
	}
	unsigned mux0 = vp == 0 ? 0 : nk - 1, mux1 = nk;
	out->layer_sel = layers | (layer_sel & ~0x00777777u);
	out->port_sel = (port_sel & ~(PORT_SEL_SEL_MASK | PORT_SEL_MUX_MASK)) | sel |
	    ((LAYERS - 1) << 8) | (mux1 << 4) | mux0;
	out->off = off;
	return true;
}

/* The hardware. */

static uint64_t
bank_clocks(const struct panel_hw *h, unsigned bank)
{
	return gpio_banks[bank].pmu ? h->pmucru : h->cru;
}

static void
iomux(const struct panel_hw *h, unsigned bank, unsigned pin, unsigned func)
{
	uint64_t a = bank == 0 ? h->pmugrf + PMUGRF_IOMUX(pin) : h->grf + GRF_IOMUX(bank, pin);
	wr_masked(a, IOMUX_FUNC << IOMUX_SHIFT(pin), func << IOMUX_SHIFT(pin));
}

static bool
bank_ready(const struct panel_hw *h, unsigned bank)
{
	uint64_t clk = bank_clocks(h, bank);
	if (rd(clk + gpio_banks[bank].rst) & (1u << gpio_banks[bank].rst_bit)) {
		return false;
	}
	uint32_t mask = 1u << gpio_banks[bank].gate_bit;
	wr_masked(clk + gpio_banks[bank].gate, mask, 0);
	return !(rd(clk + gpio_banks[bank].gate) & mask);
}

static bool
pin_out(const struct panel_hw *h, const struct pin *p, bool active)
{
	if (!p->present) {
		return true;
	}
	if (!bank_ready(h, p->bank)) {
		return false;
	}
	unsigned bit = p->num % 16;
	uint32_t level = active != p->active_low;
	wr(p->gpio + GPIO_SWPORT_DR(p->num), 1u << (bit + 16) | level << bit);
	wr(p->gpio + GPIO_SWPORT_DDR(p->num), 1u << (bit + 16) | 1u << bit);
	iomux(h, p->bank, p->num, 0);
	return true;
}

static bool
vo_on(const struct panel_hw *h)
{
	wr_masked(h->cru + CRU_GATE(20), GATE20_VO | GATE20_DCLK_VOP(1), 0);
	wr_masked(h->cru + CRU_GATE(21), GATE21_DSITX0, 0);
	wr_masked(h->cru + CRU_GATE(33), GATE33_DSIPHY0, 0);
	wr_masked(h->pmucru + PMUCRU_GATE(2), PMUGATE2_DSIPHY0_REF, 0);
	if (RKGraphicsVOWake() != kIOReturnSuccess) {
		return false;
	}
	wr_masked(h->cru + CRU_SOFTRST(16), SOFTRST16_VO | SOFTRST16_DCLK_VOP1, 0);
	IODelay(10);
	return true;
}

static bool
pixel_clock(const struct panel_hw *h, const struct rk_pll *pll)
{
	const uint32_t con0_mask = VPLL_CON0_BYPASS | VPLL_CON0_POSTDIV1 | VPLL_CON0_FBDIV;
	const uint32_t con1_mask = VPLL_CON1_PD | VPLL_CON1_DSMPD | VPLL_CON1_POSTDIV2 | VPLL_CON1_REFDIV;

	wr_masked(h->cru + CRU_MODE_CON00, MODE_VPLL, MODE_VPLL_XIN24M);
	wr_masked(h->cru + CRU_VPLL_CON(0), con0_mask, (uint32_t)pll->postdiv1 << 12 | pll->fbdiv);
	wr_masked(h->cru + CRU_VPLL_CON(1), con1_mask,
	    VPLL_CON1_DSMPD | (uint32_t)pll->postdiv2 << 6 | pll->refdiv);
	if (!wait_bits(h->cru + CRU_VPLL_CON(1), VPLL_CON1_LOCK, VPLL_CON1_LOCK)) {
		return false;
	}
	wr_masked(h->cru + CRU_MODE_CON00, MODE_VPLL, MODE_VPLL_PLL);
	wr_masked(h->cru + CRU_CLKSEL(40), DCLK_VOP_SEL | DCLK_VOP_DIV, DCLK_VOP_SEL_VPLL | (uint32_t)(pll->div - 1));
	return true;
}

static void
dphy_wr(const struct panel_hw *h, unsigned reg, uint32_t val)
{
	wr(h->dphy + DPHY_REG(reg), val & 0xff);
}

static bool
link_up(const struct panel_hw *h, const struct dsi_panel *p)
{
	uint64_t dsi = h->dsi;
	uint32_t esc_div = (DPHY_LANE_KBPS / 8 + DSI_ESC_MAX_KHZ - 1) / DSI_ESC_MAX_KHZ;

	wr_masked(h->cru + CRU_SOFTRST(17), SOFTRST17_DSITX0, SOFTRST17_DSITX0);
	wr_masked(h->cru + CRU_SOFTRST(27), SOFTRST27_DSIPHY0, SOFTRST27_DSIPHY0);
	IODelay(10);
	wr_masked(h->cru + CRU_SOFTRST(17), SOFTRST17_DSITX0, 0);
	wr_masked(h->cru + CRU_SOFTRST(27), SOFTRST27_DSIPHY0, 0);
	IODelay(10);
	wr_masked(h->grf + GRF_VO_CON0, VO_CON0_DSI0, 0);
	wr_masked(h->grf + GRF_VO_CON2, VO_CON2_DSIPHY0, 0);
	wr_masked(h->pmucru + PMUCRU_CLKSEL(8), CLKSEL8_DSIPHY0_REF_OSC, CLKSEL8_DSIPHY0_REF_OSC);

	wr(dsi + DSI_PWR_UP, 0);
	wr(dsi + DSI_PHY_RSTZ, 0);
	wr(dsi + DSI_CLKMGR_CFG, DSI_TO_CLK_DIVISION << 8 | esc_div);
	wr(dsi + DSI_DPI_LP_CMD_TIM, DSI_LP_CMD_BYTES << 16 | DSI_LP_CMD_BYTES);
	wr(dsi + DSI_PCKHDL_CFG, PCKHDL_CRC_RX | PCKHDL_ECC_RX | PCKHDL_BTA | (p->no_eot ? 0 : PCKHDL_EOTP_TX));
	wr(dsi + DSI_GEN_VCID, 0);
	wr(dsi + DSI_MODE_CFG, MODE_COMMAND);
	wr(dsi + DSI_CMD_MODE_CFG, p->lp_commands ? CMD_MODE_ALL_LP : 0);
	wr(dsi + DSI_TO_CNT_CFG, DSI_HSTX_TO << 16 | DSI_LPRX_TO);
	wr(dsi + DSI_HS_RD_TO_CNT, 0);
	wr(dsi + DSI_LP_RD_TO_CNT, 0);
	wr(dsi + DSI_HS_WR_TO_CNT, 0);
	wr(dsi + DSI_LP_WR_TO_CNT, 0);
	wr(dsi + DSI_BTA_TO_CNT, DSI_BTA_TO);
	wr(dsi + DSI_LPCLK_CTRL, 0);
	wr(dsi + DSI_PHY_TMR_LPCLK_CFG, DSI_CLK_HS2LP << 16 | DSI_CLK_LP2HS);
	wr(dsi + DSI_PHY_TMR_CFG, DSI_HS2LP << 24 | DSI_LP2HS << 16 | DSI_MAX_RD_TIME);
	wr(dsi + DSI_PHY_IF_CFG, DSI_STOP_WAIT << 8 | (p->lanes - 1));
	wr(dsi + DSI_PHY_RSTZ, PHY_ENABLECLK);

	dphy_wr(h, DPHY_PREDIV, PREDIV_RESERVED | ((DPHY_PLL_FBDIV >> 8) ? PREDIV_FBDIV8 : 0) | DPHY_PLL_PREDIV);
	dphy_wr(h, DPHY_FBDIV, DPHY_PLL_FBDIV & 0xff);
	dphy_wr(h, DPHY_POSTDIV, POSTDIV_ON);
	for (unsigned reg = DPHY_ANALOG_FIRST; reg < sizeof(dphy_analog); reg++) {
		if (reg != DPHY_PREDIV && reg != DPHY_FBDIV && reg != DPHY_POSTDIV) {
			dphy_wr(h, reg, dphy_analog[reg]);
		}
	}
	dphy_wr(h, DPHY_PLL, PLL_RESERVED | PLL_SYNRST);
	dphy_wr(h, DPHY_LANES, LANES_CLK | LANES_DATA(p->lanes) | LANES_POWER_WORK);
	dphy_wr(h, DPHY_PLL, PLL_RESERVED);
	IODelay(DPHY_ANALOG_RESET_US);
	dphy_wr(h, DPHY_DIGITAL, DIGITAL_RESERVED);
	dphy_wr(h, DPHY_DIGITAL, DIGITAL_RESERVED | DIGITAL_RSTN);
	for (unsigned i = 0; i < sizeof(dphy_clock_lane); i++) {
		dphy_wr(h, DPHY_CLOCK_LANE + i, dphy_clock_lane[i]);
		for (unsigned n = 0; n < p->lanes; n++) {
			dphy_wr(h, DPHY_DATA_LANE(n) + i, dphy_data_lane[i]);
		}
	}

	wr(dsi + DSI_PHY_RSTZ, PHY_ENABLECLK | PHY_RSTZ | PHY_SHUTDOWNZ);
	uint32_t stop = PHY_STOP_CLK;
	for (unsigned i = 0; i < p->lanes; i++) {
		stop |= phy_stop_lane[i];
	}
	if (!wait_bits(dsi + DSI_PHY_STATUS, PHY_LOCK, PHY_LOCK) || !wait_bits(dsi + DSI_PHY_STATUS, stop, stop)) {
		IOLog("RKDSIDisplay: D-PHY status 0x%x\n", rd(dsi + DSI_PHY_STATUS));
		return false;
	}
	wr(dsi + DSI_PWR_UP, 1);
	return true;
}

static void
link_down(const struct panel_hw *h)
{
	wr(h->dsi + DSI_PWR_UP, 0);
	wr(h->dsi + DSI_PHY_RSTZ, 0);
}

static bool
packet(const struct panel_hw *h, uint8_t type, const uint8_t *data, unsigned len)
{
	uint64_t dsi = h->dsi;
	uint32_t hdr;
	if (type == DT_GEN_LONG || type == DT_DCS_LONG) {
		for (unsigned i = 0; i < len; i += 4) {
			uint32_t word = 0;
			for (unsigned b = 0; b < 4 && i + b < len; b++) {
				word |= (uint32_t)data[i + b] << (8 * b);
			}
			if (!wait_bits(dsi + DSI_CMD_PKT_STATUS, PKT_GEN_PLD_W_FULL, 0)) {
				return false;
			}
			wr(dsi + DSI_GEN_PLD_DATA, word);
		}
		hdr = (len >> 8) << 16 | (len & 0xff) << 8 | type;
	} else {
		hdr = (len > 1 ? (uint32_t)data[1] << 16 : 0) | (len > 0 ? (uint32_t)data[0] << 8 : 0) | type;
	}
	if (!wait_bits(dsi + DSI_CMD_PKT_STATUS, PKT_GEN_CMD_FULL, 0)) {
		return false;
	}
	wr(dsi + DSI_GEN_HDR, hdr);
	return wait_bits(dsi + DSI_CMD_PKT_STATUS, PKT_GEN_CMD_EMPTY | PKT_GEN_PLD_W_EMPTY,
	    PKT_GEN_CMD_EMPTY | PKT_GEN_PLD_W_EMPTY);
}

static bool
dcs(const struct panel_hw *h, uint8_t cmd)
{
	return packet(h, DT_DCS_SHORT_0, &cmd, 1);
}

static unsigned
dcs_read(const struct panel_hw *h, uint8_t cmd, uint8_t *buf, unsigned max)
{
	uint64_t dsi = h->dsi;
	for (unsigned i = 0; i < 64 && !(rd(dsi + DSI_CMD_PKT_STATUS) & PKT_GEN_PLD_R_EMPTY); i++) {
		rd(dsi + DSI_GEN_PLD_DATA);
	}
	uint8_t size[2] = { (uint8_t)max, 0 };
	if (!packet(h, DT_MAX_RETURN_SIZE, size, 2) || !packet(h, DT_DCS_READ_0, &cmd, 1) ||
	    !wait_bits(dsi + DSI_CMD_PKT_STATUS, PKT_GEN_RD_BUSY, 0)) {
		return 0;
	}
	unsigned n = 0;
	while (n < max && !(rd(dsi + DSI_CMD_PKT_STATUS) & PKT_GEN_PLD_R_EMPTY)) {
		uint32_t word = rd(dsi + DSI_GEN_PLD_DATA);
		for (unsigned b = 0; b < 4 && n < max; b++) {
			buf[n++] = (uint8_t)(word >> (8 * b));
		}
	}
	return n;
}

static bool
send_init(const struct panel_hw *h, const struct dsi_panel *p, unsigned *sent)
{
	*sent = 0;
	for (size_t off = 0; off + 2 <= p->init_len;) {
		uint8_t type = p->init[off], len = p->init[off + 1];
		if (!packet(h, type, p->init + off + 2, len)) {
			return false;
		}
		off += 2 + (size_t)len;
		(*sent)++;
	}
	return true;
}

static void
video_mode(const struct panel_hw *h, const struct dsi_panel *p, const struct dsi_timing *t)
{
	uint64_t dsi = h->dsi;
	uint32_t type = p->burst ? VID_BURST : p->sync_pulses ? VID_SYNC_PULSES : VID_SYNC_EVENTS;
	wr(dsi + DSI_DPI_VCID, 0);
	wr(dsi + DSI_DPI_COLOR_CODING, COLOR_CODING_24BIT);
	wr(dsi + DSI_DPI_CFG_POL, (p->mode.hsync_low ? CFG_POL_HSYNC_LOW : 0) | (p->mode.vsync_low ? CFG_POL_VSYNC_LOW : 0));
	wr(dsi + DSI_VID_PKT_SIZE, p->mode.hdisplay);
	wr(dsi + DSI_VID_NUM_CHUNKS, 0);
	wr(dsi + DSI_VID_NULL_SIZE, 0);
	wr(dsi + DSI_VID_HSA_TIME, t->hsa);
	wr(dsi + DSI_VID_HBP_TIME, t->hbp);
	wr(dsi + DSI_VID_HLINE_TIME, t->hline);
	wr(dsi + DSI_VID_VSA_LINES, t->vsa);
	wr(dsi + DSI_VID_VBP_LINES, t->vbp);
	wr(dsi + DSI_VID_VFP_LINES, t->vfp);
	wr(dsi + DSI_VID_VACTIVE_LINES, t->vactive);
	wr(dsi + DSI_VID_MODE_CFG, VID_LP_ALL | (p->lp_commands ? VID_LP_CMD_EN : 0) | type);
	wr(dsi + DSI_LPCLK_CTRL, LPCLK_TXREQUESTCLKHS);
	wr(dsi + DSI_MODE_CFG, MODE_VIDEO);
	dsb();
}

static bool
win_cluster(unsigned win)
{
	return win == VOP2_CLUSTER0 || win == VOP2_CLUSTER1;
}

static bool
win_on(uint64_t vop, unsigned win)
{
	uint64_t w = vop + windows[win].base;
	if (win_cluster(win)) {
		return (rd(w + CLUSTER_CTRL) & CLUSTER_EN) || (rd(w + CLUSTER_WIN_CTRL0(0)) & CLUSTER_WIN_EN) ||
		       (rd(w + CLUSTER_WIN_CTRL0(1)) & CLUSTER_WIN_EN);
	}
	for (unsigned r = 0; r < 4; r++) {
		if (rd(w + WIN_REGION_MST_CTL(r)) & MST_CTL_EN) {
			return true;
		}
	}
	return false;
}

static void
win_off(uint64_t vop, unsigned win)
{
	uint64_t w = vop + windows[win].base;
	if (win_cluster(win)) {
		for (unsigned i = 0; i < 2; i++) {
			wr(w + CLUSTER_WIN_CTRL0(i), rd(w + CLUSTER_WIN_CTRL0(i)) & ~CLUSTER_WIN_EN);
		}
		wr(w + CLUSTER_CTRL, rd(w + CLUSTER_CTRL) & ~CLUSTER_EN);
		return;
	}
	for (unsigned r = 0; r < 4; r++) {
		wr(w + WIN_REGION_MST_CTL(r), rd(w + WIN_REGION_MST_CTL(r)) & ~MST_CTL_EN);
	}
}

static void
vp1_timing(uint64_t vp, const struct dsi_mode *m)
{
	uint32_t hact_st = m->htotal - m->hsync_start, vact_st = m->vtotal - m->vsync_start;
	uint32_t hact = hact_st << 16 | (hact_st + m->hdisplay), vact = vact_st << 16 | (vact_st + m->vdisplay);

	wr(vp + VP_HTOTAL_HS_END, (uint32_t)m->htotal << 16 | (uint32_t)(m->hsync_end - m->hsync_start));
	wr(vp + VP_HACT_ST_END, hact);
	wr(vp + VP_VTOTAL_VS_END, (uint32_t)m->vtotal << 16 | (uint32_t)(m->vsync_end - m->vsync_start));
	wr(vp + VP_VACT_ST_END, vact);
	wr(vp + VP_POST_HACT_INFO, hact);
	wr(vp + VP_POST_VACT_INFO, vact);
	wr(vp + VP_POST_SCL_FACTOR, POST_SCL_FACTOR_1);
	wr(vp + VP_POST_SCL_CTRL, 0);
	wr(vp + VP_PRE_SCAN_HTIMING,
	    (uint32_t)(m->hdisplay / 2 + DP_BG_DLY - 1) << 16 | (uint32_t)(m->hsync_end - m->hsync_start));
	wr(vp + VP_DSP_BG, 0);
	wr(vp + VP_BCSH_CTRL, 0);
}

static void
window(uint64_t vop, uint64_t fb, const struct dsi_mode *m)
{
	uint64_t w = vop + windows[VOP2_SMART0].base;
	uint32_t size = (uint32_t)(m->vdisplay - 1) << 16 | (uint32_t)(m->hdisplay - 1);

	wr(w + WIN_CTRL0, 0);
	wr(w + WIN_CTRL1, rd(w + WIN_CTRL1) & ~CTRL1_YMIR);
	for (unsigned r = 1; r < 4; r++) {
		wr(w + WIN_REGION_MST_CTL(r), rd(w + WIN_REGION_MST_CTL(r)) & ~MST_CTL_EN);
	}
	wr(w + WIN_REGION0_MST_YRGB, (uint32_t)fb);
	wr(w + WIN_REGION0_VIR, m->hdisplay);
	wr(w + WIN_REGION0_ACT_INFO, size);
	wr(w + WIN_REGION0_DSP_INFO, size);
	wr(w + WIN_REGION0_DSP_OFFSET, 0);
	wr(w + WIN_REGION0_SCL_CTRL, 0);
	wr(w + WIN_REGION_MST_CTL(0), MST_CTL_ARGB8888 | MST_CTL_EN);
}

static bool
vp1_wait_running(uint64_t vop)
{
	uint32_t line = (rd(vop + VOP2_STATUS(1)) >> 16) & 0x1fff;
	for (unsigned ms = 0; ms < 60; ms++) {
		IODelay(1000);
		if (((rd(vop + VOP2_STATUS(1)) >> 16) & 0x1fff) != line) {
			return true;
		}
	}
	return false;
}

static void
vp1_standby(const struct panel_hw *h)
{
	uint64_t vp = h->vop + VOP2_VP(1);
	uint32_t ctrl = rd(vp + VP_DSP_CTRL);
	if (!(ctrl & DSP_CTRL_STANDBY)) {
		wr(vp + VP_DSP_CTRL, ctrl | DSP_CTRL_STANDBY);
		IODelay(50000);
	}
}

static void
vp1_inface(const struct panel_hw *h, const struct dsi_mode *m)
{
	uint64_t vop = h->vop;
	wr(vop + VOP2_DSP_INFACE_CTRL, rd(vop + VOP2_DSP_INFACE_CTRL) | INFACE_CTRL_REGDONE_IMD);
	wr(vop + VOP2_DSP_INFACE_EN,
	    (rd(vop + VOP2_DSP_INFACE_EN) & ~INFACE_EN_MIPI0_MUX) | INFACE_EN_MIPI0_MUX_VP1 | INFACE_EN_MIPI0);
	wr(vop + VOP2_DSP_INFACE_POL, (rd(vop + VOP2_DSP_INFACE_POL) & ~INFACE_POL_MIPI) | INFACE_POL_REGDONE_IMD |
	    (m->hsync_low ? 0 : INFACE_POL_MIPI_HSYNC) | (m->vsync_low ? 0 : INFACE_POL_MIPI_VSYNC));
}

static bool
vp1_configure(const struct panel_hw *h, const struct dsi_mode *m, uint64_t fb, uint32_t *ctrl)
{
	uint64_t vop = h->vop, vp = vop + VOP2_VP(1);
	uint32_t layer_sel = rd(vop + VOP2_OVL_LAYER_SEL), port_sel = rd(vop + VOP2_OVL_PORT_SEL);
	struct vop2_ovl ovl;
	if (!vop2_overlay_vp(layer_sel, port_sel, 1, VOP2_SMART0, &ovl)) {
		IOLog("RKDSIDisplay: no overlay, layers 0x%08x ports 0x%08x\n", layer_sel, port_sel);
		return false;
	}
	uint32_t done = CFG_DONE_GLOBAL_EN | CFG_DONE_VP1 | windows[VOP2_SMART0].cfg_done;
	for (unsigned w = 0; w < 8; w++) {
		if ((ovl.off & (1u << w)) && win_on(vop, w)) {
			win_off(vop, w);
			done |= windows[w].cfg_done;
		}
	}
	if (h->rk3566) {
		wr(vop + VOP2_OTP_WIN_EN, 1);
	}
	wr(vop + VOP2_AUTO_GATING, rd(vop + VOP2_AUTO_GATING) & ~AUTO_GATING_EN);
	window(vop, fb, m);
	wr(vop + VOP2_OVL_CTRL, (rd(vop + VOP2_OVL_CTRL) & ~OVL_CTRL_VP1_YUV) | OVL_CTRL_REGDONE_IMD);
	if (ovl.layer_sel != layer_sel) {
		wr(vop + VOP2_OVL_LAYER_SEL, ovl.layer_sel);
	}
	if (ovl.port_sel != port_sel) {
		wr(vop + VOP2_OVL_PORT_SEL, ovl.port_sel);
	}
	wr(vop + VOP2_OVL_DP_BG_MIX(1), DP_BG_DLY << 24);
	vp1_timing(vp, m);
	wr(vp + VP_COLOR_CTRL, 0);
	wr(vp + VP_MIPI_CTRL, 0);
	uint32_t dsp_ctrl = DSP_CTRL_OUT_P888 | DSP_CTRL_PRE_DITHER_DOWN;
	wr(vp + VP_DSP_CTRL, DSP_CTRL_STANDBY | dsp_ctrl);
	vp1_inface(h, m);
	wr(vop + VOP2_REG_CFG_DONE, done << 16 | done);
	*ctrl = dsp_ctrl;
	return true;
}

static uint32_t
vp1_mode(const struct panel_hw *h, const struct dsi_mode *m)
{
	uint64_t vop = h->vop, vp = vop + VOP2_VP(1);
	if (h->rk3566) {
		wr(vop + VOP2_OTP_WIN_EN, 1);
	}
	wr(vop + VOP2_AUTO_GATING, rd(vop + VOP2_AUTO_GATING) & ~AUTO_GATING_EN);
	wr(vop + VOP2_OVL_CTRL, (rd(vop + VOP2_OVL_CTRL) & ~OVL_CTRL_VP1_YUV) | OVL_CTRL_REGDONE_IMD);
	wr(vop + VOP2_OVL_DP_BG_MIX(1), (rd(vop + VOP2_OVL_DP_BG_MIX(1)) & 0x00ffffffu) | DP_BG_DLY << 24);
	vp1_timing(vp, m);
	wr(vp + VP_COLOR_CTRL, 0);
	wr(vp + VP_MIPI_CTRL, 0);
	uint32_t dsp_ctrl = DSP_CTRL_OUT_P888 | DSP_CTRL_PRE_DITHER_DOWN;
	wr(vp + VP_DSP_CTRL, DSP_CTRL_STANDBY | dsp_ctrl);
	vp1_inface(h, m);
	uint32_t done = CFG_DONE_GLOBAL_EN | CFG_DONE_VP1;
	wr(vop + VOP2_REG_CFG_DONE, done << 16 | done);
	return dsp_ctrl;
}

/*
 * The panel up again: VO power, the DSI link, the panel's reset and init
 * list, the pixel clock, video port 1. While the console owns the display,
 * video port 1 shows the framebuffer at fb through Smart0 alone, under a
 * copy claim so that no native owner takes the display meanwhile. Otherwise
 * video port 1 gets its mode again and its windows, layers and ports are
 * left to their owner, which must commit them again after a wake. The
 * backlight is left to its own driver. 0, or the step that failed.
 */
static int
panel_up(const struct panel_hw *h, const struct panel_entry *entries, unsigned count, uint64_t fb, bool can_sleep)
{
	if (!vo_on(h)) {
		return 1;
	}
	vp1_standby(h);
	wr(h->vop + VOP2_DSP_INFACE_EN, rd(h->vop + VOP2_DSP_INFACE_EN) & ~INFACE_EN_MIPI0);
	if (!pin_out(h, &h->reset, true) || !pin_out(h, &h->power, true)) {
		return 2;
	}
	mdelay(can_sleep, POWER_ON_MS);
	const struct dsi_panel *first = &entries[0].panel;
	if (!link_up(h, first)) {
		return 3;
	}
	mdelay(can_sleep, RESET_MS);
	pin_out(h, &h->reset, false);
	mdelay(can_sleep, RESET_DONE_MS);
	uint8_t id[ID_BYTES] = { 0 };
	unsigned id_len = dcs_read(h, DCS_GET_DISPLAY_ID, id, ID_BYTES);
	const struct panel_entry *e = NULL;
	for (unsigned i = 0; i < count && !e; i++) {
		if (dsi_panel_matches(&entries[i].panel, id, id_len)) {
			e = &entries[i];
		}
	}
	if (!e) {
		IOLog("RKDSIDisplay: ID %02x %02x %02x, %u bytes\n", id[0], id[1], id[2], id_len);
		return 4;
	}
	const struct dsi_panel *p = &e->panel;
	const struct dsi_mode *m = &p->mode;
	if (p->lanes != first->lanes || p->no_eot != first->no_eot || p->lp_commands != first->lp_commands) {
		link_down(h);
		if (!link_up(h, p)) {
			return 5;
		}
	}
	unsigned sent;
	if (!send_init(h, p, &sent) || !dcs(h, DCS_EXIT_SLEEP_MODE)) {
		return 6;
	}
	mdelay(can_sleep, SLEEP_OUT_MS);
	if (!dcs(h, DCS_SET_DISPLAY_ON)) {
		return 7;
	}
	mdelay(can_sleep, DISPLAY_ON_MS);
	struct dsi_timing t;
	struct rk_pll pll;
	if (!dsi_timing(m, p->lanes, DPHY_LANE_KBPS, &t) || !rk_pll_exact(m->clock_khz, &pll)) {
		return 8;
	}
	if (!pixel_clock(h, &pll)) {
		return 9;
	}
	uint32_t vp1_ctrl;
	pie_console_copy_geometry_t binding;
	pie_console_copy_claim_t *claim = NULL;
	if (pie_console_binding_get(&binding) != 0 ||
	    pie_console_copy_claim(binding.generation, &claim, &binding) != 0) {
		claim = NULL;
	}
	if (claim == NULL) {
		vp1_ctrl = vp1_mode(h, m);
	} else if (!vp1_configure(h, m, fb, &vp1_ctrl)) {
		pie_console_copy_release(claim);
		return 10;
	}
	video_mode(h, p, &t);
	wr(h->vop + VOP2_VP(1) + VP_DSP_CTRL, vp1_ctrl);
	if (claim != NULL) {
		pie_console_copy_release(claim);
	}
	mdelay(can_sleep, 20);
	if (!vp1_wait_running(h->vop)) {
		return 11;
	}
	if (h->backlight.present && sBacklightFunc != 0xff) {
		iomux(h, h->backlight.bank, h->backlight.num, sBacklightFunc);
		sBacklightFunc = 0xff;
	}
	IOLog("RKDSIDisplay: %s up, %u packets\n", e->name, sent);
	return 0;
}

/* The panel dark for a sleep: video port 1 in standby, the link down, the panel in reset and off. */
static void
panel_down(const struct panel_hw *h)
{
	vp1_standby(h);
	wr(h->vop + VOP2_DSP_INFACE_EN, rd(h->vop + VOP2_DSP_INFACE_EN) & ~INFACE_EN_MIPI0);
	link_down(h);
	pin_out(h, &h->reset, true);
	pin_out(h, &h->power, false);
	const struct pin *b = &h->backlight;
	if (b->present && sBacklightFunc == 0xff) {
		uint64_t a = b->bank == 0 ? h->pmugrf + PMUGRF_IOMUX(b->num) : h->grf + GRF_IOMUX(b->bank, b->num);
		sBacklightFunc = (uint8_t)((rd(a) >> IOMUX_SHIFT(b->num)) & IOMUX_FUNC);
		pin_out(h, b, false);
	}
}

} /* namespace rkdsi */

using namespace rkdsi;

class RKDSIDisplay : public IOService
{
	OSDeclareDefaultStructors(RKDSIDisplay);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3,
	    void *p4) APPLE_KEXT_OVERRIDE;

	void wake(void);
	static bool suspendHandler(void *arg, bool entering);

private:
	bool findHardware(IOService *provider);
	bool gpioSpec(IORegistryEntry *node, const char *name, struct pin *p);
	void backlightPin(IORegistryEntry *panel);
	IOMemoryMap *mapCompatible(const char *compat);

	struct panel_hw hw;
	struct panel_entry entries[MAX_PANELS];
	unsigned count;
	uint64_t fb;
	OSArray *held;
	IOLock *lock;
	thread_call_t wakeCall;
	bool dark, hookSet, wakeCancelled;
	volatile bool stopping;
};

#define super IOService
OSDefineMetaClassAndStructors(RKDSIDisplay, IOService);

static void
display_call(thread_call_param_t owner, thread_call_param_t)
{
	((RKDSIDisplay *)owner)->wake();
}

static uint32_t
cellAt(IORegistryEntry *node, const char *name, unsigned index, bool *ok)
{
	OSData *d = node != NULL ? OSDynamicCast(OSData, node->getProperty(name)) : NULL;
	if (d == NULL || d->getLength() < 4 * (index + 1)) {
		*ok = false;
		return 0;
	}
	*ok = true;
	return OSReadBigInt32(d->getBytesNoCopy(), 4 * index);
}

static bool
nodeCompatible(IORegistryEntry *node, const char *name)
{
	OSString *key = OSString::withCString(name);
	bool yes = node != NULL && key != NULL && IODTCompareNubName(node, key, NULL);
	OSSafeReleaseNULL(key);
	return yes;
}

static bool
nodeEnabled(IORegistryEntry *node)
{
	OSData *s = OSDynamicCast(OSData, node->getProperty("status"));
	if (s == NULL) {
		return true;
	}
	const char *v = (const char *)s->getBytesNoCopy();
	return (s->getLength() == 5 && !memcmp(v, "okay", 5)) || (s->getLength() == 3 && !memcmp(v, "ok", 3));
}

IOMemoryMap *
RKDSIDisplay::mapCompatible(const char *compat)
{
	IOMemoryMap *map = RKMapCompatible(compat);
	if (map != NULL) {
		held->setObject(map);
		map->release();
	}
	return map;
}

bool
RKDSIDisplay::gpioSpec(IORegistryEntry *node, const char *name, struct pin *p)
{
	p->present = false;
	OSData *d = OSDynamicCast(OSData, node->getProperty(name));
	if (d == NULL) {
		return true;
	}
	if (d->getLength() != 12) {
		return false;
	}
	const uint8_t *v = (const uint8_t *)d->getBytesNoCopy();
	uint32_t num = be(v + 4);
	IORegistryEntry *ctrl = RKFindPHandle(IORegistryEntry::getRegistryRoot(), be(v));
	IOMemoryMap *map = ctrl != NULL && ctrl->getProperty("gpio-controller") != NULL ? RKMapNode(ctrl) : NULL;
	OSSafeReleaseNULL(ctrl);
	if (map == NULL || num >= 32) {
		OSSafeReleaseNULL(map);
		return false;
	}
	uint64_t base = map->getPhysicalAddress();
	for (unsigned b = 0; b < RKD_COUNT(gpio_banks); b++) {
		if (base == gpio_banks[b].base) {
			p->gpio = map->getVirtualAddress();
			p->bank = (uint8_t)b;
			p->num = (uint8_t)num;
			p->active_low = (be(v + 8) & 1) != 0;
			p->present = true;
			held->setObject(map);
			map->release();
			return true;
		}
	}
	map->release();
	return false;
}

/* The backlight PWM's pin, from the panel's backlight, its pwms and their pinctrl-0. */
void
RKDSIDisplay::backlightPin(IORegistryEntry *panel)
{
	static const char *const path[3] = { "backlight", "pwms", "pinctrl-0" };
	IORegistryEntry *node = panel;
	panel->retain();
	for (unsigned i = 0; i < 3 && node != NULL; i++) {
		bool ok;
		uint32_t h = cellAt(node, path[i], 0, &ok);
		node->release();
		node = ok ? RKFindPHandle(IORegistryEntry::getRegistryRoot(), h) : NULL;
	}
	OSData *d = node != NULL ? OSDynamicCast(OSData, node->getProperty("rockchip,pins")) : NULL;
	if (d != NULL && d->getLength() >= 16) {
		const uint8_t *v = (const uint8_t *)d->getBytesNoCopy();
		uint32_t bank = be(v), num = be(v + 4);
		IOMemoryDescriptor *md = bank < RKD_COUNT(gpio_banks) && num < 32 ?
		    IOMemoryDescriptor::withPhysicalAddress(gpio_banks[bank].base, 0x100, kIODirectionInOut) : NULL;
		IOMemoryMap *map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
		OSSafeReleaseNULL(md);
		if (map != NULL) {
			hw.backlight.gpio = map->getVirtualAddress();
			hw.backlight.bank = (uint8_t)bank;
			hw.backlight.num = (uint8_t)num;
			hw.backlight.active_low = false;
			hw.backlight.present = true;
			held->setObject(map);
			map->release();
		}
	}
	OSSafeReleaseNULL(node);
	if (!hw.backlight.present) {
		IOLog("RKDSIDisplay: no backlight pin; it stays on in sleeps\n");
	}
}

bool
RKDSIDisplay::findHardware(IOService *provider)
{
	IOMemoryMap *vop = mapCompatible("rockchip,rk3566-vop");
	hw.rk3566 = vop != NULL;
	if (vop == NULL) {
		vop = mapCompatible("rockchip,rk3568-vop");
	}
	IOMemoryMap *cru = mapCompatible("rockchip,rk3568-cru"), *pmucru = mapCompatible("rockchip,rk3568-pmucru");
	IOMemoryMap *pmu = mapCompatible("rockchip,rk3568-pmu"), *grf = mapCompatible("rockchip,rk3568-grf");
	IOMemoryMap *pmugrf = mapCompatible("rockchip,rk3568-pmugrf");
	IOMemoryMap *dsi = provider->mapDeviceMemoryWithIndex(0);
	if (dsi != NULL) {
		held->setObject(dsi);
		dsi->release();
	}
	if (vop == NULL || cru == NULL || pmucru == NULL || pmu == NULL || grf == NULL || pmugrf == NULL || dsi == NULL ||
	    dsi->getPhysicalAddress() != 0xfe060000) {
		IOLog("RKDSIDisplay: registers missing\n");
		return false;
	}
	hw.vop = vop->getVirtualAddress();
	hw.cru = cru->getVirtualAddress();
	hw.pmucru = pmucru->getVirtualAddress();
	hw.pmu = pmu->getVirtualAddress();
	hw.grf = grf->getVirtualAddress();
	hw.pmugrf = pmugrf->getVirtualAddress();
	hw.dsi = dsi->getVirtualAddress();

	bool ok;
	uint32_t phyHandle = cellAt(provider, "phys", 0, &ok);
	IORegistryEntry *phy = ok ? RKFindPHandle(IORegistryEntry::getRegistryRoot(), phyHandle) : NULL;
	IOMemoryMap *dphy = phy != NULL && nodeCompatible(phy, "rockchip,rk3568-dsi-dphy") ? RKMapNode(phy) : NULL;
	OSSafeReleaseNULL(phy);
	if (dphy == NULL || dphy->getPhysicalAddress() != 0xfe850000) {
		OSSafeReleaseNULL(dphy);
		IOLog("RKDSIDisplay: no D-PHY0\n");
		return false;
	}
	hw.dphy = dphy->getVirtualAddress();
	held->setObject(dphy);
	dphy->release();

	IORegistryEntry *panel = NULL;
	OSIterator *it = provider->getChildIterator(gIODTPlane);
	for (OSObject *o; it != NULL && panel == NULL && (o = it->getNextObject()) != NULL;) {
		IORegistryEntry *c = OSDynamicCast(IORegistryEntry, o);
		const char *name = c != NULL ? c->getName(gIODTPlane) : NULL;
		bool regOk;
		uint32_t reg = c != NULL ? cellAt(c, "reg", 0, &regOk) : 1;
		if (c != NULL && !regOk) {
			reg = cellAt(c, "fdt,reg", 0, &regOk);
		}
		if (c != NULL && name != NULL && strncmp(name, "ports", 5) && regOk && reg == 0 && nodeEnabled(c)) {
			panel = c;
			panel->retain();
		}
	}
	OSSafeReleaseNULL(it);
	if (panel == NULL) {
		IOLog("RKDSIDisplay: no panel node\n");
		return false;
	}
	held->setObject(panel);
	panel->release();

	if (!gpioSpec(panel, "reset-gpios", &hw.reset) || !hw.reset.present) {
		IOLog("RKDSIDisplay: no reset GPIO\n");
		return false;
	}
	uint32_t vddHandle = cellAt(panel, "vdd-supply", 0, &ok);
	IORegistryEntry *reg = ok ? RKFindPHandle(IORegistryEntry::getRegistryRoot(), vddHandle) : NULL;
	if (reg != NULL) {
		bool good = nodeCompatible(reg, "regulator-fixed") &&
		    gpioSpec(reg, reg->getProperty("gpio") != NULL ? "gpio" : "gpios", &hw.power);
		if (hw.power.present) {
			hw.power.active_low = reg->getProperty("enable-active-high") == NULL;
		}
		reg->release();
		if (!good) {
			IOLog("RKDSIDisplay: panel supply not a GPIO regulator\n");
			return false;
		}
	}
	backlightPin(panel);

	count = 0;
	it = panel->getChildIterator(gIODTPlane);
	for (OSObject *o; it != NULL && (o = it->getNextObject()) != NULL;) {
		IORegistryEntry *c = OSDynamicCast(IORegistryEntry, o);
		const char *name = c != NULL ? c->getName(gIODTPlane) : NULL;
		if (name == NULL || strncmp(name, "pie,panel-", 10) || !nodeEnabled(c)) {
			continue;
		}
		static const char *const names[8] = {
			"pie,id", "pie,modes", "pie,mode-flags", "pie,dsi-lanes", "pie,dsi-format", "pie,dsi-flags",
			"pie,bus-flags", "pie,init",
		};
		struct dsi_prop props[8];
		for (unsigned i = 0; i < 8; i++) {
			OSData *d = OSDynamicCast(OSData, c->getProperty(names[i]));
			props[i].val = d != NULL ? (const uint8_t *)d->getBytesNoCopy() : NULL;
			props[i].len = d != NULL ? d->getLength() : 0;
			if (d != NULL) {
				held->setObject(d);
			}
		}
		struct dsi_props p = { props[0], props[1], props[2], props[3], props[4], props[5], props[6], props[7] };
		const char *why;
		struct dsi_panel data;
		struct dsi_timing timing;
		struct rk_pll pll;
		if (!dsi_panel_parse(&p, &data, &why)) {
			IOLog("RKDSIDisplay: %s: bad %s\n", name, why);
		} else if (!dsi_timing(&data.mode, data.lanes, DPHY_LANE_KBPS, &timing) ||
		    !rk_pll_exact(data.mode.clock_khz, &pll)) {
			IOLog("RKDSIDisplay: %s: no link or clock\n", name);
		} else if (count < MAX_PANELS) {
			strlcpy(entries[count].name, name, sizeof(entries[count].name));
			entries[count++].panel = data;
		}
	}
	OSSafeReleaseNULL(it);
	if (count == 0) {
		IOLog("RKDSIDisplay: no usable panel data\n");
		return false;
	}
	return true;
}

bool
RKDSIDisplay::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	OSArray *boards = RPiDTFindCompatible("anbernic,rg353v");
	bool rg353v = boards != NULL && boards->getCount() != 0;
	OSSafeReleaseNULL(boards);
	if (!rg353v) {
		return false;
	}
	held = OSArray::withCapacity(32);
	lock = IOLockAlloc();
	if (held == NULL || lock == NULL || !findHardware(provider)) {
		return false;
	}
	uint64_t vp = hw.vop + VOP2_VP(1), smart0 = hw.vop + windows[VOP2_SMART0].base;
	if ((rd(hw.pmu + PMU_PWR_DWN_ST) & PWR_PD_VO) || (rd(vp + VP_DSP_CTRL) & DSP_CTRL_STANDBY) ||
	    !(rd(smart0 + WIN_REGION_MST_CTL(0)) & MST_CTL_EN)) {
		IOLog("RKDSIDisplay: the panel is not running; nothing to restore\n");
		return false;
	}
	fb = rd(smart0 + WIN_REGION0_MST_YRGB);
	wakeCall = thread_call_allocate_with_options(display_call, this, THREAD_CALL_PRIORITY_KERNEL,
	    THREAD_CALL_OPTIONS_ONCE);
	if (wakeCall == NULL) {
		return false;
	}
	IOLog("RKDSIDisplay: %u panels, framebuffer 0x%llx\n", count, fb);
	RKReserveGPIOLine(hw.reset.bank, hw.reset.num, "panel-reset");
	if (hw.power.present) {
		RKReserveGPIOLine(hw.power.bank, hw.power.num, "panel-power");
	}
	if (hw.backlight.present) {
		RKReserveGPIOLine(hw.backlight.bank, hw.backlight.num, "panel-backlight");
	}
	hookSet = rpi_add_suspend_hook(20, &RKDSIDisplay::suspendHandler, this);
	setProperty("IOPlatformSleepAction", 300ULL, 32);
	setProperty("IOPlatformWakeAction", 300ULL, 32);
	registerService();
	return true;
}

/*
 * Before a suspend, a bring-up from the last wake is finished first. One
 * that had not started runs after a suspend that does not happen. While
 * the console owns the display, the buffer Smart0 shows is kept for the
 * wake.
 */
bool
RKDSIDisplay::suspendHandler(void *arg, bool entering)
{
	RKDSIDisplay *me = (RKDSIDisplay *)arg;
	if (entering) {
		me->wakeCancelled = thread_call_cancel_wait(me->wakeCall);
		IOLockLock(me->lock);
		pie_console_copy_geometry_t binding;
		uint64_t smart0 = me->hw.vop + windows[VOP2_SMART0].base;
		if (pie_console_binding_get(&binding) == 0 && (rd(smart0 + WIN_REGION_MST_CTL(0)) & MST_CTL_EN)) {
			me->fb = rd(smart0 + WIN_REGION0_MST_YRGB);
		}
		IOLockUnlock(me->lock);
	} else if (me->wakeCancelled) {
		me->wakeCancelled = false;
		if (!me->stopping) {
			thread_call_enter(me->wakeCall);
		}
	}
	return true;
}

void
RKDSIDisplay::stop(IOService *provider)
{
	stopping = true;
	if (hookSet) {
		rpi_remove_suspend_hook(&RKDSIDisplay::suspendHandler, this);
		hookSet = false;
	}
	if (wakeCall != NULL) {
		thread_call_cancel_wait(wakeCall);
	}
	super::stop(provider);
}

void
RKDSIDisplay::free(void)
{
	if (hookSet) {
		rpi_remove_suspend_hook(&RKDSIDisplay::suspendHandler, this);
		hookSet = false;
	}
	if (wakeCall != NULL) {
		thread_call_cancel_wait(wakeCall);
		thread_call_free(wakeCall);
		wakeCall = NULL;
	}
	if (lock != NULL) {
		IOLockFree(lock);
		lock = NULL;
	}
	OSSafeReleaseNULL(held);
	super::free();
}

void
RKDSIDisplay::wake(void)
{
	IOLockLock(lock);
	int r = panel_up(&hw, entries, count, fb, true);
	dark = r != 0;
	if (r != 0) {
		IOLog("RKDSIDisplay: bring-up failed at step %d\n", r);
	}
	IOLockUnlock(lock);
}

IOReturn
RKDSIDisplay::callPlatformFunction(const OSSymbol *name, bool wait, void *p1, void *p2, void *p3, void *p4)
{
	if (name == gIOPlatformSleepActionKey) {
		if (IOLockTryLock(lock)) {
			panel_down(&hw);
			dark = true;
			IOLockUnlock(lock);
		}
		return kIOReturnSuccess;
	}
	if (name == gIOPlatformWakeActionKey) {
		wakeCancelled = false;
		if (!stopping) {
			thread_call_enter(wakeCall);
		}
		return kIOReturnSuccess;
	}
	return super::callPlatformFunction(name, wait, p1, p2, p3, p4);
}

#undef super
