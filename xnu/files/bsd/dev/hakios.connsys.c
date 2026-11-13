/*
 * Wi-Fi and Bluetooth of the Redmi Note 13 Pro 4G (emerald): MediaTek's CONNSYS inside the MT6789
 * (soc2_2, CONNAC 1.x) with an MT6631 A-die, the way Android drives it: MediaTek's WMT driver powers
 * the subsystem and loads its MCU patch, then the gen4m Wi-Fi driver loads the Wi-Fi RAM code and
 * runs the WFDMA rings. Boot-arg connsys=N performs the first N steps and stops; nothing here is
 * touched without it.
 *
 *   1  reads   what feeds CONNSYS: its supplies on the PMIC (VCN18, VCN28, VCN33 for BT and Wi-Fi) and
 *              its power domain in the SPM (PWR_STATUS bit 1, CONN_PWR_CON), as the bootloader left them
 *   2  writes  the power-on, in the order of the WMT platform code for this SoC
 *              (common_main/platform/mtk_wcn_consys_hw.c mtk_wcn_consys_hw_reg_ctrl(), mt6789.c,
 *              mt6789_pos_gen.c consys_hw_power_ctrl_mt6789_gen()): VCN18 on (SW and HW0 op), VCN33 on
 *              (the MT6631 A-die's), VCN28 on; the CONNSYS CPU held in reset (TOP_RGU SWSYSRST bit 12);
 *              the SPM's register access on; CONN_PWR_CON bits 2 and 3 with their acks in
 *              PWR_STATUS/2ND bit 1, conn_clk_dis off (bit 4), isolation off (bit 1), reset released
 *              (bit 0); the four bus protections between INFRA and CONNSYS cleared (infracfg_ao
 *              PROTECTEN_CLR bits 14, 18, 13 and PROTECTEN_1_CLR bit 10, each with its STA bit); then
 *              CONNSYS's own id registers: CONN_TOP_MISC_OFF 0x180b1000 + 0x10 = 0x100c0000 (polled,
 *              eleven times 20 ms), + 0x1c config id 1, CONN_MCU_CONFIG 0x18002000 + 0/4 = 0x8a00 HW and
 *              FW version. Nothing behind 0x18000000 is read unless every ack and protection said so:
 *              a read into a block that is off can hang the bus. The CPU stays in reset.
 *
 *   3  writes  the rest of mtk_wcn_consys_hw_reg_ctrl() up to the CPU: CONNSYS's EMI window onto the 5 MB LK
 *              reserved for it (0x7d000000, its core-dump area zeroed), the A-die interface pins, EMI hardware
 *              mode, the BT and Wi-Fi EMI entry addresses, the XO control, "the A-die is an MT6631", the bus
 *              time-out, the memory power-down delay; then the CPU's reset let go, and COM_REG0 polled for
 *              0x1d1e: the ROM in its idle loop ("cos_idle_loop"), ready for the patch.
 *
 *   4  as 3, with the firmware put into that EMI first (soc2_2_ram_mcu/bt/wifi_1d_1_hdr.bin from the image's
 *              fw/), as Android does it before the CPU is let go (below, connsys_firmware_in).
 *   5  BTIF set up, WMT's first command over STP (mandatory mode); 6  STP into its full mode (connsys_wmt below).
 *   7  WMT's power-on: chip id, the A-die, FM's strap, the RF calibration (connsys_wmt_init).
 *   8  Wi-Fi: driver own, the WFDMA, the RAM code downloaded and started as gen4m does it (connsys_wifi).
 *   9  the firmware's command channel: CMD_ID_GET_NIC_CAPABILITY on TX ring 15 (connsys_wifi_commands).
 *  10  a scan: CMD_ID_BASIC_CONFIG, the station's BSS activated with an address of its own (CMD_ID_BSS_ACTIVATE_
 *      CTRL), CMD_ID_SCAN_REQ_V2 on 2.4 GHz, the beacons on RX ring 0, EVENT_ID_SCAN_DONE (connsys_wifi_scan).
 *  11  the radio given to iOS: en0 made when the kernel starts, the station boundary (sys/hakios.sta.h) supplied once
 *      the scan works -- wifid's power and scans come here, Settings lists what is heard (connsys_wifi_station).
 *
 * Next: the patch
 * (soc2_2_ram_mcu_1?_1_hdr.bin) and the Wi-Fi RAM code (soc2_2_ram_wifi / WIFI_RAM_CODE_soc2_2_1?_1),
 * "1d" or "1e" by the chip's hardware version, from the phone's own /vendor/firmware
 * (devices/emerald/pull-firmware.sh).
 *
 * Sources: github.com/xiaomi-mt6789-devs kernel_mediatek-modules_connectivity_common and _wlan_core_gen4m
 * (chips/soc2_2x2); PMIC registers from mfd/mt6358/registers.h.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/hakios.net.h>
#include <sys/hakios.sta.h>
#include <sys/systm.h>
#include <sys/random.h>
#include <kern/locks.h>
#include <vm/memory_types.h>
#define lx_wpa_pmk connsys_wpa_pmk
#define lx_wpa_message connsys_wpa_message
#include "lx_wpa.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);        /* a whole line under the log's lock: not mixed with another core's */
extern bool hakios_mtk_pmic_read(uint32_t address, uint16_t *value);
extern bool hakios_mtk_pmic_write(uint32_t address, uint16_t value);
extern kern_return_t thread_terminate(thread_t thread);

static int say(const char *format, ...) __printflike(1, 2);

/* to the loader's log as well: after boot printf reaches os_log only */
static int
say(const char *format, ...)
{
	char line[480];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	return printf("%s", line);
}

#define SPM_PHYS                0x10006000UL
#define SPM_PWR_STATUS          0x16c
#define SPM_PWR_STATUS_2ND      0x170
#define SPM_CONN_PWR_CON        0x304
#define CONN_STA                (1u << 1)

static const struct {
	const char *name;
	uint32_t enable;        /* bit 0: on */
} supplies[] = {
	{ "VCN18", 0x1c58 },
	{ "VCN28", 0x1d88 },
	{ "VCN33 (BT)", 0x1d1c },
	{ "VCN33 (Wi-Fi)", 0x1d2a },
};

static bool
pmic_write(uint32_t address, uint16_t value)
{
	if (!hakios_mtk_pmic_write(address, value)) {
		say("connsys: PMIC write %#x = %#x failed\n", address, value);
		return false;
	}
	return true;
}

static uint16_t
pmic_value(uint32_t address)
{
	uint16_t value = 0xffff;

	(void)hakios_mtk_pmic_read(address, &value);
	return value;
}

/* wait for bit `bit` of a register to be `want`: `count` looks, `us` apart (CONSYS_REG_BIT_POLLING) */
static bool
bit_poll(vm_offset_t address, unsigned bit, unsigned want, unsigned count, unsigned us)
{
	for (unsigned i = 0; i < count; i++) {
		if (((*(volatile uint32_t *)address >> bit) & 1) == want) {
			return true;
		}
		delay(us);
	}
	return ((*(volatile uint32_t *)address >> bit) & 1) == want;
}

static inline void
set_bits(vm_offset_t address, uint32_t bits)
{
	*(volatile uint32_t *)address |= bits;
}

static inline void
clear_bits(vm_offset_t address, uint32_t bits)
{
	*(volatile uint32_t *)address &= ~bits;
}

#define TOP_RGU_PHYS            0x10007000UL
#define RGU_WDT_SWSYSRST        0x18
#define INFRACFG_AO_PHYS        0x10001000UL
#define PROTECTEN_STA1          0x228
#define PROTECTEN_STA1_1        0x258
#define PROTECTEN_CLR           0x2a4
#define PROTECTEN_1_CLR         0x2ac
#define IFR3_CLR                0xc4            /* infracfg_ao CG 3 (clk-mt6789-bus.c: ifrao3_cg_regs) */
#define IFR3_STA                0xc8
#define IFR3_CCIF4_AP           28              /* ifrao_ccif4_ap: the consys node's "ccif" clock */
#define CON_STA_REG             0xc14           /* INFRASYS_COMMON_AP2MD_PCCIF4_AP_PERI_AP_CCU_CONFIG */
#define SPM_POWERON_CONFIG_EN   0x000
#define CONN_TOP_MISC_OFF_PHYS  0x180b1000UL
#define CONN_MCU_CONFIG_PHYS    0x18002000UL
#define CONN_HW_VER             0x100c0000u

/* PMIC (mt6789.h of the WMT code; the VCN33 voltage from Linux's mt6358-regulator.c) */
#define VCN18_EN                0x1c58
#define VCN18_OP_EN             0x1c5a          /* bit 0 SW op, bit 1 HW0 op */
#define VCN18_HW0_OP_CFG        0x1c60
#define VCN33_EN_0              0x1d1c
#define VCN33_OP_EN             0x1d1e
#define VCN33_HW0_OP_CFG        0x1d24
#define VCN33_ANA_CON0          0x1e28          /* [9:8] voltage: 1 = 3.3 V, 2 = 3.4, 3 = 3.5, 0 none */
#define VCN28_EN                0x1d88
#define VCN28_HW0_OP_EN         0x1d8a
#define VCN28_HW0_OP_CFG        0x1d90
#define VCN28_OP_EN_SET         0x1d8c
#define VCN28_OP_EN_CLR         0x1d8e

/*
 * WMT_SOC.cfg's co_clock_flag (low four bits): whether the A-die's clock is the PMIC's 26 MHz shared
 * ("co-clock") or a TCXO of its own. On mt6789 the platform's own answer is 0 (consys_co_clock_type());
 * boot-arg connsys_coclock=1 for a phone whose WMT_SOC.cfg says 1.
 */
static uint32_t coclock;
static bool connsys_osc_no_ack;               /* (a power-on done again: connsys_thread) */

static void
connsys_supplies_on(void)
{
	uint16_t vosel;

	/* consys_hw_vcn18_ctrl(): SW_EN 1, SW_OP_EN and HW0_OP_EN 1, HW0_OP_CFG bit 1 */
	pmic_write(VCN18_EN, 1);
	pmic_write(VCN18_OP_EN, 3);
	pmic_write(VCN18_HW0_OP_CFG, 2);
	delay(300);
	/* consys_hw_vcn33_ctrl() for the primary A-die (MT6631): 3.3 V, then the same three writes */
	vosel = pmic_value(VCN33_ANA_CON0);
	if (vosel != 0xffff && ((vosel >> 8) & 3) != 1) {
		say("connsys: VCN33 voltage selector %u (ANA_CON0 %#x): set to 1 (3.3 V)\n", (vosel >> 8) & 3, vosel);
		pmic_write(VCN33_ANA_CON0, (uint16_t)((vosel & ~0x300u) | 0x100u));
	}
	pmic_write(VCN33_EN_0, 1);
	pmic_write(VCN33_OP_EN, 3);
	pmic_write(VCN33_HW0_OP_CFG, 2);
	if (coclock) {
		/* co-clock: consys_vcn28_hw_mode_ctrl(DISABLE), VCN28 on for the efuse only */
		pmic_write(VCN28_OP_EN_CLR, 1);
		pmic_write(VCN28_HW0_OP_CFG, 0);
	} else {
		/* not: consys_vcn28_hw_mode_ctrl(ENABLE), then consys_hw_vcn28_ctrl(ENABLE): HW0_OP_EN and SW op */
		pmic_write(VCN28_OP_EN_SET, 1);
		pmic_write(VCN28_HW0_OP_CFG, 0);
		pmic_write(VCN28_HW0_OP_EN, 3);
		pmic_write(VCN28_HW0_OP_CFG, 0);
	}
	/* the regulator's enable (CON0 bit 0; mtk_wcn_consys_hw_efuse_paldo_ctrl() wants it either way) */
	pmic_write(VCN28_EN, (uint16_t)(pmic_value(VCN28_EN) | 1));
	delay(150);
	for (unsigned i = 0; i < sizeof(supplies) / sizeof(supplies[0]); i++) {
		uint16_t value = pmic_value(supplies[i].enable);

		say("connsys: %s now %s (%#x = %#x)\n", supplies[i].name, (value != 0xffff && (value & 1)) ? "on" : "off",
		    supplies[i].enable, value);
	}
}

static bool connsys_powered;
#define CONNSYS_POWER_ONS       6       /* (connsys_thread: tries before Wi-Fi is given up for a run) */
static void connsys_power_off(void);                    /* the power-on was begun: there is something to turn off */

static bool
connsys_power_on(vm_offset_t spm)
{
	vm_offset_t rgu = ml_io_map(TOP_RGU_PHYS, 0x100), infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000);
	vm_offset_t con = spm + SPM_CONN_PWR_CON;
	bool ack1, ack2, protections = true;
	uint32_t value;
	static const struct {
		const char *name;
		uint32_t clear, status, bit;
	} protect[] = {
		{ "AHB RX", PROTECTEN_1_CLR, PROTECTEN_STA1_1, 10 },
		{ "AXI RX", PROTECTEN_CLR, PROTECTEN_STA1, 14 },
		{ "AXI TX", PROTECTEN_CLR, PROTECTEN_STA1, 18 },
		{ "AHB TX", PROTECTEN_CLR, PROTECTEN_STA1, 13 },
	};

	say("connsys: step 2: the power-on (supplies, the SPM's CONN domain, the bus protections), the CPU kept in reset\n");
	connsys_powered = true;
	connsys_supplies_on();

	/*
	 * consys_hw_power_ctrl(1) as mt6789.c does it (CONSYS_PWR_ON_OFF_API_AVAILABLE is 1 there): the consys node's
	 * "ccif" clock on first -- clocks = <&infracfg_ao 56>, ifrao_ccif4_ap, CG 3 bit 28 -- then the domain, then
	 * CON_STA_REG (infracfg_ao 0xc14) written 0. Left out here until 31 October; what was in them is said, since
	 * Android had CONNSYS running before this boot and whatever it left there is what the ROM found.
	 */
	{
		uint32_t gate = *(volatile uint32_t *)(infra + IFR3_STA);

		*(volatile uint32_t *)(infra + IFR3_CLR) = 1u << IFR3_CCIF4_AP;
		delay(10);
		say("connsys: the CCIF4 AP clock: gate %s before, %s now (IFR3 status %#x)\n",
		    (gate >> IFR3_CCIF4_AP) & 1 ? "off" : "on",
		    (*(volatile uint32_t *)(infra + IFR3_STA) >> IFR3_CCIF4_AP) & 1 ? "STILL OFF" : "on",
		    *(volatile uint32_t *)(infra + IFR3_STA));
	}

	/* consys_hw_reset_bit_set_mt6789_gen(1): the CONNSYS CPU's software reset asserted (key 0x88) */
	value = *(volatile uint32_t *)(rgu + RGU_WDT_SWSYSRST);
	*(volatile uint32_t *)(rgu + RGU_WDT_SWSYSRST) = (value & ~0xff001000u) | 0x88001000u;
	/* consys_hw_spm_clk_gating_enable_mt6789_gen(): the SPM's registers writable (key 0x0b16) */
	value = *(volatile uint32_t *)(spm + SPM_POWERON_CONFIG_EN);
	*(volatile uint32_t *)(spm + SPM_POWERON_CONFIG_EN) = (value & ~0xffff0001u) | 0x0b160001u;

	set_bits(con, 1u << 2);
	ack1 = bit_poll(spm + SPM_PWR_STATUS, 1, 1, 10, 500);
	set_bits(con, 1u << 3);
	ack2 = bit_poll(spm + SPM_PWR_STATUS_2ND, 1, 1, 10, 500);
	clear_bits(con, 1u << 4);       /* conn_clk_dis 0 */
	delay(1);
	clear_bits(con, 1u << 1);       /* isolation off */
	set_bits(con, 1u << 0);         /* conn_pwr_rst_b 1 */
	delay(5010);
	say("connsys: CONN_PWR_CON %#x; power ack %s, 2nd %s (PWR_STATUS %#x, 2ND %#x)\n", *(volatile uint32_t *)con,
	    ack1 ? "yes" : "NO", ack2 ? "yes" : "NO", *(volatile uint32_t *)(spm + SPM_PWR_STATUS),
	    *(volatile uint32_t *)(spm + SPM_PWR_STATUS_2ND));

	for (unsigned i = 0; i < sizeof(protect) / sizeof(protect[0]); i++) {
		bool off;

		*(volatile uint32_t *)(infra + protect[i].clear) = 1u << protect[i].bit;
		off = bit_poll(infra + protect[i].status, protect[i].bit, 0, 10, 500);
		say("connsys: bus protection %s (bit %u) %s\n", protect[i].name, protect[i].bit, off ? "released" :
		    "STILL ON");
		protections = protections && off;
	}
	if (!ack1 || !ack2 || !protections) {
		say("connsys: the domain did not come up as it should: nothing of CONNSYS itself is read\n");
		return false;
	}
	value = *(volatile uint32_t *)(infra + CON_STA_REG);
	*(volatile uint32_t *)(infra + CON_STA_REG) = 0;
	delay(5000);
	say("connsys: CON_STA_REG (infracfg_ao 0xc14) %#x, written 0 as mt6789.c does after the power-on: now %#x\n", value,
	    *(volatile uint32_t *)(infra + CON_STA_REG));

	{
		vm_offset_t misc = ml_io_map(CONN_TOP_MISC_OFF_PHYS, 0x1000), mcu = ml_io_map(CONN_MCU_CONFIG_PHYS, 0x1000);
		uint32_t id = 0;
		unsigned tries = 0;

		while (tries++ < 11) {
			id = *(volatile uint32_t *)(misc + 0x10);
			if (id == CONN_HW_VER) {
				break;
			}
			delay(20000);
		}
		say("connsys: CONNSYS version %#x (%s, %u look(s)), config id %#x, HW version %#x, FW version %#x\n", id,
		    id == CONN_HW_VER ? "as expected" : "expected 0x100c0000", tries,
		    *(volatile uint32_t *)(misc + 0x1c) & 0xf, *(volatile uint32_t *)(mcu + 0x0),
		    *(volatile uint32_t *)(mcu + 0x4));
		return id == CONN_HW_VER;
	}
}

/* ---- step 3: CONNSYS's CPU let go, to its ROM's idle loop ------------------------------------------- */

#define GPIO_PHYS               0x10005000UL
#define GPIO_MODE22             0x460           /* GPIO 176-183: the D-die / A-die interface */
#define GPIO_MODE23             0x470           /* GPIO 184-191 */
#define IOCFG_RT_PHYS           0x11ea0000UL
#define IOCFG_RT_DRV_CFG1       0x10
#define INFRA_EMI_MAPPING       0x380           /* [19:0] CONNSYS's EMI window, physical address >> 16 */
#define INFRA_PERI_MAPPING      0x388
#define CONN_TOP_MISC_ON_PHYS   0x180c1000UL
#define MISC_ON_RSV             0x130           /* bit 8: the A-die is an MT6631 (primary) */
#define MISC_ON_EMI_SLPPROT_EN  0x168
#define MISC_ON_OSC_CTL         0x200
#define MISC_ON_OSC_CTL_2       0x204
#define MISC_ON_RC_OSC_CTL_0    0x240
#define CONN_RGU_ON_PHYS        0x180c0000UL
#define RGU_ON_MCUSYS_DLY_CHAIN 0x284
#define CONN_HIF_ON_PHYS        0x18007000UL
#define HIF_ON_CFG_RSV          0x1c            /* bit 7: the CPU's software reset, host side (1 = let go) */
#define HIF_ON_CPUPCR           0x104
#define MCU_BUSHANGCR           0x440
#define MCU_BT_EMI_ENTRY        0x504
#define MCU_WF_EMI_ENTRY        0x508
#define MCU_COM_REG0            0x600           /* 0x1d1e: the ROM is in its idle loop */
#define MCU_DEBUG_16C           0x16c

/* the EMI LK reserved for CONNSYS (emi-addr / emi-size of its node in the phone's device tree), "ConSys EMI"
 * in emeraldPkg's memory map: Reserved there, so not the kernel's */
#define CONSYS_EMI_PHYS         0x7d000000UL
#define CONSYS_EMI_SIZE         0x500000UL
#define CONSYS_EMI_COREDUMP     0x88000UL
#define CONSYS_EMI_COREDUMP_LEN 0xc8000UL

static inline void
write_mask(vm_offset_t address, uint32_t value, uint32_t mask)
{
	*(volatile uint32_t *)address = (*(volatile uint32_t *)address & ~mask) | (value & mask);
}

/*
 * Step 4: the firmware into that memory before the CPU is let go -- Android does it inside
 * polling_consys_chipid() (mt6789.c: consys_dl_rom_patch -> mtk_wcn_soc_rom_patch_dwn, core/wmt_ic_soc.c), between
 * the chip id and the rest. Each soc2_2_ram_*_hdr.bin is a 48-byte struct wmt_rom_patch (core/include/wmt_core.h:
 * date, platform "ALPS", hardware and software version, the address CONNSYS sees it at, its type) and the body,
 * copied without the header to that address's offset in the EMI (its bits 8-23: 0xf0000000 is the EMI's start
 * to CONNSYS; the low byte is not part of it -- the Infinix's port masks it the same way): MCU RAM code at 0,
 * Bluetooth's at 0x170000, Wi-Fi's at 0x2a0000 (where the BT and Wi-Fi EMI entry addresses point, step 3).
 * "1d" is the set for an MT6631 A-die (gen4m's kalGetFwFlavorByPlat, plat/mt6789: 0x6631 -> 'd', 0x6635 -> 'e').
 * The files are the phone's /vendor/firmware ones, in the image's fw/ (userland/build.sh, from ../fw-emerald).
 */
static vm_offset_t connsys_emi;         /* CONNSYS's EMI, mapped in step 3 (Wi-Fi's EMI sections go there, step 8) */

/* FNV-1a over 64 bits: the same bytes, the same number */
static uint64_t
connsys_hash(const uint8_t *bytes, uint32_t length)
{
	uint64_t h = 0xcbf29ce484222325ULL;

	for (uint32_t i = 0; i < length; i++) {
		h = (h ^ bytes[i]) * 0x100000001b3ULL;
	}
	return h;
}

static bool
connsys_firmware_in(vm_offset_t emi)
{
	static const char *const files[] = {
		"soc2_2_ram_mcu_1d_1_hdr.bin", "soc2_2_ram_bt_1d_1_hdr.bin", "soc2_2_ram_wifi_1d_1_hdr.bin",
	};
	const uint8_t *file = NULL;
	uint64_t size = 0;

	/* the RAM disks are there once the BSD side has started: wait for the image for a minute at most */
	for (unsigned s = 0; s < 60 && (file = hakios_image_file("fw", files[0], &size, NULL)) == NULL; s++) {
		delay_for_interval(1, NSEC_PER_SEC);
	}
	for (unsigned i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
		uint32_t address, type, offset, length;
		uint16_t hw, sw;

		if (i > 0) {
			file = hakios_image_file("fw", files[i], &size, NULL);
		}
		if (file == NULL || size <= 48) {
			say("connsys: step 4: fw/%s is not in the image (the phone's /vendor/firmware into ../fw-emerald/vendor-firmware, "
			    "then userland/build.sh): the CPU is not let go\n", files[i]);
			return false;
		}
		memcpy(&hw, file + 20, 2);
		memcpy(&sw, file + 22, 2);
		memcpy(&address, file + 24, 4);
		memcpy(&type, file + 28, 4);
		offset = address & 0x00ffff00u;
		length = (uint32_t)size - 48;
		if ((address & 0xff000000u) != 0xf0000000u || offset + length > CONSYS_EMI_SIZE ||
		    (offset < CONSYS_EMI_COREDUMP + CONSYS_EMI_COREDUMP_LEN && offset + length > CONSYS_EMI_COREDUMP)) {
			say("connsys: step 4: %s: %u bytes at %#x do not fit the EMI: the CPU is not let go\n", files[i], length, address);
			return false;
		}
		memcpy((void *)(emi + offset), file + 48, length);
		__asm__ volatile ("dsb sy" ::: "memory");
		{
			/*
			 * The file's hash and the EMI's after the copy, read back: the same every boot if the file in the small
			 * image is whole and the copy reached the memory. Bad boots (CONNSYS silent in every power-on of them)
			 * set beside good ones, to see whether what CONNSYS runs is what the file is.
			 */
			uint64_t from = connsys_hash(file + 48, length), to = connsys_hash((const uint8_t *)(emi + offset), length);

			say("connsys: step 4: %s (%.14s, %.4s, HW %#x SW %#x, type %#x): %u bytes at EMI+%#x (CONNSYS's %#x); hash "
			    "%016llx, in the EMI %016llx%s\n", files[i], (const char *)file, (const char *)file + 16, hw, sw, type, length,
			    offset, address, from, to, from == to ? "" : ": THE COPY IS NOT THE FILE");
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return true;
}

static bool
connsys_start_cpu(vm_offset_t spm __unused, uint32_t steps)
{
	/* (mapped once: this is done again when the power-on is) */
	static vm_offset_t infra, rgu, gpio, iocfg, misc_on, rgu_on, hif_on, mcu, emi;

	if (emi == 0) {
		infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000);
		rgu = ml_io_map(TOP_RGU_PHYS, 0x100);
		gpio = ml_io_map(GPIO_PHYS, 0x1000);
		iocfg = ml_io_map(IOCFG_RT_PHYS, 0x1000);
		misc_on = ml_io_map(CONN_TOP_MISC_ON_PHYS, 0x1000);
		rgu_on = ml_io_map(CONN_RGU_ON_PHYS, 0x1000);
		hif_on = ml_io_map(CONN_HIF_ON_PHYS, 0x1000);
		mcu = ml_io_map(CONN_MCU_CONFIG_PHYS, 0x1000);
		/* (from the kernel's map, not the I/O map: that one has 8 MB in all, and the Infinix's port found 4 MB at
		 * once too much for it -- hakios-mt6768, run 308; write-combining, normal memory, as the firmware is copied in) */
		emi = ml_io_map_unmappable(CONSYS_EMI_PHYS, CONSYS_EMI_SIZE, VM_WIMG_WCOMB);
	}
	connsys_emi = emi;
	uint32_t idle = 0;
	unsigned looks = 0;

	say("connsys: step 3: the EMI window, the A-die's pins, the CPU let go (co-clock %u)\n", coclock);

	/* consys_emi_set_remapping_reg(): CONNSYS's 0xf0000000 window onto the EMI LK reserved, and its peripheral one */
	write_mask(infra + INFRA_EMI_MAPPING, (uint32_t)(CONSYS_EMI_PHYS >> 16), 0xfffff);
	write_mask(infra + INFRA_PERI_MAPPING, 0x10003000u >> 16, 0xfffff);
	/* consys_reset_emi_coredump(): its core-dump area zeroed (word by word: this is device memory here) */
	for (vm_offset_t a = emi + CONSYS_EMI_COREDUMP; a < emi + CONSYS_EMI_COREDUMP + CONSYS_EMI_COREDUMP_LEN; a += 4) {
		*(volatile uint32_t *)a = 0;
	}
	say("connsys: EMI window %#x (%#lx, %lu KB), peripheral window %#x\n",
	    *(volatile uint32_t *)(infra + INFRA_EMI_MAPPING), CONSYS_EMI_PHYS, CONSYS_EMI_SIZE / 1024,
	    *(volatile uint32_t *)(infra + INFRA_PERI_MAPPING));
	if (steps >= 4 && !connsys_firmware_in(emi)) {
		return false;
	}

	/* consys_set_if_pinmux_mt6789_gen(1): the D-die / A-die interface pins to mode 1, its SPI's driving */
	write_mask(gpio + GPIO_MODE22, 0x11111110, 0x77777770);
	write_mask(gpio + GPIO_MODE23, 0x11, 0x77);
	write_mask(iocfg + IOCFG_RT_DRV_CFG1, 0x9048, 0x3ffffff8);
	say("connsys: pins: GPIO_MODE22 %#x, MODE23 %#x, IOCFG_RT DRV_CFG1 %#x\n", *(volatile uint32_t *)(gpio + GPIO_MODE22),
	    *(volatile uint32_t *)(gpio + GPIO_MODE23), *(volatile uint32_t *)(iocfg + IOCFG_RT_DRV_CFG1));

	/* consys_set_access_emi_hw_mode_mt6789_gen() */
	set_bits(misc_on + MISC_ON_EMI_SLPPROT_EN, 1u << 0);
	/* consys_emi_entry_address_mt6789_gen() */
	*(volatile uint32_t *)(mcu + MCU_BT_EMI_ENTRY) = 0xf0170000;
	*(volatile uint32_t *)(mcu + MCU_WF_EMI_ENTRY) = 0xf02a0000;
	/* consys_set_xo_osc_ctrl_mt6789_gen(), RC mode off (consys_is_rc_mode_enable_mt6789() = 0) */
	clear_bits(misc_on + MISC_ON_RC_OSC_CTL_0, 1u << 7);
	if (coclock) {
		write_mask(misc_on + MISC_ON_OSC_CTL_2, 0x600, 0xff00);
		write_mask(misc_on + MISC_ON_OSC_CTL, 0x708, 0xffff);
		/*
		 * "clear the source clock enable ack to XO state mask": from here CONNSYS waits for the 26 MHz's ack
		 * (conn_srcclkena -> SPM / the PMIC's XO_WCN buffer) whenever it asks for its clock. Left masked in a
		 * power-on done again (connsys_osc_no_ack): the bad boots of 31 October have its CPU stuck in its own
		 * start (PC 0x21f66, cos_initialize_phase2) as if waiting for an ack that never comes.
		 */
		if (!connsys_osc_no_ack) {
			clear_bits(misc_on + MISC_ON_OSC_CTL_2, 1u << 0);
		}
	}
	say("connsys: oscillator: co-clock %u, the XO ack %s; OSC_CTL %#x, OSC_CTL_2 %#x\n", coclock,
	    coclock && !connsys_osc_no_ack ? "waited for (Android's way)" : "not waited for",
	    *(volatile uint32_t *)(misc_on + MISC_ON_OSC_CTL), *(volatile uint32_t *)(misc_on + MISC_ON_OSC_CTL_2));
	/* consys_identify_adie_mt6789_gen(): an MT6631 */
	set_bits(misc_on + MISC_ON_RSV, 1u << 8);
	/* consys_bus_timeout_config_mt6789_gen(), consys_set_mcu_mem_pdn_delay_mt6789_gen() */
	*(volatile uint32_t *)(mcu + MCU_BUSHANGCR) = 0x90000002;
	write_mask(rgu_on + RGU_ON_MCUSYS_DLY_CHAIN, 0x40000, 0xf0000);

	/* consys_hw_reset_bit_set_mt6789_gen(0): the CPU's software reset let go, at the RGU and at the host CSR */
	write_mask(rgu + RGU_WDT_SWSYSRST, 0x88000000, 0xff001000);
	set_bits(hif_on + HIF_ON_CFG_RSV, 1u << 7);

	/* consys_polling_goto_idle_mt6789_gen(): up to 40 looks 5 ms apart */
	while (looks++ <= 40) {
		idle = *(volatile uint32_t *)(mcu + MCU_COM_REG0);
		if (idle == 0x1d1e) {
			break;
		}
		delay(5000);
	}
	say("connsys: COM_REG0 %#x (%s after %u look(s)); 0x1800216c %#x, CPU PC %#x\n", idle,
	    idle == 0x1d1e ? "the ROM is in its idle loop" : "NOT the idle loop, expected 0x1d1e", looks,
	    *(volatile uint32_t *)(mcu + MCU_DEBUG_16C), *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR));
	return idle == 0x1d1e;
}

/* ---- steps 5 and 6: BTIF, STP and WMT -- the command channel to CONNSYS --------------------------------- *
 *
 * Ported from the Infinix Hot 20's port (hakios-mt6768, kernel/bsd/dev/redwood_connsys.c, steps 6-8, runs
 * 313-319: CONNSYS answered there), which follows MediaTek's own code: BTIF is the UART-like bridge WMT talks to
 * CONNSYS through (btif@1100c000 -- the same address in this phone's device tree, its clock the same gate:
 * infracfg_ao IFR0 bit 31, "ifrao_btif" in clk-mt6789-bus.c), STP the framing on it, WMT the commands
 * (common_main/core/wmt_ic_soc.c: the same tables on mt6789 as on mt6768).
 *
 *   5  BTIF's clock on and the bridge set up before CONNSYS is powered (hal_btif_hw_init), then -- once the ROM
 *      is in its idle loop -- what CONNSYS says by itself listened to for a second, and WMT's first question
 *      (wmt_core_hw_check): a read of 0x80000008, in STP's "mandatory" mode, answered with event 0x08.
 *   6  STP into its full mode as _wmt_soc_mode_ctrl does it (init_table_1_2, init_table_4, the host switched,
 *      init_table_5), each answer compared with the one WMT expects.
 */
#define BTIF_PHYS               0x1100c000UL
#define BTIF_RBR_THR            0x00
#define BTIF_IER                0x04
#define BTIF_FIFOCTRL           0x08
#define BTIF_FAKELCR            0x0c
#define BTIF_LSR                0x14            /* bit 0 data in, bit 6 Tx FIFO empty */
#define BTIF_DMA_EN             0x4c
#define BTIF_TRI_LVL            0x60            /* bits 0-3 Tx threshold, 4-6 Rx threshold, 7 loop-back */
#define BTIF_WAK                0x64
#define BTIF_HANDSHAKE          0x6c
#define IFR0_CLR                0x84
#define IFR0_STA                0x90
#define IFR5_CLR                0xd4            /* infracfg_ao IFRAO5 (clk-mt6789-bus.c): bit 31 ifrao_ap_dma */
#define IFR5_STA                0xd8

/*
 * BTIF's transmit through the AP DMA, as Android's driver has it (btif's ENABLE_BTIF_TX_DMA): the bytes into a ring
 * in memory (the "virtual FIFO"), and the DMA moves them into BTIF without a gap. The Infinix Hot 20's port
 * (MT6768: the same BTIF, the same DMA) found the processor's own writes to the FIFO losing and garbling bytes --
 * none of 20 loop-backs came back whole -- and with the DMA 20 of 20 (its run 398); here the first command is lost
 * whole boots at a time. The channel is btif@1100c000's second register block in the phone's device tree
 * (0x10217b00, receive's 0x10217b80); its registers are MediaTek's UART AP DMA's (Linux's mtk-uart-apdma.c);
 * its clock "apdmac" (CLK_IFRAO_AP_DMA, 61): ifrao_ap_dma, IFRAO5 bit 31, under ifrao_apdma_pseudo, IFRAO0 bit 12
 * (clk-mt6789-bus.c). Set up as this phone's own Android kernel does it (drivers/misc/mediatek/btif/common of
 * android_kernel_xiaomi_emerald: hal_btif_hw_init, hal_btif_dma_hw_init, hal_dma_send_data, both modes DMA there):
 * BTIF's thresholds Tx 8 and Rx 1 -- the DMA writes 8 bytes at a time when fewer than the Tx threshold wait, and
 * the threshold found here (0x5a: 10) would let it write 17 into a FIFO of 16 --, the channel reset (warm, hard if
 * it does not stop), the ring given, its threshold its size less 7, then on, then BTIF's Tx in DMA mode. The
 * ring: 8 KB of Android's wifi-reserve-memory ("WiFi DMA", 0xbf000000, 6 MB: outside the kernel's window) just
 * past the 2 MB the WFDMA's rings use. Receive stays the processor's (as on the Infinix). Should the DMA not move
 * a frame, BTIF goes back to byte by byte for the rest of the boot and the frame is sent so; boot-arg
 * connsys_dma=0: byte by byte from the start.
 */
#define APDMA_BTIF_TX_PHYS      0x10217b00UL
#define BTIF_TX_VFF_PHYS        0xbf200000UL
#define BTIF_TX_VFF_SIZE        8192u
#define VFF_INT_FLAG            0x00
#define VFF_INT_EN              0x04
#define VFF_EN                  0x08
#define VFF_RST                 0x0c
#define VFF_STOP                0x10
#define VFF_FLUSH               0x14
#define VFF_ADDR                0x1c
#define VFF_LEN                 0x24
#define VFF_THRE                0x28
#define VFF_WPT                 0x2c
#define VFF_RPT                 0x30
#define VFF_INT_BUF_SIZE        0x38            /* the bytes the channel holds, read from the ring, not yet in BTIF */
#define VFF_VALID_SIZE          0x3c
#define VFF_LEFT_SIZE           0x40
#define VFF_4G_SUPPORT          0x54
#define VFF_RING_WRAP           0x10000u

static vm_offset_t btif_dma, btif_vff;
static uint32_t btif_use_dma = 1;
static bool btif_dma_held_idle;         /* the channel's "held" count reads 0 when idle: counted in what is not sent */

static vm_offset_t btif;
static bool stp_full;
static unsigned stp_wait_ms = 2000;     /* for an event's first byte: WMT_LIB_RX_TIMEOUT (RF calibration longer) */
static uint8_t stp_seq, stp_ack, stp_expected;

static inline uint32_t
btif_rd(uint32_t offset)
{
	return *(volatile uint32_t *)(btif + offset);
}

static inline void
btif_wr(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(btif + offset) = value;
}

static void
connsys_btif_init(void)
{
	vm_offset_t infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000);

	*(volatile uint32_t *)(infra + IFR0_CLR) = 1u << 31;     /* ifrao_btif ungated */
	delay(10);
	if (btif == 0) {
		btif = ml_io_map(BTIF_PHYS, 0x1000);
	}
	btif_wr(BTIF_FAKELCR, 0);                               /* normal mode */
	btif_wr(BTIF_HANDSHAKE, btif_rd(BTIF_HANDSHAKE) | 1);   /* the new handshake */
	btif_wr(BTIF_FIFOCTRL, 1u << 1);                        /* Rx FIFO cleared */
	btif_wr(BTIF_FIFOCTRL, 0);
	btif_wr(BTIF_FIFOCTRL, 1u << 2);                        /* ... and Tx */
	btif_wr(BTIF_FIFOCTRL, 0);
	btif_wr(BTIF_TRI_LVL, 8u | 1u << 4);                    /* Tx threshold 8 (16 / 2), Rx 1, no loop-back */
	(void)PE_parse_boot_argn("connsys_dma", &btif_use_dma, sizeof(btif_use_dma));
	if (btif_use_dma) {
		*(volatile uint32_t *)(infra + IFR0_CLR) = 1u << 12;    /* ifrao_apdma_pseudo ungated */
		*(volatile uint32_t *)(infra + IFR5_CLR) = 1u << 31;    /* ifrao_ap_dma ungated */
		delay(10);
		if (btif_dma == 0) {
			btif_dma = ml_io_map(APDMA_BTIF_TX_PHYS, 0x1000);
		}
		if (btif_vff == 0) {
			btif_vff = ml_io_map(BTIF_TX_VFF_PHYS, BTIF_TX_VFF_SIZE);
		}
		/* a warm reset (what is under way finishes, then the channel stops), a hard one if it does not stop */
		volatile uint32_t *r = (volatile uint32_t *)btif_dma;

		r[VFF_RST / 4] = 1;                             /* warm: what is under way finishes, then it stops */
		for (unsigned i = 0; i < 10 && (r[VFF_EN / 4] & 1); i++) {
			delay(100);
		}
		if (r[VFF_EN / 4] & 1) {
			r[VFF_RST / 4] = 2;                     /* hard */
			r[VFF_RST / 4] = 0;
			say("connsys: step 5: BTIF's AP DMA did not stop: hard reset\n");
		}
		r[VFF_ADDR / 4] = (uint32_t)BTIF_TX_VFF_PHYS;
		r[VFF_4G_SUPPORT / 4] = 0;                      /* (TX_DMA_VFF_ADDR_H: the address's high bits) */
		r[VFF_LEN / 4] = BTIF_TX_VFF_SIZE;
		r[VFF_WPT / 4] = 0;
		r[VFF_RPT / 4] = 0;
		r[VFF_THRE / 4] = BTIF_TX_VFF_SIZE - 7;
		r[VFF_INT_FLAG / 4] = 0;
		r[VFF_INT_EN / 4] = 0;                          /* polled */
		r[VFF_EN / 4] = 1;
		btif_dma_held_idle = r[VFF_INT_BUF_SIZE / 4] == 0;
		btif_wr(BTIF_DMA_EN, (1u << 2) | (1u << 1));    /* Tx through the DMA, Rx the processor's, auto-reset */
	} else {
		btif_wr(BTIF_DMA_EN, 1u << 2);                  /* no DMA, auto-reset */
	}
	btif_wr(BTIF_IER, 0);                                   /* no interrupts: polled */
	say("connsys: step 5: BTIF on, %s: clock gates %#x (bit 31 = BTIF off), AP DMA's %#x (bit 31 off), LSR %#x, "
	    "thresholds %#x, DMA_EN %#x\n", btif_use_dma ? "Tx through the AP DMA" : "Tx byte by byte",
	    *(volatile uint32_t *)(infra + IFR0_STA), *(volatile uint32_t *)(infra + IFR5_STA), btif_rd(BTIF_LSR),
	    btif_rd(BTIF_TRI_LVL), btif_rd(BTIF_DMA_EN));
	if (btif_use_dma) {
		volatile uint32_t *r = (volatile uint32_t *)btif_dma;

		say("connsys: step 5: AP DMA (BTIF Tx): EN %#x, ring %#x of %u bytes, threshold %u, WPT %#x, RPT %#x, left %u, "
		    "held %u\n", r[VFF_EN / 4], r[VFF_ADDR / 4], r[VFF_LEN / 4], r[VFF_THRE / 4], r[VFF_WPT / 4],
		    r[VFF_RPT / 4], r[VFF_LEFT_SIZE / 4], r[VFF_INT_BUF_SIZE / 4]);
	}
}

static void
connsys_btif_listen(void)
{
	char line[400];
	size_t used = (size_t)snprintf(line, sizeof(line), "connsys: step 5: BTIF in a second:");
	unsigned got = 0;

	for (unsigned t = 0; t < 1000 && got < 48; t++) {
		while ((btif_rd(BTIF_LSR) & 1) && got < 48) {
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %02x", btif_rd(BTIF_RBR_THR) & 0xff);
			got++;
		}
		delay(1000);
	}
	if (got == 0) {
		snprintf(line + used, sizeof(line) - used, " nothing (LSR %#x)", btif_rd(BTIF_LSR));
	}
	say("%s\n", line);
	{
		/* where CONNSYS's CPU is before the first command, and the AP side of BTIF: for a good boot and a bad one */
		vm_offset_t hif_on = ml_io_map(CONN_HIF_ON_PHYS, 0x1000), mcu = ml_io_map(CONN_MCU_CONFIG_PHYS, 0x1000);

		used = (size_t)snprintf(line, sizeof(line), "connsys: before the first command: COM_REG0 %#x, PC %#x %#x; BTIF:",
		    *(volatile uint32_t *)(mcu + MCU_COM_REG0), *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR),
		    *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR));
		for (uint32_t r = 0x04; r <= 0x7c && used < sizeof(line) - 12; r += 4) {
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %x", btif_rd(r));
		}
		say("%s\n", line);
	}
}

/*
 * CONNSYS woken as hal_btif_raise_wak_sig does it, then the bytes 16 at a time, each time the Tx FIFO is empty.
 * The first time 20 ms after the wake-up instead of 1: CONNSYS's side wakes from its idle loop on that edge (its
 * clock from the XO, co-clock here), and runs of 31 October (01:37, 02:10, 02:40) lost the very first frame now and
 * then while every later one arrived -- a frame sent before it was awake.
 */
static bool btif_woken;
static unsigned btif_first_wake_ms = 100;      /* the wait after the first wake edge (longer each power-on) */

/*
 * A frame through the AP DMA (hal_dma_send_data; the Infinix's connsys_btif_dma_write): into the ring at the write
 * pointer (its bit 16 flips at each wrap), the channel on, the new write pointer given, a flush asked for when fewer
 * bytes than the DMA's burst of 8 wait (it would hold them otherwise); then until the ring and the channel are empty
 * (hal_dma_is_tx_complete) and BTIF's transmitter too. Returns how many of the frame's last bytes it did not send.
 */
static unsigned
connsys_btif_dma_send(const uint8_t *bytes, unsigned length)
{
	volatile uint32_t *r = (volatile uint32_t *)btif_dma;
	unsigned at = 0, t, unsent;
	uint32_t wrap;
	bool stuck = false;

	for (t = 0; t < 50000 && (r[VFF_FLUSH / 4] & 1); t++) {
		delay(10);
	}
	while (at < length) {
		unsigned chunk = length - at, left = r[VFF_LEFT_SIZE / 4], wpt = r[VFF_WPT / 4] & 0xffff;

		wrap = r[VFF_WPT / 4] & VFF_RING_WRAP;

		for (t = 0; left == 0 && t < 50000; t++) {
			delay(10);
			left = r[VFF_LEFT_SIZE / 4];
		}
		if (left == 0) {
			stuck = true;
			break;
		}
		if (chunk > left) {
			chunk = left;
		}
		for (unsigned i = 0; i < chunk; i++) {
			*(volatile uint8_t *)(btif_vff + wpt) = bytes[at + i];
			if (++wpt == BTIF_TX_VFF_SIZE) {
				wpt = 0;
				wrap ^= VFF_RING_WRAP;
			}
		}
		at += chunk;
		__asm__ volatile ("dsb sy" ::: "memory");
		r[VFF_EN / 4] = 1;
		r[VFF_WPT / 4] = wpt | wrap;
		if (r[VFF_VALID_SIZE / 4] != 0 && r[VFF_VALID_SIZE / 4] < 8 && !(r[VFF_FLUSH / 4] & 1)) {
			r[VFF_FLUSH / 4] = 1;
		}
	}
	for (t = 0; !stuck && t < 50000 && (r[VFF_VALID_SIZE / 4] != 0 || (btif_dma_held_idle && r[VFF_INT_BUF_SIZE / 4] != 0));
	    t++) {
		uint32_t valid = r[VFF_VALID_SIZE / 4];

		if (valid != 0 && valid < 8 && !(r[VFF_FLUSH / 4] & 1)) {
			r[VFF_FLUSH / 4] = 1;
		}
		delay(10);
	}
	for (t = 0; !stuck && t < 50000 && !(btif_rd(BTIF_LSR) & (1u << 6)); t++) {
		delay(10);
	}
	unsent = r[VFF_VALID_SIZE / 4] + (btif_dma_held_idle ? r[VFF_INT_BUF_SIZE / 4] : 0);
	if (unsent > at) {
		unsent = at;
	}
	unsent += length - at;
	if (stuck || unsent != 0) {
		say("connsys: BTIF's AP DMA did not send it all: %u of %u bytes not sent (given %u; valid %u, held %u, left %u, "
		    "EN %#x, flush %#x, WPT %#x, RPT %#x, INT_FLAG %#x; LSR %#x)\n", unsent, length, at, r[VFF_VALID_SIZE / 4],
		    r[VFF_INT_BUF_SIZE / 4], r[VFF_LEFT_SIZE / 4], r[VFF_EN / 4], r[VFF_FLUSH / 4], r[VFF_WPT / 4],
		    r[VFF_RPT / 4], r[VFF_INT_FLAG / 4], btif_rd(BTIF_LSR));
	}
	return unsent;
}

static void
connsys_btif_send(const uint8_t *bytes, unsigned length)
{
	btif_wr(BTIF_WAK, btif_rd(BTIF_WAK) & ~1u);
	delay(150);
	btif_wr(BTIF_WAK, btif_rd(BTIF_WAK) | 1u);
	delay(btif_woken ? 1000 : btif_first_wake_ms * 1000);
	btif_woken = true;
	if (btif_use_dma && btif_dma != 0) {
		unsigned unsent = connsys_btif_dma_send(bytes, length);

		if (unsent == 0) {
			return;
		}
		/* the DMA does not move it: BTIF back to byte by byte for the rest of the boot, and the rest sent so */
		volatile uint32_t *r = (volatile uint32_t *)btif_dma;

		r[VFF_RST / 4] = 1;
		for (unsigned i = 0; i < 10 && (r[VFF_EN / 4] & 1); i++) {
			delay(100);
		}
		if (r[VFF_EN / 4] & 1) {
			r[VFF_RST / 4] = 2;
			r[VFF_RST / 4] = 0;
		}
		btif_wr(BTIF_DMA_EN, 1u << 2);
		btif_use_dma = 0;
		say("connsys: BTIF: Tx byte by byte from now on (the AP DMA left %u of %u bytes); the rest of the frame so\n",
		    unsent, length);
		bytes += length - unsent;
		length = unsent;
	}
	for (unsigned at = 0; at < length;) {
		for (unsigned t = 0; t < 1000 && !(btif_rd(BTIF_LSR) & (1u << 6)); t++) {
			delay(10);
		}
		for (unsigned n = 0; n < 16 && at < length; n++, at++) {
			*(volatile uint8_t *)(btif + BTIF_RBR_THR) = bytes[at];
		}
	}
}

static int
connsys_btif_byte(unsigned wait_ms)
{
	for (unsigned t = 0; t <= wait_ms * 10; t++) {
		if (btif_rd(BTIF_LSR) & 1) {
			return (int)(btif_rd(BTIF_RBR_THR) & 0xff);
		}
		delay(100);
	}
	return -1;
}

/* the kernel's crc16 (0xA001 reflected, from 0), as stp_core.c uses it */
static uint16_t
stp_crc16(const uint8_t *bytes, unsigned length)
{
	uint16_t crc = 0;

	for (unsigned i = 0; i < length; i++) {
		crc ^= bytes[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
		}
	}
	return crc;
}

/*
 * One STP frame: 0x80 + seq << 3 (+ ack in full mode), the task << 4 + the length's high bits, its low byte, and 0
 * -- or in full mode the sum of those three; the payload; its CRC-16 (00 00 in mandatory mode). The task is STP's
 * channel (stp_exp.h): 4 WMT, 0 Bluetooth (BT_TASK_INDX). Only one thread at a time sends: connsys_thread, and
 * after it the Bluetooth bridge (hakios.bt.c), which it becomes.
 */
#define STP_TASK_BT             0
#define STP_TASK_WMT            4
#define STP_PAYLOAD_MAX         1100            /* an ACL packet of 1021 bytes and its headers */

static void
stp_send_task(unsigned task, const uint8_t *payload, unsigned length)
{
	static uint8_t frame[4 + STP_PAYLOAD_MAX + 2];
	uint16_t crc;

	if (length > STP_PAYLOAD_MAX) {
		say("connsys: an STP frame of %u bytes on channel %u is longer than %u: not sent\n", length, task,
		    STP_PAYLOAD_MAX);
		return;
	}
	crc = stp_full ? stp_crc16(payload, length) : 0;
	/* (in mandatory mode stp_core.c's txseq never moves: every frame is sequence 0) */
	frame[0] = (uint8_t)(0x80 | ((stp_full ? stp_seq : 0) << 3) | (stp_full ? stp_ack : 0));
	frame[1] = (uint8_t)((task << 4) | ((length >> 8) & 0xf));
	frame[2] = (uint8_t)length;
	frame[3] = stp_full ? (uint8_t)(frame[0] + frame[1] + frame[2]) : 0;
	memcpy(frame + 4, payload, length);
	frame[4 + length] = (uint8_t)crc;
	frame[5 + length] = (uint8_t)(crc >> 8);
	connsys_btif_send(frame, 6 + length);
	if (stp_full) {
		stp_seq = (stp_seq + 1) & 7;
	}
}

static void
stp_send(const uint8_t *payload, unsigned length)
{
	stp_send_task(STP_TASK_WMT, payload, length);
}

/* a note added to a line being said, never past its end */
static void
stp_heard(char *heard, size_t heard_room, const char *format, ...) __printflike(3, 4);

static void
stp_heard(char *heard, size_t heard_room, const char *format, ...)
{
	size_t used = strlen(heard);
	va_list list;

	if (used + 1 >= heard_room) {
		return;
	}
	va_start(list, format);
	vsnprintf(heard + used, heard_room - used, format, list);
	va_end(list);
}

/*
 * The next frame with a payload (CONNSYS's header-only acks noted and skipped); its payload's length, or -1.
 * In full mode a frame with a payload is answered with a header-only one carrying the ack -- and the ack is the
 * SEQUENCE NUMBER OF THE FRAME RECEIVED, not the next one (stp_core.c: stp_process_packet sets
 * sequence.txack = parser.seq, stp_send_ack sends it; txack starts at 7). An ack one ahead, as it was here
 * first (and in the Infinix's port), acknowledges nothing: CONNSYS kept its frames, and when the RF
 * calibration took long enough for its timer, sent its resync (7f 7f 7f 7f) and the oldest of them again.
 * A frame that is not the one expected (sent again) is acknowledged again and skipped.
 */
/*
 * The next frame with a payload on STP's channel `task` (CONNSYS's header-only acks, and frames of the other
 * channels, noted and skipped -- acknowledged all the same, or CONNSYS sends them again); its payload's length, or
 * -1 when no frame begins within first_ms. In full mode a frame with a payload is answered with a header-only one
 * carrying the ack -- and the ack is the SEQUENCE NUMBER OF THE FRAME RECEIVED, not the next one (stp_core.c:
 * stp_process_packet sets sequence.txack = parser.seq, stp_send_ack sends it; txack starts at 7). An ack one
 * ahead, as it was here first (and in the Infinix's port), acknowledges nothing: CONNSYS kept its frames, and when
 * the RF calibration took long enough for its timer, sent its resync (7f 7f 7f 7f) and the oldest of them again.
 * A frame that is not the one expected (sent again) is acknowledged again and skipped. A payload longer than
 * `room` is cut to it (said).
 */
static int
stp_receive_task(unsigned task, uint8_t *payload, unsigned room, char *heard, size_t heard_room, unsigned first_ms)
{
	for (;;) {
		int b0 = connsys_btif_byte(first_ms), b1, b2, b3;
		unsigned length, channel;

		if (b0 < 0) {
			return -1;
		}
		if (b0 == 0x7f) {
			stp_heard(heard, heard_room, " [resync]");
			while ((b0 = connsys_btif_byte(5)) == 0x7f) {
			}
			if (b0 < 0) {
				continue;
			}
		}
		if (b0 == 0x55 || !(b0 & 0x80) || (b0 & 0x40)) {
			stp_heard(heard, heard_room, " ?%02x", b0);
			continue;
		}
		if ((b1 = connsys_btif_byte(50)) < 0 || (b2 = connsys_btif_byte(50)) < 0 || (b3 = connsys_btif_byte(50)) < 0) {
			return -1;
		}
		length = ((unsigned)(b1 & 0xf) << 8) | (unsigned)b2;
		channel = ((unsigned)b1 >> 4) & 7;
		if (length == 0) {
			stp_heard(heard, heard_room, " [ack %u]", b0 & 7);
			continue;
		}
		for (unsigned i = 0; i < length + 2; i++) {
			int b = connsys_btif_byte(50);

			if (b < 0) {
				return -1;
			}
			if (i < length && i < room) {
				payload[i] = (uint8_t)b;
			}
		}
		if (stp_full) {
			uint8_t ack[4], seq = (uint8_t)((b0 >> 3) & 7);
			bool again = seq != stp_expected;

			if (!again) {
				stp_ack = seq;
				stp_expected = (uint8_t)((seq + 1) & 7);
			}
			ack[0] = (uint8_t)(0x80 | stp_ack);
			ack[1] = 0;
			ack[2] = 0;
			ack[3] = ack[0];
			connsys_btif_send(ack, 4);
			if (again) {
				stp_heard(heard, heard_room, " [seq %u again, skipped]", seq);
				continue;
			}
		}
		if (channel != task) {
			stp_heard(heard, heard_room, " [channel %u, %u bytes, not this one's]", channel, length);
			continue;
		}
		if (length > room) {
			stp_heard(heard, heard_room, " [%u bytes, cut to %u]", length, room);
		}
		return (int)(length < room ? length : room);
	}
}

static int
stp_receive(uint8_t *payload, unsigned room, char *heard, size_t heard_room)
{
	return stp_receive_task(STP_TASK_WMT, payload, room, heard, heard_room, stp_wait_ms);
}

/* a WMT command and its event, said; true if the event begins as WMT expects it */
static unsigned wmt_step = 5;
static uint8_t wmt_last[40];
static int wmt_last_length = -1;

static bool wmt_first_done;                     /* the first command of this power-on was sent */
static bool connsys_wmt_up;                     /* WMT's power-on (step 7) done: Bluetooth's function can be asked for */

static bool
wmt_command(const char *what, const uint8_t *command, unsigned length, const uint8_t *expected, unsigned expected_length)
{
	char line[240];
	uint8_t answer[40];
	int got = -1;
	size_t used;

	snprintf(line, sizeof(line), "%s:", what);
	/*
	 * Runs of 31 October: the first command after the ROM's idle loop is sometimes not answered at all (02:40: not
	 * in 2 s, nor after CONNSYS's CPU was reset and started again, three times); sent again it is (01:37, 02:10).
	 * Those two sent it again with the next sequence number, 1 -- and after that CONNSYS answered nothing more.
	 * stp_core.c's mandatory mode sends every frame with sequence 0 (stp_send now does too), so a frame sent again
	 * here is the same frame: up to 5 times, 2 s each (WMT_LIB_RX_TIMEOUT). If it took more than one, whatever
	 * else comes in the next 2 s (a late answer to an earlier copy) is read and left out, so that the next
	 * command's answer is its own. In full mode one try: STP's own acks and resends are the firmware's business.
	 */
	unsigned tries = 0, saved_wait = stp_wait_ms;
	/*
	 * Runs of 31 October 16:50 and 17:11: whenever the first command needed sending twice, the firmware answered
	 * the second copy and then nothing more (step 6), three power-ons out of three -- it had taken the first copy
	 * after all, and two of the same frame leave it stuck (PC 0x21f66). So the first command of a power-on is sent
	 * once and waited for longer (5 s); if nothing comes, the power-on is done again with a longer wait after the
	 * wake edge (connsys_thread).
	 */
	bool first = !wmt_first_done;

	wmt_first_done = true;
	if (first) {
		stp_wait_ms = 5000;
	}
	for (unsigned try = 0; try < (stp_full || first ? 1 : 5); try++) {
		tries++;
		stp_send(command, length);
		if ((got = stp_receive(answer, sizeof(answer), line, sizeof(line))) >= 0) {
			break;
		}
		strlcat(line, " .", sizeof(line));
	}
	stp_wait_ms = saved_wait;
	if (got >= 0 && tries > 1) {
		uint8_t late[40];
		unsigned extra = 0;

		while (stp_receive(late, sizeof(late), line, sizeof(line)) >= 0) {
			extra++;
		}
		if (extra != 0) {
			size_t at = strlen(line);

			snprintf(line + at, sizeof(line) - at, " [%u late answer(s) left out]", extra);
		}
	}
	used = strlen(line);
	if (got < 0) {
		snprintf(line + used, sizeof(line) - used, " no answer (LSR %#x)", btif_rd(BTIF_LSR));
	}
	for (int i = 0; i < got; i++) {
		used += (size_t)snprintf(line + used, sizeof(line) - used, " %02x", answer[i]);
	}
	if (got >= 0) {
		snprintf(line + used, sizeof(line) - used, (unsigned)got >= expected_length &&
		    memcmp(answer, expected, expected_length) == 0 ? " (as WMT expects)" : " (NOT as WMT expects)");
	}
	say("connsys: step %u: %s\n", wmt_step, line);
	wmt_last_length = got;
	if (got > 0) {
		memcpy(wmt_last, answer, (size_t)got < sizeof(wmt_last) ? (size_t)got : sizeof(wmt_last));
	}
	return got >= 0 && (unsigned)got >= expected_length && memcmp(answer, expected, expected_length) == 0;
}

/*
 * Step 7: the rest of WMT's power-on (mtk_wcn_soc_sw_init, core/wmt_ic_soc.c) up to the RF calibration, with
 * mt6789's options (consys_get_options: OPT_DISABLE_ROM_PATCH_DWN -- no ROM patch, no reset command;
 * pda_dl_patch_flag -- full mode as done above): the SoC's chip id told (WMT_SET_CHIP_ID_CMD, 0x6789,
 * PLATFORM_SOC_CHIP), the A-die asked for (get_a_die_script; OPT_QUERY_ADIE -- its id in the event's last bytes),
 * FM's strap (init_table_5_1, the table's own value), and the RF calibration started (calibration_table) and its
 * end awaited. Left out for now: the coex tables (OPT_WIFI_LTE_COEX and the rest; settings, not bring-up) and
 * wifi.cfg's settings. Wi-Fi's own power-on is not WMT's on a SoC: it is the gen4m driver's probe (wmt_func.c,
 * wmt_func_wifi_on -> mtk_wcn_wlan_probe), the next part.
 */
static void
connsys_wmt_init(void)
{
	static const uint8_t chip_id[] = { 0x01, 0x02, 0x05, 0x00, 0x11, 0x89, 0x67, 0x00, 0x00 };
	static const uint8_t chip_id_done[] = { 0x02, 0x02, 0x01, 0x00, 0x00 };
	static const uint8_t a_die[] = { 0x01, 0x02, 0x01, 0x00, 0x12 };
	static const uint8_t a_die_done[] = { 0x02, 0x02, 0x05, 0x00, 0x00 };
	static const uint8_t fm_strap[] = { 0x01, 0x05, 0x02, 0x00, 0x02, 0x02 };
	static const uint8_t fm_strap_done[] = { 0x02, 0x05, 0x02, 0x00, 0x00, 0x02 };
	static const uint8_t calibrate[] = { 0x01, 0x14, 0x01, 0x00, 0x01 };
	static const uint8_t calibrate_done[] = { 0x02, 0x14, 0x02, 0x00, 0x00, 0x01 };

	wmt_step = 7;
	if (!wmt_command("WMT chip id 0x6789 told", chip_id, sizeof(chip_id), chip_id_done, sizeof(chip_id_done)) ||
	    !wmt_command("A-die asked for (an MT6631 ends 31 66)", a_die, sizeof(a_die), a_die_done, sizeof(a_die_done))) {
		return;
	}
	(void)wmt_command("FM strap", fm_strap, sizeof(fm_strap), fm_strap_done, sizeof(fm_strap_done));
	/*
	 * The calibration's event: WMT's table has it as 02 14 02 00 00 01 (status 0, "started"), but this firmware sends
	 * the same with the calibration's results after it -- 02 14 2a 02 00 01 ..., 0x22a bytes (run of 31 October):
	 * the length is not compared, the status (byte 4) and the sub-opcode (5) are
	 */
	stp_wait_ms = 5000;
	(void)wmt_command("RF calibration", calibrate, sizeof(calibrate), calibrate_done, 2);
	stp_wait_ms = 2000;
	if (wmt_last_length >= 6 && wmt_last[4] == 0x00 && wmt_last[5] == 0x01) {
		say("connsys: step 7: RF calibration done (status 0, %u bytes of results): WMT's power-on done as on Android -- "
		    "next is the Wi-Fi driver (gen4m)\n", (unsigned)(wmt_last[2] | wmt_last[3] << 8));
	} else {
		say("connsys: step 7: the RF calibration did not end with status 0\n");
	}
}

/* ---- step 8: Wi-Fi itself -- gen4m's bring-up of the WFDMA and the download of its RAM code ------------------ *
 *
 * On a SoC Wi-Fi is not turned on by WMT: MediaTek's gen4m driver (wlan_core_gen4m; this phone is its SOC2_1X1:
 * Android.mk, WLAN_CHIP_ID 6789) talks to CONNSYS's Wi-Fi side straight over the AXI bus, through a DMA engine of
 * its own, the WFDMA, and loads the Wi-Fi RAM code itself. What is done here is what its probe and
 * wlanDownloadFW do, with the same registers and packets:
 *
 *   - the bus window: wifi@18000000 in the device tree; the chip's addresses as soc2_1x1_bus2chip_cr_mapping maps
 *     them (CONN_HIF PDMA 0x50000000 -> +0x4000, HOST_CSR 0xe0000 -> +0x7000, CONN_TOP_MISC_ON -> +0xc0000)
 *   - driver own: HOST_CSR LPCTL (+0x7000) = CLR_OWN (bit 1), until SET_OWN (bit 0) reads 0 (asicLowPowerOwnClear)
 *   - the WFDMA (halWpdmaInitRing, asicPdmaConfig, asicEnableFWDownload): its DMA stopped and its pointers reset;
 *     TX ring 3 -- the firmware-download ring (bus_info.tx_ring_fwdl_idx), on which the init commands go too
 *     (u2TxInitCmdPort == u2TxFwDlPort) -- and RX ring 1, the events' (HIF_IMG_DL_STATUS_PORT_IDX); DMA on with
 *     burst 3, write-back of DMA-done, multi-DMA 2, little-endian FIFO, no clock gating, 36-bit addresses, and
 *     DMASHDL bypassed for ring 3 (download mode). The memory is Android's wifi-reserve-memory, 0xbf000000 (6 MB,
 *     "WiFi DMA" in emeraldPkg's memory map): below 4 GB, so no ring needs its high bits.
 *   - the RAM code, WIFI_RAM_CODE_soc2_2_1d_1.bin (gen4m's name: "WIFI_RAM_CODE" "_soc2_2" + "_%u%s_%u" with
 *     IP set 1, flavor 'd' for the MT6631, 1): a CONNAC image -- its regions, then a region tailer of 40 bytes each
 *     and a common tailer of 36 at the end (wlanGetConnacTailerInfo). Each region (wlanImageSectionDownloadStage):
 *     INIT_CMD_ID_DOWNLOAD_CONFIG with its address, length and data mode (wlanGetDataMode, ack asked for), its
 *     INIT_EVENT_ID_CMD_RESULT awaited; then the region in pieces of 2048 bytes (CMD_PKT_SIZE_FOR_IMAGE), each a
 *     PDA packet. An init packet (asicFillInitCmdTxdInfo): 32 bytes of TXD for the hardware (byte count, PQ 0x8000
 *     or 0xf800 for PDA, header format 0xa0, packet format 2 = command or 3 = PDA download), then the
 *     INIT_HIF_TX_HEADER (byte count less those 32, then INIT_WIFI_CMD: command id, 0xa0, sequence number, 24
 *     bytes of zeros), then the payload, padded to a word. An event on RX ring 1: 20 bytes of RX descriptor, then
 *     INIT_WIFI_EVENT (byte count, 0xe000, event id, sequence number, 2) and INIT_EVENT_CMD_RESULT (status...).
 *   - INIT_CMD_ID_WIFI_START (wlanConfigWifiFunc) with the RAM entry if a region has one, its result awaited, then
 *     the firmware's ready bits polled: CONN_CFG_ON_CONN_ON_MISC (0x81021140 -> 0x180c1140) bits 1 and 2
 *     (WIFI_FUNC_NO_CR4_READY_BITS << SW_SYNC0_RDY_OFFSET) -- what wlanCheckWifiFunc waits for.
 */
#define WIFI_PHYS               0x18000000UL
#define WF_PDMA                 0x4000          /* CONN_HIF PDMA */
#define WF_INT_STA              (WF_PDMA + 0x200)
#define WF_INT_MSK              (WF_PDMA + 0x204)
#define WF_GLO_CFG              (WF_PDMA + 0x208)
#define WF_RST_PTR              (WF_PDMA + 0x20c)
#define WF_PAUSE_TX_Q           (WF_PDMA + 0x224)
#define WF_PAUSE_RX_Q_TH10      (WF_PDMA + 0x260)
#define WF_PAUSE_RX_Q_TH32      (WF_PDMA + 0x264)
#define WF_APSRC_ACK            (WF_PDMA + 0x160)
#define WF_TX_RING(n, r)        (WF_PDMA + 0x300 + (n) * 0x10 + (r))    /* r: 0 base, 4 count, 8 CPU index, 0xc DMA index */
#define WF_RX_RING(n, r)        (WF_PDMA + 0x400 + (n) * 0x10 + (r))
#define WF_TX_RING_EXT(n)       (WF_PDMA + 0x500 + (n) * 4)
#define WF_RX_RING_EXT(n)       (WF_PDMA + 0x580 + (n) * 4)
#define WF_LPCTL                0x7000          /* HOST_CSR: bit 0 SET_OWN (reads 1 while the firmware owns), bit 1 CLR_OWN */
#define WF_IRQ_ENA              0x7008
#define WF_SW_SYNC0_PHYS        0x180c1140UL   /* (its own page: the window mapped is only the first 32 KB) */
#define GLO_TX_DMA_EN           (1u << 0)
#define GLO_TX_DMA_BUSY         (1u << 1)
#define GLO_RX_DMA_EN           (1u << 2)
#define GLO_RX_DMA_BUSY         (1u << 3)

#define WF_DMA_PHYS             0xbf000000UL
#define WF_DMA_SIZE             0x200000UL
#define WF_TXD                  0x0             /* TX ring 3's descriptors */
#define WF_RXD                  0x1000          /* RX ring 1's */
#define WF_TXBUF                0x10000         /* + slot * 0x1000 */
#define WF_RXBUF                0x80000         /* + slot * 0x1000 */
#define WF_TX_SLOTS             64
#define WF_RX_SLOTS             16
#define WF_FWDL_RING            3
#define WF_EVENT_RING           1
#define WF_CMD_RING             15              /* bus_info.tx_ring_cmd_idx: the commands once the firmware runs */
#define WF_CMD_TXD              0x800           /* its descriptors */
#define WF_CMD_BUF              0x50000         /* + slot * 0x1000 */
#define WF_CMD_SLOTS            16
#define WF_DMASHDL              0x6000          /* CONN_HIF DMASHDL, 0x5000a000 -> +0x6000 (PCIE_HIF_DMASHDL_BASE) */
#define WF_DATA_RING            0               /* RX ring 0: the frames (RX_RING_DATA_IDX_0), the beacons of a scan */
#define WF_DATA_RXD             0x2000          /* its descriptors */
#define WF_DATA_BUF             0x100000        /* + slot * 0x1000 */
#define WF_DATA_SLOTS           64

static vm_offset_t wf, wf_dma, wf_sync;
static uint32_t wf_tx_cpu, wf_rx_cpu, wf_cmd_cpu, wf_data_cpu;
static uint8_t wf_seq;

static inline uint32_t
wf_rd(uint32_t offset)
{
	return *(volatile uint32_t *)(wf + offset);
}

static inline void
wf_wr(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(wf + offset) = value;
}

static bool
wf_driver_own(void)
{
	wf_wr(WF_LPCTL, 1u << 1);
	for (unsigned i = 0; i < 2000; i++) {
		if (!(wf_rd(WF_LPCTL) & 1)) {
			return true;
		}
		delay(100);
	}
	return false;
}

static void
wf_wfdma_init(void)
{
	uint32_t glo = wf_rd(WF_GLO_CFG);

	wf_wr(WF_GLO_CFG, glo & ~(GLO_TX_DMA_EN | GLO_RX_DMA_EN));
	for (unsigned i = 0; i < 1000 && (wf_rd(WF_GLO_CFG) & (GLO_TX_DMA_BUSY | GLO_RX_DMA_BUSY)); i++) {
		delay(10);
	}
	wf_wr(WF_RST_PTR, 0xffffffff);

	for (unsigned i = 0; i < WF_TX_SLOTS * 16; i += 4) {
		*(volatile uint32_t *)(wf_dma + WF_TXD + i) = 0;
	}
	for (unsigned i = 0; i < WF_TX_SLOTS; i++) {
		/* (an unused TX descriptor is DMA-done, as halWpdmaAllocTxRing leaves it) */
		*(volatile uint32_t *)(wf_dma + WF_TXD + i * 16 + 4) = 1u << 31;
	}
	wf_wr(WF_TX_RING(WF_FWDL_RING, 0), (uint32_t)(WF_DMA_PHYS + WF_TXD));
	wf_wr(WF_TX_RING_EXT(WF_FWDL_RING), 0);
	wf_wr(WF_TX_RING(WF_FWDL_RING, 4), WF_TX_SLOTS);
	wf_wr(WF_TX_RING(WF_FWDL_RING, 8), 0);
	wf_tx_cpu = 0;

	for (unsigned i = 0; i < WF_RX_SLOTS; i++) {
		volatile uint32_t *rxd = (volatile uint32_t *)(wf_dma + WF_RXD + i * 16);

		rxd[0] = (uint32_t)(WF_DMA_PHYS + WF_RXBUF + i * 0x1000);
		rxd[1] = 0x1000u << 16;                         /* SDLen0 (bits 16-29) = the buffer, DMA-done 0 */
		rxd[2] = 0;
		rxd[3] = 0;
	}
	/* the command ring (halWpdmaInitTxRing: TX_RING_CMD_IDX_3 -> bus_info.tx_ring_cmd_idx 15) */
	for (unsigned i = 0; i < WF_CMD_SLOTS; i++) {
		volatile uint32_t *txd = (volatile uint32_t *)(wf_dma + WF_CMD_TXD + i * 16);

		txd[0] = 0;
		txd[1] = 1u << 31;
		txd[2] = 0;
		txd[3] = 0;
	}
	wf_wr(WF_TX_RING(WF_CMD_RING, 0), (uint32_t)(WF_DMA_PHYS + WF_CMD_TXD));
	wf_wr(WF_TX_RING_EXT(WF_CMD_RING), 0);
	wf_wr(WF_TX_RING(WF_CMD_RING, 4), WF_CMD_SLOTS);
	wf_wr(WF_TX_RING(WF_CMD_RING, 8), 0);
	wf_cmd_cpu = 0;
	/*
	 * The DMA scheduler, as asicPcieDmaShdlInit sets it up before the rings (halHifSwInfoInit): packet sizes (PLE 1,
	 * PSE 0x18 pages of 128), refill off for groups 2-15 (two data rings: group 1 on), groups 0 and 1 a quota of 3 to
	 * 0xfff, WMM1's queues to group 1, the other groups none. Ring 3 bypasses it while the firmware is downloaded.
	 */
	wf_wr(WF_DMASHDL + 0x1c, (wf_rd(WF_DMASHDL + 0x1c) & ~0x0fff0fffu) | 0x1u | (0x18u << 16));
	wf_wr(WF_DMASHDL + 0x10, 0xfffc0000u);
	wf_wr(WF_DMASHDL + 0x20, 0x3u | (0xfffu << 16));
	wf_wr(WF_DMASHDL + 0x24, 0x3u | (0xfffu << 16));
	wf_wr(WF_DMASHDL + 0x28, 0);
	wf_wr(WF_DMASHDL + 0xd0, 0x11110000u);
	for (unsigned g = 3; g <= 14; g++) {
		wf_wr(WF_DMASHDL + 0x20 + g * 4, 0);
	}

	/* RX ring 0, the frames' (halWpdmaInitRxRing: RX_RING_DATA_IDX_0), before the DMA is on as gen4m does it */
	for (unsigned i = 0; i < WF_DATA_SLOTS; i++) {
		volatile uint32_t *rxd = (volatile uint32_t *)(wf_dma + WF_DATA_RXD + i * 16);

		rxd[0] = (uint32_t)(WF_DMA_PHYS + WF_DATA_BUF + i * 0x1000);
		rxd[1] = 0x1000u << 16;
		rxd[2] = 0;
		rxd[3] = 0;
	}
	wf_wr(WF_RX_RING(WF_DATA_RING, 0), (uint32_t)(WF_DMA_PHYS + WF_DATA_RXD));
	wf_wr(WF_RX_RING_EXT(WF_DATA_RING), 0);
	wf_wr(WF_RX_RING(WF_DATA_RING, 4), WF_DATA_SLOTS);
	wf_data_cpu = WF_DATA_SLOTS - 1;
	wf_wr(WF_RX_RING(WF_DATA_RING, 8), wf_data_cpu);

	wf_wr(WF_RX_RING(WF_EVENT_RING, 0), (uint32_t)(WF_DMA_PHYS + WF_RXD));
	wf_wr(WF_RX_RING_EXT(WF_EVENT_RING), 0);
	wf_wr(WF_RX_RING(WF_EVENT_RING, 4), WF_RX_SLOTS);
	wf_rx_cpu = WF_RX_SLOTS - 1;
	wf_wr(WF_RX_RING(WF_EVENT_RING, 8), wf_rx_cpu);
	__asm__ volatile ("dsb sy" ::: "memory");

	glo = wf_rd(WF_GLO_CFG);
	glo |= GLO_TX_DMA_EN | GLO_RX_DMA_EN;
	glo = (glo & ~(3u << 4)) | (3u << 4);                   /* pdma_bt_size 3 */
	glo |= 1u << 6;                                         /* tx_wb_ddone */
	glo |= 1u << 9;                                         /* bypass_dmashdl_txring3: download mode */
	glo = (glo & ~(3u << 10)) | (2u << 10);                 /* multi_dma_en 2 */
	glo |= 1u << 12;                                        /* fifo_little_endian */
	glo |= 1u << 26;                                        /* pdma_addr_ext_en (u4DmaMask 36) */
	glo |= 1u << 30;                                        /* clk_gate_dis */
	wf_wr(WF_GLO_CFG, glo);
	wf_wr(WF_PAUSE_TX_Q, 0);
	wf_wr(WF_APSRC_ACK, wf_rd(WF_APSRC_ACK) | (1u << 4));
	wf_wr(WF_PAUSE_RX_Q_TH10, 2u | (2u << 16));
	wf_wr(WF_PAUSE_RX_Q_TH32, 2u | (2u << 16));
	wf_wr(WF_IRQ_ENA, 1);                                   /* (asicCapInit) */
}

/* one packet on TX ring 3, and wait for the DMA to have taken it */
static bool
wf_send(const uint8_t *packet, uint32_t length)
{
	uint32_t slot = wf_tx_cpu;
	vm_offset_t buffer = wf_dma + WF_TXBUF + slot * 0x1000;
	volatile uint32_t *txd = (volatile uint32_t *)(wf_dma + WF_TXD + slot * 16);

	if (length > 0x1000) {
		return false;
	}
	memcpy((void *)buffer, packet, length);
	txd[0] = (uint32_t)(WF_DMA_PHYS + WF_TXBUF + slot * 0x1000);
	txd[2] = 0;
	txd[3] = 0;
	txd[1] = (length & 0x3fff) << 16 | (1u << 30);          /* SDLen0, LastSec0, DMA-done 0 */
	__asm__ volatile ("dsb sy" ::: "memory");
	wf_tx_cpu = (wf_tx_cpu + 1) % WF_TX_SLOTS;
	wf_wr(WF_TX_RING(WF_FWDL_RING, 8), wf_tx_cpu);
	for (unsigned i = 0; i < 20000; i++) {
		if (wf_rd(WF_TX_RING(WF_FWDL_RING, 0xc)) == wf_tx_cpu) {
			return true;
		}
		delay(5);
	}
	return false;
}

/* an init command or a PDA piece, laid out as asicFillInitCmdTxdInfo does (see above) */
static bool
wf_init_packet(uint8_t command, const void *payload, uint32_t length, uint8_t *sequence)
{
	static uint8_t packet[64 + 2048 + 4];
	uint32_t total = 64 + length;
	uint16_t count = (uint16_t)total, inner = (uint16_t)(total - 32);
	bool pda = command == 0;

	if (length > 2048) {
		return false;
	}
	memset(packet, 0, 64);
	memcpy(packet + 0, &count, 2);
	packet[2] = 0x00;
	packet[3] = pda ? 0xf8 : 0x80;                          /* PQ_ID 0xf800 / 0x8000 */
	packet[5] = 0xa0;                                       /* header format */
	packet[7] = pda ? 3 : 2;                                /* packet format: PDA download / command */
	memcpy(packet + 32, &inner, 2);
	packet[36] = command;
	packet[37] = 0xa0;
	packet[39] = ++wf_seq;
	memcpy(packet + 64, payload, length);
	if (sequence != NULL) {
		*sequence = wf_seq;
	}
	while (total & 3) {
		packet[total++] = 0;
	}
	return wf_send(packet, total);
}

/* the next event on RX ring 1: true and its bytes, or false after `ms` */
static bool
wf_event(uint8_t *event, uint32_t room, uint32_t *length, unsigned ms)
{
	uint32_t slot = (wf_rx_cpu + 1) % WF_RX_SLOTS;
	volatile uint32_t *rxd = (volatile uint32_t *)(wf_dma + WF_RXD + slot * 16);

	for (unsigned i = 0; i <= ms * 10; i++) {
		if (rxd[1] & (1u << 31)) {
			uint32_t got = (rxd[1] >> 16) & 0x3fff;

			*length = got;
			memcpy(event, (const void *)(wf_dma + WF_RXBUF + slot * 0x1000), got < room ? got : room);
			rxd[1] = 0x1000u << 16;
			__asm__ volatile ("dsb sy" ::: "memory");
			wf_rx_cpu = slot;
			wf_wr(WF_RX_RING(WF_EVENT_RING, 8), wf_rx_cpu);
			return true;
		}
		delay(100);
	}
	return false;
}

/* an INIT_EVENT_ID_CMD_RESULT for `sequence`, status 0 (wlanConfigWifiFuncStatus) */
static bool
wf_result(const char *what, uint8_t sequence, unsigned ms)
{
	uint8_t event[64];
	uint32_t length = 0;

	if (!wf_event(event, sizeof(event), &length, ms)) {
		say("connsys: step 8: %s: no event in %u ms (RX ring 1 DMA index %u, CPU index %u, INT_STA %#x)\n", what, ms,
		    wf_rd(WF_RX_RING(WF_EVENT_RING, 0xc)), wf_rx_cpu, wf_rd(WF_INT_STA));
		return false;
	}
	if (length < 29 || event[24] != 1 || event[25] != sequence || event[28] != 0) {
		say("connsys: step 8: %s: event of %u bytes: id %u, sequence %u (sent %u), status %u -- %02x %02x %02x %02x "
		    "%02x %02x %02x %02x\n", what, length, length > 24 ? event[24] : 0, length > 25 ? event[25] : 0, sequence,
		    length > 28 ? event[28] : 0xff, event[20], event[21], event[22], event[23], event[24], event[25], event[26],
		    event[27]);
		return false;
	}
	return true;
}

/*
 * Step 9: the firmware's command channel. A command once the RAM code runs (wlanSendCommand -> halWpdmaWriteCmd)
 * goes on TX ring 15 as a WIFI_CMD (asicFillCmdTxdInfo): the same 32 bytes of TXD (PQ 0x8000, 0xa0, packet format
 * 2), then the length less those 32, a PQ id of 0, the command id, 0xa0, set/query, the sequence number, an
 * extended id, S2D index 3 (H2N_H2C), 20 bytes of zeros, then the payload. Its event comes on RX ring 1: 20 bytes of
 * RX descriptor, then WIFI_EVENT (length, 0xe000, event id, sequence number, version, ... 12 bytes) and the payload.
 * The first command gen4m sends after the start is CMD_ID_GET_NIC_CAPABILITY (0x80), answered by EVENT_ID_NIC_
 * CAPABILITY (1): the product id, the firmware's version, its build date, whether the RF and baseband calibrations
 * failed (wlanQueryNicCapability). The MAC address in it is not written to the log.
 */
static bool
wf_command(uint8_t id, bool set, const void *payload, uint32_t length, uint8_t *sequence)
{
	uint32_t slot = wf_cmd_cpu, total = 64 + length;
	uint8_t *packet = (uint8_t *)(wf_dma + WF_CMD_BUF + slot * 0x1000);
	volatile uint32_t *txd = (volatile uint32_t *)(wf_dma + WF_CMD_TXD + slot * 16);
	uint16_t count = (uint16_t)total, inner = (uint16_t)(total - 32);

	if (total > 0x1000) {
		return false;
	}
	memset(packet, 0, 64);
	memcpy(packet + 0, &count, 2);
	packet[3] = 0x80;                                       /* PQ_ID 0x8000 */
	packet[5] = 0xa0;
	packet[7] = 2;                                          /* TXD_PKT_FT_CMD */
	memcpy(packet + 32, &inner, 2);
	packet[36] = id;
	packet[37] = 0xa0;
	packet[38] = set ? 1 : 0;
	packet[39] = ++wf_seq;
	packet[42] = 3;                                         /* S2D_INDEX_CMD_H2N_H2C */
	if (length != 0) {
		memcpy(packet + 64, payload, length);
	}
	while (total & 3) {
		packet[total++] = 0;
	}
	*sequence = wf_seq;
	txd[0] = (uint32_t)(WF_DMA_PHYS + WF_CMD_BUF + slot * 0x1000);
	txd[2] = 0;
	txd[3] = 0;
	txd[1] = (total & 0x3fff) << 16 | (1u << 30);
	__asm__ volatile ("dsb sy" ::: "memory");
	wf_cmd_cpu = (wf_cmd_cpu + 1) % WF_CMD_SLOTS;
	wf_wr(WF_TX_RING(WF_CMD_RING, 8), wf_cmd_cpu);
	for (unsigned i = 0; i < 20000; i++) {
		if (wf_rd(WF_TX_RING(WF_CMD_RING, 0xc)) == wf_cmd_cpu) {
			return true;
		}
		delay(5);
	}
	return false;
}

static bool
connsys_wifi_commands(void)
{
	static uint8_t query[116];                          /* sizeof(struct EVENT_NIC_CAPABILITY): the answer's room */
	uint8_t event[200], sequence = 0;
	uint32_t length = 0;
	char date[17] = "";

	say("connsys: step 9: the command channel (TX ring 15): CMD_ID_GET_NIC_CAPABILITY\n");
	if (!wf_command(0x80, false, query, sizeof(query), &sequence)) {
		say("connsys: step 9: the command was not taken by the DMA (TX ring 15 CPU %u DMA %u, GLO_CFG %#x)\n",
		    wf_rd(WF_TX_RING(WF_CMD_RING, 8)), wf_rd(WF_TX_RING(WF_CMD_RING, 0xc)), wf_rd(WF_GLO_CFG));
		return false;
	}
	for (unsigned tries = 0; tries < 8; tries++) {
		if (!wf_event(event, sizeof(event), &length, 1000)) {
			say("connsys: step 9: no event in 1 s (RX ring 1 DMA index %u, CPU index %u, INT_STA %#x)\n",
			    wf_rd(WF_RX_RING(WF_EVENT_RING, 0xc)), wf_rx_cpu, wf_rd(WF_INT_STA));
			return false;
		}
		if (length < 32 || event[24] != 0x01) {
			say("connsys: step 9: an event of %u bytes, id %#x, sequence %u (not the capability; skipped)\n", length,
			    length > 24 ? event[24] : 0, length > 25 ? event[25] : 0);
			continue;
		}
		break;
	}
	if (length < 32 + 36 || event[24] != 0x01) {
		say("connsys: step 9: no capability event\n");
		return false;
	}
	memcpy(date, event + 32 + 20, 16);
	say("connsys: step 9: THE FIRMWARE ANSWERS: capability (sequence %u, sent %u): product %#x, firmware version %#x, "
	    "5 GHz %s, efuse %s, RF version %u, PHY %u, RF calibration %s, baseband calibration %s, date %s; MAC address "
	    "%s (not logged)\n", event[25], sequence, event[32] | event[33] << 8, event[34] | event[35] << 8,
	    event[38] ? "disabled" : "on", event[39] ? "used" : "not used", event[48], event[49],
	    event[50] ? "FAILED" : "fine", event[51] ? "FAILED" : "fine", date,
	    (event[40] | event[41] | event[42] | event[43] | event[44] | event[45]) ? "given" : "zero");
	return true;
}

/*
 * Step 10: a scan, as gen4m's AIS FSM does it for a scan request in its idle state (aisFsmSteps, AIS_STATE_SCAN):
 *
 *   - CMD_ID_BASIC_CONFIG (2), as wlanAdapterStart sends it after the capability (wlanUpdateBasicConfig): not native
 *     802.11, no checksum offload, the assert path and debug level 0
 *   - the station's address: the eFuse has none here and the NVRAM file is Android's, so a locally administered one
 *     made from the clock, as wlanUpdateNetworkAddress does when it has none (its own 00:08:22 prefix is a vendor's;
 *     this one has the local bit and is not anybody's). It is not written to the log.
 *   - CMD_ID_BSS_ACTIVATE_CTRL (0x11, nicActivateNetworkEx): BSS 0, active, NETWORK_TYPE_AIS (0), own MAC index 0,
 *     the address, the broadcast WTBL entry secPrivacySeekForBcEntry gives the first BSS (4: 0-3 are kept for BIP)
 *   - CMD_ID_SCAN_REQ_V2 (3, scnSendScanReqV2): BSS 0, passive (no probe requests: the TX power tables of the NVRAM
 *     are not given yet), the wildcard SSID, version 1, DBDC scan off (a 1x1 chip), channels 1-13 of 2.4 GHz, 120 ms
 *     on each -- the struct as wsys_cmd_handler_fw.h has it, 1188 bytes
 *   - the beacons and probe responses come on RX ring 0 as frames (RX_PKT_TYPE_RX_DATA): a 20-byte RX descriptor
 *     (HW_MAC_RX_DESC: byte count, packet type in bits 13-15 and the groups present in bits 9-12 of the second
 *     half-word, the channel at byte 5, the header length and a 2-byte offset flag at byte 6), groups 4, 1, 2, 3 of
 *     16, 16, 8 and 24 bytes when present (nicRxFillRFB, nic_rxd_v1.c), then the 802.11 frame; RCPI0 in group 3's
 *     fourth word, RSSI = RCPI / 2 - 110 (RCPI_TO_dBm)
 *   - the end: EVENT_ID_SCAN_DONE (0x0d) on RX ring 1, with the number of channels done
 * What is logged of each network heard: its SSID, channel and signal, once (the BSSIDs are kept here, not logged).
 */
#define CMD_ID_BASIC_CONFIG             0x02
#define CMD_ID_SCAN_REQ_V2              0x03
#define CMD_ID_BSS_ACTIVATE_CTRL        0x11
#define EVENT_ID_SCAN_DONE              0x0d

struct wf_scan_req {                    /* struct CMD_SCAN_REQ_V2 */
	uint8_t seq, bss, type, ssid_type, ssid_num, probes, functions, version;
	struct {
		uint32_t length;
		uint8_t ssid[32];
	} ssid[4];
	uint16_t probe_delay, dwell, timeout;
	uint8_t channel_type, channel_count;
	struct {
		uint8_t band, channel;
	} channel[32];
	uint16_t ie_length;
	uint8_t ie[600];
	uint8_t channel_ext_count, ssid_ext_num;
	uint16_t min_dwell;
	struct {
		uint8_t band, channel;
	} channel_ext[32];
	struct {
		uint32_t length;
		uint8_t ssid[32];
	} ssid_ext[6];
	uint8_t bssid[6], random_mac[6], ext_bssid[4][6];
	uint8_t short_ssid_num, bssid_match_channel[4], bssid_match_ssid[4];
	uint8_t padding[31];
};
_Static_assert(sizeof(struct wf_scan_req) == 1188, "CMD_SCAN_REQ_V2 is 1188 bytes");
_Static_assert(__builtin_offsetof(struct wf_scan_req, ie_length) == 224, "u2IELen at 224");
_Static_assert(__builtin_offsetof(struct wf_scan_req, ssid_ext) == 896, "arSSIDExtend at 896");

/* the events of RX ring 1 for `ms`, said, until one with the id `want` (true), or none (false) */
static bool
wf_events(const char *what, uint8_t want, uint8_t *event, uint32_t room, uint32_t *length, unsigned ms)
{
	for (unsigned waited = 0; waited < ms; waited += 100) {
		if (!wf_event(event, room, length, 100)) {
			continue;
		}
		if (*length > 26 && event[24] == want) {
			return true;
		}
		say("connsys: step 10: %s: an event of %u bytes, id %#x, sequence %u%s%02x %02x %02x %02x\n", what, *length,
		    *length > 24 ? event[24] : 0, *length > 25 ? event[25] : 0, *length >= 36 ? "; its first bytes " : "; ",
		    *length >= 36 ? event[32] : 0, *length >= 36 ? event[33] : 0, *length >= 36 ? event[34] : 0,
		    *length >= 36 ? event[35] : 0);
	}
	return false;
}

/*
 * What a scan has heard: each network once, with what iOS is shown of it (sys/hakios.sta.h: struct hakios_sta_bss)
 * -- its name, channel, signal, beacon interval, capability and the elements of its beacon as received, from which
 * IO80211.framework reads its protection. The BSSIDs are kept here; they are not written to the log.
 */
struct wf_heard {
	uint8_t bssid[6], channel, ssid_length;
	int8_t rssi;
	uint8_t ssid[32];
	uint16_t interval, capability, elements_length;
	uint64_t when;                                  /* mach_absolute_time() when last heard */
	uint8_t elements[HAKIOS_STA_ELEMENTS_MOST];
};
static struct wf_heard wf_networks[48];
static unsigned wf_network_count, wf_frames, wf_other_frames;
static bool wf_scan_loud;                       /* each network said as it is first heard (the boot's own scan) */

/*
 * one frame of RX ring 0 or 1: a beacon or a probe response noted (and said when loud). True if it is
 * EVENT_ID_SCAN_DONE instead (an event on the frames' ring: gen4m reads both kinds from either ring)
 */
static bool wf_scan_done_on_ring0;
static bool wf_rx_other(const uint8_t *frame, uint32_t length, unsigned at);

/*
 * What protects a network, from its beacon: the RSN element's key managements (802.11-2020 table 9-151: 1 802.1X,
 * 2 PSK, 5 802.1X-SHA256, 6 PSK-SHA256, 8 SAE, 18 OWE), else WPA's vendor element, else the privacy bit (WEP).
 */
static const char *
wf_security_name(const struct wf_heard *n)
{
	const uint8_t *e = n->elements, *end = n->elements + n->elements_length;
	bool psk = false, sae = false, eap = false, owe = false, wpa1 = false;
	bool rsn = false;

	for (; e + 2 <= end && e + 2 + e[1] <= end; e += 2 + e[1]) {
		if (e[0] == 221 && e[1] >= 4 && e[2] == 0x00 && e[3] == 0x50 && e[4] == 0xf2 && e[5] == 1) {
			wpa1 = true;
		}
		if (e[0] == 48 && e[1] >= 8) {
			const uint8_t *at = e + 2 + 2 + 4, *stop = e + 2 + e[1];
			unsigned count;

			rsn = true;
			if (stop - at < 2) {
				continue;
			}
			count = at[0] | at[1] << 8;
			at += 2 + 4 * count;                    /* past the pairwise ciphers */
			if (stop - at < 2) {
				continue;
			}
			count = at[0] | at[1] << 8;
			at += 2;
			for (; count != 0 && stop - at >= 4; count--, at += 4) {
				if (at[0] == 0x00 && at[1] == 0x0f && at[2] == 0xac) {
					psk |= at[3] == 2 || at[3] == 6;
					eap |= at[3] == 1 || at[3] == 5;
					sae |= at[3] == 8;
					owe |= at[3] == 18;
				}
			}
		}
	}
	if (rsn) {
		return eap ? "WPA2/WPA3 ENTERPRISE (a user name and a password: not joinable here)" : psk && sae ?
		    "WPA2/WPA3 (PSK and SAE)" : sae ? "WPA3 ONLY (SAE: not joinable here)" : psk ? "WPA2 (PSK)" : owe ?
		    "OWE (not joinable here)" : "RSN of another kind";
	}
	return wpa1 ? "WPA, the first one (TKIP: not joinable here)" : (n->capability & 0x10) ? "WEP (not joinable here)" :
	    "open";
}

static bool
wf_scan_frame(const uint8_t *frame, uint32_t length)
{
	uint16_t type_half = (uint16_t)(frame[2] | frame[3] << 8);
	unsigned groups = (type_half >> 9) & 0xf, packet = (type_half >> 13) & 7, at = 20;
	unsigned header_length = frame[6] & 0x3f, channel = frame[5];
	const uint8_t *header, *body, *ie, *end;
	int rssi = 0;
	bool have_rssi = false;
	char ssid[33] = "";
	struct wf_heard *seen = NULL;

	/*
	 * RX_PKT_TYPE_SW_DEFINED (7) is the firmware's own: an event if the half-word & 0xe00f is 0xe000, a management
	 * frame it hands on if 0xe001 (RXM_RXD_PKT_TYPE_SW_FRAME; nicRxProcessPacketType -> nicRxProcessMgmtPacket, with
	 * the same RX descriptor as a frame of the hardware's). Run of 31 October 10:14: the beacons came that way.
	 */
	if (length > 26 && packet == 7 && (type_half & 0xe00f) == 0xe000 && frame[24] == EVENT_ID_SCAN_DONE) {
		if (wf_scan_loud) {
			say("connsys: step 10: EVENT_ID_SCAN_DONE on RX ring 0 (sequence %u)\n", length > 32 ? frame[32] : 0);
		}
		return true;
	}
	wf_frames++;
	if (length < 20 || !(packet == 2 || (packet == 7 && (type_half & 0xe00f) == 0xe001))) {
		wf_other_frames++;
		return false;
	}
	if (groups & (1u << 3)) {                               /* group 4 */
		at += 16;
	}
	if (groups & (1u << 0)) {                               /* group 1 */
		at += 16;
	}
	if (groups & (1u << 1)) {                               /* group 2 */
		at += 8;
	}
	if (groups & (1u << 2)) {                               /* group 3: the RX vector */
		uint32_t vector3;

		if (at + 24 <= length) {
			memcpy(&vector3, frame + at + 12, 4);
			rssi = (int)((vector3 & 0xff) > 220 ? 220 : (vector3 & 0xff)) / 2 - 110;
			have_rssi = true;
		}
		at += 24;
	}
	if (frame[6] & (1u << 6)) {                             /* RX_STATUS_HEADER_OFFSET: 2 bytes of padding */
		at += 2;
	}
	/* what is not a beacon: the join's frames, the handshake, the data (wf_rx_other, with the join below) */
	if (at + 14 <= length && wf_rx_other(frame, length, at)) {
		return false;
	}
	if (header_length < 24) {
		header_length = 24;
	}
	if (at + header_length + 12 > length) {
		if (wf_scan_loud && wf_frames <= 3) {
			say("connsys: step 10: frame %u: %u bytes, groups %#x: the header would be at %u, past its end\n", wf_frames,
			    length, groups, at);
		}
		wf_other_frames++;
		return false;
	}
	header = frame + at;
	if ((header[0] & 0xfc) != 0x80 && (header[0] & 0xfc) != 0x50) {       /* beacon, probe response */
		wf_other_frames++;
		return false;
	}
	body = header + header_length;                          /* timestamp 8, interval 2, capability 2, elements */
	ie = body + 12;
	end = frame + length;
	for (const uint8_t *e = ie; e + 2 <= end && e + 2 + e[1] <= end; e += 2 + e[1]) {
		if (e[0] == 3 && e[1] == 1) {                           /* DS parameter set: the channel it is on */
			channel = e[2];
		}
	}
	for (unsigned i = 0; i < wf_network_count; i++) {
		if (memcmp(wf_networks[i].bssid, header + 16, 6) == 0) {
			seen = &wf_networks[i];
			break;
		}
	}
	if (seen != NULL) {                                     /* heard again: its signal and time brought up to date */
		if (have_rssi) {
			seen->rssi = (int8_t)rssi;
		}
		seen->when = mach_absolute_time();
		return false;
	}
	if (wf_network_count >= sizeof(wf_networks) / sizeof(wf_networks[0])) {
		return false;                                   /* (the table full) */
	}
	seen = &wf_networks[wf_network_count++];
	bzero(seen, sizeof(*seen));
	memcpy(seen->bssid, header + 16, 6);
	seen->channel = (uint8_t)channel;
	seen->rssi = (int8_t)(have_rssi ? rssi : -90);
	seen->interval = (uint16_t)(body[8] | body[9] << 8);
	seen->capability = (uint16_t)(body[10] | body[11] << 8);
	seen->when = mach_absolute_time();
	seen->elements_length = (uint16_t)((size_t)(end - ie) < sizeof(seen->elements) ? (size_t)(end - ie) :
	    sizeof(seen->elements));
	memcpy(seen->elements, ie, seen->elements_length);
	for (const uint8_t *e = ie; e + 2 <= end && e + 2 + e[1] <= end; e += 2 + e[1]) {
		if (e[0] == 0) {                                        /* the SSID */
			unsigned n = e[1] < 32 ? e[1] : 32;

			memcpy(seen->ssid, e + 2, n);
			seen->ssid_length = (uint8_t)n;
			for (unsigned i = 0; i < n; i++) {
				ssid[i] = (e[2 + i] >= 0x20 && e[2 + i] < 0x7f) ? (char)e[2 + i] : '.';
			}
			ssid[n] = 0;
			break;
		}
	}
	/* each network said once, as it is first heard (the boot's scan or iOS's), with what protects it */
	say("connsys: %s: HEARD \"%s\" on channel %u, %d dBm (a %s), %s\n", wf_scan_loud ? "step 10" : "a scan for iOS",
	    ssid[0] ? ssid : "(hidden)", channel, seen->rssi, (header[0] & 0xfc) == 0x80 ? "beacon" : "probe response",
	    wf_security_name(seen));
	return false;
}

/* the frames waiting on RX ring 0, each looked at and the slot given back */
static void
wf_scan_frames(void)
{
	static uint8_t frame[0x1000];

	for (unsigned n = 0; n < WF_DATA_SLOTS; n++) {
		uint32_t slot = (wf_data_cpu + 1) % WF_DATA_SLOTS;
		volatile uint32_t *rxd = (volatile uint32_t *)(wf_dma + WF_DATA_RXD + slot * 16);
		uint32_t got;

		if (!(rxd[1] & (1u << 31))) {
			return;
		}
		got = (rxd[1] >> 16) & 0x3fff;
		if (got > sizeof(frame)) {
			got = sizeof(frame);
		}
		memcpy(frame, (const void *)(wf_dma + WF_DATA_BUF + slot * 0x1000), got);
		rxd[1] = 0x1000u << 16;
		__asm__ volatile ("dsb sy" ::: "memory");
		wf_data_cpu = slot;
		wf_wr(WF_RX_RING(WF_DATA_RING, 8), wf_data_cpu);
		if (wf_scan_frame(frame, got)) {
			wf_scan_done_on_ring0 = true;
		}
	}
}

/*
 * The station's own address: made once, when the kernel starts (en0 is made with it then, step 11), locally
 * administered and from the clock, as wlanUpdateNetworkAddress does when there is none. Not written to the log.
 */
static uint8_t wf_address[6];

static void
wf_make_address(void)
{
	uint64_t clock = mach_absolute_time();

	if (wf_address[0] != 0) {
		return;
	}
	for (unsigned i = 0; i < 6; i++) {
		clock = clock * 6364136223846793005ULL + 1442695040888963407ULL;
		wf_address[i] = (uint8_t)(clock >> 56);
	}
	wf_address[0] = (uint8_t)((wf_address[0] & 0xfc) | 0x02);     /* locally administered, unicast */
}

static uint8_t wf_event_buffer[0x1000];

/* CMD_ID_BASIC_CONFIG and the station's BSS activated: once, before the first scan */
static bool
wf_station_setup(void)
{
	uint8_t basic[12] = { 0 }, activate[12] = { 0 }, sequence = 0;
	uint32_t length = 0;

	say("connsys: step 10: CMD_ID_BASIC_CONFIG\n");
	if (!wf_command(CMD_ID_BASIC_CONFIG, true, basic, sizeof(basic), &sequence)) {
		say("connsys: step 10: the basic configuration was not taken by the DMA\n");
		return false;
	}
	(void)wf_events("after the basic configuration", 0xff, wf_event_buffer, sizeof(wf_event_buffer), &length, 300);

	wf_make_address();
	activate[0] = 0;                                       /* BSS 0 */
	activate[1] = 1;                                       /* active */
	activate[2] = 0;                                       /* NETWORK_TYPE_AIS */
	activate[3] = 0;                                       /* own MAC index 0 */
	memcpy(activate + 4, wf_address, 6);
	activate[10] = 4;                                      /* the broadcast WTBL entry */
	say("connsys: step 10: CMD_ID_BSS_ACTIVATE_CTRL: BSS 0, a station, a locally administered address (not logged), "
	    "broadcast entry 4\n");
	if (!wf_command(CMD_ID_BSS_ACTIVATE_CTRL, true, activate, sizeof(activate), &sequence)) {
		say("connsys: step 10: the activation was not taken by the DMA\n");
		return false;
	}
	(void)wf_events("after the activation", 0xff, wf_event_buffer, sizeof(wf_event_buffer), &length, 300);
	return true;
}

/*
 * One passive scan of the 2.4 GHz channels given, `dwell` ms on each, until EVENT_ID_SCAN_DONE (8 s at most): what
 * is heard is in wf_networks. 0, or an errno. Run of 31 October 10:02: the beacons came on RX ring 1, the events'
 * ring, as frames -- so both rings are emptied every 5 ms, and what is a frame on either is looked at.
 */
static uint8_t wf_scan_seq;

static int
wf_scan_run(const uint8_t *channels, unsigned count, unsigned dwell)
{
	static struct wf_scan_req scan;
	uint8_t *event = wf_event_buffer, sequence = 0;
	uint32_t length = 0;

	/* whatever came in since the last one (frames heard after its end, unsolicited events) left out */
	wf_scan_frames();
	while (wf_event(event, sizeof(wf_event_buffer), &length, 0)) {
	}
	wf_network_count = wf_frames = wf_other_frames = 0;
	memset(&scan, 0, sizeof(scan));
	scan.seq = ++wf_scan_seq;
	scan.bss = 0;
	scan.type = 0;                                         /* SCAN_TYPE_PASSIVE_SCAN */
	scan.ssid_type = 1;                                    /* SCAN_REQ_SSID_WILDCARD */
	scan.version = 1;
	scan.functions = 1u << 1;                              /* ENUM_SCN_DBDC_SCAN_DIS */
	scan.dwell = (uint16_t)dwell;
	scan.min_dwell = (uint16_t)dwell;
	scan.channel_type = 4;                                 /* SCAN_CHANNEL_SPECIFIED */
	scan.channel_count = (uint8_t)(count < 32 ? count : 32);
	for (unsigned c = 0; c < scan.channel_count; c++) {
		scan.channel[c].band = 1;                          /* BAND_2G4 */
		scan.channel[c].channel = channels[c];
	}
	if (wf_scan_loud) {
		say("connsys: step 10: CMD_ID_SCAN_REQ_V2: passive, %u channel(s) of 2.4 GHz, %u ms each\n", scan.channel_count,
		    dwell);
	}
	if (!wf_command(CMD_ID_SCAN_REQ_V2, true, &scan, sizeof(scan), &sequence)) {
		say("connsys: the scan request was not taken by the DMA\n");
		return EIO;
	}
	wf_scan_done_on_ring0 = false;
	for (unsigned waited = 0; waited < 8000; waited += 5) {
		wf_scan_frames();
		if (wf_scan_done_on_ring0) {
			if (wf_scan_loud) {
				say("connsys: step 10: SCAN DONE after about %u ms: %u network(s) heard, %u frame(s) (%u not beacons)\n",
				    waited, wf_network_count, wf_frames, wf_other_frames);
			}
			return 0;
		}
		while (wf_event(event, sizeof(wf_event_buffer), &length, 0)) {
			unsigned half = length >= 4 ? (unsigned)(event[2] | event[3] << 8) : 0, packet = (half >> 13) & 7;
			bool frame = packet == 2 || (packet == 7 && (half & 0xe00f) == 0xe001);

			if (length > 26 && !frame && event[24] == EVENT_ID_SCAN_DONE) {
				wf_scan_frames();
				if (wf_scan_loud) {
					say("connsys: step 10: SCAN DONE after about %u ms (event sequence %u, %u channel(s) done): %u "
					    "network(s) heard, %u frame(s) (%u not beacons)\n", waited, event[32],
					    length > 38 ? event[36] : 0, wf_network_count, wf_frames, wf_other_frames);
				}
				return 0;
			}
			if (frame) {                                    /* a frame (the hardware's, or one the firmware hands on) */
				(void)wf_scan_frame(event, length < sizeof(wf_event_buffer) ? length : sizeof(wf_event_buffer));
				continue;
			}
			if (wf_scan_loud) {
				say("connsys: step 10: during the scan: an event of %u bytes, type %#x, id %#x, sequence %u\n",
				    length, half, length > 24 ? event[24] : 0, length > 25 ? event[25] : 0);
			}
		}
		delay(5000);
	}
	say("connsys: no EVENT_ID_SCAN_DONE in 8 s: %u network(s) heard, %u frame(s) (%u not beacons); RX ring 0 CPU %u DMA "
	    "%u, RX ring 1 CPU %u DMA %u, INT_STA %#x\n", wf_network_count, wf_frames, wf_other_frames,
	    wf_rd(WF_RX_RING(WF_DATA_RING, 8)), wf_rd(WF_RX_RING(WF_DATA_RING, 0xc)), wf_rd(WF_RX_RING(WF_EVENT_RING, 8)),
	    wf_rd(WF_RX_RING(WF_EVENT_RING, 0xc)), wf_rd(WF_INT_STA));
	return ETIMEDOUT;
}

static bool wf_station_ready;

static void
connsys_wifi_scan(void)
{
	static const uint8_t all[13] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };

	if (!(wf_station_ready = wf_station_setup())) {
		return;
	}
	wf_scan_loud = true;
	(void)wf_scan_run(all, sizeof(all), 120);
	wf_scan_loud = false;
}

/*
 * Step 11: the radio given to iOS -- the station boundary (sys/hakios.sta.h) supplied, as the ath11k side does it on
 * the phone hakios was made on (bsd/dev/hakios.lx.c): wifid's requests (bsd/dev/hakios.apple80211.c) come down to
 * these, one at a time on the station's thread. en0 itself is made when the kernel starts (hakios_connsys_init),
 * because iOS's Wi-Fi side looks for it once, as soon as it runs.
 *
 * What there is so far: the power as a state (on, off: no scans; the radio itself is not switched off yet), the
 * scan -- passive, the 2.4 GHz channels asked for or all 13, 120 ms each whatever dwell is asked (a beacon comes
 * every ~100 ms) -- and what it heard. Joining is the next part: asked for, it answers EOPNOTSUPP, which Settings
 * shows as a network that could not be joined.
 */
static LCK_GRP_DECLARE(wf_lock_group, "hakios-connsys");
static LCK_MTX_DECLARE(wf_lock, &wf_lock_group);      /* the rings: one user at a time */
static volatile bool wf_on = true, wf_scanning;
static unsigned wf_scans_said;

static int
wf_sta_power(bool on)
{
	say("connsys: the radio %s (asked by iOS)\n", on ? "on" : "off: no scans until it is on again");
	wf_on = on;
	return 0;
}

static int
wf_sta_scan(const struct hakios_sta_scan *what)
{
	uint8_t channels[13];
	unsigned count = 0, other = 0;
	uint64_t started = mach_absolute_time(), nanoseconds;
	int error;

	if (!wf_on) {
		return ENETDOWN;
	}
	for (unsigned i = 0; i < what->frequency_count && i < 64; i++) {
		unsigned f = what->frequencies[i];

		if (f >= 2412 && f <= 2472 && (f - 2407) % 5 == 0) {
			uint8_t c = (uint8_t)((f - 2407) / 5);
			bool there = false;

			for (unsigned k = 0; k < count; k++) {
				there = there || channels[k] == c;
			}
			if (!there && count < sizeof(channels)) {
				channels[count++] = c;
			}
		} else {
			other++;
		}
	}
	if (what->frequency_count == 0) {
		for (count = 0; count < 13; count++) {
			channels[count] = (uint8_t)(count + 1);
		}
	}
	if (count == 0) {                       /* only 5 GHz asked for: not scanned yet, nothing heard there */
		wf_network_count = 0;
		return 0;
	}
	lck_mtx_lock(&wf_lock);
	wf_scanning = true;
	error = wf_scan_run(channels, count, 120);
	wf_scanning = false;
	lck_mtx_unlock(&wf_lock);
	if (wf_scans_said < 20) {
		wf_scans_said++;
		absolutetime_to_nanoseconds(mach_absolute_time() - started, &nanoseconds);
		say("connsys: a scan for iOS (%u of the first 20 said): %u channel(s) of 2.4 GHz%s, %llu ms: %u network(s), "
		    "error %d\n", wf_scans_said, count, other != 0 ? " (5 GHz ones asked for left out)" : "",
		    nanoseconds / 1000000, wf_network_count, error);
	}
	return error;
}

static void
wf_sta_heard(void (*each)(const struct hakios_sta_bss *bss, void *context), void *context)
{
	static struct hakios_sta_bss bss;
	uint64_t now = mach_absolute_time();

	for (unsigned i = 0; i < wf_network_count; i++) {
		const struct wf_heard *n = &wf_networks[i];
		uint64_t nanoseconds;

		bzero(&bss, sizeof(bss));
		memcpy(bss.bssid, n->bssid, 6);
		memcpy(bss.ssid, n->ssid, n->ssid_length);
		bss.ssid_length = n->ssid_length;
		bss.frequency = (uint16_t)(n->channel == 14 ? 2484 : 2407 + 5 * n->channel);
		bss.rssi = n->rssi;
		bss.beacon_interval = n->interval;
		bss.capability = n->capability;
		absolutetime_to_nanoseconds(now - n->when, &nanoseconds);
		bss.age_ms = (uint32_t)(nanoseconds / 1000000);
		bss.elements_length = n->elements_length;
		memcpy(bss.elements, n->elements, n->elements_length);
		each(&bss, context);
	}
}

/*
 * The join (iOS asks for a network: wf_sta_join), as gen4m's AIS and SAA FSMs do it, in one go on the station's thread:
 *
 *   - the access point's station record (CMD_ID_UPDATE_STA_RECORD 0x13, cnmStaSendUpdateCmd): record 0, a legacy AP
 *     (0x41), its address, BSS 0, 802.11b/g only (no HT yet: fewer things to get wrong), the rates its beacon has, WTBL
 *     entry 5 (secPrivacySeekForEntry: 0-3 BIP, 4 the BSS's broadcast entry), state 1
 *   - its channel (CMD_ID_CH_PRIVILEGE 0x1c, CH_REQ_TYPE_JOIN, 4 s), until EVENT_ID_CH_PRIVILEGE (0x10) grants it
 *   - authentication (open system) and association: management frames on TX ring 15 as gen4m's nicTxCmd sends them --
 *     the 32-byte long TXD (port MCU, queue MCU_Q1, 802.11 normal header format, packet format "command", the WTBL
 *     entry, type and subtype) and the frame after it in one buffer; the answers come back as frames (wf_rx_other)
 *   - state 2, then state 3 with the association id, the BSS connected (CMD_ID_SET_BSS_INFO 0x12, nicUpdateBss), the
 *     channel given back
 *   - WPA2: the four-way handshake (lx_wpa.c, as on the ath11k side) -- EAPOL frames go out as gen4m's security frames
 *     (the long TXD, port MCU, an Ethernet II frame) -- then the keys (CMD_ID_ADD_REMOVE_KEY 0x07: the pairwise one in
 *     entry 5, the group's in entry 4), and en0's link up
 * What it says of each step goes to the log; the name, the addresses and the keys do not.
 */
#define CMD_ID_ADD_REMOVE_KEY           0x07
#define CMD_ID_SET_BSS_INFO             0x12
#define CMD_ID_UPDATE_STA_RECORD        0x13
#define CMD_ID_REMOVE_STA_RECORD        0x14
#define CMD_ID_CH_PRIVILEGE             0x1c
#define EVENT_ID_CH_PRIVILEGE           0x10
#define WF_AP_WLAN                      5
#define WF_BMC_WLAN                     4

struct wf_sta_record {                  /* struct CMD_UPDATE_STA_RECORD (802.11ax built in, as on the phone) */
	uint8_t sta_index, sta_type, address[6];
	uint16_t aid, listen_interval;
	uint8_t bss, phy_types;
	uint16_t rates, basic_rates;
	uint8_t qos, uapsd, state, mcs_set, mcs32, version, rx_mcs[10];
	uint16_t rx_highest;
	uint32_t tx_rate_info;
	uint16_t ht_cap, ht_ext_cap;
	uint32_t txbf_cap;
	uint8_t ampdu_param, asel, rcpi, need_response, uapsd_ac, uapsd_sp, wlan, bmc_wlan;
	uint32_t vht_cap;
	uint16_t vht_rx_map, vht_rx_highest, vht_tx_map, vht_tx_highest;
	uint8_t rts_policy, vht_op_mode, traffic_type, tx_gf, tx_sgi, tx_stbc;
	uint16_t fixed_rate_code;
	uint8_t tx_ampdu, rx_ampdu;
	uint32_t fixed_phy_rate;
	uint16_t max_link_speed, min_link_speed;
	uint32_t flags;
	uint8_t ba_size[4];
	uint16_t pfmu;
	uint8_t txbf[27];               /* fgSU_MU .. uciBfNrow, u2SmartAnt among them */
	uint8_t padding1[3];
	uint8_t tx_amsdu_in_ampdu, rx_amsdu_in_ampdu, padding2[2];
	uint32_t tx_max_amsdu_in_ampdu;
	uint8_t he_mac[6], he_phy[11], padding3[2];
	uint16_t he_maps[6], he_6g;
	uint8_t padding4[2], padding5[28];
};

struct wf_bss_info {                    /* struct CMD_SET_BSS_INFO with CMD_SET_BSS_RLM_PARAM */
	uint8_t bss, connection_state, op_mode, ssid_length, ssid[32], bssid[6], qbss, version;
	uint16_t operational_rates, basic_rates;
	uint8_t ap_sta_record, padding0;
	uint16_t fixed_rate_code;
	uint8_t non_ht_phy, auth_mode, encryption, phy_types, wapi, ap_mode, bmc_wlan, hidden, disconnect_threshold, iot;
	uint8_t padding1[2];
	uint32_t private_data;
	struct {
		uint8_t bss, band, channel, sco, erp_protect, ht_protect, gf, rifs;
		uint16_t ht_op3, ht_op2;
		uint8_t ht_op1, short_preamble, short_slot, vht_width, vht_s1, vht_s2;
		uint16_t vht_basic;
		uint8_t tx_nss, rx_nss;
	} rlm;
	uint8_t dbdc_band, wmm_set, dbdc_action, nss, padding2[2], he_op[3], bss_color;
	uint16_t he_basic_mcs;
	uint8_t max_bssid_indicator, mbssid_index, padding[12];
};

struct wf_key {                         /* struct CMD_802_11_KEY */
	uint8_t add, tx_key, pairwise, authenticator, peer[6], bss, algorithm, index, length, wlan, mgmt_protection;
	uint8_t material[32], rsc[16];
};
_Static_assert(sizeof(struct wf_key) == 64, "CMD_802_11_KEY is 64 bytes");
_Static_assert(__builtin_offsetof(struct wf_bss_info, rlm) == 68, "rBssRlmParam at 68");
_Static_assert(__builtin_offsetof(struct wf_bss_info, dbdc_band) == 90, "ucDBDCBand at 90");
_Static_assert(__builtin_offsetof(struct wf_sta_record, ba_size) == 92, "rBaSize at 92");
_Static_assert(__builtin_offsetof(struct wf_sta_record, tx_amsdu_in_ampdu) == 128, "ucTxAmsduInAmpdu at 128");

static void wf_add_key(bool pairwise);

static struct wf_heard wf_target;               /* the network joined or being joined */
static uint8_t wf_rsn[22];                      /* our RSN element, as the association request had it */
static struct lx_wpa wf_wpa;
static volatile int wf_handshake;               /* what lx_wpa_message() last said */
static volatile bool wf_joined, wf_keys, wf_lost;
static uint16_t wf_rates, wf_basic, wf_aid;
static uint8_t wf_phy_types, wf_ch_token;
static uint8_t wf_group_cipher = 4;            /* the network's group cipher: 4 CCMP, 2 TKIP (wf_protection) */
static volatile bool wf_ch_granted;
static int wf_last_error;
static unsigned wf_rx_said, wf_tx_said, wf_data_in, wf_data_out;

/* the answer the join waits for: an authentication or association response, or a deauthentication */
static uint8_t wf_mailbox[512];
static volatile uint32_t wf_mailbox_length;
static volatile uint8_t wf_mailbox_subtype;

/* one buffer on TX ring 15: the 32-byte TXD, then the payload */
static bool
wf_ring_send(const uint8_t *txd, const uint8_t *payload, uint32_t length)
{
	uint32_t slot = wf_cmd_cpu, total = 32 + length;
	uint8_t *packet = (uint8_t *)(wf_dma + WF_CMD_BUF + slot * 0x1000);
	volatile uint32_t *ring = (volatile uint32_t *)(wf_dma + WF_CMD_TXD + slot * 16);

	if (total + 4 > 0x1000) {
		return false;
	}
	memcpy(packet, txd, 32);
	memcpy(packet + 32, payload, length);
	while (total & 3) {
		packet[total++] = 0;
	}
	ring[0] = (uint32_t)(WF_DMA_PHYS + WF_CMD_BUF + slot * 0x1000);
	ring[2] = 0;
	ring[3] = 0;
	ring[1] = (total & 0x3fff) << 16 | (1u << 30);
	__asm__ volatile ("dsb sy" ::: "memory");
	wf_cmd_cpu = (wf_cmd_cpu + 1) % WF_CMD_SLOTS;
	wf_wr(WF_TX_RING(WF_CMD_RING, 8), wf_cmd_cpu);
	for (unsigned i = 0; i < 200000; i++) {
		if (wf_rd(WF_TX_RING(WF_CMD_RING, 0xc)) == wf_cmd_cpu) {
			return true;
		}
		delay(5);
	}
	say("connsys: TX ring 15 STUCK: CPU index %u, DMA index %u, GLO_CFG %#x, INT_STA %#x\n",
	    wf_rd(WF_TX_RING(WF_CMD_RING, 8)), wf_rd(WF_TX_RING(WF_CMD_RING, 0xc)), wf_rd(WF_GLO_CFG), wf_rd(WF_INT_STA));
	return false;
}

/* a management frame (nic_txd_v1_compose for TX_PACKET_MGMT on TC4) */
static bool
wf_tx_management(const uint8_t *frame, uint32_t length)
{
	uint8_t txd[32] = { 0 };
	uint16_t count = (uint16_t)(32 + length), limit = 30u << 11;

	memcpy(txd, &count, 2);
	txd[2] = (4 + 24) / 2;                                  /* ether-type offset, in half-words */
	txd[3] = 0x80 | 1u << 2;                                /* port MCU, queue MCU_Q1 */
	txd[4] = WF_AP_WLAN;
	txd[5] = 0x80 | 2u << 5 | 24 / 2;                       /* long format, 802.11 normal, the header in half-words */
	txd[7] = 2;                                             /* TXD_PKT_FORMAT_COMMAND, own MAC 0 */
	txd[8] = (uint8_t)(((frame[0] >> 2) & 3) << 4 | (frame[0] >> 4));      /* type, subtype */
	txd[10] = 2000 / 32;                                    /* NIC_TX_MGMT_REMAINING_TX_TIME */
	memcpy(txd + 12, &limit, 2);                            /* NIC_TX_MGMT_DEFAULT_RETRY_COUNT_LIMIT */
	return wf_ring_send(txd, frame, length);
}

/*
 * An Ethernet frame (the handshake's, and the data once joined), sent as an 802.11 data frame to the access point
 * with the same TXD as the management frames. Run of 31 October 17:22: sent as gen4m's security frame (not 802.11,
 * packet format 0) it left TX ring 15 stuck -- the DMA took nothing after it, the access point never saw message 2,
 * and every command and scan after that failed. The management frames' way (802.11 normal, packet format
 * "command", port MCU) had carried authentication and association: data goes the same way.
 */
static bool
wf_tx_ethernet(const uint8_t *ethernet, uint32_t length, bool protect)
{
	static uint8_t frame[24 + 8 + HAKIOS_NET_FRAME_MAX];
	uint8_t txd[32] = { 0 };
	uint16_t count, limit = (uint16_t)(30u << 11 | (protect ? 2u : 0u));
	uint32_t total;

	if (length < 14 || length > HAKIOS_NET_FRAME_MAX) {
		return false;
	}
	if (!protect && ethernet[12] == 0x88 && ethernet[13] == 0x8e) {
		/*
		 * EAPOL before the keys: gen4m's security frame (nic_txd_v1_compose_security_frame) -- Ethernet II to the
		 * MCU's queue 1, packet format 2 (a command), and the BSS's lowest basic rate fixed in the TXD. The Infinix
		 * Hot 20's MT6768 port (branch mtk, redwood_mtkwifi.c, its runs 449 on) sends message 2 so and is answered;
		 * without the fixed rate and with packet format 0 (as ours of 31 October 17:22) nothing came back.
		 */
		const uint16_t rate = (wf_basic & 0xf) ? 0x00 : 0x4b;  /* RATE_CCK_1M_LONG, RATE_OFDM_6M */

		count = (uint16_t)(32 + length);
		memcpy(txd, &count, 2);
		txd[2] = (12 + 4) / 2;
		txd[3] = 0x80 | 1u << 2;                        /* port MCU, queue MCU_Q1 */
		txd[4] = WF_AP_WLAN;
		txd[5] = 0x80 | 1u << 4;                        /* long format, not 802.11, Ethernet II */
		txd[7] = 2;                                     /* TXD_PKT_FORMAT_COMMAND */
		txd[11] |= 1u << 7;                             /* TX_DESC_FIXED_RATE */
		memcpy(txd + 12, &limit, 2);
		memcpy(txd + 26, &rate, 2);
		return wf_ring_send(txd, ethernet, length);
	}
	bzero(frame, 24);
	frame[0] = 0x08;                                        /* data */
	frame[1] = (uint8_t)(0x01 | (protect ? 0x40 : 0));      /* to the DS; protected once the keys are in */
	memcpy(frame + 4, wf_target.bssid, 6);
	memcpy(frame + 10, wf_address, 6);
	memcpy(frame + 16, ethernet, 6);                        /* the destination */
	memcpy(frame + 24, "\xaa\xaa\x03\x00\x00\x00", 6);
	memcpy(frame + 30, ethernet + 12, length - 12);         /* the type, the payload */
	total = 24 + 6 + length - 12;
	count = (uint16_t)(32 + total);
	memcpy(txd, &count, 2);
	txd[2] = (4 + 24 + 6) / 2;
	txd[3] = 0x80 | 1u << 2;                                /* port MCU, queue MCU_Q1 */
	txd[4] = WF_AP_WLAN;
	txd[5] = 0x80 | 2u << 5 | 24 / 2;                       /* long format, 802.11 normal, 24 bytes of header */
	txd[7] = 2;                                             /* TXD_PKT_FORMAT_COMMAND */
	txd[8] = 2u << 4;                                       /* type data, subtype 0 */
	txd[10] = 2000 / 32;
	memcpy(txd + 12, &limit, 2);
	return wf_ring_send(txd, frame, total);
}

static void
wf_on_event(const uint8_t *event, uint32_t length)
{
	if (length > 32 + 3 && event[24] == EVENT_ID_CH_PRIVILEGE) {
		say("connsys: join: EVENT_ID_CH_PRIVILEGE: token %u (asked %u), status %u (0: granted), channel %u\n",
		    event[33], wf_ch_token, event[34], event[35]);
		if (event[33] == wf_ch_token && event[34] == 0) {
			wf_ch_granted = true;
		}
		return;
	}
	if (wf_rx_said < 40 && length > 25) {
		wf_rx_said++;
		say("connsys: an event: id %#x, sequence %u, %u bytes\n", event[24], event[25], length);
	}
}

/* both rings emptied once: frames to wf_scan_frame (and so wf_rx_other), events to wf_on_event */
static void
wf_pump(void)
{
	uint32_t length = 0;

	wf_scan_frames();
	while (wf_event(wf_event_buffer, sizeof(wf_event_buffer), &length, 0)) {
		unsigned half = length >= 4 ? (unsigned)(wf_event_buffer[2] | wf_event_buffer[3] << 8) : 0;
		unsigned packet = (half >> 13) & 7;

		if (length > sizeof(wf_event_buffer)) {
			length = sizeof(wf_event_buffer);
		}
		if (packet == 2 || (packet == 7 && (half & 0xe00f) == 0xe001)) {
			(void)wf_scan_frame(wf_event_buffer, length);
		} else {
			wf_on_event(wf_event_buffer, length);
		}
	}
}

/* an Ethernet frame received: the handshake's answered here, the rest to en0 once joined */
static void
wf_rx_ethernet(const uint8_t *frame, uint32_t length)
{
	static uint8_t reply[14 + LX_WPA_REPLY_MOST];
	unsigned reply_length = 0;
	const char *why = "";
	int said;

	if (length < 14) {
		return;
	}
	if (frame[12] == 0x88 && frame[13] == 0x8e) {
		if (memcmp(frame + 6, wf_target.bssid, 6) != 0) {
			return;
		}
		said = lx_wpa_message(&wf_wpa, frame + 14, length - 14, reply + 14, &reply_length, &why);
		if (reply_length != 0) {
			memcpy(reply, wf_target.bssid, 6);
			memcpy(reply + 6, wf_address, 6);
			reply[12] = 0x88;
			reply[13] = 0x8e;
			if (!wf_tx_ethernet(reply, 14 + reply_length, wf_keys)) {
				say("connsys: join: the handshake's answer was not taken by the DMA\n");
			} else {
				say("connsys: join: the handshake's answer went out (%u bytes, as a security frame at the lowest rate)\n",
				    reply_length);
			}
		}
		say("connsys: join: the handshake: a message of %u bytes: %s%s\n", length - 14, said == LX_WPA_ANSWER ?
		    "the first; answered (message 2)" : said == LX_WPA_KEYS ? "the third, SIGNED WITH OUR KEY TOO; answered "
		    "(message 4)" : said == LX_WPA_GROUP ? "a new group key; answered" : said == LX_WPA_BAD ? "NOT GOOD: " :
		    "not one to answer", why);
		if (said != LX_WPA_NOTHING) {
			wf_handshake = said;
		}
		if (said == LX_WPA_GROUP && wf_joined) {
			wf_add_key(false);
		}
		return;
	}
	if (wf_joined) {
		wf_data_in++;
		hakios_net_input(frame, length);
	}
}

/*
 * A frame of the RX rings that is not a beacon: true if it was one of those and has been dealt with. `at` is where
 * the frame proper begins, past the RX descriptor's groups. With RX_STATUS_HEADER_TRAN (byte 6 bit 7) the hardware
 * has made it Ethernet already; else an 802.11 header of the length byte 6 says.
 */
static bool
wf_rx_other(const uint8_t *frame, uint32_t length, unsigned at)
{
	static uint8_t ethernet[2048];
	const uint8_t *h = frame + at, *p;
	unsigned header_length = frame[6] & 0x3f, n = length - at;

	if (frame[6] & 0x80) {                                  /* translated: DA, SA, type, payload */
		if (wf_rx_said < 40) {
			wf_rx_said++;
			say("connsys: a translated frame of %u bytes, type %02x%02x\n", n, h[12], h[13]);
		}
		wf_rx_ethernet(h, n);
		return true;
	}
	if (n < 24) {
		return false;
	}
	if ((h[0] & 0x0c) == 0x00) {                            /* management */
		uint8_t subtype = h[0] >> 4;

		if (subtype == 8 || subtype == 5) {             /* beacon, probe response: the scan's */
			return false;
		}
		if (memcmp(h + 4, wf_address, 6) != 0) {
			return true;
		}
		if (wf_joined && (subtype == 12 || subtype == 10) && memcmp(h + 16, wf_target.bssid, 6) == 0) {
			say("connsys: THE ACCESS POINT SENT US AWAY (%s, reason %u)\n", subtype == 12 ? "deauthentication" :
			    "disassociation", n >= 26 ? h[24] | h[25] << 8 : 0);
			wf_lost = true;
		}
		if (n <= sizeof(wf_mailbox)) {
			memcpy(wf_mailbox, h, n);
			wf_mailbox_subtype = subtype;
			wf_mailbox_length = n;
		}
		return true;
	}
	if ((h[0] & 0x0c) != 0x08) {
		return true;
	}
	/* data, from the DS: DA address 1, SA address 3; the LLC/SNAP header turned into an Ethernet type */
	if (header_length < 24) {
		header_length = (h[0] & 0x80) ? 26 : 24;
	}
	if (wf_rx_said < 40) {
		wf_rx_said++;
		say("connsys: a data frame of %u bytes, flags %#x, header %u, then %02x %02x %02x %02x %02x %02x %02x %02x\n", n,
		    h[1], header_length, n > header_length + 8 ? h[header_length] : 0, n > header_length + 8 ?
		    h[header_length + 1] : 0, n > header_length + 8 ? h[header_length + 2] : 0, n > header_length + 8 ?
		    h[header_length + 3] : 0, n > header_length + 8 ? h[header_length + 4] : 0, n > header_length + 8 ?
		    h[header_length + 5] : 0, n > header_length + 8 ? h[header_length + 6] : 0, n > header_length + 8 ?
		    h[header_length + 7] : 0);
	}
	p = h + header_length;
	if (n >= header_length + 16 && !(p[0] == 0xaa && p[1] == 0xaa && p[2] == 0x03) && (h[1] & 0x40)) {
		p += 8;                                         /* the CCMP header left in */
	}
	if (p + 8 > h + n || !(p[0] == 0xaa && p[1] == 0xaa && p[2] == 0x03) || (unsigned)(h + n - p) - 8 + 14 >
	    sizeof(ethernet)) {
		return true;
	}
	memcpy(ethernet, h + 4, 6);
	memcpy(ethernet + 6, h + 16, 6);
	memcpy(ethernet + 12, p + 6, (size_t)(h + n - p) - 6);
	wf_rx_ethernet(ethernet, (uint32_t)(h + n - p) - 8 + 14);
	return true;
}

static bool
wf_set(uint8_t id, const void *payload, uint32_t length, const char *what)
{
	uint8_t sequence = 0;

	if (!wf_command(id, true, payload, length, &sequence)) {
		say("connsys: join: %s was not taken by the DMA\n", what);
		return false;
	}
	for (unsigned i = 0; i < 10; i++) {                     /* what comes of it (said if it is an event) */
		wf_pump();
		delay(5000);
	}
	return true;
}

static uint16_t
wf_rate_bit(uint8_t rate)
{
	switch (rate & 0x7f) {
	case 2: return 1u << 0;
	case 4: return 1u << 1;
	case 11: return 1u << 2;
	case 22: return 1u << 3;
	case 12: return 1u << 6;
	case 18: return 1u << 7;
	case 24: return 1u << 8;
	case 36: return 1u << 9;
	case 48: return 1u << 10;
	case 72: return 1u << 11;
	case 96: return 1u << 12;
	case 108: return 1u << 13;
	default: return 0;
	}
}

static const uint8_t *
wf_element(const uint8_t *elements, unsigned length, uint8_t id)
{
	for (const uint8_t *e = elements; e + 2 <= elements + length && e + 2 + e[1] <= elements + length; e += 2 + e[1]) {
		if (e[0] == id) {
			return e;
		}
	}
	return NULL;
}

static bool
wf_sta_record_send(uint8_t state)
{
	static struct wf_sta_record r;

	bzero(&r, sizeof(r));
	r.sta_type = 0x41;                                      /* STA_TYPE_LEGACY_AP */
	memcpy(r.address, wf_target.bssid, 6);
	r.aid = wf_aid;
	r.listen_interval = 10;
	r.phy_types = wf_phy_types;
	r.rates = wf_rates;
	r.basic_rates = wf_basic;
	r.state = state;
	r.rcpi = (uint8_t)((wf_target.rssi + 110) * 2);
	r.wlan = WF_AP_WLAN;
	r.bmc_wlan = 0xff;
	r.fixed_rate_code = (wf_basic & 0xf) ? 0x00 : 0x4b;     /* RATE_CCK_1M_LONG, RATE_OFDM_6M */
	r.pfmu = 0xffff;
	r.version = 1;                                          /* CMD_UPDATE_STAREC_VER1 */
	say("connsys: join: CMD_ID_UPDATE_STA_RECORD: state %u, entry %u, rates %#x (basic %#x), PHY %#x, association %u\n",
	    state + 1, WF_AP_WLAN, wf_rates, wf_basic, wf_phy_types, wf_aid);
	return wf_set(CMD_ID_UPDATE_STA_RECORD, &r, sizeof(r), "the station record");
}

static bool
wf_bss_info_send(bool connected)
{
	static struct wf_bss_info b;
	bool protected = wf_rsn[0] != 0;

	bzero(&b, sizeof(b));
	b.connection_state = connected ? 0 : 1;                 /* MEDIA_STATE_CONNECTED / DISCONNECTED */
	b.ssid_length = wf_target.ssid_length;
	memcpy(b.ssid, wf_target.ssid, wf_target.ssid_length);
	memcpy(b.bssid, wf_target.bssid, 6);
	b.operational_rates = wf_rates;
	b.basic_rates = wf_basic;
	b.fixed_rate_code = (wf_basic & 0xf) ? 0x00 : 0x4b;
	b.non_ht_phy = (wf_phy_types & 2) ? 1 : 0;              /* PHY_TYPE_ERP_INDEX / HR_DSSS */
	b.auth_mode = protected ? 7 : 0;                        /* AUTH_MODE_WPA2_PSK / OPEN */
	b.encryption = protected ? 6 : 1;                       /* ENUM_ENCRYPTION3_ENABLED / DISABLED */
	b.phy_types = wf_phy_types;
	b.bmc_wlan = WF_BMC_WLAN;
	b.rlm.band = 1;
	b.rlm.channel = wf_target.channel;
	b.rlm.short_preamble = (wf_target.capability & 0x20) != 0;
	b.rlm.short_slot = (wf_target.capability & 0x400) != 0;
	b.rlm.vht_basic = wf_basic;
	b.rlm.tx_nss = 1;
	b.rlm.rx_nss = 1;
	b.nss = 1;
	say("connsys: join: CMD_ID_SET_BSS_INFO: %s, channel %u, %s\n", connected ? "connected" : "disconnected",
	    wf_target.channel, protected ? "WPA2-PSK CCMP" : "open");
	return wf_set(CMD_ID_SET_BSS_INFO, &b, sizeof(b), "the BSS information");
}

static bool
wf_channel(bool request)
{
	uint8_t c[24] = { 0 };
	uint32_t interval = 4000;

	c[0] = 0;
	c[1] = request ? ++wf_ch_token : wf_ch_token;
	c[2] = request ? 0 : 1;                                 /* CMD_CH_ACTION_REQ / ABORT */
	c[3] = wf_target.channel;
	c[5] = 1;                                               /* BAND_2G4 */
	c[9] = 0;                                               /* CH_REQ_TYPE_JOIN */
	memcpy(c + 12, &interval, 4);
	wf_ch_granted = false;
	say("connsys: join: CMD_ID_CH_PRIVILEGE: %s channel %u\n", request ? "asked for" : "given back", wf_target.channel);
	if (!wf_set(CMD_ID_CH_PRIVILEGE, c, sizeof(c), "the channel request")) {
		return false;
	}
	for (unsigned waited = 0; request && !wf_ch_granted && waited < 2000; waited += 5) {
		wf_pump();
		delay(5000);
	}
	if (request && !wf_ch_granted) {
		say("connsys: join: THE CHANNEL WAS NOT GRANTED in 2 s (going on all the same)\n");
	}
	return true;
}

static void
wf_add_key(bool pairwise)
{
	static struct wf_key k;

	bzero(&k, sizeof(k));
	k.add = 1;
	k.tx_key = pairwise ? 1 : 0;
	k.pairwise = pairwise ? 1 : 0;
	memcpy(k.peer, wf_target.bssid, 6);
	k.algorithm = 4;                                        /* CIPHER_SUITE_CCMP */
	k.index = pairwise ? 0 : (uint8_t)wf_wpa.group_index;
	k.length = 16;
	k.wlan = pairwise ? WF_AP_WLAN : WF_BMC_WLAN;
	memcpy(k.material, pairwise ? wf_wpa.pairwise : wf_wpa.group, 16);
	if (!pairwise && wf_group_cipher == 2) {
		/*
		 * TKIP's group key: 32 bytes, the key and two Michael keys. The handshake carries them as the access point
		 * sees them (its TX MIC key at 16, its RX at 24); a station's driver is given them its own way round, TX at 16
		 * and RX at 24 -- wpa_supplicant swaps the two (wpa_supplicant_install_gtk) before nl80211, and gen4m hands
		 * the firmware what it is given (wlanoidSetAddKey).
		 */
		k.algorithm = 2;                                /* CIPHER_SUITE_TKIP */
		k.length = 32;
		memcpy(k.material + 16, wf_wpa.group + 24, 8);
		memcpy(k.material + 24, wf_wpa.group + 16, 8);
	}
	if (!pairwise) {
		memcpy(k.rsc, wf_wpa.group_counter, 8);
	}
	say("connsys: join: CMD_ID_ADD_REMOVE_KEY: the %s key (%s, %u bytes, index %u, entry %u)%s\n", pairwise ? "pairwise" :
	    "group", k.algorithm == 2 ? "TKIP" : "CCMP", k.length, k.index, k.wlan, !pairwise && k.length != wf_wpa.group_length ?
	    ": NOT THE LENGTH THE HANDSHAKE GAVE" : "");
	(void)wf_set(CMD_ID_ADD_REMOVE_KEY, &k, sizeof(k), "the key");
	bzero(k.material, sizeof(k.material));
}

/* the management frame of `subtype` from the access point: true and its length, or false after `ms` */
static bool
wf_wait_frame(uint8_t subtype, unsigned ms, uint32_t *length)
{
	for (unsigned waited = 0; waited < ms; waited += 5) {
		wf_pump();
		if (wf_mailbox_length != 0 && memcmp(wf_mailbox + 16, wf_target.bssid, 6) == 0) {
			if (wf_mailbox_subtype == subtype || wf_mailbox_subtype == 12 || wf_mailbox_subtype == 10) {
				*length = wf_mailbox_length;
				wf_mailbox_length = 0;
				return wf_mailbox_subtype == subtype;
			}
			wf_mailbox_length = 0;
		}
		delay(5000);
	}
	return false;
}

/* what stands in the way of joining it, or NULL (CCMP, a passphrase's key, no MFP required; or open) */
static const char *
wf_protection(const struct wf_heard *n, bool *protected)
{
	const uint8_t *rsn = wf_element(n->elements, n->elements_length, 48), *at, *end;
	bool ccmp = false, psk = false;
	unsigned count;

	*protected = rsn != NULL;
	wf_group_cipher = 4;
	if (rsn == NULL) {
		return (n->capability & 0x10) ? "it is protected by something older than WPA2" : NULL;
	}
	at = rsn + 2;
	end = at + rsn[1];
	if (end - at < 8 || at[2] != 0x00 || at[3] != 0x0f || at[4] != 0xac) {
		return "its RSN element is not one this reads";
	}
	/*
	 * The group cipher: CCMP, or TKIP beside a CCMP pairwise one -- a "WPA/WPA2" access point, as many are (run of
	 * 6 November 21:45: the access point tried is one). Frames to everybody are then TKIP's, between the two CCMP's.
	 */
	if (at[5] != 4 && at[5] != 2) {
		return "its group cipher is neither CCMP nor TKIP";
	}
	wf_group_cipher = at[5];
	count = at[6] | at[7] << 8;
	at += 8;
	for (; count != 0 && end - at >= 4; count--, at += 4) {
		ccmp |= at[0] == 0x00 && at[1] == 0x0f && at[2] == 0xac && at[3] == 4;
	}
	if (end - at < 2) {
		return "no key management named";
	}
	count = at[0] | at[1] << 8;
	at += 2;
	for (; count != 0 && end - at >= 4; count--, at += 4) {
		psk |= at[0] == 0x00 && at[1] == 0x0f && at[2] == 0xac && at[3] == 2;
	}
	if (!ccmp) {
		return "it does not offer CCMP";
	}
	if (!psk) {
		return "it does not take WPA2's passphrase key (WPA3 only, or enterprise)";
	}
	if (end - at >= 2 && (at[0] & 0x40)) {
		return "it requires protected management frames";
	}
	return NULL;
}

static int
wf_join_locked(const struct hakios_sta_join *what)
{
	static const uint8_t all[13] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };
	static uint8_t frame[512];
	static const uint8_t zero[6] = { 0 };
	const struct wf_heard *best = NULL;
	const uint8_t *e;
	const char *obstacle;
	bool protected = false;
	uint32_t length = 0;
	uint8_t *at;
	unsigned status;
	uint64_t began = mach_absolute_time(), ns;

	for (unsigned tries = 0; tries < 3 && best == NULL; tries++) {
		for (unsigned i = 0; i < wf_network_count; i++) {
			const struct wf_heard *n = &wf_networks[i];

			if (n->ssid_length == what->ssid_length && memcmp(n->ssid, what->ssid, n->ssid_length) == 0 &&
			    (memcmp(what->bssid, zero, 6) == 0 || memcmp(what->bssid, n->bssid, 6) == 0) &&
			    (best == NULL || n->rssi > best->rssi)) {
				best = n;
			}
		}
		if (best == NULL) {
			say("connsys: join: the network (a name of %u bytes) is not among the %u heard: a scan\n",
			    what->ssid_length, wf_network_count);
			(void)wf_scan_run(all, sizeof(all), 120);
		}
	}
	if (best == NULL) {
		say("connsys: join: THE NETWORK WAS NOT HEARD in three scans\n");
		return ENOENT;
	}
	wf_target = *best;
	obstacle = wf_protection(&wf_target, &protected);
	say("connsys: join: the network: channel %u, %d dBm, capability %#x, beacons every %u; %s%s\n", wf_target.channel,
	    wf_target.rssi, wf_target.capability, wf_target.interval, obstacle == NULL ? (protected ? "WPA2-PSK CCMP: it can "
	    "be joined" : "open: it can be joined") : "IT CANNOT BE JOINED: ", obstacle == NULL ? "" : obstacle);
	if (obstacle != NULL) {
		return ENOTSUP;
	}
	if (protected && what->passphrase_length == 0 && what->security != HAKIOS_STA_WPA2_PSK) {
		say("connsys: join: a protected network and no key given\n");
		return EAUTH;
	}

	/* the rates (its elements 1 and 50) */
	wf_rates = wf_basic = 0;
	for (uint8_t id = 1; id != 0; id = id == 1 ? 50 : 0) {
		if ((e = wf_element(wf_target.elements, wf_target.elements_length, id)) != NULL) {
			for (unsigned i = 0; i < e[1]; i++) {
				wf_rates |= wf_rate_bit(e[2 + i]);
				if (e[2 + i] & 0x80) {
					wf_basic |= wf_rate_bit(e[2 + i]);
				}
			}
		}
	}
	if (wf_rates == 0) {
		wf_rates = 0x3fcf;
	}
	wf_phy_types = (wf_rates & 0x3fc0) ? 0x03 : 0x01;       /* PHY_TYPE_SET_802_11BG / B */
	wf_aid = 0;

	/* the key: the passphrase's (8192 rounds of HMAC-SHA1) */
	bzero(&wf_wpa, sizeof(wf_wpa));
	bzero(wf_rsn, sizeof(wf_rsn));
	if (protected) {
		if (what->passphrase_length != 0) {
			lx_wpa_pmk(what->passphrase, what->passphrase_length, wf_target.ssid, wf_target.ssid_length, wf_wpa.pmk);
		} else {
			memcpy(wf_wpa.pmk, what->pmk, 32);
		}
		memcpy(wf_wpa.own, wf_address, 6);
		memcpy(wf_wpa.peer, wf_target.bssid, 6);
		read_random(wf_wpa.own_nonce, sizeof(wf_wpa.own_nonce));
		wf_rsn[0] = 48;
		wf_rsn[1] = 20;
		memcpy(wf_rsn + 2, "\x01\x00\x00\x0f\xac\x04\x01\x00\x00\x0f\xac\x04\x01\x00\x00\x0f\xac\x02\x00\x00", 20);
		wf_rsn[7] = wf_group_cipher;                    /* (the group cipher must be the network's own) */
		wf_wpa.rsn = wf_rsn;
		wf_wpa.rsn_length = 22;
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		say("connsys: join: the key: %s (%u bytes of passphrase), %llu ms\n", what->passphrase_length != 0 ?
		    "made of the name and the passphrase here" : "given by iOS as it is", what->passphrase_length, ns / 1000000);
	}
	wf_handshake = LX_WPA_NOTHING;
	wf_keys = false;

	if (!wf_sta_record_send(0) || !wf_channel(true)) {
		return EIO;
	}

	/* authentication: open system, sequence 1 */
	for (unsigned tries = 0; ; tries++) {
		bzero(frame, 30);
		frame[0] = 0xb0;
		memcpy(frame + 4, wf_target.bssid, 6);
		memcpy(frame + 10, wf_address, 6);
		memcpy(frame + 16, wf_target.bssid, 6);
		frame[26] = 1;                                  /* transaction 1; algorithm 0, status 0 */
		say("connsys: join: AUTHENTICATION (open system), try %u\n", tries + 1);
		if (!wf_tx_management(frame, 30)) {
			say("connsys: join: the authentication frame was not taken by the DMA\n");
			return EIO;
		}
		if (wf_wait_frame(11, 500, &length)) {
			break;
		}
		if (tries == 2) {
			say("connsys: join: NO AUTHENTICATION ANSWER after 3 tries (TX ring 15 CPU %u DMA %u)\n",
			    wf_rd(WF_TX_RING(WF_CMD_RING, 8)), wf_rd(WF_TX_RING(WF_CMD_RING, 0xc)));
			(void)wf_channel(false);
			return ETIMEDOUT;
		}
	}
	status = length >= 30 ? (unsigned)(wf_mailbox[28] | wf_mailbox[29] << 8) : 0xffff;
	say("connsys: join: THE ACCESS POINT ANSWERS the authentication: status %u%s\n", status, status == 0 ? " (success)" :
	    "");
	if (status != 0) {
		(void)wf_channel(false);
		return EAUTH;
	}
	(void)wf_sta_record_send(1);

	/* association */
	for (unsigned tries = 0; ; tries++) {
		uint16_t capability = (uint16_t)(0x0001 | (wf_target.capability & 0x0420) | (protected ? 0x0010 : 0));

		bzero(frame, 28);
		frame[0] = 0x00;
		memcpy(frame + 4, wf_target.bssid, 6);
		memcpy(frame + 10, wf_address, 6);
		memcpy(frame + 16, wf_target.bssid, 6);
		frame[24] = (uint8_t)capability;
		frame[25] = (uint8_t)(capability >> 8);
		frame[26] = 10;                                 /* listen interval */
		at = frame + 28;
		*at++ = 0;
		*at++ = wf_target.ssid_length;
		memcpy(at, wf_target.ssid, wf_target.ssid_length);
		at += wf_target.ssid_length;
		for (uint8_t id = 1; id != 0; id = id == 1 ? 50 : 0) {
			if ((e = wf_element(wf_target.elements, wf_target.elements_length, id)) != NULL) {
				memcpy(at, e, 2 + e[1]);
				at += 2 + e[1];
			}
		}
		if (protected) {
			memcpy(at, wf_rsn, 22);
			at += 22;
		}
		say("connsys: join: ASSOCIATION REQUEST (%u bytes), try %u\n", (unsigned)(at - frame), tries + 1);
		if (!wf_tx_management(frame, (uint32_t)(at - frame))) {
			return EIO;
		}
		if (wf_wait_frame(1, 500, &length)) {
			break;
		}
		if (tries == 2) {
			say("connsys: join: NO ASSOCIATION ANSWER after 3 tries\n");
			(void)wf_channel(false);
			return ETIMEDOUT;
		}
	}
	status = length >= 30 ? (unsigned)(wf_mailbox[26] | wf_mailbox[27] << 8) : 0xffff;
	wf_aid = length >= 30 ? (uint16_t)((wf_mailbox[28] | wf_mailbox[29] << 8) & 0x3fff) : 0;
	say("connsys: join: THE ACCESS POINT ANSWERS the association: status %u%s, association id %u\n", status,
	    status == 0 ? " (ASSOCIATED)" : "", wf_aid);
	if (status != 0) {
		(void)wf_channel(false);
		return status == 1 ? ECONNREFUSED : EAUTH;
	}
	(void)wf_sta_record_send(2);
	(void)wf_bss_info_send(true);
	(void)wf_channel(false);

	if (protected) {
		for (unsigned waited = 0; waited < 6000 && wf_handshake != LX_WPA_KEYS && wf_handshake != LX_WPA_BAD &&
		    !wf_lost; waited += 5) {
			wf_pump();
			delay(5000);
		}
		if (wf_handshake != LX_WPA_KEYS) {
			say("connsys: join: THE HANDSHAKE DID NOT END: %s\n", wf_handshake == LX_WPA_BAD ? "a message was not good" :
			    wf_handshake == LX_WPA_ANSWER ? "our message 2 was not answered (a wrong passphrase gives this)" :
			    wf_lost ? "the access point sent us away" : "the access point did not begin it (no EAPOL frame came)");
			(void)wf_bss_info_send(false);
			return EAUTH;
		}
		delay(20000);                                   /* message 4 out before the keys are used */
		wf_add_key(true);
		wf_add_key(false);
		wf_keys = true;
	}
	wf_lost = false;
	wf_joined = true;
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	say("connsys: join: JOINED (%llu ms): en0's link is up\n", ns / 1000000);
	hakios_net_link_state(true);
	return 0;
}

static int
wf_sta_join(const struct hakios_sta_join *what)
{
	int error;

	say("connsys: join: asked (a name of %u bytes, %s, a %s)%s\n", what->ssid_length, what->security ==
	    HAKIOS_STA_OPEN ? "open" : "WPA2", what->passphrase_length != 0 ? "passphrase" : "key or none", wf_on ? "" :
	    ": NOT TAKEN, the radio is off");
	if (!wf_on) {
		return ENETDOWN;
	}
	lck_mtx_lock(&wf_lock);
	if (wf_joined) {
		wf_joined = false;
		hakios_net_link_state(false);
	}
	error = wf_join_locked(what);
	wf_last_error = error;
	lck_mtx_unlock(&wf_lock);
	return error;
}

static int
wf_sta_leave(void)
{
	uint8_t frame[26] = { 0 };

	lck_mtx_lock(&wf_lock);
	if (wf_joined) {
		frame[0] = 0xc0;
		memcpy(frame + 4, wf_target.bssid, 6);
		memcpy(frame + 10, wf_address, 6);
		memcpy(frame + 16, wf_target.bssid, 6);
		frame[24] = 3;                                  /* leaving */
		(void)wf_tx_management(frame, sizeof(frame));
		wf_joined = false;
		wf_keys = false;
		hakios_net_link_state(false);
		(void)wf_bss_info_send(false);
		say("connsys: the network was left (asked by iOS): %u frames in, %u out\n", wf_data_in, wf_data_out);
	}
	lck_mtx_unlock(&wf_lock);
	return 0;
}

static void
wf_sta_state(struct hakios_sta_state *state)
{
	bzero(state, sizeof(*state));
	state->phase = !wf_on ? HAKIOS_STA_OFF : wf_joined ? HAKIOS_STA_JOINED : wf_scanning ? HAKIOS_STA_SCANNING :
	    HAKIOS_STA_IDLE;
	state->last_error = wf_last_error;
	if (wf_joined) {
		memcpy(state->bss.bssid, wf_target.bssid, 6);
		memcpy(state->bss.ssid, wf_target.ssid, wf_target.ssid_length);
		state->bss.ssid_length = wf_target.ssid_length;
		state->bss.frequency = (uint16_t)(2407 + 5 * wf_target.channel);
		state->bss.rssi = wf_target.rssi;
		state->bss.beacon_interval = wf_target.interval;
		state->bss.capability = wf_target.capability;
		state->bss.elements_length = wf_target.elements_length;
		memcpy(state->bss.elements, wf_target.elements, wf_target.elements_length);
	}
}

static unsigned
wf_sta_channels(struct hakios_sta_channel *channels, unsigned most)
{
	unsigned count = 0;

	for (unsigned c = 1; c <= 13 && count < most; c++) {
		channels[count].frequency = (uint16_t)(2407 + 5 * c);
		channels[count].flags = 0;
		count++;
	}
	return count;
}

static struct hakios_sta_ops wf_sta_ops = {
	.power = wf_sta_power,
	.scan = wf_sta_scan,
	.heard = wf_sta_heard,
	.join = wf_sta_join,
	.leave = wf_sta_leave,
	.state = wf_sta_state,
	.channels = wf_sta_channels,
};

static void
connsys_wifi_station(void)
{
	if (!wf_station_ready) {
		say("connsys: step 11: the station was not set up (step 10): iOS is not given the radio\n");
		return;
	}
	memcpy(wf_sta_ops.address, wf_address, 6);
	hakios_sta_attach(&wf_sta_ops);
	say("connsys: step 11: THE RADIO IS GIVEN TO iOS: scans and joins come here now\n");
	{
		/*
		 * The network of fw/network in the small image (userland/build.sh puts fw-wifi/network there: the name on the
		 * first line, the passphrase on the second), joined at once without Settings -- as the other ports do
		 * (hakios.wifi.c, join_given). Runs of 6 November: wifid never asked for the join (no ASSOCIATE), so the
		 * radio's own join is tried this way while that is found. wifi_file=0 leaves it to Settings.
		 */
		static struct hakios_sta_join what;
		unsigned name_length = sizeof(what.ssid), passphrase_length = sizeof(what.passphrase) - 1;
		uint32_t given = 1;
		int error;

		if (PE_parse_boot_argn("wifi_file", &given, sizeof(given)) && given == 0) {
			say("connsys: step 11: wifi_file=0: no network joined from the file, the radio waits for Settings\n");
			return;
		}
		bzero(&what, sizeof(what));
		if (!hakios_wifi_network(what.ssid, &name_length, what.passphrase, &passphrase_length)) {
			say("connsys: step 11: no network in fw/network of the small image (or not a name and a passphrase of 8 to "
			    "63): the radio waits for Settings\n");
			bzero(&what, sizeof(what));
			return;
		}
		what.ssid_length = (uint8_t)name_length;
		what.passphrase_length = (uint8_t)passphrase_length;
		what.security = HAKIOS_STA_WPA2_PSK;
		error = hakios_sta_ask_join_standing(&what);
		bzero(&what, sizeof(what));
		say("connsys: step 11: THE NETWORK OF fw/network (a name of %u bytes, a passphrase of %u) is to be joined now%s%d\n",
		    name_length, passphrase_length, error == 0 ? ": asked, " : ": NOT ASKED, error ", error);
	}
}

/*
 * en0 on this radio, made when the kernel starts (step 11). No frames pass yet: whatever is sent is dropped, and the
 * link is down until a network is joined.
 */
static bool
wf_link_transmit(mbuf_t packet, size_t length)
{
	static uint8_t frame[HAKIOS_NET_FRAME_MAX];
	bool sent;

	if (!wf_joined || length < 14 || length > sizeof(frame) || mbuf_copydata(packet, 0, length, frame) != 0) {
		return false;
	}
	lck_mtx_lock(&wf_lock);
	sent = wf_joined && wf_tx_ethernet(frame, (uint32_t)length, wf_keys);
	lck_mtx_unlock(&wf_lock);
	if (sent && wf_tx_said < 10) {
		wf_tx_said++;
		say("connsys: en0 sent a frame of %u bytes, type %02x%02x\n", (unsigned)length, frame[12], frame[13]);
	}
	wf_data_out += sent;
	return sent;
}

/* the rings looked at for en0 (frames are handed on from wf_rx_ethernet); not while the join has them */
static unsigned
wf_link_poll(void)
{
	unsigned before = wf_data_in;

	if (!wf_station_ready || !wf_joined || !lck_mtx_try_lock(&wf_lock)) {
		return 0;
	}
	wf_pump();
	lck_mtx_unlock(&wf_lock);
	if (wf_lost && wf_joined) {
		wf_joined = false;
		wf_keys = false;
		hakios_net_link_state(false);
		hakios_sta_lost(ECONNRESET);
	}
	return wf_data_in - before;
}

static struct hakios_net_link wf_link = {
	.name = "the phone's radio (MT6789 CONNSYS)",
	.wireless = true,
	.transmit = wf_link_transmit,
	.poll = wf_link_poll,
};

static uint32_t wifi_steps;

static void
connsys_wifi(void)
{
	static const char name[] = "WIFI_RAM_CODE_soc2_2_1d_1.bin";
	const uint8_t *image;
	uint64_t size = 0;
	uint8_t regions, sequence = 0;
	uint32_t ram_entry = 0, offset = 0, sync;
	char version[11] = "", date[16] = "";

	say("connsys: step 8: Wi-Fi: the bus window, driver own, the WFDMA, the RAM code (gen4m's way)\n");
	wf = ml_io_map(WIFI_PHYS, 0x8000);
	wf_sync = ml_io_map(WF_SW_SYNC0_PHYS & ~0xfffUL, 0x1000) + (WF_SW_SYNC0_PHYS & 0xfffUL);
	wf_dma = ml_io_map_unmappable(WF_DMA_PHYS, WF_DMA_SIZE, VM_WIMG_WCOMB);
	if (!wf_driver_own()) {
		say("connsys: step 8: driver own not given (LPCTL %#x): stopping\n", wf_rd(WF_LPCTL));
		return;
	}
	say("connsys: step 8: driver own (LPCTL %#x); SW_SYNC0 %#x, WFDMA GLO_CFG %#x, INT_STA %#x\n", wf_rd(WF_LPCTL),
	    *(volatile uint32_t *)wf_sync, wf_rd(WF_GLO_CFG), wf_rd(WF_INT_STA));
	wf_wfdma_init();
	say("connsys: step 8: WFDMA on: GLO_CFG %#x, TX ring 3 base %#x count %u, RX ring 1 base %#x count %u CPU %u DMA %u\n",
	    wf_rd(WF_GLO_CFG), wf_rd(WF_TX_RING(WF_FWDL_RING, 0)), wf_rd(WF_TX_RING(WF_FWDL_RING, 4)),
	    wf_rd(WF_RX_RING(WF_EVENT_RING, 0)), wf_rd(WF_RX_RING(WF_EVENT_RING, 4)), wf_rd(WF_RX_RING(WF_EVENT_RING, 8)),
	    wf_rd(WF_RX_RING(WF_EVENT_RING, 0xc)));

	image = hakios_image_file("fw", name, &size, NULL);
	if (image == NULL || size < 36) {
		say("connsys: step 8: fw/%s is not in the image (userland/build.sh, from ../fw-emerald): stopping\n", name);
		return;
	}
	regions = image[size - 36 + 2];
	memcpy(version, image + size - 36 + 7, 10);
	memcpy(date, image + size - 36 + 17, 15);
	say("connsys: step 8: %s, %llu bytes: chip %u, E%u, %u region(s), RAM version %s, built %s\n", name, size,
	    image[size - 36], image[size - 36 + 1] + 1, regions, version, date);
	if (regions == 0 || regions > 8 || size < 36 + regions * 40u) {
		say("connsys: step 8: the tailer makes no sense: stopping\n");
		return;
	}
	for (unsigned r = 0; r < regions; r++) {
		const uint8_t *tailer = image + size - 36 - (regions - r) * 40u;
		uint32_t address, length, mode = 1u << 31;      /* DOWNLOAD_CONFIG_ACK_OPTION */
		uint8_t feature = tailer[24];
		struct {
			uint32_t address, length, mode;
		} config;

		memcpy(&address, tailer + 16, 4);
		memcpy(&length, tailer + 20, 4);
		if (feature & 1) {                              /* FW_FEATURE_SET_ENCRY */
			mode |= (1u << 3) | (feature & 6u) | 1u;    /* reset option, key index, encryption */
			if (feature & (1u << 4)) {
				mode |= 1u << 6;                        /* scramble */
			}
		}
		if ((feature & (1u << 5)) && ram_entry == 0) {
			ram_entry = address;                        /* DOWNLOAD_CONFIG_VALID_RAM_ENTRY */
		}
		say("connsys: step 8: region %u: %u bytes for %#x, feature %#x, data mode %#x%s\n", r, length, address, feature,
		    mode, (feature & (1u << 6)) ? " (not downloaded)" : (feature & (1u << 7)) ? " (EMI)" : "");
		if (offset + length > size) {
			say("connsys: step 8: region %u goes past the file: stopping\n", r);
			return;
		}
		if (feature & (1u << 6)) {                      /* FW_FEATURE_NOT_DOWNLOAD */
			offset += length;
			continue;
		}
		if (feature & (1u << 7)) {                      /* DOWNLOAD_CONFIG_EMI: into CONNSYS's EMI, by the low 24 bits */
			uint32_t at = address & 0xffffff;

			if (connsys_emi == 0 || at < 0x2e0000 || at + length > CONSYS_EMI_SIZE) {
				say("connsys: step 8: region %u's EMI place %#x would overwrite the firmware there or leave the EMI: "
				    "stopping\n", r, at);
				return;
			}
			memcpy((void *)(connsys_emi + at), image + offset, length);
			__asm__ volatile ("dsb sy" ::: "memory");
			offset += length;
			continue;
		}
		config.address = address;
		config.length = length;
		config.mode = mode;
		if (!wf_init_packet(1, &config, sizeof(config), &sequence)) {   /* INIT_CMD_ID_DOWNLOAD_CONFIG */
			say("connsys: step 8: region %u: the configuration was not taken by the DMA (TX ring 3 CPU %u DMA %u)\n", r,
			    wf_rd(WF_TX_RING(WF_FWDL_RING, 8)), wf_rd(WF_TX_RING(WF_FWDL_RING, 0xc)));
			return;
		}
		if (!wf_result("download configuration", sequence, 1000)) {
			return;
		}
		for (uint32_t at = 0; at < length; at += 2048) {
			uint32_t piece = length - at < 2048 ? length - at : 2048;

			if (!wf_init_packet(0, image + offset + at, piece, NULL)) {
				say("connsys: step 8: region %u: piece at %u not taken by the DMA (TX ring 3 CPU %u DMA %u)\n", r, at,
				    wf_rd(WF_TX_RING(WF_FWDL_RING, 8)), wf_rd(WF_TX_RING(WF_FWDL_RING, 0xc)));
				return;
			}
		}
		say("connsys: step 8: region %u in: %u pieces\n", r, (length + 2047) / 2048);
		offset += length;
	}
	{
		struct {
			uint32_t override, address;
		} start = { ram_entry != 0 ? 1u : 0u, ram_entry };

		if (!wf_init_packet(2, &start, sizeof(start), &sequence) ||     /* INIT_CMD_ID_WIFI_START */
		    !wf_result("Wi-Fi start", sequence, 2000)) {
			say("connsys: step 8: the Wi-Fi start was not answered as gen4m expects\n");
			return;
		}
	}
	for (unsigned i = 0; i < 200; i++) {
		sync = *(volatile uint32_t *)wf_sync;
		if ((sync & 6u) == 6u) {
			say("connsys: step 8: THE WI-FI FIRMWARE RUNS: ready bits set (SW_SYNC0 %#x) after %u ms\n", sync, i * 10);
			wf_wr(WF_GLO_CFG, wf_rd(WF_GLO_CFG) & ~(1u << 9));          /* download mode off */
			if (wifi_steps >= 9 && connsys_wifi_commands() && wifi_steps >= 10) {
				connsys_wifi_scan();
				if (wifi_steps >= 11) {
					connsys_wifi_station();
				}
			}
			return;
		}
		delay(10000);
	}
	say("connsys: step 8: Wi-Fi started, but its ready bits did not come in 2 s (SW_SYNC0 %#x)\n", *(volatile uint32_t *)wf_sync);
}

/*
 * What CONNSYS's CPU is doing, and what its firmware wrote into the core-dump area (zeroed in step 3): the words
 * written, by offset, and any text in its first 64 KB (an assert's file, line and reason are text). Run of 31
 * October 12:28: step 6 unanswered, the PC fixed at 0x21f66 three looks running, 9 words of the area written.
 */
static void
connsys_dump_state(const char *why)
{
	vm_offset_t mcu = ml_io_map(CONN_MCU_CONFIG_PHYS, 0x1000), hif_on = ml_io_map(CONN_HIF_ON_PHYS, 0x1000);
	vm_offset_t area = connsys_emi + CONSYS_EMI_COREDUMP;
	char line[400], text[80];
	size_t used = 0;
	unsigned nonzero = 0, said = 0, run = 0, texts = 0;

	say("connsys: %s: COM_REG0 %#x, CPU PC %#x %#x %#x, BTIF LSR %#x\n", why, *(volatile uint32_t *)(mcu + MCU_COM_REG0),
	    *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR), *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR),
	    *(volatile uint32_t *)(hif_on + HIF_ON_CPUPCR), btif_rd(BTIF_LSR));
	/* the AP side of BTIF, all of it but the data register (to set beside a good boot's: connsys_btif_listen) */
	if (btif_use_dma && btif_dma != 0) {
		volatile uint32_t *r = (volatile uint32_t *)btif_dma;

		say("connsys: BTIF's AP DMA: EN %#x, INT_FLAG %#x, WPT %#x, RPT %#x, valid %u, held %u, left %u, flush %#x\n",
		    r[VFF_EN / 4], r[VFF_INT_FLAG / 4], r[VFF_WPT / 4], r[VFF_RPT / 4], r[VFF_VALID_SIZE / 4],
		    r[VFF_INT_BUF_SIZE / 4], r[VFF_LEFT_SIZE / 4], r[VFF_FLUSH / 4]);
	}
	used = (size_t)snprintf(line, sizeof(line), "connsys: BTIF 0x04..0x7c:");
	for (uint32_t r = 0x04; r <= 0x7c && used < sizeof(line) - 12; r += 4) {
		used += (size_t)snprintf(line + used, sizeof(line) - used, " %x", btif_rd(r));
	}
	say("%s\n", line);
	used = 0;
	if (connsys_emi == 0) {
		return;
	}
	line[0] = 0;
	for (unsigned i = 0; i < 0x10000; i += 4) {
		uint32_t w = *(volatile uint32_t *)(area + i);

		if (w == 0) {
			continue;
		}
		nonzero++;
		if (said < 24) {
			said++;
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %x:%08x", i, w);
			if (said % 8 == 0) {
				say("connsys: core-dump words:%s\n", line);
				used = 0;
				line[0] = 0;
			}
		}
	}
	if (used != 0) {
		say("connsys: core-dump words:%s\n", line);
	}
	/* the text in it, each run of 6 or more printable bytes, the first 12 */
	for (unsigned i = 0; i <= 0x10000 && texts < 12; i++) {
		uint8_t c = i < 0x10000 ? *(volatile uint8_t *)(area + i) : 0;

		if (c >= 0x20 && c < 0x7f && run < sizeof(text) - 1) {
			text[run++] = (char)c;
			continue;
		}
		if (run >= 6) {
			text[run] = 0;
			say("connsys: core-dump text at %#x: \"%s\"\n", i - run, text);
			texts++;
		}
		run = 0;
	}
	say("connsys: core-dump area: %u nonzero word(s) in its first 64 KB, %u text(s)\n", nonzero, texts);
}

static bool
connsys_wmt(uint32_t steps)
{
	/* wmt_core_hw_check: WMT_SET_REG_CMD, op 2 (read), 0x80000008 */
	static const uint8_t chip_id[] = {
		0x01, 0x08, 0x10, 0x00, 0x02, 0x01, 0x00, 0x01, 0x08, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff,
	};
	static const uint8_t chip_id_read[] = { 0x02, 0x08, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x01, 0x08, 0x00, 0x00, 0x80 };
	/* wmt_ic_soc.c: WMT_QUERY_STP_CMD / _EVT_DEFAULT, WMT_SET_STP_CMD / _EVT, WMT_QUERY_STP_EVT */
	static const uint8_t query[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
	static const uint8_t query_default[] = { 0x02, 0x04, 0x06, 0x00, 0x00, 0x04, 0x11, 0x00, 0x00, 0x00 };
	static const uint8_t set[] = { 0x01, 0x04, 0x05, 0x00, 0x03, 0xDB, 0x0E, 0x68, 0x01 };
	static const uint8_t set_done[] = { 0x02, 0x04, 0x02, 0x00, 0x00, 0x03 };
	static const uint8_t query_full[] = { 0x02, 0x04, 0x06, 0x00, 0x00, 0x04, 0xDB, 0x0E, 0x68, 0x01 };

	stp_full = false;
	stp_seq = 0;
	stp_wait_ms = 2000;
	wmt_step = 5;
	wmt_first_done = false;
	/*
	 * BTIF brought up only now, CONNSYS powered and its ROM in its idle loop -- Android's btif_open comes after
	 * CONSYS-HW-PWR-ON. The Infinix Hot 20's port (MT6768, oosexgang/hackios-xnu-kernel branch mtk,
	 * redwood_connsys.c) found it so: with BTIF up before the power-on, its line was there while the ROM started,
	 * and the first command after was lost (its runs 357-372, all but three). Ours brought it up before the
	 * power-on until 6 November, and lost the first command about one boot in two (runs of 31 October).
	 */
	connsys_btif_init();
	connsys_btif_listen();
	if (!wmt_command("WMT read 0x80000008", chip_id, sizeof(chip_id), chip_id_read, sizeof(chip_id_read))) {
		connsys_dump_state("step 5 not answered");
		return false;
	}
	if (steps < 6) {
		return true;
	}
	wmt_step = 6;
	if (!wmt_command("STP defaults", query, sizeof(query), query_default, sizeof(query_default)) ||
	    !wmt_command("STP set", set, sizeof(set), set_done, sizeof(set_done))) {
		connsys_dump_state("step 6 not answered");
		return false;
	}
	stp_full = true;
	stp_seq = 0;
	stp_ack = 7;            /* (stp_core.c: txseq 0, txack 7, expected_rxseq 0) */
	stp_expected = 0;
	delay(10000);
	if (!wmt_command("full mode, STP asked again", query, sizeof(query), query_full, sizeof(query_full))) {
		return false;
	}
	say("connsys: step 6: STP in its full mode, as on Android: the WMT channel works\n");
	if (steps >= 7) {
		connsys_wmt_init();
		connsys_wmt_up = true;
		if (steps >= 8 && wmt_last_length >= 6 && wmt_last[4] == 0x00 && wmt_last[5] == 0x01) {
			wifi_steps = steps;
			connsys_wifi();
		}
	}
	return true;
}

static void hakios_bt_run(void);

static void
connsys_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;
	vm_offset_t spm;
	uint32_t pwr, pwr2, con;

	say("connsys: step 1: its supplies (PMIC) and its power domain (SPM %#lx)\n", SPM_PHYS);
	for (unsigned i = 0; i < sizeof(supplies) / sizeof(supplies[0]); i++) {
		uint16_t value = 0;

		if (hakios_mtk_pmic_read(supplies[i].enable, &value)) {
			say("connsys: %s %s (%#x = %#x)\n", supplies[i].name, (value & 1) ? "on" : "off", supplies[i].enable,
			    value);
		} else {
			say("connsys: %s: the PMIC could not be read\n", supplies[i].name);
		}
	}
	{
		/*
		 * The PMIC's clock buffers (DCXO, MT6366: XO_WCN is the 26 MHz CONNSYS runs on with co-clock 1), read only:
		 * runs of 31 October 17:11-17:35 had CONNSYS stuck in its own start (PC 0x21f66, "cos_initialize_phase2"
		 * in its core-dump area) in every power-on of some boots and in none of others -- the PMIC is not reset by
		 * a reboot, so what the last system left there is a suspect. Said for a good boot and a bad one to compare.
		 */
		char line[300];
		size_t used = (size_t)snprintf(line, sizeof(line), "connsys: PMIC DCXO 0x788..0x7c6:");

		for (uint32_t a = 0x788; a <= 0x7c6; a += 2) {
			used += (size_t)snprintf(line + used, sizeof(line) - used, " %04x", pmic_value(a));
		}
		say("%s\n", line);
	}
	spm = ml_io_map(SPM_PHYS, 0x1000);
	pwr = *(volatile uint32_t *)(spm + SPM_PWR_STATUS);
	pwr2 = *(volatile uint32_t *)(spm + SPM_PWR_STATUS_2ND);
	con = *(volatile uint32_t *)(spm + SPM_CONN_PWR_CON);
	say("connsys: CONN power %s / %s (PWR_STATUS %#x, 2ND %#x); CONN_PWR_CON %#x: rst_b %u, iso %u, on %u, "
	    "on_s %u, clk_dis %u\n", (pwr & CONN_STA) ? "on" : "off", (pwr2 & CONN_STA) ? "on" : "off", pwr, pwr2, con,
	    con & 1, (con >> 1) & 1, (con >> 2) & 1, (con >> 3) & 1, (con >> 4) & 1);
	if (steps < 2) {
		say("connsys: stopping after step 1 (connsys=%u): the power-on is connsys=2\n", steps);
		thread_terminate(current_thread());
	}
	PE_parse_boot_argn("connsys_coclock", &coclock, sizeof(coclock));
	if (!connsys_power_on(spm)) {
		say("connsys: stopping: the power-on did not end as it should\n");
		thread_terminate(current_thread());
	}
	if (steps < 3) {
		say("connsys: stopping after step 2 (connsys=%u): the CPU is let go with connsys=3\n", steps);
		thread_terminate(current_thread());
	}
	/*
	 * (No second attempt with CONNSYS's CPU reset: run of 31 October 02:40 -- after the reset COM_REG0 still read
	 * 0x1d1e at the first look and the CPU's PC 0, and the read went unanswered as before: a CPU reset is not the
	 * power-off and -on WMT does. That one is for later.)
	 */
	/*
	 * About one boot in two the firmware stops answering in step 5 or 6 (its PC fixed at 0x21f66; runs of 31
	 * October 12:28 and 16:50), and a CPU reset alone does not bring it back (02:40). What Android does when its WMT
	 * channel fails is the whole power-off and -on: done here, up to CONNSYS_POWER_ONS times in all. Runs of 6
	 * November: of four boots, one came up at the first power-on, one at the second, one at the first again, and one
	 * failed all three -- each power-on a draw of its own, so more of them (each costs about 8 s when it fails).
	 */
	for (unsigned attempt = 1; ; attempt++) {
		bool started = connsys_start_cpu(spm, steps);

		if (!started || steps < 5 || connsys_wmt(steps)) {
			break;
		}
		if (attempt == CONNSYS_POWER_ONS) {
			say("connsys: THE FIRMWARE DID NOT ANSWER IN %u POWER-ONS: Wi-Fi is not there in this run\n",
			    CONNSYS_POWER_ONS);
			break;
		}
		say("connsys: POWER-ON %u OF %u FAILED: CONNSYS turned off and on again\n", attempt, CONNSYS_POWER_ONS);
		connsys_power_off();
		delay(500000);
		btif_woken = false;
		/* (the XO ack unmasked and co-clock 0 in a power-on done again, run of 31 October 17:45: no change) */
		if (!connsys_power_on(spm)) {
			say("connsys: stopping: the power-on did not end as it should\n");
			break;
		}
	}
	{
		/*
		 * Bluetooth (boot-arg connsys_bt=1; hakios.bt.c), once WMT's power-on is done: its function on and its controller
		 * given to bluetoothd. It is on the same STP channel as WMT, so it is this thread that does it, Wi-Fi's own part
		 * being done (the WFDMA is not STP's): if Bluetooth comes up, this thread is its bridge from then on.
		 */
		uint32_t bt = 0;

		if (PE_parse_boot_argn("connsys_bt", &bt, sizeof(bt)) && bt != 0) {
			if (connsys_wmt_up) {
				hakios_bt_run();
			} else {
				say("connsys: connsys_bt=%u, but WMT's power-on was not done (connsys=7 at least): no Bluetooth\n", bt);
			}
		}
	}
	say("connsys: stopping (connsys=%u)\n", steps);
	thread_terminate(current_thread());
}

/*
 * Boot-arg usbprobe=1: how the bootloader left the USB block -- the first step toward a USB link like the
 * POCO's (xl). A MediaTek MUSB ("mt6789-usb20", 0x11200000) behind a T-PHY v2 (0x11f40000, U2 bank
 * +0x300). Reads only, and the controller's own registers only when its clock gate (infracfg_ao 0x10001000
 * + 0xAC, bit 1) says it runs. (In the loader this was a synchronous exception at its start: UEFI's page
 * tables on emerald do not map these blocks. The kernel maps what it reads.)
 */
static void
usb_probe(void)
{
	vm_offset_t infra = ml_io_map(0x10001000, 0x1000), top = ml_io_map(0x10000000, 0x1000);
	vm_offset_t apmixed = ml_io_map(0x1000C000, 0x1000), phy = ml_io_map(0x11f40000, 0x1000), musb;
	uint32_t gates = *(volatile uint32_t *)(infra + 0xAC), cfg9 = *(volatile uint32_t *)(top + 0xA0);

	say("usb: infra gates %#x (ssusb %s), CLK_CFG_9 %#x (usb_sel %u, off %u), USBPLL con0 %#x con2 %#x\n", gates,
	    (gates & 2) ? "gated" : "running", cfg9, (cfg9 >> 24) & 3, (cfg9 >> 31) & 1,
	    *(volatile uint32_t *)(apmixed + 0x3C4), *(volatile uint32_t *)(apmixed + 0x3CC));
	say("usb: phy U2PHYDTM0 %#x, U2PHYDTM1 %#x\n", *(volatile uint32_t *)(phy + 0x300 + 0x068),
	    *(volatile uint32_t *)(phy + 0x300 + 0x06C));
	if (gates & 2) {
		say("usb: controller clock off: its registers left unread\n");
		return;
	}
	musb = ml_io_map(0x11200000, 0x1000);
	say("usb: musb FADDR %#x POWER %#x DEVCTL %#x INTRUSBE %#x TESTMODE %#x\n", *(volatile uint8_t *)(musb + 0x00),
	    *(volatile uint8_t *)(musb + 0x01), *(volatile uint8_t *)(musb + 0x60), *(volatile uint8_t *)(musb + 0x0B),
	    *(volatile uint8_t *)(musb + 0x0F));
}

static void
usb_thread(__unused void *parameter, __unused wait_result_t result)
{
	usb_probe();
	thread_terminate(current_thread());
}

/* CONNSYS off, as Android turns it off (mtk_wcn_consys_hw_reg_ctrl(0)): see hakios_connsys_leave below */
static void
connsys_power_off(void)
{
	vm_offset_t infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000), spm = ml_io_map(SPM_PHYS, 0x1000);
	vm_offset_t hif_on = ml_io_map(CONN_HIF_ON_PHYS, 0x1000), gpio = ml_io_map(GPIO_PHYS, 0x1000);
	vm_offset_t pccif = ml_io_map(0x1024c000UL, 0x1000), con = spm + SPM_CONN_PWR_CON;
	bool on[4];

	if (wf != 0) {
		wf_wr(WF_GLO_CFG, wf_rd(WF_GLO_CFG) & ~(GLO_TX_DMA_EN | GLO_RX_DMA_EN));     /* the WFDMA stopped */
		delay(1000);
	}
	clear_bits(hif_on + HIF_ON_CFG_RSV, 1u << 7);
	*(volatile uint32_t *)(infra + 0x2a0) = 1u << 13;
	on[0] = bit_poll(infra + PROTECTEN_STA1, 13, 1, 10, 1000);
	*(volatile uint32_t *)(infra + 0x2a0) = 1u << 18;
	on[1] = bit_poll(infra + PROTECTEN_STA1, 18, 1, 100, 1000);
	*(volatile uint32_t *)(infra + 0x2a0) = 1u << 14;
	on[2] = bit_poll(infra + PROTECTEN_STA1, 14, 1, 100, 1000);
	*(volatile uint32_t *)(infra + 0x2a8) = 1u << 10;
	on[3] = bit_poll(infra + PROTECTEN_STA1_1, 10, 1, 10, 1000);
	*(volatile uint32_t *)(infra + CON_STA_REG) = 0;
	set_bits(con, 1u << 1);                         /* isolation */
	clear_bits(con, 1u << 0);                       /* conn_pwr_rst_b 0 */
	set_bits(con, 1u << 4);                         /* conn_clk_dis 1 */
	delay(1);
	clear_bits(con, 1u << 2);                       /* power off */
	clear_bits(con, 1u << 3);                       /* ... its second half */
	delay(100);
	*(volatile uint32_t *)(pccif + 0x14) = 0xff;    /* INFRASYS_COMMON_AP2MD_PCCIF4_AP_PCCIF_ACK */
	*(volatile uint32_t *)(infra + 0xc0) = 1u << IFR3_CCIF4_AP;    /* the ccif clock gated (CG 3 SET) */
	pmic_write(VCN33_EN_0, 0);
	pmic_write(VCN33_HW0_OP_CFG, 0);
	pmic_write(VCN28_OP_EN_CLR, 1);
	pmic_write(VCN28_HW0_OP_CFG, 0);
	pmic_write(VCN28_EN, 0);
	write_mask(gpio + GPIO_MODE22, 0, 0x77777770);
	write_mask(gpio + GPIO_MODE23, 0, 0x77);
	delay(300);
	pmic_write(VCN18_EN, 0);
	say("connsys: CONNSYS off: bus protections %s %s %s %s, CONN_PWR_CON %#x, PWR_STATUS %#x; VCN18 %#x VCN28 %#x "
	    "VCN33 %#x\n", on[0] ? "on" : "NOT ON", on[1] ? "on" : "NOT ON", on[2] ? "on" : "NOT ON",
	    on[3] ? "on" : "NOT ON", *(volatile uint32_t *)con, *(volatile uint32_t *)(spm + SPM_PWR_STATUS),
	    pmic_value(VCN18_EN), pmic_value(VCN28_EN), pmic_value(VCN33_EN_0));
}

/*
 * Leaving: CONNSYS turned off as Android turns it off (mtk_wcn_consys_hw_reg_ctrl(0) on mt6789), then the phone
 * reset -- called by the buttons when power and volume down are held together (bsd/dev/hakios.buttons.c), which is
 * how a run is ended here. Run of 31 October 11:37: Android, started after a run that ended with the PMIC's own
 * long-press reset, never got its CONNSYS driver going (wmt_loader: "Can't open device node(/dev/wmtdetect)", 550
 * times; vendor.connsys.driver.ready "no") and its start never ended. Android leaves CONNSYS off when it shuts
 * down (every run here began with "CONN power off"); this leaves it the same way.
 *
 * The order is Android's: CONNSYS's CPU into reset (host side), the four bus protections on (AHB TX, AXI TX, AXI RX,
 * AHB RX: SET 0x2a0 / 0x2a8, each awaited), CON_STA_REG 0, the domain off (isolation, reset, bus clock off, power
 * and its second half off), the PCCIF4 acks cleared, the ccif clock gated, the supplies off (VCN33, VCN28, the A-die
 * interface pins back to GPIO mode, VCN18). Mali is left as it is: Android's own GPU driver starts from any state.
 */
static volatile bool connsys_leaving;

void
hakios_connsys_leave(void)
{
	vm_offset_t rgu;

	if (connsys_leaving) {
		return;
	}
	connsys_leaving = true;
	wf_on = false;                                  /* (no more scans asked of it) */
	rgu = ml_io_map(TOP_RGU_PHYS, 0x100);

	if (connsys_powered) {
		say("connsys: LEAVING (power and volume down held): CONNSYS turned off as Android does it, then the reset\n");
		connsys_power_off();
	} else {
		say("connsys: LEAVING (power and volume down held): CONNSYS was not turned on, the reset alone\n");
	}
	delay(400000);                                  /* (for the loader to copy the lines above into the log) */
	/*
	 * The reset as Android's own reboot asks for it: PSCI SYSTEM_RESET to the secure firmware, which writes the
	 * watchdog's reason registers as a reboot should. Run of 31 October 12:02: TOPRGU's WDT_SWRST alone was seen
	 * by the bootloader as a watchdog reset (a splash screen without the unlocked notice, then a second reset).
	 * The watchdog only if PSCI comes back.
	 */
	{
		register uint64_t x0 __asm__("x0") = 0x84000009;        /* PSCI_SYSTEM_RESET */

		__asm__ volatile ("smc #0" : "+r" (x0) :: "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12",
		    "x13", "x14", "x15", "x16", "x17", "memory");
	}
	delay(1000000);
	*(volatile uint32_t *)(rgu + 0x14) = 0x1209;    /* TOPRGU WDT_SWRST (mtk_wdt_restart) */
	delay(2000000);
	say("connsys: the reset did not come: the PMIC's own long press will do it\n");
}

void
hakios_connsys_init(void)
{
	uint32_t steps = 0, probe = 0;
	thread_t thread;

	if (PE_parse_boot_argn("usbprobe", &probe, sizeof(probe)) && probe != 0 &&
	    kernel_thread_start(usb_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
	if (!PE_parse_boot_argn("connsys", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	if (steps >= 11) {
		/* en0 now: iOS's Wi-Fi side looks for it once, as soon as it runs, seconds before the radio is up */
		wf_make_address();
		memcpy(wf_link.address, wf_address, 6);
		if (!hakios_net_attach(&wf_link)) {
			printf("connsys: en0 has a link already: the radio is not given to iOS\n");
		}
	}
	if (kernel_thread_start(connsys_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* Bluetooth (connsys_bt=1): built here, with this file's STP */
#include "hakios.bt.c"

/* the arithmetic of WPA2 (wifi/lx/src/lx_wpa.c, copied beside this file by devices/emerald/build.sh) */
#ifndef _KERNEL
#define _KERNEL 1
#endif
#include "lx_wpa.c"
