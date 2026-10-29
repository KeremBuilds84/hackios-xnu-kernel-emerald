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
 * Next: the A-die's pins (consys_set_if_pinmux), EMI remapping for the shared memory, the A-die id over
 * its SPI, the CPU let go (it goes to "cos_idle_loop": 0x18002600 = 0x1d1e); then the patch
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
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern bool hakios_mtk_pmic_read(uint32_t address, uint16_t *value);
extern bool hakios_mtk_pmic_write(uint32_t address, uint16_t value);
extern kern_return_t thread_terminate(thread_t thread);

static int say(const char *format, ...) __printflike(1, 2);

/* to the loader's log as well: after boot printf reaches os_log only */
static int
say(const char *format, ...)
{
	char line[300];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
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
	/* consys_hw_vcn28_ctrl(): HW0_OP_EN and SW op, HW0_OP_CFG 0; and the regulator's enable (CON0 bit 0) */
	pmic_write(VCN28_HW0_OP_EN, 3);
	pmic_write(VCN28_HW0_OP_CFG, 0);
	pmic_write(VCN28_EN, (uint16_t)(pmic_value(VCN28_EN) | 1));
	delay(150);
	for (unsigned i = 0; i < sizeof(supplies) / sizeof(supplies[0]); i++) {
		uint16_t value = pmic_value(supplies[i].enable);

		say("connsys: %s now %s (%#x = %#x)\n", supplies[i].name, (value != 0xffff && (value & 1)) ? "on" : "off",
		    supplies[i].enable, value);
	}
}

static void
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
	connsys_supplies_on();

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
		return;
	}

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
	}
}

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
	connsys_power_on(spm);
	say("connsys: stopping after step 2 (connsys=%u)\n", steps);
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
	if (kernel_thread_start(connsys_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
