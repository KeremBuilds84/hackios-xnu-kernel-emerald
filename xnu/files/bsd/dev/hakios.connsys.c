/*
 * Wi-Fi and Bluetooth of the Redmi Note 13 Pro 4G (emerald): MediaTek's CONNSYS inside the MT6789
 * (soc2_2, CONNAC 1.x) with an MT6631 A-die, the way Android drives it: MediaTek's WMT driver powers
 * the subsystem and loads its MCU patch, then the gen4m Wi-Fi driver loads the Wi-Fi RAM code and
 * runs the WFDMA rings. Boot-arg connsys=N performs the first N steps and stops; nothing here is
 * touched without it.
 *
 *   1  reads   what feeds CONNSYS: its supplies on the PMIC (VCN18, VCN28, VCN33 for BT and Wi-Fi) and
 *              its power domain in the SPM (PWR_STATUS bit 1, CONN_PWR_CON), as the bootloader left them
 *
 * Next (writes, not here yet), in the order of the WMT platform code for this SoC
 * (connectivity/common/common_main/platform/mt6789.c and mt6789_pos_gen.c,
 * consys_platform_spm_conn_ctrl_mt6789): the supplies on, CONN_PWR_CON bits 2 and 3 with the acks in
 * PWR_STATUS/2ND bit 1, conn_clk_dis off (bit 4), isolation off (bit 1), reset released (bit 0), the
 * AXI bus protection cleared; the chip id polled; EMI remapping for the shared memory; then the patch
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
	say("connsys: stopping after step 1 (connsys=%u): the power-on is the next step\n", steps);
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
