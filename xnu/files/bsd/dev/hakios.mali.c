/*
 * The GPU of the Redmi Note 13 Pro 4G (emerald): a Mali-G57 MC2 (Valhall, job manager) at 0x13000000,
 * in MediaTek's "MFG" block. Boot-arg mali=N performs the first N steps and stops; nothing here is
 * touched without it. The way there is the one hakios.adreno.c took on the POCO: a step says what it is
 * about to touch, reads come before writes, and a step that does not find what it needs ends the sequence.
 *
 *   1  reads   what feeds the GPU from outside: its supply (the PMIC's VGPU buck), the power state of
 *              the four MFG domains in the SPM, the GPU clock's source (topckgen CLK_CFG_4) and MFGPLL
 *   2  reads   if the bootloader left the GPU on (it does not: MFG0..3 off, measured 2026-10-28): the
 *              Mali's ID registers. Nothing of the GPU is read while MFG0/MFG1 are off -- a read of a
 *              block without power or clock can hang the bus.
 *   3  writes  the four MFG domains on (SPM MFG0..3_PWR_CON), MFG1's bus protection released: MediaTek's
 *              __gpufreq_mtcmos_control(POWER_ON), each acknowledgement waited for, a missing one ends it
 *   4  writes  the GPU clock: BG3D ungated, mfg_pll_sel to MFGPLL (as left: about 390 MHz, VGPU 850 mV,
 *              more than that frequency needs), the MFG block's clock settings (__gpufreq_clock_control)
 *   5  reads   GPU_ID, the features and the present cores
 *
 * Then: the Mali's own power-up of L2 and shader cores, its MMU, a first job.
 * After that, the user-space side: hakios-metal's GPU-independent layers (command queue and buffers,
 * metallib) over a Mali backend in place of its Adreno PM4 one.
 *
 * Addresses: emerald's kernel, drivers/gpu/mediatek/gpufreq/v2/gpufreq_mt6789.c and
 * include/gpufreq_mt6789.h (SPM PWR_STATUS 0x16c/0x170, MFG0..3_PWR_CON 0x308..0x314), clk-mt6789.c
 * (CLK_CFG_4 0x50: mfg_ref_sel [17:16], mfg_pll_sel [18]), clk-mt6789-mfgcfg.c (BG3D gate:
 * 0x13fbf000 + 0, bit 0), mt6358-regulator.c and mfd/mt6358/registers.h (VGPU: enable 0x1508 bit 0,
 * status 0x1520 bit 0, voltage 0x1526 [6:0], 0.5 V + 6.25 mV a step); Mali registers: Linux panfrost.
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

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

#define SPM_PHYS                0x10006000UL
#define SPM_PWR_STATUS          0x16c
#define SPM_PWR_STATUS_2ND      0x170
#define SPM_MFG_PWR_CON(n)      (0x308 + 4 * (n))
#define MFG_STA(n)              (1u << (2 + (n)))       /* MFG0..3: bits 2..5 of PWR_STATUS */

#define TOPCKGEN_PHYS           0x10000000UL
#define CLK_CFG_4               0x050
#define APMIXED_PHYS            0x1000C000UL
#define MFGPLL_CON0             0x268
#define MFGPLL_CON1             0x26C

#define MFGCFG_PHYS             0x13fbf000UL
#define MFGCFG_CG_CON           0x000                   /* bit 0: BG3D gated */
#define MFG_ASYNC_CON           0x020
#define MFG_GLOBAL_CON          0x0b0

#define MALI_PHYS               0x13000000UL
#define MALI_SIZE               0x4000UL
#define GPU_ID                  0x000
#define L2_FEATURES             0x004
#define CORE_FEATURES           0x008
#define TILER_FEATURES          0x00c
#define MEM_FEATURES            0x010
#define MMU_FEATURES            0x014
#define AS_PRESENT              0x018
#define JS_PRESENT              0x01c
#define GPU_STATUS              0x034
#define SHADER_PRESENT_LO       0x100
#define TILER_PRESENT_LO        0x110
#define L2_PRESENT_LO           0x120
#define SHADER_READY_LO         0x140
#define L2_READY_LO             0x160

#define VGPU_EN                 0x1508
#define VGPU_STATUS             0x1520
#define VGPU_VSEL               0x1526

#define INFRACFG_AO_PHYS                0x10001000UL
#define INFRA_TOPAXI_PROTECTEN_CLR      0x2A4
#define INFRA_TOPAXI_PROTECTEN_1_CLR    0x2AC
#define INFRA_TOPAXI_PROTECTEN_2_CLR    0x718
#define MFG1_PROT_STEP1_0_MASK          (1u << 21)
#define MFG1_PROT_STEP1_1_MASK          ((1u << 5) | (1u << 6))
#define MFG1_PROT_STEP2_0_MASK          ((1u << 21) | (1u << 22))
#define MFG1_PROT_STEP2_1_MASK          (1u << 7)
#define CLK_CFG_4_SET                   0x054
#define MFGCFG_CG_CLR                   0x008
#define MFG_ASYNC_CON_1                 0x024
#define MFG_QCHANNEL_CON                0x0b4
#define MFG_I2M_PROTECTOR_CFG_00        0xf60

/* SPM MFGn_PWR_CON */
#define PWR_RST_B               (1u << 0)
#define PWR_ISO                 (1u << 1)
#define PWR_ON                  (1u << 2)
#define PWR_ON_2ND              (1u << 3)
#define PWR_CLK_DIS             (1u << 4)
#define SRAM_PDN                (1u << 8)
#define SRAM_PDN_ACK            (1u << 12)

static inline void
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	*(volatile uint32_t *)address = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* one MFG domain on: __gpufreq_mfgN_control(POWER_ON); false (and said) when an acknowledgement does not come */
static bool
mfg_on(vm_offset_t spm, unsigned n)
{
	vm_offset_t con = spm + SPM_MFG_PWR_CON(n);
	unsigned i;

	if ((rd(spm + SPM_PWR_STATUS) & MFG_STA(n)) && (rd(spm + SPM_PWR_STATUS_2ND) & MFG_STA(n))) {
		say("mali: MFG%u is on already\n", n);
		return true;
	}
	wr(con, rd(con) | PWR_ON);
	wr(con, rd(con) | PWR_ON_2ND);
	for (i = 0; i < 500 && (!(rd(spm + SPM_PWR_STATUS) & MFG_STA(n)) || !(rd(spm + SPM_PWR_STATUS_2ND) & MFG_STA(n)));
	    i++) {
		delay(10);
	}
	if (i == 500) {
		say("mali: MFG%u did not acknowledge power-on (PWR_CON %#x, PWR_STATUS %#x): stopping\n", n, rd(con),
		    rd(spm + SPM_PWR_STATUS));
		return false;
	}
	delay(100);
	wr(con, rd(con) & ~PWR_CLK_DIS);
	wr(con, rd(con) & ~PWR_ISO);
	wr(con, rd(con) | PWR_RST_B);
	wr(con, rd(con) & ~SRAM_PDN);
	for (i = 0; i < 500 && (rd(con) & SRAM_PDN_ACK); i++) {
		delay(10);
	}
	if (i == 500) {
		say("mali: MFG%u's SRAM did not power up (PWR_CON %#x): stopping\n", n, rd(con));
		return false;
	}
	say("mali: MFG%u on (PWR_CON %#x)\n", n, rd(con));
	return true;
}

static void
mali_ids(void)
{
	vm_offset_t mali = ml_io_map(MALI_PHYS, MALI_SIZE);
	uint32_t id = rd(mali + GPU_ID);

	say("mali: GPU_ID %#x (arch %u.%u, product %#x), GPU_STATUS %#x\n", id, id >> 28, (id >> 24) & 0xf, id >> 16,
	    rd(mali + GPU_STATUS));
	say("mali: L2 %#x, core %#x, tiler %#x, mem %#x, mmu %#x features; AS %#x, JS %#x present\n",
	    rd(mali + L2_FEATURES), rd(mali + CORE_FEATURES), rd(mali + TILER_FEATURES), rd(mali + MEM_FEATURES),
	    rd(mali + MMU_FEATURES), rd(mali + AS_PRESENT), rd(mali + JS_PRESENT));
	say("mali: shaders %#x present / %#x ready, tiler %#x, L2 %#x present / %#x ready\n", rd(mali + SHADER_PRESENT_LO),
	    rd(mali + SHADER_READY_LO), rd(mali + TILER_PRESENT_LO), rd(mali + L2_PRESENT_LO), rd(mali + L2_READY_LO));
}

static void
mali_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;
	vm_offset_t spm, top, apmixed, mfgcfg;
	uint16_t en = 0, status = 0, vsel = 0;
	uint32_t pwr, pwr2, cfg4, pll0, pll1, pcw, postdiv;
	bool vgpu_read;

	say("mali: step 1: the VGPU supply (PMIC), the MFG power domains (SPM %#lx), the GPU clock\n", SPM_PHYS);
	vgpu_read = hakios_mtk_pmic_read(VGPU_EN, &en) && hakios_mtk_pmic_read(VGPU_STATUS, &status) &&
	    hakios_mtk_pmic_read(VGPU_VSEL, &vsel);
	if (vgpu_read) {
		say("mali: VGPU %s (enable %#x, status %#x), %u mV\n", (status & 1) ? "on" : "off", en, status,
		    500 + (vsel & 0x7f) * 25 / 4);
	} else {
		say("mali: the PMIC could not be read: VGPU unknown\n");
	}
	spm = ml_io_map(SPM_PHYS, 0x1000);
	pwr = rd(spm + SPM_PWR_STATUS);
	pwr2 = rd(spm + SPM_PWR_STATUS_2ND);
	say("mali: SPM PWR_STATUS %#x / 2ND %#x: MFG0 %s, MFG1 %s, MFG2 %s, MFG3 %s\n", pwr, pwr2,
	    (pwr & MFG_STA(0)) ? "on" : "off", (pwr & MFG_STA(1)) ? "on" : "off", (pwr & MFG_STA(2)) ? "on" : "off",
	    (pwr & MFG_STA(3)) ? "on" : "off");
	say("mali: MFG0..3_PWR_CON %#x %#x %#x %#x\n", rd(spm + SPM_MFG_PWR_CON(0)), rd(spm + SPM_MFG_PWR_CON(1)),
	    rd(spm + SPM_MFG_PWR_CON(2)), rd(spm + SPM_MFG_PWR_CON(3)));
	top = ml_io_map(TOPCKGEN_PHYS, 0x1000);
	apmixed = ml_io_map(APMIXED_PHYS, 0x1000);
	cfg4 = rd(top + CLK_CFG_4);
	pll0 = rd(apmixed + MFGPLL_CON0);
	pll1 = rd(apmixed + MFGPLL_CON1);
	/* the usual MediaTek PLL: CON1 [21:0] the multiple of 26 MHz in 1/2^14, [26:24] a divider of 2^n */
	pcw = pll1 & 0x3fffff;
	postdiv = (pll1 >> 24) & 7;
	say("mali: CLK_CFG_4 %#x (mfg_ref_sel %u, mfg_pll_sel %u: %s), MFGPLL con0 %#x (%s) con1 %#x: about %u MHz\n",
	    cfg4, (cfg4 >> 16) & 3, (cfg4 >> 18) & 1, ((cfg4 >> 18) & 1) ? "MFGPLL" : "the reference", pll0,
	    (pll0 & 1) ? "enabled" : "disabled", pll1, (uint32_t)(((uint64_t)26 * pcw >> 14) >> postdiv));
	if (steps < 2) {
		goto out;
	}

	say("mali: step 2: the MFG block and the Mali's ID registers, if the GPU was left on\n");
	if ((pwr & MFG_STA(0)) && (pwr2 & MFG_STA(0)) && (pwr & MFG_STA(1)) && (pwr2 & MFG_STA(1))) {
		mali_ids();
	} else {
		say("mali: MFG0/MFG1 off: nothing of the GPU is read before it is powered (step 3)\n");
	}
	if (steps < 3) {
		goto out;
	}

	/*
	 * Step 3, the first writes: the four MFG domains on, as gpufreq_mt6789.c's __gpufreq_mtcmos_control(POWER_ON)
	 * does with GPUFREQ_SELF_CTRL_MTCMOS -- MFG0, MFG1 (and its bus protection released), MFG2, MFG3. VGPU is
	 * already on (step 1); without it the domains are not even tried.
	 */
	say("mali: step 3: the MFG power domains on (SPM MFG0..3_PWR_CON), MFG1's bus protection released\n");
	if (!vgpu_read || !(status & 1)) {
		say("mali: VGPU is not on: no domain is powered\n");
		goto out;
	}
	for (unsigned n = 0; n < 4; n++) {
		if (!mfg_on(spm, n)) {
			goto out;
		}
		if (n == 1) {
			vm_offset_t infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000);

			/* the order of __gpufreq_mfg1_control(POWER_ON): step 2's masks, then step 1's */
			wr(infra + INFRA_TOPAXI_PROTECTEN_2_CLR, MFG1_PROT_STEP2_1_MASK);
			wr(infra + INFRA_TOPAXI_PROTECTEN_CLR, MFG1_PROT_STEP2_0_MASK);
			wr(infra + INFRA_TOPAXI_PROTECTEN_2_CLR, MFG1_PROT_STEP1_1_MASK);
			wr(infra + INFRA_TOPAXI_PROTECTEN_1_CLR, MFG1_PROT_STEP1_0_MASK);
			say("mali: MFG1's bus protection released\n");
		}
	}
	pwr = rd(spm + SPM_PWR_STATUS);
	say("mali: PWR_STATUS %#x: MFG0..3 %s %s %s %s; PWR_CON %#x %#x %#x %#x\n", pwr, (pwr & MFG_STA(0)) ? "on" : "off",
	    (pwr & MFG_STA(1)) ? "on" : "off", (pwr & MFG_STA(2)) ? "on" : "off", (pwr & MFG_STA(3)) ? "on" : "off",
	    rd(spm + SPM_MFG_PWR_CON(0)), rd(spm + SPM_MFG_PWR_CON(1)), rd(spm + SPM_MFG_PWR_CON(2)),
	    rd(spm + SPM_MFG_PWR_CON(3)));
	if (steps < 4) {
		goto out;
	}

	/*
	 * Step 4: the GPU clock, as __gpufreq_clock_control(POWER_ON): BG3D ungated, the GPU mux from the
	 * reference to MFGPLL (CLOCK_MAIN), then __gpufreq_external_cg_control's MFG settings.
	 */
	say("mali: step 4: the GPU clock -- BG3D on, mfg_pll_sel to MFGPLL, the MFG block's clock settings\n");
	mfgcfg = ml_io_map(MFGCFG_PHYS, 0x1000);
	say("mali: MFGCFG CG_CON %#x before\n", rd(mfgcfg + MFGCFG_CG_CON));
	wr(mfgcfg + MFGCFG_CG_CLR, 1);
	wr(top + CLK_CFG_4_SET, 1u << 18);
	wr(mfgcfg + MFG_ASYNC_CON, rd(mfgcfg + MFG_ASYNC_CON) | (1u << 22) | (1u << 23) | (1u << 24) | (1u << 25));
	wr(mfgcfg + MFG_GLOBAL_CON, rd(mfgcfg + MFG_GLOBAL_CON) & ~((1u << 10) | (1u << 9)));
	wr(mfgcfg + MFG_QCHANNEL_CON, rd(mfgcfg + MFG_QCHANNEL_CON) | (1u << 4));
	wr(mfgcfg + MFG_GLOBAL_CON, (rd(mfgcfg + MFG_GLOBAL_CON) | (1u << 19)) & ~(1u << 8));
	wr(mfgcfg + MFG_ASYNC_CON_1, rd(mfgcfg + MFG_ASYNC_CON_1) | 1);
	wr(mfgcfg + MFG_I2M_PROTECTOR_CFG_00, rd(mfgcfg + MFG_I2M_PROTECTOR_CFG_00) | 1);
	cfg4 = rd(top + CLK_CFG_4);
	say("mali: CG_CON %#x (BG3D %s), CLK_CFG_4 %#x (mfg_pll_sel %u), ASYNC_CON %#x, GLOBAL_CON %#x\n",
	    rd(mfgcfg + MFGCFG_CG_CON), (rd(mfgcfg + MFGCFG_CG_CON) & 1) ? "gated" : "running", cfg4, (cfg4 >> 18) & 1,
	    rd(mfgcfg + MFG_ASYNC_CON), rd(mfgcfg + MFG_GLOBAL_CON));
	if ((rd(mfgcfg + MFGCFG_CG_CON) & 1) != 0) {
		say("mali: BG3D still gated: the Mali is not read\n");
		goto out;
	}
	if (steps < 5) {
		goto out;
	}

	say("mali: step 5: the Mali's ID registers\n");
	mali_ids();
out:
	say("mali: stopping (mali=%u)\n", steps);
	thread_terminate(current_thread());
}

void
hakios_mali_init(void)
{
	uint32_t steps = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("mali", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	if (kernel_thread_start(mali_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
