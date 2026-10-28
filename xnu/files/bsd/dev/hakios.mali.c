/*
 * The GPU of the Redmi Note 13 Pro 4G (emerald): a Mali-G57 MC2 (Valhall, job manager) at 0x13000000,
 * in MediaTek's "MFG" block. Boot-arg mali=N performs the first N steps and stops; nothing here is
 * touched without it. The way there is the one hakios.adreno.c took on the POCO: a step says what it is
 * about to touch, reads come before writes, and a step that does not find what it needs ends the sequence.
 *
 *   1  reads   what feeds the GPU from outside: its supply (the PMIC's VGPU buck), the power state of
 *              the four MFG domains in the SPM, the GPU clock's source (topckgen CLK_CFG_4) and MFGPLL
 *   2  reads   if the bootloader left the GPU on: the MFG block's own clock gate and configuration,
 *              then the Mali's ID registers (GPU_ID, the cores present). With MFG0/MFG1 off or the
 *              GPU clock gated these are not read: a read of a block without power or clock can
 *              hang the bus.
 *
 * Then, next (writes, not here yet): VGPU on, the MFG domains on in the order MediaTek's gpufreq
 * driver uses (MFG0, MFG1 with its bus protection, MFG2, MFG3), the BG3D clock and MFGPLL as the GPU
 * clock, GPU_ID read; then the Mali's power-up of L2 and shader cores, its MMU, and a first job.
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

static void
mali_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t steps = (uint32_t)(uintptr_t)parameter;
	vm_offset_t spm, top, apmixed, mfgcfg, mali;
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
	if ((pwr & MFG_STA(0)) == 0 || (pwr2 & MFG_STA(0)) == 0) {
		say("mali: MFG0 is off: the MFG block is not read. Powering it is the next step (writes)\n");
		goto out;
	}
	mfgcfg = ml_io_map(MFGCFG_PHYS, 0x1000);
	say("mali: MFGCFG CG_CON %#x (BG3D %s), ASYNC_CON %#x, GLOBAL_CON %#x\n", rd(mfgcfg + MFGCFG_CG_CON),
	    (rd(mfgcfg + MFGCFG_CG_CON) & 1) ? "gated" : "running", rd(mfgcfg + MFG_ASYNC_CON), rd(mfgcfg + MFG_GLOBAL_CON));
	if ((pwr & MFG_STA(1)) == 0 || (pwr2 & MFG_STA(1)) == 0 || (rd(mfgcfg + MFGCFG_CG_CON) & 1)) {
		say("mali: MFG1 off or the GPU clock gated: the Mali is not read\n");
		goto out;
	}
	mali = ml_io_map(MALI_PHYS, MALI_SIZE);
	say("mali: GPU_ID %#x (arch %u.%u, product %#x), GPU_STATUS %#x\n", rd(mali + GPU_ID), rd(mali + GPU_ID) >> 28,
	    (rd(mali + GPU_ID) >> 24) & 0xf, rd(mali + GPU_ID) >> 16, rd(mali + GPU_STATUS));
	say("mali: L2 %#x, core %#x, tiler %#x, mem %#x, mmu %#x features; AS %#x, JS %#x present\n",
	    rd(mali + L2_FEATURES), rd(mali + CORE_FEATURES), rd(mali + TILER_FEATURES), rd(mali + MEM_FEATURES),
	    rd(mali + MMU_FEATURES), rd(mali + AS_PRESENT), rd(mali + JS_PRESENT));
	say("mali: shaders %#x present / %#x ready, tiler %#x, L2 %#x present / %#x ready\n", rd(mali + SHADER_PRESENT_LO),
	    rd(mali + SHADER_READY_LO), rd(mali + TILER_PRESENT_LO), rd(mali + L2_PRESENT_LO), rd(mali + L2_READY_LO));
out:
	say("mali: stopping after step %u (mali=%u)\n", steps < 2 ? steps : 2, steps);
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
