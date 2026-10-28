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
 *   5  reads   GPU_ID, the features and the present cores (2026-10-28: 0x90930010, a Mali-G57, arch 9.0;
 *              shaders 0x5, L2 1, tiler 1, 8 address spaces, 3 job slots)
 *   6  writes  the Mali's own: soft reset, interrupts masked (polled), L2, shader cores, tiler on
 *   7  writes  address space 0 of its MMU: AArch64 4K tables of ours mapping one test page, uncached
 *
 * Then: a first job (step 8) that reads or writes the test page.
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
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern bool hakios_mtk_pmic_read(uint32_t address, uint16_t *value);
extern kern_return_t thread_terminate(thread_t thread);
extern uint64_t kvtophys(vm_offset_t va);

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

/* the Mali's own control registers (Linux panfrost / panthor, kbase) */
#define GPU_IRQ_RAWSTAT         0x020
#define GPU_IRQ_CLEAR           0x024
#define GPU_IRQ_MASK            0x028
#define GPU_COMMAND             0x030
#define GPU_CMD_SOFT_RESET      0x01
#define GPU_IRQ_RESET_COMPLETED (1u << 8)
#define TILER_READY_LO          0x150
#define SHADER_PWRON_LO         0x180
#define TILER_PWRON_LO          0x190
#define L2_PWRON_LO             0x1a0
#define JOB_IRQ_CLEAR           0x1004
#define JOB_IRQ_MASK            0x1008
#define MMU_IRQ_RAWSTAT         0x2000
#define MMU_IRQ_CLEAR           0x2004
#define MMU_IRQ_MASK            0x2008
#define AS_BASE(n)              (0x2400 + 0x40 * (n))
#define AS_TRANSTAB_LO          0x00
#define AS_TRANSTAB_HI          0x04
#define AS_MEMATTR_LO           0x08
#define AS_MEMATTR_HI           0x0c
#define AS_COMMAND              0x18
#define AS_FAULTSTATUS          0x1c
#define AS_STATUS               0x28
#define AS_TRANSCFG_LO          0x30
#define AS_TRANSCFG_HI          0x34
#define AS_COMMAND_UPDATE       1
#define AS_STATUS_ACTIVE        1
/* AArch64 4K tables, 48-bit addresses, the walker's reads uncached: this SoC's GPU is not I/O-coherent */
#define AS_TRANSCFG_VALUE       (6u | ((55u - 48u) << 6) | (1u << 24) | (1u << 30))
/* every attribute index: inner and outer non-cacheable, no allocation (panthor's mair_to_memattr, non-coherent) */
#define AS_MEMATTR_NC           0x4c
#define PTE_VALID_TABLE         3ull            /* a table, or at level 3 a page */
#define PTE_AF                  (1ull << 10)
#define PTE_AP_UNPRIV           (1ull << 6)
#define PTE_SH_OUTER            (2ull << 8)
#define TEST_VA                 0x1000000ull    /* step 7: one page there */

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

/* wait for (register & mask) == want; false after about timeout_us */
static bool
mali_wait(vm_offset_t mali, uint32_t reg, uint32_t mask, uint32_t want, uint32_t timeout_us)
{
	for (uint32_t t = 0; t < timeout_us; t += 10) {
		if ((rd(mali + reg) & mask) == want) {
			return true;
		}
		delay(10);
	}
	return (rd(mali + reg) & mask) == want;
}

/*
 * Step 6: the Mali's own power-up, as panfrost's panfrost_gpu_soft_reset() and panfrost_gpu_power_on():
 * a soft reset, every interrupt masked (this driver polls), then L2, shader cores and tiler on, each waited
 * for in its READY register.
 */
static bool
mali_power_cores(vm_offset_t mali)
{
	uint32_t l2 = rd(mali + L2_PRESENT_LO), shaders = rd(mali + SHADER_PRESENT_LO), tiler = rd(mali + TILER_PRESENT_LO);

	wr(mali + GPU_IRQ_MASK, 0);
	wr(mali + GPU_IRQ_CLEAR, 0xffffffff);
	wr(mali + GPU_COMMAND, GPU_CMD_SOFT_RESET);
	if (!mali_wait(mali, GPU_IRQ_RAWSTAT, GPU_IRQ_RESET_COMPLETED, GPU_IRQ_RESET_COMPLETED, 100000)) {
		say("mali: no reset-completed after a soft reset (RAWSTAT %#x): stopping\n", rd(mali + GPU_IRQ_RAWSTAT));
		return false;
	}
	wr(mali + GPU_IRQ_CLEAR, 0xffffffff);
	wr(mali + GPU_IRQ_MASK, 0);
	wr(mali + JOB_IRQ_MASK, 0);
	wr(mali + JOB_IRQ_CLEAR, 0xffffffff);
	wr(mali + MMU_IRQ_MASK, 0);
	wr(mali + MMU_IRQ_CLEAR, 0xffffffff);
	say("mali: soft reset done, interrupts masked; powering L2 %#x\n", l2);
	wr(mali + L2_PWRON_LO, l2);
	if (!mali_wait(mali, L2_READY_LO, l2, l2, 100000)) {
		say("mali: L2 not ready (%#x of %#x): stopping\n", rd(mali + L2_READY_LO), l2);
		return false;
	}
	wr(mali + SHADER_PWRON_LO, shaders);
	if (!mali_wait(mali, SHADER_READY_LO, shaders, shaders, 100000)) {
		say("mali: shader cores not ready (%#x of %#x): stopping\n", rd(mali + SHADER_READY_LO), shaders);
		return false;
	}
	wr(mali + TILER_PWRON_LO, tiler);
	if (!mali_wait(mali, TILER_READY_LO, tiler, tiler, 100000)) {
		say("mali: tiler not ready (%#x of %#x): stopping\n", rd(mali + TILER_READY_LO), tiler);
		return false;
	}
	say("mali: ready: L2 %#x, shader cores %#x, tiler %#x; GPU_STATUS %#x\n", rd(mali + L2_READY_LO),
	    rd(mali + SHADER_READY_LO), rd(mali + TILER_READY_LO), rd(mali + GPU_STATUS));
	return true;
}

/* a 4K table out of a page of the kernel's (physically contiguous within it); NULL when there is no memory */
static uint64_t *
mali_table(void)
{
	static vm_offset_t spare;
	static unsigned left;

	if (left == 0) {
		if (kmem_alloc(kernel_map, &spare, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			return NULL;
		}
		left = PAGE_SIZE / 4096;
	}
	return (uint64_t *)(spare + PAGE_SIZE - 4096 * left--);
}

static void
to_memory(const void *start, vm_size_t size)
{
	for (uintptr_t line = (uintptr_t)start & ~(uintptr_t)63; line < (uintptr_t)start + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * Step 7: address space 0 of the Mali's MMU with tables of ours: four levels (AArch64, 4K) mapping one page
 * at TEST_VA, uncached, read and write. The tables and the page go out of this processor's cache first.
 * Programmed as panthor does: TRANSTAB, MEMATTR, TRANSCFG, then the UPDATE command, waited for in AS_STATUS.
 * What a job sees through it is step 8's to find out; here: the MMU takes it, and no fault is raised.
 */
static bool
mali_address_space(vm_offset_t mali)
{
	uint64_t *l0 = mali_table(), *l1 = mali_table(), *l2 = mali_table(), *l3 = mali_table(), *page = mali_table();
	vm_offset_t as = mali + AS_BASE(0);
	uint64_t root;

	if (l0 == NULL || l1 == NULL || l2 == NULL || l3 == NULL || page == NULL) {
		say("mali: no memory for the tables\n");
		return false;
	}
	for (unsigned i = 0; i < 512; i++) {
		page[i] = 0x4d414c4900000000ull | i;    /* "MALI" and the word's number: for step 8 to read back */
	}
	l0[(TEST_VA >> 39) & 511] = kvtophys((vm_offset_t)l1) | PTE_VALID_TABLE;
	l1[(TEST_VA >> 30) & 511] = kvtophys((vm_offset_t)l2) | PTE_VALID_TABLE;
	l2[(TEST_VA >> 21) & 511] = kvtophys((vm_offset_t)l3) | PTE_VALID_TABLE;
	l3[(TEST_VA >> 12) & 511] = kvtophys((vm_offset_t)page) | PTE_VALID_TABLE | PTE_AF | PTE_AP_UNPRIV | PTE_SH_OUTER;
	to_memory(l0, 4096);
	to_memory(l1, 4096);
	to_memory(l2, 4096);
	to_memory(l3, 4096);
	to_memory(page, 4096);
	root = kvtophys((vm_offset_t)l0);
	say("mali: tables at %#llx (root), page %#llx at GPU address %#llx\n", root, kvtophys((vm_offset_t)page), TEST_VA);
	wr(as + AS_TRANSTAB_LO, (uint32_t)root);
	wr(as + AS_TRANSTAB_HI, (uint32_t)(root >> 32));
	wr(as + AS_MEMATTR_LO, AS_MEMATTR_NC * 0x01010101u);
	wr(as + AS_MEMATTR_HI, AS_MEMATTR_NC * 0x01010101u);
	wr(as + AS_TRANSCFG_LO, AS_TRANSCFG_VALUE);
	wr(as + AS_TRANSCFG_HI, 0);
	wr(as + AS_COMMAND, AS_COMMAND_UPDATE);
	if (!mali_wait(mali, AS_BASE(0) + AS_STATUS, AS_STATUS_ACTIVE, 0, 100000)) {
		say("mali: address space 0 still busy after UPDATE (status %#x)\n", rd(as + AS_STATUS));
		return false;
	}
	say("mali: address space 0: transtab %#x%08x, memattr %#x%08x, transcfg %#x, status %#x, fault %#x; "
	    "MMU raw interrupts %#x\n", rd(as + AS_TRANSTAB_HI), rd(as + AS_TRANSTAB_LO), rd(as + AS_MEMATTR_HI),
	    rd(as + AS_MEMATTR_LO), rd(as + AS_TRANSCFG_LO), rd(as + AS_STATUS), rd(as + AS_FAULTSTATUS),
	    rd(mali + MMU_IRQ_RAWSTAT));
	return true;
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
	if (steps < 6) {
		goto out;
	}

	say("mali: step 6: soft reset, then L2, shader cores and tiler on (the Mali's own PWRON registers)\n");
	if (!mali_power_cores(ml_io_map(MALI_PHYS, MALI_SIZE))) {
		goto out;
	}
	if (steps < 7) {
		goto out;
	}

	say("mali: step 7: address space 0 of the GPU's MMU, one test page mapped\n");
	mali_address_space(ml_io_map(MALI_PHYS, MALI_SIZE));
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
