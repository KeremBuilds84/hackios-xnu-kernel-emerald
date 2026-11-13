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
 *   7  writes  address space 0 of its MMU: AArch64 4K tables of ours (four levels, 48-bit addresses), the
 *              test page and a job's page entered as every buffer will be -- write-back in the GPU's own
 *              caches (attribute 0x88, kbase's default), inner shareable -- the walker's reads uncached
 *   8  writes  the first jobs: every WRITE_VALUE type, each writing a word into the test page through the MMU
 *   9  keeps   the GPU up for programs: the service HakiosMali (iokit/Kernel/hakios.mali.cpp), which takes
 *              Linux panfrost's requests from Mesa's panfrost (tools/mesa/hakios-drm): buffers entered into
 *              these tables, job chains queued and run one at a time, polled, a failed one followed by a
 *              reset. As the Infinix's port does it for its Mali-G52 (its bsd/dev/redwood_mali.c), and after
 *              every reset what kbase -- emerald's own driver, mali-r25p0 -- sets for a G57 (r0p1):
 *              SHADER_CONFIG's VAR_ALGORITHM (issue TTRX_2968_TTRX_3162), L2_MMU_CONFIG's external read and
 *              write limits cleared, JM_CONFIG's IDVS group size 15, COHERENCY_ENABLE 31 (none).
 *
 * Then: CoreAnimation through OpenGL ES on this GPU (userland GL=1 DRIVERS=softpipe,panfrost), and after it
 * the Metal driver.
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
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <kern/locks.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);        /* a whole line under the log's lock: not mixed with another core's */
extern bool hakios_mtk_pmic_read(uint32_t address, uint16_t *value);
extern kern_return_t thread_terminate(thread_t thread);
extern uint64_t kvtophys(vm_offset_t va);
extern vm_offset_t phystokv(uint64_t pa);
extern void HakiosMaliStart(void);                              /* iokit/Kernel/hakios.mali.cpp */
extern uint32_t gMaliClients, gMaliBuffers, gMaliSubmits, gMaliFailed, gMaliShown;     /* ... its counts */

static int say(const char *format, ...) __printflike(1, 2);

/* to the loader's log as well: after boot printf reaches os_log only */
static int
say(const char *format, ...)
{
	char line[512];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	return printf("%s", line);
}

/* the same for iokit/Kernel/hakios.mali.cpp, the service's half */
void hakios_mali_say(const char *format, ...) __printflike(1, 2);
void
hakios_mali_say(const char *format, ...)
{
	char line[512];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	(void)say("%s", line);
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
#define COHERENCY_ENABLE        0x304
#define COHERENCY_NONE          31
#define JM_CONFIG               0xf00
#define SHADER_CONFIG           0xf04
#define L2_MMU_CONFIG           0xf0c
#define SC_VAR_ALGORITHM        (1u << 29)
#define JM_IDVS_GROUP_SIZE      (0xfu << 16)    /* kbase's default (IDVS_GROUP_SIZE_SHIFT 16) */
#define L2_MMU_LIMITS           ((0x3fu << 7) | (0x1fu << 13))  /* external reads [12:7], writes [17:13] */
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
/*
 * AArch64 4K tables, 48-bit addresses (INA_BITS 55 - 48). Three ways the walker can read them: uncached
 * (PTW_MEMATTR 1) with read-allocate (bit 30) -- what this port had through step 8, a mix no other driver
 * uses; uncached without read-allocate -- the Infinix Hot 20's mali_fastmap (hakios-mt6768 redwood_mali.c,
 * TRANSCFG_WALK_NC); write-back through the GPU's L2 with read-allocate -- Linux panfrost's (mmu_cfg_init,
 * 0x420001c6 for a GPU that is not I/O-coherent), kbase's, and the Infinix's without mali_fastmap. Step 8b
 * tries them (walk_modes); mali_transcfg is the one in use.
 */
#define AS_TRANSCFG_VALUE       (6u | ((55u - 48u) << 6) | (1u << 24) | (1u << 30))
#define AS_TRANSCFG_NC_NO_RA    (6u | ((55u - 48u) << 6) | (1u << 24))
#define AS_TRANSCFG_WRITE_BACK  (6u | ((55u - 48u) << 6) | (2u << 24) | (1u << 30))
/*
 * Every attribute index 0x88: "implementation defined" write-back in the GPU's own caches, which is kbase's
 * attribute 0 (AS_MEMATTR_INDEX_DEFAULT) and the one every entry here names; the job's flushes at its start
 * and end (JS_CONFIG_VALUE) take what the GPU wrote out to memory. Until 7 November every index was 0x4c,
 * inner and outer non-cacheable, and there WRITE_VALUE's types 3 and 6 ended "done" having written nothing.
 */
#define AS_MEMATTR_VALUE        0x88888888u
#define PTE_TABLE               3ull            /* a table, or at level 3 a page */
#define PTE_PAGE                3ull
#define PTE_AF                  (1ull << 10)
#define PTE_AP_RW               (1ull << 6)     /* AP 01: read and write */
#define PTE_SH_INNER            (3ull << 8)
#define PTE_ADDRESS             0x0000fffffffff000ull
#define TEST_VA                 0x1000000ull    /* step 7: one page there ("MALI" words, step 8's target) */
#define JOB_VA                  (TEST_VA + 0x1000)      /* ... and step 8's job descriptor in the next */

static uint64_t *test_page, *job_page;          /* this processor's view of the two */

/* the job manager (Linux panfrost_job.c / panfrost-regs.h; Mesa genxml v9 for the descriptor) */
#define JOB_IRQ_RAWSTAT         0x1000
#define JS_BASE(n)              (0x1800 + 0x80 * (n))
#define JS_HEAD_LO              0x00
#define JS_STATUS               0x24
#define JS_HEAD_NEXT_LO         0x40
#define JS_HEAD_NEXT_HI         0x44
#define JS_AFFINITY_NEXT_LO     0x50
#define JS_AFFINITY_NEXT_HI     0x54
#define JS_CONFIG_NEXT          0x58
#define JS_COMMAND_NEXT         0x60
#define JS_COMMAND              0x20
#define JS_COMMAND_START        1
#define JS_COMMAND_HARD_STOP    3
/* address space 0, thread priority 8, caches cleaned and invalidated before and after */
#define JS_CONFIG_VALUE         (0u | (3u << 8) | (3u << 12) | (8u << 16))
#define JOB_SLOT                1               /* panfrost's for everything but fragment jobs */
#define JOB_TYPE_WRITE_VALUE    2
#define WRITE_VALUE_IMMEDIATE32 6
#define WRITE_MAGIC             0xc0ffee57u
#define WRITE_WORD              256             /* the 32-bit word of the test page it is written to */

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
	/* kbase_pm_hw_issues_apply() for this G57, then its coherency mode: after every reset, before any core is on */
	wr(mali + SHADER_CONFIG, rd(mali + SHADER_CONFIG) | SC_VAR_ALGORITHM);
	wr(mali + L2_MMU_CONFIG, rd(mali + L2_MMU_CONFIG) & ~L2_MMU_LIMITS);
	wr(mali + JM_CONFIG, rd(mali + JM_CONFIG) | JM_IDVS_GROUP_SIZE);
	wr(mali + COHERENCY_ENABLE, COHERENCY_NONE);
	say("mali: soft reset done, interrupts masked; SHADER_CONFIG %#x, L2_MMU_CONFIG %#x, JM_CONFIG %#x, coherency %u; "
	    "powering L2 %#x\n", rd(mali + SHADER_CONFIG), rd(mali + L2_MMU_CONFIG), rd(mali + JM_CONFIG),
	    rd(mali + COHERENCY_ENABLE), l2);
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

/* a 4K page out of a page of the kernel's (contiguous within it): step 7's test and job pages; NULL: no memory */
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
		__asm__ volatile ("dc civac, %0" : : "r" (line) : "memory");     /* after every store before it */
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * The GPU's own tables, for step 7's test page and for every buffer of step 9: ordinary AArch64 stage-1
 * tables with 4 KB pages, as Linux's panfrost and kbase give this GPU (AS_TRANSCFG mode 6), four levels for 48
 * bits of address -- indexed by bits 47..39, 38..30, 29..21, 20..12. A page's entry: its address, the access
 * flag, inner shareable, read and write (AP 01), attribute 0, the low bits 11. How the walker reads them and
 * what the MMU is told after entries change is walk_modes[mali_walk] (step 8b chooses it).
 *
 * Where the tables live. Until 7 November: in pages of the kernel's, written through this processor's cache
 * and each entry pushed out of it (dc civac, dsb -- in that order in the code compiled). On two boots of that
 * day every job of a program's faulted, translation faults at levels 2 and 3 (0xc2, 0xc3), on entries this
 * processor read back as there; the second job on the same buffer faulted the same after the soft reset and a
 * fresh UPDATE that followed the first, and the same again with LOCK + FLUSH_PT after every buffer -- with
 * nothing of the GPU's left from before, the walker read memory, and memory did not hold what was written
 * through the cache. Entries written before step 8 were found (its jobs ran). Now the tables are blocks of
 * physically contiguous memory, their lines pushed out of every cache once, and from then on read and written
 * only through a second, uncached (write-combined) mapping of them -- what Linux's dma_alloc_coherent gives a
 * device that does not snoop, and how this phone's CONNSYS shares memory here (ml_io_map_unmappable,
 * VM_WIMG_WCOMB): what this processor writes is in memory once a dsb is done, and what it reads there is what
 * the walker reads. Every entry is read back as it is written (pt_bad_writes), and a failed job says what
 * memory holds for its fault (walk_tables): there, a level missing is memory's; every level there, the GPU's.
 * With mali_lock held, or before anyone else runs.
 */
static uint64_t *pt_top;
static uint64_t pt_top_phys;
static vm_offset_t mali_regs;                   /* the Mali's registers, once step 7 has them */

/* the tables' memory: blocks of it, each its uncached view and where it is; tables handed out of the last */
#define PT_BLOCKS               64
static struct {
	vm_offset_t view;                       /* the uncached (write-combined) mapping */
	uint64_t phys;
	uint32_t size;
} pt_block[PT_BLOCKS];
static unsigned pt_blocks;
static uint32_t pt_used;                        /* bytes of the last block handed out */
static uint32_t pt_bad_writes;                  /* entries that read back other than written */

/* one more block: physically contiguous, out of every cache, then seen only uncached */
static bool
pt_block_add(void)
{
	static const uint32_t sizes[] = { 2u << 20, 256u << 10, 64u << 10 };

	if (pt_blocks == PT_BLOCKS) {
		say("mali: no room for more of the tables' memory (%u blocks)\n", pt_blocks);
		return false;
	}
	for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
		vm_offset_t kernel = 0;
		volatile uint64_t *view;
		uint64_t phys;

		if (kmem_alloc_contig(kernel_map, &kernel, sizes[i], PAGE_MASK, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			continue;
		}
		phys = kvtophys(kernel);
		to_memory((const void *)kernel, sizes[i]);      /* its zeroes in memory, no line of it in a cache */
		view = (volatile uint64_t *)ml_io_map_wcomb(phys, sizes[i]);
		for (uint32_t w = 0; w < sizes[i] / 8; w++) {
			view[w] = 0;                    /* and zero again where the walker reads, word by word */
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		pt_block[pt_blocks].view = (vm_offset_t)view;
		pt_block[pt_blocks].phys = phys;
		pt_block[pt_blocks].size = sizes[i];
		pt_blocks++;
		pt_used = 0;
		say("mali: the tables' memory: block %u, %u KB at %#llx, read and written uncached\n", pt_blocks,
		    sizes[i] >> 10, phys);
		return true;
	}
	say("mali: no contiguous memory for the tables\n");
	return false;
}

/* a new table, zero: its uncached view, and where it is in `phys` */
static uint64_t *
pt_new(uint64_t *phys)
{
	uint64_t *table;

	if ((pt_blocks == 0 || pt_used + 4096 > pt_block[pt_blocks - 1].size) && !pt_block_add()) {
		return NULL;
	}
	table = (uint64_t *)(pt_block[pt_blocks - 1].view + pt_used);
	*phys = pt_block[pt_blocks - 1].phys + pt_used;
	pt_used += 4096;
	return table;
}

/* the uncached view of the table at `phys`; NULL if it is not one of ours */
static uint64_t *
pt_view(uint64_t phys)
{
	for (unsigned i = 0; i < pt_blocks; i++) {
		if (phys >= pt_block[i].phys && phys - pt_block[i].phys < pt_block[i].size) {
			return (uint64_t *)(pt_block[i].view + (phys - pt_block[i].phys));
		}
	}
	return NULL;
}

/* an entry written, done (dsb), and read back from where the walker reads it */
static void
pt_set(uint64_t *entry, uint64_t value)
{
	*(volatile uint64_t *)entry = value;
	__asm__ volatile ("dsb sy" ::: "memory");
	if (*(volatile uint64_t *)entry != value) {
		pt_bad_writes++;
	}
}

/* the table below `entry`, made if there is none yet (when `make`) */
static uint64_t *
pt_below(uint64_t *entry, bool make)
{
	uint64_t phys, value = *(volatile uint64_t *)entry;
	uint64_t *table;

	if (value & 1) {
		return pt_view(value & PTE_ADDRESS);
	}
	if (!make || (table = pt_new(&phys)) == NULL) {
		return NULL;
	}
	pt_set(entry, phys | PTE_TABLE);
	return table;
}

/* the last level's entry for GPU address `gpu`; NULL where there is no table (or no memory for one) */
static uint64_t *
pt_entry(uint64_t gpu, bool make)
{
	uint64_t *table;

	if (pt_top == NULL && (!make || (pt_top = pt_new(&pt_top_phys)) == NULL)) {
		return NULL;
	}
	table = pt_top;
	for (unsigned shift = 39; shift > 12 && table != NULL; shift -= 9) {
		table = pt_below(&table[(gpu >> shift) & 511], make);
	}
	return table == NULL ? NULL : &table[(gpu >> 12) & 511];
}

static bool
map_page(uint64_t gpu, uint64_t phys)
{
	uint64_t *entry = pt_entry(gpu, true);

	if (entry == NULL) {
		return false;
	}
	pt_set(entry, (phys & PTE_ADDRESS) | PTE_AF | PTE_SH_INNER | PTE_AP_RW | PTE_PAGE);
	return true;
}

#define AS_LOCKADDR_LO          0x10
#define AS_LOCKADDR_HI          0x14
#define AS_COMMAND_LOCK         2
#define AS_COMMAND_FLUSH_PT     4

/* address space 0 takes a command: its active bit clear (Linux panfrost's wait_ready) */
static bool
as0_ready(void)
{
	return mali_wait(mali_regs, AS_BASE(0) + AS_STATUS, AS_STATUS_ACTIVE, 0, 100000);
}

/*
 * What the MMU keeps of the tables -- its TLBs and the tables' lines in the GPU's caches -- dropped for GPU
 * addresses [gpu, gpu + size): the region locked, then flushed (FLUSH_PT), which unlocks it, each command given
 * once the one before is done -- Linux panfrost's mmu_hw_do_operation and lock_region: the region a naturally
 * aligned power of two of at least 32 KB, given as its start and its log2 less one. Boot-arg mali_flush=all: the
 * whole address space every time (what panfrost does before an address space is set up).
 */
static uint32_t mali_flush_all;

static bool
as0_flush(uint64_t gpu, uint64_t size)
{
	vm_offset_t as = mali_regs + AS_BASE(0);
	uint64_t region, differ, base;
	unsigned log2;                          /* the locked region's size as a power of two, kbase's lock_region */

	if (size == 0) {
		return true;
	}
	if (mali_flush_all) {
		gpu = 0;
		size = ~0ull;
	}
	/*
	 * The smallest naturally aligned power-of-two block that holds [gpu, gpu + size): its log2 is one past the
	 * highest bit in which the first byte and the last differ, floored at kbase's 32 KB (fifteen). The base is
	 * then masked down to that size -- the TRM wants LOCKADDR aligned to the region, not merely to its half --
	 * and AS_LOCKADDR[5:0] carries the log2 less one. A difference up in bit 63 (the whole space, what unmap of
	 * a boundless range or mali_flush=all asks) is field 0x3f over base 0, kept clear of a 1 << 64.
	 */
	differ = gpu ^ (gpu + size - 1);
	log2 = differ == 0 ? 0 : 64 - (unsigned)__builtin_clzll(differ);        /* Linux's fls64 */
	if (log2 < 15) {
		log2 = 15;
	}
	if (log2 >= 64) {
		base = 0;
		log2 = 64;
	} else {
		base = gpu & ~((1ull << log2) - 1);
	}
	region = base | (log2 - 1);
	if (!as0_ready()) {
		return false;
	}
	wr(as + AS_LOCKADDR_LO, (uint32_t)region);
	wr(as + AS_LOCKADDR_HI, (uint32_t)(region >> 32));
	wr(as + AS_COMMAND, AS_COMMAND_LOCK);
	if (!as0_ready()) {
		return false;
	}
	wr(as + AS_COMMAND, AS_COMMAND_FLUSH_PT);
	return as0_ready();
}

/*
 * How the walker reads the tables, and what the MMU is told after entries change: nothing (the walk caches
 * nothing, and an empty entry is one no TLB keeps), a region locked and flushed (LOCK + FLUSH_PT, as0_flush), or
 * the address space set up again from the top (UPDATE, which drops all the MMU had of it; with the job lock
 * held, so the GPU is idle). Taking entries out is never "nothing": the TLB may hold them -- an UPDATE, or the
 * flush where that is the mode. The Infinix found the region flush not enough on its MT6768 ("a fragment job
 * faulted on a page of a buffer whose entry was there, written and pushed out to memory") and set up the
 * address space again instead; this port's faults with the region flush (8 November) look the same.
 */
#define AFTER_NOTHING           0
#define AFTER_FLUSH             1
#define AFTER_UPDATE            2
static const struct {
	uint32_t transcfg;
	int after;
	const char *name;
} walk_modes[] = {
	{ AS_TRANSCFG_VALUE, AFTER_FLUSH, "uncached with read-allocate, a region flush (this port's through step 8)" },
	{ AS_TRANSCFG_NC_NO_RA, AFTER_NOTHING, "uncached without read-allocate, nothing told (the Infinix's mali_fastmap)" },
	{ AS_TRANSCFG_WRITE_BACK, AFTER_UPDATE, "write-back, an UPDATE after (the Infinix's without mali_fastmap)" },
	{ AS_TRANSCFG_WRITE_BACK, AFTER_FLUSH, "write-back, a region flush after (Linux panfrost's and kbase's)" },
};
#define WALK_MODES              (sizeof(walk_modes) / sizeof(walk_modes[0]))
static unsigned mali_walk;                      /* the mode in use: step 7 and 8 run with 0 */
static uint32_t mali_transcfg = AS_TRANSCFG_VALUE;     /* AS_TRANSCFG in use: walk_modes[mali_walk]'s */
static uint32_t mali_walk_arg = 0xff;           /* boot-arg mali_walk=0..3: that mode for step 9, regardless */

/* address space 0 on the tables, as panthor programs one: TRANSTAB, MEMATTR, TRANSCFG, UPDATE, waited for */
static bool
as0_update(void)
{
	vm_offset_t as = mali_regs + AS_BASE(0);

	wr(as + AS_TRANSTAB_LO, (uint32_t)pt_top_phys);
	wr(as + AS_TRANSTAB_HI, (uint32_t)(pt_top_phys >> 32));
	wr(as + AS_MEMATTR_LO, AS_MEMATTR_VALUE);
	wr(as + AS_MEMATTR_HI, AS_MEMATTR_VALUE);
	wr(as + AS_TRANSCFG_LO, mali_transcfg);
	wr(as + AS_TRANSCFG_HI, 0);
	wr(as + AS_COMMAND, AS_COMMAND_UPDATE);
	return mali_wait(mali_regs, AS_BASE(0) + AS_STATUS, AS_STATUS_ACTIVE, 0, 100000);
}

/*
 * Step 7: address space 0 on those tables, the test page ("MALI" words, step 8's target) at TEST_VA and a page
 * for step 8's job descriptors at JOB_VA. The pages go out of this processor's cache first. What a job sees
 * through it is step 8's to find out; here: the MMU takes it, and no fault is raised.
 */
static bool
mali_address_space(vm_offset_t mali)
{
	uint64_t *page = mali_table(), *job = mali_table();
	vm_offset_t as = mali + AS_BASE(0);

	mali_regs = mali;
	if (page == NULL || job == NULL) {
		say("mali: no memory for the test pages\n");
		return false;
	}
	for (unsigned i = 0; i < 512; i++) {
		page[i] = 0x4d414c4900000000ull | i;    /* "MALI" and the word's number: for step 8 to read back */
	}
	to_memory(page, 4096);
	to_memory(job, 4096);
	if (!map_page(TEST_VA, kvtophys((vm_offset_t)page)) || !map_page(JOB_VA, kvtophys((vm_offset_t)job))) {
		say("mali: no memory for the tables\n");
		return false;
	}
	test_page = page;
	job_page = job;
	say("mali: tables at %#llx (root), page %#llx at GPU address %#llx\n", pt_top_phys, kvtophys((vm_offset_t)page),
	    TEST_VA);
	if (!as0_update()) {
		say("mali: address space 0 still busy after UPDATE (status %#x)\n", rd(as + AS_STATUS));
		return false;
	}
	say("mali: address space 0: transtab %#x%08x, memattr %#x%08x, transcfg %#x, status %#x, fault %#x; "
	    "MMU raw interrupts %#x\n", rd(as + AS_TRANSTAB_HI), rd(as + AS_TRANSTAB_LO), rd(as + AS_MEMATTR_HI),
	    rd(as + AS_MEMATTR_LO), rd(as + AS_TRANSCFG_LO), rd(as + AS_STATUS), rd(as + AS_FAULTSTATUS),
	    rd(mali + MMU_IRQ_RAWSTAT));
	return true;
}

/*
 * Step 8, the first job: one WRITE_VALUE job (job type 2) that writes WRITE_MAGIC into the test page through
 * address space 0 -- the job manager, the MMU's translation and the GPU's way to memory, all at once, and
 * nothing of a shader. The descriptor (Mesa genxml v9): a 32-byte job header (type in bits 7:1 of word 4,
 * index 1 in its bits 31:16, no next job), then the payload: the address, the type (immediate 32-bit),
 * the value. Submitted as panfrost_job_hw_submit() does, on slot 1, affinity every shader core; waited for in
 * JOB_IRQ_RAWSTAT (bit `slot` done, bit 16 + `slot` failed), and stopped hard if it never ends.
 */
static void
mali_job(vm_offset_t mali, uint32_t type, unsigned word, uint32_t value, const char *what)
{
	volatile uint32_t *header = (volatile uint32_t *)job_page, *target = (volatile uint32_t *)test_page;
	vm_offset_t js = mali + JS_BASE(JOB_SLOT), as = mali + AS_BASE(0);
	uint32_t raw = 0, before;
	unsigned t;

	if (job_page == NULL || test_page == NULL) {
		say("mali: no address space (step 7): no job\n");
		return;
	}
	before = target[word];
	memset((void *)job_page, 0, 4096);
	header[4] = (JOB_TYPE_WRITE_VALUE << 1) | (1u << 16);         /* type, index 1 */
	job_page[4] = TEST_VA + 4 * word;                        /* payload: the address */
	header[10] = type;                          /* ... the type */
	job_page[6] = value;                                     /* ... the value */
	to_memory(job_page, 4096);
	to_memory(test_page, 4096);
	wr(mali + JOB_IRQ_CLEAR, 0xffffffff);
	say("mali: %s: job at GPU %#llx: header %08x %08x %08x %08x %08x %08x; word %u of the test page is %#x before\n",
	    what, JOB_VA, header[0], header[1], header[4], header[5], header[8], header[10], word, before);
	wr(js + JS_HEAD_NEXT_LO, (uint32_t)JOB_VA);
	wr(js + JS_HEAD_NEXT_HI, (uint32_t)(JOB_VA >> 32));
	wr(js + JS_AFFINITY_NEXT_LO, rd(mali + SHADER_PRESENT_LO));
	wr(js + JS_AFFINITY_NEXT_HI, 0);
	wr(js + JS_CONFIG_NEXT, JS_CONFIG_VALUE);
	wr(js + JS_COMMAND_NEXT, JS_COMMAND_START);
	for (t = 0; t < 100000; t += 10) {
		raw = rd(mali + JOB_IRQ_RAWSTAT);
		if (raw & ((1u << JOB_SLOT) | (1u << (16 + JOB_SLOT)))) {
			break;
		}
		delay(10);
	}
	if ((raw & ((1u << JOB_SLOT) | (1u << (16 + JOB_SLOT)))) == 0) {
		say("mali: the job did not end in 100 ms (JS_STATUS %#x, head %#x): stopped hard\n", rd(js + JS_STATUS),
		    rd(js + JS_HEAD_LO));
		wr(js + JS_COMMAND, JS_COMMAND_HARD_STOP);
		delay(1000);
	}
	/* the page is read where the GPU wrote it, not from this processor's cache */
	for (uintptr_t line = (uintptr_t)test_page; line < (uintptr_t)test_page + 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	to_memory(job_page, 64);
	say("mali: %s: %s in %u us: JOB_IRQ_RAWSTAT %#x, JS_STATUS %#x, the header's exception status %#x; MMU raw "
	    "interrupts %#x, AS0 fault %#x\n", what, (raw & (1u << JOB_SLOT)) ? "done" : (raw & (1u << (16 + JOB_SLOT))) ?
	    "FAILED" : "not ended", t, raw, rd(js + JS_STATUS), header[0], rd(mali + MMU_IRQ_RAWSTAT), rd(as + AS_FAULTSTATUS));
	say("mali: %s: words %u..%u of the test page now %#x %#x %#x %#x (it was to write %#x at word %u)\n", what,
	    word - 1, word + 2, target[word - 1], target[word], target[word + 1], target[word + 2], value, word);
	wr(mali + JOB_IRQ_CLEAR, 0xffffffff);
}

/*
 * Every WRITE_VALUE type, one after another, each at its own word of the test page, then the GPU's caches
 * cleaned and invalidated by command (GPU_COMMAND CLEAN_INV_CACHES, waited for in GPU_IRQ_RAWSTAT bit 17) and
 * every word read again. Run of 31 October 17:45: type 7 (immediate 64) wrote its word; types 3 (zero) and 6
 * (immediate 32) ended "done" and left theirs as they were. If the words appear after the command, the end-of-job
 * flush is what is missing; if only the 64-bit types ever write, the sub-64-bit writes are lost on the way to
 * memory (its attributes); if the 8/16/32 types write elsewhere, the enum is not Mesa's.
 */
#define GPU_CMD_CLEAN_INV_CACHES        0x08
#define GPU_IRQ_CLEAN_CACHES_COMPLETED  (1u << 17)

static bool
mali_first_job(vm_offset_t mali)
{
	static const struct {
		uint32_t type;
		unsigned word;
		const char *what;
	} jobs[] = {
		{ 1, 200, "cycle counter (type 1)" }, { 2, 210, "timestamp (type 2)" }, { 3, 300, "zero (type 3)" },
		{ 4, 220, "immediate 8 (type 4)" }, { 5, 230, "immediate 16 (type 5)" }, { 6, 256, "immediate 32 (type 6)" },
		{ 7, 320, "immediate 64 (type 7)" },
	};
	volatile uint32_t *target;
	uint32_t raw = 0;
	unsigned t;

	for (unsigned i = 0; i < sizeof(jobs) / sizeof(jobs[0]); i++) {
		mali_job(mali, jobs[i].type, jobs[i].word, WRITE_MAGIC, jobs[i].what);
	}
	if (test_page == NULL) {
		return false;
	}
	wr(mali + GPU_IRQ_CLEAR, GPU_IRQ_CLEAN_CACHES_COMPLETED);
	wr(mali + GPU_COMMAND, GPU_CMD_CLEAN_INV_CACHES);
	for (t = 0; t < 100000; t += 10) {
		raw = rd(mali + GPU_IRQ_RAWSTAT);
		if (raw & GPU_IRQ_CLEAN_CACHES_COMPLETED) {
			break;
		}
		delay(10);
	}
	for (uintptr_t line = (uintptr_t)test_page; line < (uintptr_t)test_page + 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	say("mali: the GPU's caches cleaned and invalidated: %s in %u us (GPU_IRQ_RAWSTAT %#x)\n",
	    (raw & GPU_IRQ_CLEAN_CACHES_COMPLETED) ? "done" : "NOT DONE", t, raw);
	target = (volatile uint32_t *)test_page;
	for (unsigned i = 0; i < sizeof(jobs) / sizeof(jobs[0]); i++) {
		unsigned w = jobs[i].word;

		say("mali: after it all, %s: words %u..%u %#x %#x %#x %#x (untouched: %#x %#x %#x %#x)\n", jobs[i].what,
		    w - 1, w + 2, target[w - 1], target[w], target[w + 1], target[w + 2], 0x4d414c49u, w / 2 * 2 == w ? w / 2 :
		    0x4d414c49u, w / 2 * 2 == w ? 0x4d414c49u : (w + 1) / 2, w / 2 * 2 == w ? (w + 2) / 2 : 0x4d414c49u);
	}
	/* the verdict: whether a job wrote through the tables at all -- immediate 32 (word 256) or 64 (word 320) */
	bool wrote32 = target[256] == WRITE_MAGIC, wrote64 = target[320] == WRITE_MAGIC;

	say("mali: step 8: %s (immediate 32 %s, immediate 64 %s)\n", wrote32 || wrote64 ?
	    "THE GPU RUNS JOBS through its tables" : "NO JOB WROTE ANYTHING", wrote32 ? "written" : "NOT written",
	    wrote64 ? "written" : "NOT written");
	return wrote32 || wrote64;
}

/* ---- step 9: the GPU for programs; the service HakiosMali (iokit/Kernel/hakios.mali.cpp) is the other half ---- */

static uint32_t reached, gpu_id, shader_mask;

SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, mali, CTLFLAG_RD | CTLFLAG_LOCKED, &reached, 0,
    "how far the Mali came up (boot-arg mali=N): 9 is up for programs");
SYSCTL_UINT(_kern_hakios, OID_AUTO, mali_id, CTLFLAG_RD | CTLFLAG_LOCKED, &gpu_id, 0, "GPU_ID");
static uint32_t user_said, gl_said, gl_middle;
SYSCTL_UINT(_kern_hakios, OID_AUTO, mali_user, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY, &user_said, 0,
    "what mali_test found: 1 a job ran, 2 no service, 3 no client, 4 no buffer, 5 no mapping, 6 the job did nothing");
SYSCTL_UINT(_kern_hakios, OID_AUTO, mali_gl, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY, &gl_said, 0,
    "what gl_test drew: 1000 + its percentage on the Mali, 2000 + it on the processor");
SYSCTL_UINT(_kern_hakios, OID_AUTO, mali_gl_middle, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY, &gl_middle, 0,
    "the middle pixel of gl_test's picture");

static LCK_GRP_DECLARE(mali_lock_group, "hakios-mali");

/*
 * kern.hakios.say: a line from any program into the log, the loader's included (where printf from a program
 * does not go). One that begins with '!' is kept too, and said again with the minute's status line.
 */
#define KEPT_LINES 32
static char kept_lines[KEPT_LINES][200];
static uint32_t kept_next;
static LCK_MTX_DECLARE(kept_lock, &mali_lock_group);

static int
say_line(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[512];
	size_t length = req->newlen;

	if (req->newptr == USER_ADDR_NULL) {
		return 0;
	}
	if (length > sizeof(line) - 1) {
		length = sizeof(line) - 1;
	}
	if (SYSCTL_IN(req, line, length) != 0) {
		return EINVAL;
	}
	line[length] = 0;
	say("%s%s", line, length != 0 && line[length - 1] == '\n' ? "" : "\n");
	if (line[0] == '!') {
		lck_mtx_lock(&kept_lock);
		strlcpy(kept_lines[kept_next % KEPT_LINES], line + 1, sizeof(kept_lines[0]));
		kept_next++;
		lck_mtx_unlock(&kept_lock);
	}
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, say, CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_ANYBODY, NULL, 0,
    say_line, "A", "a line for the log");

/*
 * mali_lock: the tables, the addresses and what is known of them. mali_job_lock: held while a job runs, and by
 * what must not change the address space under one (an UPDATE when entries are taken out); taken before
 * mali_lock, never after. Making a buffer does not wait for a job.
 */
static LCK_MTX_DECLARE(mali_lock, &mali_lock_group);
static LCK_MTX_DECLARE(mali_job_lock, &mali_lock_group);
static int mali_wait_event;
static LCK_MTX_DECLARE(mali_wait_lock, &mali_lock_group);

/*
 * Until (register & mask) == want, without keeping a core busy: a moment of polling, then naps of 200 us. A fault
 * of address space 0 (MMU_IRQ_RAWSTAT bit 0) ends the wait at once: the job stays active and stalled on it, and
 * waiting the second out only delayed the reset (7 November: four faulted jobs, four seconds).
 */
static bool
wait_job(uint32_t at, uint32_t mask, uint32_t want, uint32_t ms)
{
	uint64_t deadline;

	for (int i = 0; i < 20; i++) {
		if ((rd(mali_regs + at) & mask) == want) {
			return true;
		}
		if (rd(mali_regs + MMU_IRQ_RAWSTAT) & 1) {
			return false;
		}
		delay(10);
	}
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	while (mach_absolute_time() < deadline) {
		uint64_t nap;

		if ((rd(mali_regs + at) & mask) == want) {
			return true;
		}
		if (rd(mali_regs + MMU_IRQ_RAWSTAT) & 1) {
			return false;
		}
		clock_interval_to_deadline(200, NSEC_PER_USEC, &nap);
		lck_mtx_lock(&mali_wait_lock);
		(void)lck_mtx_sleep_deadline(&mali_wait_lock, LCK_SLEEP_DEFAULT, (event_t)&mali_wait_event, THREAD_UNINT, nap);
		lck_mtx_unlock(&mali_wait_lock);
	}
	return (rd(mali_regs + at) & mask) == want;
}

#define AS_FAULTADDRESS_LO      0x20
#define AS_FAULTADDRESS_HI      0x24
/*
 * GPU addresses: from 256 MB on (below: step 7's test pages), up to 1 TB, never given twice -- a translation
 * fault is then a job using a buffer already given back, or past the end of one, which describe_address says.
 * 64 KB between buffers: an overrun faults. A buffer of 2 MB or more begins at a multiple of 2 MB, as Linux's
 * panfrost places it (panfrost_gem_open), and one that may hold a shader neither crosses nor begins at a 4 GB
 * boundary (its panfrost_drm_mm_color_adjust: the program counter's).
 */
#define GPU_ADDRESS_FIRST       0x10000000ull
#define GPU_ADDRESS_END         (1ull << 40)
static uint64_t next_address = GPU_ADDRESS_FIRST;

#define MALI_RECENT 4096
static struct {
	uint64_t address, size;
	uint32_t freed, kind;                   /* kind: 0 not said, 1 a panfrost BO, 2 an IOSurface */
	uint32_t width, height, row_bytes, format, offset;
} mali_recent[MALI_RECENT];
static uint32_t mali_recent_next;

/* what a buffer just made is, for describe_address */
void hakios_mali_tag(uint64_t address, uint32_t kind, uint32_t width, uint32_t height, uint32_t row_bytes,
    uint32_t format, uint32_t offset);
void
hakios_mali_tag(uint64_t address, uint32_t kind, uint32_t width, uint32_t height, uint32_t row_bytes,
    uint32_t format, uint32_t offset)
{
	lck_mtx_lock(&mali_lock);
	for (int i = 0; i < MALI_RECENT; i++) {
		if (mali_recent[i].address == address && mali_recent[i].size != 0) {
			mali_recent[i].kind = kind;
			mali_recent[i].width = width;
			mali_recent[i].height = height;
			mali_recent[i].row_bytes = row_bytes;
			mali_recent[i].format = format;
			mali_recent[i].offset = offset;
		}
	}
	lck_mtx_unlock(&mali_lock);
}

static void
say_kind(int i)
{
	if (mali_recent[i].kind == 2) {
		say("mali:     an IOSurface %ux%u, %u bytes a row, format %#x, from byte %u\n", mali_recent[i].width,
		    mali_recent[i].height, mali_recent[i].row_bytes, mali_recent[i].format, mali_recent[i].offset);
	} else {
		say("mali:     %s\n", mali_recent[i].kind == 1 ? "a panfrost BO" : "made by nothing that said");
	}
}

/* with mali_lock held */
static void
describe_address(uint64_t address)
{
	int below = -1;

	for (int i = 0; i < MALI_RECENT; i++) {
		if (mali_recent[i].size == 0) {
			continue;
		}
		if (address >= mali_recent[i].address && address < mali_recent[i].address + mali_recent[i].size) {
			say("mali:   the fault is %#llx into a buffer of %#llx bytes at %#llx, %s\n",
			    address - mali_recent[i].address, mali_recent[i].size, mali_recent[i].address,
			    mali_recent[i].freed ? "FREED already" : "still there (a page not entered?)");
			say_kind(i);
			return;
		}
		if (mali_recent[i].address <= address && (below < 0 || mali_recent[i].address > mali_recent[below].address)) {
			below = i;
		}
	}
	if (below >= 0) {
		say("mali:   the fault is %#llx past the end of a buffer of %#llx bytes at %#llx (%s)\n",
		    address - (mali_recent[below].address + mali_recent[below].size), mali_recent[below].size,
		    mali_recent[below].address, mali_recent[below].freed ? "freed" : "live");
		say_kind(below);
	} else {
		say("mali:   the fault is in no buffer of the last %u\n", MALI_RECENT);
	}
}

/* the last job that did not finish, said again every minute */
static struct {
	uint32_t count, slot, raw, status, mmu, fault;
	uint64_t chain, fault_address, walk[4];
} last_failure;

bool hakios_mali_ready(void);
bool
hakios_mali_ready(void)
{
	return reached >= 9;
}

/* Linux's DRM_PANFROST_PARAM_*, in its order, from the registers they come from */
bool hakios_mali_parameter(uint32_t which, uint64_t *value);
bool
hakios_mali_parameter(uint32_t which, uint64_t *value)
{
	static const uint16_t simple[] = {
		[5] = 0xe00,    /* STACK_PRESENT */
		[6] = 0x018, [7] = 0x01c, [8] = 0x004, [9] = 0x008, [10] = 0x00c, [11] = 0x010, [12] = 0x014,
		[13] = 0x0ac, [14] = 0x0a0, [15] = 0x0a4, [16] = 0x0a8, [17] = 0x300,
		[18] = 0x0b0, [19] = 0x0b4, [20] = 0x0b8, [21] = 0x0bc,
		[40] = 0x04c,   /* AFBC_FEATURES: 0 where the GPU has AFBC (Mesa's panfrost_query_afbc) */
	};

	if (!hakios_mali_ready()) {
		return false;
	}
	switch (which) {
	case 0:                                 /* GPU_PROD_ID */
		*value = gpu_id >> 16;
		return true;
	case 1:                                 /* GPU_REVISION */
		*value = gpu_id & 0xffff;
		return true;
	case 2:                                 /* SHADER_PRESENT, TILER_PRESENT, L2_PRESENT */
	case 3:
	case 4:
		*value = rd(mali_regs + 0x100 + (which - 2) * 0x10) | ((uint64_t)rd(mali_regs + 0x104 + (which - 2) * 0x10) << 32);
		return true;
	case 38:                                /* NR_CORE_GROUPS */
		*value = 1;
		return true;
	case 39:
		/*
		 * THREAD_TLS_ALLOC (0x310), never less than THREAD_MAX_THREADS: the Infinix's G52 answered 0 there,
		 * panfrost sized a spilling shader's stack by the threads, and the GPU, which gives each core more
		 * stacks than that, wrote past the end of it (25 October there).
		 */
		*value = rd(mali_regs + 0x310);
		if (*value < rd(mali_regs + 0x0a0)) {
			*value = rd(mali_regs + 0x0a0);
		}
		return true;
	default:
		if (which >= 22 && which <= 37) {       /* JS_FEATURES0..15 */
			*value = rd(mali_regs + 0x0c0 + (which - 22) * 4);
			return true;
		}
		if (which < sizeof(simple) / sizeof(simple[0]) && simple[which] != 0) {
			*value = rd(mali_regs + simple[which]);
			return true;
		}
		return false;
	}
}

/* `size` bytes of GPU addresses for a buffer (`executable`: it may hold a shader); 0: none left */
uint64_t hakios_mali_address(uint64_t size, bool executable);
uint64_t
hakios_mali_address(uint64_t size, bool executable)
{
	uint64_t address;

	lck_mtx_lock(&mali_lock);
	address = next_address;
	if (size >= (2ull << 20)) {
		address = (address + (2ull << 20) - 1) & ~((2ull << 20) - 1);
	}
	if (executable && ((address & 0xffffffffull) == 0 || (address >> 32) != ((address + size - 1) >> 32))) {
		/* the next 4 GB, from 64 KB into it (2 MB for a buffer that big: still at a multiple of 2 MB) */
		address = ((address >> 32) + 1) << 32 | (size >= (2ull << 20) ? (2ull << 20) : 0x10000);
	}
	if (size > (4ull << 30) - 0x20000 && executable) {
		address = 0;
	} else if (address + size > GPU_ADDRESS_END) {
		address = 0;
	} else {
		next_address = address + ((size + 0xffff) & ~0xffffull) + 0x10000;
		mali_recent[mali_recent_next % MALI_RECENT].address = address;
		mali_recent[mali_recent_next % MALI_RECENT].size = size;
		mali_recent[mali_recent_next % MALI_RECENT].freed = 0;
		mali_recent[mali_recent_next % MALI_RECENT].kind = 0;
		mali_recent_next++;
	}
	lck_mtx_unlock(&mali_lock);
	return address;
}

bool hakios_mali_map(uint64_t gpu, uint64_t phys);
bool
hakios_mali_map(uint64_t gpu, uint64_t phys)
{
	bool done;

	lck_mtx_lock(&mali_lock);
	done = map_page(gpu, phys);
	lck_mtx_unlock(&mali_lock);
	return done;
}

/* address space 0 set up again from the top, with the GPU idle (no job runs while mali_job_lock is held) */
static void
as0_update_idle(void)
{
	lck_mtx_lock(&mali_job_lock);
	lck_mtx_lock(&mali_lock);
	if (!as0_update()) {
		say("mali: address space 0 did not take the UPDATE (status %#x)\n", rd(mali_regs + AS_BASE(0) + AS_STATUS));
	}
	lck_mtx_unlock(&mali_lock);
	lck_mtx_unlock(&mali_job_lock);
}

/* a buffer's entries are all in: the MMU told, as walk_modes[mali_walk] has it */
void hakios_mali_mapped(uint64_t gpu, uint64_t size);
void
hakios_mali_mapped(uint64_t gpu, uint64_t size)
{
	switch (walk_modes[mali_walk].after) {
	case AFTER_NOTHING:
		break;
	case AFTER_FLUSH:
		lck_mtx_lock(&mali_lock);
		if (!as0_flush(gpu, size)) {
			say("mali: the MMU did not take the flush for %#llx..%#llx (status %#x)\n", gpu, gpu + size,
			    rd(mali_regs + AS_BASE(0) + AS_STATUS));
		}
		lck_mtx_unlock(&mali_lock);
		break;
	default:
		as0_update_idle();
		break;
	}
}

/* the entries of a buffer taken out, and the MMU told (its TLB may hold them) */
void hakios_mali_unmap(uint64_t gpu, uint64_t size);
void
hakios_mali_unmap(uint64_t gpu, uint64_t size)
{
	lck_mtx_lock(&mali_lock);
	for (int i = 0; i < MALI_RECENT; i++) {
		if (mali_recent[i].address == gpu && mali_recent[i].size != 0) {
			mali_recent[i].freed = 1;
		}
	}
	for (uint64_t at = gpu; at < gpu + size; at += 4096) {        /* the GPU's pages, not the kernel's 16 KB */
		uint64_t *entry = pt_entry(at, false);

		if (entry != NULL && *(volatile uint64_t *)entry != 0) {
			pt_set(entry, 0);
		}
	}
	if (walk_modes[mali_walk].after == AFTER_FLUSH) {
		(void)as0_flush(gpu, size);
		lck_mtx_unlock(&mali_lock);
		return;
	}
	lck_mtx_unlock(&mali_lock);
	as0_update_idle();                      /* entries taken out: the TLB may hold them */
}

/*
 * With mali_lock held: the entries of each level for GPU address `gpu`, as far as there are tables -- read
 * through the tables' uncached view, so as memory holds them, where the walker reads. The first level without
 * a valid entry, or 4 when all four are there.
 */
static int
walk_tables(uint64_t gpu, uint64_t walk[4])
{
	volatile uint64_t *table = pt_top;
	int missing = 4;

	for (int level = 0; level < 4; level++) {
		walk[level] = table == NULL ? 0 : table[(gpu >> (39 - 9 * level)) & 511];
		if (!(walk[level] & 1) && missing == 4) {
			missing = level;
		}
		table = table != NULL && (walk[level] & 1) && level < 3 ? pt_view(walk[level] & PTE_ADDRESS) : NULL;
	}
	return missing;
}

static uint32_t jobs_said;                      /* of the first jobs, how many said where their chain is */

static bool mali_power_cores(vm_offset_t mali);

/*
 * One job chain from GPU address `chain`, run to its end: fragment jobs on slot 0, the rest on slot 1 (Linux's
 * panfrost). 0 when it finished; otherwise the slot's status, or 0xff for no answer within a second -- and then
 * the GPU is reset and set up again, so the next one finds it working.
 */
#define JS0     JS_BASE(0)
#define JS1     JS_BASE(1)
uint32_t hakios_mali_submit(uint64_t chain, bool fragment);
uint32_t
hakios_mali_submit(uint64_t chain, bool fragment)
{
	uint32_t slot = fragment ? 0 : 1, js = fragment ? JS0 : JS1, raw, status = 0;
	bool finished;

	lck_mtx_lock(&mali_job_lock);
	lck_mtx_lock(&mali_lock);
	if (jobs_said < 24) {
		/* the first jobs: where each chain is in memory, its page's address with it (8 November: which go) */
		uint64_t walk[4];
		int missing = walk_tables(chain, walk);

		jobs_said++;
		say("mali: job %u: chain %#llx on slot %u; in memory %#llx %#llx %#llx %#llx%s\n", jobs_said, chain, slot,
		    walk[0], walk[1], walk[2], walk[3], missing == 4 ? "" : " -- NOT ALL THERE");
	}
	wr(mali_regs + JOB_IRQ_CLEAR, (1u << slot) | (1u << (slot + 16)));
	wr(mali_regs + MMU_IRQ_CLEAR, 1);               /* no fault of before to end wait_job at once */
	wr(mali_regs + js + JS_HEAD_NEXT_LO, (uint32_t)chain);
	wr(mali_regs + js + JS_HEAD_NEXT_HI, (uint32_t)(chain >> 32));
	wr(mali_regs + js + JS_AFFINITY_NEXT_LO, shader_mask);
	wr(mali_regs + js + JS_AFFINITY_NEXT_HI, 0);
	wr(mali_regs + js + JS_CONFIG_NEXT, JS_CONFIG_VALUE);
	wr(mali_regs + js + JS_COMMAND_NEXT, JS_COMMAND_START);
	lck_mtx_unlock(&mali_lock);
	finished = wait_job(JOB_IRQ_RAWSTAT, (1u << slot) | (1u << (slot + 16)), 1u << slot, 1000);
	lck_mtx_lock(&mali_lock);
	if (!finished) {
		vm_offset_t as = mali_regs + AS_BASE(0);

		raw = rd(mali_regs + JOB_IRQ_RAWSTAT);
		status = (raw & (1u << (slot + 16))) ? rd(mali_regs + js + JS_STATUS) : 0xff;
		last_failure.count++;
		last_failure.slot = slot;
		last_failure.raw = raw;
		last_failure.status = rd(mali_regs + js + JS_STATUS);
		last_failure.mmu = rd(mali_regs + MMU_IRQ_RAWSTAT);
		last_failure.fault = rd(as + AS_FAULTSTATUS);
		last_failure.fault_address = rd(as + AS_FAULTADDRESS_LO) | ((uint64_t)rd(as + AS_FAULTADDRESS_HI) << 32);
		last_failure.chain = chain;
		int missing = walk_tables(last_failure.fault_address, last_failure.walk);

		say("mali: a job chain at %#llx on slot %u did not finish: interrupts %#x, status %#x, MMU %#x, fault %#x at "
		    "%#llx\n", chain, slot, raw, last_failure.status, last_failure.mmu, last_failure.fault,
		    last_failure.fault_address);
		if (last_failure.fault != 0) {
			describe_address(last_failure.fault_address);
			/* what memory holds for it, where the walker reads: the verdict between the two sides */
			say("mali:   in memory: %#llx %#llx %#llx %#llx -- %s (fault level %u); entries that read back "
			    "wrong so far: %u\n", last_failure.walk[0], last_failure.walk[1], last_failure.walk[2],
			    last_failure.walk[3], missing == 4 ? "EVERY LEVEL THERE: the GPU did not read what memory holds" :
			    missing == 0 ? "level 0 missing in memory" : missing == 1 ? "level 1 missing in memory" :
			    missing == 2 ? "level 2 missing in memory" : "level 3 missing in memory",
			    last_failure.fault & 7, pt_bad_writes);
			/* and what address space 0 is set to at the fault: ours, unless something reset the GPU */
			say("mali:   address space 0 at the fault: transtab %#x%08x (ours %#llx), transcfg %#x (ours %#x)\n",
			    rd(mali_regs + AS_BASE(0) + AS_TRANSTAB_HI), rd(mali_regs + AS_BASE(0) + AS_TRANSTAB_LO),
			    pt_top_phys, rd(mali_regs + AS_BASE(0) + AS_TRANSCFG_LO), mali_transcfg);
		}
		if (!(raw & (1u << (slot + 16)))) {
			wr(mali_regs + js + JS_COMMAND, JS_COMMAND_HARD_STOP);
			delay(1000);
		}
		/* a soft reset, the cores and address space 0 as they were: what the next job needs */
		if (!mali_power_cores(mali_regs) || !as0_update()) {
			say("mali: the GPU did not come back after the failed job\n");
		}
	}
	wr(mali_regs + JOB_IRQ_CLEAR, (1u << slot) | (1u << (slot + 16)));
	lck_mtx_unlock(&mali_lock);
	lck_mtx_unlock(&mali_job_lock);
	return status;
}

/*
 * The jobs in a queue, run by a thread of their own: a submission returns at once with the job's number, and
 * whoever needs a job done waits for that number (hakios_mali_wait). Run one by one in the order given, which is
 * the order panfrost needs -- a pass's vertex and tiler chain before its fragment chain, a pass before the next
 * that reads it (the Infinix's, since 24 October there).
 */
#define MALI_QUEUE      64
static struct {
	uint64_t chain, seq, queued;
	bool fragment;
} mali_queue[MALI_QUEUE];
static unsigned mali_queue_head, mali_queue_count;
static uint64_t mali_queued_seq, mali_done_seq;
static bool mali_worker_started;
static uint64_t mali_busy[2], mali_jobs[2];     /* since the last status line: vertex and tiler, fragment */
static LCK_MTX_DECLARE(mali_queue_lock, &mali_lock_group);

static void
mali_worker(__unused void *parameter, __unused wait_result_t result)
{
	for (;;) {
		uint64_t chain, seq, began, ns;
		bool fragment;

		lck_mtx_lock(&mali_queue_lock);
		while (mali_queue_count == 0) {
			lck_mtx_sleep(&mali_queue_lock, LCK_SLEEP_DEFAULT, (event_t)&mali_queue_count, THREAD_UNINT);
		}
		chain = mali_queue[mali_queue_head].chain;
		seq = mali_queue[mali_queue_head].seq;
		fragment = mali_queue[mali_queue_head].fragment;
		lck_mtx_unlock(&mali_queue_lock);

		began = mach_absolute_time();
		if (hakios_mali_submit(chain, fragment) != 0) {
			OSIncrementAtomic((SInt32 *)&gMaliFailed);
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);

		lck_mtx_lock(&mali_queue_lock);
		mali_busy[fragment] += ns;
		mali_jobs[fragment]++;
		mali_queue_head = (mali_queue_head + 1) % MALI_QUEUE;
		mali_queue_count--;
		mali_done_seq = seq;
		lck_mtx_unlock(&mali_queue_lock);
		wakeup((caddr_t)&mali_done_seq);
		wakeup((caddr_t)&mali_queue_head);      /* (room in the queue) */
	}
}

/* a job chain into the queue: its number */
uint64_t hakios_mali_enqueue(uint64_t chain, bool fragment);
uint64_t
hakios_mali_enqueue(uint64_t chain, bool fragment)
{
	uint64_t seq;
	unsigned at;

	lck_mtx_lock(&mali_queue_lock);
	if (!mali_worker_started) {
		thread_t thread;

		if (kernel_thread_start(mali_worker, NULL, &thread) == KERN_SUCCESS) {
			thread_set_thread_name(thread, "the Mali's jobs");
			thread_deallocate(thread);
			mali_worker_started = true;
		}
	}
	while (mali_queue_count == MALI_QUEUE) {
		lck_mtx_sleep(&mali_queue_lock, LCK_SLEEP_DEFAULT, (event_t)&mali_queue_head, THREAD_UNINT);
	}
	seq = ++mali_queued_seq;
	at = (mali_queue_head + mali_queue_count) % MALI_QUEUE;
	mali_queue[at].chain = chain;
	mali_queue[at].fragment = fragment;
	mali_queue[at].seq = seq;
	mali_queue[at].queued = mach_absolute_time();
	mali_queue_count++;
	lck_mtx_unlock(&mali_queue_lock);
	wakeup((caddr_t)&mali_queue_count);
	return seq;
}

/* until job `seq` is done: true when it is; with timeout 0 only a look */
bool hakios_mali_wait(uint64_t seq, uint64_t timeout_ns);
bool
hakios_mali_wait(uint64_t seq, uint64_t timeout_ns)
{
	uint64_t deadline;
	bool done;

	if (timeout_ns > 10ull * NSEC_PER_SEC) {
		timeout_ns = 10ull * NSEC_PER_SEC;     /* (an "infinite" one, INT64_MAX, would wrap) */
	}
	nanoseconds_to_absolutetime(timeout_ns, &deadline);
	deadline += mach_absolute_time();
	lck_mtx_lock(&mali_queue_lock);
	while (mali_done_seq < seq && timeout_ns != 0 && mach_absolute_time() < deadline) {
		lck_mtx_sleep_deadline(&mali_queue_lock, LCK_SLEEP_DEFAULT, (event_t)&mali_done_seq, THREAD_UNINT, deadline);
	}
	done = mali_done_seq >= seq;
	lck_mtx_unlock(&mali_queue_lock);
	return done;
}

/* this processor's cache over a buffer's memory, cleaned and invalidated (the GPU does not see it otherwise) */
void hakios_mali_to_memory(const void *start, uint64_t size);
void
hakios_mali_to_memory(const void *start, uint64_t size)
{
	to_memory(start, (vm_size_t)size);
}

/* step 9's minute: how it goes, where the log keeps it */
static void
mali_status(void)
{
	uint64_t busy[2], jobs[2];

	lck_mtx_lock(&mali_queue_lock);
	busy[0] = mali_busy[0];
	busy[1] = mali_busy[1];
	jobs[0] = mali_jobs[0];
	jobs[1] = mali_jobs[1];
	mali_busy[0] = mali_busy[1] = mali_jobs[0] = mali_jobs[1] = 0;
	lck_mtx_unlock(&mali_queue_lock);
	say("mali: step 9: %u clients, %u buffers, %u job chains (%u failed), %u pictures shown; mali_test says %u%s; "
	    "the last minute: vertex and tiler %llu jobs %llu ms, fragment %llu jobs %llu ms\n", gMaliClients, gMaliBuffers,
	    gMaliSubmits, gMaliFailed, gMaliShown, user_said, user_said == 1 ? " (a program ran a job)" : "", jobs[0],
	    busy[0] / 1000000, jobs[1], busy[1] / 1000000);
	lck_mtx_lock(&kept_lock);
	for (uint32_t i = kept_next > KEPT_LINES ? kept_next - KEPT_LINES : 0; i < kept_next; i++) {
		say("kept: %s\n", kept_lines[i % KEPT_LINES]);
	}
	lck_mtx_unlock(&kept_lock);
	if (gl_said != 0) {
		say("mali: gl_test drew on %s; %u%% of the picture inside the triangle (26%% by geometry); the middle pixel "
		    "red %u green %u blue %u alpha %u\n", gl_said / 1000 == 1 ? "THE MALI" : "the processor", gl_said % 1000,
		    gl_middle & 0xff, (gl_middle >> 8) & 0xff, (gl_middle >> 16) & 0xff, gl_middle >> 24);
	}
	if (last_failure.count != 0) {
		say("mali: the last of %u unfinished: slot %u, chain at %#llx, interrupts %#x, slot status %#x, MMU "
		    "interrupts %#x, fault status %#x at %#llx; the tables for it: %#llx %#llx %#llx %#llx\n",
		    last_failure.count, last_failure.slot, last_failure.chain, last_failure.raw, last_failure.status,
		    last_failure.mmu, last_failure.fault, last_failure.fault_address, last_failure.walk[0],
		    last_failure.walk[1], last_failure.walk[2], last_failure.walk[3]);
	}
}

/*
 * Step 8b: entries written now, with the address space long in use -- as every buffer of a program's is. On 8
 * November, with the tables uncached, programs' jobs faulted at levels 2 and 3 on entries memory held (every
 * level there, walked where the walker reads), at the same GPU addresses as on the boots before with the
 * tables elsewhere: L2 index 128 (mali_test's buffer, 0x10000000), L2 129 (the tiler heap, 0x103e5580), L3
 * 224 under L2 199 (the picture, 0x18ee00c0) -- while L3 257 under L2 199 (gl_test's job chain, 0x18f01000)
 * went through. Here step 8's test page, which the GPU writes, is entered anew at those same table positions
 * in a gigabyte of its own, at a late L2 index of step 7's own table, and as a late page in step 7's
 * last-level table; a WRITE_VALUE job (step 8's) writes a word of it through each. Once for every way of
 * walk_modes, each in a gigabyte of its own (L1 index 1 to 4), the MMU told after each entry as that way has
 * it. A failed probe is stopped, the GPU reset and address space 0 set up again, as for a program's. Step 9
 * gets the first way, in the order the region flush with write-back, the Infinix's UPDATE, its
 * mali_fastmap, this port's through step 8, that wrote every probe -- or, with none, the one that wrote most; boot-arg
 * mali_walk=0..3 that way regardless.
 */
static const struct {
	uint64_t va;                            /* its place within a round's own gigabyte */
	const char *what;
} probes[] = {
	{ 0x01200000, "L2 9, a new last-level table" },
	{ 0x10000000, "L2 128, a new last-level table: mali_test's buffer's place" },
	{ 0x103e5000, "L2 129, L3 485: the tiler heap's fault's place" },
	{ 0x18ee0000, "L2 199, L3 224: the picture's fault's place" },
	{ 0x18f01000, "L2 199, L3 257: gl_test's job chain's place (it went through)" },
};

/* step 8b, with nothing else running: the MMU told of entries changed at `va`, as `after` has it */
static void
probe_tell(int after, uint64_t va)
{
	if (after == AFTER_FLUSH) {
		(void)as0_flush(va, 4096);
	} else if (after == AFTER_UPDATE) {
		(void)as0_update();
	}
}

/* one probe: the test page entered at `va`, a job writing `value` into its word `word` through it */
static bool
mali_probe(int after, uint64_t va, unsigned word, uint32_t value, const char *what)
{
	volatile uint32_t *header = (volatile uint32_t *)job_page, *target = (volatile uint32_t *)test_page;
	vm_offset_t js = mali_regs + JS_BASE(JOB_SLOT), as = mali_regs + AS_BASE(0);
	uint32_t raw = 0, mmu = 0, fault = 0;
	uint64_t fault_address, walk[4], *entry;
	unsigned t;
	int missing;
	bool done, wrote;

	if (!map_page(va, kvtophys((vm_offset_t)test_page))) {
		say("mali: step 8b: %s at %#llx: not entered (no table memory)\n", what, va);
		return false;
	}
	probe_tell(after, va);
	missing = walk_tables(va, walk);
	target[word] = 0x50524f42;                      /* "PROB": what is there before */
	to_memory(test_page, 4096);
	memset((void *)job_page, 0, 4096);
	header[4] = (JOB_TYPE_WRITE_VALUE << 1) | (1u << 16);
	job_page[4] = va + 4 * word;
	header[10] = WRITE_VALUE_IMMEDIATE32;
	job_page[6] = value;
	to_memory(job_page, 4096);
	wr(mali_regs + JOB_IRQ_CLEAR, 0xffffffff);
	wr(mali_regs + MMU_IRQ_CLEAR, 0xffffffff);
	wr(js + JS_HEAD_NEXT_LO, (uint32_t)JOB_VA);
	wr(js + JS_HEAD_NEXT_HI, (uint32_t)(JOB_VA >> 32));
	wr(js + JS_AFFINITY_NEXT_LO, rd(mali_regs + SHADER_PRESENT_LO));
	wr(js + JS_AFFINITY_NEXT_HI, 0);
	wr(js + JS_CONFIG_NEXT, JS_CONFIG_VALUE);
	wr(js + JS_COMMAND_NEXT, JS_COMMAND_START);
	for (t = 0; t < 100000; t += 10) {
		raw = rd(mali_regs + JOB_IRQ_RAWSTAT);
		mmu = rd(mali_regs + MMU_IRQ_RAWSTAT);
		if ((raw & ((1u << JOB_SLOT) | (1u << (16 + JOB_SLOT)))) || (mmu & 1)) {
			break;
		}
		delay(10);
	}
	fault = rd(as + AS_FAULTSTATUS);
	fault_address = rd(as + AS_FAULTADDRESS_LO) | ((uint64_t)rd(as + AS_FAULTADDRESS_HI) << 32);
	done = (raw & (1u << JOB_SLOT)) != 0;
	if (!done) {
		if (!(raw & (1u << (16 + JOB_SLOT)))) {
			wr(js + JS_COMMAND, JS_COMMAND_HARD_STOP);
			delay(1000);
		}
		if (!mali_power_cores(mali_regs) || !as0_update()) {
			say("mali: step 8b: the GPU did not come back after the probe\n");
		}
	}
	wr(mali_regs + JOB_IRQ_CLEAR, 0xffffffff);
	wr(mali_regs + MMU_IRQ_CLEAR, 0xffffffff);
	/* the word read where the GPU wrote it */
	for (uintptr_t line = (uintptr_t)test_page; line < (uintptr_t)test_page + 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	wrote = target[word] == value;
	say("mali: step 8b: %s at %#llx: %s -- %s in %u us, MMU %#x, fault %#x at %#llx; in memory %#llx %#llx %#llx "
	    "%#llx%s\n", what, va, wrote ? "WRITTEN" : "not written", done ? "done" : "failed", t, mmu, fault,
	    fault_address, walk[0], walk[1], walk[2], walk[3], missing == 4 ? "" : " -- NOT ALL THERE");
	/* the page out of that place again (an entry taken out is never "nothing"); its tables stay */
	if ((entry = pt_entry(va, false)) != NULL) {
		pt_set(entry, 0);
		probe_tell(after == AFTER_FLUSH ? AFTER_FLUSH : AFTER_UPDATE, va);
	}
	return wrote;
}

/* step 8b: every probe in every way of walk_modes; the way step 9 has */
static void
mali_late_probes(void)
{
	/*
	 * The first that writes every probe wins. 13 November: ways 2 and 3 wrote all seven, 0 and 1 four (the
	 * uncached walk was what failed), and with way 2 CoreAnimation drew on the Mali; 3 goes first now, as its
	 * region flush does not wait for the GPU to be idle as an UPDATE does at every buffer entered.
	 */
	static const unsigned order[WALK_MODES] = { 3, 2, 1, 0 };
	unsigned written[WALK_MODES], of = sizeof(probes) / sizeof(probes[0]) + 2, best = order[0];
	bool found = false;

	for (unsigned m = 0; m < WALK_MODES; m++) {
		unsigned word = 400 + 10 * m;
		uint32_t value = 0xb0b00000u | (m << 8);
		uint64_t gigabyte = (uint64_t)(m + 1) << 30;            /* L1 index m + 1: tables of its own */

		written[m] = 0;
		mali_transcfg = walk_modes[m].transcfg;
		if (!as0_update()) {
			say("mali: step 8b: way %u: address space 0 did not take transcfg %#x\n", m, mali_transcfg);
			continue;
		}
		say("mali: step 8b: way %u: %s, transcfg %#x\n", m, walk_modes[m].name,
		    rd(mali_regs + AS_BASE(0) + AS_TRANSCFG_LO));
		for (unsigned i = 0; i < sizeof(probes) / sizeof(probes[0]); i++) {
			written[m] += mali_probe(walk_modes[m].after, gigabyte + probes[i].va, word++, value++,
			    probes[i].what);
		}
		/* step 7's own tables: a late L2 index (127 down to 124), a late page of its last level (index 2 up) */
		written[m] += mali_probe(walk_modes[m].after, 0x0fe00000 - ((uint64_t)m << 21), word++, value++,
		    "a late L2 index of step 7's own table");
		written[m] += mali_probe(walk_modes[m].after, TEST_VA + 0x2000 + ((uint64_t)m << 12), word++, value++,
		    "a late page in step 7's own last-level table");
		say("mali: step 8b: way %u wrote %u of %u\n", m, written[m], of);
	}
	for (unsigned k = 0; k < WALK_MODES && !found; k++) {
		if (written[order[k]] == of) {
			best = order[k];
			found = true;
		}
	}
	for (unsigned k = 0; k < WALK_MODES && !found; k++) {
		if (written[order[k]] > written[best]) {
			best = order[k];
		}
	}
	mali_walk = mali_walk_arg < WALK_MODES ? mali_walk_arg : best;
	mali_transcfg = walk_modes[mali_walk].transcfg;
	if (!as0_update()) {
		say("mali: step 8b: address space 0 did not take the way chosen\n");
	}
	say("mali: step 8b: written %u, %u, %u, %u of %u in ways 0..3: step 9 has way %u%s -- %s (transcfg %#x)\n",
	    written[0], written[1], written[2], written[3], of, mali_walk,
	    mali_walk_arg < WALK_MODES ? " (boot-arg mali_walk)" : "", walk_modes[mali_walk].name,
	    rd(mali_regs + AS_BASE(0) + AS_TRANSCFG_LO));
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
	reached = 5;
	if (steps < 6) {
		goto out;
	}

	say("mali: step 6: soft reset, then L2, shader cores and tiler on (the Mali's own PWRON registers)\n");
	if (!mali_power_cores(ml_io_map(MALI_PHYS, MALI_SIZE))) {
		goto out;
	}
	reached = 6;
	if (steps < 7) {
		goto out;
	}

	say("mali: step 7: address space 0 of the GPU's MMU on tables of ours, a test page mapped\n");
	if (!mali_address_space(ml_io_map(MALI_PHYS, MALI_SIZE))) {
		goto out;
	}
	reached = 7;
	if (steps < 8) {
		goto out;
	}

	say("mali: step 8: the first jobs, every WRITE_VALUE type into the test page\n");
	if (!mali_first_job(mali_regs)) {
		goto out;
	}
	reached = 8;
	if (steps < 9) {
		goto out;
	}

	say("mali: step 8b: late entries at the places programs' jobs faulted, in four ways of walking and telling\n");
	mali_late_probes();

	gpu_id = rd(mali_regs + GPU_ID);
	shader_mask = rd(mali_regs + SHADER_PRESENT_LO);
	reached = 9;
	say("mali: step 9: THE GPU IS UP FOR PROGRAMS: the service HakiosMali (GPU_ID %#x, shader cores %#x)\n", gpu_id,
	    shader_mask);
	HakiosMaliStart();
	for (;;) {
		delay(60 * 1000 * 1000);
		mali_status();
	}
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
	(void)PE_parse_boot_argn("mali_flush", &mali_flush_all, sizeof(mali_flush_all));
	(void)PE_parse_boot_argn("mali_walk", &mali_walk_arg, sizeof(mali_walk_arg));
	if (kernel_thread_start(mali_thread, (void *)(uintptr_t)steps, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
