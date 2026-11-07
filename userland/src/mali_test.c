/*
 * mali_test: the Mali through the kernel's HakiosMali service, the way Mesa's panfrost reaches it
 * (tools/mesa/hakios-drm), before there is any Mesa: open the service, ask a few parameters, make a
 * buffer, map it, write two jobs into it, submit them, and see the GPU's work in the buffer.
 *
 * The jobs are the smallest there are -- write a value: a 64-bit one, which the kernel's own first
 * jobs saw written (bsd/dev/hakios.mali.c, step 8), and a 32-bit one -- and the buffer is both the
 * jobs and the place they write to, at GPU addresses the kernel's page tables gave it. The job
 * descriptor is Valhall's (Mesa's genxml v9: every job 64-bit, no flag for it). Every step prints
 * what it got; the last line says whether the GPU did the work. From the Infinix's port's
 * mali_test (its Mali-G52), for emerald's Mali-G57 (kernel boot-arg mali=9).
 *
 * The request numbers and structures are Linux's panfrost ones (include/uapi/drm/panfrost_drm.h).
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <IOKit/IOKitLib.h>
#include <sys/sysctl.h>

struct drm_panfrost_get_param { uint32_t param, pad; uint64_t value; };
struct drm_panfrost_create_bo { uint32_t size, flags, handle, pad; uint64_t offset; };
struct drm_panfrost_submit {
	uint64_t jc, in_syncs;
	uint32_t in_sync_count, out_sync;
	uint64_t bo_handles;
	uint32_t bo_handle_count, requirements;
};
struct drm_panfrost_wait_bo { uint32_t handle, pad; int64_t timeout_ns; };
struct drm_gem_close { uint32_t handle, pad; };

static io_connect_t connection;

/* The outcome for the kernel too, which repeats it in its minute's line (kern.hakios.mali_user). */
static int
said(uint32_t what)
{
	sysctlbyname("kern.hakios.mali_user", NULL, NULL, &what, sizeof(what));
	return what == 1 ? 0 : 1;
}

static kern_return_t
call(uint32_t number, void *data, size_t size)
{
	size_t returned = size;

	return IOConnectCallStructMethod(connection, number, data, size, data, &returned);
}

/* a WRITE_VALUE job at byte `at` of the buffer, writing `value` (of `type`: 6 for 32 bits, 7 for 64) to byte `to` */
static void
write_job(volatile uint32_t *buffer, uint64_t gpu, unsigned at, unsigned to, uint32_t type, uint64_t value)
{
	volatile uint32_t *job = buffer + at / 4;

	for (unsigned i = 0; i < 32; i++) {
		job[i] = 0;
	}
	job[4] = (2u << 1) | (1u << 16);        /* the header: write value; job index 1; no next job */
	job[8] = (uint32_t)(gpu + to);          /* the payload: the address, */
	job[9] = (uint32_t)((gpu + to) >> 32);
	job[10] = type;                         /* ... the type, */
	job[12] = (uint32_t)value;              /* ... the value */
	job[13] = (uint32_t)(value >> 32);
}

/* one job chain from byte `at` of the buffer, waited for; the answer of the wait */
static kern_return_t
run(uint32_t handle, uint64_t gpu, unsigned at)
{
	struct drm_panfrost_submit submit;
	struct drm_panfrost_wait_bo wait;
	kern_return_t kr;

	__asm__ volatile ("dsb sy" ::: "memory");
	memset(&submit, 0, sizeof(submit));
	submit.jc = gpu + at;
	submit.bo_handles = (uint64_t)(uintptr_t)&handle;
	submit.bo_handle_count = 1;
	kr = call(0x40, &submit, sizeof(submit));
	if (kr != KERN_SUCCESS) {
		printf("mali_test: the submission was refused: %#x\n", kr);
		return kr;
	}
	memset(&wait, 0, sizeof(wait));
	wait.handle = handle;
	wait.timeout_ns = 2000000000;
	kr = call(0x41, &wait, sizeof(wait));
	printf("mali_test: job chain at %#llx: number %llu, waited for: %#x\n", (unsigned long long)(gpu + at),
	    (unsigned long long)submit.jc, kr);
	return kr;
}

int
main(void)
{
	io_service_t service;
	struct drm_panfrost_get_param param;
	struct drm_panfrost_create_bo bo;
	struct drm_gem_close close_bo;
	mach_vm_address_t where = 0;
	mach_vm_size_t size = 0;
	volatile uint32_t *buffer;
	kern_return_t kr;
	int wrote64, wrote32;

	setvbuf(stdout, NULL, _IONBF, 0);       /* every line out as it is printed: a crash must not take them along */
	printf("mali_test: started\n");
	service = IOServiceGetMatchingService(0, IOServiceMatching("HakiosMali"));
	if (service == 0) {
		printf("mali_test: there is no HakiosMali service (the kernel's boot-arg mali=9?)\n");
		return said(2);
	}
	kr = IOServiceOpen(service, mach_task_self(), 0, &connection);
	IOObjectRelease(service);
	if (kr != KERN_SUCCESS) {
		printf("mali_test: cannot open the service: %#x\n", kr);
		return said(3);
	}
	for (uint32_t which = 0; which < 5; which++) {
		memset(&param, 0, sizeof(param));
		param.param = which;
		kr = call(0x44, &param, sizeof(param));
		printf("mali_test: parameter %u = %#llx (%#x)\n", which, (unsigned long long)param.value, kr);
	}

	memset(&bo, 0, sizeof(bo));
	bo.size = 4096;
	bo.flags = 1;                           /* PANFROST_BO_NOEXEC */
	kr = call(0x42, &bo, sizeof(bo));
	printf("mali_test: a buffer: handle %u at GPU address %#llx (%#x)\n", bo.handle, (unsigned long long)bo.offset, kr);
	if (kr != KERN_SUCCESS) {
		return said(4);
	}
	kr = IOConnectMapMemory64(connection, bo.handle, mach_task_self(), &where, &size, kIOMapAnywhere);
	printf("mali_test: mapped at %#llx, %llu bytes (%#x)\n", (unsigned long long)where, (unsigned long long)size, kr);
	if (kr != KERN_SUCCESS) {
		return said(5);
	}
	buffer = (volatile uint32_t *)where;
	buffer[0x800 / 4] = buffer[0x804 / 4] = buffer[0x810 / 4] = 0;

	write_job(buffer, bo.offset, 0x000, 0x800, 7, 0x6d616c6936346269ull);      /* "mali64bi" */
	(void)run(bo.handle, bo.offset, 0x000);
	wrote64 = buffer[0x800 / 4] == 0x36346269u && buffer[0x804 / 4] == 0x6d616c69u;
	printf("mali_test: the 64-bit job says %#x; the words read %#x %#x%s\n", buffer[0], buffer[0x800 / 4],
	    buffer[0x804 / 4], wrote64 ? " -- THE GPU DID IT, FROM USER SPACE" : " -- not written");

	write_job(buffer, bo.offset, 0x100, 0x810, 6, 0x6d616c69u);                /* "mali" */
	(void)run(bo.handle, bo.offset, 0x100);
	wrote32 = buffer[0x810 / 4] == 0x6d616c69u;
	printf("mali_test: the 32-bit job says %#x; the word reads %#x%s\n", buffer[0x100 / 4], buffer[0x810 / 4],
	    wrote32 ? " -- written" : " -- not written");

	close_bo.handle = bo.handle;
	close_bo.pad = 0;
	IOConnectUnmapMemory64(connection, bo.handle, mach_task_self(), where);
	call(0x09, &close_bo, sizeof(close_bo));
	IOServiceClose(connection);
	return said(wrote64 || wrote32 ? 1 : 6);
}
