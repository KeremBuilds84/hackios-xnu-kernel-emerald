#!/bin/bash
# emerald: build what a run needs and pack it into out/emerald-boot.img, to flash to boot_a.
#
# usage: devices/emerald/build.sh          (from anywhere; works in the repository's top directory)
#   SKIP="kernel loader boot"   leave steps out (the usual: SKIP=kernel, with the kernel built by `make kernel`)
#   UEFI_FD=...                 the UEFI to use (default: Mu-Silicium's DEBUG build of emeraldPkg)
#   USB=1                       the loader stays and takes commands over USB (fastboot protocol: getvar product,
#                               oem run, get_staged log.txt ...) instead of running the kernel once; if the USB
#                               channel does not come up it runs once all the same
#   BOOT_OUT=...                the boot image's name (default out/emerald-boot.img; ./xl makes out/emerald-usb.img)
#   ROOT=userland/root.apfs     the small image in the boot image (md1), instead of \hackios\root.apfs off the microSD:
#                               a root.apfs just built by userland/build.sh (with fw-wifi/network in it, say) is
#                               used without copying it to the card
#
#   1. kernel   xnu/apply.sh, xnu-deps/setup.sh, xnu-build.sh  (needs theos + iPhoneOS16.5.sdk; LC_ALL=C)
#   2. loader   xnuloader/build.sh                             (makes xnuloader/identity.h if missing)
#   3. boot     xnuloader/mkpayload.py + mkxnuimg.py -> out/emerald-boot.img
# The iOS images are not in the boot image: the loader reads \hackios\system.apfs and root.apfs off the microSD.
set -e
cd "$(dirname "$(readlink -f "$0")")/../.."
die() { echo "emerald/build.sh: $*" >&2; exit 1; }
. devices/emerald/device.conf
export LC_ALL=C
skip() { [[ " ${SKIP:-} " == *" $1 "* ]]; }
mkdir -p out
K=xnu-src/xnu-8796.121.2/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837

if ! skip kernel; then
	[ -d xnu-src/xnu-8796.121.2 ] || xnu/apply.sh
	[ -x xnu-deps/host/bin/xnu-clang ] || xnu-deps/setup.sh
	# xnu/apply.sh copies xnu/files into the tree once, when it makes it: what a pull changed there since
	# would otherwise never reach the build (and a kernel with nothing to rebuild looked like a failed one).
	# cp -a keeps the times, so only the files git changed are newer than their objects.
	cp -a xnu/files/. xnu-src/xnu-8796.121.2/
	cp -p wifi/lx/src/lx_wpa.c wifi/lx/src/lx_wpa.h xnu-src/xnu-8796.121.2/bsd/dev/     # the WPA2 arithmetic hakios.connsys.c includes
	touch out/.kernel-start
	# the export check fails after the kernel is linked, on purpose (xnu/README.md): judge by the file
	./xnu-build.sh -j"$(nproc)" -k > out/kernel-build.log 2>&1 || true
	# (a compiler's or the linker's "error:"; make's own "*** ... Error" lines include the export check's)
	if grep -qE "error:|symbol\(s\) not found" out/kernel-build.log || [ ! -f $K ]; then
		die "kernel build failed, see out/kernel-build.log"
	fi
	if [ $K -nt out/.kernel-start ]; then
		echo "build: kernel $(stat -c %s $K) bytes"
	else
		echo "build: kernel unchanged, $(stat -c %s $K) bytes (nothing in it to rebuild)"
	fi
fi

if ! skip loader; then
	xnuloader/build.sh > /dev/null && echo "build: loader xnuloader/loader.efi"
fi

if ! skip boot; then
	L=xnuloader/loader.efi
	[ -f $L ] || die "no $L: build the loader (drop loader from SKIP)"
	[ -f $K ] || die "no $K: build the kernel (make kernel, or drop kernel from SKIP)"
	UEFI_FD=${UEFI_FD:-Mu-Silicium/Build/emeraldPkg/DEBUG_CLANGPDB/FV/SILICIUM_UEFI.fd}
	[ -f "$UEFI_FD" ] || die "no $UEFI_FD: build the UEFI (devices/emerald/README.md) or set UEFI_FD"
	echo "build: kernel sha256 $(sha256sum $K | cut -c1-16)..."
	# one-shot: loader, kernel and arguments together; the loader runs the kernel for DEFAULT_SECS
	# (iOS from the microSD), copies the log into ramoops, then resets
	[ -z "${ROOT:-}" ] || [ -f "$ROOT" ] || die "no $ROOT: build it (userland/build.sh) or leave ROOT out"
	[ -z "${ROOT:-}" ] || echo "build: the small image is $ROOT ($(stat -c %s "$ROOT") bytes), not the card's"
	python3 xnuloader/mkpayload.py -o out/emerald-payload.bin loader.efi=$L kernel=$K ${ROOT:+ramdisk=$ROOT} \
		--cmdline "loader_return_after=$DEFAULT_SECS epoch=$(date +%s) ${VERBOSE:+-v }$BOOTARGS" ${SWEEP:+--sweep} \
		${USB:+--usb} > /dev/null
	FD_BASE=$FD_BASE FD_SIZE=$FD_SIZE PAYLOAD_BASE=$PAYLOAD_BASE UEFI_FD=$UEFI_FD DTB=$DTB UEFI_TARGET=$UEFI_TARGET \
		BOOT_HEADER=$BOOT_HEADER APPEND_DTB=$APPEND_DTB BOOT_OS_VERSION=$BOOT_OS_VERSION \
		BOOT_OS_PATCH_LEVEL=$BOOT_OS_PATCH_LEVEL python3 mkxnuimg.py -p out/emerald-payload.bin -o ${BOOT_OUT:-out/emerald-boot.img}
	echo "build: ${BOOT_OUT:-out/emerald-boot.img} -- adb reboot bootloader; fastboot flash boot ${BOOT_OUT:-out/emerald-boot.img}; fastboot reboot"
fi
