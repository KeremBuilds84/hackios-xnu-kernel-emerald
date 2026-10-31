#!/usr/bin/env bash
# emerald: after a test run, put the stock boot image back, boot Android and save the UEFI / loader /
# XNU log that survived in ramoops. Run it with the phone in fastboot (hold Volume down while it
# resets at the end of the run, or force it: Power + Volume down).
#
#   devices/emerald/log.sh            restore boot-backup.img, boot Android, save + summarise the log
#   devices/emerald/log.sh --again    the same, then flash out/emerald-boot.img again for the next run
#   RECOVERY=1 devices/emerald/log.sh  boot the recovery (vendor_boot's ramdisk on the stock kernel) instead of
#                                     Android: faster, its adb shell is root, and Android's own start is left out
#
# The log is read with root: either grant "Shell" root once in Magisk / KernelSU, or the script falls
# back to asking you to run one command in Termux.
set -u
cd "$(dirname "$(readlink -f "$0")")/../.."

BACKUP=${BACKUP:-$HOME/hackios/boot-backup.img}
LOGDIR=logs
mkdir -p "$LOGDIR"
OUT="$LOGDIR/uefi-$(date +%Y%m%d-%H%M%S).txt"

[ -f "$BACKUP" ] || { echo "no $BACKUP (set BACKUP=...)"; exit 1; }

echo ">> waiting for fastboot (hold Volume down while the phone resets)"
until fastboot devices | grep -q .; do sleep 1; done
if [ "${RECOVERY:-0}" = 1 ]; then
	# (there is no recovery partition here: the recovery is vendor_boot's ramdisk on boot's kernel, so the stock
	# boot image goes back all the same)
	fastboot flash boot "$BACKUP" && fastboot reboot recovery || exit 1
	echo ">> waiting for the recovery"
	adb wait-for-recovery
	sleep 2
	echo ">> reading ramoops"
	adb shell "mount -t pstore pstore /sys/fs/pstore 2>/dev/null; cat /sys/fs/pstore/console-ramoops*" > "$OUT" 2>/dev/null
else
	fastboot flash boot "$BACKUP" && fastboot reboot || exit 1

	echo ">> waiting for Android"
	adb wait-for-device
	until [ "$(adb shell getprop sys.boot_completed 2>/dev/null | tr -d '\r')" = 1 ]; do sleep 2; done

	echo ">> reading ramoops"
	adb shell su -c "cat /sys/fs/pstore/console-ramoops*" > "$OUT" 2>/dev/null
fi
if grep -aq XNULOADER "$OUT"; then
	:
elif [ "${RECOVERY:-0}" = 1 ]; then
	echo "!! nothing from the loader in the recovery's pstore ($(wc -c < "$OUT") bytes saved in $OUT)"
	exit 1
else
	echo "   adb shell has no root. In Termux run:"
	echo "     su -c 'cat /sys/fs/pstore/console-ramoops* > /sdcard/uefi-log.txt'"
	read -r -p "   press Enter when done " _
	adb pull /sdcard/uefi-log.txt "$OUT" >/dev/null || exit 1
fi

if ! grep -aq XNULOADER "$OUT"; then
	echo "!! $OUT has no XNULOADER line: Android was booted twice since the run and overwrote it"
	exit 1
fi

echo
echo "== $OUT =="
grep -a "Build at" "$OUT" | head -1
echo "-- SD --"
grep -aE "MsdcDxe|MsdcImplLib|^sd:" "$OUT" | head -60
echo "-- usb (as the bootloader left it) --"
grep -aE "^usb:|kernel> usb:" "$OUT" | head -10
echo "-- kernel --"
grep -aE "cpus=|processors running|Waiting on|root device|panic\(|HUNG" "$OUT" | head -20
echo "-- kernel> (driver lines copied while it ran) --"
grep -a "^kernel> " "$OUT" | head -80
echo
echo "send this file: $(pwd)/$OUT"

if [ "${1:-}" = --again ]; then
	adb reboot bootloader
	until fastboot devices | grep -q .; do sleep 1; done
	fastboot flash boot out/emerald-boot.img && fastboot reboot
fi
