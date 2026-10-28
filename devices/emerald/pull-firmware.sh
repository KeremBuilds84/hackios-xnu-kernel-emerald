#!/bin/bash
# emerald: pull the phone's own firmware and the facts about it out of its Android, into fw-emerald/ at
# the top of the repository (never committed: it is the vendor's). The phone is on adb, in Android.
#
#   fw-emerald/vendor-firmware/    all of /vendor/firmware: Wi-Fi/Bluetooth (CONNSYS: WIFI_RAM_CODE_*,
#                                  *_patch_mcu_*, WMT_*), audio (SCP/ADSP), touch, camera, ...
#   fw-emerald/etc/                /vendor/etc/wifi, /vendor/etc/firmware, /odm/firmware when there
#   fw-emerald/root/               with root only: the device tree as booted (fdt), the Wi-Fi/Bluetooth
#                                  calibration and MAC in NVRAM (/mnt/vendor/nvdata/APCFG/APRDEB)
#   fw-emerald/manifest.txt        what is what: the Wi-Fi-related files, properties, loaded modules
#
# Root: grant "Shell" root once in Magisk / KernelSU, or the script asks for one command in Termux.
set -u
cd "$(dirname "$(readlink -f "$0")")/../.."
OUT=fw-emerald
mkdir -p $OUT/etc
adb get-state >/dev/null || { echo "pull-firmware.sh: no phone on adb"; exit 1; }

echo ">> /vendor/firmware"
# file by file: a pull of the whole directory stops at the first file it may not read, and leaves nothing
mkdir -p $OUT/vendor-firmware
failed=0
for f in $(adb shell 'ls /vendor/firmware' | tr -d '\r'); do
	adb pull "/vendor/firmware/$f" $OUT/vendor-firmware/ >/dev/null 2>&1 || failed=$((failed + 1))
done
echo "   $(find $OUT/vendor-firmware -type f | wc -l) files, $failed not readable without root"

echo ">> /vendor/etc/wifi, /vendor/etc/firmware, /odm/firmware"
for d in /vendor/etc/wifi /vendor/etc/firmware /odm/firmware; do
	adb pull $d $OUT/etc/ >/dev/null 2>&1 && echo "   $d"
done

echo ">> with root: the device tree and NVRAM (Wi-Fi/Bluetooth calibration, MAC)"
ROOTCMD='rm -rf /sdcard/emerald-fw; mkdir -p /sdcard/emerald-fw; cp /sys/firmware/fdt /sdcard/emerald-fw/emerald.dtb; tar -C /mnt/vendor/nvdata -cf /sdcard/emerald-fw/nvdata-aprdeb.tar APCFG/APRDEB 2>/dev/null; ls -la /mnt/vendor/nvdata/APCFG/APRDEB > /sdcard/emerald-fw/aprdeb.txt 2>&1; cp -r /vendor/firmware /sdcard/emerald-fw/vendor-firmware; chmod -R a+r /sdcard/emerald-fw'
if adb shell su -c "'$ROOTCMD'" >/dev/null 2>&1 && adb shell ls /sdcard/emerald-fw/vendor-firmware >/dev/null 2>&1; then
	:
else
	echo "   adb shell has no root. In Termux run:"
	echo "     su -c '$ROOTCMD'"
	read -r -p "   press Enter when done (or Enter to skip) " _
fi
rm -rf $OUT/root; adb pull /sdcard/emerald-fw $OUT/ >/dev/null 2>&1 && mv $OUT/emerald-fw $OUT/root && echo "   $(ls $OUT/root | tr '\n' ' ')" ||
	echo "   nothing pulled (no root): the rest still helps"
# /vendor/firmware as root copied it (its files are not readable to adb's own user)
if [ -d $OUT/root/vendor-firmware ]; then
	rm -rf $OUT/vendor-firmware && mv $OUT/root/vendor-firmware $OUT/vendor-firmware
	echo "   /vendor/firmware through root: $(find $OUT/vendor-firmware -type f | wc -l) files"
fi
adb shell su -c "'rm -rf /sdcard/emerald-fw'" >/dev/null 2>&1 || adb shell rm -rf /sdcard/emerald-fw >/dev/null 2>&1

echo ">> manifest"
{
	echo "== $(date) =="
	echo "-- properties"
	adb shell getprop | grep -iE "ro.product.(model|device|board)|ro.hardware|ro.board.platform|ro.build.fingerprint|ro.vendor.(wlan|wifi|connsys|mtk_wlan|bt|wmt)|wifi|wlan|connsys|wmt" | tr -d '\r'
	echo "-- Wi-Fi / Bluetooth / CONNSYS firmware"
	find $OUT/vendor-firmware $OUT/etc -type f 2>/dev/null | grep -iE "wifi|wlan|wmt|soc[0-9]|mt66|connsys|bt_|patch|mcu|txpower|nvram" | sort
	echo "-- kernel modules loaded (connectivity)"
	adb shell cat /proc/modules 2>/dev/null | tr -d '\r' | grep -iE "wlan|wmt|conn|bt|gps|fm|wifi" | awk '{print $1}'
	echo "-- vendor kernel modules on disk (connectivity)"
	adb shell ls /vendor/lib/modules 2>/dev/null | tr -d '\r' | grep -iE "wlan|wmt|conn|bt|wifi"
	echo "-- interfaces"
	adb shell ip -br link 2>/dev/null | tr -d '\r'
} > $OUT/manifest.txt
grep -c . $OUT/manifest.txt | sed 's/^/   manifest lines: /'
echo "pull-firmware.sh: done. Send $(pwd)/$OUT/manifest.txt (the firmware itself stays on this computer)"
