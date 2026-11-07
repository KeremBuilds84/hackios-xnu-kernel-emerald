# HakiOS on emerald (Redmi Note 13 Pro 4G, MediaTek Helio G99 / MT6789)

The first MediaTek port. redwood is Qualcomm; most of the generic path (loader, GICv3, timer, PSCI,
framebuffer console, APFS/ramfs, the driver replacements) carries over, the Qualcomm-only parts do not.

## What is in this branch

| Piece | File | State |
|---|---|---|
| Device profile | `devices/emerald/device.conf` | done; FB 0xFE0D0000, payload 0x58000000 |
| Loader platform | `xnuloader/loader.c` `platform_emerald` | done; GIC 0x0C000000/0x0C040000, MPIDR shift 8, A55 = 0x3f, fb 0xFE0D0000 |
| UEFI | `devices/emerald/uefi/files/` → `Platforms/Xiaomi/emeraldPkg` | cloned from `stonePkg` (POCO M5, same SoC, identical at `devices/poco-x5-pro/uefi/BASE`); carve-outs and framebuffer from emerald's own DT; "XNU Payload" at 0x58000000; MSDC-0 dropped (UFS), MSDC-1 = microSD |
| Boot image | `mkxnuimg.py` `BOOT_HEADER` / `APPEND_DTB` | MTK LK: header v4, no appended DTB (as stone.toml) |
| One-shot run | `devices/emerald/build.sh`, flashed to boot (LK has no `fastboot boot`) | loader + kernel in the boot image, no USB link |

All Qualcomm drivers in the kernel are already gated: `adreno`, `wifi`, `adsp` refuse to start unless the
SoC base is redwood's 0x00400000; `touchscreen`, `buttons`, `cpufreq`, `battery`, `ufs_shared_pa`,
`hv_wdt_pet` only run when their boot argument is given. With `BOOTARGS="-v cpus=1"` the kernel is generic.
The loader's Qualcomm watchdog (`wdt_arm`) and charger code only run on `platform_redwood`; the MTK TOPRGU
watchdog is switched off by Mu-Silicium's MT6789 `PlatformSecLib`.

## What emerald's DT says (taken 2026-10-23)

- LK framebuffer `0xFE0D0000`, 0x1F2F000 reserved; 1080x2400 panel, stride 1088, three buffers.
- CPUs `reg` 0x000-0x700: 0-5 Cortex-A55, 6-7 Cortex-A76.
- `aee_lk` at 0x50700000 and LK's initrd at 0x66F00000 -- the payload therefore sits at 0x58000000.
- pstore/ramoops at 0x48090000, 0xE0000 (console 0x40000 at 0x4811F000) -- the log fallback.
- Touch: **FocalTech** on `spi1@11010000` CS0 (`spi1.0` bound to `fts_ts` on Android; the Goodix
  node in the DT is the other panel variant, not fitted on this phone). Reset GPIO 152, IRQ GPIO 9
  (falling), AVDD GPIO 53, IOVDD GPIO 157, 10 touches, 1080x2400 at x16. `hakios.goodix.c` already
  speaks FocalTech FTS 5.x over SPI (report at 0x01, CRC-16/Kermit) for redwood's FT3680 variant: keep
  that protocol layer, replace the Qualcomm pieces (TLMM pins, GENI SPI, RPMh LDO) with MT6789 GPIO
  (0x10005000) and the MTK SPI controller at 0x11010000 -- or bit-bang the four SPI1 pins first.
  The chip (Android `fts_driver_info`, FocalTech driver V4.1 20230424): **IC ID 0x5672**, firmware 0x2a,
  already in the chip's flash (no firmware upload needed, unlike redwood). redwood's FT3680 is 0x5662:
  same FT36xx family and SPI framing, so the code only needs the ID check widened to 0x56 0x72 and the
  scale set to 17280 x 38400 (x16).
- Keys: MTK keypad `kp@10010000` (volume), power key on the PMIC.

## Build and run

```sh
devices/emerald/uefi/apply.sh                  # emerald's UEFI files into Mu-Silicium (clones it if missing)
cd Mu-Silicium && python3 build_uefi.py -d emerald -r DEBUG && cd ..
make kernel                                    # or SKIP= devices/emerald/build.sh builds it too (LC_ALL=C)
SKIP=kernel devices/emerald/build.sh           # loader + out/emerald-boot.img
adb reboot bootloader; fastboot flash boot out/emerald-boot.img; fastboot reboot
devices/emerald/log.sh                         # afterwards, phone in fastboot: stock boot back, log saved
```

The prebuilt `BootShim.bin` is redwood's: the emerald image must be made with `Mu-Silicium/` present.

## Milestones

1. Mu-Silicium splash on emerald (UEFI alone, `build_uefi.py -d emerald` image with `fastboot boot`).
2. `== XNULOADER v3 ==` and `platform emerald` on screen — if it says `platform qemu-virt`, `fb_base` is wrong.
3. XNU verbose text (`-v`), one core, until it stops at the missing root (no ramdisk yet).
4. Several cores (`cpus=8 bootcpu=7`), then a small `RAMDISK=` with `root.apfs`.

## Boot chain facts (from /proc/pl_lk)

- `fastboot boot` is refused by Xiaomi's LK (`unknown command`): test images are flashed to `boot`
  (back up the stock one first; LK and fastboot are never touched).
- LK (lk2) unpacks the boot image's kernel into `mb_kernel` at **0x40000000**. The UEFI FD therefore
  runs at 0x44000000: at 0x40000000 the boot shim would copy the FD over its own copy loop and die
  before the first UEFI instruction (seen as: Redmi logo, glitch, reset, nothing in ramoops).
- DEBUG UEFI builds log to the ramoops console zone (`RamoopsSerialPortLib`); read it on Android from
  `/sys/fs/pstore/console-ramoops-0`.

## The real blockers (Qualcomm-only in redwood)

- **No USB link.** `xl` talks to the loader through Qualcomm's USB device protocol in the UEFI. MTK
  Mu-Silicium has none, so no `xl log`, `xl ramdisk`, `xl screenshot`. Until there is (MTK MUSB/SSUSB
  device mode in UEFI), logs go to a GPT partition named `logdump` — put one on the microSD card
  (MSDC-1, 0x11240000) and read it back from recovery. Alternative worth trying: write the log
  into emerald's ramoops region with a `DBGC` header so `/sys/fs/pstore` shows it after a warm reboot.
- **No 2.5 GB system image in RAM.** The payload is 64 MB at most, and `xl ramdisk` needs USB. The way
  forward is the loader's block service (`ufs=2`, generic UEFI BlockIo underneath) pointed at a `darwin`
  partition on the microSD instead of UFS; its partition identity (`BLOCK_DARWIN_*`) is redwood's and has
  to become per-device. emerald's internal storage is UFS and MTK Mu-Silicium has no UFS driver.
- **Touch, keys, CPU frequency, battery**: new drivers. Keys are on the MT6366 PMIC (via PWRAP at
  0x10026000), not Qualcomm SPMI; touch depends on the controller in the DT; feed `/dev/redwood-touch`
  as `hakios.input.c` describes.
- **GPU**: Mali-G57 MC2 — no freedreno; panfrost (Valhall) in Mesa is the analogue of the Adreno path.
  Software rendering (`GL=0`) first.
- **Wi-Fi / sound / camera**: MTK CONNSYS, AFE/SCP — new work, much later.

## Status 2026-10-25

- iOS boots to SpringBoard from the microSD: `\hackios\system.apfs` (md0) and `root.apfs` (md1) are read by
  the loader through UEFI (2.49 GB in 218 s, ~11 MB/s), `cpus=2`.
- microSD in UEFI needed: the PMIC fix in `devices/emerald/uefi/files/.../MT6358PmicDxe` (VOSEL was written as the voltage's
  low byte: VMCH/VMC at their lowest), and in `devices/emerald/uefi/files/.../MsdcDxe`: default speed at 25 MHz 4 bit picked
  by reading sector 0, MSDC reset after errors, MSDC_INT cleared before each command (auto CMD12's ACMDRDY),
  CMD7/CMD3/CMD9/CMD10 answered from identification (the card stays selected).
- Display: LK's second OVL layer switched off, per-pixel alpha off on ours (the loader).
- Touch: `touchscreen=2` in `hakios.goodix.c`: FocalTech (56 72) on spi1 0x11010000, MediaTek SPI polled,
  int 9, reset 152, avdd 53, iovdd 157 -- needs the kernel built from source (theos + iPhoneOS16.5.sdk).
  The chip (ID 56 72) keeps its firmware in flash. Its report: gesture, count, ff, ff, then 6 bytes a finger
  (2 more than redwood's FT3680), coordinates 16 bits an axis: x = (b0 & 0xf) << 12 | b1 << 4 | b4 >> 4,
  y = (b2 & 0xf) << 12 | b3 << 4 | (b4 & 0xf), 0..17280 x 0..38400 (Android's fts_ts reports the same).
  Measured corners: (1370, 1154) (16176, 1063) (1636, 37362) (15775, 37466), centre (8778, 18282).
- Kernel: EOImode cleared on every core in gic_v3_irq.c (MediaTek firmware leaves 1): cpus=4 and 7 run.
- Driver lines after boot: printf goes to os_log only; the touch driver also writes them with
  loader_log_line, and the loader copies focaltech/touch/rdar/panic lines into ramoops while the kernel runs.

## Building on a Turkish (or other non-C) locale

Run `xnu-deps/setup.sh`, `xnu-build.sh` and `devices/emerald/build.sh` with `LC_ALL=C`: tcsh's generated
`tc.const.h` loses every name with an `i` under tr_TR. Needs flex, bison and GNU awk (mawk breaks init_sysent.c).

## Next

- Keys (work on the phone, 2026-10-27: power, volume up, volume down): `buttons=2` (default with touchscreen=2) in
  hakios.buttons.c. From the DT (mt6366.dtsi "mt6366keys", mt6789.dts kp@10010000): power = PMIC PWRKEY,
  TOPSTATUS 0x28 bit 1; volume up = PMIC HOMEKEY, bit 3 (both 0 while held, read through PWRAP 0x10026000
  WACS2: cmd 0x880, vldclr 0x8a4, state 0x8a8 [3:1], data 0x894); volume down = keypad key 0, KP_MEM1
  (0x10010004) bit 0, 0 while held. Only reads. Logs "buttons: raw TOPSTATUS .., KP_MEM1 .." on changes
  (buttons_raw=N) and "buttons: <key> PRESSED"; the loader taps "buttons:" lines into ramoops.
  Touch confirmed working on the phone 2026-10-25.
- A USB link like the POCO's (`xl`: kernel and images sent over USB, run after run with no flashing):
  MT6789's port is a MediaTek MUSB (`mt6789-usb20`, 0x11200000, IRQ SPI 128; FIFO/PIO endpoints,
  simple to drive polled) behind a T-PHY v2 (0x11f40000, U2 bank +0x300). Clocks: infracfg_ao 0xAC
  bit 1 (ifrao_ssusb), topckgen CLK_CFG_9 [25:24] usb_sel, apmixed USBPLL 0x3C4..0x3CC. References:
  drivers/misc/mediatek/usb20 and drivers/phy/mediatek/phy-mtk-tphy.c of the emerald kernel. Plan:
  (1) the kernel reports how LK left the block (usbprobe=1, "usb:" lines; in the loader this faulted: UEFI does not map these blocks); (2) PHY to device mode (force
  IDDIG/VBUSVALID/AVALID in U2PHYDTM1) and the MUSB soft-connect, enumeration on ep0; (3) bulk
  IN/OUT behind the same polled interface as Qualcomm's EFI_USB_DEVICE_PROTOCOL, so the loader's
  fastboot-protocol server and `xl` work unchanged (LK has no `fastboot boot`: the image stays flashed).
- 2026-10-28 22:50: one run hung right after MFG1's bus protection was released (the log stops there, the
  SoC with it); three runs before went through all seven steps. mali=N is out of the default arguments until
  that is understood: a GPU test is its own run, not every boot's. Both hanging runs had a system.apfs on the
  card whose contents were damaged (the same size, another SHA-256; found 23:10): a panic in launchd's exec
  stops every core, the Mali thread with it, which would look the same in the log. mali=7 back in (2026-10-29)
  with a verified image to tell the two apart.
- GPU (Mali-G57 MC2, Valhall JM, 0x13000000, IRQ SPI 396-400): `mali=N` in hakios.mali.c, step by step
  as hakios.adreno.c went on the POCO. Steps 1-2 (reads): VGPU buck (PMIC 0x1508/0x1520/0x1526), SPM
  PWR_STATUS 0x1000616c and MFG0..3_PWR_CON 0x10006308.., CLK_CFG_4, MFGPLL, then -- only if MFG0/MFG1
  are on and BG3D (0x13fbf000 bit 0) runs -- GPU_ID and the present masks. Next (writes): the power-on
  of emerald's own gpufreq driver (drivers/gpu/mediatek/gpufreq/v2/gpufreq_mt6789.c: mfg0..3_control,
  clock_control, external_cg_control), then the Mali's L2/shader power-up, MMU, a first job. Since
  2026-11-07 `mali=9` keeps it up for programs, as the Infinix's port (Mali-G52) does: the service HakiosMali
  (iokit/Kernel/hakios.mali.cpp, Linux panfrost's requests), Mesa's panfrost for Valhall v9 behind it
  (`GL=test DRIVERS=softpipe,panfrost`, tools/mesa/panfrost-darwin.patch, tools/mesa/hakios-drm), and
  `RC_JOBS=rc.jobs.mali` to run bin/mali_test (a job, no Mesa) and bin/gl_test (a triangle by panfrost). After
  each reset the G57's quirks as kbase sets them (emerald's mali-r25p0): SHADER_CONFIG VAR_ALGORITHM,
  L2_MMU_CONFIG limits cleared, JM_CONFIG IDVS group size 15, COHERENCY_ENABLE 31; memory attribute 0x88.
  The kernel's minute line "mali: step 9:" says what the tests found. Then CoreAnimation by OpenGL ES on it
  (`GL=1`), then the Metal driver.
- Wi-Fi/Bluetooth: CONNSYS soc2_2 (CONNAC 1.x) + MT6631 A-die; firmware t-neptune-sp-soc2_2-...-20240716
  (`devices/emerald/pull-firmware.sh` puts the phone's /vendor/firmware in fw-emerald/: soc2_2_ram_mcu/wifi/bt
  _1d_1/_1e_1_hdr.bin, WIFI_RAM_CODE_soc2_2_1d_1/1e_1.bin, WMT_SOC.cfg, wifi.cfg; root needed). Android:
  wmt_drv + wlan_drv_gen4m_6789. Sources: github.com/xiaomi-mt6789-devs connectivity_common
  (common_main/platform/mt6789*.c) and wlan_core_gen4m (chips/soc2_2x2). `connsys=N` in hakios.connsys.c:
  step 1 reads VCN18/28/33 (PMIC 0x1c58, 0x1d88, 0x1d1c, 0x1d2a) and SPM CONN (PWR_STATUS bit 1,
  CONN_PWR_CON 0x10006304); next, the power-on of consys_platform_spm_conn_ctrl_mt6789 and the patch.
- The red "rdar:45025538" bar at the top of iOS: UIKit's fallback when it has "no status bar visual provider
  for screen" (Apple developer forums, thread 807280). It came with fbscale=2: the iPhone X's 375 x 812 points
  at 2x is a screen no iPhone has. fbscale=2 is out of the default arguments (2026-10-28) to confirm; with
  the A76s at 2200 MHz 3x may be fast enough. To keep 2x: a hook in the new userland choosing the iPhone X's
  provider for that screen. Done (2026-10-28): userland/src/inject_screen.c (libhakios.screen.dylib) in every
  program in an application bundle -- the kernel's library insertion takes the NAME "*.app" for that --
  wraps UIKit's provider-for-screen class methods and answers the iPhone X's (_UIStatusBarVisualProvider_Split58)
  where they answer none; only with fbscale=2. Needs root.apfs rebuilt (userland/build.sh) and copied to the card.
- Speed: software rendering (no Mali driver); fbscale=2, fb_filter=0, cpus=7 help. Measured 2026-10-28
  (mtk_cpufreq=2): the A55s at 2000 MHz (their top), the A76s at 1200 (top 2200): the bootloader leaves the
  A76 DVFS domain (CSRAM 0x11bd30, mediatek-cpufreq-hw layout) not enabled, at row 10. mtk_cpu_max=1 enables
  it and asks for row 0. CSRAM tables: MHz in bits 11:0 of each row (A55 2000.., A76 2200.., CCI).

- Logs: `devices/emerald/log.sh` after a run (phone in fastboot).
