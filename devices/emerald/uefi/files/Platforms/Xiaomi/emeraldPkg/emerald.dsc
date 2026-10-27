##
#  Copyright (c) 2011 - 2022, ARM Limited. All rights reserved.
#  Copyright (c) 2014, Linaro Limited. All rights reserved.
#  Copyright (c) 2015 - 2020, Intel Corporation. All rights reserved.
#  Copyright (c) 2018, Bingxing Wang. All rights reserved.
#  Copyright (c) Microsoft Corporation.
#
#  SPDX-License-Identifier: BSD-2-Clause-Patent
##

################################################################################
#
# Defines Section - statements that will be processed to create a Makefile.
#
################################################################################
[Defines]
  PLATFORM_NAME                  = emerald
  PLATFORM_GUID                  = 6A19365E-1E46-49D4-ADB3-64F7B2FB7095
  PLATFORM_VERSION               = 0.1
  DSC_SPECIFICATION              = 0x00010005
  OUTPUT_DIRECTORY               = Build/emeraldPkg
  SUPPORTED_ARCHITECTURES        = AARCH64
  BUILD_TARGETS                  = RELEASE|DEBUG
  SKUID_IDENTIFIER               = DEFAULT
  FLASH_DEFINITION               = emeraldPkg/emerald.fdf
  USE_CUSTOM_DISPLAY_DRIVER      = 0

!include MT6789Pkg/MT6789Pkg.dsc.inc

[BuildOptions]
  # clang 23 (CachyOS) turns MediaTekPkg's MsdcDxe "set but not used" into -Werror; harmless upstream code
  # HackiOS: XNU_PAYLOAD_BASE is where the boot shim puts the "XNUP" payload -- = PAYLOAD_BASE in
  # common/devices/emerald.conf (XnuLoader.h defaults to redwood's 0xF0000000); XNU_RAMOOPS_CONSOLE: the
  # log goes to Linux's ramoops console zone (cmdline ramoops.mem_address=0x48090000, console 0x40000)
  *_CLANGPDB_*_CC_FLAGS = -Wno-unused-but-set-variable -DXNU_PAYLOAD_BASE=0x58000000ULL -DXNU_RAMOOPS_CONSOLE=0x4811F000ULL -DXNU_RAMOOPS_CONSOLE_SIZE=0x40000

[PcdsFixedAtBuild]
  #
  # DDR Memory
  #
  gArmTokenSpaceGuid.PcdSystemMemoryBase|0x40000000

  #
  # UEFI Stack
  #
  gArmPlatformTokenSpaceGuid.PcdCPUCoresStackBase|0x40200000
  gArmPlatformTokenSpaceGuid.PcdCPUCorePrimaryStackSize|0x40000

  #
  # SMBIOS
  #
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemManufacturer|"Xiaomi"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemModel|"Redmi Note 13 Pro 4G"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailModel|"emerald"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailSku|"Redmi_Note_13_Pro_4G_emerald"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemBoardModel|"Redmi Note 13 Pro 4G"

  #
  # Simple Frame Buffer
  #
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferWidth|1088      # 1080x2400 panel, LK stride 1088 (vramSize = 3 x 1088x2400x4)
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferHeight|2400
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferColorDepth|32

!if $(TARGET) == DEBUG
  #
  # Bring-up: an ASSERT is printed (to ramoops, see below) and the boot goes on; no dead loop, which
  # would only end in a long press of the power key -- a PMIC reset that may not keep the RAM
  #
  gEfiMdePkgTokenSpaceGuid.PcdDebugPropertyMask|0x0F
!endif

#
# Bring-up: in a DEBUG build, DEBUG output and exception dumps go to Linux's ramoops console zone (no
# UART on this phone); read back on Android: /sys/fs/pstore/console-ramoops-0. Per module type, so that
# it wins over SiliciumPkg's FrameBufferSerialPortLib whatever the include order.
#
[LibraryClasses.common.SEC]
!if $(TARGET) == DEBUG
  SerialPortLib|emeraldPkg/Library/RamoopsSerialPortLib/RamoopsSerialPortLibSec.inf
!endif

[LibraryClasses.common.DXE_CORE, LibraryClasses.common.DXE_DRIVER, LibraryClasses.common.DXE_RUNTIME_DRIVER, LibraryClasses.common.UEFI_DRIVER, LibraryClasses.common.UEFI_APPLICATION]
!if $(TARGET) == DEBUG
  SerialPortLib|emeraldPkg/Library/RamoopsSerialPortLib/RamoopsSerialPortLib.inf
!endif

#
# The microSD slot: MT6789Pkg's MsdcImplLib, plus a power cycle of the card before first use (it comes
# from Android at 1.8 V; see Library/MsdcImplLib). MsdcDxe is a DXE driver: scoped, so it wins.
#
[LibraryClasses.common.DXE_DRIVER]
  MsdcImplLib|emeraldPkg/Library/MsdcImplLib/MsdcImplLib.inf

[LibraryClasses]
  #
  # Memory Libraries
  #
  MemoryMapLib|emeraldPkg/Library/MemoryMapLib/MemoryMapLib.inf

  #
  # Input Libraries
  #
  KeypadDeviceLib|emeraldPkg/Library/KeypadDeviceLib/KeypadDeviceLib.inf

[Components]
  #
  # ACPI Tables
  #
  #emerald/AcpiTables.inf

  #
  # Input
  #
  SiliciumPkg/Drivers/KeypadDxe/KeypadDxe.inf
  SiliciumPkg/Drivers/KeypadDeviceDxe/KeypadDeviceDxe.inf
