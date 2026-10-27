#include <Uefi.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/DebugLib.h>
// emerald copy of MT6789Pkg/Library/MsdcImplLib: the card is power-cycled before use (see PowerControl)
#include <Library/MsdcImplLib.h>

#include <Protocol/MtkGpio.h>
#include <Protocol/MtkClock.h>
#include <Protocol/MtkPmic.h>

MSDC_PLATFORM_INFO gPlatformInfo = {
  .NumberOfHosts = 2,
  .UseTop = TRUE,
  .MsdcPadTuneReg = 0xf0,
  .TuningStep = {32, 64},
  .AsyncFifo = TRUE,
  .BusyCheck = TRUE,
  .StopClkFix = TRUE,
  .EnhanceRx = TRUE
};

STATIC MTK_GPIO_PROTOCOL *mGpio = NULL;
STATIC MTK_CLOCK_PROTOCOL *mClock = NULL;
STATIC MTK_PMIC_PROTOCOL *mPmic = NULL;

VOID
GetSourceClockRate (
  UINT32 Index,
  UINTN *Hz)
{
  EFI_STATUS Status;
  UINT32 ClockId;

  // Get Clock Id
  Status = mClock->GetId(Index == 0 ? "TOP_MSDC50_0" : "TOP_MSDC30_1", &ClockId);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Get Clock Id! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Get Clock Frequency
  Status = mClock->GetFrequency(ClockId, Hz);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Get Clock Frequency! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }
}

VOID
SourceClockControl (
  UINT32 Index,
  BOOLEAN Enable)
{
  EFI_STATUS Status;
  UINT32 ClockId;

  // Get Clock Id
  Status = mClock->GetId(Index == 0 ? "IFRAO_MSDC0_SRC" : "IFRAO_MSDC1_SRC", &ClockId);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Get Clock Id! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Enable Clock
  Status = mClock->SetEnable(ClockId, Enable);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Enable Clock! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }
}

VOID
ClockControl (
  UINT32 Index,
  BOOLEAN Enable)
{
  EFI_STATUS Status;
  UINT32 ClockId;

  // Get Clock Id
  Status = mClock->GetId(Index == 0 ? "TOP_MSDC50_0" : "TOP_MSDC30_1", &ClockId);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Get Clock Id! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Enable Clock
  Status = mClock->SetEnable(ClockId, Enable);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Enable Clock! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Get Clock Id
  Status = mClock->GetId(Index == 0 ? "IFRAO_MSDC0" : "IFRAO_MSDC1", &ClockId);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Get Clock Id! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Enable Clock
  Status = mClock->SetEnable(ClockId, Enable);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Enable Clock! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }
}

/*
 * emerald: the microSD card comes from Android in UHS mode (SDR104, 1.8 V signalling) and the
 * regulators are still on, so enabling them again leaves the card at 1.8 V while this driver talks
 * to it at 3.3 V -- every response then fails its CRC (seen: SdSendIfCond CRC Error). A card only
 * forgets its signalling voltage when it loses power: the first time a slot is powered here, both
 * supplies go off for a while first. (Otherwise as MT6789Pkg's MsdcImplLib.)
 */
STATIC BOOLEAN mPowerCycled[2];

STATIC
VOID
SetLdo (
  CONST CHAR8 *Name,
  BOOLEAN      Enable)
{
  EFI_STATUS Status;

  Status = mPmic->RegulatorSetEnable(Name, Enable);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to %a %a! Status = %r\n", Enable ? "Enable" : "Disable", Name, Status));
  }
}

VOID
PowerControl (
  UINT32 Index,
  BOOLEAN Enable)
{
  if (Index == 0 && FixedPcdGetBool(PcdStorageIsEMMC)) {
    // Enable VEMC LDO
    SetLdo ("ldo_vemc", Enable);
    return;
  }

  if (Enable && Index < 2 && !mPowerCycled[Index]) {
    mPowerCycled[Index] = TRUE;
    DEBUG ((DEBUG_WARN, "MsdcImplLib: power-cycling the card of slot %u (VMC, VMCH off for 200 ms)\n", Index));
    SetLdo ("ldo_vmc", FALSE);
    SetLdo ("ldo_vmch", FALSE);
    gBS->Stall (200000);
  }

  // VMCH: the card's supply; VMC: its signalling (3.3 V until a UHS switch, which this driver never does)
  SetLdo ("ldo_vmch", Enable);
  SetLdo ("ldo_vmc", Enable);
}

/*
 * emerald: the microSD pins also need their pulls (emerald's DT, mmc1default: CMD and DAT0-3
 * bias-pull-up R1R0_01 with input enabled, CLK bias-pull-down R1R0_10). Without them the CMD line
 * is not held up and every response fails its CRC. Register layout from MediaTek's
 * pinctrl-mt6789.c: pins 71 (CLK), 72 (CMD), 73-76 (DAT0-3) are in IOCFG_RT (0x11EA0000) --
 * PUPD 0xB0, R0 0xE0, R1 0xF0 bits 0-5 (PUPD 1 = pull-down), IES 0x80 bits 1-6, SMT 0x140 bits 16-21,
 * DRV 0x30 three bits a pin from bit 9. The values are what Android has on these pins
 * (debugfs pinconf-pins, 2026-10-24): CLK pull-down 102, CMD/DAT pull-up 101, input enabled, Schmitt
 * trigger on, drive 3.
 */
#define IOCFG_RT        0x11EA0000UL
#define IOCFG_RT_IES    0x0080
#define IOCFG_RT_PUPD   0x00B0
#define IOCFG_RT_R0     0x00E0
#define IOCFG_RT_R1     0x00F0
#define IOCFG_RT_DRV    0x0030
#define IOCFG_RT_SMT    0x0140

STATIC
VOID
IocfgUpdate (
  UINTN  Offset,
  UINT32 Clear,
  UINT32 Set)
{
  volatile UINT32 *Reg = (volatile UINT32 *)(IOCFG_RT + Offset);

  *Reg = (*Reg & ~Clear) | Set;
}

VOID
InitGpio (
  UINT32 Index)
{
  if (Index == 0 && FixedPcdGetBool(PcdStorageIsEMMC)) {
    // Setup EMMC GPIO
    mGpio->SetMode (58, 1); // DAT0
    mGpio->SetMode (59, 1); // DAT1
    mGpio->SetMode (60, 1); // DAT2
    mGpio->SetMode (61, 1); // DAT3
    mGpio->SetMode (62, 1); // DAT4
    mGpio->SetMode (63, 1); // DAT5
    mGpio->SetMode (64, 1); // DAT6
    mGpio->SetMode (65, 1); // DAT7
    mGpio->SetMode (56, 1); // CMD
    mGpio->SetMode (55, 1); // CLK
    return;
  }

  // Setup SDCard GPIO
  mGpio->SetMode (73, 1); // DAT0
  mGpio->SetMode (74, 1); // DAT1
  mGpio->SetMode (75, 1); // DAT2
  mGpio->SetMode (76, 1); // DAT3
  mGpio->SetMode (72, 1); // CMD
  mGpio->SetMode (71, 1); // CLK

  // pins 71..76 are bits 0..5 (IES: 1..6); CLK = bit 0, CMD + DAT0-3 = bits 1..5
  IocfgUpdate (IOCFG_RT_IES,  0,    0x7E);   // input enabled, all six
  IocfgUpdate (IOCFG_RT_PUPD, 0x3E, 0x01);   // CMD/DAT pull-up, CLK pull-down
  IocfgUpdate (IOCFG_RT_R0,   0x01, 0x3E);   // CMD/DAT R1R0 = 01
  IocfgUpdate (IOCFG_RT_R1,   0x3E, 0x01);   // CLK     R1R0 = 10
  IocfgUpdate (IOCFG_RT_SMT,  0, 0x3Fu << 16);              // Schmitt trigger on, pins 71..76
  IocfgUpdate (IOCFG_RT_DRV,  0x3FFFFu << 9, 0x1B6DBu << 9); // drive 3 (011) for each of the six
  DEBUG ((DEBUG_WARN, "MsdcImplLib: microSD pulls set: IES %x PUPD %x R0 %x R1 %x SMT %x DRV %x\n",
          *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_IES), *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_PUPD),
          *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_R0), *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_R1),
          *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_SMT), *(volatile UINT32 *)(IOCFG_RT + IOCFG_RT_DRV)));
}

EFI_STATUS
EFIAPI
MsdcLibConstructor (VOID)
{
  EFI_STATUS Status;

  // Locate Gpio Protocol
  Status = gBS->LocateProtocol (&gMediaTekGpioProtocolGuid, NULL, (VOID **)&mGpio);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Locate GPIO Protocol! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Locate Clock Protocol
  Status = gBS->LocateProtocol (&gMediaTekClockProtocolGuid, NULL, (VOID **)&mClock);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Locate Clock Protocol! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Locate PMIC Protocol
  Status = gBS->LocateProtocol (&gMediaTekPmicProtocolGuid, NULL, (VOID **)&mPmic);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Locate PMIC Protocol! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Set VMCH LDO Voltage
  Status = mPmic->RegulatorSetVoltage("ldo_vmch", 3300000);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Set VMCH LDO Voltage! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  // Set VMC LDO Voltage
  Status = mPmic->RegulatorSetVoltage("ldo_vmc", 3300000);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Failed to Set VMC LDO Voltage! Status = %r\n", Status));
    ASSERT_EFI_ERROR (Status);
  }

  return Status;
}