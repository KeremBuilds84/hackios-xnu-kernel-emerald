/**
  SerialPortLib for emerald bring-up: every DEBUG line (and the exception handler's dump) goes into
  Linux's ramoops console zone, so that after the reset Android shows it as
  /sys/fs/pstore/console-ramoops-0. There is no UART on this phone and the screen is too fast to read.

  struct persistent_ram_buffer { UINT32 Sig "DBGC"; UINT32 Start; UINT32 Size; UINT8 Data[]; } with
  Start = Size (written linearly, never wrapped), no ECC -- what Linux's ramoops expects with the
  phone's command line (ramoops.mem_address=0x48090000, console zone 0x40000 at 0x4811F000).

  All state lives in the zone itself: every module has its own copy of this library. The SEC
  instance (RAMOOPS_SEC) starts the zone afresh on its first use, so each boot overwrites the last.
  Writes are cleaned to RAM at once: a reset does not write caches back.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/SerialPortLib.h>

#ifndef XNU_RAMOOPS_CONSOLE
#error "XNU_RAMOOPS_CONSOLE / XNU_RAMOOPS_CONSOLE_SIZE must be set in the platform .dsc [BuildOptions]"
#endif

#define RAMOOPS_SIG  0x43474244U   // "DBGC"

STATIC
VOID
CleanLine (
  IN UINTN Address)
{
  __asm__ volatile ("dc cvac, %0" :: "r" (Address & ~(UINTN)63) : "memory");
}

#ifdef RAMOOPS_SEC
STATIC BOOLEAN  mStarted = FALSE;
#endif

STATIC
volatile UINT32 *
Zone (
  VOID)
{
  volatile UINT32 *Header = (volatile UINT32 *)(UINTN)XNU_RAMOOPS_CONSOLE;

#ifdef RAMOOPS_SEC
  if (!mStarted) {
    mStarted  = TRUE;
    Header[0] = 0;              // forget the last boot
  }
#endif
  if (Header[0] != RAMOOPS_SIG || Header[2] > XNU_RAMOOPS_CONSOLE_SIZE - 12) {
    Header[1] = 0;
    Header[2] = 0;
    Header[0] = RAMOOPS_SIG;
    CleanLine ((UINTN)Header);
    __asm__ volatile ("dsb sy" ::: "memory");
  }

  return Header;
}

UINTN
EFIAPI
SerialPortWrite (
  IN UINT8 *Buffer,
  IN UINTN  NumberOfBytes)
{
  volatile UINT32 *Header = Zone ();
  UINT8           *Data   = (UINT8 *)(UINTN)(XNU_RAMOOPS_CONSOLE + 12);
  UINT32           Max    = XNU_RAMOOPS_CONSOLE_SIZE - 12;
  UINT32           Size   = Header[2];

  if (Buffer == NULL) {
    return 0;
  }

  for (UINTN i = 0; i < NumberOfBytes && Size < Max; i++, Size++) {
    Data[Size] = Buffer[i];
    if ((((UINTN)&Data[Size]) & 63) == 63 || i + 1 == NumberOfBytes) {
      CleanLine ((UINTN)&Data[Size]);
    }
  }

  Header[1] = Size;
  Header[2] = Size;
  CleanLine ((UINTN)Header);
  __asm__ volatile ("dsb sy" ::: "memory");

  return NumberOfBytes;
}

UINTN
EFIAPI
SerialPortRead (
  OUT UINT8 *Buffer,
  IN  UINTN  NumberOfBytes)
{
  return 0;
}

BOOLEAN
EFIAPI
SerialPortPoll (
  VOID)
{
  return FALSE;
}

EFI_STATUS
EFIAPI
SerialPortSetControl (
  IN UINT32 Control)
{
  return EFI_UNSUPPORTED;
}

EFI_STATUS
EFIAPI
SerialPortGetControl (
  OUT UINT32 *Control)
{
  return EFI_UNSUPPORTED;
}

EFI_STATUS
EFIAPI
SerialPortSetAttributes (
  IN OUT UINT64             *BaudRate,
  IN OUT UINT32             *ReceiveFifoDepth,
  IN OUT UINT32             *Timeout,
  IN OUT EFI_PARITY_TYPE    *Parity,
  IN OUT UINT8              *DataBits,
  IN OUT EFI_STOP_BITS_TYPE *StopBits)
{
  return EFI_UNSUPPORTED;
}

EFI_STATUS
EFIAPI
SerialPortInitialize (
  VOID)
{
  Zone ();
  return EFI_SUCCESS;
}
