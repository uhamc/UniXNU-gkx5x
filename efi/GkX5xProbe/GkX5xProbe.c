/** @file
  Minimal UEFI diagnostic probe for HUAWEI MateBook E Go (GK-X5X / SC8180XP).

  Safety rules:
    - NEVER calls ConnectController / ConnectAll.
    - NEVER calls EFI_SERIAL_IO_PROTOCOL->Write.
    - Immediately prints to ConOut and paints GOP bars so visual feedback
      works even if ConOut is broken or rotated.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Guid/FileInfo.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DevicePathLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PrintLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include <Protocol/DevicePath.h>
#include <Protocol/GraphicsOutput.h>
#include <Protocol/LoadedImage.h>
#include <Protocol/SerialIo.h>
#include <Protocol/SimpleFileSystem.h>

#define PROBE_LOG_CAP  (64 * 1024)

STATIC CHAR8  mLog[PROBE_LOG_CAP];
STATIC UINTN  mLogLen;

STATIC
VOID
LogAscii (
  IN CONST CHAR8  *Text
  )
{
  UINTN  Len;
  UINTN  Avail;

  if (Text == NULL) {
    return;
  }

  Len = AsciiStrLen (Text);
  if (mLogLen < PROBE_LOG_CAP - 1) {
    Avail = PROBE_LOG_CAP - 1 - mLogLen;
    if (Len > Avail) {
      Len = Avail;
    }

    CopyMem (mLog + mLogLen, Text, Len);
    mLogLen      += Len;
    mLog[mLogLen] = '\0';
  }
}

STATIC
VOID
EFIAPI
LogPrint (
  IN BOOLEAN      AlsoScreen,
  IN CONST CHAR8  *Format,
  ...
  )
{
  VA_LIST  Args;
  CHAR8    Line[512];
  CHAR16   Wide[512];
  UINTN    Idx;

  VA_START (Args, Format);
  AsciiVSPrint (Line, sizeof (Line), Format, Args);
  VA_END (Args);

  LogAscii (Line);

  if (AlsoScreen && (gST->ConOut != NULL)) {
    for (Idx = 0; Line[Idx] != '\0' && Idx < 511; Idx++) {
      Wide[Idx] = (CHAR16)(UINT8)Line[Idx];
    }

    Wide[Idx] = L'\0';
    gST->ConOut->OutputString (gST->ConOut, Wide);
  }
}

STATIC
VOID
CleanDcacheRange (
  IN UINT64  Base,
  IN UINTN   Len
  )
{
  UINT64  Cur = Base & ~63ULL;
  UINT64  End = Base + Len;

  __asm__ volatile ("dsb sy" ::: "memory");
  while (Cur < End) {
    __asm__ volatile ("dc civac, %0" :: "r" (Cur) : "memory");
    Cur += 64;
  }

  __asm__ volatile ("dsb sy" ::: "memory");
}

STATIC
CONST CHAR8 *
MemTypeName (
  IN UINT32  Type
  )
{
  switch (Type) {
    case EfiReservedMemoryType:      return "Reserved";
    case EfiLoaderCode:              return "LoaderCode";
    case EfiLoaderData:              return "LoaderData";
    case EfiBootServicesCode:        return "BSCode";
    case EfiBootServicesData:        return "BSData";
    case EfiRuntimeServicesCode:     return "RTCode";
    case EfiRuntimeServicesData:     return "RTData";
    case EfiConventionalMemory:      return "Conventional";
    case EfiUnusableMemory:          return "Unusable";
    case EfiACPIReclaimMemory:       return "ACPIReclaim";
    case EfiACPIMemoryNVS:           return "ACPINVS";
    case EfiMemoryMappedIO:          return "MMIO";
    case EfiMemoryMappedIOPortSpace: return "MMIOPort";
    case EfiPalCode:                 return "PalCode";
    case EfiPersistentMemory:        return "Persistent";
    default:                         return "Other";
  }
}

STATIC
CONST CHAR8 *
PixelFormatName (
  IN EFI_GRAPHICS_PIXEL_FORMAT  Fmt
  )
{
  switch (Fmt) {
    case PixelRedGreenBlueReserved8BitPerColor: return "RGBX8888 (0)";
    case PixelBlueGreenRedReserved8BitPerColor: return "BGRX8888 (1)";
    case PixelBitMask:                          return "BitMask (2)";
    case PixelBltOnly:                          return "BltOnly (3)";
    default:                                    return "Unknown";
  }
}

STATIC
VOID
PaintBars (
  IN EFI_GRAPHICS_OUTPUT_PROTOCOL  *Gop
  )
{
  EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  *Info;
  EFI_GRAPHICS_OUTPUT_BLT_PIXEL         Cyan;
  UINT32                                Width;
  UINT32                                Height;
  UINT32                                Stride;
  UINT32                                BarH;
  UINT32                                X;
  UINT32                                Y;
  volatile UINT32                       *Fb;

  if ((Gop == NULL) || (Gop->Mode == NULL) || (Gop->Mode->Info == NULL)) {
    return;
  }

  Info   = Gop->Mode->Info;
  Width  = Info->HorizontalResolution;
  Height = Info->VerticalResolution;
  Stride = Info->PixelsPerScanLine;

  if ((Width == 0) || (Height == 0)) {
    return;
  }

  // Cyan bar at top via GOP Blt (0x0000FFFF: B=255, G=255, R=0)
  Cyan.Blue     = 0xFF;
  Cyan.Green    = 0xFF;
  Cyan.Red      = 0x00;
  Cyan.Reserved = 0x00;
  BarH          = (Height >= 32) ? 32 : Height;
  Gop->Blt (Gop, &Cyan, EfiBltVideoFill, 0, 0, 0, 0, Width, BarH, 0);

  // Direct framebuffer green stripe (0x0000FF00) below cyan bar
  if ((Info->PixelFormat < PixelBltOnly) && (Gop->Mode->FrameBufferBase != 0) && (Stride >= Width)) {
    UINT32  YStart = BarH;
    UINT32  YEnd   = BarH + 16;

    if (YEnd > Height) {
      YEnd = Height;
    }

    Fb = (volatile UINT32 *)(UINTN)Gop->Mode->FrameBufferBase;
    for (Y = YStart; Y < YEnd; Y++) {
      for (X = 0; X < Width; X++) {
        Fb[(UINTN)Y * Stride + X] = 0x0000FF00U;
      }
    }

    __asm__ volatile ("dsb sy" ::: "memory");
  }
}

STATIC
EFI_STATUS
SaveProbeLog (
  IN  EFI_HANDLE  DeviceHandle,
  OUT UINTN       *SavedBytes
  )
{
  EFI_STATUS                       Status;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL  *Fs;
  EFI_FILE_PROTOCOL                *Root;
  EFI_FILE_PROTOCOL                *Dir;
  EFI_FILE_PROTOCOL                *File;
  UINTN                            WriteLen;
  EFI_FILE_INFO                    *Info;
  UINTN                            InfoSize;

  *SavedBytes = 0;
  if (DeviceHandle == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  Status = gBS->HandleProtocol (DeviceHandle, &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = Fs->OpenVolume (Fs, &Root);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Dir = NULL;
  Status = Root->Open (
                   Root,
                   &Dir,
                   L"\\EFI\\UniXNU",
                   EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE,
                   0
                   );
  if (EFI_ERROR (Status)) {
    Dir = Root;
  }

  File   = NULL;
  Status = Dir->Open (
                  Dir,
                  &File,
                  L"PROBE.TXT",
                  EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE | EFI_FILE_MODE_CREATE,
                  0
                  );
  if (EFI_ERROR (Status)) {
    if (Dir != Root) {
      Dir->Close (Dir);
    }

    Root->Close (Root);
    return Status;
  }

  // Truncate existing file to 0 before writing.
  InfoSize = 0;
  Status   = File->GetInfo (File, &gEfiFileInfoGuid, &InfoSize, NULL);
  if (Status == EFI_BUFFER_TOO_SMALL) {
    Info = AllocatePool (InfoSize);
    if (Info != NULL) {
      if (!EFI_ERROR (File->GetInfo (File, &gEfiFileInfoGuid, &InfoSize, Info))) {
        Info->FileSize = 0;
        File->SetInfo (File, &gEfiFileInfoGuid, InfoSize, Info);
      }

      FreePool (Info);
    }
  }

  WriteLen = mLogLen;
  Status   = File->Write (File, &WriteLen, mLog);
  if (!EFI_ERROR (Status)) {
    File->Flush (File);
    *SavedBytes = WriteLen;
  }

  File->Close (File);
  if (Dir != Root) {
    Dir->Close (Dir);
  }

  Root->Close (Root);
  return Status;
}

STATIC
EFI_STATUS
LaunchSafeUniXnu (
  IN EFI_HANDLE  ParentImage,
  IN EFI_HANDLE  DeviceHandle
  )
{
  EFI_DEVICE_PATH_PROTOCOL  *Path;
  EFI_HANDLE                ChildImage;
  EFI_STATUS                Status;

  Path = FileDevicePath (DeviceHandle, L"\\EFI\\UniXNU\\UniXNU-safe.efi");
  if (Path == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  ChildImage = NULL;
  Status     = gBS->LoadImage (FALSE, ParentImage, Path, NULL, 0, &ChildImage);
  FreePool (Path);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = gBS->StartImage (ChildImage, NULL, NULL);
  if (EFI_ERROR (Status)) {
    gBS->UnloadImage (ChildImage);
  }

  return Status;
}

EFI_STATUS
EFIAPI
GkX5xProbeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS                    Status;
  EFI_LOADED_IMAGE_PROTOCOL     *LoadedImage;
  EFI_GRAPHICS_OUTPUT_PROTOCOL  *Gop;
  EFI_SERIAL_IO_PROTOCOL        *Serial;
  UINT64                        CurrentElRaw;
  UINT32                        El;
  UINTN                         MapSize;
  UINTN                         MapKey;
  UINTN                         DescSize;
  UINT32                        DescVersion;
  UINT8                         *MapBuf;
  UINTN                         Count;
  UINTN                         Idx;
  UINT64                        LargestBase;
  UINT64                        LargestSize;
  UINT64                        HighestEnd;
  UINT64                        ConvTotal;
  UINTN                         ConvRuns;
  UINT64                        WcFbBase;
  UINT64                        WcFbSize;
  UINTN                         SavedBytes;
  EFI_INPUT_KEY                 Key;
  UINTN                         EventIdx;

  mLogLen = 0;
  mLog[0] = '\0';

  gBS->SetWatchdogTimer (0, 0, 0, NULL);

  if (gST->ConOut != NULL) {
    gST->ConOut->EnableCursor (gST->ConOut, TRUE);
    gST->ConOut->ClearScreen (gST->ConOut);
  }

  LogPrint (TRUE, "=== GK-X5X UEFI PROBE v1 ===\r\n");

  CurrentElRaw = 0;
  __asm__ volatile ("mrs %0, CurrentEL" : "=r" (CurrentElRaw));
  El = (UINT32)((CurrentElRaw >> 2) & 0x3U);
  LogPrint (
    TRUE,
    "FW Vendor: %s  Rev: 0x%x  CurrentEL: EL%u\r\n",
    (gST->FirmwareVendor != NULL) ? gST->FirmwareVendor : L"(null)",
    (UINT32)gST->FirmwareRevision,
    El
    );

  // Locate GOP without calling ConnectController.
  Gop    = NULL;
  Status = EFI_NOT_FOUND;
  if (gST->ConsoleOutHandle != NULL) {
    Status = gBS->HandleProtocol (gST->ConsoleOutHandle, &gEfiGraphicsOutputProtocolGuid, (VOID **)&Gop);
  }

  if (EFI_ERROR (Status)) {
    Status = gBS->LocateProtocol (&gEfiGraphicsOutputProtocolGuid, NULL, (VOID **)&Gop);
  }

  if (!EFI_ERROR (Status) && (Gop != NULL) && (Gop->Mode != NULL) && (Gop->Mode->Info != NULL)) {
    EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  *Info = Gop->Mode->Info;

    LogPrint (
      TRUE,
      "GOP: Mode %u/%u  %ux%u  PPSL=%u  Fmt=%a\r\n",
      (UINT32)Gop->Mode->Mode,
      (UINT32)Gop->Mode->MaxMode,
      (UINT32)Info->HorizontalResolution,
      (UINT32)Info->VerticalResolution,
      (UINT32)Info->PixelsPerScanLine,
      PixelFormatName (Info->PixelFormat)
      );
    LogPrint (
      TRUE,
      "GOP FB: base=0x%lx  size=0x%lx (%lu MiB)\r\n",
      (UINT64)Gop->Mode->FrameBufferBase,
      (UINT64)Gop->Mode->FrameBufferSize,
      (UINT64)(Gop->Mode->FrameBufferSize >> 20)
      );
    PaintBars (Gop);
  } else {
    LogPrint (TRUE, "GOP: NOT AVAILABLE (%r)\r\n", Status);
  }

  // Enumerate ALL GOP handles and their modes (ConSplitter often exposes FB=0).
  {
    EFI_HANDLE  *GopHandles = NULL;
    UINTN       GopCount    = 0;
    UINTN       HIdx;

    Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiGraphicsOutputProtocolGuid, NULL, &GopCount, &GopHandles);
    if (!EFI_ERROR (Status) && (GopHandles != NULL)) {
      LogPrint (TRUE, "GOP handles: %u\r\n", (UINT32)GopCount);
      for (HIdx = 0; HIdx < GopCount; HIdx++) {
        EFI_GRAPHICS_OUTPUT_PROTOCOL  *HGop = NULL;
        BOOLEAN                       IsConOut = (GopHandles[HIdx] == gST->ConsoleOutHandle);

        if (EFI_ERROR (gBS->HandleProtocol (GopHandles[HIdx], &gEfiGraphicsOutputProtocolGuid, (VOID **)&HGop)) ||
            (HGop == NULL) || (HGop->Mode == NULL) || (HGop->Mode->Info == NULL))
        {
          LogPrint (TRUE, "  GOP[%u] handle=%p (ConOut=%u): invalid\r\n", (UINT32)HIdx, GopHandles[HIdx], IsConOut ? 1U : 0U);
          continue;
        }

        EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  *HInfo = HGop->Mode->Info;
        LogPrint (
          TRUE,
          "  GOP[%u] handle=%p (ConOut=%u): Mode %u/%u %ux%u PPSL=%u Fmt=%a FB=0x%lx size=0x%lx\r\n",
          (UINT32)HIdx,
          GopHandles[HIdx],
          IsConOut ? 1U : 0U,
          (UINT32)HGop->Mode->Mode,
          (UINT32)HGop->Mode->MaxMode,
          (UINT32)HInfo->HorizontalResolution,
          (UINT32)HInfo->VerticalResolution,
          (UINT32)HInfo->PixelsPerScanLine,
          PixelFormatName (HInfo->PixelFormat),
          (UINT64)HGop->Mode->FrameBufferBase,
          (UINT64)HGop->Mode->FrameBufferSize
          );

        if ((HGop->Mode->FrameBufferBase != 0) && (HInfo->PixelFormat < PixelBltOnly)) {
          PaintBars (HGop);
        }

        UINT32  MIdx;
        UINT32  MaxM = (UINT32)HGop->Mode->MaxMode;
        if (MaxM > 64) {
          MaxM = 64;
        }

        for (MIdx = 0; MIdx < MaxM; MIdx++) {
          EFI_GRAPHICS_OUTPUT_MODE_INFORMATION  *MInfo    = NULL;
          UINTN                                 MInfoSize = 0;

          if (!EFI_ERROR (HGop->QueryMode (HGop, MIdx, &MInfoSize, &MInfo)) && (MInfo != NULL)) {
            LogPrint (
              FALSE,
              "    mode %u: %ux%u PPSL=%u Fmt=%a\r\n",
              MIdx,
              (UINT32)MInfo->HorizontalResolution,
              (UINT32)MInfo->VerticalResolution,
              (UINT32)MInfo->PixelsPerScanLine,
              PixelFormatName (MInfo->PixelFormat)
              );
            FreePool (MInfo);
          }
        }
      }

      FreePool (GopHandles);
    } else {
      LogPrint (TRUE, "GOP LocateHandleBuffer failed (%r)\r\n", Status);
    }
  }

  // Check SerialIo presence ONLY; NEVER call Write().
  Serial = NULL;
  Status = gBS->LocateProtocol (&gEfiSerialIoProtocolGuid, NULL, (VOID **)&Serial);
  LogPrint (TRUE, "SerialIo: %a\r\n", (!EFI_ERROR (Status) && Serial != NULL) ? "PRESENT (untouched)" : "ABSENT");

  // LoadedImage for saving PROBE.TXT and launching UniXNU-safe.efi.
  LoadedImage = NULL;
  gBS->HandleProtocol (ImageHandle, &gEfiLoadedImageProtocolGuid, (VOID **)&LoadedImage);

  // Query UEFI Memory Map.
  MapSize     = 0;
  MapKey      = 0;
  DescSize    = 0;
  DescVersion = 0;
  MapBuf      = NULL;
  Status      = gBS->GetMemoryMap (&MapSize, NULL, &MapKey, &DescSize, &DescVersion);
  if (Status == EFI_BUFFER_TOO_SMALL) {
    MapSize += DescSize * 16 + 4096;
    MapBuf   = AllocatePool (MapSize);
    if (MapBuf != NULL) {
      Status = gBS->GetMemoryMap (&MapSize, (EFI_MEMORY_DESCRIPTOR *)MapBuf, &MapKey, &DescSize, &DescVersion);
    } else {
      Status = EFI_OUT_OF_RESOURCES;
    }
  }

  LargestBase = 0;
  LargestSize = 0;
  HighestEnd  = 0;
  ConvTotal   = 0;
  ConvRuns    = 0;
  WcFbBase    = 0;
  WcFbSize    = 0;

  if (!EFI_ERROR (Status) && (MapBuf != NULL) && (DescSize >= sizeof (EFI_MEMORY_DESCRIPTOR))) {
    Count = MapSize / DescSize;
    LogPrint (TRUE, "MemMap: %u descriptors (descSize=%u ver=%u)\r\n", (UINT32)Count, (UINT32)DescSize, DescVersion);
    LogPrint (FALSE, "\r\n--- EfiConventionalMemory regions ---\r\n");

    for (Idx = 0; Idx < Count; Idx++) {
      EFI_MEMORY_DESCRIPTOR  *D = (EFI_MEMORY_DESCRIPTOR *)(MapBuf + Idx * DescSize);
      UINT64                 Bytes = LShiftU64 (D->NumberOfPages, 12);
      UINT64                 End   = D->PhysicalStart + Bytes;

      if (D->Type == EfiConventionalMemory) {
        ConvRuns++;
        ConvTotal += Bytes;
        if (End > HighestEnd) {
          HighestEnd = End;
        }

        if (Bytes > LargestSize) {
          LargestBase = D->PhysicalStart;
          LargestSize = Bytes;
        }

        if (Bytes >= (16ULL << 20)) {
          LogPrint (
            TRUE,
            "  CONV 0x%09lx..0x%09lx (%lu MiB)\r\n",
            (UINT64)D->PhysicalStart,
            End,
            (UINT64)(Bytes >> 20)
            );
        } else {
          LogPrint (
            FALSE,
            "  CONV 0x%09lx..0x%09lx (%lu KiB)\r\n",
            (UINT64)D->PhysicalStart,
            End,
            (UINT64)(Bytes >> 10)
            );
        }
      }
    }

    LogPrint (
      TRUE,
      "CONV summary: runs=%u total=%lu MiB largest=0x%lx+%lu MiB high=0x%lx\r\n",
      (UINT32)ConvRuns,
      (UINT64)(ConvTotal >> 20),
      LargestBase,
      (UINT64)(LargestSize >> 20),
      HighestEnd
      );

    LogPrint (FALSE, "\r\n--- All memory map descriptors ---\r\n");
    for (Idx = 0; Idx < Count; Idx++) {
      EFI_MEMORY_DESCRIPTOR  *D     = (EFI_MEMORY_DESCRIPTOR *)(MapBuf + Idx * DescSize);
      UINT64                 Bytes  = LShiftU64 (D->NumberOfPages, 12);
      UINT64                 End    = D->PhysicalStart + Bytes;

      LogPrint (
        FALSE,
        "  T%02u %-12a 0x%09lx..0x%09lx (%lu KiB) attr=0x%lx\r\n",
        D->Type,
        MemTypeName (D->Type),
        (UINT64)D->PhysicalStart,
        End,
        (UINT64)(Bytes >> 10),
        (UINT64)D->Attribute
        );

      if ((WcFbBase == 0) && (D->Type == EfiReservedMemoryType) && (D->Attribute == EFI_MEMORY_WC) && (Bytes >= 0xFA0000ULL)) {
        WcFbBase = (UINT64)D->PhysicalStart;
        WcFbSize = Bytes;
      }
    }

    FreePool (MapBuf);
  } else {
    LogPrint (TRUE, "MemMap: FAILED (%r)\r\n", Status);
  }

  // Save full report to \EFI\UniXNU\PROBE.TXT on boot volume.
  SavedBytes = 0;
  if ((LoadedImage != NULL) && (LoadedImage->DeviceHandle != NULL)) {
    Status = SaveProbeLog (LoadedImage->DeviceHandle, &SavedBytes);
    if (!EFI_ERROR (Status)) {
      LogPrint (TRUE, "Saved \\EFI\\UniXNU\\PROBE.TXT (%u bytes)\r\n", (UINT32)SavedBytes);
    } else {
      LogPrint (TRUE, "Save PROBE.TXT FAILED (%r)\r\n", Status);
    }
  } else {
    LogPrint (TRUE, "Save PROBE.TXT skipped (no DeviceHandle)\r\n");
  }

  if (WcFbBase != 0) {
    LogPrint (TRUE, "WC FB detected: 0x%lx (%lu MiB)\r\n", WcFbBase, (UINT64)(WcFbSize >> 20));
  }

  LogPrint (TRUE, "\r\n[F] Red FB test  [B] Blt refresh  [M] Dump MDP regs\r\n");
  LogPrint (TRUE, "[U] UniXNU       [R] Reboot       [S] Shutdown\r\n");

  if (gST->ConIn == NULL) {
    LogPrint (TRUE, "ConIn is NULL; halting.\r\n");
    for ( ; ; ) {
      gBS->Stall (1000000);
    }
  }

  for ( ; ; ) {
    Status = gBS->WaitForEvent (1, &gST->ConIn->WaitForKey, &EventIdx);
    if (EFI_ERROR (Status)) {
      gBS->Stall (50000);
      continue;
    }

    Status = gST->ConIn->ReadKeyStroke (gST->ConIn, &Key);
    if (EFI_ERROR (Status)) {
      continue;
    }

    if ((Key.UnicodeChar == L'u') || (Key.UnicodeChar == L'U') || (Key.UnicodeChar == CHAR_CARRIAGE_RETURN)) {
      LogPrint (TRUE, "\r\nLaunching \\EFI\\UniXNU\\UniXNU-safe.efi ...\r\n");
      if ((LoadedImage != NULL) && (LoadedImage->DeviceHandle != NULL)) {
        Status = LaunchSafeUniXnu (ImageHandle, LoadedImage->DeviceHandle);
        LogPrint (TRUE, "UniXNU-safe.efi returned: %r\r\n", Status);
      } else {
        LogPrint (TRUE, "No DeviceHandle for launch.\r\n");
      }
    } else if ((Key.UnicodeChar == L'f') || (Key.UnicodeChar == L'F')) {
      UINT32  MdssVer = *(volatile UINT32 *)(UINTN)0x0AE00000ULL;
      UINT64  RealFb  = ((MdssVer >> 16) == 0x5001U) ? (UINT64)(*(volatile UINT32 *)(UINTN)0x0AE05014ULL) : 0ULL;

      if (RealFb != 0) {
        volatile UINT32  *Fb0 = (volatile UINT32 *)(UINTN)RealFb;
        volatile UINT32  *FbM = (volatile UINT32 *)(UINTN)(RealFb + 0x400000ULL);
        UINT32           X;
        UINT32           Y;

        LogPrint (
          TRUE,
          "MDP VIG0 FB 0x%lx +0: %08x %08x %08x %08x | +4M: %08x %08x %08x %08x\r\n",
          RealFb,
          Fb0[0], Fb0[1], Fb0[2], Fb0[3],
          FbM[0], FbM[1], FbM[2], FbM[3]
          );
        for (Y = 0; Y < 400; Y++) {
          for (X = 0; X < 1600; X++) {
            FbM[(UINTN)Y * 1600 + X] = 0x00FF0000U;
          }
        }

        CleanDcacheRange (RealFb + 0x400000ULL, 400U * 1600U * 4U);
        LogPrint (TRUE, "Painted 400x1600 RED at live MDP FB 0x%lx (+4MiB)!\r\n", RealFb + 0x400000ULL);
        if ((LoadedImage != NULL) && (LoadedImage->DeviceHandle != NULL)) {
          SaveProbeLog (LoadedImage->DeviceHandle, &SavedBytes);
        }
      } else {
        LogPrint (TRUE, "Live MDP VIG0 FB not found (MDSS=0x%08x).\r\n", MdssVer);
      }
    } else if ((Key.UnicodeChar == L'b') || (Key.UnicodeChar == L'B')) {
      if (Gop != NULL) {
        EFI_GRAPHICS_OUTPUT_BLT_PIXEL  White = { 0xFF, 0xFF, 0xFF, 0x00 };
        EFI_STATUS                     Bst;

        Bst = Gop->Blt (Gop, &White, EfiBltVideoFill, 0, 0, 0, 0, 16, 16, 0);
        LogPrint (TRUE, "Gop->Blt 16x16 white at (0,0): %r\r\n", Bst);
      } else {
        LogPrint (TRUE, "Gop is NULL.\r\n");
      }
    } else if ((Key.UnicodeChar == L'm') || (Key.UnicodeChar == L'M')) {
      STATIC CONST UINT32  kPipeOffs[8] = {
        0x4000, 0x6000, 0x8000, 0xA000,
        0x24000, 0x26000, 0x28000, 0x2A000
      };
      STATIC CONST CHAR8   *kPipeNames[8] = {
        "VIG0", "VIG1", "VIG2", "VIG3",
        "DMA0", "DMA1", "DMA2", "DMA3"
      };
      UINT32  MdssVer = *(volatile UINT32 *)(UINTN)0x0AE00000ULL;
      UINT32  MdpVer  = *(volatile UINT32 *)(UINTN)0x0AE01000ULL;
      UINT32  I;

      LogPrint (TRUE, "\r\n--- MDSS/MDP Probe (0x0AE00000) ---\r\n");
      LogPrint (TRUE, "MDSS_HW_VER=0x%08x  MDP_HW_VER=0x%08x\r\n", MdssVer, MdpVer);
      for (I = 0; I < 6; I++) {
        UINTN   Ctl    = (UINTN)(0x0AE02000ULL + I * 0x200ULL);
        UINT32  Layer0 = *(volatile UINT32 *)(Ctl + 0x00);
        UINT32  Top    = *(volatile UINT32 *)(Ctl + 0x14);
        UINT32  Active = *(volatile UINT32 *)(Ctl + 0x18);

        if ((Layer0 != 0) || (Top != 0) || (Active != 0)) {
          LogPrint (TRUE, "  CTL_%u: LAYER0=0x%08x TOP=0x%08x ACTIVE=0x%08x\r\n", I, Layer0, Top, Active);
        }
      }

      for (I = 0; I < 8; I++) {
        UINTN   Pipe   = (UINTN)(0x0AE01000ULL + kPipeOffs[I]);
        UINT32  SrcSz  = *(volatile UINT32 *)(Pipe + 0x00);
        UINT32  OutSz  = *(volatile UINT32 *)(Pipe + 0x0C);
        UINT32  Addr0  = *(volatile UINT32 *)(Pipe + 0x14);
        UINT32  Stride = *(volatile UINT32 *)(Pipe + 0x24);
        UINT32  Fmt    = *(volatile UINT32 *)(Pipe + 0x30);

        if ((Addr0 != 0) || (SrcSz != 0)) {
          LogPrint (
            TRUE,
            "  %a: SRC=0x%08x OUT=0x%08x ADDR0=0x%08x STR=%u FMT=0x%08x\r\n",
            kPipeNames[I], SrcSz, OutSz, Addr0, Stride, Fmt
            );
        }
      }

      if ((LoadedImage != NULL) && (LoadedImage->DeviceHandle != NULL)) {
        Status = SaveProbeLog (LoadedImage->DeviceHandle, &SavedBytes);
        LogPrint (TRUE, "Updated PROBE.TXT (%u bytes, %r)\r\n", (UINT32)SavedBytes, Status);
      }
    } else if ((Key.UnicodeChar == L'r') || (Key.UnicodeChar == L'R')) {
      gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, 0, NULL);
    } else if ((Key.UnicodeChar == L's') || (Key.UnicodeChar == L'S')) {
      gRT->ResetSystem (EfiResetShutdown, EFI_SUCCESS, 0, NULL);
    }
  }
}
