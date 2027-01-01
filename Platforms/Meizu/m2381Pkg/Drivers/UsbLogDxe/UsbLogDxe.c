/** @file
  UsbLogDxe: Live USB UEFI log server over Qualcomm EFI_USB_DEVICE_PROTOCOL.

  Mirrors gST->ConOut->OutputString (DarwinBoot Print() output) into the
  shared FB_LOG_RING alongside FrameBufferSerialPortLib DEBUG() logs, and
  serves the ring buffer over USB bulk endpoints using the standard fastboot
  wire protocol (VID 0x18D1 / PID 0xD00D, interface class FF/42/03) so any
  host with fastboot installed can run `fastboot oem log` directly while
  the device is in the UniXNU UEFI menu.

  Cleanly stops the USB peripheral controller and timer on ExitBootServices
  before XNU takes ownership of DWC3.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>

#include <Guid/EventGroup.h>
#include <IndustryStandard/Usb.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferHandoff.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/MemoryMapHelperLib.h>
#include <Library/PrintLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include <Protocol/SimpleTextOut.h>
#include <Protocol/UsbIo.h>

//
// Local Qualcomm EFI_USB_DEVICE_PROTOCOL declarations (avoids EFIUsbEx.h
// redefinition collisions with Mu_Basecore IndustryStandard/Usb.h).
//
extern EFI_GUID  gEfiUsbDeviceProtocolGuid;

#define USBLOG_DESC_TYPE_DEVICE_QUALIFIER  0x06
#define USBLOG_DESC_TYPE_SS_EP_COMPANION   0x30

typedef enum {
  UsbDeviceEventNoEvent = 0,
  UsbDeviceEventDeviceStateChange,
  UsbDeviceEventTransferNotification,
  UsbDeviceEventOemEvent
} USB_DEVICE_EVENT;

typedef enum {
  UsbDeviceTransferStatusActive = 0,
  UsbDeviceTransferStatusCompleteOK,
  UsbDeviceTransferStatusCancelled,
  UsbDeviceTransferStatusCompleteError
} USB_DEVICE_TRANSFER_STATUS;

typedef enum {
  UsbDeviceStateConnected = 0,
  UsbDeviceStateDisconnected
} USB_DEVICE_STATE;

typedef struct {
  USB_DEVICE_TRANSFER_STATUS  Status;
  UINT8                       EndpointIndex;
  UINTN                       BytesCompleted;
  VOID                        *DataBuffer;
} USB_DEVICE_TRANSFER_OUTCOME;

typedef struct {
  EFI_GUID  DataGuid;
  UINTN     VersionNumber;
  UINTN     Size;
  VOID      *Context;
} USB_DEVICE_OEM_DATA;

typedef union {
  USB_DEVICE_STATE             DeviceState;
  USB_DEVICE_TRANSFER_OUTCOME  TransferOutcome;
  USB_DEVICE_OEM_DATA          OemData;
} USB_DEVICE_EVENT_DATA;

#pragma pack(1)
typedef struct {
  UINT8   Length;
  UINT8   DescriptorType;
  UINT16  BcdUSB;
  UINT8   DeviceClass;
  UINT8   DeviceSubClass;
  UINT8   DeviceProtocol;
  UINT8   MaxPacketSize0;
  UINT8   NumConfigurations;
  UINT8   Reserved;
} USBLOG_DEVICE_QUALIFIER_DESC;

typedef struct {
  UINT8   Length;
  UINT8   DescriptorType;
  UINT8   MaxBurst;
  UINT8   Attributes;
  UINT16  BytesPerInterval;
} USBLOG_SS_EP_COMPANION_DESC;
#pragma pack()

typedef struct {
  EFI_USB_DEVICE_DESCRIPTOR     *DeviceDescriptor;
  VOID                          **Descriptors;
  EFI_USB_DEVICE_DESCRIPTOR     *SSDeviceDescriptor;
  VOID                          **SSDescriptors;
  USBLOG_DEVICE_QUALIFIER_DESC  *DeviceQualifierDescriptor;
  VOID                          *BinaryDeviceOjectStore;
  UINT8                         StringDescriptorCount;
  EFI_USB_STRING_DESCRIPTOR     **StringDescritors;
} USB_DEVICE_DESCRIPTOR_SET;

typedef EFI_STATUS (*USB_DEVICE_START) (
  IN EFI_USB_DEVICE_DESCRIPTOR     *DeviceDescriptor,
  IN VOID                          **Descriptors,
  IN USBLOG_DEVICE_QUALIFIER_DESC  *DeviceQualifierDescriptor,
  IN VOID                          *BinaryDeviceOjectStore,
  IN UINT8                         StringDescriptorCount,
  IN EFI_USB_STRING_DESCRIPTOR     **StringDescritors
  );
typedef EFI_STATUS (*USB_DEVICE_SEND) (IN UINT8 EndpointIndex, IN UINTN Size, IN VOID *Buffer);
typedef EFI_STATUS (EFIAPI *USB_DEVICE_HANDLE_EVENT) (OUT USB_DEVICE_EVENT *Event, OUT UINTN *DataSize, OUT USB_DEVICE_EVENT_DATA *EventData);
typedef EFI_STATUS (EFIAPI *USB_DEVICE_ALLOCATE_TRANSFER_BUFFER) (IN UINTN Size, OUT VOID **Buffer);
typedef EFI_STATUS (EFIAPI *USB_DEVICE_FREE_TRANSFER_BUFFER) (IN VOID *Buffer);
typedef EFI_STATUS (*USB_DEVICE_STOP) (VOID);
typedef EFI_STATUS (*USB_DEVICE_ABORT_XFER) (IN UINT8 EndpointIndex);
typedef EFI_STATUS (EFIAPI *USB_DEVICE_SET_ENDPOINT_STALL_STATE) (IN UINT8 EndpointIndex, IN BOOLEAN State);
typedef EFI_STATUS (*USB_DEVICE_START_EX) (IN USB_DEVICE_DESCRIPTOR_SET *UsbDevDescSet);

typedef struct {
  UINTN                                 Revision;
  USB_DEVICE_START                      Start;
  USB_DEVICE_SEND                       Send;
  USB_DEVICE_HANDLE_EVENT               HandleEvent;
  USB_DEVICE_ALLOCATE_TRANSFER_BUFFER   AllocateTransferBuffer;
  USB_DEVICE_FREE_TRANSFER_BUFFER       FreeTransferBuffer;
  USB_DEVICE_STOP                       Stop;
  USB_DEVICE_ABORT_XFER                 AbortXfer;
  USB_DEVICE_SET_ENDPOINT_STALL_STATE   SetEndpointStallState;
  USB_DEVICE_START_EX                   StartEx;
} EFI_USB_DEVICE_PROTOCOL;

// Qualcomm UsbDeviceDxe endpoint encoding (verified against m2381 UsbDeviceDxe):
//   EndpointNum = EndpointIndex & 0x0F
//   Direction   = (EndpointIndex >> 7) & 0x01  (0 = OUT/Rx, 1 = IN/Tx)
#define USB_LOG_EP_OUT             0x01
#define USB_LOG_EP_IN              0x81
#define USB_LOG_XFER_BUF_SIZE      4096
#define USB_LOG_POLL_PERIOD_100NS  50000ULL  // 5 ms
#define USB_LOG_MAX_INFO_PAYLOAD   60        // "INFO" (4) + 60 = 64 B packet
#define USB_LOG_DEFAULT_TAIL       8192

typedef enum {
  UsbLogStateIdle = 0,
  UsbLogStateWaitCmd,
  UsbLogStateStreamLog,
  UsbLogStateSendFinal
} USB_LOG_STATE;

typedef enum {
  UsbLogActionNone = 0,
  UsbLogActionReboot,
  UsbLogActionRebootBootloader,
  UsbLogActionShutdown
} USB_LOG_POST_ACTION;

//
// USB Descriptors (100% aligned with Meizu m2381 ABL fastboot descriptors)
//
#pragma pack(1)
typedef struct {
  EFI_USB_CONFIG_DESCRIPTOR     Config;
  EFI_USB_INTERFACE_DESCRIPTOR  Interface;
  EFI_USB_ENDPOINT_DESCRIPTOR   EpIn;
  EFI_USB_ENDPOINT_DESCRIPTOR   EpOut;
} USB_LOG_HS_CONFIG;

typedef struct {
  EFI_USB_CONFIG_DESCRIPTOR     Config;
  EFI_USB_INTERFACE_DESCRIPTOR  Interface;
  EFI_USB_ENDPOINT_DESCRIPTOR   EpIn;
  USBLOG_SS_EP_COMPANION_DESC   EpInComp;
  EFI_USB_ENDPOINT_DESCRIPTOR   EpOut;
  USBLOG_SS_EP_COMPANION_DESC   EpOutComp;
} USB_LOG_SS_CONFIG;

typedef struct {
  UINT8   Length;
  UINT8   DescriptorType;
  CHAR16  String[16];
} USB_LOG_STR_DESC;
#pragma pack()

STATIC EFI_USB_DEVICE_DESCRIPTOR  mDeviceDesc = {
  sizeof (EFI_USB_DEVICE_DESCRIPTOR),
  USB_DESC_TYPE_DEVICE,
  0x0210,       // bcdUSB 2.10 (with BOS)
  0x00,         // DeviceClass (defined at interface)
  0x00,         // DeviceSubClass
  0x00,         // DeviceProtocol
  64,           // MaxPacketSize0
  0x18D1,       // idVendor  (Google / Android fastboot WinUSB)
  0xD00D,       // idProduct (Fastboot)
  0x0100,       // bcdDevice
  1,            // StrManufacturer
  2,            // StrProduct
  3,            // StrSerialNumber
  1             // NumConfigurations
};

STATIC EFI_USB_DEVICE_DESCRIPTOR  mSsDeviceDesc = {
  sizeof (EFI_USB_DEVICE_DESCRIPTOR),
  USB_DESC_TYPE_DEVICE,
  0x0300,       // bcdUSB 3.00
  0x00,
  0x00,
  0x00,
  9,            // 2^9 = 512 bytes for SuperSpeed EP0
  0x18D1,
  0xD00D,
  0x0100,
  1,
  2,
  3,
  1
};

STATIC USB_LOG_HS_CONFIG  mHsConfig = {
  {
    sizeof (EFI_USB_CONFIG_DESCRIPTOR),
    USB_DESC_TYPE_CONFIG,
    sizeof (USB_LOG_HS_CONFIG),
    1,          // NumInterfaces
    1,          // ConfigurationValue
    0,          // Configuration string
    0xC0,       // Self-powered
    0xFA        // 500 mA
  },
  {
    sizeof (EFI_USB_INTERFACE_DESCRIPTOR),
    USB_DESC_TYPE_INTERFACE,
    0,          // InterfaceNumber
    0,          // AlternateSetting
    2,          // NumEndpoints
    0xFF,       // Vendor-specific (Fastboot)
    0x42,       // Android ADB/Fastboot subclass
    0x03,       // Fastboot protocol
    4           // Interface string
  },
  {
    sizeof (EFI_USB_ENDPOINT_DESCRIPTOR),
    USB_DESC_TYPE_ENDPOINT,
    USB_LOG_EP_IN,
    USB_ENDPOINT_BULK,
    512,
    0
  },
  {
    sizeof (EFI_USB_ENDPOINT_DESCRIPTOR),
    USB_DESC_TYPE_ENDPOINT,
    USB_LOG_EP_OUT,
    USB_ENDPOINT_BULK,
    512,
    0
  }
};

STATIC USB_LOG_SS_CONFIG  mSsConfig = {
  {
    sizeof (EFI_USB_CONFIG_DESCRIPTOR),
    USB_DESC_TYPE_CONFIG,
    sizeof (USB_LOG_SS_CONFIG),
    1,
    1,
    0,
    0xC0,
    0xFA
  },
  {
    sizeof (EFI_USB_INTERFACE_DESCRIPTOR),
    USB_DESC_TYPE_INTERFACE,
    0,
    0,
    2,
    0xFF,
    0x42,
    0x03,
    4
  },
  {
    sizeof (EFI_USB_ENDPOINT_DESCRIPTOR),
    USB_DESC_TYPE_ENDPOINT,
    USB_LOG_EP_IN,
    USB_ENDPOINT_BULK,
    1024,
    0
  },
  {
    sizeof (USBLOG_SS_EP_COMPANION_DESC),
    USBLOG_DESC_TYPE_SS_EP_COMPANION,
    0,          // MaxBurst = 0 (1 packet/burst)
    0,
    0
  },
  {
    sizeof (EFI_USB_ENDPOINT_DESCRIPTOR),
    USB_DESC_TYPE_ENDPOINT,
    USB_LOG_EP_OUT,
    USB_ENDPOINT_BULK,
    1024,
    0
  },
  {
    sizeof (USBLOG_SS_EP_COMPANION_DESC),
    USBLOG_DESC_TYPE_SS_EP_COMPANION,
    0,
    0,
    0
  }
};

STATIC USBLOG_DEVICE_QUALIFIER_DESC  mDevQualifier = {
  sizeof (USBLOG_DEVICE_QUALIFIER_DESC),
  USBLOG_DESC_TYPE_DEVICE_QUALIFIER,
  0x0200,
  0xFF,
  0xFF,
  0xFF,
  64,
  1,
  0
};

// Standard USB 3.0 BOS (22 bytes: BOS header + USB 2.0 Ext + SuperSpeed Cap)
STATIC UINT8  mBosDesc[22] = {
  0x05, 0x0F, 0x16, 0x00, 0x02,
  0x07, 0x10, 0x02, 0x02, 0x00, 0x00, 0x00,
  0x0A, 0x10, 0x03, 0x00, 0x0E, 0x00, 0x01, 0x07, 0x65, 0x00
};

STATIC USB_LOG_STR_DESC  mStrLang = {
  4, USB_DESC_TYPE_STRING, { 0x0409 }
};
STATIC USB_LOG_STR_DESC  mStrMfg = {
  2 + 5 * 2, USB_DESC_TYPE_STRING, L"Meizu"
};
STATIC USB_LOG_STR_DESC  mStrProd = {
  2 + 12 * 2, USB_DESC_TYPE_STRING, L"UniXNU-m2381"
};
STATIC USB_LOG_STR_DESC  mStrSerial = {
  2 + 10 * 2, USB_DESC_TYPE_STRING, L"m2381-uefi"
};
STATIC USB_LOG_STR_DESC  mStrIntf = {
  2 + 8 * 2, USB_DESC_TYPE_STRING, L"fastboot"
};

STATIC VOID                       *mHsDescTable[1] = { &mHsConfig };
STATIC VOID                       *mSsDescTable[1] = { &mSsConfig };
STATIC EFI_USB_STRING_DESCRIPTOR  *mStrTable[5]    = {
  (EFI_USB_STRING_DESCRIPTOR *)&mStrLang,
  (EFI_USB_STRING_DESCRIPTOR *)&mStrMfg,
  (EFI_USB_STRING_DESCRIPTOR *)&mStrProd,
  (EFI_USB_STRING_DESCRIPTOR *)&mStrSerial,
  (EFI_USB_STRING_DESCRIPTOR *)&mStrIntf
};

STATIC USB_DEVICE_DESCRIPTOR_SET  mDescSet = {
  &mDeviceDesc,
  mHsDescTable,
  &mSsDeviceDesc,
  mSsDescTable,
  &mDevQualifier,
  mBosDesc,
  5,
  mStrTable
};

//
// Driver runtime state
//
STATIC EFI_USB_DEVICE_PROTOCOL  *mUsbDev          = NULL;
STATIC VOID                     *mRxBuf           = NULL;
STATIC VOID                     *mTxBuf           = NULL;
STATIC EFI_EVENT                mPollTimer        = NULL;
STATIC EFI_EVENT                mExitBootEvent    = NULL;
STATIC EFI_EVENT                mReadyToBootEvent = NULL;
STATIC BOOLEAN                  mUsbStarted       = FALSE;
STATIC BOOLEAN                  mUsbConnected     = FALSE;
STATIC BOOLEAN                  mStopped          = FALSE;
STATIC USB_LOG_STATE            mState            = UsbLogStateIdle;
STATIC USB_LOG_POST_ACTION      mPostAction       = UsbLogActionNone;

STATIC UINT8                    *mSnapshotBuf     = NULL;
STATIC UINTN                    mSnapshotLen      = 0;
STATIC UINTN                    mSnapshotCursor   = 0;
STATIC CHAR8                    mFinalMsg[65];

STATIC volatile FB_LOG_RING     *mRing            = NULL;
STATIC EFI_TEXT_STRING          mOrigOutputString = NULL;
STATIC BOOLEAN                  mInTee            = FALSE;

STATIC
volatile FB_LOG_RING *
LocateLogRing (
  VOID
  )
{
  EFI_MEMORY_REGION_DESCRIPTOR  FbRegion;
  volatile FB_LOG_RING          *Ring;

  if (mRing != NULL) {
    return mRing;
  }

  ZeroMem (&FbRegion, sizeof (FbRegion));
  LocateMemoryRegionByName ("Display Reserved", &FbRegion);
  if ((FbRegion.Address == 0) && (FbRegion.Length == 0)) {
    LocateMemoryRegionByName ("Display_Reserved", &FbRegion);
  }

  if ((FbRegion.Address == 0) || (FbRegion.Length < FB_LOG_RING_OFFSET + 0x00B00000ULL)) {
    return NULL;
  }

  Ring = (volatile FB_LOG_RING *)(UINTN)(FbRegion.Address + FbRegion.Length - FB_LOG_RING_OFFSET);
  if (Ring->Magic != FB_LOG_RING_MAGIC) {
    Ring->WritePos   = 0;
    Ring->TotalBytes = 0;
    Ring->Reserved   = 0;
    Ring->Magic      = FB_LOG_RING_MAGIC;
  }

  mRing = Ring;
  return mRing;
}

STATIC
VOID
RingAppendAscii (
  IN CONST UINT8  *Data,
  IN UINTN        Length
  )
{
  volatile FB_LOG_RING  *Ring;
  UINT32                Pos;
  UINT32                Total;
  UINTN                 Index;

  Ring = LocateLogRing ();
  if ((Ring == NULL) || (Data == NULL) || (Length == 0)) {
    return;
  }

  Pos   = Ring->WritePos;
  Total = Ring->TotalBytes;
  if (Pos >= FB_LOG_RING_DATA_SZ) {
    Pos = 0;
  }

  for (Index = 0; Index < Length; Index++) {
    Ring->Data[Pos] = Data[Index];
    Pos++;
    if (Pos >= FB_LOG_RING_DATA_SZ) {
      Pos = 0;
    }

    if (Total != MAX_UINT32) {
      Total++;
    }
  }

  Ring->WritePos   = Pos;
  Ring->TotalBytes = Total;
}

STATIC
EFI_STATUS
EFIAPI
TeeConOutOutputString (
  IN EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL  *This,
  IN CHAR16                           *String
  )
{
  UINT8  Chunk[128];
  UINTN  Count;
  UINTN  Index;

  if (!mInTee && !mStopped && (String != NULL)) {
    mInTee = TRUE;
    Count  = 0;
    for (Index = 0; String[Index] != L'\0'; Index++) {
      CHAR16  Ch = String[Index];
      UINT8   Byte;

      if ((Ch == L'\r') || (Ch == L'\n') || (Ch == L'\t') || ((Ch >= 0x20) && (Ch <= 0x7E))) {
        Byte = (UINT8)Ch;
      } else {
        Byte = (UINT8)'?';
      }

      Chunk[Count++] = Byte;
      if (Count == sizeof (Chunk)) {
        RingAppendAscii (Chunk, Count);
        Count = 0;
      }
    }

    if (Count > 0) {
      RingAppendAscii (Chunk, Count);
    }

    mInTee = FALSE;
  }

  return mOrigOutputString (This, String);
}

STATIC
VOID
FreeSnapshot (
  VOID
  )
{
  if (mSnapshotBuf != NULL) {
    FreePool (mSnapshotBuf);
    mSnapshotBuf = NULL;
  }

  mSnapshotLen    = 0;
  mSnapshotCursor = 0;
}

STATIC
EFI_STATUS
ArmRx (
  VOID
  )
{
  if (!mUsbConnected || (mUsbDev == NULL) || (mRxBuf == NULL)) {
    mState = UsbLogStateIdle;
    return EFI_NOT_READY;
  }

  mState = UsbLogStateWaitCmd;
  return mUsbDev->Send (USB_LOG_EP_OUT, 1024, mRxBuf);
}

STATIC
EFI_STATUS
SendTxPacket (
  IN CONST CHAR8  *Text,
  IN USB_LOG_STATE NextState
  )
{
  UINTN  Len;

  if (!mUsbConnected || (mUsbDev == NULL) || (mTxBuf == NULL)) {
    mState = UsbLogStateIdle;
    return EFI_NOT_READY;
  }

  Len = AsciiStrLen (Text);
  if (Len > 64) {
    Len = 64;
  }

  CopyMem (mTxBuf, Text, Len);
  mState = NextState;
  return mUsbDev->Send (USB_LOG_EP_IN, Len, mTxBuf);
}

STATIC
VOID
SendNextLogChunk (
  VOID
  )
{
  CHAR8  Packet[65];
  UINTN  Out;
  UINT8  Ch;

  if ((mSnapshotBuf == NULL) || (mSnapshotCursor >= mSnapshotLen)) {
    FreeSnapshot ();
    SendTxPacket (mFinalMsg, UsbLogStateSendFinal);
    return;
  }

  // Skip leading CR/LF so blank lines do not waste fastboot packets
  while ((mSnapshotCursor < mSnapshotLen) &&
         ((mSnapshotBuf[mSnapshotCursor] == '\r') || (mSnapshotBuf[mSnapshotCursor] == '\n')))
  {
    mSnapshotCursor++;
  }

  if (mSnapshotCursor >= mSnapshotLen) {
    FreeSnapshot ();
    SendTxPacket (mFinalMsg, UsbLogStateSendFinal);
    return;
  }

  Packet[0] = 'I';
  Packet[1] = 'N';
  Packet[2] = 'F';
  Packet[3] = 'O';
  Out       = 4;

  while ((mSnapshotCursor < mSnapshotLen) && (Out < 4 + USB_LOG_MAX_INFO_PAYLOAD)) {
    Ch = mSnapshotBuf[mSnapshotCursor++];
    if (Ch == '\n') {
      break;
    }

    if (Ch == '\r') {
      continue;
    }

    if ((Ch < 0x20) || (Ch >= 0x7F)) {
      Ch = ' ';
    }

    Packet[Out++] = (CHAR8)Ch;
  }

  Packet[Out] = '\0';
  SendTxPacket (Packet, UsbLogStateStreamLog);
}

STATIC
VOID
BeginLogStream (
  IN UINTN  TailLimit,
  IN UINTN  SkipOffset
  )
{
  volatile FB_LOG_RING  *Ring;
  UINT32                Total;
  UINT32                WritePos;
  UINTN                 Available;
  UINTN                 StartIdx;
  UINTN                 CopyLen;
  UINTN                 FirstPart;
  UINTN                 SecondPart;

  FreeSnapshot ();
  Ring = LocateLogRing ();
  if (Ring == NULL) {
    SendTxPacket ("FAILlog ring unavailable", UsbLogStateSendFinal);
    return;
  }

  Total    = Ring->TotalBytes;
  WritePos = Ring->WritePos;
  if (WritePos >= FB_LOG_RING_DATA_SZ) {
    WritePos = 0;
  }

  Available = (Total < FB_LOG_RING_DATA_SZ) ? (UINTN)Total : (UINTN)FB_LOG_RING_DATA_SZ;
  if (Available == 0) {
    SendTxPacket ("OKAY0", UsbLogStateSendFinal);
    return;
  }

  if (TailLimit > 0) {
    CopyLen  = (TailLimit < Available) ? TailLimit : Available;
    StartIdx = (WritePos + FB_LOG_RING_DATA_SZ - CopyLen) % FB_LOG_RING_DATA_SZ;
  } else {
    UINTN  RingStart = (Total < FB_LOG_RING_DATA_SZ) ? 0 : (UINTN)WritePos;
    if (SkipOffset >= Available) {
      AsciiSPrint (mFinalMsg, sizeof (mFinalMsg), "OKAY%u", Total);
      SendTxPacket (mFinalMsg, UsbLogStateSendFinal);
      return;
    }

    CopyLen  = Available - SkipOffset;
    StartIdx = (RingStart + SkipOffset) % FB_LOG_RING_DATA_SZ;
  }

  mSnapshotBuf = AllocatePool (CopyLen);
  if (mSnapshotBuf == NULL) {
    SendTxPacket ("FAILout of memory", UsbLogStateSendFinal);
    return;
  }

  FirstPart = FB_LOG_RING_DATA_SZ - StartIdx;
  if (FirstPart > CopyLen) {
    FirstPart = CopyLen;
  }

  SecondPart = CopyLen - FirstPart;
  CopyMem (mSnapshotBuf, (CONST VOID *)(UINTN)&Ring->Data[StartIdx], FirstPart);
  if (SecondPart > 0) {
    CopyMem (mSnapshotBuf + FirstPart, (CONST VOID *)(UINTN)&Ring->Data[0], SecondPart);
  }

  mSnapshotLen    = CopyLen;
  mSnapshotCursor = 0;
  AsciiSPrint (mFinalMsg, sizeof (mFinalMsg), "OKAY%u", Total);
  SendNextLogChunk ();
}

STATIC
UINTN
ParseSimpleUint (
  IN CONST CHAR8  *Str
  )
{
  UINTN  Val = 0;

  while (*Str == ' ') {
    Str++;
  }

  while ((*Str >= '0') && (*Str <= '9')) {
    Val = Val * 10 + (UINTN)(*Str - '0');
    Str++;
  }

  return Val;
}

STATIC
VOID
HandleFastbootCommand (
  IN CHAR8  *Cmd,
  IN UINTN  Len
  )
{
  CHAR8                 Reply[65];
  volatile FB_LOG_RING  *Ring;

  if (Len >= 64) {
    Len = 63;
  }

  Cmd[Len] = '\0';
  while ((Len > 0) && ((Cmd[Len - 1] == '\r') || (Cmd[Len - 1] == '\n') || (Cmd[Len - 1] == ' '))) {
    Cmd[--Len] = '\0';
  }

  mPostAction = UsbLogActionNone;

  if (AsciiStrCmp (Cmd, "getvar:version") == 0) {
    SendTxPacket ("OKAY0.4", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "getvar:product") == 0) {
    SendTxPacket ("OKAYm2381-uefi", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "getvar:serialno") == 0) {
    SendTxPacket ("OKAYm2381-uefi", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "getvar:max-download-size") == 0) {
    SendTxPacket ("OKAY0x100000", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "getvar:log-bytes") == 0) {
    Ring = LocateLogRing ();
    AsciiSPrint (Reply, sizeof (Reply), "OKAY%u", (Ring != NULL) ? Ring->TotalBytes : 0);
    SendTxPacket (Reply, UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "getvar:all") == 0) {
    CHAR8  *Summary;
    UINTN  SummaryLen;

    Ring = LocateLogRing ();
    FreeSnapshot ();
    Summary = AllocateZeroPool (256);
    if (Summary != NULL) {
      SummaryLen = AsciiSPrint (
                     Summary,
                     256,
                     "product: m2381-uefi\nmode: unixnu-uefi-menu\nlog-bytes: %u\ncommands: oem log | oem tail | oem clear | reboot-bootloader\n",
                     (Ring != NULL) ? Ring->TotalBytes : 0
                     );
      mSnapshotBuf    = (UINT8 *)Summary;
      mSnapshotLen    = SummaryLen;
      mSnapshotCursor = 0;
      AsciiStrCpyS (mFinalMsg, sizeof (mFinalMsg), "OKAY");
      SendNextLogChunk ();
    } else {
      SendTxPacket ("OKAY", UsbLogStateSendFinal);
    }
  } else if (AsciiStrnCmp (Cmd, "getvar:", 7) == 0) {
    SendTxPacket ("FAILunknown variable", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "oem log") == 0) {
    BeginLogStream (0, 0);
  } else if (AsciiStrnCmp (Cmd, "oem log ", 8) == 0) {
    BeginLogStream (0, ParseSimpleUint (Cmd + 8));
  } else if (AsciiStrCmp (Cmd, "oem tail") == 0) {
    BeginLogStream (USB_LOG_DEFAULT_TAIL, 0);
  } else if (AsciiStrnCmp (Cmd, "oem tail ", 9) == 0) {
    UINTN  Limit = ParseSimpleUint (Cmd + 9);
    BeginLogStream ((Limit > 0) ? Limit : USB_LOG_DEFAULT_TAIL, 0);
  } else if (AsciiStrCmp (Cmd, "oem clear") == 0) {
    Ring = LocateLogRing ();
    if (Ring != NULL) {
      Ring->WritePos   = 0;
      Ring->TotalBytes = 0;
    }

    SendTxPacket ("OKAYcleared", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "reboot-bootloader") == 0) {
    mPostAction = UsbLogActionRebootBootloader;
    SendTxPacket ("OKAY", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "reboot") == 0) {
    mPostAction = UsbLogActionReboot;
    SendTxPacket ("OKAY", UsbLogStateSendFinal);
  } else if (AsciiStrCmp (Cmd, "oem shutdown") == 0) {
    mPostAction = UsbLogActionShutdown;
    SendTxPacket ("OKAY", UsbLogStateSendFinal);
  } else {
    SendTxPacket ("FAILunknown command (try: oem log, oem tail, reboot-bootloader)", UsbLogStateSendFinal);
  }
}

STATIC
VOID
RunPendingPostAction (
  VOID
  )
{
  USB_LOG_POST_ACTION  Action = mPostAction;

  mPostAction = UsbLogActionNone;
  if (Action == UsbLogActionNone) {
    return;
  }

  // Give the host a brief moment to read the final OKAY before resetting
  gBS->Stall (50000);

  if (Action == UsbLogActionRebootBootloader) {
    CHAR16  Reason[] = L"bootloader";
    gRT->ResetSystem (EfiResetWarm, EFI_SUCCESS, sizeof (Reason), Reason);
    gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, sizeof (Reason), Reason);
  } else if (Action == UsbLogActionReboot) {
    gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, 0, NULL);
  } else if (Action == UsbLogActionShutdown) {
    gRT->ResetSystem (EfiResetShutdown, EFI_SUCCESS, 0, NULL);
  }
}

STATIC
VOID
EFIAPI
UsbLogPollTimer (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  EFI_STATUS             Status;
  USB_DEVICE_EVENT       UsbEvent;
  UINTN                  DataSize;
  USB_DEVICE_EVENT_DATA  EventData;
  UINTN                  Iter;

  (VOID)Event;
  (VOID)Context;

  if (mStopped || !mUsbStarted || (mUsbDev == NULL)) {
    return;
  }

  if ((mOrigOutputString == NULL) && (gST != NULL) && (gST->ConOut != NULL) &&
      (gST->ConOut->OutputString != NULL) && (gST->ConOut->OutputString != TeeConOutOutputString))
  {
    mOrigOutputString        = gST->ConOut->OutputString;
    gST->ConOut->OutputString = TeeConOutOutputString;
  }

  for (Iter = 0; Iter < 16; Iter++) {
    UsbEvent = UsbDeviceEventNoEvent;
    DataSize = sizeof (EventData);
    ZeroMem (&EventData, sizeof (EventData));

    Status = mUsbDev->HandleEvent (&UsbEvent, &DataSize, &EventData);
    if (EFI_ERROR (Status) || (UsbEvent == UsbDeviceEventNoEvent)) {
      break;
    }

    if (UsbEvent == UsbDeviceEventDeviceStateChange) {
      if (EventData.DeviceState == UsbDeviceStateConnected) {
        mUsbConnected = TRUE;
        FreeSnapshot ();
        ArmRx ();
      } else if (EventData.DeviceState == UsbDeviceStateDisconnected) {
        mUsbConnected = FALSE;
        mState        = UsbLogStateIdle;
        FreeSnapshot ();
      }
    } else if (UsbEvent == UsbDeviceEventTransferNotification) {
      USB_DEVICE_TRANSFER_OUTCOME  *Outcome = &EventData.TransferOutcome;

      if (Outcome->Status != UsbDeviceTransferStatusCompleteOK) {
        if (mUsbConnected) {
          FreeSnapshot ();
          ArmRx ();
        }
        continue;
      }

      if ((Outcome->EndpointIndex == USB_LOG_EP_OUT) && (mState == UsbLogStateWaitCmd)) {
        CHAR8  CmdBuf[65];
        UINTN  CopyLen = (Outcome->BytesCompleted < 64) ? Outcome->BytesCompleted : 64;

        CopyMem (CmdBuf, mRxBuf, CopyLen);
        CmdBuf[CopyLen] = '\0';
        HandleFastbootCommand (CmdBuf, CopyLen);
      } else if (Outcome->EndpointIndex == USB_LOG_EP_IN) {
        if (mState == UsbLogStateStreamLog) {
          SendNextLogChunk ();
        } else if (mState == UsbLogStateSendFinal) {
          if (mPostAction != UsbLogActionNone) {
            RunPendingPostAction ();
          } else {
            ArmRx ();
          }
        }
      }
    }
  }
}

STATIC
VOID
EFIAPI
UsbLogOnExitBootServices (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  (VOID)Event;
  (VOID)Context;

  mStopped = TRUE;

  if ((gST != NULL) && (gST->ConOut != NULL) && (mOrigOutputString != NULL) &&
      (gST->ConOut->OutputString == TeeConOutOutputString))
  {
    gST->ConOut->OutputString = mOrigOutputString;
  }

  if (mPollTimer != NULL) {
    gBS->SetTimer (mPollTimer, TimerCancel, 0);
  }

  if (mUsbStarted && (mUsbDev != NULL)) {
    mUsbDev->AbortXfer (USB_LOG_EP_IN);
    mUsbDev->AbortXfer (USB_LOG_EP_OUT);
    mUsbDev->Stop ();
    mUsbStarted   = FALSE;
    mUsbConnected = FALSE;
  }
}

STATIC
VOID
TryStartUsb (
  VOID
  )
{
  EFI_STATUS  Status;

  if (mStopped || mUsbStarted) {
    return;
  }

  if (mUsbDev == NULL) {
    Status = gBS->LocateProtocol (&gEfiUsbDeviceProtocolGuid, NULL, (VOID **)&mUsbDev);
    if (EFI_ERROR (Status) || (mUsbDev == NULL)) {
      DEBUG ((DEBUG_ERROR, "USBLOG: gEfiUsbDeviceProtocolGuid not found: %r\n", Status));
      return;
    }
  }

  if (mRxBuf == NULL) {
    Status = mUsbDev->AllocateTransferBuffer (USB_LOG_XFER_BUF_SIZE, &mRxBuf);
    if (EFI_ERROR (Status) || (mRxBuf == NULL)) {
      DEBUG ((DEBUG_ERROR, "USBLOG: AllocateTransferBuffer(Rx) failed: %r\n", Status));
      return;
    }
  }

  if (mTxBuf == NULL) {
    Status = mUsbDev->AllocateTransferBuffer (USB_LOG_XFER_BUF_SIZE, &mTxBuf);
    if (EFI_ERROR (Status) || (mTxBuf == NULL)) {
      DEBUG ((DEBUG_ERROR, "USBLOG: AllocateTransferBuffer(Tx) failed: %r\n", Status));
      mUsbDev->FreeTransferBuffer (mRxBuf);
      mRxBuf = NULL;
      return;
    }
  }

  if (mUsbDev->StartEx != NULL) {
    Status = mUsbDev->StartEx (&mDescSet);
  } else {
    Status = EFI_UNSUPPORTED;
  }

  if (EFI_ERROR (Status) && (mUsbDev->Start != NULL)) {
    DEBUG ((DEBUG_ERROR, "USBLOG: StartEx failed (%r), falling back to Start\n", Status));
    Status = mUsbDev->Start (
                        &mDeviceDesc,
                        mHsDescTable,
                        &mDevQualifier,
                        mBosDesc,
                        5,
                        mStrTable
                        );
  }

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "USBLOG: USB device start failed: %r\n", Status));
    return;
  }

  mUsbStarted = TRUE;

  if (mPollTimer == NULL) {
    Status = gBS->CreateEvent (
                    EVT_TIMER | EVT_NOTIFY_SIGNAL,
                    TPL_CALLBACK,
                    UsbLogPollTimer,
                    NULL,
                    &mPollTimer
                    );
    if (!EFI_ERROR (Status)) {
      gBS->SetTimer (mPollTimer, TimerPeriodic, USB_LOG_POLL_PERIOD_100NS);
    }
  }

  DEBUG ((DEBUG_ERROR, "USBLOG: fastboot USB log server ready (serial=m2381-uefi, cmds: oem log / oem tail)\n"));
}

STATIC
VOID
EFIAPI
UsbLogOnReadyToBoot (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  (VOID)Event;
  (VOID)Context;
  TryStartUsb ();
}

EFI_STATUS
EFIAPI
UsbLogDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  (VOID)ImageHandle;

  // Initialize shared log ring and tee ConOut->OutputString (DarwinBoot Print())
  LocateLogRing ();
  if ((SystemTable != NULL) && (SystemTable->ConOut != NULL) &&
      (SystemTable->ConOut->OutputString != NULL))
  {
    mOrigOutputString                  = SystemTable->ConOut->OutputString;
    SystemTable->ConOut->OutputString  = TeeConOutOutputString;
  }

  TryStartUsb ();

  gBS->CreateEventEx (
         EVT_NOTIFY_SIGNAL,
         TPL_CALLBACK,
         UsbLogOnReadyToBoot,
         NULL,
         &gEfiEventReadyToBootGuid,
         &mReadyToBootEvent
         );

  gBS->CreateEventEx (
         EVT_NOTIFY_SIGNAL,
         TPL_NOTIFY,
         UsbLogOnExitBootServices,
         NULL,
         &gEfiEventExitBootServicesGuid,
         &mExitBootEvent
         );

  return EFI_SUCCESS;
}
