#ifndef _FRAME_BUFFER_HANDOFF_H_
#define _FRAME_BUFFER_HANDOFF_H_

#include <Uefi.h>

//
// Geometry of the frame buffer that is really scanned out, published by a
// platform driver once the graphics output protocol exists. The early frame
// buffer log reads it on every write and falls back to its build-time
// geometry while Magic is not set.
//
// The record lives at the end of the "Display Reserved" region, below the
// log cursor. SEC clears that region at start, so a stale record cannot
// survive a restart of the firmware.
//
#define FB_HANDOFF_MAGIC   0x4F474246  // "FBGO"
#define FB_HANDOFF_OFFSET  0x40

typedef struct {
  UINT32                Magic;
  UINT32                Width;
  UINT32                Height;
  UINT32                PitchBytes;
  EFI_PHYSICAL_ADDRESS  Base;
} FB_HANDOFF;

//
// Shared circular log buffer in the unused tail of "Display Reserved"
// (1 MiB below the end of the 43 MiB region, well clear of active pixels
// and FB_HANDOFF). SEC zeroes Display Reserved at boot, so every module's
// FrameBufferSerialPortLib and UsbLogDxe share a single continuous UEFI log.
//
#define FB_LOG_RING_MAGIC    0x31474F4C  // "LOG1"
#define FB_LOG_RING_OFFSET   0x00100000  // 1 MiB before end of Display Reserved
#define FB_LOG_RING_DATA_SZ  (512 * 1024 - 16)

typedef struct {
  UINT32  Magic;
  UINT32  WritePos;
  UINT32  TotalBytes;
  UINT32  Reserved;
  UINT8   Data[FB_LOG_RING_DATA_SZ];
} FB_LOG_RING;

#endif /* _FRAME_BUFFER_HANDOFF_H_ */
