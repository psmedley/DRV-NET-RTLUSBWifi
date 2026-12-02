/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * usb16.h - OS/2 USBD 16-bit IDC wire structures and DATA16 / contiguous DMA buffer layout.
 *
 * USBD.SYS and OS/2 USB host controller drivers are 16-bit PDDs. Every pointer passed into
 * USBD via IDC (RP_GENIOCTL, RT_USBRB, RT_USBRB.buffer1/buffer2, RT_USBCLASS, RT_USBSETCONF,
 * RT_USBCANCEL) must be a 16:16 FARPTR16.
 *
 * Control/IDC request structures live in DATA16:usb16_base (808 bytes).
 * DMA data buffers (setup packet, sync bounce buffer, async RX ring, async TX slots) live
 * in one physically contiguous low-memory KernVMAlloc block mapped to g_usb_buf_sel.
 */
#ifndef RT_USB16_H
#define RT_USB16_H

#include "os2dd.h"

#pragma pack(push, 1)

/* USB 2.0 section 9.3: setup packet (8 bytes) */
typedef struct {
   UCHAR  bmRequestType;
   UCHAR  bRequest;
   USHORT wValue;
   USHORT wIndex;
   USHORT wLength;
} RT_SETUP;

/* USB 2.0 section 9.6.1: device descriptor (18 bytes) */
typedef struct {
   UCHAR  bLength;
   UCHAR  bDescriptorType;
   USHORT bcdUSB;
   UCHAR  bDeviceClass;
   UCHAR  bDeviceSubClass;
   UCHAR  bDeviceProtocol;
   UCHAR  bMaxPacketSize0;
   USHORT idVendor;
   USHORT idProduct;
   USHORT bcdDevice;
   UCHAR  iManufacturer;
   UCHAR  iProduct;
   UCHAR  iSerialNumber;
   UCHAR  bNumConfigurations;
} RT_DEVDESC;

/* USBPRM 6.1.3.3: device information handed to the class/client driver (USBD's segment, 39 bytes) */
typedef struct {
   UCHAR      ctrlID;
   UCHAR      deviceAddress;
   UCHAR      bConfigurationValue;
   UCHAR      bInterfaceNumber;
   UCHAR      lowSpeedDevice;
   UCHAR      portNum;
   USHORT     parentHubIndex;
   ULONG      rmDevHandle;
   RT_SETUP   clearStalled;
   RT_DEVDESC descriptor;
   UCHAR      configurationData[1];
} RT_DEVINFO;

/* USBPRM 6.1.1.1: I/O request block (55 bytes) */
typedef struct {
   UCHAR    controllerId;
   UCHAR    deviceAddress;
   UCHAR    endPointId;
   UCHAR    status;
   USHORT   flags;
   FARPTR16 buffer1;                /* 16:16 GDT pointer to DMA buffer      */
   USHORT   buffer1Length;
   FARPTR16 buffer2;                /* 16:16 GDT pointer to DMA buffer      */
   USHORT   buffer2Length;
   USHORT   serviceTime;
   USHORT   maxPacketSize;
   FARPTR16 usbIDC;                 /* 16:16 far entry called on completion */
   USHORT   usbDS;                  /* its 16-bit DATA16 segment            */
   UCHAR    category;               /* category value used in the IRQ call  */
   ULONG    requestData1;
   ULONG    requestData2;
   ULONG    requestData3;
   UCHAR    maxErrorCount;
   FARPTR16 nextRb;                 /* not used, 0                          */
   UCHAR    altInterface;
   UCHAR    isoFlags;
   USHORT   isoFrameLength;
   USHORT   isoBuffers;
   UCHAR    Mult;
   UCHAR    HubAddr;
   UCHAR    PortNumb;
} RT_USBRB;

/* USBPRM 6.1.1.2: cancel I/O requests (3 bytes; endPointId 0xFF = all) */
typedef struct {
   UCHAR  controllerId;
   UCHAR  deviceAddress;
   UCHAR  endPointId;
} RT_USBCANCEL;

/* USBPRM 6.1.3.4: detach device (2 bytes) */
typedef struct {
   UCHAR  controllerId;
   UCHAR  deviceAddress;
} RT_USBDETACH;

/* USBPRM 6.1.2.2: set device configuration (14 bytes) */
typedef struct {
   UCHAR    controllerId;
   UCHAR    deviceAddress;
   USHORT   classDriverDS;
   UCHAR    configurationValue;
   ULONG    irqSwitchValue;
   UCHAR    category;
   FARPTR16 setConfiguration;       /* far pointer to setup packet: unused  */
} RT_USBSETCONF;

/* USBPRM 6.1.2.6: register a device class/client driver (6 bytes) */
typedef struct {
   FARPTR16 usbIDC;                 /* 16:16 far IDC entry of this driver   */
   USHORT   usbDS;                  /* its 16-bit DATA16 segment            */
} RT_USBCLASS;

/* USBPRM 6.1.3.3: accept/reject device (8 bytes) */
typedef struct {
   FARPTR16 pDeviceInfo;            /* 16:16 pointer to RT_DEVINFO in USBD  */
   FARPTR16 pFilter;                /* unused                               */
} RT_USBSERVE;

/* Mirror of DATA16:usb16_base in common/os2/startup16.asm (MUST be 808 bytes!) */
#define USB16_NRP          8
#define USB16_MAX_TXSLOTS  8
#define USB16_SHARED_SIZE  808

struct usb16_shared {
   RP_GENIOCTL  rp[USB16_NRP];          /* 8 * 29 = 232 */
   RT_USBCLASS  reg_rd;                 /* 6            */
   RT_USBSETCONF setconf;               /* 14           */
   RT_USBCANCEL cancel_sync;            /* 3            */
   RT_USBCANCEL cancel_tx;              /* 3            */
   RT_USBRB     sync_rb;                /* 55           */
   RT_USBRB     rx_rb;                  /* 55           */
   RT_USBRB     tx_rb[USB16_MAX_TXSLOTS]; /* 8 * 55 = 440 */
};

#pragma pack(pop)

/* Contiguous low-memory USB DMA block layout (mapped by g_usb_buf_sel, 20 KB = 5 pages) */
#define USBDMA_OFF_SETUP    0x0000U     /* RT_SETUP (8 bytes, padded to 16)             */
#define USBDMA_OFF_DATABUF  0x0010U     /* sync control/bulk bounce buffer (1600 bytes) */
#define USBDMA_DATABUF_SZ   1600U
#define USBDMA_OFF_RXRING   0x0650U     /* async bulk-IN ring (2048 bytes)              */
#define USBDMA_RXRING_SZ    2048U
#define USBDMA_OFF_TXBASE   0x0E50U     /* 8 x 1632-byte async bulk-OUT TX buffers      */
#define USBDMA_TXSLOT_STRIDE 1632U
#define USBDMA_TOTAL_SIZE   20480UL     /* 0x5000 (5 contiguous 4 KB pages < 64 KB)     */

/* Setup called from rt_init32() before INIT COMPLETE */
void usb_setup_16(USHORT data16_sel, USHORT off_usb16);

#endif
