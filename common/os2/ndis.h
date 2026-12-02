/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ndis.h - NDIS 2.0.1 MAC wire definitions for mixed 16/32-bit Realtek USB WiFi drivers.
 *
 * All 16:16 pointers inside NDIS 2.0.1 structures are typed explicitly as FARPTR16 so
 * 32-bit C code can never dereference them without rt_virt16_to_lin() or copy_from_sel16().
 */
#ifndef RT_NDIS_H
#define RT_NDIS_H

#include "os2dd.h"

typedef unsigned short WORD;
typedef unsigned long  DWORD;
typedef unsigned char  BYTE;

#define NDIS_MODULE_NAME      "RTL88EU_NIF"
#define MAC_TYPE_NAME         "DIX+802.3"
#define STATION_ADDR_LEN      6
#define STATION_ADDR_MC       1
#define MAX_FRAME_SIZE        1514
#define MAX_LINK_SPEED        11000000UL
#define MAX_MC_ADDRS          16
#define RXP_N                 128
#define RXP_SIZE              1520

#define MAJOR_NDIS_VERSION    2
#define MINOR_NDIS_VERSION    0
#define MAJOR_DRV_VERSION     0
#define MINOR_DRV_VERSION     1

#define CCTFLAG_BINDING_UPPER 1

#define SCTFLAG_BROADCAST            0x0001UL
#define SCTFLAG_MULTICAST            0x0002UL
#define SCTFLAG_SET_STN_ADDR         0x0010UL
#define SCTFLAG_STAT_ALWAYS_CURR     0x0020UL
#define SCTFLAG_RECEIVE_CHAIN        0x0100UL

#define SSTATUS_HW_OK         7
#define SSTATUS_BOUND         8
#define SSTATUS_OPEN          0x10

#define PACK_FILTER_DIRECT_MC   1
#define PACK_FILTER_BROADCAST   2
#define PACK_FILTER_PROMISCS    4
#define PACK_FILTER_ROUTING     8
#define PACK_FILTER_RESERVED    0xFFF0

#define UPPER_PROTOCOL_MAC    1
#define UPPER_INTERFACE_MAC   1
#define LOWER_PROTOCOL_USB    0
#define LOWER_INTERFACE_USB   0

#define SYSTEM_REQUEST_BIND        2
#define INITIATE_DIAGNOSTICS       1
#define READ_ERROR_LOG             2
#define SET_STATION_ADDRESS        3
#define OPEN_ADAPTER               4
#define CLOSE_ADAPTER              5
#define RESET_MAC                  6
#define SET_PACKET_FILTER          7
#define ADD_MULTICAST_ADDRESS      8
#define DELETE_MULTICAST_ADDRESS   9
#define UPDATE_STATISTICS         10
#define CLEAR_STATISTICS          11
#define INTERRUPT_REQUEST         12
#define SET_FUNCTIONAL_ADDRESS    13
#define SET_LOOK_AHEAD            14

#define NDIS_SUCCESS             0
#define NDIS_WAIT_FOR_RELEASE    1
#define NDIS_REQUEST_QUEUED      2
#define NDIS_OUT_OF_RESOURCE     6
#define NDIS_INVALID_PARAMETER   7
#define NDIS_INVALID_FUNCTION    8
#define NDIS_NOT_SUPPORTED       9
#define NDIS_GENERAL_FAILURE     0xFF
#define NDIS_ALREADY_STARTED     0x20
#define NDIS_DRIVER_NOT_INIT     0x22

#define MAX_DATA_BLOCK_COUNT  8
#define MAX_IMMED_LEN         64

#pragma pack(push, 1)

/* Common characteristics table (64 bytes) */
struct CommonChars {
   WORD     size;
   BYTE     majorNDISv, minorNDISv;
   WORD     reserved;
   BYTE     majorV, minorV;
   DWORD    flags;
   BYTE     name[16];
   BYTE     protocolUpp, interfaceUpp, protocolLow, interfaceLow;
   WORD     moduleID;
   WORD     moduleDS;
   FARPTR16 pSysReq;
   FARPTR16 pSpecChars;
   FARPTR16 pSpecStatus;
   FARPTR16 pUppDisp;
   FARPTR16 pLowDisp;
   DWORD    pReserved1;
   DWORD    pReserved2;
};

/* Multicast address list (260 bytes) */
struct MCAddrList {
   WORD   maxMCAddrs;
   WORD   currMCAddrs;
   BYTE   mcAddr[MAX_MC_ADDRS][16];
};

/* MAC service-specific characteristics (96 bytes) */
struct MACSpecChars {
   WORD     length;
   BYTE     typeName[16];
   WORD     lenStnAddrs;
   BYTE     permStnAddr[16];
   BYTE     currStnAddr[16];
   DWORD    currFncAddr;
   FARPTR16 pMCAddrList;
   DWORD    linkSpeed;
   DWORD    flags;
   WORD     maxFrameSz;
   DWORD    trBuffCap;
   WORD     trBlockSz;
   DWORD    recBuffCap;
   WORD     recBlockSz;
   BYTE     vendorCode[3];
   BYTE     vendAdCode;
   FARPTR16 pVendAdDescr;
   WORD     irq;
   WORD     trQDepth;
   WORD     maxDataBlocks;
};

/* MAC service-specific status table (103 bytes = 100 NDIS + 3 private) */
struct MACSpecStatus {
   WORD   length;
   DWORD  diagDT;
   DWORD  status;
   WORD   filter;
   DWORD  pSpecStats;
   DWORD  clearDT;
   DWORD  recFrames;
   DWORD  recFrCRC;
   DWORD  recBytes;
   DWORD  recFrNoBuff;
   DWORD  recMCFrames;
   DWORD  recBCFrames;
   DWORD  reserved1, reserved2, reserved3, reserved4, reserved5;
   DWORD  recFrHW;
   DWORD  trFrames;
   DWORD  trBytes;
   DWORD  trMCFrames;
   DWORD  trBCFrames;
   DWORD  reserved6, reserved7;
   DWORD  trFrTO;
   DWORD  trFrHW;
   WORD   flags;
   BYTE   indiCount;
};

/* MAC upper dispatch table (28 bytes) */
struct MACUpperDisp {
   FARPTR16 pCommChars;
   FARPTR16 pGenReq;
   FARPTR16 pTransmitChain;
   FARPTR16 pTransferData;
   FARPTR16 pReceiveRelease;
   FARPTR16 pIndicationOn;
   FARPTR16 pIndicationOff;
};

/* Protocol lower dispatch table (32 bytes; all function pointers are 16:16 FAR PASCAL) */
struct ProtLowerDisp {
   FARPTR16 pCommChars;
   DWORD    interfaceFlags;
   FARPTR16 pGenReqConfirm;
   FARPTR16 pTransmitConfirm;
   FARPTR16 pReceiveLookahead;
   FARPTR16 pIndicationComplete;
   FARPTR16 pReceiveChain;
   FARPTR16 pStatusIndication;
};

/* Transmit buffer descriptor */
struct TDataBlock {
   BYTE     ptrType;
   BYTE     resByte;
   WORD     dataLen;
   FARPTR16 pData;              /* 32-bit physical address if ptrType==0, else 16:16 GDT ptr */
};
struct TCBufferD {
   WORD   immedLen;
   FARPTR16 pImmed;
   WORD   dbCount;
   struct TDataBlock db[MAX_DATA_BLOCK_COUNT];
};

/* ReceiveChain descriptor (8 bytes) */
struct RCDataBlock {
   WORD     dataLen;
   FARPTR16 pData;
};
struct RCBufferD {
   WORD   dbCount;
   struct RCDataBlock db[1];
};

/* Mirror of DATA16:ndis16_base in common/os2/ndis16.asm (MUST match byte-for-byte!) */
struct ndis16_shared {
   struct CommonChars   cct;
   struct MACSpecChars  sct;
   struct MACSpecStatus sst;
   struct MACUpperDisp  udt;
   struct MCAddrList    mcal;
   struct RCBufferD     rcb[RXP_N];
   BYTE                 indicate;
};

#pragma pack(pop)

/* ---- entry points exported to the rest of the driver ---- */
void   ndis_setup_16(USHORT data16_sel, USHORT off_ndis16);
void   ndis_set_registered(USHORT ok);
WORD   ndis_is_open(void);
USHORT ndis_rx_avail(void);
UCHAR *ndis_rx_get(USHORT *handle);
void   ndis_rx_put(USHORT handle, USHORT len);
void   ndis_rx_free(USHORT handle);
USHORT ndis_diag(USHORT i);
void   ndis_pi_flush(void);

/* ---- 32-bit C handlers called by rt32.asm (16->32 thunks) ---- */
extern void __cdecl ndis_pi_feed(void);
extern WORD __cdecl ndis_c_sysreq(DWORD param1, DWORD param2, WORD param3, WORD opcode);
extern WORD __cdecl ndis_c_genreq(WORD protID, WORD reqHandle, WORD param1, DWORD param2, WORD opcode);
extern WORD __cdecl ndis_c_transmit(WORD protID, WORD reqHandle, FARPTR16 pTCBufferD);
extern WORD __cdecl ndis_c_transfer(FARPTR16 pBytesCopied, WORD frameOffset, FARPTR16 pTDBufferD);
extern WORD __cdecl ndis_c_release(WORD reqHandle);
extern WORD __cdecl ndis_c_indon(void);
extern WORD __cdecl ndis_c_indoff(void);

/* ---- 32->16 upward NDIS protocol call wrappers (rt32.asm -> ndis16.asm) ---- */
extern WORD __cdecl ndis16_call_rxchain(FARPTR16 pfn16, WORD macID, WORD frameSize, WORD reqHandle,
                                        FARPTR16 rcb16, FARPTR16 pInd16, WORD protDS);
extern WORD __cdecl ndis16_call_indcomplete(FARPTR16 pfn16, WORD macID, WORD protDS);

#endif
