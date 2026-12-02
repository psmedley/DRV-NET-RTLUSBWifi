; SPDX-License-Identifier: GPL-2.0-only
;
; ndis16.asm - 16-bit NDIS 2.0.1 MAC tables, entry stubs (16->32), upward protocol call
; trampolines (32->16), and Ring-3 PROTMAN$ registration (Open Watcom WASM).
;
; NDIS 2.0.1 (PROTMAN$ and OS/2 TCP/IP) is strictly 16-bit FAR PASCAL with 16:16 pointers.
; The tables live in DATA16 and are mirrored to 32-bit C via rt_virt16_to_lin(&ndis16_base).

        .386p

        include segments.inc

; NDIS constants (must match common/os2/ndis.h)
RXP_N             equ 128
MAX_MC_ADDRS      equ 16
MAX_FRAME_SIZE    equ 1514
MAX_LINK_SPEED    equ 11000000
MAX_DATA_BLOCKS   equ 8

SCT_FLAGS         equ 00000133h ; BROADCAST | MULTICAST | SET_STN_ADDR | STAT_ALWAYS_CURR | RECEIVE_CHAIN
IOCTL_CAT_LANMAN  equ 0081h
IOCTL_FUN_PM      equ 0058h
PM_OP_REG_MODULE  equ 0002h

OPEN_EXISTS       equ 00001h
OPEN_MODE_PM      equ 00090h    ; NOINHERIT | DENYREADWRITE | READONLY

; External 32-bit NDIS thunks in rt32.asm
CODE32 segment
        extrn NDIS_SYSREQ32_      : far
        extrn NDIS_GENREQ32_      : far
        extrn NDIS_TRANSMIT32_    : far
        extrn NDIS_TRANSFER32_    : far
        extrn NDIS_RELEASE32_     : far
        extrn NDIS_INDON32_       : far
        extrn NDIS_INDOFF32_      : far
CODE32 ends

CODE16 segment
        extrn DOSOPEN             : far
        extrn DOSCLOSE            : far
        extrn DOSDEVIOCTL         : far
CODE16 ends

; ===========================================================================================
; DATA16 (Object 1) - NDIS 2.0.1 tables & shared buffers
; Layout starting at ndis16_base MUST match struct ndis16_shared in common/os2/ndis.h!
; ===========================================================================================
DATA16 segment

        public ndis16_base
ndis16_base:

; ---- struct CommonChars gCCT (64 bytes) --------------------------------------------------
gCCT:
        dw gCCT_end - gCCT              ; size (64)
        db 2, 0                         ; majorNDISv, minorNDISv
        dw 0                            ; reserved
        db 0, 1                         ; majorV, minorV
        dd 1                            ; CCTFLAG_BINDING_UPPER
        db 'RTL88EU_NIF', 0, 0, 0, 0, 0 ; 16-byte NDIS module name
        db 1, 1, 0, 0                   ; protocolUpp, interfaceUpp, protocolLow, interfaceLow
        dw 0                            ; moduleID (filled by PROTMAN$)
        dw seg DATA16                   ; moduleDS
        dw offset CODE16:ndis_sysreq_entry, seg CODE16:ndis_sysreq_entry
        dw offset DATA16:gSCT,  seg DATA16:gSCT
        dw offset DATA16:gSST,  seg DATA16:gSST
        dw offset DATA16:gUDT,  seg DATA16:gUDT
        dd 0                            ; pLowDisp
        dd 0                            ; pReserved1
        dd 0                            ; pReserved2
gCCT_end:

; ---- struct MACSpecChars gSCT (96 bytes) -------------------------------------------------
gSCT:
        dw gSCT_end - gSCT              ; length (96)
        db 'DIX+802.3', 0, 0, 0, 0, 0, 0, 0 ; 16-byte typeName
        dw 6                            ; lenStnAddrs
        db 16 dup (0)                   ; permStnAddr
        db 16 dup (0)                   ; currStnAddr
        dd 0                            ; currFncAddr
        dw offset DATA16:gMCAL, seg DATA16:gMCAL
        dd MAX_LINK_SPEED               ; linkSpeed
        dd SCT_FLAGS                    ; flags
        dw MAX_FRAME_SIZE               ; maxFrameSz
        dd 8 * 1600                     ; trBuffCap
        dw 1600                         ; trBlockSz
        dd 8 * 1600                     ; recBuffCap
        dw 1600                         ; recBlockSz
        db 0FFh, 0FFh, 0FFh             ; vendorCode
        db 0                            ; vendAdCode
        dw offset DATA16:gAdapterDescr, seg DATA16:gAdapterDescr
        dw 0                            ; irq (USB: none)
        dw 4                            ; trQDepth
        dw MAX_DATA_BLOCKS              ; maxDataBlocks
gSCT_end:

; ---- struct MACSpecStatus gSST (103 bytes = 100 NDIS + 3 private) ------------------------
gSST:
        dw gSST_priv - gSST             ; length (100, excluding private tail)
        dd 0FFFFFFFFh                   ; diagDT
        dd 0                            ; status
        dw 0                            ; filter
        dd 0                            ; pSpecStats
        dd 0FFFFFFFFh                   ; clearDT
        dd 0                            ; recFrames
        dd 0                            ; recFrCRC
        dd 0FFFFFFFFh                   ; recBytes
        dd 0                            ; recFrNoBuff
        dd 0                            ; recMCFrames
        dd 0                            ; recBCFrames
        dd 0FFFFFFFFh, 0FFFFFFFFh, 0FFFFFFFFh, 0FFFFFFFFh, 0FFFFFFFFh ; reserved1..5
        dd 0                            ; recFrHW
        dd 0                            ; trFrames
        dd 0FFFFFFFFh                   ; trBytes
        dd 0                            ; trMCFrames
        dd 0                            ; trBCFrames
        dd 0FFFFFFFFh, 0FFFFFFFFh       ; reserved6..7
        dd 0                            ; trFrTO
        dd 0                            ; trFrHW
gSST_priv:
        dw 0                            ; private flags
        db 0                            ; private indiCount

; ---- struct MACUpperDisp gUDT (28 bytes) -------------------------------------------------
gUDT:
        dw offset DATA16:gCCT, seg DATA16:gCCT
        dw offset CODE16:ndis_genreq_entry,   seg CODE16:ndis_genreq_entry
        dw offset CODE16:ndis_transmit_entry, seg CODE16:ndis_transmit_entry
        dw offset CODE16:ndis_transfer_entry, seg CODE16:ndis_transfer_entry
        dw offset CODE16:ndis_release_entry,  seg CODE16:ndis_release_entry
        dw offset CODE16:ndis_indon_entry,    seg CODE16:ndis_indon_entry
        dw offset CODE16:ndis_indoff_entry,   seg CODE16:ndis_indoff_entry

; ---- struct MCAddrList gMCAL (4 + 16*16 = 260 bytes) -------------------------------------
gMCAL:
        dw MAX_MC_ADDRS
        dw 0
        db (MAX_MC_ADDRS * 16) dup (0)

; ---- ReceiveChain descriptors g_rcb[128] (128 * 8 = 1024 bytes) --------------------------
g_rcb:
        db (RXP_N * 8) dup (0)

; ---- Indication flag byte (16:16 pointer passed to protocol ReceiveChain) ----------------
g_indicate      db 0
                db 0                    ; pad to word boundary

; ---- Adapter description string (pointed to by gSCT.pVendAdDescr) ------------------------
ifdef CHIP_8821AU
gAdapterDescr   db 'Realtek RTL8811AU/8821AU (16/32) USB WLAN (OS/2 native)', 0
else
gAdapterDescr   db 'Realtek RTL8188EU (16/32) USB WLAN (OS/2 native)', 0
endif

; ---- PROTMAN$ registration scratch (Ring-3 INIT only) ------------------------------------
szProtman       db '\DEV\PROTMAN$', 0
gPMReqBlock:
        dw PM_OP_REG_MODULE             ; opcode
        dw 0                            ; status
        dw offset DATA16:gCCT, seg DATA16:gCCT ; pointer1
        dd 0                            ; pointer2
        dw 0                            ; word1

DATA16 ends

; ===========================================================================================
; CODE16 (Object 2)
; ===========================================================================================
CODE16 segment
        assume cs:CODE16, ds:DATA16

; ---- Ring-3 INIT helper: register gCCT with \DEV\PROTMAN$ --------------------------------
; Returns AX = 0 on success, 1 if DosOpen failed, 2 if DosDevIOCtl failed.
        align 2
        public ndis16_register_protman
ndis16_register_protman proc near
        enter   4, 0                    ; [bp-2]=hPM, [bp-4]=action
        push    seg DATA16
        push    offset DATA16:szProtman
        push    ss
        lea     ax, [bp - 2]
        push    ax
        push    ss
        lea     ax, [bp - 4]
        push    ax
        push    dword ptr 0
        push    word ptr 0
        push    word ptr OPEN_EXISTS
        push    word ptr OPEN_MODE_PM
        push    dword ptr 0
        call    DOSOPEN
        cmp     ax, 0
        jne     short @@pm_open_err
        cmp     word ptr [bp - 4], 1    ; FILE_EXISTED
        jne     short @@pm_open_err

        mov     word ptr gPMReqBlock + 2, 0 ; status = 0
        push    dword ptr 0                 ; pData = NULL
        push    seg DATA16
        push    offset DATA16:gPMReqBlock
        push    word ptr IOCTL_FUN_PM
        push    word ptr IOCTL_CAT_LANMAN
        push    word ptr [bp - 2]           ; hPM
        call    DOSDEVIOCTL
        push    ax                          ; save DosDevIOCtl rc
        push    word ptr [bp - 2]
        call    DOSCLOSE
        pop     ax
        cmp     ax, 0
        jne     short @@pm_ioctl_err
        cmp     word ptr gPMReqBlock + 2, 0
        jne     short @@pm_ioctl_err
        xor     ax, ax
        leave
        ret
@@pm_open_err:
        mov     ax, 1
        leave
        ret
@@pm_ioctl_err:
        mov     ax, 2
        leave
        ret
ndis16_register_protman endp

; ---- NDIS 2.0.1 FAR PASCAL entry stubs (16->32) ------------------------------------------
; Frame after "push bp / mov bp, sp":
;   [bp+0] old bp, [bp+2] ret ip, [bp+4] ret cs, [bp+6] last pascal param (targetDS).
; All stubs preserve SI, DI, BP, DS, ES, FS, GS and return WORD in AX with DF=0.

; WORD far pascal SystemRequest(DWORD param1, DWORD param2, WORD param3, WORD opcode, WORD targetDS)
        align 2
ndis_sysreq_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        mov     eax, dword ptr [bp + 16]        ; param1
        mov     edx, dword ptr [bp + 12]        ; param2
        movzx   ecx, word ptr  [bp + 10]        ; param3
        movzx   esi, word ptr  [bp + 8]         ; opcode
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_SYSREQ32_
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    14
ndis_sysreq_entry endp

; WORD far pascal GeneralRequest(WORD protID, WORD reqHandle, WORD param1, DWORD param2, WORD opcode, WORD macDS)
        align 2
ndis_genreq_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        movzx   eax, word ptr  [bp + 18]        ; protID
        movzx   edx, word ptr  [bp + 16]        ; reqHandle
        movzx   ecx, word ptr  [bp + 14]        ; param1
        mov     esi, dword ptr [bp + 10]        ; param2
        movzx   edi, word ptr  [bp + 8]         ; opcode
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_GENREQ32_
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    14
ndis_genreq_entry endp

; WORD far pascal TransmitChain(WORD protID, WORD reqHandle, void far *txBufDescr, WORD macDS)
        align 2
ndis_transmit_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        movzx   eax, word ptr  [bp + 14]        ; protID
        movzx   edx, word ptr  [bp + 12]        ; reqHandle
        mov     ecx, dword ptr [bp + 8]         ; pTCBufferD (16:16)
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_TRANSMIT32_
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    10
ndis_transmit_entry endp

; WORD far pascal TransferData(WORD far *bytesCopied, WORD frameOffset, void far *tdBufDescr, WORD macDS)
        align 2
ndis_transfer_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        mov     eax, dword ptr [bp + 14]        ; pBytesCopied (16:16)
        movzx   edx, word ptr  [bp + 12]        ; frameOffset
        mov     ecx, dword ptr [bp + 8]         ; pTDBufferD (16:16)
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_TRANSFER32_
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    12
ndis_transfer_entry endp

; WORD far pascal ReceiveRelease(WORD reqHandle, WORD macDS)
        align 2
ndis_release_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        movzx   eax, word ptr [bp + 8]          ; reqHandle
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_RELEASE32_
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    4
ndis_release_entry endp

; WORD far pascal IndicationOn(WORD macDS) -- NDIS 2.0.1: MUST return with interrupts disabled
        align 2
ndis_indon_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_INDON32_
        cli
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    2
ndis_indon_entry endp

; WORD far pascal IndicationOff(WORD macDS) -- NDIS 2.0.1: MUST return with interrupts disabled
        align 2
ndis_indoff_entry proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        push    ebp
        push    ebx
        push    esi
        push    edi
        movzx   ebp, bp
        cld
        call    far ptr FLAT:NDIS_INDOFF32_
        cli
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        mov     sp, bp
        pop     bp
        retf    2
ndis_indoff_entry endp

; ---- Upward 32->16 NDIS protocol call trampolines ----------------------------------------
; Entered from CODE32 via 16:32 "call fword ptr" after stack has been thunked to 16-bit.
; 16:32 far return pushes 8 bytes (EIP + CS); exits with db 66h / retf.
;
; ndis16_tramp_rxchain:
;   [bp+0] old bp, [bp+2] ret32 eip (4), [bp+6] ret32 cs (4),
;   [bp+10] pfn16 (4), [bp+14] macID (2), [bp+16] frameSize (2), [bp+18] reqHandle (2),
;   [bp+20] rcb16 (4), [bp+24] pInd16 (4), [bp+28] protDS (2)
        align 2
        public ndis16_tramp_rxchain
ndis16_tramp_rxchain proc far
        push    bp
        mov     bp, sp
        push    ds
        push    es
        push    si
        push    di
        mov     ax, DATA16
        mov     ds, ax
        mov     es, ax
        ; Push FAR PASCAL args left-to-right for ReceiveChain:
        ;   (macID, frameSize, reqHandle, rcb16, pInd16, protDS)
        push    word ptr  [bp + 14]             ; macID
        push    word ptr  [bp + 16]             ; frameSize
        push    word ptr  [bp + 18]             ; reqHandle
        push    word ptr  [bp + 22]             ; rcb16 seg
        push    word ptr  [bp + 20]             ; rcb16 off
        push    word ptr  [bp + 26]             ; pInd16 seg
        push    word ptr  [bp + 24]             ; pInd16 off
        push    word ptr  [bp + 28]             ; protDS
        cld
        call    dword ptr [bp + 10]             ; far pascal call to protocol
        movzx   eax, ax
        pop     di
        pop     si
        pop     es
        pop     ds
        pop     bp
        db      66h
        retf
ndis16_tramp_rxchain endp

; ndis16_tramp_indcomplete:
;   [bp+10] pfn16 (4), [bp+14] macID (2), [bp+16] protDS (2)
        align 2
        public ndis16_tramp_indcomplete
ndis16_tramp_indcomplete proc far
        push    bp
        mov     bp, sp
        push    ds
        push    es
        push    si
        push    di
        mov     ax, DATA16
        mov     ds, ax
        mov     es, ax
        push    word ptr  [bp + 14]             ; macID
        push    word ptr  [bp + 16]             ; protDS
        cld
        call    dword ptr [bp + 10]             ; far pascal call to protocol
        movzx   eax, ax
        pop     di
        pop     si
        pop     es
        pop     ds
        pop     bp
        db      66h
        retf
ndis16_tramp_indcomplete endp

CODE16 ends

        end
