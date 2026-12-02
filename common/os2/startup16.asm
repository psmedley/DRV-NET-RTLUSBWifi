; SPDX-License-Identifier: GPL-2.0-only
;
; startup16.asm - 16-bit device driver headers, Ring-3 INIT helper bounce, strategy stubs,
; USB IDC 16->32 & 32->16 thunks, serialized 16-bit context hook stub, and DevHlp 32->16
; trampoline (Open Watcom WASM, LX PHYSDEVICE).
;
; Architecture (modeled on iwlwifi exp/mixed-16-32, uniaud32, and OS/2 MultiMac drivers):
;   DATA16 offset 0 holds two chained PDD headers:
;     1. RTLHLP$  - internal helper used only during CONFIG.SYS CMD_INIT to bounce from
;                   Ring 3 (IOPL) to Ring 0 (CPL 0) so 32-bit CODE32/DGROUP can be entered
;                   and permanently locked with KernVMLock.
;     2. WRND32$  - the GenMAC-compatible device opened by XWLAN, wpa_supplicant, DHCP/debug
;                   commands, and firmware upload, carrying the USB IDC entry point.
;   Must be linked FIRST so help_header starts at DATA16:0000.

        .386p

        include segments.inc

; Device header attributes and capabilities
ATTR_CHAR         equ 08000h
ATTR_IDC          equ 04000h
ATTR_OPENCLOSE    equ 00800h
ATTR_LEVEL3       equ 00180h
ATTR_HLP          equ ATTR_CHAR + ATTR_OPENCLOSE + ATTR_LEVEL3
ATTR_DRV          equ ATTR_CHAR + ATTR_IDC + ATTR_OPENCLOSE + ATTR_LEVEL3

CAP_IOCTL2        equ 00001h
CAP_16MB          equ 00002h
CAP_INITCOMPLETE  equ 00010h
CAP_DRV_LO        equ CAP_IOCTL2 + CAP_16MB + CAP_INITCOMPLETE

; Request packet status bits
STDON             equ 00100h
STERR             equ 08000h
ERR_BAD_CMD       equ 00003h
ERR_GEN_FAIL      equ 0000Ch

; Strategy commands
CMD_INIT          equ 00h
CMD_OPEN          equ 0Dh
CMD_CLOSE         equ 0Eh
CMD_GENIOCTL      equ 10h

; Request packet field offsets (packed 1-byte layout)
RP_CMD            equ 2
RP_STATUS         equ 3
RP_INIT_DEVHLP    equ 14
RP_INIT_CODEEND   equ 14
RP_INIT_DATAEND   equ 16

; DosOpen flags (16-bit Ring-3 INIT API)
OPEN_EXISTS       equ 00001h
OPEN_MODE_RO      equ 00040h    ; OPEN_SHARE_DENYNONE | OPEN_ACCESS_READONLY

; External 32-bit entry points in CODE32 (declared inside CODE32 so WASM knows use32)
CODE32 segment
        extrn INIT32_             : far
        extrn PI_FEED32_          : far
        extrn INIT32_DONE_        : far
        extrn STRATEGY32_         : far
        extrn USB_IDC32_          : far
        extrn CTXHOOK32_          : far
        extrn thunk1632_devhelp   : far
CODE32 ends

; External 16-bit helpers in ndis16.asm and end16.asm
DATA16 segment
        extrn __OffFinalDS16      : byte
        extrn ndis16_base         : byte
DATA16 ends

CODE16 segment
        extrn __OffFinalCS16      : byte
        extrn ndis16_register_protman : near
        extrn DOSOPEN             : far
        extrn DOSCLOSE            : far
        extrn DOSREAD             : far
        extrn DOSWRITE            : far
        extrn DOSDEVIOCTL         : far
CODE16 ends

; ===========================================================================================
; DATA16 (Object 1)
; ===========================================================================================
DATA16 segment

; Header 1: RTLHLP$ (MUST be at DATA16:0000)
        public help_header
help_header:
        dw offset DATA16:wrnd_header
        dw seg    DATA16:wrnd_header
        dw ATTR_HLP
        dw offset CODE16:help_stub_strategy
        dw 0                            ; no IDC entry on helper
        db 'RTLHLP$ '                   ; 8-byte helper device name
        db 8 dup (0)                    ; reserved
        dw CAP_DRV_LO
        dw 0

; Header 2: WRND32$ (GenMAC + USB client device)
        public wrnd_header
wrnd_header:
        dd -1                           ; end of header chain
        dw ATTR_DRV
        dw offset CODE16:wrnd_stub_strategy
        dw offset CODE16:usb_idc_entry_16 ; 16-bit USB IDC entry point
        db 'WRND32$ '                   ; 8-byte GenMAC device name
        db 8 dup (0)                    ; reserved
        dw CAP_DRV_LO
        dw 0

        public DevHelpInit
DevHelpInit     dd 0                    ; 16:16 DevHlp entry point captured at INIT

InitPktSeg      dw 0
InitPktOff      dw 0
fOpen           dw 0

; Shared INIT data block (layout MUST match INIT16_SHARED in common/os2/os2dd.h byte-for-byte!)
        public init16_base
init16_base:
init16_rc       dw 0                    ; +0   out from INIT32_: 0 = ok, else status word
init16_stop     dw 0                    ; +2   out from INIT32_: non-zero if early stop
init16_ndis_rc  dw 0                    ; +4   in to INIT32_DONE_: PROTMAN$ register rc (0 = ok)
init16_plen     dw 0                    ; +6   bytes in init16_pbuf for PI_FEED32_
init16_mlen     dw 0                    ; +8   bytes accumulated in init16_mbuf for DosWrite
init16_usbidc   dw offset CODE16:usb_idc_entry_16, seg CODE16:usb_idc_entry_16 ; +10 (4)
        public init16_usbd_name
init16_usbd_name db 'USBD$   ', 0       ; +14  (9) target name for DevHlp_AttachDD
init16_pad1     db 0                    ; +23  (1) align to word
        public init16_usbd_idc
init16_usbd_idc dw 6 dup (0)            ; +24  (12) AttachDD output table
        public init16_gdt_sels
init16_gdt_sels dw 16 dup (0)           ; +36  (32) 16:16 scratch array for AllocGDTSelector
init16_pbuf     db 256 dup (0)          ; +68  (256) PROTOCOL.INI read chunk
init16_mbuf     db 1024 dup (0)         ; +324 (1024) /V boot banner output buffer

; Shared 16-bit USB IDC structure pool (layout MUST match struct usb16_shared in usb16.h: 808 bytes!)
        public usb16_base
usb16_base      db 808 dup (0)

szHelpName      db 'RTLHLP$', 0
szProtoIni      db '\IBMCOM\PROTOCOL.INI', 0

DATA16 ends

; ===========================================================================================
; CODE16 (Object 2)
; ===========================================================================================
CODE16 segment
        assume cs:CODE16, ds:DATA16

; ---- Helper device (RTLHLP$) strategy routine --------------------------------------------
; Used ONLY during CONFIG.SYS INIT to execute 32-bit Ring-0 code (INIT32_, PI_FEED32_,
; INIT32_DONE_).
        align 2
help_stub_strategy proc far
        enter   0, 0
        and     sp, 0FFFCh
        pushad
        push    ds
        push    es
        push    fs
        push    gs

        mov     ax, DATA16
        mov     ds, ax
        movzx   ebp, bp

        movzx   eax, byte ptr es:[bx + RP_CMD]
        cmp     eax, CMD_INIT
        je      short @@h_init
        cmp     eax, CMD_OPEN
        je      short @@h_open
        cmp     eax, CMD_GENIOCTL
        je      short @@h_ioctl
        cmp     eax, CMD_CLOSE
        je      short @@h_close

        mov     ax, STDON + STERR + ERR_BAD_CMD
        jmp     short @@h_ret

@@h_init:
        mov     eax, dword ptr es:[bx + RP_INIT_DEVHLP]
        mov     dword ptr DevHelpInit, eax
        mov     word ptr es:[bx + RP_INIT_CODEEND], offset CODE16:__OffFinalCS16
        mov     word ptr es:[bx + RP_INIT_DATAEND], offset DATA16:__OffFinalDS16
        mov     ax, STDON
        jmp     short @@h_ret

@@h_open:
        cmp     word ptr fOpen, 0
        je      short @@h_ok
        mov     word ptr fOpen, 0
        ; Pass InitPktSeg:InitPktOff in EAX (16:16), DATA16 selector in DX,
        ; offset init16_base in CX, offset ndis16_base in SI, offset usb16_base in DI
        mov     ax, word ptr InitPktSeg
        shl     eax, 16
        mov     ax, word ptr InitPktOff
        mov     dx, DATA16
        mov     cx, offset DATA16:init16_base
        mov     si, offset DATA16:ndis16_base
        mov     di, offset DATA16:usb16_base
        call    far ptr FLAT:INIT32_
        ; Always succeed DosOpen so device_init gets hHelp to finish INIT and close cleanly
        jmp     short @@h_ok

@@h_ioctl:
        ; Ring-0 feed of PROTOCOL.INI chunk already sitting in DATA16:init16_pbuf
        call    far ptr FLAT:PI_FEED32_
        jmp     short @@h_ok

@@h_close:
        ; Ring-0 finalization of INIT (PROTOCOL.INI flush + /V banner formatting)
        call    far ptr FLAT:INIT32_DONE_

@@h_ok:
        mov     ax, STDON
@@h_ret:
        mov     word ptr es:[bx + RP_STATUS], ax
        pop     gs
        pop     fs
        pop     es
        pop     ds
        popad
        leave
        retf
help_stub_strategy endp

; ---- Main device (WRND32$) strategy routine ----------------------------------------------
        align 2
wrnd_stub_strategy proc far
        enter   0, 0
        and     sp, 0FFFCh
        pushad
        push    ds
        push    es
        push    fs
        push    gs

        mov     ax, DATA16
        mov     ds, ax
        movzx   ebp, bp

        movzx   eax, byte ptr es:[bx + RP_CMD]
        cmp     eax, CMD_INIT
        je      short @@w_init

        ; All post-INIT strategy commands run at Ring 0: pass 16:16 RP pointer in EAX
        mov     ax, es
        shl     eax, 16
        mov     ax, bx
        call    far ptr FLAT:STRATEGY32_
        mov     word ptr es:[bx + RP_STATUS], ax
        jmp     short @@w_done

@@w_init:
        mov     word ptr InitPktSeg, es
        mov     word ptr InitPktOff, bx
        mov     word ptr fOpen, 1
        call    device_init
        mov     word ptr es:[bx + RP_STATUS], ax
        mov     word ptr es:[bx + RP_INIT_CODEEND], offset CODE16:__OffFinalCS16
        mov     word ptr es:[bx + RP_INIT_DATAEND], offset DATA16:__OffFinalDS16

@@w_done:
        pop     gs
        pop     fs
        pop     es
        pop     ds
        popad
        leave
        retf
wrnd_stub_strategy endp

; ---- Ring-3 INIT helper (runs inside WRND32$ CMD_INIT at CPL 3) --------------------------
; Local frame:
;   [bp-2]  hHelp
;   [bp-4]  usAction
;   [bp-6]  hIni
;   [bp-8]  cbRead / cbWritten
        align 2
device_init proc near
        enter   8, 0
        push    es
        push    bx
        push    si
        push    di

        ; 1. Open RTLHLP$ -> Ring-0 INIT32_ (KernVMLock, args, mem_init, AttachDD USBD$)
        push    seg DATA16
        push    offset DATA16:szHelpName
        push    ss
        lea     ax, [bp - 2]
        push    ax
        push    ss
        lea     ax, [bp - 4]
        push    ax
        push    dword ptr 0
        push    word ptr 0
        push    word ptr OPEN_EXISTS
        push    word ptr OPEN_MODE_RO
        push    dword ptr 0
        call    DOSOPEN
        cmp     ax, 0
        jne     @@open_fail

        ; If INIT32_ failed or stopped early, skip PROTMAN$ and PROTOCOL.INI
        cmp     word ptr init16_rc, 0
        jne     @@close_help
        cmp     word ptr init16_stop, 0
        jne     @@close_help

        ; 2. Register NDIS 2.0.1 MAC with \DEV\PROTMAN$ (Ring 3)
        call    ndis16_register_protman
        mov     word ptr init16_ndis_rc, ax

        ; 3. Read \IBMCOM\PROTOCOL.INI in 256-byte chunks -> feed to Ring-0 via RTLHLP$ IOCtl
        push    seg DATA16
        push    offset DATA16:szProtoIni
        push    ss
        lea     ax, [bp - 6]
        push    ax
        push    ss
        lea     ax, [bp - 4]
        push    ax
        push    dword ptr 0
        push    word ptr 0
        push    word ptr OPEN_EXISTS
        push    word ptr OPEN_MODE_RO
        push    dword ptr 0
        call    DOSOPEN
        cmp     ax, 0
        jne     @@close_help

@@ini_loop:
        push    word ptr [bp - 6]               ; hIni
        push    seg DATA16
        push    offset DATA16:init16_pbuf
        push    word ptr 256
        push    ss
        lea     ax, [bp - 8]
        push    ax
        call    DOSREAD
        cmp     ax, 0
        jne     @@ini_close
        mov     ax, word ptr [bp - 8]
        or      ax, ax
        jz      @@ini_close
        mov     word ptr init16_plen, ax

        ; Bounce chunk to Ring-0 PI_FEED32_
        push    dword ptr 0                     ; pData = NULL
        push    dword ptr 0                     ; pParm = NULL
        push    word ptr 0001h                  ; func = 01h (PI_FEED)
        push    word ptr 0099h                  ; cat  = 99h
        push    word ptr [bp - 2]               ; hHelp
        call    DOSDEVIOCTL
        jmp     short @@ini_loop

@@ini_close:
        push    word ptr [bp - 6]
        call    DOSCLOSE

@@close_help:
        ; 4. Close RTLHLP$ -> triggers Ring-0 INIT32_DONE_ (PROTOCOL.INI flush + /V banner)
        push    word ptr [bp - 2]
        call    DOSCLOSE

        ; 5. Print any boot messages accumulated in init16_mbuf to stdout (handle 1)
        mov     ax, word ptr init16_mlen
        or      ax, ax
        jz      @@ret_status
        push    word ptr 0001h                  ; stdout
        push    seg DATA16
        push    offset DATA16:init16_mbuf
        push    ax
        push    ss
        lea     ax, [bp - 8]
        push    ax
        call    DOSWRITE

@@ret_status:
        mov     ax, word ptr init16_rc
        or      ax, ax
        jnz     short @@out
        mov     ax, STDON
        jmp     short @@out

@@open_fail:
        mov     ax, STDON + STERR + ERR_GEN_FAIL
@@out:
        pop     di
        pop     si
        pop     bx
        pop     es
        leave
        ret
device_init endp

; ---- 16-bit USB IDC entry stub (called by USBD.SYS via __far __cdecl) --------------------
; Frame after "push bp / mov bp, sp":
;   [bp+0] old bp, [bp+2] ret ip, [bp+4] ret cs, [bp+6] rp16 off, [bp+8] rp16 seg.
; Aligns 16-bit SP to 4 bytes and clears EBP[31:16] for KernThunkStackTo32.
; Preserves all registers and returns via 16-bit RETF (caller cleans 4 bytes).
        align 2
        public usb_idc_entry_16
usb_idc_entry_16 proc far
        push    bp
        mov     bp, sp
        and     sp, 0FFFCh
        pushad
        push    ds
        push    es
        push    fs
        push    gs
        mov     ax, DATA16
        mov     ds, ax
        mov     eax, dword ptr [bp + 6] ; 16:16 RP_GENIOCTL FAR *pRP
        movzx   ebp, bp
        cld
        call    far ptr FLAT:USB_IDC32_
        pop     gs
        pop     fs
        pop     es
        pop     ds
        popad
        mov     sp, bp
        pop     bp
        retf
usb_idc_entry_16 endp

; ---- Outbound 32->16 USB IDC trampoline (called from CODE32:_rt_idc_call) ----------------
; Entered via 16:32 "call fword ptr" after stack has been thunked to 16-bit.
;   [bp+0]  old bp (2)
;   [bp+2]  ret32 eip (4)
;   [bp+6]  ret32 cs (4)
;   [bp+10] entry16 (4: off at +10, seg at +12)
;   [bp+14] target_ds (2)
;   [bp+16] rp16 (4: off at +16, seg at +18)
        align 2
        public usb16_tramp_idc
usb16_tramp_idc proc far
        push    bp
        mov     bp, sp
        push    ds
        push    es
        push    si
        push    di
        ; USBD IDC convention: void __far __cdecl IDCRoutine(RP_GENIOCTL FAR *pRP) with DS = target_ds
        push    word ptr [bp + 18]      ; rp16 seg
        push    word ptr [bp + 16]      ; rp16 off
        mov     ax, word ptr [bp + 14]  ; target_ds (USBD's DS)
        mov     ds, ax
        mov     es, ax
        cld
        call    dword ptr [bp + 10]     ; SS:BP-relative far call to USBD IDC entry
        add     sp, 4                   ; __cdecl: caller cleans 4 bytes
        pop     di
        pop     si
        pop     es
        pop     ds
        pop     bp
        db      66h
        retf
usb16_tramp_idc endp

; ---- 16-bit Context Hook stub (registered with DevHlp_AllocateCtxHook 63h) ---------------
; Runs as a serialized 16-bit PDD context hook (matching original 16-bit driver SMP model
; with OS/2 TCPIP/SOCKETS.SYS). Preserves all registers and returns via 16-bit RETF.
        align 2
        public ctxhook_entry_16
ctxhook_entry_16 proc far
        enter   0, 0
        and     sp, 0FFFCh
        pushad
        push    ds
        push    es
        push    fs
        push    gs
        mov     ax, DATA16
        mov     ds, ax
        movzx   ebp, bp
        cld
        call    far ptr FLAT:CTXHOOK32_
        pop     gs
        pop     fs
        pop     es
        pop     ds
        popad
        leave
        retf
ctxhook_entry_16 endp

; ---- DevHlp 32->16 trampoline ------------------------------------------------------------
; Entered via far jmp from CODE32:DevHlp with stack already thunked to 16-bit.
; Loads both DS and ES with DATA16 so 16-bit OS2KRNL DevHlp never sees flat 32-bit ES (0160).
; Preserves all DevHlp input/output registers and Carry Flag.
        align 2
        public thunk3216_devhelp
thunk3216_devhelp:
        push    ds
        push    es
        push    DATA16
        pop     ds
        push    DATA16
        pop     es
        call    dword ptr DevHelpInit
        pop     es
        pop     ds
        jmp     far ptr FLAT:thunk1632_devhelp

CODE16 ends

        end
