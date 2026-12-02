; SPDX-License-Identifier: GPL-2.0-only
;
; rt32.asm - 32-bit SMP-safe 16<->32 thunks, USB IDC & NDIS trampolines, DevHlp trampoline
; & wrappers, and low-level 32-bit runtime/SMP/memory/COM1 primitives (Open Watcom WASM).
;
; CRITICAL SMP INVARIANT (from iwlwifi exp/mixed-16-32):
;   THUNK_TO_32 and THUNK_TO_16 never touch any global stackbase/stacksel variables. All
;   saves are stack-local, and EAX, ECX, EDX and EFLAGS are preserved across
;   KernThunkStackTo32 / KernThunkStackTo16 (working around the OS/2 kernel EFLAGS bug).

        .586p

        include segments.inc

; -------------------------------------------------------------------------------------------
; SMP-safe stack thunk macros (preserve EAX, ECX, EDX, EFLAGS)
; -------------------------------------------------------------------------------------------
THUNK_TO_32 macro
        push    eax
        push    ecx
        push    edx
        pushfd
        call    KernThunkStackTo32
        popfd
        pop     edx
        pop     ecx
        pop     eax
endm

THUNK_TO_16 macro
        push    eax
        push    ecx
        push    edx
        pushfd
        call    KernThunkStackTo16
        popfd
        pop     edx
        pop     ecx
        pop     eax
endm

LOAD_FLAT_DS macro
        push    eax
        mov     eax, DOS32FLATDS
        mov     ds, eax
        mov     es, eax
        pop     eax
endm

; -------------------------------------------------------------------------------------------
; External imports and symbols
; -------------------------------------------------------------------------------------------
DATA16 segment
        extrn DOS32FLATDS             : abs
        extrn init16_gdt_sels         : word
        extrn init16_usbd_name        : byte
        extrn init16_usbd_idc         : word
DATA16 ends

CODE16 segment
        extrn thunk3216_devhelp       : far
        extrn ctxhook_entry_16        : far
        extrn usb16_tramp_idc         : far
        extrn ndis16_tramp_rxchain    : far
        extrn ndis16_tramp_indcomplete: far
CODE16 ends

; -------------------------------------------------------------------------------------------
; Start markers for KernVMLock (FIRSTCODE32 and FIRSTDATA32)
; -------------------------------------------------------------------------------------------
FIRSTCODE32 segment
        public __OffBeginCS32
__OffBeginCS32  label byte
FIRSTCODE32 ends

FIRSTDATA32 segment
        public __OffBeginDS32
__OffBeginDS32  label byte
FIRSTDATA32 ends

; -------------------------------------------------------------------------------------------
; 16:32 far call descriptors in DATA32 for upward 32->16 NDIS and USB IDC calls
; -------------------------------------------------------------------------------------------
DATA32 segment
usb16_idc_1632          dd offset CODE16:usb16_tramp_idc
                        dw seg    CODE16:usb16_tramp_idc
                        dw 0
ndis16_rxchain_1632     dd offset CODE16:ndis16_tramp_rxchain
                        dw seg    CODE16:ndis16_tramp_rxchain
                        dw 0
ndis16_indcomp_1632     dd offset CODE16:ndis16_tramp_indcomplete
                        dw seg    CODE16:ndis16_tramp_indcomplete
                        dw 0
DATA32 ends

; -------------------------------------------------------------------------------------------
; CODE32 (Object 3)
; -------------------------------------------------------------------------------------------
CODE32 segment
        assume cs:FLAT, ds:FLAT, es:FLAT

        extrn KernThunkStackTo16 : near
        extrn KernThunkStackTo32 : near

        ; 32-bit C __cdecl entry points
        extrn _rt_init32         : near
        extrn _ndis_pi_feed      : near
        extrn _rt_init32_done    : near
        extrn _rt_strategy32     : near
        extrn _rt_idc32          : near
        extrn _ndis_hook_c       : near
        extrn _ndis_c_sysreq     : near
        extrn _ndis_c_genreq     : near
        extrn _ndis_c_transmit   : near
        extrn _ndis_c_transfer   : near
        extrn _ndis_c_release    : near
        extrn _ndis_c_indon      : near
        extrn _ndis_c_indoff     : near

; ===========================================================================================
; 16 -> 32 Entry Thunks (entered via 16:32 "call far ptr FLAT:..." from CODE16)
; ===========================================================================================

; INIT32_: EAX = init_rp_fp16, DX = DATA16 sel, CX = off init16_base, SI = off ndis16_base, DI = off usb16_base
        align 4
        public INIT32_
INIT32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        push    ebx
        LOAD_FLAT_DS
        movzx   edx, dx
        movzx   ecx, cx
        movzx   esi, si
        movzx   edi, di
        THUNK_TO_32
        push    edi
        push    esi
        push    ecx
        push    edx
        push    eax
        call    _rt_init32
        add     esp, 20
        THUNK_TO_16
        pop     ebx
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
INIT32_ endp

; PI_FEED32_: called from RTLHLP$ CMD_GENIOCTL during INIT
        align 4
        public PI_FEED32_
PI_FEED32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        call    _ndis_pi_feed
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
PI_FEED32_ endp

; INIT32_DONE_: called from RTLHLP$ CMD_CLOSE at end of INIT
        align 4
        public INIT32_DONE_
INIT32_DONE_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        call    _rt_init32_done
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
INIT32_DONE_ endp

; STRATEGY32_: EAX = 16:16 request packet pointer; returns status WORD in EAX
        align 4
        public STRATEGY32_
STRATEGY32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    eax
        call    _rt_strategy32
        add     esp, 4
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
STRATEGY32_ endp

; USB_IDC32_: EAX = 16:16 RP_GENIOCTL FAR *pRP from USBD.SYS
        align 4
        public USB_IDC32_
USB_IDC32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    eax
        call    _rt_idc32
        add     esp, 4
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
USB_IDC32_ endp

; CTXHOOK32_: called from CODE16:ctxhook_entry_16 (16-bit serialized DevHlp context hook)
        align 4
        public CTXHOOK32_
CTXHOOK32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        call    _ndis_hook_c
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
CTXHOOK32_ endp

; ---- NDIS 16 -> 32 thunks ----------------------------------------------------------------

; EAX=param1, EDX=param2, ECX=param3, ESI=opcode
        align 4
        public NDIS_SYSREQ32_
NDIS_SYSREQ32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    esi                     ; opcode
        push    ecx                     ; param3
        push    edx                     ; param2
        push    eax                     ; param1
        call    _ndis_c_sysreq
        add     esp, 16
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_SYSREQ32_ endp

; EAX=protID, EDX=reqHandle, ECX=param1, ESI=param2, EDI=opcode
        align 4
        public NDIS_GENREQ32_
NDIS_GENREQ32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    edi                     ; opcode
        push    esi                     ; param2
        push    ecx                     ; param1
        push    edx                     ; reqHandle
        push    eax                     ; protID
        call    _ndis_c_genreq
        add     esp, 20
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_GENREQ32_ endp

; EAX=protID, EDX=reqHandle, ECX=pTCBufferD (16:16)
        align 4
        public NDIS_TRANSMIT32_
NDIS_TRANSMIT32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    ecx                     ; pTCBufferD
        push    edx                     ; reqHandle
        push    eax                     ; protID
        call    _ndis_c_transmit
        add     esp, 12
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_TRANSMIT32_ endp

; EAX=pBytesCopied (16:16), EDX=frameOffset, ECX=pTDBufferD (16:16)
        align 4
        public NDIS_TRANSFER32_
NDIS_TRANSFER32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    ecx                     ; pTDBufferD
        push    edx                     ; frameOffset
        push    eax                     ; pBytesCopied
        call    _ndis_c_transfer
        add     esp, 12
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_TRANSFER32_ endp

; EAX=reqHandle
        align 4
        public NDIS_RELEASE32_
NDIS_RELEASE32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        push    eax                     ; reqHandle
        call    _ndis_c_release
        add     esp, 4
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_RELEASE32_ endp

        align 4
        public NDIS_INDON32_
NDIS_INDON32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        call    _ndis_c_indon
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_INDON32_ endp

        align 4
        public NDIS_INDOFF32_
NDIS_INDOFF32_ proc far
        push    ds
        push    es
        push    fs
        push    gs
        LOAD_FLAT_DS
        THUNK_TO_32
        call    _ndis_c_indoff
        THUNK_TO_16
        pop     gs
        pop     fs
        pop     es
        pop     ds
        retf
NDIS_INDOFF32_ endp

; ===========================================================================================
; Outbound 32 -> 16 USB IDC & NDIS protocol call wrappers (__cdecl)
; ===========================================================================================

; void __cdecl rt_idc_call(FARPTR16 entry16, USHORT target_ds, FARPTR16 rp16)
        align 4
        public _rt_idc_call
_rt_idc_call proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        push    ds
        push    es
        mov     edi, ebp                ; flat pointer to 32-bit stack frame stays valid via DS
        THUNK_TO_16
        push    dword ptr [edi + 16]    ; rp16      -> [bp+16]
        push    word ptr  [edi + 12]    ; target_ds -> [bp+14]
        push    dword ptr [edi + 8]     ; entry16   -> [bp+10]
        call    fword ptr usb16_idc_1632
        add     sp, 10
        THUNK_TO_32
        pop     es
        pop     ds
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_idc_call endp

; USHORT __cdecl ndis16_call_rxchain(FARPTR16 pfn16, USHORT macID, USHORT frameSize,
;                                    USHORT reqHandle, FARPTR16 rcb16, FARPTR16 pInd16, USHORT protDS)
        align 4
        public _ndis16_call_rxchain
_ndis16_call_rxchain proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        push    ds
        push    es
        mov     edi, ebp
        THUNK_TO_16
        push    word ptr  [edi + 32]    ; protDS      -> [bp+28]
        push    dword ptr [edi + 28]    ; pInd16      -> [bp+24]
        push    dword ptr [edi + 24]    ; rcb16       -> [bp+20]
        push    word ptr  [edi + 20]    ; reqHandle   -> [bp+18]
        push    word ptr  [edi + 16]    ; frameSize   -> [bp+16]
        push    word ptr  [edi + 12]    ; macID       -> [bp+14]
        push    dword ptr [edi + 8]     ; pfn16       -> [bp+10]
        call    fword ptr ndis16_rxchain_1632
        add     sp, 20
        THUNK_TO_32
        pop     es
        pop     ds
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_ndis16_call_rxchain endp

; USHORT __cdecl ndis16_call_indcomplete(FARPTR16 pfn16, USHORT macID, USHORT protDS)
        align 4
        public _ndis16_call_indcomplete
_ndis16_call_indcomplete proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        push    ds
        push    es
        mov     edi, ebp
        THUNK_TO_16
        push    word ptr  [edi + 16]    ; protDS      -> [bp+16]
        push    word ptr  [edi + 12]    ; macID       -> [bp+14]
        push    dword ptr [edi + 8]     ; pfn16       -> [bp+10]
        call    fword ptr ndis16_indcomp_1632
        add     sp, 8
        THUNK_TO_32
        pop     es
        pop     ds
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_ndis16_call_indcomplete endp

; ===========================================================================================
; 32 -> 16 DevHlp Trampoline & Minimal Wrappers
; ===========================================================================================
        align 4
DevHlp proc near
        THUNK_TO_16
        jmp     far ptr CODE16:thunk3216_devhelp
        align 4
        public thunk1632_devhelp
thunk1632_devhelp:
        THUNK_TO_32
        ret
DevHlp endp

; USHORT __cdecl dd_ctxhook_offset(void): 16-bit offset of CODE16:ctxhook_entry_16 (src=0x05)
; MUST use 16-bit "mov ax, offset" (LX 16-bit offset fixup src=0x05).
        align 4
        public _dd_ctxhook_offset
_dd_ctxhook_offset proc near
        xor     eax, eax
        mov     ax, offset CODE16:ctxhook_entry_16
        ret
_dd_ctxhook_offset endp

; USHORT __cdecl dd_dh_alloc_ctxhook(USHORT handler, ULONG *handle)       DevHlp 63h
        align 4
        public _dd_dh_alloc_ctxhook
_dd_dh_alloc_ctxhook proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        movzx   eax, word ptr [ebp + 8]
        mov     ebx, 0FFFFFFFFh
        mov     edx, 63h
        call    DevHlp
        jc      short @@ac_bad
        mov     edi, dword ptr [ebp + 12]
        mov     dword ptr [edi], eax
        xor     eax, eax
        jmp     short @@ac_out
@@ac_bad:
        mov     eax, 1
@@ac_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_dd_dh_alloc_ctxhook endp

; USHORT __cdecl dd_dh_arm_ctxhook(ULONG data, ULONG handle)              DevHlp 65h
        align 4
        public _dd_dh_arm_ctxhook
_dd_dh_arm_ctxhook proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        mov     eax, dword ptr [ebp + 8]
        mov     ebx, dword ptr [ebp + 12]
        mov     ecx, 0FFFFFFFFh
        mov     edx, 65h
        call    DevHlp
        jc      short @@ar_bad
        xor     eax, eax
        jmp     short @@ar_out
@@ar_bad:
        mov     eax, 1
@@ar_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_dd_dh_arm_ctxhook endp

; USHORT __cdecl rt_dh_attach_usbd(void)                                  DevHlp 2Ah
; Attaches to DATA16:init16_usbd_name ("USBD$   ") -> DATA16:init16_usbd_idc. Returns 0 = ok.
; MUST use 16-bit "mov bx/di, offset" (LX 16-bit offset fixup src=0x05).
        align 4
        public _rt_dh_attach_usbd
_rt_dh_attach_usbd proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        xor     ebx, ebx
        mov     bx, offset DATA16:init16_usbd_name
        xor     edi, edi
        mov     di, offset DATA16:init16_usbd_idc
        mov     edx, 2Ah
        call    DevHlp
        jc      short @@au_bad
        xor     eax, eax
        jmp     short @@au_out
@@au_bad:
        mov     eax, 1
@@au_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_dh_attach_usbd endp

; USHORT __cdecl rt_dh_alloc_gdt16(USHORT count)                          DevHlp 2Dh
; Allocates 'count' (<= 16) GDT selectors into DATA16:init16_gdt_sels. Returns 0 = ok.
; MUST use 16-bit "mov di, offset" (LX 16-bit offset fixup src=0x05).
        align 4
        public _rt_dh_alloc_gdt16
_rt_dh_alloc_gdt16 proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        xor     edi, edi
        mov     di, offset DATA16:init16_gdt_sels
        movzx   ecx, word ptr [ebp + 8]
        mov     edx, 2Dh
        call    DevHlp
        jc      short @@ag_bad
        xor     eax, eax
        jmp     short @@ag_out
@@ag_bad:
        movzx   eax, ax
        test    eax, eax
        jnz     short @@ag_out
        mov     eax, 1
@@ag_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_dh_alloc_gdt16 endp

; USHORT __cdecl rt_dh_phys_to_gdt(ULONG phys, USHORT len, USHORT sel)    DevHlp 2Eh
        align 4
        public _rt_dh_phys_to_gdt
_rt_dh_phys_to_gdt proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        mov     eax, dword ptr [ebp + 8]
        movzx   ebx, ax
        shr     eax, 16                 ; AX:BX = phys (high:low)
        movzx   ecx, word ptr [ebp + 12]; length
        movzx   esi, word ptr [ebp + 16]; selector
        mov     edx, 2Eh                ; DH = 0 (read/write), DL = 2Eh
        call    DevHlp
        jc      short @@pg_bad
        xor     eax, eax
        jmp     short @@pg_out
@@pg_bad:
        movzx   eax, ax
        test    eax, eax
        jnz     short @@pg_out
        mov     eax, 1
@@pg_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_dh_phys_to_gdt endp

; void * __cdecl rt_virt16_to_lin(FARPTR16 fp16)                          DevHlp 5Bh
; Converts ANY valid 16:16 GDT or LDT selector:offset to a 0:32 flat linear address.
        align 4
        public _rt_virt16_to_lin
_rt_virt16_to_lin proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        mov     eax, dword ptr [ebp + 8]
        movzx   esi, ax                 ; ESI = 16-bit offset (zero-extended)
        shr     eax, 16                 ; AX  = 16-bit selector
        mov     edx, 5Bh
        call    DevHlp
        jc      short @@vl_bad
        jmp     short @@vl_out
@@vl_bad:
        xor     eax, eax
@@vl_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_virt16_to_lin endp

; USHORT __cdecl rt_dh_lin_to_gdt(USHORT sel, ULONG lin, ULONG size)      DevHlp 5Ch
        align 4
        public _rt_dh_lin_to_gdt
_rt_dh_lin_to_gdt proc near
        push    ebp
        mov     ebp, esp
        push    ebx
        push    esi
        push    edi
        movzx   eax, word ptr [ebp + 8]
        mov     ebx, dword ptr [ebp + 12]
        mov     ecx, dword ptr [ebp + 16]
        mov     edx, 5Ch
        call    DevHlp
        jc      short @@lg_bad
        xor     eax, eax
        jmp     short @@lg_out
@@lg_bad:
        movzx   eax, ax
        test    eax, eax
        jnz     short @@lg_out
        mov     eax, 1
@@lg_out:
        pop     edi
        pop     esi
        pop     ebx
        pop     ebp
        ret
_rt_dh_lin_to_gdt endp

; ===========================================================================================
; Interrupt-safe 16:16 selector copy helpers & flat memory primitives (__cdecl)
; ===========================================================================================

; void __cdecl copy_from_sel16(void *dst, USHORT sel, USHORT off, USHORT len)
        align 4
        public _copy_from_sel16
_copy_from_sel16 proc near
        push    ebp
        mov     ebp, esp
        push    esi
        push    edi
        push    fs
        mov     edi, dword ptr [ebp + 8]
        mov     fs, word ptr [ebp + 12]
        movzx   esi, word ptr [ebp + 16]
        movzx   ecx, word ptr [ebp + 20]
        cld
        rep     movs byte ptr es:[edi], byte ptr fs:[esi]
        pop     fs
        pop     edi
        pop     esi
        pop     ebp
        ret
_copy_from_sel16 endp

; void __cdecl copy_to_sel16(USHORT sel, USHORT off, const void *src, USHORT len)
        align 4
        public _copy_to_sel16
_copy_to_sel16 proc near
        push    ebp
        mov     ebp, esp
        push    esi
        push    edi
        push    es
        mov     es, word ptr [ebp + 8]
        movzx   edi, word ptr [ebp + 12]
        mov     esi, dword ptr [ebp + 16]
        movzx   ecx, word ptr [ebp + 20]
        cld
        rep     movsb
        pop     es
        pop     edi
        pop     esi
        pop     ebp
        ret
_copy_to_sel16 endp

; void __cdecl rt_setmem(void *p, UCHAR c, USHORT n)
        align 4
        public _rt_setmem
_rt_setmem proc near
        push    ebp
        mov     ebp, esp
        push    edi
        mov     edi, dword ptr [ebp + 8]
        mov     al, byte ptr [ebp + 12]
        movzx   ecx, word ptr [ebp + 16]
        cld
        rep     stosb
        pop     edi
        pop     ebp
        ret
_rt_setmem endp

; void __cdecl rt_movmem(void *dst, const void *src, USHORT n): overlap-safe
        align 4
        public _rt_movmem
_rt_movmem proc near
        push    ebp
        mov     ebp, esp
        push    esi
        push    edi
        mov     edi, dword ptr [ebp + 8]
        mov     esi, dword ptr [ebp + 12]
        movzx   ecx, word ptr [ebp + 16]
        cld
        cmp     esi, edi
        jae     short @@mv_fwd
        std
        add     esi, ecx
        dec     esi
        add     edi, ecx
        dec     edi
        rep     movsb
        cld
        jmp     short @@mv_done
@@mv_fwd:
        mov     edx, ecx
        shr     ecx, 2
        rep     movsd
        mov     ecx, edx
        and     ecx, 3
        rep     movsb
@@mv_done:
        pop     edi
        pop     esi
        pop     ebp
        ret
_rt_movmem endp

; ===========================================================================================
; SMP / Atomic / Interrupt / Stack / COM1 primitives (__cdecl)
; ===========================================================================================

; UCHAR __cdecl rt_tas(UCHAR *p)
        align 4
        public _rt_tas
_rt_tas proc near
        mov     edx, dword ptr [esp + 4]
        mov     al, 1
        xchg    al, byte ptr [edx]
        movzx   eax, al
        ret
_rt_tas endp

; void __cdecl rt_atomic_inc(USHORT *p)
        align 4
        public _rt_atomic_inc
_rt_atomic_inc proc near
        mov     edx, dword ptr [esp + 4]
        lock inc word ptr [edx]
        ret
_rt_atomic_inc endp

; void __cdecl rt_atomic_dec(USHORT *p)
        align 4
        public _rt_atomic_dec
_rt_atomic_dec proc near
        mov     edx, dword ptr [esp + 4]
        lock dec word ptr [edx]
        ret
_rt_atomic_dec endp

; USHORT __cdecl rt_atomic_dec_nz(USHORT *p)
        align 4
        public _rt_atomic_dec_nz
_rt_atomic_dec_nz proc near
        mov     ecx, dword ptr [esp + 4]
@@dnz_retry:
        mov     ax, word ptr [ecx]
        test    ax, ax
        jz      short @@dnz_zero
        mov     dx, ax
        dec     dx
        lock cmpxchg word ptr [ecx], dx
        jnz     short @@dnz_retry
        mov     eax, 1
        ret
@@dnz_zero:
        xor     eax, eax
        ret
_rt_atomic_dec_nz endp

        align 4
        public _rt_cli
_rt_cli proc near
        cli
        ret
_rt_cli endp

        align 4
        public _rt_sti
_rt_sti proc near
        sti
        ret
_rt_sti endp

; USHORT __cdecl rt_getif(void)
        align 4
        public _rt_getif
_rt_getif proc near
        pushfd
        pop     eax
        shr     eax, 9
        and     eax, 1
        ret
_rt_getif endp

; USHORT __cdecl rt_getsp(void) (low 16 bits of ESP for diagnostics)
        align 4
        public _rt_getsp
_rt_getsp proc near
        movzx   eax, sp
        ret
_rt_getsp endp

; USHORT __cdecl rt_getss(void)
        align 4
        public _rt_getss
_rt_getss proc near
        xor     eax, eax
        mov     ax, ss
        ret
_rt_getss endp

; USHORT __cdecl rt_irq_save(void) (returns low 16 bits of EFLAGS, disables interrupts)
        align 4
        public _rt_irq_save
_rt_irq_save proc near
        pushfd
        pop     eax
        cli
        and     eax, 0FFFFh
        ret
_rt_irq_save endp

; void __cdecl rt_irq_restore(USHORT flags) (restores IF without touching upper EFLAGS/IOPL)
        align 4
        public _rt_irq_restore
_rt_irq_restore proc near
        test    word ptr [esp + 4], 0200h
        jz      short @@ir_keep_cli
        sti
        ret
@@ir_keep_cli:
        cli
        ret
_rt_irq_restore endp

; USHORT __cdecl rt_cpu_id(void): initial local APIC ID (CPUID leaf 1 EBX[31:24])
        align 4
        public _rt_cpu_id
_rt_cpu_id proc near
        push    ebx
        mov     eax, 1
        cpuid
        shr     ebx, 24
        movzx   eax, bl
        pop     ebx
        ret
_rt_cpu_id endp

; USHORT __cdecl rt_lock_try(USHORT *p, USHORT id): 0 = taken, 1 = held
        align 4
        public _rt_lock_try
_rt_lock_try proc near
        mov     ecx, dword ptr [esp + 4]
        mov     dx, word ptr [esp + 8]
        xor     ax, ax
        lock cmpxchg word ptr [ecx], dx
        jz      short @@lt_got
        mov     eax, 1
        ret
@@lt_got:
        xor     eax, eax
        ret
_rt_lock_try endp

; USHORT __cdecl rt_lock_acquire(USHORT *p, USHORT id): 0 = taken, 1 = re-entered by self
        align 4
        public _rt_lock_acquire
_rt_lock_acquire proc near
        mov     ecx, dword ptr [esp + 4]
        mov     dx, word ptr [esp + 8]
@@la_try:
        xor     ax, ax
        lock cmpxchg word ptr [ecx], dx
        jz      short @@la_got
        cmp     ax, dx
        je      short @@la_self
        db      0F3h, 090h              ; pause
        jmp     short @@la_try
@@la_got:
        xor     eax, eax
        ret
@@la_self:
        mov     eax, 1
        ret
_rt_lock_acquire endp

; void __cdecl rt_lock_release(USHORT *p)
        align 4
        public _rt_lock_release
_rt_lock_release proc near
        mov     ecx, dword ptr [esp + 4]
        xor     ax, ax
        xchg    ax, word ptr [ecx]
        ret
_rt_lock_release endp

; USHORT __cdecl rt_wait_zero(USHORT *p, USHORT rounds)
        align 4
        public _rt_wait_zero
_rt_wait_zero proc near
        mov     eax, dword ptr [esp + 4]
        movzx   edx, word ptr [esp + 8]
@@wz_outer:
        mov     ecx, 65536
@@wz_inner:
        cmp     word ptr [eax], 0
        je      short @@wz_zero
        db      0F3h, 090h              ; pause
        dec     ecx
        jnz     short @@wz_inner
        dec     edx
        jnz     short @@wz_outer
        mov     eax, 1
        ret
@@wz_zero:
        xor     eax, eax
        ret
_rt_wait_zero endp

; void __cdecl tcom_always(char c)
        align 4
        public _tcom_always
_tcom_always proc near
        mov     ecx, 0FFFFh
        mov     dx, 03FDh
@@tc_wait:
        in      al, dx
        test    al, 20h
        jnz     short @@tc_send
        dec     ecx
        jnz     short @@tc_wait
@@tc_send:
        mov     dx, 03F8h
        mov     al, byte ptr [esp + 4]
        out     dx, al
        ret
_tcom_always endp

CODE32 ends

        end
