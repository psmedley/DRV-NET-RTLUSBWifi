; SPDX-License-Identifier: GPL-2.0-only
;
; segments.inc - OS/2 mixed 16/32-bit LX PHYSDEVICE segment layout (WASM).
;
; Derived from the proven segment ordering of iwlwifi (exp/mixed-16-32), uniaud32,
; and OS/2 MultiMac drivers:
;   Object 1: DATA16   (use16) - device headers at offset 0, NDIS 2.0.1 tables, USB16/INIT buffers
;   Object 2: CODE16   (use16) - strategy/INIT/USB-IDC/ctxhook/NDIS 16-bit stubs, trampolines
;   Object 3: CGROUP   (use32) - FIRSTCODE32 .. LASTCODE32 (permanently KernVMLock'd)
;   Object 4: DGROUP   (use32) - FIRSTDATA32 .. LASTBSS32 (permanently KernVMLock'd)

DATA16      segment word  public use16 'DATA16'
DATA16      ends

CODE16      segment word  public use16 'CODE'
CODE16      ends

FIRSTCODE32 segment dword public use32 'CODE'
FIRSTCODE32 ends

CODE32      segment dword public use32 'CODE'
CODE32      ends

_TEXT       segment dword public use32 'CODE'
_TEXT       ends

BEGTEXT     segment dword public use32 'CODE'
BEGTEXT     ends

LASTCODE32  segment dword public use32 'CODE'
LASTCODE32  ends

FIRSTDATA32 segment dword public use32 'DATA'
FIRSTDATA32 ends

C_COMMON    segment dword public use32 'DATA'
C_COMMON    ends

c_common    segment dword public use32 'DATA'
c_common    ends

DATA32      segment dword public use32 'DATA'
DATA32      ends

_DATA       segment dword public use32 'DATA'
_DATA       ends

CONST       segment dword public use32 'DATA'
CONST       ends

CONST2      segment dword public use32 'DATA'
CONST2      ends

CONST32     segment dword public use32 'CONST'
CONST32     ends

BSS32       segment dword public use32 'BSS'
BSS32       ends

_BSS        segment dword public use32 'BSS'
_BSS        ends

LASTBSS32   segment dword public use32 'BSS'
LASTBSS32   ends

DGROUP      group FIRSTDATA32, C_COMMON, c_common, DATA32, _DATA, CONST, CONST2, CONST32, BSS32, _BSS, LASTBSS32
CGROUP      group FIRSTCODE32, CODE32, _TEXT, BEGTEXT, LASTCODE32
