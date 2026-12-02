; SPDX-License-Identifier: GPL-2.0-only
;
; end16.asm - Resident-end markers for 16-bit (DATA16/CODE16) and 32-bit (CGROUP/DGROUP)
; segments (Open Watcom WASM). MUST be linked LAST in the .lnk file!

        .386p

        include segments.inc

DATA16 segment
        public __OffFinalDS16
__OffFinalDS16  db 0                    ; actual byte ensures Object 1 virt size > __OffFinalDS16
DATA16 ends

CODE16 segment
        public __OffFinalCS16
__OffFinalCS16  db 90h                  ; actual byte ensures Object 2 virt size > __OffFinalCS16
CODE16 ends

LASTCODE32 segment
        public __OffFinalCS32
__OffFinalCS32  db 90h
LASTCODE32 ends

LASTBSS32 segment
        public __OffFinalDS32
__OffFinalDS32  db ?
LASTBSS32 ends

        end
