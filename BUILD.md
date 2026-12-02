# Building (Mixed 16/32-Bit LX Branch)

Open Watcom C 2.0 (`wcc386`, `wasm`, `wlink`). Nothing from the IBM DDK or NASM is needed.

Both drivers share the common mixed 16/32-bit OS/2 LX framework in [`common/os2/`](common/os2/) (modeled on
[`iwlwifi`](https://github.com/psmedley/iwlwifi/tree/exp/mixed-16-32), `uniaud32`, and OS/2 MultiMac):

* `rtl8188eu/src` builds `RTL88EU.OS2`
* `rtl8821au/src` builds `RTL8821AU.OS2`

## Linux (cross build)

```sh
export WATCOM=/path/to/open-watcom-2
export PATH=$WATCOM/binl64:$WATCOM/binl:$PATH
export INCLUDE=
make
```

Or build an individual driver with `make -C rtl8188eu/src` or `make -C rtl8821au/src`. `make clean` removes `obj/`,
the `.OS2` binaries, and `.map` files from both `src/` directories.

## OS/2 / ArcaOS

Put Open Watcom 2.0 `binp` on the `PATH`, set `WATCOM`, and leave `INCLUDE` empty:

* With batch files: run `build.cmd` inside `rtl8188eu\src` or `rtl8821au\src`.
* With `wmake`: run `wmake -f rtl88eu.mak` in `rtl8188eu\src` or `wmake -f rtl8821au.mak` in `rtl8821au\src`.

## Flags and LX layout

```
wcc386 -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=../../common/os2 -i=os2 -i=wlan -i=rtl
wasm   -5p -bt=os2 -zq -i=../../common/os2          (plus -dCHIP_8821AU for RTL8821AU)
```

* **Mixed 16/32-bit LX layout (`common/os2/segments.inc`, `*.lnk`):**
  * Object 1 (`DATA16`, `use16`, `SHARED`, `16:16_ALIAS`): chained PDD headers (`RTLHLP$` -> `WRND32$` with USB IDC
    entry), INIT shared block (`init16_base`), 16-bit USBD IDC request pool (`usb16_base`, 808 bytes), and NDIS 2.0.1
    tables (`gCCT`, `gSCT`, `gSST`, `gUDT`, `gMCAL`, `g_rcb[128]`). Total ~4 KB.
  * Object 2 (`CODE16`, `use16`, `16:16_ALIAS`): Ring-3 INIT helper bounce, strategy/USB-IDC/context-hook/NDIS 16-bit
    stubs, and 32->16 trampolines for `DevHlp`, `USBD.SYS` IDC, and NDIS protocol upcalls (~1.3 KB).
  * Object 3 (`CGROUP` / `CODE32`, `use32`, `BIG`): all 32-bit driver code, permanently locked at Ring-0 INIT via
    `KernVMLock`.
  * Object 4 (`DGROUP` / `DATA32` + `_BSS`, `use32`, `SHARED`, `BIG`): all 32-bit driver data/BSS (no 64 KB DGROUP
    ceiling), permanently locked via `KernVMLock`.
* **Linker options (`rtl88eu.lnk`, `rtl8821au.lnk`):** `system os2v2 physdevice` with `option int,tog` so
  `NO_INT_FIXUPS` is cleared in the LX header, and `option nodefaultlibs` (no Ring-3 C runtime linked). All `DOSCALLS`
  and `KEE` ordinals are imported directly in the `.lnk` files.
* **Pointer and DMA safety:**
  * Internal pointers are flat 0:32 (`#define FAR` is empty). All 16:16 pointers inside OS/2 request packets, USBD IDC
    blocks, and NDIS 2.0.1 wire structures are typed explicitly as `FARPTR16` (`ULONG`) and accessed via
    `copy_from_sel16`/`copy_to_sel16`, `rt_virt16_to_lin()` (`DevHlp_VirtToLin`, `5Bh`), or `KernSelToFlat()` +
    `KernCopyIn`/`KernCopyOut` for Ring-3 LDT user buffers.
  * USB DMA buffers (`RT_SETUP`, sync bounce buffer, bulk-IN RX buffer, and bulk-OUT TX slots) live in one physically
    contiguous low-memory fixed `KernVMAlloc` block mapped simultaneously as flat 0:32 (`g_usb_buf_va`) and a permanent
    16:16 GDT selector (`g_usb_buf_sel`) for 16-bit `USBD.SYS` / HCDs.
  * NDIS `ReceiveChain` buffers (`RXP_N = 128`) live in 4 low-memory fixed `KernVMAlloc` blocks mapped to GDT selectors
    `g_ndis_rx_sel[0..3]` for 16-bit `TCPIP`/`SOCKETS.SYS` SMP safety.
* **`startup16.obj` must be linked first** (`help_header` at `DATA16:0000`), **`end16.obj` last** (resident/lock end
  markers).
* **Structure packing:** All OS/2, USBD IDC, and NDIS wire structures are packed (`-zp1`) and verified at compile time
  (`USB_SIZE_IS` in `os2/usb.c`, `NDIS_SIZE_IS` in `os2/ndis.c`, and `INIT16_SHARED` size check in `os2/strat.c`).
* **`DBG_ADMIN` in `os2/rt_usb.h`:** 0 for releases (the debug channel is read-only), 1 for development.
