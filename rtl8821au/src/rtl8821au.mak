# SPDX-License-Identifier: GPL-2.0-only
# Open Watcom wmake makefile for mixed 16/32-bit RTL8821AU.OS2
# Run in rtl8821au\src:  wmake -f rtl8821au.mak

COMMON = ..\..\common\os2
CFLAGS = -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=$(COMMON) -i=os2 -i=wlan -i=rtl
AFLAGS = -5p -bt=os2 -zq -dCHIP_8821AU -i=$(COMMON)

HDRS = $(COMMON)\kee.h $(COMMON)\os2dd.h $(COMMON)\ndis.h $(COMMON)\usb16.h os2\rt_usb.h rtl\rtl8821_tbl.h

OBJS = obj\startup16.obj obj\ndis16.obj obj\rt32.obj obj\mem.obj &
       obj\strat.obj obj\usb.obj obj\ndis.obj obj\genmac.obj obj\dhcp.obj obj\dbg.obj &
       obj\rtl_rx.obj obj\rtw_reg.obj obj\rtl8821_hal.obj obj\rtl8821_phy.obj &
       obj\rtl8821_efuse.obj obj\rtl8821_tx.obj obj\rtl8821_tbl.obj obj\end16.obj

all: RTL8821AU.OS2 .SYMBOLIC

RTL8821AU.OS2: obj $(OBJS) rtl8821au.lnk
	wlink @rtl8821au.lnk

obj:
	@if not exist obj mkdir obj

obj\startup16.obj: $(COMMON)\startup16.asm $(COMMON)\segments.inc
	wasm $(AFLAGS) -fo=$@ $[@

obj\ndis16.obj: $(COMMON)\ndis16.asm $(COMMON)\segments.inc
	wasm $(AFLAGS) -fo=$@ $[@

obj\rt32.obj: $(COMMON)\rt32.asm $(COMMON)\segments.inc
	wasm $(AFLAGS) -fo=$@ $[@

obj\end16.obj: $(COMMON)\end16.asm $(COMMON)\segments.inc
	wasm $(AFLAGS) -fo=$@ $[@

obj\mem.obj: $(COMMON)\mem.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\strat.obj: os2\strat.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\usb.obj: os2\usb.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\ndis.obj: os2\ndis.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\genmac.obj: os2\genmac.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\dhcp.obj: os2\dhcp.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\dbg.obj: os2\dbg.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl_rx.obj: wlan\rtl_rx.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtw_reg.obj: rtl\rtw_reg.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl8821_hal.obj: rtl\rtl8821_hal.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl8821_phy.obj: rtl\rtl8821_phy.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl8821_efuse.obj: rtl\rtl8821_efuse.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl8821_tx.obj: rtl\rtl8821_tx.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl8821_tbl.obj: rtl\rtl8821_tbl.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

clean: .SYMBOLIC
	@if exist obj\*.obj del /n obj\*.obj
	@if exist RTL8821AU.OS2 del /n RTL8821AU.OS2
	@if exist RTL8821AU.map del /n RTL8821AU.map
