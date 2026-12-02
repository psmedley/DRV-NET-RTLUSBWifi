# SPDX-License-Identifier: GPL-2.0-only
# Open Watcom wmake makefile for mixed 16/32-bit RTL88EU.OS2
# Run in rtl8188eu\src:  wmake -f rtl88eu.mak

COMMON = ..\..\common\os2
CFLAGS = -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=$(COMMON) -i=os2 -i=wlan -i=rtl
AFLAGS = -5p -bt=os2 -zq -i=$(COMMON)

HDRS = $(COMMON)\kee.h $(COMMON)\os2dd.h $(COMMON)\ndis.h $(COMMON)\usb16.h os2\rt_usb.h

OBJS = obj\startup16.obj obj\ndis16.obj obj\rt32.obj obj\mem.obj &
       obj\strat.obj obj\usb.obj obj\ndis.obj obj\genmac.obj obj\dhcp.obj obj\dbg.obj &
       obj\rtl_rx.obj obj\rtw_reg.obj obj\rtl_init.obj obj\fwdl.obj obj\fwimg.obj &
       obj\rtl_mac.obj obj\rtl_bb.obj obj\rtl_rf.obj obj\rtl_iqk.obj obj\end16.obj

all: RTL88EU.OS2 .SYMBOLIC

RTL88EU.OS2: obj $(OBJS) rtl88eu.lnk
	wlink @rtl88eu.lnk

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

obj\rtl_init.obj: rtl\rtl_init.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\fwdl.obj: rtl\fwdl.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\fwimg.obj: rtl\fwimg.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl_mac.obj: rtl\rtl_mac.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl_bb.obj: rtl\rtl_bb.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl_rf.obj: rtl\rtl_rf.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

obj\rtl_iqk.obj: rtl\rtl_iqk.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $[@

clean: .SYMBOLIC
	@if exist obj\*.obj del /n obj\*.obj
	@if exist RTL88EU.OS2 del /n RTL88EU.OS2
	@if exist RTL88EU.map del /n RTL88EU.map
