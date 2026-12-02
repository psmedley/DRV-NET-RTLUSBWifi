# SPDX-License-Identifier: GPL-2.0-only
# Mixed 16/32-bit LX PHYSDEVICE build of RTL88EU.OS2 with Open Watcom 2.0 (wcc386, wasm, wlink).
# Cross build on Linux (binl64 on PATH, WATCOM set):  make
# Native build on OS/2 / ArcaOS:  build.cmd  or  wmake -f rtl88eu.mak
COMMON = ../../common/os2

CFLAGS = -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=$(COMMON) -i=os2 -i=wlan -i=rtl
AFLAGS = -5p -bt=os2 -zq -i=$(COMMON)

ASM    = startup16 ndis16 rt32 end16
COMC   = mem
OS2C   = strat usb ndis genmac dhcp dbg
WLANC  = rtl_rx
RTLC   = rtw_reg rtl_init fwdl fwimg rtl_mac rtl_bb rtl_rf rtl_iqk
HDRS   = $(COMMON)/kee.h $(COMMON)/os2dd.h $(COMMON)/ndis.h $(COMMON)/usb16.h os2/rt_usb.h

OBJS   = $(addprefix obj/,$(addsuffix .obj,$(ASM) $(COMC) $(OS2C) $(WLANC) $(RTLC)))

RTL88EU.OS2: obj $(OBJS) rtl88eu.lnk
	wlink @rtl88eu.lnk

obj:
	mkdir -p obj

obj/%.obj: $(COMMON)/%.asm $(COMMON)/segments.inc
	wasm $(AFLAGS) -fo=$@ $<

obj/%.obj: $(COMMON)/%.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $<

obj/%.obj: os2/%.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $<

obj/%.obj: wlan/%.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $<

obj/%.obj: rtl/%.c $(HDRS)
	wcc386 $(CFLAGS) -fo=$@ $<

clean:
	rm -rf obj RTL88EU.OS2 RTL88EU.map

.PHONY: clean
