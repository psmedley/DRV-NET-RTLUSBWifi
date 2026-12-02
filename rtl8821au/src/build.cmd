@echo off
rem SPDX-License-Identifier: GPL-2.0-only
rem Build mixed 16/32-bit RTL8821AU.OS2 on OS/2 / ArcaOS with Open Watcom 2.0 (wcc386, wasm, wlink).
rem usage: build    (run in rtl8821au\src; objects go to obj\, the driver to RTL8821AU.OS2)
if "%WATCOM%"=="" set WATCOM=C:\WATCOM
set PATH=%WATCOM%\binp;%PATH%
set beginlibpath=%WATCOM%\binp\dll
set INCLUDE=
if not exist obj mkdir obj
for %%f in (startup16 ndis16 rt32 end16) do wasm -5p -bt=os2 -zq -dCHIP_8821AU -i=..\..\common\os2 -fo=obj\%%f.obj ..\..\common\os2\%%f.asm
wcc386 -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=..\..\common\os2 -i=os2 -i=wlan -i=rtl -fo=obj\mem.obj ..\..\common\os2\mem.c
for %%f in (strat usb ndis genmac dhcp dbg) do wcc386 -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=..\..\common\os2 -i=os2 -i=wlan -i=rtl -fo=obj\%%f.obj os2\%%f.c
for %%f in (rtl_rx) do wcc386 -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=..\..\common\os2 -i=os2 -i=wlan -i=rtl -fo=obj\%%f.obj wlan\%%f.c
for %%f in (rtw_reg rtl8821_hal rtl8821_phy rtl8821_efuse rtl8821_tx rtl8821_tbl) do wcc386 -bt=os2v2 -5r -omlinear -s -wx -ze -zl -zq -zdp -zff -zgf -mf -zp1 -j -nt=CODE32 -i=..\..\common\os2 -i=os2 -i=wlan -i=rtl -fo=obj\%%f.obj rtl\%%f.c
wlink @rtl8821au.lnk
