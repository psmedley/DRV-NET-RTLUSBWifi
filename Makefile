# SPDX-License-Identifier: GPL-2.0-only
# Top-level Makefile for mixed 16/32-bit LX PHYSDEVICE builds of RTL88EU.OS2 and RTL8821AU.OS2.
# Requires Open Watcom 2.0 (wcc386, wasm, wlink) on PATH with WATCOM set and INCLUDE empty.

all: rtl8188eu rtl8821au

rtl8188eu:
	$(MAKE) -C rtl8188eu/src

rtl8821au:
	$(MAKE) -C rtl8821au/src

clean:
	$(MAKE) -C rtl8188eu/src clean
	$(MAKE) -C rtl8821au/src clean

.PHONY: all rtl8188eu rtl8821au clean
