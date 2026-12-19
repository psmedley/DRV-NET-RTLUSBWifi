/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * RTL88EU - Realtek RTL8188EU USB WiFi driver for OS/2 and ArcaOS
 * Copyright (C) 2026 the RTL88EU-OS2 project
 *
 * Portions of this file are derived from the Linux rtl8188eu driver,
 * Copyright(c) 2007 - 2011 Realtek Corporation. All rights reserved.
 * That code is licensed under version 2 of the GNU General Public License
 * only (no "or later" option), so this file is GPL-2.0-only as well.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of version 2 of the GNU General Public License as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 */
/*
 * rtl_rx.c - RTL8188EU RX bring-up (Phase 2 milestone 2.6).
 *
 * 2.6a (this): enable receive - TX buffer boundary + LLT packet-buffer link
 * table (InitLLTTable) + RCR receive filter (promiscuous, accept management so
 * we hear beacons) + MAC TX/RX enable. The other post-RF hal_init steps (efuse
 * patch, _InitInterrupt, EDCA, beacon params, adaptive ctrl) are omitted as not
 * essential for a passive scan; add later if RX misbehaves.
 *
 * 2.6b (next): channel-set + the bulk-IN receive loop (the actual "hear a frame").
 */
#include "rt_usb.h"
#include "rt_ndis.h"

#define REG_TRXFF_BNDY              0x0114
#define REG_CR                      0x0100
#define REG_LLT_INIT                0x01E0
#define REG_TDECTRL                 0x0208
#define REG_RCR                     0x0608
#define REG_MAR                     0x0620
#define REG_TXPKTBUF_BCNQ_BDNY      0x0424
#define REG_TXPKTBUF_MGQ_BDNY       0x0425
#define REG_TXPKTBUF_WMAC_LBK_BF_HD 0x045D

#define TX_PAGE_BNDY   0xAA           /* TX_PAGE_BOUNDARY_88E                    */
#define LLT_LAST       176            /* LAST_ENTRY_OF_TX_PKT_BUFFER             */
/* RCR receive filter, bits per rtl8188e_spec.h (the MAC layout):
 *   AAP|APM|AM|AB (0x0F) + ADF BIT11 (accept data) + AMF BIT13 (accept
 *   MANAGEMENT = beacons) + ACRC32 BIT8|AICV BIT9 (accept CRC/ICV-error frames,
 *   so a mis-decoded frame still reaches us during bring-up).
 * BUG FIX: the old 0x0010000F set bit20 as "AMF" - that value is from the
 * MP-test PHY regdef (rtw_mp_phy_regdef.h), NOT the MAC RCR, so management
 * frames were never accepted and every beacon was filtered out by the MAC. */
#define RX_RCR         0x1000280FUL   /* AAP|APM|AM|AB + ADF + AMF(mgmt) + APP_PHYST_RXFF; NO CRC/ICV-error frames */
#define RX_RCR_LINKED  0x100028CEUL   /* as RX_RCR, but only frames of our BSS (CBSSID_DATA | CBSSID_BCN) and no promiscuous mode */
#define CR_MACTXRXEN   0x00C0         /* MACTXEN|MACRXEN (BIT6|BIT7)             */

/* One LLT entry write (_LLTWrite): value = data | (addr<<8) | (WRITE_ACCESS<<30).
 * Built via a union - avoids a 32-bit shift AND the SS!=DS stack-pointer trap
 * (a near-pointer cast of a stack local would be read DS-relative). The stock
 * driver's poll loop effectively reads once, so we do the same. */
static void llt_write(usb_dev_t *dev, UCHAR addr, UCHAR data)
{
   union { ULONG l; USHORT w[2]; } u;

   u.w[0] = (USHORT)(((USHORT)addr << 8) | data);
   u.w[1] = 0x4000;                     /* _LLT_OP(_LLT_WRITE_ACCESS) = bit30   */
   rtw_write32(dev, REG_LLT_INIT, u.l);
   (void)rtw_read32(dev, REG_LLT_INIT); /* settle (stock driver reads once)     */
}

/* TX buffer boundary + LLT packet-buffer link table (InitLLTTable). Split out so
 * the replay path can run it on its own. COM1: 'L' start, 'l' done. */
int rtl8188eu_llt_init(usb_dev_t *dev)
{
   USHORT i;

   /* TX buffer boundary = txpktbuf_bndy (set before LLT, per hal_init). */
   rtw_write8(dev, REG_TXPKTBUF_BCNQ_BDNY, TX_PAGE_BNDY);
   rtw_write8(dev, REG_TXPKTBUF_MGQ_BDNY, TX_PAGE_BNDY);
   rtw_write8(dev, REG_TXPKTBUF_WMAC_LBK_BF_HD, TX_PAGE_BNDY);
   rtw_write8(dev, REG_TRXFF_BNDY, TX_PAGE_BNDY);
   rtw_write8(dev, (USHORT)(REG_TDECTRL + 1), TX_PAGE_BNDY);

   /* LLT: link pages 0..bndy-1 sequentially, terminate, then ring the rest. */
   tcom('L');
   for (i = 0; i < (USHORT)(TX_PAGE_BNDY - 1); i++)
      llt_write(dev, (UCHAR)i, (UCHAR)(i + 1));
   llt_write(dev, (UCHAR)(TX_PAGE_BNDY - 1), 0xFF);
   for (i = TX_PAGE_BNDY; i < (USHORT)LLT_LAST; i++)
      llt_write(dev, (UCHAR)i, (UCHAR)(i + 1));
   llt_write(dev, (UCHAR)LLT_LAST, (UCHAR)TX_PAGE_BNDY);
   tcom('l');
   return 0;
}

/* Milestone 2.6a: bring up the receive path (registers only). COM1: 'L' LLT
 * start, 'l' LLT done, 'E' RX enabled. */
int rtl8188eu_rx_enable(usb_dev_t *dev)
{
   USHORT cr;

   rtl8188eu_llt_init(dev);

   /* Receive config: promiscuous + accept management (beacons); all multicast. */
   rtw_write32(dev, REG_RCR, RX_RCR);
   rtw_write32(dev, REG_MAR, 0xFFFFFFFFUL);
   rtw_write32(dev, (USHORT)(REG_MAR + 4), 0xFFFFFFFFUL);
   rtw_write8(dev, 0x060F, 4);          /* REG_RX_DRVINFO_SZ: 4*8 = 32B PHY status per frame */

   /* USB RX aggregation (DMA mode, InitUsbAggregationSetting): enable
    * RXDMA_AGG_EN in TRXDMA_CTRL + page count/timeout, so the chip flushes
    * received frames up the bulk-IN pipe (page timeout flushes even a single). */
   {
      /* RX aggregation OFF, as the Windows driver runs it (TRXDMA_CTRL low byte
       * 0xF0, RXDMA_AGG_EN clear): frames come up the bulk-IN pipe back to back,
       * each padded to 4 bytes (the scan parser relies on that). */
      UCHAR v8 = rtw_read8(dev, 0x010C);            /* REG_TRXDMA_CTRL         */
      rtw_write8(dev, 0x010C, (UCHAR)(v8 & ~0x04)); /* RXDMA_AGG_EN off        */
   }

   /* Enable the OFDM + CCK receiver demod blocks (rFPGA0_RFMOD 0x800). The BB
    * register table leaves bOFDMEn(BIT25)+bCCKEn(BIT24) OFF (0x80040000); the
    * stock driver turns them on only when RX actually starts (scan/connect),
    * which our manual path skipped -> demod dead -> zero false alarms -> deaf. */
   {
      ULONG rfmod = rtw_read32(dev, 0x0800);
      rtw_write32(dev, 0x0800, rfmod | 0x03000000UL);   /* bOFDMEn | bCCKEn */
   }

   /* Raise the initial gain (IGI, byte0 of rOFDM0_XAAGCCore1 0xC50) from the
    * table's 0x20 to 0x30: 694 false alarms with zero successful sync suggests
    * the RX is too sensitive - noise drowns real beacons. Higher IGI = less
    * gain = fewer false alarms, letting a strong beacon lock. (Cheap DIG tweak.) */
   rtw_write8(dev, 0x0C50, 0x30);

   /* Media status = AP (NT_LINK_AP): REG_CR bits[17:16] = 2. Without this the
    * MAC stays in NoLink mode (_InitNetworkType, usb_halinit.c) and may not
    * process received frames at all. */
   {
      ULONG cr32 = rtw_read32(dev, REG_CR);
      cr32 = (cr32 & ~0x00030000UL) | 0x00020000UL;
      rtw_write32(dev, REG_CR, cr32);
   }

   /* Per-subtype RX filter maps (REG_RXFLTMAP0/1/2): RCR_AMF is only the coarse
    * "accept management" gate - these are the fine per-subtype filter. If the
    * beacon subtype isn't enabled here, beacons are dropped despite RCR. Accept
    * ALL management (incl beacon), control and data subtypes. */
   rtw_write16(dev, 0x06A0, 0xFFFF);   /* management (beacon = subtype 8)      */
   rtw_write16(dev, 0x06A2, 0xFFFF);   /* control                              */
   rtw_write16(dev, 0x06A4, 0xFFFF);   /* data                                 */

   /* Enable MAC TX/RX. */
   cr = rtw_read16(dev, REG_CR);
   rtw_write16(dev, REG_CR, (USHORT)(cr | CR_MACTXRXEN));

   tcom('E');
   return 0;
}

/* ---- Milestone 2.6b: channel-set + one bulk-IN receive ----------------- */

/* Output a USHORT as 4 hex digits (16-bit constant shifts, no long helper). */
static void tcom_h16(USHORT v)
{
   static char hx[] = "0123456789ABCDEF";
   tcom(hx[(v >> 12) & 0x0F]);
   tcom(hx[(v >> 8)  & 0x0F]);
   tcom(hx[(v >> 4)  & 0x0F]);
   tcom(hx[ v        & 0x0F]);
}

/* Output one byte as 2 hex digits. */
static void tcom_h8(UCHAR b)
{
   static char hx[] = "0123456789ABCDEF";
   tcom(hx[(b >> 4) & 0x0F]);
   tcom(hx[ b       & 0x0F]);
}

/* Find the first bulk-IN endpoint by walking the cached config descriptor. */
static UCHAR find_bulk_in_ep(usb_dev_t *dev)
{
   UCHAR FAR *p;
   USHORT i, tot;

   if (dev->pDevInfo == 0)
      return 1;
   p   = dev->pDevInfo->configurationData;
   tot = (USHORT)((USHORT)p[2] | ((USHORT)p[3] << 8));   /* wTotalLength */
   if (tot == 0 || tot > 256)
      tot = 256;
   i = 0;
   while ((USHORT)(i + 3) < tot) {
      UCHAR len = p[i];
      if (len < 2)
         break;
      if (p[i + 1] == 0x05) {                 /* endpoint descriptor         */
         UCHAR addr = p[i + 2];
         UCHAR attr = p[i + 3];
         if ((addr & 0x80) && (UCHAR)(attr & 0x03) == 0x02) /* IN + bulk      */
            return (UCHAR)(addr & 0x0F);
      }
      i = (USHORT)(i + len);
   }
   return 1;                                   /* fallback: EP1               */
}

/* PHY-error delta over a dwell (RXERR_RPT 0x664) + good-frame count (0x284). */
static USHORT g_e0, g_e1, g_pk;
static void rx_probe(usb_dev_t *dev, USHORT ms)
{
   union { ULONG l; USHORT w[2]; } u;
   u.l = rtw_read32(dev, 0x0664); g_e0 = u.w[0];
   usb_mdelay(ms);
   u.l = rtw_read32(dev, 0x0664); g_e1 = u.w[0];
   u.l = rtw_read32(dev, 0x0284); g_pk = u.w[0];
}
static void rx_print(void)
{
   tcom_h16((USHORT)(g_e1 - g_e0)); tcom(','); tcom_h16(g_pk);
}

/* ===== Scan: receive-stream reassembly + beacon parser + network list ====== */

#define RXREAD   1024
#define ACCSZ    4000


net_t  g_net[MAXNET];
USHORT g_nnet;
static UCHAR  g_rxbuf[RXREAD];
static USHORT g_rxact;
static UCHAR  g_acc[ACCSZ];
static USHORT g_accn;
static UCHAR  g_acc_reset;                 /* task -> completion: drop the partial stream at the next feed. Only the
                                            * completion touches g_acc/g_accn, which on SMP runs alongside the task. */
static UCHAR  g_curch;
UCHAR  g_mymac[6] = { 0x02, 0x88, 0xE0, 0x00, 0x00, 0x01 };  /* fallback (locally administered); the real MAC is read from the eFuse at init */
static USHORT g_prme;     /* probe responses addressed to US */
static UCHAR  g_target[6];                 /* BSSID of the AP we are associating with */
static UCHAR  g_rx_auth, g_rx_assoc;       /* got an auth / assoc response from the target */
static USHORT g_auth_st = 0xFFFF, g_assoc_st = 0xFFFF, g_aid, g_rx_deauth;
static USHORT g_dc_n, g_dc_r1, g_dc_sub1, g_dc_sec1, g_dc_rl, g_dc_secl;   /* deauth / disassoc from the AP: count, first (reason, subtype, second since boot), last */
static ULONG  udiv1000(ULONG v);
static void tcom_str(char *s);
static USHORT g_nfrm, g_nbcn, g_ndesync, g_dbg, g_dbg2, g_dbgc, g_dbgo, g_lastdbg, g_prevpl, g_prevtot, g_ncrc, g_npr;
/* receive-stream diagnostics (read back through \\DEV\\WRND32$) */
/* event log of the last join: 1 auth TX, 2 assoc TX, 3 TX returned, others = frame-control byte of a unicast frame to us;
 * time in ms since the join started */
#define EVN 40
static UCHAR  g_ev_k[EVN], g_ev_i[EVN];
static USHORT g_ev_t[EVN], g_ev_n;
static ULONG  g_ev_t0;
static void ev2(UCHAR k, UCHAR info)
{
   if (g_ev_n < EVN) {
      g_ev_k[g_ev_n] = k;
      g_ev_i[g_ev_n] = info;
      g_ev_t[g_ev_n] = (USHORT)(rtl8188eu_ms() - g_ev_t0);
      g_ev_n++;
   }
}
#define ev(k) ev2((UCHAR)(k), 0)
static USHORT g_dg_ack, g_dg_ctl, g_dg_tmn;        /* ACK frames to our MAC / any control frame seen while joining / frames-to-us recorded */
static UCHAR  g_dg_tm[24];                         /* first three unicast frames to us: subtype, source MAC, length low byte */
static USHORT g_dg_tome;                           /* unicast management frames addressed to our MAC */
static USHORT g_dg_feeds, g_dg_maxn, g_dg_full, g_dg_dsev, g_dg_lastds, g_dg_multi, g_dg_pad8, g_dg_dsn;
static UCHAR  g_dg_ctx[72];                        /* first two desyncs: 12 bytes before + 24 after each */
static USHORT g_dg_inf[8];                         /* ... and prevpl, prevtot, off, accn */

/* Join state (read by rtl_nic.c) and the association IEs the supplicant asks for. */
UCHAR  g_joined, g_jch, g_jslen;
UCHAR  g_jbssid[6], g_jssid[33];
USHORT g_jrescap, g_jstatus, g_jaidv;
UCHAR  g_jreq[160], g_jres[192];
USHORT g_jreqlen, g_jreslen;

/* Received EAPOL frames (as Ethernet frames), waiting for the supplicant. */
#define EQN   4
#define EQSZ  288
static UCHAR  g_eq[EQN][EQSZ];
static USHORT g_eqlen[EQN];
static USHORT g_eqh, g_eqt, g_eqn;

static void tcom_dec(USHORT v)
{
   char b[6];
   int  i = 0;
   if (v == 0) { tcom('0'); return; }
   while (v) { b[i++] = (char)('0' + (v % 10)); v = (USHORT)(v / 10); }
   while (i) tcom(b[--i]);
}

/* Signal strength (dBm) from the PHY status that follows the 24B RX descriptor
 * (drvinfo): CCK from the AGC report (LNA/VGA table), OFDM/HT from the PWDB byte -
 * the stock driver's odm_HWConfig.c formulas. 0 = no PHY status present. */
static signed char rx_rssi(UCHAR *d, USHORT drv)
{
   UCHAR  rate = (UCHAR)(d[12] & 0x3F);
   UCHAR *ph = d + 24;
   int    pw;
   UCHAR  lna, vga;

   if (!(d[3] & 0x04) || drv < 20)
      return 0;
   if (rate <= 3) {                              /* CCK 1/2/5.5/11               */
      lna = (UCHAR)((ph[5] & 0xE0) >> 5);               /* CCK AGC report: byte 5 on this chip (measured) */
      vga = (UCHAR)(ph[5] & 0x1F);
      switch (lna) {
         case 7:  pw = (vga <= 27) ? (-100 + 2 * (27 - vga)) : -100; break;
         case 6:  pw = -48 + 2 * (2 - vga); break;
         case 5:  pw = -42 + 2 * (7 - vga); break;
         case 4:  pw = -36 + 2 * (7 - vga); break;
         case 3:  pw = -24 + 2 * (7 - vga); break;
         case 2:  pw = -12 + 2 * (5 - vga); break;
         case 1:  pw = 8 - 2 * vga; break;
         default: pw = 14 - 2 * vga; break;
      }
      pw += 6;
   } else {                                      /* OFDM / HT                    */
      pw = (int)(ph[0] & 0x7F) - 110;                  /* OFDM: path A gain/power byte of the Jaguar PHY status (phy_status_rpt_8812.gain_trsw[0]) */
   }
   if (pw > 0) pw = 0;
   if (pw < -110) pw = -110;
   return (signed char)pw;
}

/* ===== Data frames from the AP (FromDS) ======================================
 * With the key in the chip's CAM the hardware decrypts CCMP: the frame arrives with its
 * 8-byte CCMP header still after the 802.11 header and the 8-byte MIC at the tail
 * (stock driver: iv_len = icv_len = 8). rx_parse sets g_rxsw when the chip could NOT
 * decrypt (software-decrypt flag, RX descriptor dw0 bit 27). Frames are converted to
 * Ethernet format: EAPOL goes to the supplicant's queue, everything else to the data
 * queue (consumed by the self-test now, by the NDIS front-end later). */
#define DQN   1
#define DQSZ  600
static UCHAR  g_dq[DQN][DQSZ];
static USHORT g_dqlen[DQN];
static USHORT g_dqh, g_dqt, g_dqn;
static USHORT g_ndrop, g_nd, g_np, g_nsw;       /* diag: AP data frames seen / protected / not decrypted by chip */
static UCHAR  g_rxsw;

/* Duplicate filter (IEEE 802.11-2016 10.3.2.14): the AP resends a frame whose acknowledgement it did not hear, with the
 * Retry bit set and the same sequence control. Without this filter the copy went up to TCP/IP too: duplicate segments
 * make the TCP receiver send duplicate ACKs, and the sender takes them for loss and slows down. One cache entry per
 * traffic identifier (QoS TID 0..15, 16 = non-QoS). */
static USHORT g_sc[17];

/* Diagnostics for the Block Ack test (read-out line AGG): frames that came in an A-MPDU (any address / to us), data
 * frames to us by kind (QoS, plain), QoS data frames to us per TID. */
static UCHAR  g_rxagg;                             /* set by rx_parse for the frame being handled */
USHORT        g_agg_all, g_agg_me, g_dq_qos, g_dq_plain, g_dq_tid[8];

/* Block Ack receive (R21_BA). With an agreement for a traffic identifier the access point sends A-MPDUs: several frames
 * per channel access, one Block Ack for all of them (the chip sends it). A frame lost in a burst is resent in a later
 * one, after frames that follow it, so frames of that TID can arrive out of order. There is no reorder buffer: frames
 * go up as they arrive (TCP puts segments back in order), and the duplicate filter remembers the last BA_SEEN sequence
 * numbers of the TID instead of only the last one. Counters for the read-out: frames of an agreement TID, frames that
 * came after a later one (out of order), sequence gaps, duplicates caught by the window, agreements ended by the AP. */
#define BA_SEEN 16                                  /* a power of two, at least the window size */
static UCHAR  g_ba_on;                              /* bit n: an agreement for TID n is active */
static USHORT g_ba_seen[8][BA_SEEN];
static UCHAR  g_ba_seen_i[8];
static USHORT g_ba_last[8];                         /* newest sequence number seen per TID */
USHORT        g_ba_rx, g_ba_ooo, g_ba_gap, g_ba_dupw, g_ba_del;

static void ro_reset(USHORT ssn);
static void ro_stop(void);
static void ro_bar(UCHAR *f, USHORT len);

static void ba_start(UCHAR tid, USHORT ssn)        /* a new agreement: frames start at sequence number ssn */
{
   USHORT q;

   for (q = 0; q < BA_SEEN; q++)
      g_ba_seen[tid][q] = 0xFFFF;
   g_ba_seen_i[tid] = 0;
   g_ba_last[tid] = (USHORT)((ssn - 1) & 0x0FFF);
   g_ba_on = (UCHAR)(g_ba_on | (1 << tid));
   if (tid == 0)
      ro_reset(ssn);
}

/* Duplicate filter and ordering counters for a TID with an agreement. 1 = a copy of a frame we already have. */
static int ba_dup(UCHAR tid, USHORT sc, UCHAR retry)
{
   USHORT seq = (USHORT)(sc >> 4), q, d;

   g_ba_rx++;
   if (retry)
      for (q = 0; q < BA_SEEN; q++)
         if (g_ba_seen[tid][q] == seq) {
            g_ba_dupw++;
            return 1;
         }
   g_ba_seen[tid][g_ba_seen_i[tid]] = seq;
   g_ba_seen_i[tid] = (UCHAR)((g_ba_seen_i[tid] + 1) & (BA_SEEN - 1));
   d = (USHORT)((seq - g_ba_last[tid]) & 0x0FFF);
   if (d != 0 && d < 2048) {                       /* newer than everything so far */
      if (d > 1)
         g_ba_gap++;                               /* one or more frames skipped (they may still come) */
      g_ba_last[tid] = seq;
   } else if (d != 0)
      g_ba_ooo++;                                  /* older than one already delivered: out of order */
   return 0;
}

UCHAR rtl8188eu_ba_on(void)
{
   return g_ba_on;
}
static USHORT g_ndup;
static ULONG  g_icmp_t0;                            /* ms clock when the last ICMP echo request reached the protocol stack */
static USHORT g_ntx_call, g_ntx_ok, g_ntx_nokey, g_ntx_noslot;
USHORT        g_ntx_stuck;           /* frames dropped because the dongle stopped taking frames (see rtl8188eu_tx_stuck) */
static USHORT g_ntx_arp, g_ntx_tcp, g_ntx_ack, g_ntx_udp, g_ntx_icmp, g_ntx_other;   /* what the protocol stack sends: ARP / TCP / of which pure ACKs / UDP / ICMP / rest */     /* NDIS transmit path: calls, queued, refused (no join / key), no free slot */

static USHORT g_led_act;                        /* set by data traffic, consumed by rtl8188eu_led_tick */
UCHAR         g_open;                           /* joined an unencrypted (open) network: no keys, data frames travel in the clear */
UCHAR         g_want_open;                      /* the next join is for an open network (set from the authentication / encryption modes) */
static UCHAR  g_ptk_ok, g_gtk_ok;                    /* pairwise / group key installed on the current join */

/* A-MSDU receive (802.11n makes it mandatory once we advertise HT; Max A-MSDU length 3839 in our HT capabilities).
 * Counters for the read-out: frames, subframes delivered, frames dropped as malformed or unsafe. */
USHORT g_amsdu_n, g_amsdu_sub, g_amsdu_bad;

/* One MSDU to the protocol stack, or to the EAPOL / early queue. da, sa: its Ethernet addresses; llc: its LLC/SNAP
 * header; ll: bytes from there to the end of the MSDU; prot: the 802.11 frame carrying it was protected. */
static void rx_msdu(UCHAR *da, UCHAR *sa, UCHAR *llc, USHORT ll, UCHAR prot)
{
   static USHORT nh;                              /* static: its address is passed to ndis_rx_get (SS != DS) */
   USHORT i, pl, n;
   int    nd = 0;
   UCHAR  *d, *src;
   UCHAR  eapol;

   if (ll < 8)
      return;
   if (llc[0] != 0xAA || llc[1] != 0xAA || llc[2] != 0x03 || llc[3] || llc[4] || llc[5])
      return;
   pl = (USHORT)(ll - 8);                         /* payload after the SNAP header */
   src = llc + 8;
   eapol = (UCHAR)(llc[6] == 0x88 && llc[7] == 0x8E);
   /* WPA2 rule: only EAPOL may travel unprotected. Every other data frame needs the pairwise key to be
    * installed AND the Protected bit set; otherwise anyone who spoofs the AP address could inject plaintext. */
   if (!eapol && !g_open && (!g_ptk_ok || !prot)) {   /* (an open join accepts plain data: there is no key to wait for) */
      g_ndrop++;
      return;
   }
   if (eapol && pl >= 4) {
      USHORT el = (USHORT)(4 + ((src[2] << 8) | src[3]));
      if (el < pl) pl = el;
   }
   n = (USHORT)(14 + pl);
   if (eapol) {
      if (g_eqn >= EQN || n > EQSZ) return;
      d = g_eq[g_eqt];
   } else if (ndis_is_open()) {                    /* bound + open protocol stack: straight to NDIS */
      if (n > MAX_FRAME_SIZE) { g_ndrop++; return; }
      d = ndis_rx_get(&nh);
      if (!d) { g_ndrop++; return; }
      nd = 1;
   } else {
      if (g_dqn >= DQN || n > DQSZ) { g_ndrop++; return; }
      d = g_dq[g_dqt];
   }
   for (i = 0; i < 6; i++) { d[i] = da[i]; d[6 + i] = sa[i]; }   /* DA, SA */
   d[12] = llc[6]; d[13] = llc[7];
   for (i = 0; i < pl; i++) d[14 + i] = src[i];
   if (eapol) {
      g_eqlen[g_eqt] = n;
      g_eqt = (USHORT)((g_eqt + 1) % EQN);
      rt_atomic_inc(&g_eqn);                       /* the supplicant's request pops on another CPU */
      tcom_str("[eapol rx "); tcom_dec(pl); tcom(']');
   } else if (nd) {
      if (n >= 35 && d[12] == 0x08 && d[13] == 0x00 && d[23] == 1 && d[34] == 8)
         g_icmp_t0 = rtl8188eu_ms();               /* ICMP echo request: remember when it reached the stack */
      if (dhcp_rx(d, n))                           /* reply to the driver's own DHCP exchange */
         ndis_rx_free(nh);
      else
         ndis_rx_put(nh, n);
   } else if (!dhcp_rx(d, n)) {
      g_dqlen[g_dqt] = n;
      g_dqt = (USHORT)((g_dqt + 1) % DQN);
      g_dqn++;
   }
}

/* A-MSDU body (802.11-2016 9.3.2.2.2): subframes of DA (6), SA (6), length (2, big endian), then that many bytes of
 * MSDU (LLC/SNAP + payload), each padded to a multiple of 4 except the last. Accepted only in protected frames (or on
 * an open network, where nothing is protected), and a
 * first subframe whose DA reads as an LLC/SNAP header is dropped: that is a normal frame with the A-MSDU bit flipped
 * by an attacker (FragAttacks, CVE-2020-24588; the mitigation Linux mac80211 uses). */
static void rx_amsdu(UCHAR *p, USHORT n, UCHAR prot)
{
   USHORT off = 0, sl, tot;

   g_amsdu_n++;
   if ((!prot && !g_open) || n < 14 ||
       (p[0] == 0xAA && p[1] == 0xAA && p[2] == 0x03 && p[3] == 0 && p[4] == 0 && p[5] == 0)) {
      g_amsdu_bad++;
      return;
   }
   while ((USHORT)(off + 14) <= n) {
      sl = (USHORT)((p[off + 12] << 8) | p[off + 13]);
      if ((USHORT)(off + 14 + sl) > n) {
         g_amsdu_bad++;                           /* truncated subframe: drop the rest */
         return;
      }
      rx_msdu(p + off, p + off + 6, p + off + 14, sl, prot);
      g_amsdu_sub++;
      tot = (USHORT)(14 + sl);
      off = (USHORT)(off + ((tot + 3) & 0xFFFC));
   }
}

static void rx_data_body(UCHAR *f, USHORT len);
static void ro_frame(UCHAR *f, USHORT len, USHORT seq);

static void rx_data_frame(UCHAR *f, USHORT len)
{
   USHORT i;

   g_led_act = 1;
   if (f[0] & 0x40)                               /* null / no-data subtypes */
      return;
   for (i = 0; i < 6; i++)
      if (f[10 + i] != g_jbssid[i])
         return;
   if ((f[4] & 1) == 0)                           /* unicast: must be to us  */
      for (i = 0; i < 6; i++)
         if (f[4 + i] != g_mymac[i])
            return;
   if ((f[4] & 1) == 0) {                         /* unicast to us: what kind of frame, did it come aggregated */
      if (g_rxagg)
         g_agg_me++;
      if (f[0] & 0x80) {
         g_dq_qos++;
         g_dq_tid[f[24] & 0x07]++;
      } else
         g_dq_plain++;
   }
   {
      USHORT sc  = (USHORT)(f[22] | (f[23] << 8));
      UCHAR  tid = (UCHAR)((f[0] & 0x80) ? (f[24] & 0x0F) : 16);

      if (tid < 8 && (g_ba_on & (1 << tid))) {   /* Block Ack agreement: frames may come out of order */
         if (ba_dup(tid, sc, (UCHAR)(f[1] & 0x08))) {
            g_ndup++;
            return;
         }
      } else {
         if ((f[1] & 0x08) && g_sc[tid] == sc) {  /* retransmission of the frame we already have */
            g_ndup++;
            return;
         }
         g_sc[tid] = sc;
      }
      if (tid == 0 && (g_ba_on & 1)) {           /* the download's TID: through the reorder buffer */
         ro_frame(f, len, (USHORT)(sc >> 4));
         return;
      }
   }
   rx_data_body(f, len);
}

/* The data frame after the address checks and the duplicate filter: decryption state, header length, A-MSDU, delivery.
 * Called directly, or by the reorder buffer when a held frame's turn comes (with g_rxsw set as it was for that frame). */
static void rx_data_body(UCHAR *f, USHORT len)
{
   USHORT hl, tail = 0;
   UCHAR  prot;

   g_nd++;
   prot = (UCHAR)((f[1] & 0x40) ? 1 : 0);
   if (prot) { g_np++; if (g_rxsw) g_nsw++; }
   hl = (USHORT)((f[0] & 0x80) ? 26 : 24);
   if (prot && g_open) {                          /* an open network must not send protected frames */
      g_ndrop++;
      return;
   }
   if ((f[0] & 0x80) && (f[1] & 0x80))            /* QoS data with the Order bit: a 4-byte HT Control field follows */
      hl = (USHORT)(hl + 4);
   if (prot) {                                    /* protected: CCMP header + MIC */
      if (g_rxsw) { g_ndrop++; return; }          /* chip did not decrypt: no key */
      hl = (USHORT)(hl + 8);
      tail = 0;                                   /* chip already strips the MIC: IP length matches exactly without trimming */
   }
   if ((USHORT)(hl + 8 + tail) > len)
      return;
   if ((f[0] & 0x80) && (f[24] & 0x80)) {         /* QoS control bit 7: the body is an A-MSDU */
      rx_amsdu(f + hl, (USHORT)(len - tail - hl), prot);
      return;
   }
   rx_msdu(f + 4, f + 16, f + hl, (USHORT)(len - tail - hl), prot);
}

/* ===== Reorder buffer for TID 0 under a Block Ack agreement ==================================================
 * A frame lost in an A-MPDU is resent in a later one, after frames that follow it. Passed up as they arrive, those
 * frames reach TCP out of order (4% of them in the first test), TCP answers with duplicate ACKs and the server slows
 * down. So frames of TID 0 (the download) are put back in sequence order first, as every 802.11 stack does
 * (IEEE 802.11-2016 10.24.7, the receive reordering buffer; Linux mac80211 ieee80211_sta_manage_reorder_buf).
 *   g_ro_head  the next sequence number to deliver. A frame for it goes up at once, followed by any held frames that now
 *              follow on. A frame up to RO_SLOTS - 1 ahead is held. One further ahead slides the window: held frames
 *              go up in order and the missing ones are given up (counted as skipped). One behind the window goes up as
 *              it is (late).
 *   release    there is no timer in this driver, so held frames are also released (in order, skipping the gap) when the
 *              access point sends a Block Ack Request for a later starting sequence number, and when a frame arrives
 *              while the oldest held one has waited more than R21_RO_MS. A burst that ends with a gap therefore waits
 *              for the next frame, at worst a TCP retransmission.
 * Held frames live outside the data segment (which is nearly full): RO_SLOTS x RO_SLOT bytes of physical memory from
 * INIT, reached through a GDT selector that the first join maps (task time, ring 0). Without it, frames go up
 * as they arrive, as before. A held frame is copied back into g_ro_tmp and handed to rx_data_body when its turn comes.
 * Everything here runs in the receive path. */
#define RO_SLOTS   R21_BA_WIN                      /* a power of two (16: 25.6 KB of physical memory) */
#define RO_SLOT    1600                            /* largest frame held: 802.11 + CCMP headers + 1500 bytes */
static ULONG  g_ro_phys;
static USHORT g_ro_sel;
static UCHAR  g_ro_alloc, g_ro_mapped, g_ro_on;
static USHORT g_ro_head;
static UCHAR  g_ro_used[RO_SLOTS], g_ro_sw[RO_SLOTS], g_ro_n;
static USHORT g_ro_len[RO_SLOTS];
static ULONG  g_ro_t0;                             /* when the oldest held frame was stored */
static UCHAR  g_ro_tmp[RO_SLOT];
USHORT        g_ro_held, g_ro_rel, g_ro_skip, g_ro_stale, g_ro_bar, g_ro_late, g_ro_drop, g_ro_wait;
USHORT        g_ro_kick, g_ro_full;                /* frames released from the context hook; in-order frames held for want of a buffer */
static USHORT g_rx_owner;                          /* receive path lock: the USB completion (rtl_rx_feed) and the hook (ro_kick) */
UCHAR         g_ro_max;

/* INIT (ring 3): the memory and a selector; the mapping waits for ring 0 (ro_map, from the join). 0 = ok. */
int rtl8188eu_ro_alloc(void)
{
   if (rt_dh_alloc_phys((ULONG)RO_SLOTS * RO_SLOT, 0, &g_ro_phys) != 0)
      return -1;
   if (rt_dh_alloc_gdt(&g_ro_sel, 1) != 0)
      return -1;
   g_ro_alloc = 1;
   return 0;
}

static void ro_map(void)                           /* task time, ring 0 (start of a join) */
{
   if (g_ro_alloc && !g_ro_mapped && rt_dh_phys_to_gdt(g_ro_phys, (USHORT)(RO_SLOTS * RO_SLOT), g_ro_sel) == 0)
      g_ro_mapped = 1;
}

static void ro_reset(USHORT ssn)                   /* a new agreement for TID 0: frames start at ssn */
{
   USHORT k;

   for (k = 0; k < RO_SLOTS; k++)
      g_ro_used[k] = 0;
   g_ro_n = 0;
   g_ro_head = (USHORT)(ssn & 0x0FFF);
   g_ro_on = g_ro_mapped;
}

static void ro_out(USHORT k)                       /* hand held slot k up, in its turn */
{
   UCHAR sw = g_rxsw;

   rt_movmem((PVOID)g_ro_tmp, MAKEP(g_ro_sel, k * RO_SLOT), g_ro_len[k]);
   g_ro_used[k] = 0;
   g_ro_n--;
   g_rxsw = g_ro_sw[k];
   rx_data_body(g_ro_tmp, g_ro_len[k]);
   g_rxsw = sw;
   g_ro_rel++;
}

/* Deliver the held frames that now follow on. The NDIS side has only a few receive buffers, freed when the context
 * hook runs, so a run stops while none is free (g_ro_wait). The hook resumes it once it has delivered the queued frames
 * (rtl8188eu_ro_kick); otherwise the next frame of the TID does. */
static void ro_follow(void)
{
   USHORT k;

   for (;;) {
      k = (USHORT)(g_ro_head & (RO_SLOTS - 1));
      if (!g_ro_used[k])
         break;
      if (ndis_is_open() && ndis_rx_avail() == 0) {
         g_ro_wait++;
         break;
      }
      ro_out(k);
      g_ro_head = (USHORT)((g_ro_head + 1) & 0x0FFF);
   }
   if (g_ro_n)
      g_ro_t0 = rtl8188eu_ms();                    /* the frames still held wait from now */
}

static void ro_advance(USHORT nh)                  /* move the window start to nh: release in order, skip the gaps */
{
   USHORT d = (USHORT)((nh - g_ro_head) & 0x0FFF), j, k;

   if (d == 0 || d >= 2048)
      return;
   for (j = 0; j < d && j < RO_SLOTS; j++) {
      k = (USHORT)((g_ro_head + j) & (RO_SLOTS - 1));
      if (g_ro_used[k])
         ro_out(k);
      else
         g_ro_skip++;
   }
   g_ro_head = (USHORT)(nh & 0x0FFF);
   ro_follow();
}

static void ro_frame(UCHAR *f, USHORT len, USHORT seq)
{
   USHORT d, k, j;

   if (!g_ro_on) {
      rx_data_body(f, len);
      return;
   }
   if (g_ro_n && g_ro_used[g_ro_head & (RO_SLOTS - 1)])
      ro_follow();                                 /* a run that stopped for want of a receive buffer */
   if (g_ro_n && !g_ro_used[g_ro_head & (RO_SLOTS - 1)] && (long)(rtl8188eu_ms() - g_ro_t0) > (long)R21_RO_MS) {
      g_ro_stale++;                                /* the missing frame is not coming: go on from the first held one */
      for (j = 1; j < RO_SLOTS; j++)
         if (g_ro_used[(g_ro_head + j) & (RO_SLOTS - 1)])
            break;
      ro_advance((USHORT)((g_ro_head + j) & 0x0FFF));
   }
   d = (USHORT)((seq - g_ro_head) & 0x0FFF);
   if (d >= 2048) {                                /* behind the window: already given up on, pass it up as it is */
      g_ro_late++;
      rx_data_body(f, len);
      return;
   }
   if (d >= RO_SLOTS) {                            /* beyond the window: slide it so this frame is its last slot */
      ro_advance((USHORT)((seq - (RO_SLOTS - 1)) & 0x0FFF));
      d = (USHORT)((seq - g_ro_head) & 0x0FFF);
   }
   if (d == 0 && !(ndis_is_open() && ndis_rx_avail() == 0)) {
      rx_data_body(f, len);
      g_ro_head = (USHORT)((g_ro_head + 1) & 0x0FFF);
      ro_follow();
      return;
   }
   if (d == 0)
      g_ro_full++;                                 /* in order, but no receive buffer is free: hold it, the hook sends it up */
   k = (USHORT)(seq & (RO_SLOTS - 1));
   if (g_ro_used[k]) {                             /* a copy of a frame already held */
      g_ro_drop++;
      return;
   }
   if (len > RO_SLOT) {                            /* too large to hold (not expected): pass it up now */
      rx_data_body(f, len);
      return;
   }
   rt_movmem(MAKEP(g_ro_sel, k * RO_SLOT), (PVOID)f, len);
   g_ro_used[k] = 1;
   g_ro_sw[k] = g_rxsw;
   g_ro_len[k] = len;
   if (g_ro_n == 0)
      g_ro_t0 = rtl8188eu_ms();
   g_ro_n++;
   g_ro_held++;
   if (g_ro_n > g_ro_max)
      g_ro_max = g_ro_n;
}

/* Block Ack Request from the access point for TID 0: it will not resend frames before ssn. */
static void ro_bar(UCHAR *f, USHORT len)
{
   USHORT q, ssn;

   if (len < 20 || !g_ro_on || (f[17] >> 4) != 0)
      return;
   for (q = 0; q < 6; q++)
      if (f[4 + q] != g_mymac[q] || f[10 + q] != g_jbssid[q])
         return;
   g_ro_bar++;
   ssn = (USHORT)((f[18] | (f[19] << 8)) >> 4);
   ro_advance(ssn);
}

/* From the context hook (rt_ndis.c), once it has delivered the queued frames and so freed receive buffers: resume a
 * release that stopped for want of one. Interrupts stay off while the receive path lock is held, so the USB completion
 * cannot run in between on this CPU; on another CPU it waits for the lock (at most a window of frames). If the
 * completion holds the lock, the next frame resumes the run instead. Returns 1 when frames went up. */
int rtl8188eu_ro_kick(void)
{
   USHORT fl, rel;

   if (!g_ro_on || !g_ro_n || !g_ro_used[g_ro_head & (RO_SLOTS - 1)] || ndis_rx_avail() == 0)
      return 0;
   fl = rt_irq_save();
   if (rt_lock_try(&g_rx_owner, (USHORT)(rt_cpu_id() + 1))) {
      rt_irq_restore(fl);
      return 0;
   }
   rel = g_ro_rel;
   if (g_ro_on)
      ro_follow();
   rel = (USHORT)(g_ro_rel - rel);
   rt_lock_release(&g_rx_owner);
   rt_irq_restore(fl);
   g_ro_kick = (USHORT)(g_ro_kick + rel);
   return rel != 0;
}

static void ro_stop(void)                          /* the agreement ended: everything held goes up, in order */
{
   if (g_ro_on && g_ro_n)
      ro_advance((USHORT)((g_ro_head + RO_SLOTS) & 0x0FFF));
   g_ro_on = 0;
}

/* Block Ack (ADDBA) requests from the access point. Once we join as an HT client the access point may ask to set up a
 * Block Ack agreement for A-MPDU aggregation. With R21_BA the request is accepted and the access point sends A-MPDUs
 * (frames go up as they arrive, see ba_dup); without it, the request is declined (status 37) and the access point sends
 * single frames, at HT rates. Latest request only; g_ba_req / g_ba_tx count requests seen and answers sent. */
static volatile UCHAR g_ba_pend;
static UCHAR  g_ba_acc;                          /* the pending answer accepts (1) or declines (0) */
UCHAR         g_r21_ba = R21_BA;                 /* 1 = accept Block Ack agreements (A-MPDU receive), 0 = decline */
static UCHAR  g_ba_tok, g_ba_par[2], g_ba_tmo[2];
static ULONG  g_ba_t0;                           /* ms clock when the pending request arrived */
UCHAR         g_ba_tid = 0xFF;
USHORT        g_ba_req, g_ba_tx, g_ba_fail;
USHORT        g_ba_fast;                         /* of g_ba_tx: sent from the context hook (the rest: the 1 s tick) */
USHORT        g_ba_ms;                           /* request -> decline queued, the last one, ms */

/* One management frame (beacon 0x80 / probe response 0x50): record the network. */
static int ssid_match(net_t *nt);

/* What the joined access point's beacons offer for channel width (read-out line AP), to see whether 40 / 80 MHz could
 * be used at all:
 *   g_ap_htcap  HT capabilities info (bit 1 = 40 MHz supported, bit 6 = short GI at 40 MHz); 0xFFFF = no HT element
 *   g_ap_ss     spatial streams in its HT receive MCS set (bytes 0-3 of the set that are not zero)
 *   g_ap_htop   HT operation: primary channel, and byte 2 (bits 1:0 secondary channel 1 = above / 3 = below, bit 2 =
 *               any channel width allowed); 0xFF = no HT operation element
 *   g_ap_vhtcap VHT capabilities info, low byte (bits 3:2 = 160 MHz support); 0xFF = no VHT capabilities element
 *   g_ap_vhtop  VHT operation: channel width (0 = 20/40, 1 = 80, 2 = 160, 3 = 80+80), centre channel segments 0 and 1;
 *               0xFF = no VHT operation element
 * Taken from every beacon of the joined BSSID. */
USHORT g_ap_htcap = 0xFFFF;
UCHAR  g_ap_ss, g_ap_htop[2] = { 0xFF, 0xFF }, g_ap_vhtcap = 0xFF, g_ap_vhtop[3] = { 0xFF, 0xFF, 0xFF };

static void note_frame(UCHAR *f, USHORT len, signed char rssi)
{
   UCHAR *ie, *end;
   USHORT cap, i, k, ielim;
   UCHAR  ch, sec, slen, mine;
   char   ssid[33];

   g_nfrm++;
   if ((f[0] & 0x0C) == 0x04) {                     /* control frame (once joined only PS-Poll and Block Ack Request, R21_CTLMAP_LINKED) */
      g_dg_ctl++;
      if ((f[0] & 0xF0) == 0x80)                    /* Block Ack Request */
         ro_bar(f, len);
      if ((f[0] & 0xF0) == 0xD0 && len >= 10) {     /* ACK: receiver address = us -> our last frame reached an AP */
         USHORT q;
         UCHAR  me = 1;
         for (q = 0; q < 6; q++)
            if (f[4 + q] != g_mymac[q]) { me = 0; break; }
         if (me) { g_dg_ack++; ev(0xD4); }
      }
      return;
   }
   if (g_ev_n < EVN && len >= 24 && (f[0] & 0xFC) != 0x80) {   /* non-beacon frame sent by the AP we are joining, not to us */
      USHORT q;
      UCHAR  fromt = 1;
      for (q = 0; q < 6; q++)
         if (f[10 + q] != g_target[q]) { fromt = 0; break; }
      if (fromt && f[9] != g_mymac[5])
         ev2(f[0], f[9]);
   }
   if (g_joined && len >= 32 && (f[0] & 0x0C) == 0x08 && (f[1] & 0x03) == 0x02) {
      rx_data_frame(f, len);                     /* data frame from the AP (FromDS) */
      return;
   }
   if (len >= 26 && (f[0] & 0x0C) == 0 && (f[4] & 1) == 0) {   /* mgmt, unicast: auth / assoc response, deauth (a deauth is 26 bytes: the 8821 delivers frames without FCS) */
      UCHAR mine = 1, tome = 1;
      USHORT q;
      for (q = 0; q < 6; q++)
         if (f[4 + q] != g_mymac[q]) { tome = 0; break; }
      if (tome) {
         ev2(f[0], 0xEE);
         g_dg_tome++;
         if (g_dg_tmn < 3) {
            USHORT q, b = (USHORT)(g_dg_tmn * 8);
            g_dg_tm[b] = f[0];
            for (q = 0; q < 6; q++) g_dg_tm[b + 1 + q] = f[10 + q];
            g_dg_tm[b + 7] = (UCHAR)len;
            g_dg_tmn++;
         }
      }
      for (q = 0; q < 6; q++)
         if (f[4 + q] != g_mymac[q] || f[10 + q] != g_target[q]) { mine = 0; break; }
      if (mine) {
         UCHAR sub = (UCHAR)(f[0] & 0xF0);
         if (sub == 0xB0 && len >= 30) {
            g_rx_auth = 1;
            g_auth_st = (USHORT)(f[28] | (f[29] << 8));
         } else if (sub == 0x10 && len >= 30) {
            g_rx_assoc = 1;
            g_assoc_st = (USHORT)(f[26] | (f[27] << 8));
            g_aid = (USHORT)((f[28] | (f[29] << 8)) & 0x3FFF);
            g_jrescap = (USHORT)(f[24] | (f[25] << 8));
            g_jreslen = 0;                                    /* keep whole IEs only (no FCS tail) */
            for (q = 30; (USHORT)(q + 2) <= len && (USHORT)(q + 2 + f[q + 1]) <= len &&
                         (USHORT)(g_jreslen + 2 + f[q + 1]) <= sizeof(g_jres); q = (USHORT)(q + 2 + f[q + 1])) {
               USHORT m;
               for (m = 0; m < (USHORT)(2 + f[q + 1]); m++)
                  g_jres[g_jreslen + m] = f[q + m];
               g_jreslen = (USHORT)(g_jreslen + 2 + f[q + 1]);
            }
         } else if (sub == 0xD0 && len >= 33 && f[24] == 3 && f[25] == 0) {
            /* action, Block Ack category, ADDBA request: dialog token, BA parameter set, timeout, start sequence.
             * Accepted (R21_BA) or declined; the answer goes out from the context hook (rtl8188eu_ba_hook), since this
             * runs in the receive path, which must not block on a USB transfer. Nothing in the chip needs setting up for
             * an agreement: it sends the Block Acks itself (Realtek's issue_addba_rsp programs no register either). */
            g_ba_req++;
            g_ba_tok = f[26];
            g_ba_par[0] = f[27]; g_ba_par[1] = f[28];
            g_ba_tmo[0] = f[29]; g_ba_tmo[1] = f[30];
            g_ba_tid = (UCHAR)((f[27] >> 2) & 0x0F);
            g_ba_t0 = rtl8188eu_ms();
            g_ba_acc = (UCHAR)(g_r21_ba && g_ba_tid < 8);
            if (g_ba_acc)                       /* the access point starts sending A-MPDUs once it has our answer */
               ba_start(g_ba_tid, (USHORT)((f[31] | (f[32] << 8)) >> 4));
            g_ba_pend = 1;
            ndis_kick();                         /* answer within milliseconds: the access point may hold this
                                                  * traffic identifier's frames until it has our answer */
         } else if (sub == 0xD0 && len >= 30 && f[24] == 3 && f[25] == 2) {
            /* DELBA: the agreement for a TID ends (parameter set bits 15:12 = TID) */
            UCHAR dt = (UCHAR)(f[27] >> 4);

            if (dt < 8) {
               if (dt == 0)
                  ro_stop();
               g_ba_on = (UCHAR)(g_ba_on & ~(1 << dt));
               g_sc[dt] = 0xFFFF;
            }
            g_ba_del++;
         } else if (sub == 0xC0 || sub == 0xA0) {
            USHORT why = (USHORT)(f[24] | (f[25] << 8));

            g_rx_deauth = (USHORT)(why + 1);
            if (g_dc_n == 0) {                                /* the first one: when and why the access point let go of us */
               g_dc_r1 = why;
               g_dc_sub1 = sub;
               g_dc_sec1 = (USHORT)udiv1000(rtl8188eu_ms());
            }
            g_dc_n++;
            g_dc_rl = why;
            g_dc_secl = (USHORT)udiv1000(rtl8188eu_ms());
         }
      }
   }
   if (len < 38 || (f[0] & 0x0C) != 0)          /* management frames only       */
      return;
   if ((f[0] & 0xF0) != 0x80 && (f[0] & 0xF0) != 0x50)
      return;
   if (f[16] & 0x01)                            /* BSSID must be unicast        */
      return;
   for (i = 0; i < 6; i++)                      /* beacon: SA must equal BSSID  */
      if (f[10 + i] != f[16 + i])
         return;

   g_nbcn++;
   if ((f[0] & 0xF0) == 0x50) {
      UCHAR me = 1;
      g_npr++;                                  /* probe response              */
      for (i = 0; i < 6; i++)
         if (f[4 + i] != g_mymac[i]) { me = 0; break; }
      if (me)
         g_prme++;                              /* ...addressed to our MAC     */
   }
   cap  = (USHORT)(f[34] | (f[35] << 8));
   ch   = g_curch;
   sec  = 0;
   slen = 0;
   ssid[0] = 0;
   ie  = f + 36;
   end = f + len;
   ielim = 12;                                  /* timestamp + interval + capability */
   mine = (UCHAR)g_joined;
   for (i = 0; mine && i < 6; i++)
      if (f[16 + i] != g_jbssid[i])
         mine = 0;
   while (ie + 2 <= end) {
      UCHAR t = ie[0], l = ie[1];
      if (ie + 2 + l > end)
         break;
      if (mine) {                                /* the joined access point: what it offers (read-out AP) */
         if (t == 45 && l >= 7) {
            g_ap_htcap = (USHORT)(ie[2] | (ie[3] << 8));
            g_ap_ss = (UCHAR)((ie[5] != 0) + (ie[6] != 0) + (ie[7] != 0) + (ie[8] != 0));
         } else if (t == 61 && l >= 2) {
            g_ap_htop[0] = ie[2];
            g_ap_htop[1] = ie[3];
         } else if (t == 191 && l >= 1) {
            g_ap_vhtcap = ie[2];
         } else if (t == 192 && l >= 3) {
            g_ap_vhtop[0] = ie[2];
            g_ap_vhtop[1] = ie[3];
            g_ap_vhtop[2] = ie[4];
         }
      }
      if (t == 0) {                              /* SSID                         */
         slen = (l > 32) ? 32 : l;
         for (i = 0; i < slen; i++) {
            UCHAR c = ie[2 + i];
            ssid[i] = (char)c;                            /* raw byte: UTF-8 names must match */
         }
         ssid[slen] = 0;
      } else if (t == 3 && l >= 1) {             /* DS Parameter Set = channel   */
         ch = ie[2];
      } else if (t == 48) {                      /* RSN = WPA2                   */
         sec |= 2;
      } else if (t == 221 && l >= 4 && ie[2] == 0x00 && ie[3] == 0x50 &&
                 ie[4] == 0xF2 && ie[5] == 0x01) {   /* MS WPA IE               */
         sec |= 1;
      }
      ie += 2 + l;
      if ((USHORT)(ie - (f + 24)) <= IEMAX)
         ielim = (USHORT)(ie - (f + 24));      /* last whole IE that still fits */
   }
   if (sec == 0 && (cap & 0x0010))
      sec = 4;                                   /* privacy bit, no WPA/RSN: WEP */

   for (k = 0; k < g_nnet; k++) {
      UCHAR same = 1;
      for (i = 0; i < 6; i++)
         if (g_net[k].bssid[i] != f[16 + i]) { same = 0; break; }
      if (same && g_net[k].ch == ch) {
         g_net[k].cnt++;
         if (rssi)                               /* smooth: (3 old + 1 new) / 4 */
            g_net[k].rssi = g_net[k].rssi ? (signed char)(((int)g_net[k].rssi * 3 + rssi) >> 2) : rssi;
         if (slen && !g_net[k].len) {            /* fill a hidden/late SSID      */
            g_net[k].len = slen;
            for (i = 0; i <= slen; i++) g_net[k].ssid[i] = ssid[i];
         }
         return;
      }
   }
   if (g_nnet >= MAXNET) {
      /* The table is full. The scan visits 2.4 GHz first, so a crowded 2.4 GHz band used to fill it before the 5 GHz
       * channels were reached and every 5 GHz access point was dropped. A stronger newcomer now replaces the weakest
       * entry, but never one that matches the SSID we want to join. */
      USHORT w = 0xFFFF;
      int    wr = 127, nr = rssi ? (int)rssi : -120;

      for (k = 0; k < g_nnet; k++) {
         int r = g_net[k].rssi ? (int)g_net[k].rssi : -120;

         if (ssid_match(&g_net[k]))
            continue;
         if (r < wr) {
            wr = r;
            w = k;
         }
      }
      if (w == 0xFFFF || nr <= wr)
         return;
      k = w;
   } else {
      k = g_nnet++;
   }
   for (i = 0; i < 6; i++) g_net[k].bssid[i] = f[16 + i];
   g_net[k].ch  = ch;
   g_net[k].sec = sec;
   g_net[k].len = slen;
   g_net[k].rssi = rssi;
   for (i = 0; i <= slen; i++) g_net[k].ssid[i] = ssid[i];
   g_net[k].cnt = 1;
   g_net[k].ielen = ielim;
   for (i = 0; i < ielim; i++)
      g_net[k].ie[i] = f[24 + i];
}

/* Is there a plausible RX descriptor at g_acc[pos]? 1 yes, 0 no, 2 cannot tell yet (bytes missing).
 * Every frame carries the fixed 32-byte PHY status (REG_RX_DRVINFO_SZ = 4), so the drvinfo nibble must be 4. */
static int hdr_ok(USHORT pos)
{
   USHORT l;

   if ((USHORT)(pos + 4) > g_accn)
      return 2;
   l = (USHORT)(g_acc[pos] | ((g_acc[pos + 1] & 0x3F) << 8));
   if (l == 0 || l > 2400 || (g_acc[pos + 2] & 0x0F) != 4)
      return 0;
   return 1;
}

/* ---- latency / rate statistics (diagnostics only) ---------------------------------------------------------------
 * TX report (C2H, requested with SPE_RPT on every 4th data frame): retries, time spent in the chip's queue (units of
 * 256 us) and the final rate. RX: the rate classes the AP uses for data frames to us, and the jitter between the chip's
 * TSF stamp of each frame and the host clock at the time the USB completion delivered it (max - min of
 * host_ms - tsf_ms: how much the delivery path stretches and shakes the arrival times). */
USHORT g_xr_n, g_xr_retry, g_xr_retry_max, g_xr_q8, g_xr_q_max, g_xr_rate, g_xr_over, g_xr_big;
USHORT g_rx_cls[6];                              /* CCK, OFDM 6-12, OFDM 18-24, OFDM 36-54, HT, VHT */
static ULONG  g_tsf0, g_host0;
static UCHAR  g_tsf_ref;
static long   g_dev_min, g_dev_max;
USHORT g_dev_rng, g_dev_n;
static ULONG g_rpt_t0;                              /* ms clock: last report-requesting frame submitted */
USHORT g_xr_rt8, g_xr_rt_max;                       /* submit -> C2H round trip (USB out + chip + USB in): average x8, maximum, ms */
USHORT g_icmp_n, g_icmp_avg8, g_icmp_max;           /* RX of an ICMP echo request -> TX call of the echo reply (the protocol stack), ms */

/* 32 bit / 1000 by shift and subtract (the 16 bit compiler has no 32 bit divide helper) */
static ULONG udiv1000(ULONG v)
{
   ULONG  q = 0, r = 0;
   USHORT i;

   for (i = 0; i < 32; i++) {
      r = r + r;
      if (v & 0x80000000UL) r |= 1UL;
      v = v + v;
      q = q + q;
      if (r >= 1000UL) { r -= 1000UL; q |= 1UL; }
   }
   return q;
}

/* Log of the last unicast frames addressed to us (any type): time (ms, low 16 bits), RX rate, frame control, length
 * (low byte), transmitter's last address byte. Shows what the access point still sends us during a stall. */
#define ULN 20
static USHORT g_ul_t[ULN];
static UCHAR  g_ul_r[ULN], g_ul_f0[ULN], g_ul_f1[ULN], g_ul_len[ULN], g_ul_a2[ULN];
USHORT g_ul_n;

USHORT rtl8188eu_diag_ul_n(void)
{
   return g_ul_n;
}

USHORT rtl8188eu_diag_ul(USHORT n, USHORT which)
{
   switch (which) {
      case 0:  return g_ul_t[n];
      case 1:  return g_ul_r[n];
      case 2:  return g_ul_f0[n];
      case 3:  return g_ul_f1[n];
      case 4:  return g_ul_len[n];
      default: return g_ul_a2[n];
   }
}

static void rx_stats(UCHAR *p, UCHAR *f)
{
   ULONG  tsf;
   long   dev;
   UCHAR  rate = (UCHAR)(p[12] & 0x7F);

   if (!(f[4] & 1) && f[4] == g_mymac[0] && f[5] == g_mymac[1] && f[6] == g_mymac[2] &&
       f[7] == g_mymac[3] && f[8] == g_mymac[4] && f[9] == g_mymac[5]) {
      USHORT k = (USHORT)(g_ul_n % ULN);

      g_ul_t[k]   = (USHORT)rtl8188eu_ms();
      g_ul_r[k]   = rate;
      g_ul_f0[k]  = f[0];
      g_ul_f1[k]  = f[1];
      g_ul_len[k] = p[0];
      g_ul_a2[k]  = f[10 + 5];
      g_ul_n++;
   }

   if ((f[0] & 0x0C) == 0x08) {                     /* data frame: rate class */
      if (rate < 4)         g_rx_cls[0]++;
      else if (rate <= 6)   g_rx_cls[1]++;
      else if (rate <= 8)   g_rx_cls[2]++;
      else if (rate <= 11)  g_rx_cls[3]++;
      else if (rate < 0x2C) g_rx_cls[4]++;
      else                  g_rx_cls[5]++;
   }
   tsf = (ULONG)p[20] | ((ULONG)p[21] << 8) | ((ULONG)p[22] << 16) | ((ULONG)p[23] << 24);
   if (!g_tsf_ref) {
      g_tsf0 = tsf;
      g_host0 = rtl8188eu_ms();
      g_tsf_ref = 1;
      g_dev_min = 0x7FFFFFFFL;
      g_dev_max = -0x7FFFFFFFL;
      return;
   }
   dev = (long)(rtl8188eu_ms() - g_host0) - (long)udiv1000(tsf - g_tsf0);
   if (dev < g_dev_min) g_dev_min = dev;
   if (dev > g_dev_max) g_dev_max = dev;
   g_dev_n++;
   g_dev_rng = (USHORT)(g_dev_max - g_dev_min);
}

/* C2H packet: payload[0] = id, [1] = sequence, then the report. id 0x03 = TX report (CCX), 0x11 = the firmware finished
 * an IQ calibration (rtl8821_iqk). */
static void rx_c2h(UCHAR *c, USHORT n)
{
   USHORT retry, q;

   if (n >= 2 && c[0] == 0x11) {
      g_r21_iqk_c2h = (UCHAR)(n >= 3 ? c[2] : 0xFF);
      g_r21_iqk_done = 1;
      return;
   }
   if (n < 8 || c[0] != 0x03)
      return;
   retry = (USHORT)(c[2 + 2] & 0x3F);                /* data retry count */
   q = (USHORT)(c[2 + 3] | (c[2 + 4] << 8));         /* queue time, 256 us units */
   {
      USHORT rt = (USHORT)(rtl8188eu_ms() - g_rpt_t0);

      g_xr_rt8 = (USHORT)(g_xr_rt8 - (g_xr_rt8 >> 3) + rt);
      if (rt > g_xr_rt_max) g_xr_rt_max = rt;
   }
   g_xr_n++;
   g_xr_retry = (USHORT)(g_xr_retry + retry);
   if (retry > g_xr_retry_max) g_xr_retry_max = retry;
   g_xr_q8 = (USHORT)(g_xr_q8 - (g_xr_q8 >> 3) + q);
   if (q > g_xr_q_max) g_xr_q_max = q;
   if (q > 40) g_xr_big++;                           /* queued for more than ~10 ms */
   g_xr_rate = c[2 + 5];
   if (c[2 + 0] & 0xC0) g_xr_over++;                 /* retry limit / life time exceeded: frame lost */
}

/* Walk g_acc: [24B RX desc][drvinfo][shift][pkt_len bytes] per frame, back to
 * back (RX aggregation is off, so no padding). Frames can straddle reads, so
 * leftover bytes are shifted to the front and completed by the next read. */
static void rx_parse(void)
{
   USHORT off = 0, remain, pl, drv, sh, total, i, nfr = 0, t8;
   UCHAR *p, newev;

   for (;;) {
      remain = (USHORT)(g_accn - off);
      if (remain < 24)
         break;
      p   = g_acc + off;
      pl  = (USHORT)(p[0] | ((p[1] & 0x3F) << 8));
      drv = (USHORT)((p[2] & 0x0F) * 8);
      sh  = (USHORT)(p[3] & 0x03);
      if (pl == 0 || pl > 2400 || drv > 64) {    /* not a descriptor: resync     */
         g_ndesync++;
         newev = (UCHAR)((USHORT)(off - g_dg_lastds) != 1 || g_dg_dsev == 0);
         if (newev)
            g_dg_dsev++;
         g_dg_lastds = off;
         if (newev && g_dg_dsn < 2) {
            USHORT q, b = (USHORT)(g_dg_dsn * 36), m = (USHORT)(g_dg_dsn * 4);

            g_dg_inf[m] = g_prevpl; g_dg_inf[m + 1] = g_prevtot; g_dg_inf[m + 2] = off; g_dg_inf[m + 3] = g_accn;
            for (q = 0; q < 12; q++)
               g_dg_ctx[b + q] = (UCHAR)((USHORT)(off + q) >= 12 ? g_acc[off + q - 12] : 0);
            for (q = 0; q < 24; q++)
               g_dg_ctx[b + 12 + q] = (UCHAR)((USHORT)(off + q) < g_accn ? g_acc[off + q] : 0);
            g_dg_dsn++;
         }
         if (g_dbg < 4 && (USHORT)(off - g_lastdbg) > 8) {   /* first few: show context */
            USHORT q;
            g_dbg++; g_lastdbg = off;
            tcom(10); tcom('!'); tcom_dec(g_prevpl); tcom('/'); tcom_dec(g_prevtot);
            tcom('@'); tcom_dec(off); tcom('/'); tcom_dec(g_accn); tcom(' ');
            for (q = (off >= 12 ? (USHORT)(off - 12) : 0); q < off; q++) tcom_h8(g_acc[q]);
            tcom('|');
            for (q = 0; q < 20 && (USHORT)(off + q) < g_accn; q++) tcom_h8(p[q]);
            tcom(10);
         }
         off++;
         continue;
      }
      total = (USHORT)(24 + drv + sh + pl);
      if (remain < total)
         break;                                  /* wait for the rest            */
      g_rxsw = (UCHAR)(p[3] & 0x08);                /* RX desc dw0 bit 27: chip did not decrypt */
      g_rxagg = (UCHAR)(p[5] & 0x80);               /* RX desc dw1 bit 15 (PAGGR): the frame came in an A-MPDU */
      if (g_rxagg)
         g_agg_all++;
      if (p[11] & 0x10)                           /* RX desc dw2 bit 28: a C2H report, not a received frame */
         rx_c2h(p + 24 + drv + sh, pl);
      else if (!(p[1] & 0xC0)) {                  /* skip CRC32 / ICV-error frames */
         rx_stats(p, p + 24 + drv);
         note_frame(p + 24 + drv, pl, rx_rssi(p, drv));
      } else
         g_ncrc++;
      if ((p[3] & 0x04) && drv >= 16 && (p[24 + drv] & 0xFC) == 0x80) {   /* PHY-status layout probe */
         UCHAR isck = (UCHAR)((p[12] & 0x3F) <= 3);
         if ((isck && g_dbgc < 4) || (!isck && g_dbgo < 4)) {
            USHORT q;
            if (isck) g_dbgc++; else g_dbgo++;
            tcom(10); tcom(isck ? 'C' : 'O'); tcom_h8((UCHAR)(p[12] & 0x3F)); tcom(':');
            for (q = 0; q < 16; q++) tcom_h8(p[24 + q]);
         }
      }
      g_prevpl = pl; g_prevtot = total;
      nfr++;
      /* The chip pads each frame to a 4- or 8-byte boundary depending on the host/mode: take the
       * padded step whose next descriptor looks right, else the plain end of this frame. */
      t8 = (USHORT)((total + 7) & ~7);
      total = (USHORT)((total + 3) & ~3);
      if (hdr_ok((USHORT)(off + total)) == 1)
         ;                                         /* 4-byte padding */
      else if (t8 != total && hdr_ok((USHORT)(off + t8)) == 1) {
         total = t8;                               /* 8-byte padding */
         g_dg_pad8++;
      } else if (hdr_ok((USHORT)(off + (USHORT)(24 + drv + sh + pl))) == 1)
         total = (USHORT)(24 + drv + sh + pl);     /* no padding */
      else if (remain < total)
         total = (USHORT)(24 + drv + sh + pl);
      off = (USHORT)(off + total);
   }
   if (nfr > 1)
      g_dg_multi++;
   if (off) {
      for (i = 0; i < (USHORT)(g_accn - off); i++)
         g_acc[i] = g_acc[off + i];
      g_accn = (USHORT)(g_accn - off);
   }
}

/* The receive stream is now fed by the always-on asynchronous bulk-IN request (see
 * usb_rx_start / rtl_rx_feed). What used to be a blocking read is a plain wait: the
 * callers loop on flags (g_rx_auth, g_rx_assoc, ...) that the completion handler sets,
 * or just collect beacons into the scan table for the duration. */
static USHORT rx_read(usb_dev_t *dev, UCHAR ep, USHORT tmo_ms)
{
   usb_mdelay(tmo_ms);
   return 0;
}

/* Completion context (task time, must not block): append to the stream and parse. */
void rtl_rx_feed(UCHAR *buf, USHORT n)
{
   USHORT i, held;

   g_dg_feeds++;
   if (n > g_dg_maxn) g_dg_maxn = n;
   if (n >= USB_RXBUF) g_dg_full++;
   if (g_acc_reset) {                            /* channel change / join: start a fresh stream */
      g_acc_reset = 0;
      g_accn = 0;
   }
   if ((USHORT)(g_accn + n) > ACCSZ)             /* overflow guard: start over   */
      g_accn = 0;
   for (i = 0; i < n; i++)
      g_acc[g_accn + i] = buf[i];
   g_accn = (USHORT)(g_accn + n);
   held = rt_lock_acquire(&g_rx_owner, (USHORT)(rt_cpu_id() + 1));   /* against rtl8188eu_ro_kick on another CPU */
   rx_parse();
   if (!held)
      rt_lock_release(&g_rx_owner);
}

void rtl8188eu_rx_engine_start(usb_dev_t *dev)
{
   if (!g_rx_run)
      usb_rx_start(dev, find_bulk_in_ep(dev));
}

static void tcom_mac(UCHAR *m)
{
   USHORT i;
   for (i = 0; i < 6; i++) {
      tcom_h8(m[i]);
      if (i < 5) tcom(':');
   }
}

static void tcom_str(char *s)
{
   while (*s) tcom(*s++);
}

/* TX prerequisites: queue->endpoint map as the Windows driver runs it (HIQ/MGQ/VIQ/VOQ ->
 * high EP, BE/BK -> normal EP), our MAC address, TX queues un-paused, response-rate set. */
void rtl8188eu_tx_prepare(usb_dev_t *dev)
{
   USHORT i;

   for (i = 0; i < 6; i++)
      rtw_write8(dev, (USHORT)(0x0610 + i), g_mymac[i]);         /* MACID */
   rtw_write8(dev, 0x0522, 0x00);                               /* TX queues un-paused */
}

/* ===== Receiver gain (IGI, BB 0xC50 bits 6:0) ======================================
 * The BB table leaves it at 0x20, the most sensitive setting. At a strong signal that overloads the front end: on an
 * access point at -31 dBm the TX reports showed 45% retries (the chip does not hear the ACKs) and 0.65 MB/s; with 0x3A
 * the retries fell to 11% and the download ran at 1.8 MB/s (0x46 deafened the receiver completely). Realtek's driver
 * raises the gain with the signal for the same reason: target = signal (dBm) + 90, kept between 0x20 and 0x3A, moved
 * by at most 4 per step and only when it is 2 or more away. Scans use 0x20 (hear everything). Runs from task time
 * (register writes block), every 2 s at most, from the OID request path. */
UCHAR g_dig_auto = 1;                             /* debug "dig 0" switches the automatic gain off (then "w c50 N" is the gain) */
static UCHAR g_igi = 0x20;
static ULONG g_dig_next;

static void dig_set(usb_dev_t *dev, UCHAR v)
{
   if (v == g_igi)
      return;
   rtw_write8(dev, 0x0C50, v);
   g_igi = v;
}

void rtl8188eu_dig_tick(usb_dev_t *dev)
{
   ULONG       now = rtl8188eu_ms();
   signed char r;
   int         t, d;

   if (!g_dig_auto || (long)(now - g_dig_next) < 0L)
      return;
   g_dig_next = now + 2000UL;
   t = 0x20;
   if (g_joined) {
      r = rtl8188eu_rssi_of(g_jbssid);
      if (r != 0) {
         t = (int)r + 90;
         if (t < 0x20) t = 0x20;
         if (t > 0x3A) t = 0x3A;
      }
   }
   d = t - (int)g_igi;
   if (d >= -1 && d <= 1)
      return;
   if (d > 4)  d = 4;
   if (d < -4) d = -4;
   dig_set(dev, (UCHAR)((int)g_igi + d));
}

/* One quiet pass over channels 1..13 into g_net (no serial output). The table is rebuilt. */
void rtl8188eu_scan_once(usb_dev_t *dev)
{
   static const UCHAR chlist[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 36, 40, 44, 48, 149, 153, 157, 161 };
   UCHAR  ep = find_bulk_in_ep(dev);
   USHORT i, r;
   UCHAR  ch;

   if (g_r21_hold)
      return;
   dig_set(dev, 0x20);                           /* a scan wants the most sensitive receiver */
   g_nnet = 0;
   for (i = 0; i < sizeof(chlist); i++) {
      ch = chlist[i];
      rtl8821_set_channel(dev, ch);
      g_curch = ch;
      g_acc_reset = 1;
      usb_mdelay(25);
      for (r = 0; r < 4; r++)
         if (rx_read(dev, ep, 95) == 0)
            break;
   }
}

/* Print the network table: summary line + one line per network. */
static void print_nets(char *title)
{
   USHORT k;

   tcom(10); tcom_str(title); tcom_str(" n="); tcom_dec(g_nnet);
   tcom_str(" frm="); tcom_dec(g_nfrm);
   tcom_str(" bcn="); tcom_dec(g_nbcn);
   tcom_str(" pr="); tcom_dec(g_npr);
   tcom_str(" prme="); tcom_dec(g_prme);
   tcom_str(" desync="); tcom_dec(g_ndesync);
   tcom_str(" crc="); tcom_dec(g_ncrc); tcom(10);
   for (k = 0; k < g_nnet; k++) {
      tcom('#'); tcom_dec((USHORT)(k + 1)); tcom(' ');
      tcom_mac(g_net[k].bssid);
      tcom_str(" ch"); tcom_dec(g_net[k].ch);
      tcom(' ');
      if (g_net[k].sec & 2)       tcom_str("WPA2");
      else if (g_net[k].sec & 1)  tcom_str("WPA");
      else if (g_net[k].sec & 4)  tcom_str("WEP");
      else                        tcom_str("open");
      tcom(' ');
      tcom_str(g_net[k].len ? g_net[k].ssid : "<hidden>");
#if SHOW_RSSI
      if (g_net[k].rssi) { tcom_str(" -"); tcom_dec((USHORT)(-g_net[k].rssi)); tcom_str("dBm"); }
#endif
      tcom_str(" x"); tcom_dec(g_net[k].cnt); tcom(10);
   }
}

/* ===== Transmit: management frames over bulk-OUT ============================
 * A bulk-OUT transfer is [32-byte TX descriptor][16 bytes pad][802.11 frame].
 * Layout and values follow the stock driver (rtl8188eu_xmit.c update_txdesc,
 * management path) and were checked against the probe requests the Windows
 * driver sent in the USBPcap capture: same descriptor words, same checksum.
 *   dw0 OWN|FS|LS | BMC | offset 32 | pkt_len     dw1 macid | QSEL_MGNT<<8 | pkt_offset 2 (16 B)
 *   dw3 EN_HWSEQ (hardware numbers the frame)    dw4 USERATE | disable data fallback
 *   dw5 fallback limits | rate (0 = 1 Mbps CCK)   dw7 = XOR of the 16 descriptor words
 * Management frames use bulk endpoint 2 (the high-priority queue). */
static UCHAR  g_txbuf[TXD_LEN + 720];
static USHORT g_txact;

static void put32(UCHAR *p, USHORT hi, USHORT lo)
{
   p[0] = (UCHAR)(lo & 0xFF);
   p[1] = (UCHAR)(lo >> 8);
   p[2] = (UCHAR)(hi & 0xFF);
   p[3] = (UCHAR)(hi >> 8);
}

/* Send one frame (header+body in f, n bytes). data=0: MGNT queue on bulk EP2 (management and
 * plain EAPOL, proven). data=1: BE data queue on bulk EP3, as the stock driver sends data;
 * sec=1 selects hardware AES-CCMP (the frame already carries the 8-byte CCMP header). */
/* Fill the 32-byte TX descriptor (+16 pad bytes) at the start of b for an n-byte frame at b+48. */
UCHAR g_txrate = 8;                                 /* data rate code: 0=1M 4=6M 6=12M 8=24M 9=36M 0xB=54M (fixed for now) */

UCHAR g_ctlrate;                               /* rate code for handshake / ARP / DHCP frames (0 = 1 Mbit/s CCK); debug cmd "ctl" */

static void txd_fill(UCHAR *b, USHORT n, int bcast, int data, int sec, UCHAR rate)
{
   static UCHAR rptc;
   int    rpt = (int)(data && ((rptc++ & R21_RPT_MASK) == 0));   /* TX report (C2H) for every (mask + 1)th data frame */

   if (g_curch > 14 && rate < 4)
      rate = 4;                                     /* no CCK on 5 GHz: 6 Mbit/s OFDM */
   if (rpt)
      g_rpt_t0 = rtl8188eu_ms();
   rtl8821_fill_desc(b, n, bcast, (UCHAR)(data ? 0x00 : 0x12), sec, rate, rpt);
}

/* Diagnostics, read back through \DEV\WRND32$ (see rtl_dhcp.c): why the last join failed, and USB/radio counters. */
static USHORT g_dg_reason;                         /* 0 ok, 1 no BSS with the wanted SSID, 2 no auth reply, 3 auth refused,
                                                    * 4 no assoc reply, 5 assoc refused, 6 wrong auth/cipher mode set */
static USHORT g_dg_auth = 0xFFFF, g_dg_assoc = 0xFFFF;   /* last status codes (0xFFFF = no reply) */
static USHORT g_dg_ch, g_dg_rssi, g_dg_nnet, g_dg_tries, g_dg_wantlen, g_dg_bssf;
static USHORT g_dg_txok, g_dg_txfail, g_dg_txlast;

UCHAR g_mgmtrate;                                  /* debug "mrate N": rate code for management frames (0 = 1 Mbit/s CCK) */
UCHAR g_txasync;                                   /* debug "txa 1": send management frames through the async TX slots */

static int tx_raw(usb_dev_t *dev, UCHAR *f, USHORT n, int bcast, int data, int sec)
{
   USHORT i;
   int    rc;

   if (g_txasync) {
      USHORT slot = usb_tx_alloc(), w;
      UCHAR  *b;

      if (slot == 0xFFFF)
         return -1;
      b = usb_tx_buf(slot);
      for (i = 0; i < n; i++)  b[TXD_LEN + i] = f[i];
      txd_fill(b, n, bcast, data, sec, (UCHAR)(data ? g_ctlrate : g_mgmtrate));
      rc = usb_tx_submit(dev, (UCHAR)(data ? TXEP_DATA : TXEP_MGT), slot, (USHORT)(TXD_LEN + n));
      if (rc == 0) g_dg_txok++;
      else         { g_dg_txfail++; g_dg_txlast = (USHORT)rc; }
      for (w = 0; w < 100 && g_tx_busy; w++)
         usb_mdelay(1);
      return rc;
   }
   for (i = 0; i < n; i++)  g_txbuf[TXD_LEN + i] = f[i];
   txd_fill(g_txbuf, n, bcast, data, sec, (UCHAR)(data ? g_ctlrate : g_mgmtrate));   /* mgmt frames 1 Mbit/s unless "mrate"; handshake data frames g_ctlrate */
   g_txact = 0;
   rc = usb_bulk_msg(dev, (UCHAR)(data ? TXEP_DATA : TXEP_MGT), USB_DIR_OUT, g_txbuf, (USHORT)(TXD_LEN + n), &g_txact);
   if (rc == 0) g_dg_txok++;
   else         { g_dg_txfail++; g_dg_txlast = (USHORT)rc; }
   return rc;
}

static int tx_mgmt(usb_dev_t *dev, UCHAR *f, USHORT n, int bcast)
{
   return tx_raw(dev, f, n, bcast, 0, 0);
}

/* Control-path health: chip id (0xF0), RCR, TXPAUSE, CR. All zeros = control reads failing. */
static void txchk(usb_dev_t *dev, char *tag)
{
   union { ULONG l; USHORT w[2]; } u;

   tcom(' '); tcom_str(tag); tcom('=');
   u.l = rtw_read32(dev, 0x00F0); tcom_h16(u.w[1]); tcom_h16(u.w[0]); tcom('/');
   u.l = rtw_read32(dev, 0x0608); tcom_h16(u.w[1]); tcom_h16(u.w[0]); tcom('/');
   tcom_h8(rtw_read8(dev, 0x0522));
}

/* Broadcast probe request with a wildcard SSID, 1-11 + 6-54 Mbps rates, DS channel. */
static int tx_probe_req(usb_dev_t *dev, UCHAR ch)
{
   static UCHAR f[64];
   static UCHAR rates[8]  = { 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24 };
   static UCHAR xrates[4] = { 0x30, 0x48, 0x60, 0x6C };
   USHORT i, n = 0;

   for (i = 0; i < 64; i++) f[i] = 0;
   f[0] = 0x40;                                   /* probe request              */
   for (i = 0; i < 6; i++) {
      f[4 + i]  = 0xFF;                           /* DA broadcast               */
      f[10 + i] = g_mymac[i];                     /* SA                         */
      f[16 + i] = 0xFF;                           /* BSSID broadcast            */
   }
   n = 24;
   f[n++] = 0;  f[n++] = 0;                       /* SSID: wildcard             */
   f[n++] = 1;  f[n++] = 8;
   for (i = 0; i < 8; i++) f[n++] = rates[i];     /* supported rates            */
   f[n++] = 50; f[n++] = 4;
   for (i = 0; i < 4; i++) f[n++] = xrates[i];    /* extended rates             */
   f[n++] = 3;  f[n++] = 1; f[n++] = ch;          /* DS parameter set           */
   return tx_mgmt(dev, f, n, 1);
}

/* ===== Association (open system auth + association request) ================
 * Frames and descriptors copied from what the Windows driver sent when it joined
 * the same network (USBPcap capture): auth = 30 bytes (algo 0, seq 1), assoc request
 * = capability 0x1631, listen interval 2, SSID, rates, extended rates and a WPA2-PSK
 * RSN IE (CCMP/CCMP/PSK). Directed frames use the same TX descriptor as the probe
 * request with the broadcast bit cleared. */
static UCHAR g_rt8[8]  = { 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24 };
static UCHAR g_rt4[4]  = { 0x30, 0x48, 0x60, 0x6C };
static UCHAR g_rsn[22] = { 0x30, 0x14, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x04, 0x01, 0x00, 0x00, 0x0F,
                           0xAC, 0x04, 0x01, 0x00, 0x00, 0x0F, 0xAC, 0x02, 0x00, 0x00 };

static void mgmt_hdr(UCHAR *f, UCHAR fc, UCHAR *bssid)
{
   USHORT i;

   f[0] = fc;
   for (i = 0; i < 6; i++) {
      f[4 + i]  = bssid[i];                       /* DA = AP    */
      f[10 + i] = g_mymac[i];                     /* SA = us    */
      f[16 + i] = bssid[i];                       /* BSSID      */
   }
}

static int tx_auth(usb_dev_t *dev, UCHAR *bssid)
{
   static UCHAR f[32];
   USHORT i;

   for (i = 0; i < 32; i++) f[i] = 0;
   mgmt_hdr(f, 0xB0, bssid);
   f[26] = 1;                                     /* algorithm 0 (open), sequence 1, status 0 */
   return tx_mgmt(dev, f, 30, 0);
}

static int tx_deauth(usb_dev_t *dev, UCHAR *bssid)
{
   static UCHAR f[32];
   USHORT i;

   for (i = 0; i < 32; i++) f[i] = 0;
   mgmt_hdr(f, 0xC0, bssid);
   f[24] = 3;                                     /* reason 3: leaving */
   return tx_mgmt(dev, f, 26, 0);
}

/* ADDBA response (category 3 Block Ack, action 1): dialog token, status, BA parameter set, timeout. Declined: status 37
 * with the request's parameters echoed. Accepted: status 0; the parameter set keeps the request's policy and TID, clears
 * A-MSDU-in-A-MPDU (bit 0), and sets the buffer size (bits 15:6) to the request's, at most R21_BA_WIN (0 in the request
 * means "any"). Built into f (33 bytes). */
static void addba_decline_build(UCHAR *f)
{
   USHORT i, par = (USHORT)(g_ba_par[0] | (g_ba_par[1] << 8)), win;

   for (i = 0; i < 33; i++) f[i] = 0;
   mgmt_hdr(f, 0xD0, g_jbssid);
   f[24] = 3;                                     /* category: Block Ack   */
   f[25] = 1;                                     /* ADDBA response        */
   f[26] = g_ba_tok;
   if (g_ba_acc) {
      win = (USHORT)(par >> 6);
      if (win == 0 || win > R21_BA_WIN)
         win = R21_BA_WIN;
      par = (USHORT)((par & 0x003E) | (win << 6));
      f[27] = 0;   f[28] = 0;                     /* status: success */
   } else {
      f[27] = 37;  f[28] = 0;                     /* status: request declined */
   }
   f[29] = (UCHAR)(par & 0xFF); f[30] = (UCHAR)(par >> 8);
   f[31] = g_ba_tmo[0]; f[32] = g_ba_tmo[1];
}

/* The normal path: from the NDIS context hook (rt_ndis.c), armed by the receive path when the request arrives. Task
 * time, where the protocol stack's own transmits already run; never blocks: one asynchronous TX slot on the management
 * endpoint, freed by its completion. With no free slot the request stays pending for the next hook run or the tick. */
void rtl8188eu_ba_hook(void)
{
   static UCHAR f[36];
   USHORT slot, i;
   UCHAR *b;

   if (!g_ba_pend || !g_joined || !g_hw_ready)
      return;
   slot = usb_tx_alloc();
   if (slot == 0xFFFF)
      return;
   g_ba_pend = 0;
   addba_decline_build(f);
   b = usb_tx_buf(slot);
   for (i = 0; i < 33; i++)
      b[TXD_LEN + i] = f[i];
   txd_fill(b, 33, 0, 0, 0, g_mgmtrate);
   if (usb_tx_submit(&g_usbdev, TXEP_MGT, slot, (USHORT)(TXD_LEN + 33)) == 0) {
      g_ba_tx++;
      g_ba_fast++;
      g_ba_ms = (USHORT)(rtl8188eu_ms() - g_ba_t0);
   } else {
      g_ba_pend = 1;                              /* the slot is released on failure: try again later */
      g_ba_fail++;
   }
}

/* What the access point's association response granted, from its elements (g_jres): bit 0 HT capabilities, bit 1 HT
 * operation, bit 2 WMM parameter element. 0 when not joined. */
UCHAR rtl8188eu_ht_state(void)
{
   USHORT q;
   UCHAR  r = 0;

   if (!g_joined)
      return 0;
   for (q = 0; (USHORT)(q + 2) <= g_jreslen && (USHORT)(q + 2 + g_jres[q + 1]) <= g_jreslen; q = (USHORT)(q + 2 + g_jres[q + 1])) {
      if (g_jres[q] == 45) r |= 1;
      if (g_jres[q] == 61) r |= 2;
      if (g_jres[q] == 0xDD && g_jres[q + 1] >= 6 && g_jres[q + 2] == 0x00 && g_jres[q + 3] == 0x50 &&
          g_jres[q + 4] == 0xF2 && g_jres[q + 5] == 0x02 && g_jres[q + 6] == 0x01)
         r |= 4;
   }
   return r;
}

/* Fallback (no context hook, or every slot was busy): task time, under the request lock, about once a second
 * (rtl_nic.c), through the join's synchronous management path. */
void rtl8188eu_ba_tick(usb_dev_t *dev)
{
   static UCHAR f[36];

   if (!g_ba_pend)
      return;
   g_ba_pend = 0;
   if (!g_joined)
      return;
   addba_decline_build(f);
   if (tx_mgmt(dev, f, 33, 0) == 0) {
      g_ba_tx++;
      g_ba_ms = (USHORT)(rtl8188eu_ms() - g_ba_t0);
   } else
      g_ba_fail++;
}

/* HT capabilities element (802.11-2016 9.4.2.56) for one stream at 20 MHz:
 *   HT capability information 0x002C: SM power save disabled (bits 3:2 = 3), short GI at 20 MHz (bit 5); no 40 MHz,
 *     no LDPC, no STBC, no Greenfield, maximum A-MSDU 3839 bytes (rx_amsdu handles those)
 *   A-MPDU parameters R21_AMPDU_PARAM: maximum A-MPDU length (bits 1:0, 8 KB << n) and minimum spacing (bits 4:2)
 *   supported MCS set: receive MCS 0-7, transmit MCS set defined and equal to the receive set
 * and the WMM information element (Wi-Fi WMM spec 2.2.1: OUI 00:50:F2, type 2, subtype 0, version 1, QoS info 0, no
 * U-APSD). Access points only use HT rates towards a QoS client, so the two go together. R21_HT 0 leaves both out. */
/* HT40 (R21_HT40): the secondary channel of scan entry k from its HT operation element (61), if it is a 5 GHz network that
 * allows any channel width: 1 = above, 3 = below; 0 = stay at 20 MHz. */
UCHAR g_ht40_sec;

static UCHAR ht40_sec(USHORT k)
{
   USHORT q;
   UCHAR *e = g_net[k].ie;

   if (!R21_HT40 || !g_r21_ht || g_net[k].ch <= 14)
      return 0;
   for (q = 12; (USHORT)(q + 2) <= g_net[k].ielen && (USHORT)(q + 2 + e[q + 1]) <= g_net[k].ielen;
        q = (USHORT)(q + 2 + e[q + 1]))
      if (e[q] == 61 && e[q + 1] >= 2) {
         if ((e[q + 3] & 0x04) && ((e[q + 3] & 0x03) == 1 || (e[q + 3] & 0x03) == 3))
            return (UCHAR)(e[q + 3] & 0x03);
         return 0;
      }
   return 0;                                    /* no HT operation element (or beyond what the scan table kept) */
}

static UCHAR g_htcap[28] = { 45, 26, 0x2C, 0x00, R21_AMPDU_PARAM,
                             0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01, 0, 0, 0,
                             0, 0, 0, 0, 0, 0, 0 };
static UCHAR g_wmmie[9]  = { 0xDD, 7, 0x00, 0x50, 0xF2, 0x02, 0x00, 0x01, 0x00 };
UCHAR        g_r21_ht = R21_HT;

static int tx_assoc(usb_dev_t *dev, UCHAR *bssid, char *ssid, UCHAR slen)
{
   static UCHAR f[160];
   USHORT i, n;

   for (i = 0; i < 160; i++) f[i] = 0;
   mgmt_hdr(f, 0x00, bssid);                      /* association request */
   n = 24;
   f[n++] = (UCHAR)(g_want_open ? 0x21 : 0x31); f[n++] = 0x16;   /* capability: ESS, [privacy], short preamble/slot */
   f[n++] = 2;    f[n++] = 0;                     /* listen interval */
   f[n++] = 0;    f[n++] = slen;                  /* SSID */
   for (i = 0; i < slen; i++) f[n++] = (UCHAR)ssid[i];
   f[n++] = 1;    f[n++] = 8;
   for (i = 0; i < 8; i++) f[n++] = g_rt8[i];     /* supported rates */
   f[n++] = 50;   f[n++] = 4;
   for (i = 0; i < 4; i++) f[n++] = g_rt4[i];     /* extended rates */
   if (!g_want_open)
      for (i = 0; i < 22; i++) f[n++] = g_rsn[i]; /* RSN: CCMP, CCMP, PSK (none for an open network) */
   if (g_r21_ht) {
      for (i = 0; i < 28; i++) f[n++] = g_htcap[i];   /* HT capabilities (element order: after RSN) */
      for (i = 0; i < 9; i++)  f[n++] = g_wmmie[i];   /* WMM information (vendor specific: last)  */
   }
   g_jreqlen = (USHORT)(n - 28);                  /* what the supplicant reads back as request IEs */
   for (i = 0; i < g_jreqlen; i++) g_jreq[i] = f[28 + i];
   return tx_mgmt(dev, f, n, 0);
}

/* The network to join: whatever SSID the supplicant / Wireless LAN Monitor asked for (OID SSID). */
static UCHAR g_want_ssid[33];
static UCHAR g_want_len;

void rtl8188eu_set_want_ssid(UCHAR FAR *s, UCHAR len)
{
   USHORT i;

   if (len > 32)
      len = 32;
   for (i = 0; i < len; i++)
      g_want_ssid[i] = s[i];
   g_want_ssid[len] = 0;
   g_want_len = len;
}

static int ssid_match(net_t *nt)
{
   USHORT i;

   if (!g_want_len || nt->len != g_want_len)
      return 0;
   for (i = 0; i < g_want_len; i++)
      if ((UCHAR)nt->ssid[i] != g_want_ssid[i])
         return 0;
   return 1;
}

/* ===== Join / leave / EAPOL, driven by the GenMAC facade (rtl_nic.c) ============
 * Joins the wanted SSID (rtl8188eu_set_want_ssid), picking the strongest-heard
 * BSS from the last scan (or exactly want_bssid when the supplicant named one). */
static void keys_reset(usb_dev_t *dev, UCHAR secure);

/* Band preference. A dual-band router often uses one SSID on both bands, and the supplicant joins by SSID, so the choice of
 * access point is ours. 5 GHz reaches 15-20 dB less far than 2.4 GHz from the same router, so a plain "strongest wins" never
 * picks it: with g_prefer5 (PREFER_5GHZ, debug "p5 N") a 5 GHz access point of the SSID whose signal is at least -65 dBm
 * wins over any 2.4 GHz one, and one between -75 and -65 dBm gets a 10 dB bonus. A 5 GHz join that fails switches the
 * preference off (g_fail5) for the next attempt, so a network that cannot be joined on 5 GHz still comes up on 2.4 GHz. */
UCHAR g_prefer5 = PREFER_5GHZ;
static UCHAR g_fail5;

int rtl8188eu_join(usb_dev_t *dev, UCHAR *want_bssid)
{
   UCHAR  ep = find_bulk_in_ep(dev);
   USHORT k, best = 0xFFFF, bestcnt = 0, att, r, i;
   int    bestr = -128, bestsc = -1000, sc, rv;

   g_joined = 0;
   g_open = 0;
   g_eqh = g_eqt = g_eqn = 0;
   for (k = 0; k < 17; k++)                         /* fresh association: forget the duplicate-filter history */
      g_sc[k] = 0xFFFF;
   g_dg_tries++;
   g_ev_n = 0;
   g_ev_t0 = rtl8188eu_ms();
   g_dg_nnet = g_nnet;
   g_dg_wantlen = g_want_len;
   g_dg_bssf = (USHORT)(want_bssid ? 1 : 0);
   for (k = 0; k < g_nnet; k++) {
      if (!ssid_match(&g_net[k]))
         continue;
      if (g_want_open && g_net[k].sec != 0)       /* an open join only takes an access point without encryption */
         continue;
      if (want_bssid) {
         UCHAR same = 1;
         for (i = 0; i < 6; i++)
            if (g_net[k].bssid[i] != want_bssid[i]) { same = 0; break; }
         if (!same)
            continue;
      }
      /* strongest access point wins (unknown level counts as weak); 5 GHz gets a bonus when preferred */
      rv = g_net[k].rssi ? (int)g_net[k].rssi : -120;
      sc = rv;
      if (g_prefer5 && !g_fail5 && g_net[k].ch > 14 && rv >= -75)
         sc += (rv >= -65) ? 100 : 10;
      if (best == 0xFFFF || sc > bestsc) {
         best = k;
         bestr = rv;
         bestsc = sc;
      }
   }
   tcom_always(10); tcom_always('J');            /* kept in release: join attempt */
   tcom(10); tcom_str("JOIN ");
   if (best == 0xFFFF) {
      tcom_str("no BSS with the wanted SSID in the scan table"); tcom(10);
      g_dg_reason = 1;
      return -1;
   }
   g_dg_ch = g_net[best].ch;
   g_dg_rssi = (USHORT)(-bestr);
   for (i = 0; i < 6; i++) g_target[i] = g_net[best].bssid[i];
   tcom_mac(g_target); tcom_str(" ch"); tcom_dec(g_net[best].ch);

   rtl8188eu_tx_prepare(dev);
   g_ht40_sec = ht40_sec(best);
   g_htcap[2] = (UCHAR)(g_ht40_sec ? 0x6E : 0x2C);    /* HT capabilities info: + 40 MHz, + short GI at 40 MHz */
   rtl8821_set_channel(dev, g_net[best].ch);
   g_curch = g_net[best].ch;
   rtl8821_iqk(dev, g_net[best].ch);                  /* firmware IQ calibration on the access point's channel */
   g_ba_pend = 0;                                     /* a Block Ack request from an earlier join is void */
   g_ro_on = 0;                                       /* and so are its agreements (reorder buffer first) */
   g_ba_on = 0;
   ro_map();                                          /* the reorder buffer's selector, before the first ADDBA
                                                       * request (it comes with the association) */
#if RUN_TXPOWER
   rtl8188eu_set_txpower(dev, g_net[best].ch);        /* per-rate power for this channel */
#endif
   usb_mdelay(40);
   g_rx_deauth = 0; g_auth_st = 0xFFFF; g_assoc_st = 0xFFFF; g_aid = 0;
   rtw_write32(dev, REG_RCR, RX_RCR | 0x1000UL);   /* ACF: let the AP's ACKs of our frames through (diagnostics) */
   rtw_write16(dev, 0x06A2, 0xFFFF);              /* control subtypes too (REG_RXFLTMAP1): the join counts the ACKs */

   for (att = 1; att <= 3 && g_assoc_st != 0; att++) {
      g_acc_reset = 1;
      for (r = 0; r < 2; r++)
         if (rx_read(dev, ep, 60) == 0)
            break;
      g_rx_auth = 0; g_rx_assoc = 0; g_auth_st = 0xFFFF; g_assoc_st = 0xFFFF;
      ev(1);
      tx_auth(dev, g_target);
      ev(3);
      for (r = 0; r < 40 && !g_rx_auth; r++)
         rx_read(dev, ep, 20);                       /* short steps: the association request follows the auth reply quickly */
      if (g_rx_auth && g_auth_st == 0) {
         ev(2);
         tx_assoc(dev, g_target, g_net[best].ssid, g_net[best].len);
         ev(3);
         for (r = 0; r < 40 && !g_rx_assoc; r++)
            rx_read(dev, ep, 20);
      }
      tcom_str(" a"); tcom_dec(att); tcom('=');
      if (g_auth_st == 0xFFFF) tcom_str("-"); else tcom_dec(g_auth_st);
      tcom('/');
      if (g_assoc_st == 0xFFFF) tcom_str("-"); else tcom_dec(g_assoc_st);
   }
   rtw_write32(dev, REG_RCR, RX_RCR);               /* control frames off again */
   g_dg_auth = g_auth_st;
   g_dg_assoc = g_assoc_st;
   if (g_assoc_st != 0) {
      if (g_net[best].ch > 14)
         g_fail5 = 1;                                    /* 5 GHz did not work: the next attempt falls back to 2.4 GHz */
      tcom_str(" FAILED"); tcom(10);
      if (g_auth_st == 0xFFFF)       g_dg_reason = 2;      /* the AP never answered the authentication */
      else if (g_auth_st != 0)       g_dg_reason = 3;      /* the AP refused the authentication */
      else if (g_assoc_st == 0xFFFF) g_dg_reason = 4;      /* never answered the association request */
      else                           g_dg_reason = 5;      /* refused the association (status in JASSOC) */
      return -1;
   }
   for (i = 0; i < 6; i++)
      rtw_write8(dev, (USHORT)(0x0618 + i), g_target[i]);         /* BSSID register: the MAC drops other networks' frames */
   rtw_write32(dev, REG_RCR, RX_RCR_LINKED);
   rtw_write16(dev, 0x06A2, R21_CTLMAP_LINKED);   /* joined: no control frames to the host (see rt_usb.h) */
   g_dg_reason = 0;
   g_fail5 = 0;
   for (i = 0; i < 6; i++) g_jbssid[i] = g_target[i];
   for (i = 0; i < 33; i++) g_jssid[i] = (UCHAR)g_net[best].ssid[i];
   g_jslen   = g_net[best].len;
   g_jch     = g_net[best].ch;
   g_jaidv   = g_aid;
   g_jstatus = 0;
   g_joined  = 1;
   g_open = g_want_open;
   keys_reset(dev, (UCHAR)(g_open ? 0 : 1));      /* empty CAM, security on (no keys yet) - off for an open network */
   if (g_ht40_sec)
      rtl8821_set_channel40(dev, g_net[best].ch, g_ht40_sec);   /* associated with 40 MHz offered: widen the PHY now */
   if (g_ba_pend)
      ndis_kick();                                /* an ADDBA request that came with the association response: answer it
                                                   * now, not after the 4-way handshake (it may hold the EAPOL frames) */
   tcom_str(" OK aid="); tcom_dec(g_aid); tcom(10);
   return 0;
}

/* Debug "pr N L": send N directed probe requests (L padding bytes) to the BSS of the scan table that matches the wanted SSID
 * and count the probe responses addressed to us. Tests whether our transmissions reach the AP, independent of auth state. */
static USHORT g_pr_sent, g_pr_got;
void rtl8188eu_dbg_probe(USHORT count, USHORT pad)
{
   static UCHAR f[200];
   USHORT k, i, n, best = 0xFFFF, base;
   int    bestr = -1000, rv;

   for (k = 0; k < g_nnet; k++) {
      if (!ssid_match(&g_net[k]))
         continue;
      rv = g_net[k].rssi ? (int)g_net[k].rssi : -120;
      if (best == 0xFFFF || rv > bestr) {
         best = k;
         bestr = rv;
      }
   }
   g_pr_sent = 0; g_pr_got = 0;
   if (best == 0xFFFF || pad > 150)
      return;
   for (i = 0; i < 6; i++) g_target[i] = g_net[best].bssid[i];
   rtl8188eu_tx_prepare(&g_usbdev);
   rtl8821_set_channel(&g_usbdev, g_net[best].ch);
   g_curch = g_net[best].ch;
   usb_mdelay(40);
   base = g_prme;
   for (k = 0; k < count; k++) {
      for (i = 0; i < 200; i++) f[i] = 0;
      f[0] = 0x40;
      for (i = 0; i < 6; i++) {
         f[4 + i]  = g_target[i];                  /* DA = the AP */
         f[10 + i] = g_mymac[i];
         f[16 + i] = g_target[i];
      }
      n = 24;
      f[n++] = 0;  f[n++] = 0;                     /* wildcard SSID */
      f[n++] = 1;  f[n++] = 4;
      f[n++] = 0x82; f[n++] = 0x84; f[n++] = 0x8B; f[n++] = 0x96;
      if (pad) {
         f[n++] = 221; f[n++] = (UCHAR)pad;        /* vendor IE as padding to reach the wanted frame length */
         n = (USHORT)(n + pad);
      }
      if (tx_mgmt(&g_usbdev, f, n, 0) == 0)
         g_pr_sent++;
      usb_mdelay(60);
   }
   usb_mdelay(100);
   g_pr_got = (USHORT)(g_prme - base);
}

/* Note a failure that happens outside join (the OID layer refused the request). */
void rtl8188eu_diag_set(USHORT reason, USHORT a, USHORT b)
{
   g_dg_reason = reason;
   g_dg_auth = a;
   g_dg_assoc = b;
}

/* Diagnostic value number i (see the names in rtl_dhcp.c); 0xFFFF past the end. */
extern USHORT g_kadd_p, g_kadd_g, g_krem, g_kdup;   /* key install counters (below) */
static USHORT g_pn[3];                            /* TX packet number: PN1:PN0, PN3:PN2, PN5:PN4 (declared again with its users) */

USHORT rtl8188eu_diag(USHORT i)
{
   if (i == 0)  return g_dg_reason;
   if (i == 1)  return g_dg_auth;
   if (i == 2)  return g_dg_assoc;
   if (i == 3)  return g_dg_ch;
   if (i == 4)  return g_dg_rssi;
   if (i == 5)  return g_dg_nnet;
   if (i == 6)  return g_dg_tries;
   if (i == 7)  return g_dg_wantlen;
   if (i == 8)  return g_dg_bssf;
   if (i == 9)  return g_nfrm;
   if (i == 10) return g_ncrc;
   if (i == 11) return g_ndesync;
   if (i == 12) return g_rx_errtot;
   if (i == 13) return g_dg_txok;
   if (i == 14) return g_dg_txfail;
   if (i == 15) return g_dg_txlast;
   if (i == 16) return g_tx_err;
   if (i == 17) return g_dg_feeds;
   if (i == 18) return g_dg_maxn;
   if (i == 19) return g_dg_full;
   if (i == 20) return g_dg_dsev;
   if (i == 21) return g_dg_multi;
   if (i == 22) return g_dg_pad8;
   if (i == 23) return g_dg_dsn;
   if (i >= 24 && i <= 29) return usb_ep_info((USHORT)(i - 24));
   if (i == 30) return g_dg_tome;
   if (i >= 31 && i <= 34) return usb_ep_info((USHORT)(i - 31 + 6));
   if (i >= 35 && i <= 39) return rtl8188eu_iqk_info((USHORT)(i - 35));
   if (i >= 46 && i <= 54) return usb_ep_info((USHORT)(i - 46 + 10));
   if (i == 40) return g_dg_ack;
   if (i == 41) return g_dg_ctl;
   if (i == 42) return g_dg_tmn;
   if (i == 43) return g_ev_n;
   if (i == 44) return g_pr_sent;
   if (i == 45) return g_pr_got;
   if (i == 55) return g_nd;
   if (i == 56) return g_np;
   if (i == 57) return g_nsw;
   if (i == 58) return g_ndrop;
   if (i == 59) return g_ntx_call;
   if (i == 60) return g_ntx_ok;
   if (i == 61) return g_ntx_nokey;
   if (i == 62) return g_ntx_noslot;
   if (i == 63) return g_ptk_ok;
   if (i == 64) return g_gtk_ok;
   if (i == 65) return g_joined;
   if (i == 66) return g_ndup;
   if (i == 67) return g_dqn;
   if (i == 68) return g_ind_drop_busy;
   if (i == 69) return g_ind_drop_off;
   if (i == 70) return (USHORT)(g_txlat_avg8 >> 3);
   if (i == 71) return g_txlat_max;
   if (i == 72) return g_txlat_n;
   if (i == 73) return g_ntx_arp;
   if (i == 74) return g_ntx_tcp;
   if (i == 75) return g_ntx_ack;
   if (i == 76) return g_ntx_udp;
   if (i == 77) return g_ntx_icmp;
   if (i == 78) return g_ntx_other;
   if (i == 79) return g_xr_n;
   if (i == 80) return g_xr_retry;
   if (i == 81) return g_xr_retry_max;
   if (i == 82) return (USHORT)(g_xr_q8 >> 3);
   if (i == 83) return g_xr_q_max;
   if (i == 84) return g_xr_rate;
   if (i == 85) return g_xr_over;
   if (i == 86) return g_xr_big;
   if (i >= 87 && i <= 92) return g_rx_cls[i - 87];
   if (i == 93) return g_dev_rng;
   if (i == 94) return g_dev_n;
   if (i == 95) return (USHORT)(g_xr_rt8 >> 3);
   if (i == 96) return g_xr_rt_max;
   if (i == 97) return g_icmp_n;
   if (i == 98) return (USHORT)(g_icmp_avg8 >> 3);
   if (i == 99) return g_icmp_max;
   if (i == 100) return g_rc_n;
   if (i == 101) return (USHORT)(g_rc_avg8 >> 3);
   if (i == 102) return g_rc_max;
   if (i == 103) return g_rc_slow;
   if (i == 104) return g_if_on;
   if (i == 105) return g_if_off;
   if (i == 106) return g_rel_n;
   if (i == 107) return (USHORT)(g_rel_avg8 >> 3);
   if (i == 108) return g_rel_max;
   if (i == 109) return g_rc_wait;
   if (i == 110) return g_rc_succ;
   if (i == 111) return g_rc_other;
   if (i == 112) return g_use_hook;
   if (i == 113) return g_hk_run;
   if (i == 114) return g_hk_maxq;
   if (i == 115) return g_hk_arm_fail;
   if (i >= 116 && i <= 120) return g_rxgap[i - 116];
   if (i >= 121 && i <= 123) return ndis_diag((USHORT)(i - 121));
   if (i == 127) return g_kadd_p;
   if (i == 128) return g_kadd_g;
   if (i == 129) return g_krem;
   if (i == 130) return g_kdup;
   if (i == 131) return g_pn[0];
   if (i == 132) return g_pn[1];
   if (i == 139) return usb_ep_info(22);
   if (i == 133) return g_dc_n;
   if (i == 134) return g_dc_r1;
   if (i == 135) return g_dc_sub1;
   if (i == 136) return g_dc_sec1;
   if (i == 137) return g_dc_rl;
   if (i == 138) return g_dc_secl;
   if (i == 124) return usb_ep_info(20);
   if (i == 125) return usb_ep_info(21);
   if (i == 126) return ndis_diag(3);
   if (i >= 140 && i <= 152) return ndis_diag((USHORT)(i - 140 + 4));   /* RCV0-3 RCC0-3 RCLAST RCLEN RCET RCIPP RCDST */
   if (i == 153) return g_ntx_stuck;
   if (i == 154) return g_tx_unstick;
   if (i == 155) return g_mac_late;
   if (i == 156) return g_open;
   return 0xFFFF;
}

/* A chip register read for the diagnostics (n 0..11; half 1 = high 16 bits, 0 = low 16 bits). */
USHORT rtl8188eu_diag_reg(USHORT n, USHORT half)
{
   static USHORT regs[22] = { 0x00F0, 0x0100, 0x0608, 0x0610, 0x0614, 0x0618, 0x0522, 0x0210, 0x0420, 0x010C, 0x0800, 0x0E08,
                              0x0C80, 0x0C94, 0x0C4C, 0x0C14, 0x0CA0, 0x0C50, 0x0E00, 0x0E04, 0x086C, 0x0E10 };
   static union { ULONG l; USHORT w[2]; } u;

   if (!g_hw_ready || n >= 22)
      return 0xFFFF;
   if (half)
      u.l = rtw_read32(&g_usbdev, regs[n]);
   return u.w[half ? 1 : 0];
}

/* Event log entry n: which 0 = kind, 1 = time (ms since the join started). */
USHORT rtl8188eu_diag_ev(USHORT n, USHORT which)
{
   return which == 1 ? g_ev_t[n] : (which == 2 ? (USHORT)g_ev_i[n] : (USHORT)g_ev_k[n]);
}

/* First frames addressed to us: n 0..2, i 0..7 (subtype byte, source MAC, length low byte). */
UCHAR rtl8188eu_diag_tm(USHORT n, USHORT i)
{
   return g_dg_tm[n * 8 + i];
}

/* Captured desync context: k 0..1, i 0..35 = bytes (12 before the bad spot + 24 after); 36..39 = prevpl, prevtot, off, accn. */
USHORT rtl8188eu_diag_ctx(USHORT k, USHORT i)
{
   if (i < 36)
      return g_dg_ctx[k * 36 + i];
   return g_dg_inf[k * 4 + (i - 36)];
}

void rtl8188eu_leave(usb_dev_t *dev)
{
   if (!g_joined)
      return;
   tx_deauth(dev, g_jbssid);
   usb_mdelay(20);
   tx_deauth(dev, g_jbssid);
   g_joined = 0;
   g_open = 0;
   rtw_write32(dev, REG_RCR, RX_RCR);                     /* scan filter again: every network */
   rtw_write16(dev, 0x06A2, 0xFFFF);                      /* and every control subtype, as before the join */
   g_eqh = g_eqt = g_eqn = 0;
   g_dqh = g_dqt = g_dqn = 0;
   keys_reset(dev, 0);
   tcom_always('L'); tcom_always(10);              /* kept in release: leave */
   tcom_str("LEAVE"); tcom(10);
}

/* One short read of the bulk-IN stream while joined: collects EAPOL frames, notices a
 * deauthentication from the AP. Returns the number of EAPOL frames waiting. */
/* ===== LED ===================================================================
 * Register 0x4E drives the LED in software mode: 0x20 = on, 0x28 = off (verified on the
 * dongle; the Windows driver toggles the same two values). There is no timer thread, so the
 * state machine is stepped from the GenMAC request path (monitor ~1/s, supplicant much more
 * often) under the request lock; a transfer here is a normal register write.
 * Searching: 500 ms on / 500 ms off. Joined: steady on, flickering off for 60 ms after data. */
static UCHAR  g_led_on = 2;                      /* 0 off, 1 on, 2 not written yet */
static ULONG  g_led_next;
static ULONG FAR *g_led_msp;                     /* -> GINFOSEG.msecs (ms since boot) */

static ULONG led_now(void)
{
   static PVOID pv;                              /* static: address passed to DevHelp (SS != DS) */
   union { PVOID p; USHORT w[2]; } u;

   if (!g_led_msp) {
      if (rt_dh_getdosvar(DOSVAR_SYSINFOSEG, 0, (PPVOID)&pv))
         return 0;
      u.p = pv;
      u.w[0] = 4;                                /* offset of msecs in the global info segment  */
      u.w[1] = *(USHORT FAR *)pv;                /* GetDOSVar returns a pointer to the selector */
      g_led_msp = (ULONG FAR *)u.p;
   }
   return *g_led_msp;
}

ULONG rtl8188eu_ms(void)                         /* ms since boot (0 if the clock is unavailable) */
{
   return led_now();
}

/* 8821AU, USB (non-minicard) board: the LED hangs on GPIO8, driven through REG_GPIO_PIN_CTRL_2 (0x60) with the LEDCFG2 (0x4E)
 * hardware modes switched off: 0x4E keeps only its top two bits, 0x60 bit16 = output enable, bit24 = 0, bit8 = level
 * (0 = LED on, 1 = off). Same sequence as SwLedOn_8821AU / SwLedOff_8821AU in the Linux driver. */
static void led_set(usb_dev_t *dev, UCHAR on)
{
   ULONG g;

   if (g_led_on == on)
      return;
   g_led_on = on;
   if (on)
      rtw_write8(dev, 0x004E, (UCHAR)(rtw_read8(dev, 0x004E) & 0xC0));
   g = rtw_read32(dev, 0x0060);
   g |= 0x00010000UL;
   g &= ~0x01000000UL;
   if (on)
      g &= ~0x00000100UL;
   else
      g |= 0x00000100UL;
   rtw_write32(dev, 0x0060, g);
}

static UCHAR g_led_dead;                         /* set at shutdown: the LED stays off */

void rtl8188eu_led_off(usb_dev_t *dev)
{
   g_led_dead = 1;
   led_set(dev, 0);
}

void rtl8188eu_led_tick(usb_dev_t *dev)
{
#if RUN_LED
   ULONG now = led_now();
   int   due;

   if (!now || g_led_dead)
      return;
   due = ((long)(now - g_led_next) >= 0L);
   if (!g_joined) {                              /* searching: slow blink */
      g_led_act = 0;
      if (due || g_led_on == 2) {
         led_set(dev, (UCHAR)(g_led_on == 1 ? 0 : 1));
         g_led_next = now + 500UL;
      }
      return;
   }
   if (g_led_on != 1 && (g_led_on == 2 || due)) { /* joined: steady on */
      led_set(dev, 1);
      g_led_next = now + 150UL;
      return;
   }
   if (g_led_act && due) {                       /* traffic: short flicker */
      g_led_act = 0;
      led_set(dev, 0);
      g_led_next = now + 60UL;
   }
#endif
}

USHORT rtl8188eu_poll(usb_dev_t *dev, USHORT tmo_ms)
{
   if (!g_joined)
      return 0;
   if (g_rx_deauth) {
      g_joined = 0;
      tcom_str("[deauth by AP reason+1="); tcom_dec(g_rx_deauth); tcom(']');
      g_rx_deauth = 0;
   }
   return g_eqn;
}

/* Pop the oldest received EAPOL frame (Ethernet format) into the caller's buffer. */
USHORT rtl8188eu_eapol_get(UCHAR FAR *out, USHORT room)
{
   USHORT n, i;

   if (!g_eqn)
      return 0;
   n = g_eqlen[g_eqh];
   if (n <= room)
      for (i = 0; i < n; i++)
         out[i] = g_eq[g_eqh][i];
   else
      n = 0;
   g_eqh = (USHORT)((g_eqh + 1) % EQN);
   rt_atomic_dec(&g_eqn);
   return n;
}

/* Send an Ethernet-format EAPOL frame to the AP as an unencrypted 802.11 data frame. */
/* ===== Keys (chip CAM) ===========================================================
 * CAM entry layout and register protocol from the stock driver (write_cam): six
 * 32-bit words per entry {ctrl|mac0,mac1 / mac2..5 / key[0..15]}, written highest
 * word first through CAMWRITE (0x674) + CAMCMD (0x670, bit31 poll | bit16 write | addr).
 * Pairwise key = entry 4 (station mode) with the AP's address; group keys sit in the
 * default-key entries 0..3 indexed by key id. ctrl = valid(bit15) | algo(AES=4)<<2 | keyid.
 * SECCFG 0xCC = TX encrypt + RX decrypt, unicast looked up by address, broadcast by
 * default key (what the stock driver uses for 802.1X/WPA). */
static USHORT g_pn[3];                            /* TX packet number: PN1:PN0, PN3:PN2, PN5:PN4 */
static UCHAR  g_zero16[16], g_nomac[6];

static void cam_write(usb_dev_t *dev, UCHAR entry, USHORT ctrl, UCHAR *mac, UCHAR *key)
{
   union { ULONG l; UCHAR b[4]; } v;
   union { ULONG l; USHORT w[2]; } c;
   int    j;
   USHORT i, k;

   for (j = 5; j >= 0; j--) {
      if (j == 0) {
         v.b[0] = (UCHAR)(ctrl & 0xFF); v.b[1] = (UCHAR)(ctrl >> 8);
         v.b[2] = mac[0];               v.b[3] = mac[1];
      } else if (j == 1) {
         for (k = 0; k < 4; k++) v.b[k] = mac[2 + k];
      } else {
         i = (USHORT)((j - 2) * 4);
         for (k = 0; k < 4; k++) v.b[k] = key[i + k];
      }
      rtw_write32(dev, 0x0674, v.l);
      c.w[0] = (USHORT)(((USHORT)entry << 3) + (USHORT)j);
      c.w[1] = 0x8001;                            /* poll | write */
      rtw_write32(dev, 0x0670, c.l);
   }
}

/* The packet number belongs to the TX queue lock (see rtl8188eu_ndis_tx_slot): TransmitChain may be using it on another CPU. */
static void pn_reset(void)
{
   USHORT fl = usb_txq_lock();

   g_pn[0] = 1; g_pn[1] = g_pn[2] = 0;
   if (fl != 0xFFFF)
      usb_txq_unlock(fl);
}

static void keys_reset(usb_dev_t *dev, UCHAR secure)
{
   rtw_write32(dev, 0x0670, 0xC0000000UL);        /* invalidate the whole CAM */
   rtw_write8(dev, 0x0680, (UCHAR)(secure ? 0xCC : 0x00));
   g_ptk_ok = g_gtk_ok = 0;
   pn_reset();
}

/* The dongle went away (or is being re-initialised): forget the link and everything bound to the
 * old radio state. Runs in USBD's callback context: assignments only, nothing may block. */
void rtl8188eu_on_detach(void)
{
   g_joined = 0;
   g_open = 0;
   g_ptk_ok = g_gtk_ok = 0;
   g_eqh = g_eqt = g_eqn = 0;
   g_dqh = g_dqt = g_dqn = 0;
   g_acc_reset = 1;
   g_nnet = 0;
   g_rx_deauth = 0;
   g_led_on = 2;                                /* LED state unknown: rewritten after the next init */
}

int rtl8188eu_has_ptk(void)
{
   return g_joined && g_ptk_ok;
}

/* Key installs, for the diagnostics: pairwise adds, group adds, removes, and pairwise adds of the key already in use. */
USHORT g_kadd_p, g_kadd_g, g_krem, g_kdup;
static UCHAR g_ptk_last[16];

int rtl8188eu_key_add(usb_dev_t *dev, UCHAR idx, UCHAR pairwise, UCHAR *key)
{
   if (!g_joined)
      return -1;
   if (pairwise) {
      USHORT q, same = 1;

      g_kadd_p++;
      for (q = 0; q < 16; q++)
         if (g_ptk_last[q] != key[q]) { same = 0; break; }
      if (g_ptk_ok && same) {
         /* The supplicant installs the key it already installed (an access point that repeats message 3 of the
          * handshake). Writing it again would restart our packet number at 1, and the access point - whose replay
          * counter for this key is already higher - would drop every frame until the numbers caught up (the link
          * "stalls": ping gets no answer although our frames are acknowledged). Keep the key and the numbering. */
         g_kdup++;
         tcom_str("[key P dup]");
         return 0;
      }
      cam_write(dev, 4, (USHORT)(0x8000 | (4 << 2)), g_jbssid, key);
      pn_reset();                                  /* new key: numbering starts again, before the key is used */
      for (q = 0; q < 16; q++) g_ptk_last[q] = key[q];
      g_ptk_ok = 1;
   } else {
      g_kadd_g++;
      idx = (UCHAR)(idx & 3);
      cam_write(dev, idx, (USHORT)(0x8000 | (4 << 2) | idx), g_nomac, key);
      g_gtk_ok = 1;
   }
   rtw_write8(dev, 0x0680, 0xCC);
   tcom_str("[key "); tcom(pairwise ? 'P' : 'G'); tcom_dec(idx); tcom(']');
   return 0;
}

void rtl8188eu_key_remove(usb_dev_t *dev, UCHAR idx, UCHAR pairwise)
{
   g_krem++;
   if (pairwise) {
      cam_write(dev, 4, 0, g_nomac, g_zero16);
      g_ptk_ok = 0;
   } else {
      cam_write(dev, (UCHAR)(idx & 3), 0, g_nomac, g_zero16);
   }
   tcom_str("[key- "); tcom(pairwise ? 'P' : 'G'); tcom_dec(idx); tcom(']');
}

/* ===== Ethernet frame -> 802.11 data frame to the AP ==============================
 * ToDS: A1 = BSSID, A2 = us, A3 = destination. With the pairwise key installed the frame
 * is sent protected: CCMP header (PN, key id 0) after the 802.11 header, hardware adds
 * the MIC and encrypts. Without a key (first handshake frames) it goes out plain on the
 * proven management queue. */
static UCHAR g_ethtx[640];

static UCHAR g_eapol_plain;                       /* set by rtl8188eu_eapol_tx: send this frame unprotected */

int rtl8188eu_eth_tx(usb_dev_t *dev, UCHAR FAR *eth, USHORT len)
{
   static UCHAR f[760];
   static UCHAR llc[6] = { 0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00 };
   USHORT i, n;
   int    enc = g_ptk_ok && !g_eapol_plain;

   g_eapol_plain = 0;
   if (!g_joined || len < 15 || len > sizeof(g_ethtx))
      return -1;
   for (i = 0; i < len; i++)
      g_ethtx[i] = eth[i];
   if (enc) {
      /* Protected: the NDIS data path, so this frame's packet number is taken in the same locked step as its
       * submission and cannot overtake (or be overtaken by) a TransmitChain frame on another CPU. Waits for the
       * slot like the "txa" path so the handshake keeps its old pacing. */
      USHORT w;
      int    rc = rtl8188eu_ndis_tx(g_ethtx, len);

      for (w = 0; w < 100 && g_tx_busy; w++)
         usb_mdelay(1);
      if (rc == 0) g_dg_txok++;
      else         { g_dg_txfail++; g_dg_txlast = (USHORT)rc; }
      return rc;
   }
   for (i = 0; i < 40; i++) f[i] = 0;
   f[0] = 0x08;                                    /* data frame            */
   f[1] = 0x01;                                    /* ToDS                  */
   for (i = 0; i < 6; i++) {
      f[4 + i]  = g_jbssid[i];                     /* A1 = BSSID (AP)       */
      f[10 + i] = g_mymac[i];                      /* A2 = us               */
      f[16 + i] = g_ethtx[i];                      /* A3 = destination      */
   }
   n = 24;
   for (i = 0; i < 6; i++) f[n++] = llc[i];
   f[n++] = g_ethtx[12]; f[n++] = g_ethtx[13];     /* ethertype             */
   for (i = 14; i < len; i++) f[n++] = g_ethtx[i];
   return tx_raw(dev, f, n, 0, 0, 0);              /* plain: the proven management queue, as before */
}

/* NDIS transmit path: an Ethernet frame from the protocol stack -> encrypted 802.11 data
 * frame in a TX slot, submitted asynchronously (never blocks: TransmitChain may be called
 * from the protocol's receive-indication context). Returns 0 queued, -1 dropped (no
 * connection/keys yet or bad size), -2 no free slot. */
/* ===== Rate adaptation =========================================================
 * Chosen from the smoothed signal strength of the joined access point, with 3 dB of
 * hysteresis. The ladder is capped at 36 Mbit/s: measured on this dongle, 48 and 54 Mbit/s
 * were the worst rates at every distance tried (sending 30-100 KB/s versus 300 KB/s at
 * 18-36 Mbit/s), so they are never used. Steps (hardware rate codes) and the minimum
 * signal needed for each: 36M -55 dBm, 24M -65, 18M -72, 12M -77, 6M -82, CCK 11M -86,
 * CCK 1M below. ARP, DHCP and handshake frames always use 1 Mbit/s (choose_rate). */
UCHAR g_txrate_auto = 1;                          /* 1 = adapt; 'rate N' on the debug channel pins a rate */
static UCHAR       g_ra_rate[7] = { 9, 8, 7, 6, 4, 3, 0 };
static signed char g_ra_thr[6]  = { -55, -65, -72, -77, -82, -86 };
static UCHAR       g_ra_idx = 1;                  /* current step (starts at 24M)   */
static USHORT      g_ra_cnt;

static UCHAR adapt_rate(void)
{
   signed char r;
   UCHAR       t;

   if (!g_txrate_auto)
      return g_txrate;
   if ((g_ra_cnt++ & 31) == 0) {                  /* re-evaluate every 32 frames    */
      r = rtl8188eu_rssi_of(g_jbssid);
      if (r != 0) {
         for (t = 0; t < 6; t++)                  /* fastest step whose threshold the signal meets */
            if (r >= g_ra_thr[t])
               break;
         if (t < g_ra_idx) {                      /* faster: needs 3 dB of margin   */
            if (r >= (signed char)(g_ra_thr[t] + 3))
               g_ra_idx = t;
         } else if (t > g_ra_idx) {               /* slower: only once clearly below */
            if (r < (signed char)(g_ra_thr[g_ra_idx] - 3))
               g_ra_idx = t;
         }
      }
   }
   return g_ra_rate[g_ra_idx];
}

/* ARP, EAPOL and DHCP go out at 1 Mbit/s (robust, as the stock driver does); other data at g_txrate. */
static UCHAR choose_rate(UCHAR *eth, USHORT len)
{
   if (eth[12] == 0x08 && eth[13] == 0x06) return g_ctlrate;                      /* ARP  */
   if (eth[12] == 0x88 && eth[13] == 0x8E) return g_ctlrate;                      /* EAPOL */
   if (len > 38 && eth[12] == 0x08 && eth[13] == 0x00 && eth[23] == 17 &&
       ((eth[34] == 0 && (eth[35] == 67 || eth[35] == 68)) ||
        (eth[36] == 0 && (eth[37] == 67 || eth[37] == 68))))
      return g_ctlrate;                                                            /* DHCP */
   return adapt_rate();
}

int rtl8188eu_tx_ready(void)
{
   return g_joined && (g_ptk_ok || g_open);
}

/* The transmit path is stuck when a frame queued to the dongle has not completed for TX_STUCK_MS: the dongle has
 * stopped taking frames, and every free slot will end up queued behind that one. A sender must then drop its frame at
 * once. Waiting for a slot (rtl8188eu_ndis_slot), or answering "out of resource" so the protocol retries, would keep
 * the protocol stack busy-looping in TransmitChain for as long as the link stays dead, which freezes the machine. */
#define TX_STUCK_MS    1000
#define TX_UNSTICK_MS  2000

int rtl8188eu_tx_stuck(void)
{
   return usb_tx_oldest_ms() >= TX_STUCK_MS;
}

/* Called at task time from the GenMAC request path (the supplicant and the monitor poll it about once a second). */
void rtl8188eu_tx_watchdog(usb_dev_t *dev)
{
   if (usb_tx_unstick(dev, TX_UNSTICK_MS)) {
      tcom_always('^');                            /* kept in release: stuck transmit requests cancelled */
   }
}

/* A free TX slot for an outgoing NDIS frame. All slots in flight: a slot frees within ~3 ms, so wait for it here
 * instead of making the protocol retry in a tight loop. 0xFFFF = none. */
USHORT rtl8188eu_ndis_slot(void)
{
   return rtl8188eu_ndis_slot_wait(1);
}

/* wait = 0: no wait. For TransmitChain (R21_TX_WAIT 0): the wait spins at ring 0, where OS/2 does not preempt, and during
 * uploads it held up the receive path (and with it the TCP ACKs) by up to 0.5 s; answering "out of resource" at once
 * lets the protocol retry instead. The driver's own frames (DHCP, rtl8188eu_ndis_tx) still wait. */
USHORT rtl8188eu_ndis_slot_wait(int wait)
{
   USHORT slot = usb_tx_alloc();

   if (slot == 0xFFFF && rtl8188eu_tx_stuck()) {
      g_ntx_stuck++;
      return 0xFFFF;                               /* nothing has completed for a second: do not spin */
   }
   if (slot == 0xFFFF && !wait) {
      g_ntx_noslot++;
      return 0xFFFF;
   }
   if (slot == 0xFFFF) {
      ULONG  t0 = rtl8188eu_ms();
      USHORT spin;

      for (spin = 0; spin < 30000U && slot == 0xFFFF; spin++) {
         if ((spin & 255) == 255 && (long)(rtl8188eu_ms() - t0) > 6L)
            break;
         slot = usb_tx_alloc();
      }
      if (slot == 0xFFFF)
         g_ntx_noslot++;
   }
   return slot;
}

/* The Ethernet frame (len bytes) is in the slot at TX_ETH_OFF; turn it into a protected 802.11 data frame in place
 * and queue it. The TX descriptor + 802.11 + CCMP + LLC/SNAP headers end exactly where the Ethernet payload already
 * is, so only the 66 header bytes are written. The packet number is taken under the TX queue lock together with the
 * submission: on an SMP kernel TransmitChain runs on several CPUs at once, and an unlocked "++g_pn" could hand out
 * one number twice or let a higher number reach the dongle first (the access point drops both as replays).
 * Returns 0 queued, -1 dropped (no connection/keys, bad size), -2 not queued now (retry). The slot is released on
 * failure. */
int rtl8188eu_ndis_tx_slot(USHORT slot, USHORT len)
{
   static UCHAR llc[6] = { 0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00 };
   USHORT i, n, fl;
   UCHAR  *b, *f, *eth, rate, et0, et1;
   UCHAR  da[6];
   int    rc;

   b   = usb_tx_buf(slot);
   eth = b + TX_ETH_OFF;
   g_ntx_call++;
   if (len >= 35 && eth[12] == 0x08 && eth[13] == 0x00 && eth[23] == 1 && eth[34] == 0 && g_icmp_t0) {
      USHORT dt = (USHORT)(rtl8188eu_ms() - g_icmp_t0);       /* the stack's answer to an echo request */

      g_icmp_n++;
      g_icmp_avg8 = (USHORT)(g_icmp_avg8 - (g_icmp_avg8 >> 3) + dt);
      if (dt > g_icmp_max) g_icmp_max = dt;
      g_icmp_t0 = 0;
   }
   if (len >= 14) {
      if (eth[12] == 0x08 && eth[13] == 0x06) g_ntx_arp++;
      else if (eth[12] == 0x08 && eth[13] == 0x00 && len >= 34) {
         if (eth[23] == 6)       { g_ntx_tcp++; if (len <= 66) g_ntx_ack++; }
         else if (eth[23] == 17) g_ntx_udp++;
         else if (eth[23] == 1)  g_ntx_icmp++;
         else                    g_ntx_other++;
      } else g_ntx_other++;
   }
   if (!g_joined || !(g_ptk_ok || g_open) || len < 14 || len > MAX_FRAME_SIZE) {
      g_ntx_nokey++;
      usb_tx_release(slot);
      return -1;
   }
   g_led_act = 1;
   f   = b + TXD_LEN;
   rate = choose_rate(eth, len);                   /* reads the Ethernet header: before it is overwritten */
   for (i = 0; i < 6; i++) da[i] = eth[i];
   et0 = eth[12]; et1 = eth[13];
   if (g_open) {
      /* Open network: no CCMP header, so the frame is 8 bytes shorter in front of the payload: move the payload down first
       * (the Ethernet header bytes it overwrites were saved above), then write the 24 + 8 header bytes. */
      for (i = 0; i < (USHORT)(len - 14); i++) f[32 + i] = f[40 + i];
      for (i = 0; i < 32; i++) f[i] = 0;
      f[0] = 0x08;                                 /* data frame            */
      f[1] = 0x01;                                 /* ToDS, not protected   */
      for (i = 0; i < 6; i++) {
         f[4 + i]  = g_jbssid[i];                  /* A1 = BSSID (AP)       */
         f[10 + i] = g_mymac[i];                   /* A2 = us               */
         f[16 + i] = da[i];                        /* A3 = destination      */
      }
      for (i = 0; i < 6; i++) f[24 + i] = llc[i];
      f[30] = et0; f[31] = et1;
      n = (USHORT)(32 + len - 14);
      txd_fill(b, n, 0, 1, 0, rate);               /* no hardware encryption */
      fl = usb_txq_lock();
      if (fl == 0xFFFF) {
         usb_tx_release(slot);
         return -2;
      }
      rc = usb_tx_submit_locked(&g_usbdev, TXEP_DATA, slot, (USHORT)(TXD_LEN + n));
      usb_txq_unlock(fl);
      if (rc == 0) g_ntx_ok++;
      return rc;
   }
   for (i = 0; i < 40; i++) f[i] = 0;
   f[0] = 0x08;                                    /* data frame            */
   f[1] = 0x41;                                    /* ToDS | Protected      */
   for (i = 0; i < 6; i++) {
      f[4 + i]  = g_jbssid[i];                     /* A1 = BSSID (AP)       */
      f[10 + i] = g_mymac[i];                      /* A2 = us               */
      f[16 + i] = da[i];                           /* A3 = destination      */
   }
   f[27] = 0x20;                                   /* CCMP: ExtIV, key id 0 (PN bytes are filled in under the lock) */
   for (i = 0; i < 6; i++) f[32 + i] = llc[i];
   f[38] = et0; f[39] = et1;                       /* ethertype; the payload follows in place */
   n = (USHORT)(40 + len - 14);
   txd_fill(b, n, 0, 1, 1, rate);                  /* the descriptor checksum does not cover the frame */

   fl = usb_txq_lock();
   if (fl == 0xFFFF) {                             /* this CPU already holds it (re-entered): try again later */
      usb_tx_release(slot);
      return -2;
   }
   f[24] = (UCHAR)(g_pn[0] & 0xFF); f[25] = (UCHAR)(g_pn[0] >> 8);
   f[28] = (UCHAR)(g_pn[1] & 0xFF); f[29] = (UCHAR)(g_pn[1] >> 8);
   f[30] = (UCHAR)(g_pn[2] & 0xFF); f[31] = (UCHAR)(g_pn[2] >> 8);
   if (++g_pn[0] == 0)
      if (++g_pn[1] == 0)
         g_pn[2]++;
   rc = usb_tx_submit_locked(&g_usbdev, TXEP_DATA, slot, (USHORT)(TXD_LEN + n));
   usb_txq_unlock(fl);
   if (rc == 0) g_ntx_ok++;
   return rc;
}

/* Same for a frame in driver memory (the DHCP client, protected EAPOL replies). */
int rtl8188eu_ndis_tx(UCHAR *eth, USHORT len)
{
   USHORT slot, i;
   UCHAR  *d;

   if (!g_joined || !(g_ptk_ok || g_open) || len < 14 || len > MAX_FRAME_SIZE) {
      g_ntx_call++;
      g_ntx_nokey++;
      return -1;
   }
   slot = rtl8188eu_ndis_slot();
   if (slot == 0xFFFF)
      return -2;
   d = usb_tx_buf(slot) + TX_ETH_OFF;
   for (i = 0; i < len; i++)
      d[i] = eth[i];
   return rtl8188eu_ndis_tx_slot(slot, len);
}

int rtl8188eu_eapol_tx(usb_dev_t *dev, UCHAR FAR *eth, USHORT len)
{
   tcom_str("[eapol tx "); tcom_dec((USHORT)(len - 14)); tcom(']');
   /* The 4-way handshake replies (EAPOL-Key with the Pairwise bit set: messages 2 and 4) are sent
    * UNPROTECTED even when the pairwise key is already installed here: if the AP asks again because it
    * missed our message 4, it has not installed the key yet and cannot read a protected reply. Group-key
    * handshake replies (Pairwise bit clear) are protected as usual. */
   g_eapol_plain = (UCHAR)(len >= 21 && eth[12] == 0x88 && eth[13] == 0x8E && eth[15] == 3 && (eth[20] & 0x08));
   return rtl8188eu_eth_tx(dev, eth, len);
}

/* Diagnostic: one-line counter dump on COM1 (RX data frames seen / encrypted / not decrypted
 * by the chip / dropped, raw frames parsed, USB error counters, engine state). */
void rtl8188eu_dbg(void)
{
   tcom_str("[d="); tcom_dec(g_nd); tcom_str(" p="); tcom_dec(g_np);
   tcom_str(" sw="); tcom_dec(g_nsw); tcom_str(" dr="); tcom_dec(g_ndrop);
   tcom_str(" f="); tcom_dec(g_nfrm); tcom_str(" re="); tcom_dec(g_rx_errtot);
   tcom_str(" te="); tcom_dec(g_tx_err); tcom_str(" run="); tcom_dec(g_rx_run);
   tcom(']');
}

/* dBm of the access point with this BSSID as last heard (smoothed), 0 if unknown. */
signed char rtl8188eu_rssi_of(UCHAR *bssid)
{
   USHORT k, i;
   UCHAR  same;

   for (k = 0; k < g_nnet; k++) {
      same = 1;
      for (i = 0; i < 6; i++)
         if (g_net[k].bssid[i] != bssid[i]) { same = 0; break; }
      if (same)
         return g_net[k].rssi;
   }
   return 0;
}

/* Debug: one line per known network (channel, signal, beacons, SSID) on COM1; '*' marks the joined AP. */
void rtl8188eu_print_nets(void)
{
   USHORT k, i;
   UCHAR  same;
   int    r;

   tcom('N');
   for (k = 0; k < g_nnet; k++) {
      same = 1;
      for (i = 0; i < 6; i++)
         if (g_net[k].bssid[i] != g_jbssid[i]) { same = 0; break; }
      tcom(' ');
      tcom((char)((g_joined && same) ? '*' : '#'));
      tcom_h8(g_net[k].bssid[4]); tcom_h8(g_net[k].bssid[5]);
      tcom(':'); tcom_dec(g_net[k].ch);
      r = g_net[k].rssi;
      tcom(r < 0 ? '-' : '+'); tcom_dec((USHORT)(r < 0 ? -r : r));
      tcom('x'); tcom_dec(g_net[k].cnt);
      tcom('='); tcom_str(g_net[k].len ? g_net[k].ssid : "?");
   }
}

/* Debug: the data rate code the next frame would use (adapting or pinned). */
UCHAR rtl8188eu_cur_rate(void)
{
   return g_txrate_auto ? g_ra_rate[g_ra_idx] : g_txrate;
}
