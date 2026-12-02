/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * strat.c - 32-bit strategy routine, Ring-0 INIT, KernVMLock segment locking, and clock
 * for the mixed 16/32-bit RTL8821AU driver.
 *
 * Boot flow (mixed 16/32-bit LX PHYSDEVICE, modeled on iwlwifi exp/mixed-16-32):
 *   1. RTLHLP$ CMD_INIT (Ring 3, startup16.asm) saves DevHelpInit.
 *   2. WRND32$ CMD_INIT (Ring 3, startup16.asm) opens RTLHLP$ -> Ring 0 -> rt_init32().
 *      rt_init32() locks CODE32/DGROUP with KernVMLock, parses switches, runs mem_init()
 *      and AttachDD("USBD$   ").
 *   3. Back in Ring 3, startup16.asm registers with \DEV\PROTMAN$, reads \IBMCOM\PROTOCOL.INI
 *      in 256-byte chunks fed via RTLHLP$ IOCtl -> ndis_pi_feed(), then closes RTLHLP$ ->
 *      rt_init32_done() builds the /V boot banner in g_init16->msg_buf.
 *   4. Back in Ring 3, startup16.asm prints msg_buf via DosWrite(1, ...) and finishes INIT.
 *   5. CMD_INITCOMPLETE (Ring 0) registers as a USB client with USBD$.
 */
#include "rt_usb.h"
#include "ndis.h"

/* Compile-time check matching init16_base in common/os2/startup16.asm (1348 bytes) */
typedef char chk_init16_sz[(sizeof(INIT16_SHARED) == 1348) ? 1 : -1];

INIT16_SHARED *g_init16;
USHORT         g_data16_sel;
ULONG          g_cs32_start, g_cs32_len;
ULONG          g_ds32_start, g_ds32_len;

static USHORT    g_rd_pending;
static USHORT    g_opt_v, g_opt_q, g_opt_w, g_opt_aa, g_opt_bad;
static KEEVMLock g_lock_code32, g_lock_data32;

static void say(const char *s)
{
   const char *p;

   if (g_opt_q || !s)
      return;
   for (p = s; *p; p++) {
      tcom_always(*p);
      if (g_init16 && g_init16->msg_len < INIT16_MBUF_SZ - 3)
         g_init16->msg_buf[g_init16->msg_len++] = *p;
   }
   tcom_always(13); tcom_always(10);
   if (g_init16 && g_init16->msg_len < INIT16_MBUF_SZ - 2) {
      g_init16->msg_buf[g_init16->msg_len++] = '\r';
      g_init16->msg_buf[g_init16->msg_len++] = '\n';
   }
}

/* ---- Lock 32-bit CODE32 and DGROUP permanently into physical RAM -------------------- */
static int lock_segments32(void)
{
   ULONG b, e, sz;

   b = ((ULONG)_OffBeginDS32) & ~0xFFFUL;
   e = ((ULONG)_OffFinalDS32 + 0xFFFUL) & ~0xFFFUL;
   sz = (e > b) ? (e - b) : 4096UL;
   g_ds32_start = b;
   g_ds32_len   = sz;
   if (KernVMLock(KEE_VML_LONGLOCK, (void *)b, sz, &g_lock_data32, (KEEVMPageList *)-1, NULL))
      return -1;

   b = ((ULONG)_OffBeginCS32) & ~0xFFFUL;
   e = ((ULONG)_OffFinalCS32 + 0xFFFUL) & ~0xFFFUL;
   sz = (e > b) ? (e - b) : 4096UL;
   g_cs32_start = b;
   g_cs32_len   = sz;
   if (KernVMLock(KEE_VML_LONGLOCK, (void *)b, sz, &g_lock_code32, (KEEVMPageList *)-1, NULL))
      return -2;

   return 0;
}

/* ---- clock (KEE Global Info Segment) ------------------------------------------------ */
ULONG dd_ms(void)
{
   volatile ULONG *sis = (volatile ULONG *)_KernSISData;
   return sis[1];                               /* SIS_MsCount at byte offset +4 */
}

/* ---- /W: timed pause at INIT COMPLETE ----------------------------------------------- */
#define WAIT_SECONDS  30
#define EVT_PAUSE     0x52544C03UL

static void wait_pause(void)
{
   USHORT it;

   for (it = 0; it < WAIT_SECONDS * 20; it++)
      KernBlock(EVT_PAUSE, 50UL, KEE_BLOCK_NOSIGNALS, NULL, NULL);
}

/* ---- switches ----------------------------------------------------------------------- */
static void parse_args(const char *p)
{
   char c, d;

   if (!p)
      return;
   while (*p) {
      if (*p == '/') {
         c = (char)(p[1] & 0xDF);
         d = p[1] ? (char)(p[2] & 0xDF) : 0;
         if (c == 'V')                  g_opt_v = 1;
         else if (c == 'Q')             g_opt_q = 1;
         else if (c == 'W')             g_opt_w = 1;
         else if (c == 'A' && d == 'A') g_opt_aa = 1;
         else                           g_opt_bad = 1;
      }
      p++;
   }
}

/* ---- Ring-0 INIT phase 1 (called from startup16.asm -> rt32.asm:INIT32_) ------------ */
void __cdecl rt_init32(FARPTR16 rp_fp16, USHORT data16_sel, USHORT off_init16,
                       USHORT off_ndis16, USHORT off_usb16)
{
   RP_INIT *rp;
   const char *args = NULL;

   tcom_always('I'); tcom_always('0');
   g_data16_sel = data16_sel;
   g_init16 = (INIT16_SHARED *)rt_virt16_to_lin(MAKE_FP16(data16_sel, off_init16));
   ndis_setup_16(data16_sel, off_ndis16);
   usb_setup_16(data16_sel, off_usb16);

   if (lock_segments32()) {
      say("RTL8821AU: could not be loaded: KernVMLock failed on 32-bit segments.");
      if (g_init16)
         g_init16->init_rc = STDON | STERR | ERROR_I24_GEN_FAILURE;
      return;
   }

   rp = (RP_INIT *)rt_virt16_to_lin(rp_fp16);
   if (rp && FP16_VALID(rp->Args))
      args = (const char *)rt_virt16_to_lin(rp->Args);
   parse_args(args);
   if (rp)
      rp->Data1 = 0;
   tcom_always('I'); tcom_always('1');

   if (mem_init()) {
      say("RTL8821AU: could not be loaded: no memory for USB DMA buffers or selectors.");
      g_init16->init_rc = STDON | STERR | ERROR_I24_GEN_FAILURE;
      return;
   }

   if (rt_dh_attach_usbd()) {
      say("RTL8821AU: could not be loaded: USB stack (USBD$) not found.");
      say("RTL8821AU: load the USB drivers before it.");
      g_init16->init_rc = STDON | STERR | ERROR_I24_GEN_FAILURE;
      return;
   }
   tcom_always('I'); tcom_always('2');
   gpUSBDIDC  = MAKE_FP16(g_init16->usbd_idc[4], g_init16->usbd_idc[3]);
   gdsUSBDIDC = g_init16->usbd_idc[5];

   if (rtl8821_fw_load() != 0) {
      say("RTL8821AU: the firmware buffer could not be allocated.");
      say("RTL8821AU: The adapter will not start.");
   }
   if (rtl8188eu_ro_alloc() != 0)
      say("RTL8821AU: the Block Ack reorder buffer could not be allocated (frames go up unordered).");
   tcom_always('I'); tcom_always('5');
   dhcp_init();
   dbg_init();
   tcom_always('I'); tcom_always('6');
}

/* ---- Ring-0 INIT phase 2 (called from RTLHLP$ CMD_CLOSE after PROTMAN$/PROTOCOL.INI) - */
void __cdecl rt_init32_done(void)
{
   USHORT nrc;

   if (!g_init16 || g_init16->init_rc || g_init16->init_stop)
      return;

   nrc = g_init16->ndis_reg_rc;
   ndis_set_registered((USHORT)(nrc == 0));
   tcom_always('I'); tcom_always('3');

   ndis_pi_flush();
   tcom_always('I'); tcom_always('4');

   if (g_opt_bad)
      say("RTL8821AU: warning - unknown option ignored (valid: /V /Q /W /AA).");
   if (g_opt_v) {
      static char lanmsg[] = "RTL8821AU: TCP/IP interface: lan0.";

      say("RTL8821AU: Realtek RTL8811AU/8821AU (2357:011E) mixed 16/32 USB WLAN driver for OS/2.");
      say("RTL8821AU: Version " DRV_VERSION "  Build " DRV_BUILD "  Date " __DATE__ " " __TIME__ ".");
      say("RTL8821AU: Supported device: TP-Link Archer T2U Nano 2357:011E.");
      say("RTL8821AU: It is found when it is plugged in.");
      if (nrc == 0) {
         say("RTL8821AU: NDIS MAC registered with the Protocol Manager (adapter lan).");
         say("RTL8821AU: GenMAC device: WRND32$.");
      } else {
         say("RTL8821AU: NDIS MAC not registered (no [RTL88EU_NIF] in PROTOCOL.INI?).");
         say("RTL8821AU: GenMAC device WRND32$ only.");
      }
      lanmsg[sizeof(lanmsg) - 3] = (char)(g_lannum < 10 ? '0' + g_lannum : '?');
      say(lanmsg);
      say("RTL8821AU: Driver loaded without warnings.");
   }
   if (g_opt_w) {
      say("RTL8821AU: Realtek RTL8821AU USB WLAN driver " DRV_VERSION ".");
      say("RTL8821AU: The boot pauses 30 seconds after all drivers are loaded");
      say("RTL8821AU: so the messages can be read.");
   }
}

/* ---- INIT COMPLETE: runs after every driver's INIT; register as a USB client -------- */
static void rt_initdone(RPH *rp)
{
   if (g_opt_w && !g_opt_q)
      wait_pause();
   tcom_always('C'); tcom_always('0');
   usb_register_client();
   tcom_always('C'); tcom_always('1');
   rp->Status |= STDON;
}

/* ---- 32-bit post-INIT strategy routine (called from startup16.asm -> STRATEGY32_) ---- */
USHORT __cdecl rt_strategy32(FARPTR16 rp_fp16)
{
   USHORT sel = FP16_SEL(rp_fp16);
   USHORT off = FP16_OFF(rp_fp16);
   union {
      RPH          rph;
      RP_OPENCLOSE oc;
      RP_RW        rw;
      RP_GENIOCTL  io;
   } rp;

   if (!FP16_VALID(rp_fp16))
      return STDON | STERR | ERROR_I24_GEN_FAILURE;

   copy_from_sel16(&rp.rph, sel, off, (USHORT)sizeof(RPH));
   rp.rph.Status = 0;

   switch (rp.rph.Cmd) {
   case CMD_INITCOMPLETE:
      rt_initdone(&rp.rph);
      break;

   case CMD_OPEN:
      g_rd_pending = 1;
      rp.rph.Status |= STDON;
      break;

   case CMD_WRITE:
      copy_from_sel16(&rp.rw, sel, off, (USHORT)sizeof(RP_RW));
      rp.rph.Status = 0;
      rtl8188eu_dbg_write(rp.rw.Xfer, rp.rw.Count);
      rp.rph.Status |= STDON;
      break;

   case CMD_READ: {
      USHORT n = 0;

      copy_from_sel16(&rp.rw, sel, off, (USHORT)sizeof(RP_RW));
      rp.rph.Status = 0;
      if (g_rd_pending) {
         g_rd_pending = 0;
         n = rtl8188eu_dhcp_read(rp.rw.Xfer, rp.rw.Count);
      }
      /* Write updated Count back to caller's 16:16 RP_RW (offset 18: RPH(13)+Media(1)+Xfer(4)) */
      copy_to_sel16(sel, (USHORT)(off + 18), &n, (USHORT)sizeof(n));
      rp.rph.Status |= STDON;
      break;
   }

   case CMD_GENIOCTL:
      copy_from_sel16(&rp.io, sel, off, (USHORT)sizeof(RP_GENIOCTL));
      rp.rph.Status = 0;
      rtl8188eu_genmac_ioctl(&rp.io);
      rp.rph.Status |= STDON;
      break;

   case CMD_SHUTDOWN:
      rtl8188eu_shutdown();
      rp.rph.Status |= STDON;
      break;

   case CMD_CLOSE:
   default:
      rp.rph.Status |= STDON;
      break;
   }

   return rp.rph.Status;
}
