/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ndis.c - 32-bit NDIS 2.0.1 MAC front-end interfacing with 16-bit ndis16.asm (RTL8188EU).
 *
 * The NDIS 2.0.1 tables (gCCT, gSCT, gSST, gUDT, gMCAL, g_rcb[], g_indicate) live in
 * DATA16 (common/os2/ndis16.asm) so 16-bit PROTMAN$ and TCPIP can read/write them via
 * 16:16 pointers. 32-bit code accesses the exact same memory via g_ndis16.
 * ReceiveChain buffers live in low fixed KernVMAlloc memory mapped to 4 GDT selectors
 * (RXP_N = 128 buffers) and are delivered via the serialized 16-bit DevHlp context hook.
 */
#include "rt_usb.h"
#include "ndis.h"

/* Compile-time layout assertions guaranteeing byte-for-byte agreement with ndis16.asm and OS/2 ABI */
#define NDIS_SIZE_IS(t, n)  typedef char ndis_chk_##t[(sizeof(t) == (n)) ? 1 : -1]
NDIS_SIZE_IS(RPH, 13);
NDIS_SIZE_IS(RP_INIT, 23);
NDIS_SIZE_IS(RP_GENIOCTL, 29);
NDIS_SIZE_IS(RP_RW, 26);
NDIS_SIZE_IS(RP_OPENCLOSE, 15);
typedef struct CommonChars   _t_cct;
typedef struct MACSpecChars  _t_sct;
typedef struct MACSpecStatus _t_sst;
typedef struct MACUpperDisp  _t_udt;
typedef struct MCAddrList    _t_mcal;
typedef struct ProtLowerDisp _t_ldt;
typedef struct RCBufferD     _t_rcb;
NDIS_SIZE_IS(_t_cct,  64);
NDIS_SIZE_IS(_t_sct,  96);
NDIS_SIZE_IS(_t_sst,  103);
NDIS_SIZE_IS(_t_udt,  28);
NDIS_SIZE_IS(_t_mcal, 260);
NDIS_SIZE_IS(_t_ldt,  32);
NDIS_SIZE_IS(_t_rcb,  8);

static struct ndis16_shared *g_ndis16;
static FARPTR16              g_ndis16_fp16;
static struct CommonChars    gProtCCT;
static struct ProtLowerDisp  gProtLDT;
static USHORT                g_ndis_reg;
static USHORT                g_txsel_lock;
static ULONG                 g_hook;
static USHORT                g_hook_ok;

/* NDIS RX pool: 4 x 48640-byte low fixed KernVMAlloc blocks mapped to g_ndis_rx_sel[0..3] */
static UCHAR   *g_rxp_va[RXP_N];
static FARPTR16 g_rxp_fp16[RXP_N];
static UCHAR    g_rxp_busy[RXP_N];
static USHORT   g_bufs_done;

void ndis_setup_16(USHORT data16_sel, USHORT off_ndis16)
{
   USHORT i;

   g_ndis16_fp16 = MAKE_FP16(data16_sel, off_ndis16);
   g_ndis16      = (struct ndis16_shared *)rt_virt16_to_lin(g_ndis16_fp16);
   if (g_ndis16) {
      g_ndis16->cct.moduleDS = data16_sel;
      for (i = 0; i < 6; i++)
         g_ndis16->sct.permStnAddr[i] = g_ndis16->sct.currStnAddr[i] = g_mymac[i];
   }
   for (i = 0; i < RXP_N; i++)
      g_rxp_busy[i] = 2;
   g_hook_ok = (USHORT)(dd_dh_alloc_ctxhook(dd_ctxhook_offset(), &g_hook) == 0);
}

void ndis_set_registered(USHORT ok)
{
   g_ndis_reg = ok ? 1 : 0;
}

static void ndis_bufs(void)
{
   USHORT b, j, idx;

   if (g_bufs_done)
      return;
   g_bufs_done = 1;

   for (b = 0; b < 4; b++) {
      void *va = NULL;
      short sel = 0;
      ULONG sz = (ULONG)32 * RXP_SIZE;          /* 48640 = 0xBE00 bytes (< 64 KB) */
      ULONG alloc_sz = (sz + 4095UL) & ~4095UL;
      APIRET rc;

      if (!g_ndis_rx_sel[b])
         continue;
      rc = KernVMAlloc(alloc_sz, KEE_VMA_FIXED, &va, (void **)-1, &sel);
      if (rc != 0 || !va)
         continue;
      if (rt_dh_lin_to_gdt(g_ndis_rx_sel[b], (ULONG)va, sz) != 0) {
         KernVMFree(va);
         continue;
      }
      for (j = 0; j < 32; j++) {
         idx = (USHORT)(b * 32 + j);
         g_rxp_va[idx]   = (UCHAR *)va + (ULONG)j * RXP_SIZE;
         g_rxp_fp16[idx] = MAKE_FP16(g_ndis_rx_sel[b], (USHORT)(j * RXP_SIZE));
         g_rxp_busy[idx] = 0;
      }
   }
}

WORD ndis_is_open(void)
{
   return (g_ndis16 && (g_ndis16->sst.status & SSTATUS_OPEN)) ? 1 : 0;
}

/* ---- receive: buffer pool + ReceiveChain indication --------------------------------- */
static USHORT g_ind_off;
static USHORT g_ind_owner;
#define IND_WAIT_ROUNDS 16
static USHORT g_ind_tmo, g_ind_reent, g_cpu_rx;

static UCHAR  g_q_h[RXP_N];
static USHORT g_q_len[RXP_N], g_q_head, g_q_tail;
USHORT        g_hk_run, g_hk_maxq, g_hk_arm_fail;
static USHORT g_nd_tx, g_nd_txfull, g_nd_txfail, g_nd_txlkf, g_nd_indlkf, g_nd_drop;

USHORT ndis_diag(USHORT i)
{
   if (i == 0) return g_ind_tmo;
   if (i == 1) return g_ind_reent;
   if (i == 3) return g_cpu_rx;
   return 0xFFFF;
}

USHORT ndis_rx_avail(void)
{
   USHORT i, n = 0;

   for (i = 0; i < RXP_N; i++)
      if (g_rxp_busy[i] == 0)
         n++;
   return n;
}

UCHAR *ndis_rx_get(USHORT *handle)
{
   USHORT i;

   for (i = 0; i < RXP_N; i++)
      if (g_rxp_busy[i] == 0) {
         g_rxp_busy[i] = 1;
         *handle = i;
         return g_rxp_va[i];
      }
   if (g_ndis16)
      g_ndis16->sst.recFrNoBuff++;
   return NULL;
}

static void deliver(USHORT h, USHORT len)
{
   WORD     rc;
   UCHAR   *d = g_rxp_va[h];
   USHORT   cid;
   FARPTR16 rcb16, ind16;

   if (!g_ndis16 || !(g_ndis16->sst.status & SSTATUS_BOUND) || g_ndis16->sst.filter == 0) {
      g_rxp_busy[h] = 0;
      return;
   }
   cid = (USHORT)(rt_cpu_id() + 1);
   g_cpu_rx |= (USHORT)(1U << ((cid - 1) & 15));
   if (rt_lock_try(&g_ind_owner, cid)) {
      g_rxp_busy[h] = 0;
      return;
   }
   if (g_ind_off != 0) {
      rt_lock_release(&g_ind_owner);
      g_rxp_busy[h] = 0;
      return;
   }
   g_ndis16->sst.recFrames++;
   g_ndis16->sst.recBytes += len;
   if (d[0] & STATION_ADDR_MC) {
      if (d[0] == 0xFF && d[1] == 0xFF && d[2] == 0xFF && d[3] == 0xFF && d[4] == 0xFF && d[5] == 0xFF)
         g_ndis16->sst.recBCFrames++;
      else
         g_ndis16->sst.recMCFrames++;
   }
   g_ndis16->rcb[h].dbCount       = 1;
   g_ndis16->rcb[h].db[0].dataLen = len;
   g_ndis16->rcb[h].db[0].pData   = g_rxp_fp16[h];
   g_ndis16->indicate             = 0xFF;

   rcb16 = g_ndis16_fp16 + (ULONG)((UCHAR *)&g_ndis16->rcb[h] - (UCHAR *)g_ndis16);
   ind16 = g_ndis16_fp16 + (ULONG)((UCHAR *)&g_ndis16->indicate - (UCHAR *)g_ndis16);

   rt_atomic_inc(&g_ind_off);
   rc = ndis16_call_rxchain(gProtLDT.pReceiveChain, g_ndis16->cct.moduleID, len,
                            (WORD)(h + 1), rcb16, ind16, gProtCCT.moduleDS);
   if (g_ndis16->indicate)
      rt_atomic_dec_nz(&g_ind_off);
   if (rc != NDIS_WAIT_FOR_RELEASE)
      g_rxp_busy[h] = 0;
   ndis16_call_indcomplete(gProtLDT.pIndicationComplete, g_ndis16->cct.moduleID, gProtCCT.moduleDS);
   rt_lock_release(&g_ind_owner);
}

void __cdecl ndis_hook_c(void)
{
   g_hk_run++;
   while (g_q_tail != g_q_head) {
      USHORT i = (USHORT)(g_q_tail % RXP_N), h, len;

      if (g_ind_off != 0)
         return;
      h   = g_q_h[i];
      len = g_q_len[i];
      g_q_tail++;
      deliver(h, len);
   }
}

static void arm_hook(void)
{
   if (dd_dh_arm_ctxhook(0UL, g_hook) != 0)
      g_hk_arm_fail++;
}

void ndis_rx_put(USHORT h, USHORT len)
{
   if (!g_hook_ok) {
      deliver(h, len);
      return;
   }
   if (!g_ndis16 || !(g_ndis16->sst.status & SSTATUS_BOUND) || g_ndis16->sst.filter == 0) {
      g_rxp_busy[h] = 0;
      return;
   }
   g_q_h[g_q_head % RXP_N]   = (UCHAR)h;
   g_q_len[g_q_head % RXP_N] = len;
   rt_atomic_inc(&g_q_head);
   {
      USHORT q = (USHORT)(g_q_head - g_q_tail);

      if (q > g_hk_maxq)
         g_hk_maxq = q;
   }
   arm_hook();
}

USHORT ndis_stat(USHORT i)
{
   if (i == 0) return g_hk_run;
   if (i == 1) return g_hk_maxq;
   if (i == 2) return g_hk_arm_fail;
   if (i == 3) return g_hook_ok;
   if (i == 4) return g_nd_tx;
   if (i == 5) return g_nd_txfull;
   if (i == 6) return g_nd_txfail;
   if (i == 7) return g_nd_txlkf;
   if (i == 8) return g_nd_indlkf;
   if (i == 9) return g_nd_drop;
   return 0xFFFF;
}

/* ---- NDIS 2.0.1 entry points (called from rt32.asm 16->32 thunks) ------------------- */
WORD __cdecl ndis_c_sysreq(DWORD param1, DWORD param2, WORD param3, WORD opcode)
{
   USHORT i;

   if (!g_ndis_reg || !g_ndis16)
      return NDIS_DRIVER_NOT_INIT;
   if (opcode != SYSTEM_REQUEST_BIND)
      return NDIS_INVALID_FUNCTION;
   if (!FP16_VALID(param1) || !FP16_VALID(param2) || param3 != 0)
      return NDIS_INVALID_PARAMETER;
   if (g_ndis16->sst.status & SSTATUS_BOUND)
      return NDIS_ALREADY_STARTED;

   ndis_bufs();
   if (rtl8188eu_early_mac() == 0)
      for (i = 0; i < 6; i++)
         g_ndis16->sct.permStnAddr[i] = g_ndis16->sct.currStnAddr[i] = g_mymac[i];

   copy_from_sel16(&gProtCCT, FP16_SEL(param1), FP16_OFF(param1), (USHORT)sizeof(gProtCCT));
   if (!FP16_VALID(gProtCCT.pLowDisp))
      return NDIS_INVALID_PARAMETER;
   copy_from_sel16(&gProtLDT, FP16_SEL(gProtCCT.pLowDisp), FP16_OFF(gProtCCT.pLowDisp), (USHORT)sizeof(gProtLDT));
   copy_to_sel16(FP16_SEL(param2), FP16_OFF(param2), &g_ndis16_fp16, (USHORT)sizeof(g_ndis16_fp16));
   g_ndis16->sst.status |= SSTATUS_BOUND | SSTATUS_HW_OK | SSTATUS_OPEN;
   return NDIS_SUCCESS;
}

WORD __cdecl ndis_c_genreq(WORD protID, WORD reqHandle, WORD param1, DWORD param2, WORD opcode)
{
   WORD   rc = NDIS_SUCCESS;
   USHORT i;

   (void)protID; (void)reqHandle;
   if (!g_ndis16)
      return NDIS_DRIVER_NOT_INIT;

   switch (opcode) {
   case OPEN_ADAPTER:
      g_ndis16->sst.status |= SSTATUS_OPEN | SSTATUS_HW_OK;
      break;
   case CLOSE_ADAPTER:
      g_ndis16->sst.status &= ~SSTATUS_OPEN;
      break;
   case SET_PACKET_FILTER:
      if (param2 != 0 || (param1 & PACK_FILTER_RESERVED))
         rc = NDIS_INVALID_PARAMETER;
      else
         g_ndis16->sst.filter = param1;
      break;
   case SET_STATION_ADDRESS: {
      UCHAR mac[STATION_ADDR_LEN];

      if (param1 != 0 || !FP16_VALID(param2)) {
         rc = NDIS_INVALID_PARAMETER;
         break;
      }
      copy_from_sel16(mac, FP16_SEL(param2), FP16_OFF(param2), STATION_ADDR_LEN);
      if (mac[0] & STATION_ADDR_MC)
         rc = NDIS_INVALID_PARAMETER;
      else
         for (i = 0; i < STATION_ADDR_LEN; i++)
            g_ndis16->sct.currStnAddr[i] = mac[i];
      break;
   }
   case ADD_MULTICAST_ADDRESS:
   case DELETE_MULTICAST_ADDRESS:
   case UPDATE_STATISTICS:
   case SET_LOOK_AHEAD:
   case RESET_MAC:
      break;
   case CLEAR_STATISTICS:
      g_ndis16->sst.recFrames = g_ndis16->sst.recBCFrames = g_ndis16->sst.recMCFrames = 0;
      g_ndis16->sst.recFrCRC = g_ndis16->sst.recFrNoBuff = 0;
      g_ndis16->sst.trFrames = g_ndis16->sst.trBCFrames = g_ndis16->sst.trMCFrames = 0;
      g_ndis16->sst.trFrHW = 0;
      break;
   default:
      rc = NDIS_NOT_SUPPORTED;
   }
   return rc;
}

WORD __cdecl ndis_c_transmit(WORD protID, WORD reqHandle, FARPTR16 pTCBufferD_fp16)
{
   struct TCBufferD tcb;
   WORD   rc = NDIS_SUCCESS;
   USHORT n = 0, i, k, slot, fl;
   UCHAR *g, mc;
   int    r, bad = 0;

   (void)protID; (void)reqHandle;
   g_nd_tx++;
   if (!g_ndis16 || !(g_ndis16->sst.status & SSTATUS_OPEN))
      return NDIS_INVALID_FUNCTION;
   if (!rtl8188eu_tx_ready()) {
      g_ndis16->sst.trFrHW++;
      return NDIS_SUCCESS;
   }
   if (!FP16_VALID(pTCBufferD_fp16)) {
      g_ndis16->sst.trFrHW++;
      return NDIS_INVALID_PARAMETER;
   }
   slot = rtl8188eu_ndis_slot();
   if (slot == 0xFFFF) {
#if RT_TX_DROP_STUCK
      if (usb_tx_stuck()) {
         g_nd_drop++;
         g_ndis16->sst.trFrHW++;
         return NDIS_SUCCESS;
      }
#endif
      g_nd_txfull++;
      return NDIS_OUT_OF_RESOURCE;
   }
   copy_from_sel16(&tcb, FP16_SEL(pTCBufferD_fp16), FP16_OFF(pTCBufferD_fp16), (USHORT)sizeof(tcb));
   g = usb_tx_buf(slot) + TX_ETH_OFF;

   if (tcb.immedLen) {
      if (tcb.immedLen > MAX_FRAME_SIZE || !FP16_VALID(tcb.pImmed))
         bad = 1;
      else {
         copy_from_sel16(g, FP16_SEL(tcb.pImmed), FP16_OFF(tcb.pImmed), tcb.immedLen);
         n = tcb.immedLen;
      }
   }
   for (i = 0; !bad && i < tcb.dbCount && i < MAX_DATA_BLOCK_COUNT; i++) {
      k = tcb.db[i].dataLen;
      if ((USHORT)(n + k) > MAX_FRAME_SIZE || (USHORT)(n + k) < n) {
         bad = 1;
         break;
      }
      if (tcb.db[i].ptrType == 0) {
         ULONG ph = tcb.db[i].pData;

         fl = rt_irq_save();
         if (rt_lock_acquire(&g_txsel_lock, (USHORT)(rt_cpu_id() + 1))) {
            rt_irq_restore(fl);
            bad = 1;
            break;
         }
         if (rt_dh_phys_to_gdt(ph, k, g_scr_tx_sel) == 0)
            copy_from_sel16(g + n, g_scr_tx_sel, 0, k);
         else
            bad = 1;
         rt_lock_release(&g_txsel_lock);
         rt_irq_restore(fl);
      } else {
         if (!FP16_VALID(tcb.db[i].pData)) {
            bad = 1;
            break;
         }
         copy_from_sel16(g + n, FP16_SEL(tcb.db[i].pData), FP16_OFF(tcb.db[i].pData), k);
      }
      n = (USHORT)(n + k);
   }
   if (bad) {
      usb_tx_release(slot);
      g_ndis16->sst.trFrHW++;
      return NDIS_SUCCESS;
   }
   mc = (UCHAR)(g[0] & STATION_ADDR_MC);
   r = rtl8188eu_ndis_tx_slot(slot, n);
   if (r == 0) {
      g_ndis16->sst.trFrames++;
      g_ndis16->sst.trBytes += n;
      if (mc)
         g_ndis16->sst.trBCFrames++;
   } else if (r == -2) {
      g_nd_txlkf++;
      rc = NDIS_OUT_OF_RESOURCE;
   } else {
      g_nd_txfail++;
      g_ndis16->sst.trFrHW++;
   }
   return rc;
}

WORD __cdecl ndis_c_transfer(FARPTR16 pBytesCopied, WORD frameOffset, FARPTR16 pTDBufferD)
{
   WORD zero = 0;

   (void)frameOffset; (void)pTDBufferD;
   if (FP16_VALID(pBytesCopied))
      copy_to_sel16(FP16_SEL(pBytesCopied), FP16_OFF(pBytesCopied), &zero, (USHORT)sizeof(zero));
   return NDIS_INVALID_FUNCTION;
}

WORD __cdecl ndis_c_release(WORD reqHandle)
{
   if (reqHandle >= 1 && reqHandle <= RXP_N) {
      g_rxp_busy[reqHandle - 1] = 0;
      return NDIS_SUCCESS;
   }
   return NDIS_INVALID_PARAMETER;
}

WORD __cdecl ndis_c_indoff(void)
{
   USHORT own;

   rt_cli();
   rt_atomic_inc(&g_ind_off);
   own = g_ind_owner;
   if (own != 0) {
      if (own == (USHORT)(rt_cpu_id() + 1))
         g_ind_reent++;
      else if (rt_wait_zero(&g_ind_owner, IND_WAIT_ROUNDS)) {
         g_ind_tmo++;
         g_nd_indlkf++;
         tcom_always('%');
      }
   }
   return NDIS_SUCCESS;
}

WORD __cdecl ndis_c_indon(void)
{
   rt_atomic_dec_nz(&g_ind_off);
   if (g_hook_ok && g_ind_off == 0 && g_q_tail != g_q_head)
      arm_hook();
   rt_cli();
   return NDIS_SUCCESS;
}

int ndis_set_mac(UCHAR *m)
{
   USHORT i;
   int    same = 1;

   if (!g_ndis16)
      return -1;
   for (i = 0; i < 6; i++)
      if (g_ndis16->sct.currStnAddr[i] != m[i])
         same = 0;
   if (same)
      return 0;
   if (g_ndis16->sst.status & SSTATUS_BOUND)
      return -1;
   for (i = 0; i < 6; i++) {
      g_ndis16->sct.permStnAddr[i] = g_ndis16->sct.currStnAddr[i] = m[i];
      g_mymac[i] = m[i];
   }
   return 0;
}

void ndis_rx_free(USHORT h)
{
   if (h < RXP_N)
      g_rxp_busy[h] = 0;
}

/* ===== IP interface number from \IBMCOM\PROTOCOL.INI (fed from startup16.asm) ======== */
USHORT g_lannum = 1;

#define PL_MAX 600
static char   g_pl[PL_MAX + 1];
static USHORT g_pln;
static UCHAR  g_in_tcpip;

static char lc(char c)
{
   return (char)((c >= 'A' && c <= 'Z') ? c + 32 : c);
}

static int eqn(char *s, USHORT n, const char *t)
{
   USHORT i;

   for (i = 0; i < n; i++)
      if (t[i] == 0 || lc(s[i]) != t[i])
         return 0;
   return t[n] == 0;
}

static void pi_line(char *l)
{
   char  *e, *k, *p, *v;
   USHORT idx;

   while (*l == ' ' || *l == '\t') l++;
   if (*l == 0 || *l == ';')
      return;
   if (*l == '[') {
      l++;
      e = l;
      while (*e && *e != ']') e++;
      while (e > l && (e[-1] == ' ' || e[-1] == '\t')) e--;
      g_in_tcpip = (UCHAR)eqn(l, (USHORT)(e - l), "tcpip_nif");
      return;
   }
   if (!g_in_tcpip)
      return;
   k = l;
   p = l;
   while (*p && *p != '=') p++;
   if (*p != '=')
      return;
   e = p;
   while (e > k && (e[-1] == ' ' || e[-1] == '\t')) e--;
   if (!eqn(k, (USHORT)(e - k), "bindings"))
      return;
   v = p + 1;
   idx = 0;
   for (;;) {
      char *a, *b;

      while (*v == ' ' || *v == '\t') v++;
      a = v;
      while (*v && *v != ',') v++;
      b = v;
      while (b > a && (b[-1] == ' ' || b[-1] == '\t')) b--;
      if (eqn(a, (USHORT)(b - a), "rtl88eu_nif")) {
         g_lannum = idx;
         return;
      }
      if (*v == 0)
         return;
      v++;
      idx++;
   }
}

void __cdecl ndis_pi_feed(void)
{
   USHORT i, n;
   char   c;

   if (!g_init16)
      return;
   n = g_init16->proto_len;
   if (n > INIT16_PBUF_SZ)
      n = INIT16_PBUF_SZ;
   for (i = 0; i < n; i++) {
      c = g_init16->proto_buf[i];
      if (c == '\n') {
         g_pl[g_pln] = 0;
         pi_line(g_pl);
         g_pln = 0;
      } else if (c != '\r' && c != 0x1A && g_pln < PL_MAX) {
         g_pl[g_pln++] = c;
      }
   }
}

void ndis_pi_flush(void)
{
   if (g_pln) {
      g_pl[g_pln] = 0;
      pi_line(g_pl);
      g_pln = 0;
   }
}
