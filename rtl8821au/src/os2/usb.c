/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * usb.c - 32-bit USB transport of the RTL8821AU driver over the 16-bit USBD.SYS IDC interface.
 *
 * USBD.SYS and OS/2 USB HCDs are 16-bit PDDs. Every IDC call out to USBD uses the 32->16
 * trampoline (rt_idc_call -> usb16_tramp_idc) with 16:16 request blocks in DATA16:usb16_base
 * and 16:16 DMA buffer pointers in the contiguous low-memory KernVMAlloc block mapped by
 * g_usb_buf_sel. Completions and hotplug callbacks from USBD enter usb_idc_entry_16 ->
 * USB_IDC32_ -> rt_idc32(), which reads/writes USBD's 16:16 structures via copy_from_sel16 /
 * copy_to_sel16 without ever touching 16-bit DevHlp at runtime.
 */
#include "rt_usb.h"

/* Compile-time ABI checks guaranteeing byte-for-byte agreement with USBD.SYS & startup16.asm */
#define USB_SIZE_IS(t, n)  typedef char usb_chk_##t[(sizeof(t) == (n)) ? 1 : -1]
typedef struct usb16_shared _t_usb16;
USB_SIZE_IS(RT_SETUP,      8);
USB_SIZE_IS(RT_DEVDESC,    18);
USB_SIZE_IS(RT_DEVINFO,    39);
USB_SIZE_IS(RT_USBRB,      55);
USB_SIZE_IS(RT_USBCANCEL,  3);
USB_SIZE_IS(RT_USBDETACH,  2);
USB_SIZE_IS(RT_USBSETCONF, 14);
USB_SIZE_IS(RT_USBCLASS,   6);
USB_SIZE_IS(RT_USBSERVE,   8);
USB_SIZE_IS(_t_usb16,      USB16_SHARED_SIZE);

usb_dev_t     g_usbdev;
FARPTR16      gpUSBDIDC;                  /* USBD's 16:16 IDC entry point */
USHORT        gdsUSBDIDC;                 /* and its 16-bit data segment  */

static struct usb16_shared *g_usb16;
static FARPTR16             g_usb16_fp16;

void usb_setup_16(USHORT data16_sel, USHORT off_usb16)
{
   g_usb16_fp16 = MAKE_FP16(data16_sel, off_usb16);
   g_usb16      = (struct usb16_shared *)rt_virt16_to_lin(g_usb16_fp16);
}

static FARPTR16 usb16_fp16(const void *p)
{
   return g_usb16_fp16 + (ULONG)((const UCHAR *)p - (const UCHAR *)g_usb16);
}

/* DMA buffer accessors inside the contiguous low-memory KernVMAlloc block */
static RT_SETUP *dma_setup_va(void)    { return (RT_SETUP *)(g_usb_buf_va + USBDMA_OFF_SETUP); }
static FARPTR16  dma_setup_fp16(void)  { return MAKE_FP16(g_usb_buf_sel, USBDMA_OFF_SETUP); }
static UCHAR    *dma_data_va(void)     { return g_usb_buf_va + USBDMA_OFF_DATABUF; }
static FARPTR16  dma_data_fp16(void)   { return MAKE_FP16(g_usb_buf_sel, USBDMA_OFF_DATABUF); }
static UCHAR    *dma_rx_va(void)       { return g_usb_buf_va + USBDMA_OFF_RXRING; }
static FARPTR16  dma_rx_fp16(void)     { return MAKE_FP16(g_usb_buf_sel, USBDMA_OFF_RXRING); }
static UCHAR    *dma_tx_va(USHORT s)   { return g_usb_buf_va + USBDMA_OFF_TXBASE + (ULONG)s * USBDMA_TXSLOT_STRIDE; }
static FARPTR16  dma_tx_fp16(USHORT s) { return MAKE_FP16(g_usb_buf_sel, (USHORT)(USBDMA_OFF_TXBASE + s * USBDMA_TXSLOT_STRIDE)); }

/* Event ids for KernBlock/KernWakeup */
#define EVT_XFER   0x52544C01UL
#define EVT_DELAY  0x52544C02UL

void usb_mdelay(USHORT ms)
{
   if (ms == 0)
      return;
   KernBlock(EVT_DELAY, (ULONG)ms, KEE_BLOCK_NOSIGNALS, NULL, NULL);
}

/* ---- synchronous transfer state ----------------------------------------------------- */
static usb_xfer_t g_xfer;
USHORT            g_xfer_timeout_ms = 5000;
static ULONG      g_seq;
USHORT            g_stale;

#define TAG_SYNC  0x100UL

/* ---- locks -------------------------------------------------------------------------- */
#define EVT_XLOCK  0x52544C04UL
static UCHAR   g_xlock;
static USHORT  g_xwait;

void usb_xfer_lock(void)
{
   while (rt_tas(&g_xlock)) {
      rt_atomic_inc(&g_xwait);
      KernBlock(EVT_XLOCK, 20UL, KEE_BLOCK_NOSIGNALS, NULL, NULL);
      rt_atomic_dec(&g_xwait);
   }
}

void usb_xfer_unlock(void)
{
   g_xlock = 0;
   if (g_xwait)
      KernWakeup(EVT_XLOCK, 0UL, NULL, 0UL);
}

static USHORT g_txq_owner;
USHORT        g_txq_reenter;
USHORT        g_txq_tmo;
USHORT        g_cpu_tx;

USHORT usb_txq_lock(void)
{
   USHORT id = (USHORT)(rt_cpu_id() + 1), i;

   g_cpu_tx |= (USHORT)(1U << ((id - 1) & 15));
   for (i = 0; i < 8; i++) {
      if (!rt_lock_try(&g_txq_owner, id))
         return 0;
      if (g_txq_owner == id) {
         g_txq_reenter++;
         return 0xFFFF;
      }
      rt_wait_zero(&g_txq_owner, 1);
   }
   g_txq_tmo++;
   return 0xFFFF;
}

void usb_txq_unlock(USHORT fl)
{
   (void)fl;
   rt_lock_release(&g_txq_owner);
}

/* ---- one IDC call to USBD ----------------------------------------------------------- */
static UCHAR  g_rpu[USB16_NRP];
USHORT        g_rp_none;

static USHORT usbd_call(UCHAR function, FARPTR16 parm_fp16)
{
   USHORT       i, status;
   RP_GENIOCTL *rp;

   if (!g_usb16 || !gpUSBDIDC)
      return (USHORT)(STDON | STERR | USB_IDC_ALLOCERR);

   for (i = 0; i < USB16_NRP; i++)
      if (!rt_tas(&g_rpu[i]))
         break;
   if (i == USB16_NRP) {
      g_rp_none++;
      return (USHORT)(STDON | STERR | USB_IDC_ALLOCERR);
   }
   rp = &g_usb16->rp[i];
   rt_setmem(rp, 0, (USHORT)sizeof(RP_GENIOCTL));
   rp->rph.Cmd    = CMD_GENIOCTL;
   rp->Category   = USB_IDC_CATEGORY_USBD;
   rp->Function   = function;
   rp->ParmPacket = parm_fp16;

   rt_idc_call(gpUSBDIDC, gdsUSBDIDC, usb16_fp16(rp));
   status = rp->rph.Status;
   g_rpu[i] = 0;
   return status;
}

static FARPTR16 idc_addr(void)
{
   return g_init16 ? g_init16->usbidc_fp16 : 0UL;
}

/* ---- client registration ------------------------------------------------------------ */
int usb_register_client(void)
{
   USHORT st;

   if (!g_usb16)
      return -1;
   g_usb16->reg_rd.usbIDC = idc_addr();
   g_usb16->reg_rd.usbDS  = g_data16_sel;

   st = usbd_call(USB_IDC_FUNCTION_REGISTER, usb16_fp16(&g_usb16->reg_rd));
   return (st & STERR) ? -1 : 0;
}

void usb_unregister_client(void)
{
   if (!g_usb16)
      return;
   g_usb16->reg_rd.usbIDC = idc_addr();
   g_usb16->reg_rd.usbDS  = g_data16_sel;
   usbd_call(USB_IDC_FUNCTION_UNREGISTER, usb16_fp16(&g_usb16->reg_rd));
}

/* ---- completion plumbing (submit sync_rb, wait) ------------------------------------- */
USHORT g_u_acc, g_u_done, g_u_stat, g_u_wait;

static int usb_submit_wait(UCHAR *tgl, UCHAR flip)
{
   RT_USBRB *rb = &g_usb16->sync_rb;
   USHORT st, fl = 0xFFFF;

   g_xfer.done   = 0;
   g_xfer.status = 0;
   g_xfer.actual = 0;
   rb->requestData1 = TAG_SYNC;
   g_seq++;
   rb->requestData2 = g_seq;
   rb->usbIDC       = idc_addr();
   rb->usbDS        = g_data16_sel;
   rb->category     = USB_IDC_CATEGORY_CLIENT;

   if (tgl) {
      fl = usb_txq_lock();
      if (*tgl)
         rb->flags |= USRB_FLAGS_DET_DTGGLEON;
   }
   st = usbd_call(USB_IDC_FUNCTION_ACCIO, usb16_fp16(rb));
   if (tgl) {
      if (!(st & STERR))
         *tgl ^= flip;
      if (fl != 0xFFFF)
         usb_txq_unlock(fl);
   }
   g_u_acc  = st;
   g_u_wait = 0;
   if (st & STERR)
      return -1;

   if (!g_xfer.done)
      KernBlock(EVT_XFER, (ULONG)g_xfer_timeout_ms, 0UL, NULL, NULL);

   g_u_done = (USHORT)g_xfer.done;
   if (!g_xfer.done) {
      g_u_wait = 1;
      if (rb->endPointId != 0) {
         g_usb16->cancel_sync.controllerId  = rb->controllerId;
         g_usb16->cancel_sync.deviceAddress = rb->deviceAddress;
         g_usb16->cancel_sync.endPointId    = rb->endPointId;
         usbd_call(USB_IDC_FUNCTION_CANCEL, usb16_fp16(&g_usb16->cancel_sync));
         if (!g_xfer.done)
            KernBlock(EVT_XFER, 1000UL, 0UL, NULL, NULL);
      }
      return -1;
   }

   g_u_stat = (USHORT)g_xfer.status;
   return (g_xfer.status == 0) ? 0 : -1;
}

/* ---- control transfer (caller holds usb_xfer_lock) ---------------------------------- */
int usb_ctrl_msg(usb_dev_t *dev, UCHAR bmRequestType, UCHAR bRequest,
                 USHORT wValue, USHORT wIndex, void *pData, USHORT len)
{
   RT_SETUP *setup;
   RT_USBRB *rb;
   int rc;

   if (!g_usb16 || !g_usb_buf_va || len > USBDMA_DATABUF_SZ)
      return -1;

   setup = dma_setup_va();
   setup->bmRequestType = bmRequestType;
   setup->bRequest      = bRequest;
   setup->wValue        = wValue;
   setup->wIndex        = wIndex;
   setup->wLength       = len;

   if (!(bmRequestType & 0x80) && pData && len)
      rt_movmem(dma_data_va(), pData, len);

   rb = &g_usb16->sync_rb;
   rt_setmem(rb, 0, (USHORT)sizeof(*rb));
   rb->controllerId  = dev->ctrlId;
   rb->deviceAddress = dev->devAddr;
   rb->endPointId    = USB_DEFAULT_CTRL_ENDPT;
   rb->flags         = USRB_FLAGS_TTYPE_SETUP;
   rb->buffer1       = dma_setup_fp16();
   rb->buffer1Length = (USHORT)sizeof(RT_SETUP);
   rb->buffer2       = dma_data_fp16();
   rb->buffer2Length = len;
   rb->serviceTime   = USB_DEFAULT_SRV_INTV;
   rb->maxPacketSize = USB_DEFAULT_PKT_SIZE;
   rb->maxErrorCount = USB_MAX_ERROR_COUNT;

   rc = usb_submit_wait(NULL, 0);

   if (rc == 0 && (bmRequestType & 0x80) && pData && len)
      rt_movmem(pData, dma_data_va(), len);

   return rc;
}

/* ---- bulk data toggle & endpoint MPS ------------------------------------------------ */
static UCHAR  g_tgl_out[16], g_tgl_in[16];
static USHORT g_tgl_bad;
static USHORT g_tgl_ret, g_tgl_pred;

static USHORT tgl_packets(USHORT len, USHORT mps)
{
   if (mps == 0 || len == 0)
      return 1;
   return (USHORT)((len + mps - 1) / mps);
}

static USHORT ep_mps(usb_dev_t *dev, UCHAR num, UCHAR in)
{
   UCHAR *p;
   USHORT i, tot;

   if (!dev->cfgDescLen)
      return 512;
   p   = dev->cfgDesc;
   tot = dev->cfgDescLen;
   i = 0;
   while ((USHORT)(i + 7) <= tot) {
      UCHAR len = p[i];
      if (len < 2)
         break;
      if (p[i + 1] == 0x05 && len >= 7 && (UCHAR)(p[i + 3] & 0x03) == 0x02 &&
          (UCHAR)(p[i + 2] & 0x0F) == num && (UCHAR)((p[i + 2] & 0x80) ? 1 : 0) == in)
         return (USHORT)((USHORT)p[i + 4] | ((USHORT)p[i + 5] << 8));
      i = (USHORT)(i + len);
   }
   return 512;
}

/* ---- synchronous bulk transfer ------------------------------------------------------ */
int usb_bulk_msg(usb_dev_t *dev, UCHAR endpoint, int dir,
                 void *pData, USHORT len, USHORT *pActual)
{
   RT_USBRB *rb;
   int rc;

   if (!g_usb16 || !g_usb_buf_va || len > USBDMA_DATABUF_SZ)
      return -1;

   usb_xfer_lock();
   if (dir == USB_DIR_OUT && pData && len)
      rt_movmem(dma_data_va(), pData, len);

   rb = &g_usb16->sync_rb;
   rt_setmem(rb, 0, (USHORT)sizeof(*rb));
   rb->controllerId  = dev->ctrlId;
   rb->deviceAddress = dev->devAddr;
   rb->endPointId    = endpoint;
   rb->flags         = (USHORT)(USRB_FLAGS_DET_BULK |
                                (dir == USB_DIR_IN ? USRB_FLAGS_TTYPE_IN
                                                   : USRB_FLAGS_TTYPE_OUT));
   if (dir == USB_DIR_IN && g_tgl_in[endpoint & 0x0F])
      rb->flags |= USRB_FLAGS_DET_DTGGLEON;
   rb->buffer1       = dma_data_fp16();
   rb->buffer1Length = len;
   rb->serviceTime   = USB_DEFAULT_SRV_INTV;
   rb->maxPacketSize = ep_mps(dev, (UCHAR)(endpoint & 0x0F), (UCHAR)(dir == USB_DIR_IN ? 1 : 0));
   rb->maxErrorCount = USB_MAX_ERROR_COUNT;

   if (dir == USB_DIR_OUT)
      rc = usb_submit_wait(&g_tgl_out[endpoint & 0x0F], (UCHAR)(tgl_packets(len, rb->maxPacketSize) & 1));
   else
      rc = usb_submit_wait(NULL, 0);

   if (dir == USB_DIR_IN && pData && len)
      rt_movmem(pData, dma_data_va(), len);
   if (pActual)
      *pActual = g_xfer.actual;
   usb_xfer_unlock();
   return rc;
}

/* ---- set configuration -------------------------------------------------------------- */
int usb_set_configuration(usb_dev_t *dev, UCHAR configValue)
{
   USHORT st;

   if (!g_usb16)
      return -1;
   rt_setmem(&g_usb16->setconf, 0, (USHORT)sizeof(g_usb16->setconf));
   g_usb16->setconf.controllerId       = dev->ctrlId;
   g_usb16->setconf.deviceAddress      = dev->devAddr;
   g_usb16->setconf.classDriverDS      = g_data16_sel;
   g_usb16->setconf.configurationValue = configValue;
   g_usb16->setconf.category           = USB_IDC_CATEGORY_CLIENT;

   st = usbd_call(USB_IDC_FUNCTION_SETCONF, usb16_fp16(&g_usb16->setconf));
   if (st & STERR)
      return -1;
   dev->configValue = configValue;
   return 0;
}

static void async_complete(RT_USBRB *rb);

/* ---- 32-bit IDC callback invoked by USBD.SYS (via usb_idc_entry_16 -> USB_IDC32_) --- */
void __cdecl rt_idc32(FARPTR16 rp_fp16)
{
   RP_GENIOCTL rp;
   USHORT rp_sel = FP16_SEL(rp_fp16);
   USHORT rp_off = FP16_OFF(rp_fp16);

   if (!FP16_VALID(rp_fp16))
      return;
   copy_from_sel16(&rp, rp_sel, rp_off, (USHORT)sizeof(rp));

   switch (rp.Function) {

   case USB_IDC_FUNCTION_PRCIRQ: {
      RT_USBRB rb;

      if (!FP16_VALID(rp.ParmPacket))
         break;
      copy_from_sel16(&rb, FP16_SEL(rp.ParmPacket), FP16_OFF(rp.ParmPacket), (USHORT)sizeof(rb));
      if (rb.requestData1 < 16UL) {
         async_complete(&rb);
         break;
      }
      if (rb.requestData2 != g_seq) {
         g_stale++;
         break;
      }
      g_xfer.status = rb.status;
      g_xfer.actual = rb.buffer1Length;
      g_xfer.done   = 1;
      KernWakeup(EVT_XFER, 0UL, NULL, 0UL);
      break;
   }

   case USB_IDC_FUNCTION_CHKSERV: {
      RT_USBSERVE cd;
      RT_DEVINFO  di;
      USHORT st = USB_IDC_RC_SERVREJCTD;

      if (FP16_VALID(rp.ParmPacket)) {
         copy_from_sel16(&cd, FP16_SEL(rp.ParmPacket), FP16_OFF(rp.ParmPacket), (USHORT)sizeof(cd));
         if (FP16_VALID(cd.pDeviceInfo)) {
            copy_from_sel16(&di, FP16_SEL(cd.pDeviceInfo), FP16_OFF(cd.pDeviceInfo), (USHORT)sizeof(di));
            if (di.descriptor.idVendor  == RTL8188EU_VID &&
                di.descriptor.idProduct == RTL8188EU_PID) {
               USHORT di_sel = FP16_SEL(cd.pDeviceInfo);
               USHORT cfg_off = (USHORT)(FP16_OFF(cd.pDeviceInfo) + (USHORT)(sizeof(RT_DEVINFO) - 1));
               UCHAR  hdr[4];
               USHORT tot;

               g_usbdev.pDevInfo = cd.pDeviceInfo;
               g_usbdev.ctrlId   = di.ctrlID;
               g_usbdev.devAddr  = di.deviceAddress;
               g_usbdev.portNum  = di.portNum;
               g_usbdev.attached = 1;

               copy_from_sel16(hdr, di_sel, cfg_off, 4);
               tot = (USHORT)((USHORT)hdr[2] | ((USHORT)hdr[3] << 8));
               if (tot == 0 || tot > sizeof(g_usbdev.cfgDesc))
                  tot = (USHORT)sizeof(g_usbdev.cfgDesc);
               copy_from_sel16(g_usbdev.cfgDesc, di_sel, cfg_off, tot);
               g_usbdev.cfgDescLen = tot;

               rt_setmem(g_tgl_out, 0, (USHORT)sizeof(g_tgl_out));
               rt_setmem(g_tgl_in,  0, (USHORT)sizeof(g_tgl_in));
               g_hw_ready  = 0;
               g_hw_failed = 0;
               st = USB_IDC_RC_OK;
            }
         }
      }
      /* Write status back to USBD's 16:16 RP_GENIOCTL (rph.Status is at offset 3) */
      copy_to_sel16(rp_sel, (USHORT)(rp_off + 3), &st, (USHORT)sizeof(st));
      break;
   }

   case USB_IDC_FUNCTION_DETDEV: {
      RT_USBDETACH dd;

      if (!g_usbdev.attached || !FP16_VALID(rp.ParmPacket))
         break;
      copy_from_sel16(&dd, FP16_SEL(rp.ParmPacket), FP16_OFF(rp.ParmPacket), (USHORT)sizeof(dd));
      if (dd.controllerId != g_usbdev.ctrlId || dd.deviceAddress != g_usbdev.devAddr)
         break;
      g_rx_run = 0;
      g_usbdev.attached   = 0;
      g_usbdev.pDevInfo   = 0UL;
      g_usbdev.cfgDescLen = 0;
      usb_tx_reset();
      rtl8188eu_nic_detach();
      break;
   }

   default:
      break;
   }
}

/* ===== asynchronous bulk RX / TX (data path) ========================================= */
#define TAG_RX0   10
#define TAG_TX0   2

#define RXN       1
#define RXBUFSZ   2048
USHORT          g_rxgap[5];
static ULONG    g_rx_tprev;
static UCHAR    g_rx_tgl;
static UCHAR    g_rx_ep;
USHORT          g_rx_run, g_rx_err, g_rx_errtot;
static USHORT   g_rx_fail, g_rx_lastrc, g_rx_laststat, g_rx_lastn, g_rx_done;

USHORT usb_ep_info(USHORT what)
{
   UCHAR *p;
   USHORT i, tot, n = 0;

   if (what == 10) return g_rx_run;
   if (what == 11) return g_rx_fail;
   if (what == 12) return g_rx_lastrc;
   if (what == 13) return g_rx_laststat;
   if (what == 14) return g_rx_lastn;
   if (what == 15) return g_rx_done;
   if (what == 16) return g_tgl_bad;
   if (what == 19) return g_rp_none;
   if (what == 20) return g_txq_reenter;
   if (what == 21) return g_cpu_tx;
   if (what == 22) return g_txq_tmo;
   if (what == 17) return (USHORT)((g_tgl_ret << 4) | g_tgl_pred);
   if (what == 18) return (USHORT)((g_tgl_out[2] << 8) | g_tgl_out[3]);
   if (!g_usbdev.attached)
      return 0xFFFF;
   if (what == 0) return g_usbdev.ctrlId;
   if (what == 1) return g_usbdev.portNum;
   if (what == 2) return ep_mps(&g_usbdev, g_rx_ep, 1);
   if (what == 3) return ep_mps(&g_usbdev, 2, 0);
   if (what == 4) return ep_mps(&g_usbdev, 3, 0);
   p   = g_usbdev.cfgDesc;
   tot = g_usbdev.cfgDescLen;
   for (i = 0; (USHORT)(i + 7) <= tot && p[i] >= 2; i = (USHORT)(i + p[i]))
      if (p[i + 1] == 0x05) {
         if (what >= 6 && n == (USHORT)(what - 6))
            return (USHORT)(((USHORT)p[i + 2] << 8) | p[i + 3]);
         n++;
      }
   if (what >= 6)
      return 0xFFFF;
   return n;
}

USHORT g_txlat_avg8, g_txlat_max, g_txlat_n;

typedef struct _txslot {
   ULONG  t0;
   UCHAR  busy;
   UCHAR  sent;
   UCHAR  ep;
   UCHAR  tgl0;
} txslot_t;
static txslot_t g_txs[USB_TXSLOTS];
USHORT          g_tx_busy, g_tx_err;
USHORT          g_tx_unstick;

/* Physical address of first/last byte of each contiguous USB DMA buffer */
USHORT usb_phys(USHORT i, USHORT half)
{
   ULONG p;

   if (i == 0)      p = g_usb_buf_phys + USBDMA_OFF_DATABUF;
   else if (i == 1) p = g_usb_buf_phys + USBDMA_OFF_DATABUF + USBDMA_DATABUF_SZ - 1;
   else if (i == 2) p = g_usb_buf_phys + USBDMA_OFF_RXRING;
   else if (i == 3) p = g_usb_buf_phys + USBDMA_OFF_RXRING + RXBUFSZ - 1;
   else if (i == 4) p = g_usb_buf_phys + USBDMA_OFF_TXBASE;
   else             p = g_usb_buf_phys + USBDMA_OFF_TXBASE + USB_TXBUF - 1;
   return half ? (USHORT)(p >> 16) : (USHORT)(p & 0xFFFFUL);
}

static int rx_submit(usb_dev_t *dev, UCHAR ep, UCHAR idx)
{
   RT_USBRB *rb = &g_usb16->rx_rb;
   USHORT st;

   rt_setmem(rb, 0, (USHORT)sizeof(*rb));
   rb->controllerId  = dev->ctrlId;
   rb->deviceAddress = dev->devAddr;
   rb->endPointId    = ep;
   rb->flags         = (USHORT)(USRB_FLAGS_DET_BULK | USRB_FLAGS_TTYPE_IN);
   if (g_rx_tgl)
      rb->flags |= USRB_FLAGS_DET_DTGGLEON;
   rb->buffer1       = dma_rx_fp16();
   rb->buffer1Length = RXBUFSZ;
   rb->serviceTime   = USB_DEFAULT_SRV_INTV;
   rb->maxPacketSize = ep_mps(dev, ep, 1);
   rb->maxErrorCount = USB_MAX_ERROR_COUNT;
   rb->requestData1  = (ULONG)(TAG_RX0 + idx);
   rb->usbIDC        = idc_addr();
   rb->usbDS         = g_data16_sel;
   rb->category      = USB_IDC_CATEGORY_CLIENT;
   st = usbd_call(USB_IDC_FUNCTION_ACCIO, usb16_fp16(rb));
   if (st & STERR) {
      g_rx_fail++;
      g_rx_lastrc = st;
      return -1;
   }
   return 0;
}

int usb_rx_start(usb_dev_t *dev, UCHAR ep)
{
   UCHAR i;

   g_rx_ep  = ep;
   g_rx_tgl = g_tgl_in[ep & 0x0F];
   g_rx_run = 1;
   for (i = 0; i < RXN; i++)
      if (rx_submit(dev, ep, i) != 0) {
         g_rx_run = 0;
         return -1;
      }
   return 0;
}

void usb_rx_stop(void)
{
   g_rx_run = 0;
}

USHORT usb_tx_alloc(void)
{
   USHORT i;

   for (i = 0; i < USB_TXSLOTS; i++)
      if (!rt_tas(&g_txs[i].busy)) {
         rt_atomic_inc(&g_tx_busy);
         return i;
      }
   return 0xFFFF;
}

UCHAR *usb_tx_buf(USHORT slot)
{
   return dma_tx_va(slot);
}

void usb_tx_release(USHORT slot)
{
   if (g_txs[slot].busy) {
      g_txs[slot].sent = 0;
      g_txs[slot].busy = 0;
      rt_atomic_dec(&g_tx_busy);
   }
}

void usb_tx_reset(void)
{
   USHORT i;

   for (i = 0; i < USB_TXSLOTS; i++) {
      g_txs[i].sent = 0;
      g_txs[i].busy = 0;
   }
   g_tx_busy = 0;
}

USHORT usb_tx_oldest_ms(void)
{
   ULONG  now = rtl8188eu_ms(), a;
   USHORT i, m = 0;

   for (i = 0; i < USB_TXSLOTS; i++)
      if (g_txs[i].busy && g_txs[i].sent) {
         a = now - g_txs[i].t0;
         if (a > 60000UL)
            a = 60000UL;
         if ((USHORT)a > m)
            m = (USHORT)a;
      }
   return m;
}

int usb_tx_unstick(usb_dev_t *dev, USHORT ms)
{
   ULONG  now = rtl8188eu_ms(), oldest;
   USHORT i, j, fl;
   UCHAR  ep, tg;
   int    did = 0;

   if (!dev->attached || usb_tx_oldest_ms() < ms)
      return 0;
   fl = usb_txq_lock();
   if (fl == 0xFFFF)
      return 0;
   for (i = 0; i < USB_TXSLOTS; i++) {
      if (!g_txs[i].busy || !g_txs[i].sent || now - g_txs[i].t0 < (ULONG)ms)
         continue;
      ep = g_txs[i].ep;
      tg = g_txs[i].tgl0;
      oldest = g_txs[i].t0;
      for (j = 0; j < USB_TXSLOTS; j++)
         if (g_txs[j].busy && g_txs[j].sent && g_txs[j].ep == ep && (long)(g_txs[j].t0 - oldest) < 0L) {
            oldest = g_txs[j].t0;
            tg = g_txs[j].tgl0;
         }
      for (j = 0; j < USB_TXSLOTS; j++)
         if (g_txs[j].busy && g_txs[j].sent && g_txs[j].ep == ep)
            g_txs[j].t0 = now;
      g_usb16->cancel_tx.controllerId  = dev->ctrlId;
      g_usb16->cancel_tx.deviceAddress = dev->devAddr;
      g_usb16->cancel_tx.endPointId    = ep;
      usbd_call(USB_IDC_FUNCTION_CANCEL, usb16_fp16(&g_usb16->cancel_tx));
      g_tgl_out[ep & 0x0F] = tg;
      g_tx_unstick++;
      did = 1;
   }
   usb_txq_unlock(fl);
   return did;
}

int usb_tx_submit_locked(usb_dev_t *dev, UCHAR ep, USHORT slot, USHORT len)
{
   USHORT    st;
   txslot_t *t = &g_txs[slot];
   RT_USBRB *rb = &g_usb16->tx_rb[slot];

   t->t0 = rtl8188eu_ms();
   rt_setmem(rb, 0, (USHORT)sizeof(*rb));
   rb->controllerId  = dev->ctrlId;
   rb->deviceAddress = dev->devAddr;
   rb->endPointId    = ep;
   rb->flags         = (USHORT)(USRB_FLAGS_DET_BULK | USRB_FLAGS_TTYPE_OUT);
   if (g_tgl_out[ep & 0x0F])
      rb->flags |= USRB_FLAGS_DET_DTGGLEON;
   rb->buffer1       = dma_tx_fp16(slot);
   rb->buffer1Length = len;
   rb->serviceTime   = USB_DEFAULT_SRV_INTV;
   rb->maxPacketSize = ep_mps(dev, ep, 0);
   rb->maxErrorCount = USB_MAX_ERROR_COUNT;
   rb->requestData1  = (ULONG)(TAG_TX0 + slot);
   rb->usbIDC        = idc_addr();
   rb->usbDS         = g_data16_sel;
   rb->category      = USB_IDC_CATEGORY_CLIENT;
   t->ep             = ep;
   t->tgl0           = g_tgl_out[ep & 0x0F];
   t->sent           = 1;
   st = usbd_call(USB_IDC_FUNCTION_ACCIO, usb16_fp16(rb));
   if (st & STERR) {
      usb_tx_release(slot);
      g_tx_err++;
      return -1;
   }
   g_tgl_out[ep & 0x0F] ^= (UCHAR)(tgl_packets(len, rb->maxPacketSize) & 1);
   return 0;
}

int usb_tx_submit(usb_dev_t *dev, UCHAR ep, USHORT slot, USHORT len)
{
   USHORT fl;
   int    rc;

   fl = usb_txq_lock();
   if (fl == 0xFFFF) {
      usb_tx_release(slot);
      return -2;
   }
   rc = usb_tx_submit_locked(dev, ep, slot, len);
   usb_txq_unlock(fl);
   return rc;
}

static void async_complete(RT_USBRB *rb)
{
   ULONG tag = rb->requestData1;

   if (tag >= TAG_RX0 && tag < (ULONG)(TAG_RX0 + RXN)) {
      UCHAR  idx = (UCHAR)(tag - TAG_RX0);
      USHORT n = (USHORT)rb->buffer1Length;

      {
         ULONG  tn = rtl8188eu_ms();
         USHORT gp = (USHORT)(tn - g_rx_tprev);

         g_rx_tprev = tn;
         g_rxgap[gp == 0 ? 0 : gp < 3 ? 1 : gp < 10 ? 2 : gp < 20 ? 3 : 4]++;
      }
      g_rx_done++;
      g_rx_laststat = (USHORT)rb->status;
      g_rx_lastn = n;
      if (rb->status == 0 && n <= RXBUFSZ) {
         g_rx_err = 0;
         g_rx_tgl ^= (UCHAR)(((n >> 9) + (n < RXBUFSZ ? 1 : 0)) & 1);
         g_tgl_ret  = (USHORT)((rb->flags & USRB_FLAGS_DET_DTGGLEON) ? 1 : 0);
         g_tgl_pred = (USHORT)(g_rx_tgl ^ 1);
         if (g_tgl_ret != g_tgl_pred)
            g_tgl_bad++;
         if (n > 0)
            rtl_rx_feed(dma_rx_va(), n);
      } else {
         g_rx_err++;
         g_rx_errtot++;
      }
      if (g_rx_run && g_usbdev.attached && g_rx_err < 16)
         rx_submit(&g_usbdev, g_rx_ep, idx);
      else
         g_rx_run = 0;
      return;
   }
   if (tag >= TAG_TX0 && tag < (ULONG)(TAG_TX0 + USB_TXSLOTS)) {
      USHORT slot = (USHORT)(tag - TAG_TX0);
      USHORT dt   = (USHORT)(rtl8188eu_ms() - g_txs[slot].t0);

      g_txlat_n++;
      g_txlat_avg8 = (USHORT)(g_txlat_avg8 - (g_txlat_avg8 >> 3) + dt);
      if (dt > g_txlat_max)
         g_txlat_max = dt;
      if (rb->status != 0)
         g_tx_err++;
      usb_tx_release(slot);
   }
}
