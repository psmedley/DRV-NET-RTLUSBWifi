/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * mem.c - GDT selector allocation, contiguous low-memory USB DMA block, and physical
 * address mapping for mixed 16/32-bit OS/2 USB WiFi drivers (KEE32).
 *
 * Uses KernVMAlloc + KernLinToPageList so the USB DMA buffers live in one physically
 * contiguous low-memory kernel block accessible simultaneously via flat 0:32 pointers
 * (g_usb_buf_va) and a permanent 16:16 GDT selector (g_usb_buf_sel) for USBD.SYS / HCDs.
 * Only 6 GDT selectors are allocated at INIT:
 *   [0..3] g_ndis_rx_sel[4] : 4 x 64 KB NDIS 16:16 ReceiveChain buffers
 *   [4]    g_scr_tx_sel     : 1 interrupt-safe scratch selector for NDIS TransmitChain ptrType==0
 *   [5]    g_usb_buf_sel    : 1 permanent selector for the contiguous 20 KB USB DMA buffer block
 */
#include "os2dd.h"
#include "usb16.h"

USHORT g_ndis_rx_sel[4];
USHORT g_scr_tx_sel;
USHORT g_usb_buf_sel;
UCHAR *g_usb_buf_va;
ULONG  g_usb_buf_phys;
ULONG  g_usb_buf_size;

/* INIT (Ring 0): allocate 6 GDT selectors and the contiguous low-memory USB DMA block. */
int mem_init(void)
{
   void  *va = NULL;
   short  sel = 0;
   KEEVMPageList pl;
   ULONG  nrpages = 0;
   USHORT i;

   if (!g_init16 || rt_dh_alloc_gdt16(6))
      return -1;
   for (i = 0; i < 4; i++)
      g_ndis_rx_sel[i] = g_init16->gdt_sels[i];
   g_scr_tx_sel  = g_init16->gdt_sels[4];
   g_usb_buf_sel = g_init16->gdt_sels[5];

   /* Allocate physically contiguous fixed LOW kernel memory (no USEHIGHMEM) so 16-bit
    * USBD/HCD VirtToPhys and 32-bit flat access both work unconditionally. */
   if (KernVMAlloc(USBDMA_TOTAL_SIZE, KEE_VMA_FIXED | KEE_VMA_CONTIG, &va, (void **)-1, &sel) != 0 || !va)
      return -2;
   if (KernLinToPageList(va, 4096UL, &pl, &nrpages) != 0) {
      KernVMFree(va);
      return -3;
   }
   if (rt_dh_lin_to_gdt(g_usb_buf_sel, (ULONG)va, USBDMA_TOTAL_SIZE) != 0) {
      KernVMFree(va);
      return -4;
   }
   rt_setmem(va, 0, (USHORT)USBDMA_TOTAL_SIZE);
   g_usb_buf_va   = (UCHAR *)va;
   g_usb_buf_phys = pl.addr;
   g_usb_buf_size = USBDMA_TOTAL_SIZE;
   return 0;
}

/* Task-time physical-to-linear mapping (same algorithm as iwlwifi / uniaud32 __ioremap). */
void *phys_ioremap(ULONG phys, ULONG size)
{
   ULONG off  = phys & 0xFFFUL;
   ULONG base = phys & ~0xFFFUL;
   ULONG len  = (size + off + 0xFFFUL) & ~0xFFFUL;
   void *va   = NULL;
   short sel  = 0;

   if (!len)
      len = 4096UL;
   if (KernVMAlloc(len, KEE_VMA_PHYS, &va, (void **)&base, &sel) != 0 || !va)
      return NULL;
   return (void *)((UCHAR *)va + off);
}

void phys_iounmap(void *va)
{
   if (va)
      KernVMFree((void *)(((ULONG)va) & ~0xFFFUL));
}
