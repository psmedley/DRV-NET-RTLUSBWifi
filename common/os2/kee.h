/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * kee.h - Self-contained OS/2 Kernel Execution Environment (KEE32) declarations.
 *
 * No IBM DDK headers or implib are required: all KEE ordinals are imported directly
 * in the driver's .lnk file, and __syscall (__System) produces undecorated symbol names
 * matching those imports under Open Watcom wcc386.
 */
#ifndef RTL_KEE_H
#define RTL_KEE_H

typedef unsigned long APIRET;

/* KernBlock flags */
#define KEE_BLOCK_NOSIGNALS     0x00000001UL
#define KEE_BLOCK_SPINLOCK      0x00000002UL
#define KEE_BLOCK_EXMUTEXLOCK   0x00000004UL
#define KEE_BLOCK_SHMUTEXLOCK   0x00000008UL
#define KEE_BLOCK_NOACQUIRE     0x00000010UL

/* KernWakeup flags */
#define KEE_WAKE_SINGLE         0x00000001UL
#define KEE_WAKE_PRIOINCR       0x00000004UL
#define KEE_WAKE_RETDATA        0x00000008UL

/* KernVMAlloc flags (identical to DevHlp_VMAlloc VMDHA_*) */
#define KEE_VMA_16MB            0x00000001UL
#define KEE_VMA_FIXED           0x00000002UL
#define KEE_VMA_SWAP            0x00000004UL
#define KEE_VMA_CONTIG          0x00000008UL
#define KEE_VMA_PHYS            0x00000010UL
#define KEE_VMA_PROCESS         0x00000020UL
#define KEE_VMA_SGSCONT         0x00000040UL
#define KEE_VMA_GETSEL          0x00000080UL
#define KEE_VMA_RESERVE         0x00000100UL
#define KEE_VMA_SHARED          0x00000400UL
#define KEE_VMA_USEHIGHMEM      0x00000800UL

/* KernVMLock flags (identical to DevHlp_VMLock VMDHL_*) */
#define KEE_VML_NOTBLOCK        0x00000001UL
#define KEE_VML_CONTIG          0x00000002UL
#define KEE_VML_16M             0x00000004UL
#define KEE_VML_WRITEABLE       0x00000008UL
#define KEE_VML_LONGLOCK        0x00000010UL
#define KEE_VML_VERIFYONLY      0x00000020UL

#pragma pack(push, 1)
typedef struct {
   unsigned char lock[12];
} KEEVMLock;

typedef struct {
   unsigned long addr;
   unsigned long size;
} KEEVMPageList;
#pragma pack(pop)

/* KEE ordinals imported via .lnk */
extern APIRET __syscall KernBlock(unsigned long id, unsigned long timeout, unsigned long flags,
                                  void *ptr, unsigned long *retdata);
extern APIRET __syscall KernWakeup(unsigned long id, unsigned long flags, unsigned long *ptr,
                                   unsigned long retdata);
extern void   __syscall KernSerialize16BitDD(void);
extern void   __syscall KernUnserialize16BitDD(void);
extern void   __syscall KernArmHook(unsigned long hook, unsigned long data);
extern APIRET __syscall KernAllocateContextHook(void *pfHandler, unsigned long flags,
                                                unsigned long *pHook);
extern APIRET __syscall KernCopyIn(void *trgt, void *src, unsigned long size);
extern APIRET __syscall KernCopyOut(void *trgt, void *src, unsigned long size);
extern APIRET __syscall KernVMAlloc(unsigned long size, unsigned long flags, void **linaddr,
                                    void **physaddr, short *sel);
extern APIRET __syscall KernVMFree(void *linaddr);
extern APIRET __syscall KernVMLock(unsigned long flags, void *linaddr, unsigned long size,
                                   KEEVMLock *lock, KEEVMPageList *pglist, unsigned long *pgcnt);
extern APIRET __syscall KernVMUnlock(KEEVMLock *lock);
extern APIRET __syscall KernLinToPageList(void *linaddr, unsigned long size,
                                          KEEVMPageList *list, unsigned long *pgcnt);
extern unsigned long __syscall KernSelToFlat(unsigned long addr16);

/* KEE ordinal 90: Global Info Segment itself (SIS_MsCount is ULONG at byte offset +4) */
extern unsigned char _KernSISData[];
#pragma aux _KernSISData "_KernSISData"

#endif
