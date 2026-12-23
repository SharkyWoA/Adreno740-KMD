/*
 * adreno740.h - WDDM 2.7 Full Display (3048x2032 @ 120Hz Dual-DSI + DP Alt-Mode)
 * and 3D Adreno 740 KMD with Per-Process GpuMmu Virtual Address Isolation & WSL2 GPU Support
 * for Xiaomi Pad 6S Pro (sheng, SM8550).
 */
#pragma once

#define DXGKDDI_INTERFACE_VERSION DXGKDDI_INTERFACE_VERSION_WDDM2_7

#include <ntifs.h>
#include <ntstrsafe.h>
#include <dispmprt.h>
#include <d3dkmddi.h>
#include <intrin.h>

#include "msm_drm_k.h"
#include "adreno740_escape.h"
#include "a740_sched.h"

#define A740_POOL_TAG       '047A'

/* Adreno 740 (SM8550) identity and memory geometry */
#define A740_CHIP_ID        0x43050a01ULL
#define A740_GPU_ID         740ULL
#define A740_GMEM_BASE      0x01000000ULL
#define A740_GMEM_SIZE      0x00300000ULL   /* 3 MiB GMEM */
#define A740_HBB            16ULL
#define A740_MAX_FREQ_HZ    680000000ULL
#define A740_UCHE_TRAP      0x0001FFFFFFFFF000ULL /* 49-bit top page in TTBR1 (matches hw.c 0x0E09/0x0E0A) */
#define A740_SMMU_PA_LIMIT  0x0000000FFFFFFFFFLL  /* 36-bit OAS (< 64 GB) */

/* Kernel CB0 GPU VA offsets (added to HwKernVaBase(): TTBR1 0x0001FF8000000000ULL when split, else 0) */
#define A740_OFF_SQE                 0x00100000ULL /* 19 pages (76 KiB) RO+X */
#define A740_OFF_RING                0x00200000ULL /* 4 rings x 8 pages (128 KiB total, 32 KiB per ring) */
#define A740_RING_STRIDE_BYTES       0x00008000ULL /* 32 KiB = 8192 dwords per ring */
#define A740_OFF_MEMPTRS             0x00300000ULL /* 1 page: 4 rings x 64 B memptrs stride */
#define A740_OFF_PWRUP               0x00301000ULL /* 1 page pwrup reglist */
#define A740_OFF_SCRATCH             0x00302000ULL /* 1 page internal scratch */
#define A740_OFF_PREEMPT_POSTAMBLE   0x00303000ULL /* 1 page KMD preemption postamble IB */
#define A740_OFF_PREEMPT_SMMU        0x00304000ULL /* 4 pages: 1 A740_CP_SMMU_INFO page per ring 0..3 */
#define A740_OFF_PREEMPT             A740_OFF_PREEMPT_SMMU
/* 4 x 4192 KiB (1048 pages each, aligned to 0x440000) in TTBR1 kernel VA space (split pagetables) */
#define A740_OFF_PREEMPT_REC_BASE    0x02000000ULL
#define A740_PREEMPT_REC_STRIDE      0x00440000ULL

#define A740_VA_SQE         A740_OFF_SQE
#define A740_VA_RING        A740_OFF_RING
#define A740_VA_MEMPTRS     A740_OFF_MEMPTRS
#define A740_VA_PWRUP       A740_OFF_PWRUP
#define A740_VA_SCRATCH     A740_OFF_SCRATCH
#define A740_VA_PREEMPT     A740_OFF_PREEMPT

/* Per-process TTBR0 User VA window (39-bit IAS, 4 KiB pages) */
#define A740_VA_USER_START       0x02000000ULL    /* Above 3 MiB GMEM window */
#define A740_VA_USER_END_LEGACY  0x1F0000000ULL   /* 7.71875 GiB legacy shared TTBR0 fallback */
#define A740_VA_USER_END_SPLIT   0x1000000000ULL  /* 64 GiB private per-process TTBR0 VA space */
#define A740_VA_USER_END         A740_VA_USER_END_LEGACY

/* VidMM Aperture Segment ("GART") - 1 GiB mapped aperture, 4 GiB shared commit limit */
#define A740_APERTURE_BASE         0xC0000000ULL
#define A740_APERTURE_SIZE         (1024ULL * 1024ULL * 1024ULL)
#define A740_APERTURE_COMMIT_LIMIT (4096ULL * 1024ULL * 1024ULL)

typedef struct _A740_AS A740_AS;

typedef struct _A740_FAULT_INFO {
    ULONG     Count;
    ULONG     Fsr;
    ULONGLONG Far;
    ULONG     Fsynr0;
    ULONG     Fsynr1;
    ULONG     UcheClientPf;
    ULONG     RbbmStatus;
    ULONG     CpRptr;
    USHORT    ActiveAsid;
    USHORT    Reserved0;
    ULONGLONG ActiveTtbr0;
    CHAR      BlockName[32];
} A740_FAULT_INFO;

struct _A740_BO;

typedef struct _A740_MAP {
    LIST_ENTRY       Link;
    LIST_ENTRY       HashLink;
    struct _A740_BO *Bo;
    PEPROCESS        Process;
    PVOID            UserVa;
} A740_MAP;

typedef struct _A740_BO_VMA {
    LIST_ENTRY Link;
    A740_AS   *As;
    ULONGLONG  Iova;
    BOOLEAN    Softpinned;
    BOOLEAN    PtesMapped;
} A740_BO_VMA;

#define A740_BO_MAX_ACTIVE_ASIDS 4u

typedef struct _A740_BO {
    LIST_ENTRY Link;
    LIST_ENTRY PurgeLink;
    LIST_ENTRY SharedLink;
    ULONG      Handle;
    LONG       Refs;
    SIZE_T     Size;
    ULONG      Flags;
    ULONG      Madv;       /* MSM_MADV_WILLNEED / MSM_MADV_DONTNEED / __MSM_MADV_PURGED */
    BOOLEAN    OnPurgeLru;
    BOOLEAN    OnSharedList;
    PMDL       Mdl;
    PVOID      KernelVa;
    ULONGLONG  Iova;       /* Primary/default IOVA (kept in sync with primary VMA) */
    A740_AS   *PrimaryAs;  /* Address space of primary VMA */
    BOOLEAN    Softpinned;
    BOOLEAN    Contiguous;
    BOOLEAN    ScatteredWc; /* Scattered 4KB MmWriteCombined pages (zero <4GB contig pressure!) */
    BOOLEAN    IsCompositorBo; /* Allocated by DWM / critical compositor process */
    BOOLEAN    HasVmBind;      /* Mapped via DRM_MSM_VM_BIND sparse op (never evict) */
    BOOLEAN    VidMmBacked;    /* Physical pages owned/paged by Windows dxgmms2 (never TgFreePhysicalMdl) */
    BOOLEAN    VidMmResident;  /* TRUE while dxgmms2 has committed all PFNs and SMMU PTEs are mapped */
    BOOLEAN    VidMmEvicting;  /* TRUE while MsmBoVidMmEvictPages is draining/unmapping outside g_BoLock */
    KMUTEX     VidMmLock;      /* Serializes paging and non-submit VMA changes. Acquire before g_BoLock. */
    PKEVENT    VidMmDrain;     /* Single eviction waiter, protected by g_BoLock */
    ULONG      VidMmCommits;
    PVOID      VidMmBackingAlloc; /* Genuine TOPAZGPU_ALLOC_VIDMM_BO owner; only it may commit/evict pages */
    BOOLEAN    Evicted;        /* Physical pages evicted to pageable section (or all-zero) */
    BOOLEAN    EvictBusy;      /* Eviction or restore currently in progress outside g_BoLock */
    BOOLEAN    EvictAbort;     /* Concurrent waiter requested in-flight eviction to abort */
    ULONGLONG  LastUsed100ns;  /* Last QPC 100ns timestamp when BO was created/submitted/mapped */
    PVOID      EvictSection;   /* Referenced pageable kernel section object (NULL if all-zero) */
    PUCHAR     EvictBitmap;    /* 1-bit-per-4KB-page non-zero bitmap (NULL if all-zero) */
    ULONG      EvictNonZeroPages; /* Compacted 4KB page count stored in EvictSection */
    ULONGLONG  ScanId; /* unique across GEM handle and pool address reuse */
    ULONG      ConsumerFence;
    volatile LONG PresentedDwmSubmitSeq;
    volatile LONG DisplaySeen; /* Only objects dispatched to a target need a display snapshot. */
    volatile LONG LastWriteFence;
    volatile LONG LastWriteFenceByRing[A740_NR_RINGS]; /* Per-ring producer write fences (prevents cross-ring preemption races!) */
    volatile LONG LastWriteEpoch; /* HwRecoveryEpoch() when LastWriteFenceByRing was stamped */
    volatile LONG IsUbwcScanout;  /* 1 once BO has been dispatched to DPU9 UBWC 4.0 scanout */
    volatile LONG UntrackedAccess;
    ULONG      MdssIova;    /* Cached 32-bit MDSS SMMU Stage-1 IOVA (0x40000000..0x7FFFFFFF), 0 if unmapped */
    USHORT     OwnerAsid;
    volatile LONG ActiveAsids[A740_BO_MAX_ACTIVE_ASIDS]; /* Lock-free per-device ASIDs (incl. VM_BIND / SET_IOVA) for DIRQL fence sync */
    ULONG      LastFence;
    ULONG      LastRing;   /* Ring (0..3) that stamped LastFence, or 0xFFFFFFFFu if none */
    volatile ULONG SubmitPins; /* Count of in-flight Submit() calls between Phase 1 and Phase 3 */
    LIST_ENTRY Maps;
    LIST_ENTRY Vmas;
    LIST_ENTRY Owners;     /* Per-BO BO_OWN list (O(1) GEM_CLOSE / GEM_OPEN ownership checks) */
    CHAR       Name[32];
    ULONG      MetadataLen;
    UCHAR      Metadata[256];
} A740_BO;

struct _A740_PROCESS;

typedef struct _A740_ALLOCATION {
    volatile LONG         Refs;
    struct topazgpu_alloc Desc;
    SIZE_T                Size;
    A740_BO              *Bo;
    struct _A740_PROCESS *VidMmOwnerProcess;
    LIST_ENTRY            VidMmProcLink;
    ULONGLONG             VidMmGpuVa;
    BOOLEAN               OnVidMmProcList;
    PMDL                  ApMdl;
    PMDL                  ApPartial;
    PVOID                 ApVa;
    SIZE_T                ApBytes;
    PMDL                  PtMdl;
    PVOID                 PtVa;
    SIZE_T                PtMappedPages;
    struct _A740_ALLOCATION *PanelRetireNext; /* deferred DPU latch, g_ScanLock */
} A740_ALLOCATION;

typedef struct _A740_PROCESS {
    HANDLE                  hDxgkProcess;
    HANDLE                  hKmdVmWorkerProcess;
    UINT                    Flags;
    USHORT                  Asid;
    USHORT                  Reserved0;
    ULONG                   CtxSeqno;
    D3DGPU_PHYSICAL_ADDRESS RootPageTable;
    UINT                    NumRootEntries;
    ULONGLONG               Ttbr0Pa;
    A740_AS                *As;         /* Per-process isolated TTBR0 SMMU address space */
    BOOLEAN                 IsCritical; /* Compositor / critical system process (dwm/csrss/winlogon/LogonUI) */
    BOOLEAN                 IsVmProcess;
    BOOLEAN                 IsLinuxVm;
    GUID                    VmGuid;
    KSPIN_LOCK              VmLock;
    LIST_ENTRY              VidMmAllocs;
    A740_VM_SPACE           Vm;
} A740_PROCESS;

#define A740_NUM_NODES      3u
#define A740_NODE_3D        0u
#define A740_NODE_PAGING    1u
#define A740_NODE_3D_VA     2u

typedef struct _A740_ADAPTER {
    PDEVICE_OBJECT    Pdo;
    DXGKRNL_INTERFACE Dxgk;
    BOOLEAN           Started;
    ULONGLONG         VramReservationBase;
    ULONG             LastSubmittedFence[A740_NUM_NODES];
    ULONG             LastCompletedFence[A740_NUM_NODES];
} A740_ADAPTER;

typedef struct _A740_DEVICE {
    A740_ADAPTER *Adapter;
    A740_PROCESS *Process;
    A740_AS      *MsmAs;    /* Per-device (drm_file) isolated TTBR0 SMMU address space (lazy) */
    LIST_ENTRY    OwnedBos; /* Per-device BO_OWN list (O(K) MsmReleaseOwner, guarded by g_BoLock) */
    HANDLE        hRtDevice;
    ULONG         Pasid;
    ULONG         LastWaitScanBoHandle; /* Previous swapchain BO rotated through WAIT_SCANOUT_IDLE */
    ULONG         LastDwmComposeSeq;    /* Last g_DwmLastFlipSubmitSeq observed by this client */
    BOOLEAN       CtxRestoreDone;
    volatile LONG SubmitCount;
} A740_DEVICE;

typedef struct _A740_CONTEXT {
    A740_DEVICE            *Device;
    A740_PROCESS           *Process;
    ULONG                   NodeOrdinal;
    ULONG                   OwnerPid;
    BOOLEAN                 VirtualAddressing;
    D3DGPU_PHYSICAL_ADDRESS RootPageTable;
    UINT                    NumRootEntries;
    ULONGLONG               LastTtbr0Pa;
    USHORT                  LastAsid;
    USHORT                  Reserved0;
} A740_CONTEXT;

#define A740_CMD_NOP       0
#define A740_CMD_BLT       1
#define A740_CMD_FILL      2
#define A740_CMD_PG_FILL   3
#define A740_CMD_TELEM     4
#define A740_TELEM_MAGIC   0x54454C4Du /* 'TELM' */
#define A740_CMD_MAX_RECTS 8

typedef struct _A740_CMD {
    ULONG            Op;
    ULONG            NumRects;
    A740_ALLOCATION *Src;
    A740_ALLOCATION *Dst;
    RECT             SrcRect;
    RECT             DstRect;
    RECT             Rects[A740_CMD_MAX_RECTS];
    SIZE_T           Bytes;
    ULONG            Color;
    ULONG            SrcSeg;
    ULONG            DstSeg;
    ULONGLONG        SrcAddr;
    ULONGLONG        DstAddr;
} A740_CMD;

/* log.c */
VOID LogOpen(VOID);
VOID LogFlush(VOID);
VOID LogClose(VOID);
VOID LogPrint(_In_z_ _Printf_format_string_ PCSTR Fmt, ...);

/* smc_arm64.S */
VOID A740SmcCall(ULONGLONG Regs[8]);

/* hw.c */
VOID      HwInit(VOID);
VOID      HwBindInterruptLock(PDXGKRNL_INTERFACE Dxgk);
BOOLEAN   HwStart(VOID);
VOID      HwHaltForCleanup(VOID);
VOID      HwStop(VOID);
BOOLEAN   HwReady(VOID);
BOOLEAN   HwWedged(VOID);
BOOLEAN   HwRecover(VOID);
VOID      HwRecoverTranslationFault(VOID);
ULONG     HwFaultCount(VOID);
ULONG     HwSuspendCount(VOID);
VOID      HwGetLastFaultInfo(A740_FAULT_INFO *Out);
BOOLEAN   HwSplitPagetables(VOID);
ULONGLONG HwKernVaBase(VOID);
ULONGLONG HwUserVaEnd(VOID);
ULONGLONG HwTimestamp(VOID);
ULONG     HwCompletedFence(VOID);
BOOLEAN   HwIsFenceDonePublic(ULONG Fence);
ULONG     HwLastSubmittedFence(VOID);
ULONG     HwQueueTag(ULONG Prio);
ULONG     HwRingLastSubmittedFence(ULONG Ring);
ULONG     HwRecoveryEpoch(VOID);
ULONG     HwMaxRingSubmittedFence(VOID);
BOOLEAN   HwWaitFenceEx(ULONG Fence, ULONG TimeoutMs, BOOLEAN WedgeOnTimeout);
BOOLEAN   HwWaitFence(ULONG Fence, ULONG TimeoutMs);
NTSTATUS  HwSubmit(const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence);
NTSTATUS  HwSubmitPrio(ULONG Prio, const ULONGLONG *IbIova, const ULONG *IbDwords, ULONG Count, PULONG Fence);
/* Sampled per-call durations in 100 ns units. */
typedef struct {
    ULONGLONG Inputs, BoLock, CrossLock, Peer, HwLock, Space, Hw, Scanout, ComposeDelay;
    ULONG PeerMask, QueueTag, FifoInputs, InputMiss, PeerPasses, PeerAsMask;
} A740_SUBMIT_TIMING;

static inline ULONGLONG A740Time100ns(VOID)
{
    ULONGLONG qpc;
    return KeQueryInterruptTimePrecise(&qpc);
}

NTSTATUS  HwSubmitPrioEx(ULONG Prio, A740_AS *As, const ULONGLONG *IbIova, const ULONG *IbDwords,
                         const BOOLEAN *IbIsCtxRestore, ULONG Count, PULONG Fence, ULONG QueueTag,
                        A740_RING_WAIT *Space, A740_SUBMIT_TIMING *Timing);
VOID      HwTriggerPreempt(ULONG TargetRing);
NTSTATUS  HwSetPowerFState(UINT FState);
UINT      HwCurrentFState(VOID);
ULONGLONG HwCurrentFreqHz(VOID);
BOOLEAN   HwIfpcEnabled(VOID);
BOOLEAN   HwIsr(PBOOLEAN QueueDpc);
VOID      HwDpc(VOID);
VOID      HwArmFenceIrq(VOID);
ULONG     HwIrqCount(VOID);
ULONGLONG HwReadGpuBusyCycles(VOID);
VOID      HwAccountBusyCycles(VOID);
ULONG     HwTakePidBusyUs(ULONG Pid, BOOLEAN SweepOrphans, ULONG MaxUs);
VOID      HwRefundPidBusyUs(ULONG Pid, ULONG UnspentUs);
VOID      HwDebitPidBusyUs(ULONG Pid, ULONG OvershootUs);
ULONG     HwLastSubmittedFenceForPid(ULONG Pid);
ULONG     HwReadTsens(VOID);

/* Per-device / per-process TTBR0 SMMU address spaces (fine-grained per-AS lock, targeted TLBIASID) */
USHORT    HwAsidAlloc(VOID);
VOID      HwAsidFree(USHORT Asid);
ULONG     HwNextCtxSeqno(VOID);
A740_AS  *HwDefaultAs(VOID);
A740_AS  *HwAsCreate(USHORT Asid, ULONG CtxSeqno);
A740_AS  *HwAsCreateDevice(PVOID ProcessTag);
VOID      HwAsAddRef(A740_AS *As);
VOID      HwAsRelease(A740_AS *As);
ULONGLONG HwAsTtbr0Pa(const A740_AS *As);
USHORT    HwAsId(const A740_AS *As);
PVOID     HwAsProcessTag(const A740_AS *As);
ULONG     HwAsLastFence(const A740_AS *As);
ULONG     HwAsLastRingFence(const A740_AS *As, ULONG Ring);
ULONG     HwAsidLastFence(USHORT Asid);
ULONGLONG HwAsVaAlloc(A740_AS *As, SIZE_T Size);
BOOLEAN   HwAsVaReserve(A740_AS *As, ULONGLONG Va, SIZE_T Size);
VOID      HwAsVaFree(A740_AS *As, ULONGLONG Va, SIZE_T Size);
BOOLEAN   HwPrrSupported(VOID);
BOOLEAN   HwPrrHwActive(VOID);
NTSTATUS  HwAsMapMdl(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent);
NTSTATUS  HwAsMapMdlSubrange(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes, SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent);
NTSTATUS  HwAsMapMdlSubrangeNoFlush(A740_AS *As, ULONGLONG Va, PMDL Mdl, SIZE_T SrcOffsetBytes, SIZE_T Size, BOOLEAN ReadOnly, BOOLEAN Coherent, PBOOLEAN OutNeedFlush);
NTSTATUS  HwAsMapNull(A740_AS *As, ULONGLONG Va, SIZE_T Size);
NTSTATUS  HwAsMapNullNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size, PBOOLEAN OutNeedFlush);
VOID      HwAsUnmap(A740_AS *As, ULONGLONG Va, SIZE_T Size);
BOOLEAN   HwAsUnmapNoFlush(A740_AS *As, ULONGLONG Va, SIZE_T Size);
VOID      HwAsFlushTlb(A740_AS *As);

ULONGLONG VaAlloc(SIZE_T Size);
BOOLEAN   VaReserve(ULONGLONG Va, SIZE_T Size);
VOID      VaFree(ULONGLONG Va, SIZE_T Size);
NTSTATUS  MmuMap(ULONGLONG Va, PMDL Mdl, SIZE_T Size, BOOLEAN ReadOnly);
VOID      MmuUnmap(ULONGLONG Va, SIZE_T Size);
static __inline BOOLEAN BoIsWc(const A740_BO *Bo)
{
    return (BOOLEAN)(Bo != NULL && (Bo->Contiguous || Bo->ScatteredWc));
}

PMDL      TgAllocPhysicalMdl(SIZE_T Size);
PMDL      TgAllocScatteredWcMdl(SIZE_T Size);
VOID      TgFreePhysicalMdl(PMDL Mdl, PVOID KernelVa);
VOID      TgContigPoolCleanup(VOID);
PMDL      TgAllocContiguousMdl(SIZE_T Size, PVOID *KernelVa);
VOID      TgFreeContiguousMdl(PMDL Mdl, PVOID KernelVa, SIZE_T Size);
PMDL      TgAllocPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa);
VOID      TgFreePages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova);
PMDL      TgAllocContiguousPages(SIZE_T Size, ULONG Flags, PULONGLONG Iova, PVOID *KernelVa);
VOID      TgFreeContiguousPages(PMDL Mdl, PVOID KernelVa, SIZE_T Size, ULONGLONG Iova);

/* msm.c */
VOID     MsmInit(VOID);
VOID     MsmEnsureStarted(VOID);
VOID     MsmCleanup(VOID);
NTSTATUS MsmEscape(struct topazgpu_escape *Esc, PVOID Owner);
VOID     MsmReleaseOwner(PVOID Owner);
VOID     MsmResetLastOwner(VOID);
VOID     MsmNotifyCompositorFlip(VOID);
VOID     MsmNotifyScanout(VOID);
VOID     MsmNotifyConsumerProgress(VOID);
A740_BO *MsmBoCreate(SIZE_T Size);
A740_BO *MsmBoCreateContiguous(SIZE_T Size);
BOOLEAN  MsmWantWcForVidMm(SIZE_T AlignedSize, ULONG GemFlags, BOOLEAN IsCritical);
A740_BO *MsmBoAcquireVidMmShell(ULONG Handle, SIZE_T ExpectedSize, PVOID BackingAlloc);
VOID     MsmBoVidMmUpdatePages(A740_ALLOCATION *Al, const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *Update,
                              BOOLEAN DetachOwner);
VOID     MsmRemapAllBos(VOID);
A740_BO *MsmBoAcquire(ULONG Name);
VOID     MsmBoRelease(A740_BO *Bo);
PVOID    MsmBoMapKernelVa(A740_BO *Bo);
ULONG    MsmScanoutFence(A740_ALLOCATION *Al, BOOLEAN *Unpublished);
BOOLEAN  MsmWaitPresentReady(A740_ALLOCATION *Al, ULONG TimeoutMs);
BOOLEAN  MsmTryPresentReady(A740_ALLOCATION *Al);
VOID     MsmMarkRedirected(A740_BO *Bo);
SIZE_T   MsmShrinkPurge(SIZE_T TargetBytes);
SIZE_T   MsmShrinkEvict(SIZE_T TargetBytes, ULONGLONG MinIdle100ns);
VOID     MsmNotifyShrinkWake(VOID);
BOOLEAN  DispIsLowPower(VOID);
VOID     MsmGetMemoryStats(PULONG OutBoCount, PULONGLONG OutBoBytes, PULONGLONG OutDontNeedBytes);
VOID     MsmLogFaultVma(ULONGLONG Ttbr0Pa, ULONGLONG Iova);
ULONG    MsmReadIovaDwords(ULONGLONG Ttbr0Pa, ULONGLONG Iova, PULONG OutDwords, ULONG MaxDwords);

/* ddi.c */
PUCHAR AllocPixels(A740_ALLOCATION *Al);
VOID   AllocRelease(A740_ALLOCATION *Al);
PVOID  GartMapVa(ULONGLONG Addr, SIZE_T Bytes, PMDL *Mdl);
VOID   GartUnmapVa(PVOID Va, PMDL Mdl);

/* eng.c */
typedef VOID (*A740_FENCE_DONE)(PVOID Ctx, ULONG NodeOrdinal, ULONG Fence, BOOLEAN IsPreempt);
NTSTATUS EngStart(A740_FENCE_DONE Done, PVOID Ctx);
VOID     EngStop(VOID);
NTSTATUS EngSubmit(const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging);
NTSTATUS EngSubmitNodePrio(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging, ULONG Prio);
NTSTATUS EngSubmitNodePrioEx(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging, ULONG Prio, ULONG OwnerPid, BOOLEAN IsCritical);
NTSTATUS EngPreemptNode(ULONG NodeOrdinal, ULONG PreemptFence);
VOID     EngPurgeNode(ULONG NodeOrdinal);
VOID     EngKickScanout(VOID);
VOID     EngNotifyFState(UINT FState);

/* disp.c */
NTSTATUS DispStart(PDXGKRNL_INTERFACE Dxgk);
VOID     DispStop(VOID);
VOID     DispGetPostInfo(DXGK_DISPLAY_INFORMATION *Info);
VOID     DispAllocDestroyed(A740_ALLOCATION *Al);
BOOLEAN  DispScanoutBusy(const A740_BO *Bo, PBOOLEAN VsyncWake);
VOID     DispWaitBoNotScanning(A740_BO *Bo, ULONG TimeoutMs, BOOLEAN AllowNoFlipSkip);
BOOLEAN  DispWaitBoNotScanningForWrite(A740_BO *Bo);
BOOLEAN  DispIsOwnerAsidScanning(USHORT OwnerAsid);
VOID     DispGetUbwcInfo(struct topazgpu_dpu_ubwc_info *Out);
VOID     DispNoteGpuRecovery(ULONG Epoch, ULONG SubmittedWatermark);
BOOLEAN  DispRecoveryDrainReady(VOID);
VOID     DispScanoutLock(VOID);
VOID     DispScanoutUnlock(VOID);
VOID     DispVsyncEnable(BOOLEAN Enable);
VOID     DispVsyncEnableSource(UINT SrcId, BOOLEAN Enable);
BOOLEAN  DispHwVsyncIsrShared(VOID);
VOID     DispPresentRects(A740_ALLOCATION *Dst, const UCHAR *DstPixels, const RECT *Rects, ULONG Count);
VOID     DispScanoutWork(VOID);
VOID     DispSystemDisplayEnable(VOID);
VOID     DispSystemWrite(PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y);
NTSTATUS DispSetSourceAddress(const DXGKARG_SETVIDPNSOURCEADDRESS *A);
BOOLEAN  DispCursorSupported(VOID);
VOID     DispCursorReset(VOID);
VOID     DispCursorRestart(VOID);
NTSTATUS DispSetPointerShape(const DXGKARG_SETPOINTERSHAPE *A);
NTSTATUS DispSetPointerPosition(const DXGKARG_SETPOINTERPOSITION *A);
NTSTATUS DispSetVisibility(const DXGKARG_SETVIDPNSOURCEVISIBILITY *A);
UINT     DispGetTargetHz(VOID);
UINT     DispGetSourceRefreshHz(UINT SrcId);
D3DDDI_ROTATION DispGetSourceRotation(UINT SrcId);
ULONG    DispGetPanelStretchFill(VOID);
VOID     DispSetPanelStretchFill(ULONG StretchFill, BOOLEAN Persist);
NTSTATUS DispSetPowerState(ULONG Uid, DEVICE_POWER_STATE Ps);
NTSTATUS DispCommitVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_COMMITVIDPN *A);
NTSTATUS DispSetTimingsFromVidPn(PDXGKRNL_INTERFACE Dxgk, DXGKARG_SETTIMINGSFROMVIDPN *A);
NTSTATUS DispDisplayDetectControl(const DXGKARG_DISPLAYDETECTCONTROL *A);
NTSTATUS DispQueryConnectionChange(DXGKARG_QUERYCONNECTIONCHANGE *A);
VOID     DispUpdateMonitorLinkInfo(DXGKARG_UPDATEMONITORLINKINFO *A);
NTSTATUS DispSetTargetAdjustedColorimetry(D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId, DXGK_COLORIMETRY AdjustedColorimetry);
NTSTATUS DispSetTargetAdjustedColorimetry2(const DXGKARG_SETTARGETADJUSTEDCOLORIMETRY2 *A);
NTSTATUS DispEnumCofuncModality(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *A);
NTSTATUS DispRecommendFunctionalVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDFUNCTIONALVIDPN *A);
NTSTATUS DispRecommendVidPnTopology(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDVIDPNTOPOLOGY *A);
NTSTATUS DispRecommendMonitorModes(const DXGKARG_RECOMMENDMONITORMODES *A);
NTSTATUS DispQueryChildRelations(PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size);
NTSTATUS DispQueryChildStatus(PDXGK_CHILD_STATUS St);
NTSTATUS DispQueryDeviceDescriptor(ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc);
NTSTATUS DispGetScanLine(DXGKARG_GETSCANLINE *A);
NTSTATUS DispQueryInterface(PVOID Ctx, PQUERY_INTERFACE Qi);
NTSTATUS DispUpdateActiveVidPnPresentPath(const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *A);
NTSTATUS DispGetMultiPlaneOverlayCaps(DXGKARG_GETMULTIPLANEOVERLAYCAPS *A);
NTSTATUS DispGetPostCompositionCaps(DXGKARG_GETPOSTCOMPOSITIONCAPS *A);
NTSTATUS DispCheckMultiPlaneOverlaySupport3(DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A);
NTSTATUS DispSetVidPnSourceAddressWithMultiPlaneOverlay3(DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A);
VOID     DispLogMpoState(VOID);
BOOLEAN  DispNeedsContiguousScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical);
BOOLEAN  DispNeedsWcScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical);
BOOLEAN  DispMdssSmmuStage1Active(VOID);
VOID     DispMdssUnmapIova(ULONG Iova);
BOOLEAN  DispI2cHub2ReadReg(UCHAR Addr, UCHAR Reg, UCHAR *OutVal);
BOOLEAN  DispI2cHub2WriteReg(UCHAR Addr, UCHAR Reg, UCHAR Val);
