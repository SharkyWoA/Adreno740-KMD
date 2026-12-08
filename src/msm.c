/* Linux msm DRM ioctls over DxgkDdiEscape for SM8550 Adreno 740
 * Mainline parity: per-process TTBR0 address spaces + shared VMAs, msm_gem_shrinker
 * (MADVISE DONTNEED/WILLNEED + Windows LowMemoryCondition reclaim), and fine-grained locking. */
#include "adreno740.h"
#include "adreno740_dmabuf.h"
#include "msm_validate.h"

#define MSM_VERSION_MINOR  12
#define BO_MAX             65536u
#define SYNCOBJ_MAX        4096u
#define SYNCOBJ_MAX_PTS    128u
#define MAP_HASH_BUCKETS   1024u
#define MAP_HASH_MASK      (MAP_HASH_BUCKETS - 1u)
#define SUBMIT_STACK_CMDS  16u
#define SUBMIT_STACK_BOS   24u

typedef struct _A740_SYNC_PT {
    ULONGLONG Point;
    ULONG     Fence; /* 0 = CPU-signaled immediately, >0 = GPU hardware fence */
} A740_SYNC_PT;

typedef struct _A740_SYNCOBJ {
    BOOLEAN      Active;
    PVOID        Owner;
    BOOLEAN      BinarySignaled;
    ULONG        BinaryFence;      /* 0 = none/CPU-signaled, >0 = GPU hardware fence */
    ULONGLONG    TimelineSignaled; /* Highest CPU-signaled or retired timeline point */
    ULONGLONG    TimelineSubmitted;/* Highest submitted timeline point */
    ULONG        PtCount;
    A740_SYNC_PT Pts[SYNCOBJ_MAX_PTS];
} A740_SYNCOBJ;

typedef struct _BO_OWN {
    LIST_ENTRY Link;    /* global g_Owns list (for MsmCleanup) */
    LIST_ENTRY BoLink;  /* per-BO bo->Owners list (O(1) lookup/delete) */
    LIST_ENTRY DevLink; /* per-device dev->OwnedBos list (O(K) MsmReleaseOwner) */
    PVOID      Owner;
    ULONG      Handle;
    A740_BO   *Bo;
    PEPROCESS  Process;
} BO_OWN;

typedef struct _A740_SUBMITQUEUE {
    BOOLEAN Active;
    ULONG   Id;
    ULONG   Prio;
    ULONG   Flags;
    ULONG   Faults;
    ULONG   LastFence;
    PVOID   Owner;
} A740_SUBMITQUEUE;

static KMUTEX           g_BoLock;
static KMUTEX           g_SyncLock;
static KEVENT           g_SyncEvent;
static A740_SYNCOBJ    *g_SyncObjs = NULL;
static LIST_ENTRY       g_Bos;
static LIST_ENTRY       g_DontNeedLru;
static LIST_ENTRY       g_Owns;
static LIST_ENTRY       g_MapHash[MAP_HASH_BUCKETS];
static A740_BO         *g_BoTable[BO_MAX];
static A740_SUBMITQUEUE g_SubmitQueues[A740_MAX_SUBMITQUEUES + 1u];
static ULONG            g_NextHandle = 1;
static ULONG            g_BoCount = 0;
static ULONGLONG        g_BoBytes = 0;
static ULONGLONG        g_BoPendingBytes = 0;
static ULONGLONG        g_DontNeedBytes = 0;
static ULONGLONG        g_AsidBoBytes[A740_ASID_TABLE_SIZE];
static PVOID            g_LastSubmitOwner = NULL;
static KEVENT           g_ShrinkStopEvent;
static BOOLEAN          g_ShrinkStopInit = FALSE;
static PETHREAD         g_ShrinkThread = NULL;
static PCALLBACK_OBJECT g_DmaBufCbObj = NULL;
static PVOID            g_DmaBufCbReg = NULL;

static VOID MsmShrinkerStart(VOID);
static VOID MsmShrinkerStop(VOID);
static VOID MsmDmaBufInit(VOID);
static VOID MsmDmaBufCleanup(VOID);

VOID MsmResetLastOwner(VOID)
{
    g_LastSubmitOwner = NULL;
}

VOID MsmInit(VOID)
{
    KeInitializeMutex(&g_BoLock, 0);
    KeInitializeMutex(&g_SyncLock, 0);
    KeInitializeEvent(&g_SyncEvent, NotificationEvent, FALSE);
    g_SyncObjs = (A740_SYNCOBJ *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                 sizeof(A740_SYNCOBJ) * SYNCOBJ_MAX, A740_POOL_TAG);
    InitializeListHead(&g_Bos);
    InitializeListHead(&g_DontNeedLru);
    InitializeListHead(&g_Owns);
    for (ULONG bi = 0u; bi < MAP_HASH_BUCKETS; bi++) {
        InitializeListHead(&g_MapHash[bi]);
    }
    RtlZeroMemory(g_BoTable, sizeof(g_BoTable));
    RtlZeroMemory(g_SubmitQueues, sizeof(g_SubmitQueues));
    g_NextHandle = 1;
    g_BoCount = 0;
    g_BoBytes = 0;
    g_BoPendingBytes = 0;
    g_DontNeedBytes = 0;
    RtlZeroMemory(g_AsidBoBytes, sizeof(g_AsidBoBytes));
    g_LastSubmitOwner = NULL;
    KeInitializeEvent(&g_ShrinkStopEvent, NotificationEvent, FALSE);
    g_ShrinkStopInit = TRUE;
    g_ShrinkThread = NULL;
    HwInit();
    MsmShrinkerStart();
    MsmDmaBufInit();
}

static ULONG MsmStrLen(const CHAR *S, ULONG MaxLen)
{
    ULONG n = 0u;
    while (n < MaxLen && S[n] != '\0') n++;
    return n;
}

static A740_BO *BoGet(ULONG Handle)
{
    return (Handle > 0 && Handle < BO_MAX) ? g_BoTable[Handle] : NULL;
}

static A740_AS *OwnerAsPeek(PVOID Owner)
{
    if (HwSplitPagetables() && Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            return devAs;
        }
        if (dev->Process != NULL && dev->Process->As != NULL) {
            return dev->Process->As;
        }
    }
    return HwDefaultAs();
}

/* Exact Linux mainline msm_open() / msm_file_private semantics: each A740_DEVICE
 * (each fd_wddm_open_kmt / D3DKMTCreateDevice / Turnip VkDevice) lazily owns an isolated
 * TTBR0 SMMU address space starting at 0x2000000 so multiple Vulkan/D3D11/D3D12/OpenGL
 * devices in the same process (e.g. DWM, Explorer, WinShengGpuVerify) NEVER collide on softpin! */
static A740_AS *OwnerAsEnsure(PVOID Owner)
{
    if (HwSplitPagetables() && Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        A740_AS *devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            return devAs;
        }
        A740_AS *fresh = HwAsCreateDevice(dev->Process);
        if (fresh != NULL) {
            A740_AS *prev = (A740_AS *)InterlockedCompareExchangePointer(
                (PVOID volatile *)&dev->MsmAs, fresh, NULL);
            if (prev != NULL) {
                HwAsRelease(fresh);
                return prev;
            }
            return fresh;
        }
        if (dev->Process != NULL && dev->Process->As != NULL) {
            return dev->Process->As;
        }
    }
    return HwDefaultAs();
}

static USHORT OwnerProcessAsid(PVOID Owner)
{
    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        if (dev->Process != NULL && dev->Process->Asid != 0u) {
            return dev->Process->Asid;
        }
    }
    return A740_ASID_KERNEL_CB0;
}

static BOOLEAN OwnerIsCritical(PVOID Owner)
{
    if (Owner == NULL) {
        return TRUE; /* kernel-owned GDI / display scanout BO */
    }
    A740_DEVICE *dev = (A740_DEVICE *)Owner;
    return (dev->Process != NULL && dev->Process->IsCritical) ? TRUE : FALSE;
}

static VOID BoAccountAddLocked(USHORT Asid, SIZE_T Size)
{
    g_BoBytes += (ULONGLONG)Size;
    if (Asid < A740_ASID_TABLE_SIZE) {
        g_AsidBoBytes[Asid] += (ULONGLONG)Size;
    }
}

static VOID BoAccountSubLocked(USHORT Asid, SIZE_T Size)
{
    if (g_BoBytes >= (ULONGLONG)Size) g_BoBytes -= (ULONGLONG)Size;
    else g_BoBytes = 0ULL;
    if (Asid < A740_ASID_TABLE_SIZE) {
        if (g_AsidBoBytes[Asid] >= (ULONGLONG)Size) g_AsidBoBytes[Asid] -= (ULONGLONG)Size;
        else g_AsidBoBytes[Asid] = 0ULL;
    }
}

static VOID BoPendingRelease(SIZE_T Size)
{
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (g_BoPendingBytes >= (ULONGLONG)Size) g_BoPendingBytes -= (ULONGLONG)Size;
    else g_BoPendingBytes = 0ULL;
    KeReleaseMutex(&g_BoLock, FALSE);
}

static A740_BO_VMA *BoFindVmaLocked(A740_BO *Bo, A740_AS *As)
{
    PLIST_ENTRY e;
    for (e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As == As) {
            return v;
        }
    }
    return NULL;
}

static volatile LONG g_CleanupDummyOk = 0;
static volatile LONG g_CleanupDummyFail = 0;

/* Unmap a detached list of A740_MAP entries cleanly (safe to call OUTSIDE g_BoLock!) */
static VOID BoUnmapDetachedMaps(PLIST_ENTRY MapList, PMDL Mdl, SIZE_T Size, BOOLEAN ReplaceWithDummy)
{
    while (!IsListEmpty(MapList)) {
        PLIST_ENTRY e = RemoveHeadList(MapList);
        A740_MAP *m = CONTAINING_RECORD(e, A740_MAP, Link);
        if (Mdl != NULL && m->UserVa != NULL && m->Process != NULL) {
            BOOLEAN sameProc = (BOOLEAN)(m->Process == PsGetCurrentProcess());
            KAPC_STATE apc;
            if (!sameProc) {
                KeStackAttachProcess((PRKPROCESS)m->Process, &apc);
            }
            MmUnmapLockedPages(m->UserVa, Mdl);
            /* On forced adapter stop/restart (TgDestroyDevice/MsmCleanup while user process is still
             * alive), Turnip/DXVK threads (dwm.exe, Explorer, Edge, OneDrive, TextInputHost) may still
             * emit into already-mapped command-stream BOs before observing DXGI_ERROR_DEVICE_REMOVED.
             * Re-back the unmapped UserVa with a demand-zero PAGE_READWRITE dummy region (matching
             * WDDM VidMm dummy-page semantics) so stale writes never fault with 0xC0000005.
             * Normal vkDestroyDevice unmaps all BOs via TOPAZGPU_NR_MUNMAP before TgDestroyDevice,
             * so this path only triggers on forced live-process teardown. */
            if (ReplaceWithDummy && Size > 0 && Size <= (16ULL * 1024ULL * 1024ULL) &&
                PsGetProcessExitStatus(m->Process) == STATUS_PENDING) {
                PVOID baseAddr = m->UserVa;
                SIZE_T regionSize = (Size + (PAGE_SIZE - 1u)) & ~((SIZE_T)(PAGE_SIZE - 1u));
                NTSTATUS zst = ZwAllocateVirtualMemory(ZwCurrentProcess(), &baseAddr, 0, &regionSize,
                                                       MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
                if (NT_SUCCESS(zst)) {
                    InterlockedIncrement(&g_CleanupDummyOk);
                } else {
                    LONG fails = InterlockedIncrement(&g_CleanupDummyFail);
                    if (fails <= 16) {
                        LogPrint("msm: dummy VA replace failed va=%p sz=%llu st=0x%08x\n",
                                 m->UserVa, (ULONGLONG)regionSize, zst);
                    }
                }
            }
            if (!sameProc) {
                KeUnstackDetachProcess(&apc);
            }
        }
        if (m->Process != NULL) {
            ObDereferenceObject(m->Process);
        }
        ExFreePoolWithTag(m, A740_POOL_TAG);
    }
}

/* Unmap & free a detached list of A740_BO_VMA entries cleanly (safe to call OUTSIDE g_BoLock!) */
static VOID BoUnmapDetachedVmas(PLIST_ENTRY VmaList, SIZE_T Size)
{
    while (!IsListEmpty(VmaList)) {
        PLIST_ENTRY e = RemoveHeadList(VmaList);
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As != NULL) {
            if (v->Iova != 0ULL && Size > 0) {
                HwAsUnmap(v->As, v->Iova, Size);
                HwAsVaFree(v->As, v->Iova, Size);
            }
            HwAsRelease(v->As);
        }
        ExFreePoolWithTag(v, A740_POOL_TAG);
    }
}

/* Detach maps matching OnlyProcess (or all if NULL) into OutList while holding g_BoLock */
static VOID BoDetachMapsLocked(A740_BO *Bo, PEPROCESS OnlyProcess, PLIST_ENTRY OutList)
{
    PLIST_ENTRY e, next;
    InitializeListHead(OutList);
    for (e = Bo->Maps.Flink; e != &Bo->Maps; e = next) {
        A740_MAP *m = CONTAINING_RECORD(e, A740_MAP, Link);
        next = e->Flink;
        if (OnlyProcess != NULL && m->Process != OnlyProcess) {
            continue;
        }
        RemoveEntryList(&m->Link);
        RemoveEntryList(&m->HashLink);
        InsertTailList(OutList, &m->Link);
    }
}

static VOID BoRecordVmaAsidLocked(A740_BO *Bo, const A740_AS *As)
{
    USHORT asid = (As != NULL) ? HwAsId(As) : 0u;
    if (Bo == NULL || asid == 0u) {
        return;
    }
    LONG cnt = InterlockedCompareExchange(&Bo->VmaAsidCount, 0, 0);
    LONG scan = (cnt < 4) ? cnt : 4;
    for (LONG i = 0; i < scan; i++) {
        if (Bo->VmaAsids[i] == asid) {
            return;
        }
    }
    if (cnt < 4) {
        Bo->VmaAsids[cnt] = asid;
        KeMemoryBarrier();
    }
    InterlockedIncrement(&Bo->VmaAsidCount);
}

static VOID BoDetachAllVmasLocked(A740_BO *Bo, PLIST_ENTRY OutList)
{
    InitializeListHead(OutList);
    while (!IsListEmpty(&Bo->Vmas)) {
        PLIST_ENTRY e = RemoveHeadList(&Bo->Vmas);
        InsertTailList(OutList, e);
    }
    Bo->Iova = 0ULL;
    Bo->PrimaryAs = NULL;
    InterlockedExchange(&Bo->VmaAsidCount, 0);
}

static VOID BoRemoveFromPurgeLruLocked(A740_BO *Bo)
{
    if (Bo->OnPurgeLru) {
        RemoveEntryList(&Bo->PurgeLink);
        Bo->OnPurgeLru = FALSE;
        if (g_DontNeedBytes >= Bo->Size) {
            g_DontNeedBytes -= Bo->Size;
        } else {
            g_DontNeedBytes = 0ULL;
        }
    }
}

/* Compute the highest in-flight GPU fence that could still reference Bo, covering both
 * explicit submit->bos[] (Bo->LastFence) AND BDA / suballocator / global / VM_BIND buffers
 * mapped into any A740_AS (HwAsLastFence(v->As)). Called with g_BoLock HELD. */
static ULONG BoMaxInFlightFenceLocked(A740_BO *Bo)
{
    ULONG waitFence = Bo->LastFence;
    for (PLIST_ENTRY e = Bo->Vmas.Flink; e != &Bo->Vmas; e = e->Flink) {
        A740_BO_VMA *v = CONTAINING_RECORD(e, A740_BO_VMA, Link);
        if (v->As != NULL) {
            ULONG asFence = HwAsLastFence(v->As);
            if (asFence != 0u && (waitFence == 0u || (LONG)(asFence - waitFence) > 0)) {
                waitFence = asFence;
            }
        }
    }
    return waitFence;
}

static VOID MsmSleepUs(ULONG Us);

/* Free BO whose Refs reached 0. Called with g_BoLock HELD; temporarily releases g_BoLock
 * for fence wait, SMMU unmaps, user unmaps, and physical page free (fine-grained locking!). */
static VOID BoFreeLockedEx(A740_BO *Bo, BOOLEAN ForceCleanup, BOOLEAN ReplaceWithDummy)
{
    LIST_ENTRY localMaps, localVmas;
    PMDL mdl;
    PVOID kva;
    SIZE_T size;
    BOOLEAN contig;

    if (!ForceCleanup) {
        for (ULONG iter = 0u; iter < 4000u; iter++) {
            if (Bo->SubmitPins > 0u) {
                Bo->Refs = 1; /* keep alive while unlocked */
                KeReleaseMutex(&g_BoLock, FALSE);
                MsmSleepUs(500u);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (--Bo->Refs != 0) {
                    return; /* re-referenced while waiting */
                }
                continue;
            }
            ULONG waitFence = BoMaxInFlightFenceLocked(Bo);
            if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
                Bo->Refs = 1; /* keep alive while unlocked */
                KeReleaseMutex(&g_BoLock, FALSE);
                BOOLEAN done = HwWaitFence(waitFence, 2000u);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (!done) {
                    LogPrint("msm: retain BO %u (fence %u incomplete)\n", Bo->Handle, waitFence);
                    return;
                }
                if (--Bo->Refs != 0) {
                    return; /* re-referenced while waiting */
                }
                if (Bo->SubmitPins > 0u) {
                    continue;
                }
            }
            break;
        }
    }

    BoRemoveFromPurgeLruLocked(Bo);
    BoDetachMapsLocked(Bo, NULL, &localMaps);
    BoDetachAllVmasLocked(Bo, &localVmas);
    while (!IsListEmpty(&Bo->Owners)) {
        BO_OWN *o = CONTAINING_RECORD(Bo->Owners.Flink, BO_OWN, BoLink);
        RemoveEntryList(&o->Link);
        RemoveEntryList(&o->BoLink);
        RemoveEntryList(&o->DevLink);
        ObDereferenceObject(o->Process);
        ExFreePoolWithTag(o, A740_POOL_TAG);
    }

    mdl = Bo->Mdl;
    kva = Bo->KernelVa;
    size = Bo->Size;
    contig = Bo->Contiguous;
    ULONG mdssIova = (ULONG)InterlockedExchange((LONG volatile *)&Bo->MdssIova, 0);

    g_BoTable[Bo->Handle] = NULL;
    RemoveEntryList(&Bo->Link);
    if (g_BoCount > 0u) g_BoCount--;
    if (mdl != NULL) {
        BoAccountSubLocked(Bo->OwnerAsid, size);
    }
    ExFreePoolWithTag(Bo, A740_POOL_TAG);

    /* Perform all expensive unmap + physical free operations OUTSIDE g_BoLock.
     * ReplaceWithDummy is TRUE only for forced teardown (MsmReleaseOwner / MsmCleanup). */
    KeReleaseMutex(&g_BoLock, FALSE);
    if (mdssIova != 0u) {
        DispMdssUnmapIova(mdssIova);
    }
    BoUnmapDetachedMaps(&localMaps, mdl, size, ReplaceWithDummy);
    BoUnmapDetachedVmas(&localVmas, size);
    if (mdl != NULL) {
        if (contig) {
            TgFreeContiguousMdl(mdl, kva, size);
        } else {
            TgFreePhysicalMdl(mdl, kva);
        }
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
}

static VOID BoFreeLocked(A740_BO *Bo, BOOLEAN ForceCleanup)
{
    BoFreeLockedEx(Bo, ForceCleanup, ForceCleanup);
}

/* Ensure Bo is mapped into As (lazily creating a per-process VMA for FLINK/GEM_OPEN shared BOs).
 * Called with g_BoLock HELD; may briefly release g_BoLock while mapping under As->Lock. */
static NTSTATUS BoEnsureVmaLocked(A740_BO *Bo, A740_AS *As, PULONGLONG OutIova)
{
    A740_BO_VMA *v;
    PMDL mdl;
    SIZE_T size;
    BOOLEAN ro, coherent;
    ULONGLONG iova;

    if (Bo == NULL || As == NULL) return STATUS_INVALID_PARAMETER;
    if (Bo->Mdl == NULL || Bo->Madv == __MSM_MADV_PURGED) return STATUS_NO_MEMORY;

    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        if (OutIova != NULL) *OutIova = v->Iova;
        return STATUS_SUCCESS;
    }

    /* Hold temporary ref while mapping into As OUTSIDE g_BoLock */
    Bo->Refs++;
    HwAsAddRef(As);
    mdl = Bo->Mdl;
    size = Bo->Size;
    ro = (Bo->Flags & MSM_BO_GPU_READONLY) != 0;
    coherent = !BoIsWc(Bo);
    KeReleaseMutex(&g_BoLock, FALSE);

    iova = HwAsVaAlloc(As, size);
    NTSTATUS st = (iova != 0ULL) ? HwAsMapMdl(As, iova, mdl, size, ro, coherent) : STATUS_NO_MEMORY;
    if (!NT_SUCCESS(st) && iova != 0ULL) {
        HwAsVaFree(As, iova, size);
        iova = 0ULL;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (!NT_SUCCESS(st)) {
        HwAsRelease(As);
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        return st;
    }

    /* Check if another thread mapped the same AS concurrently */
    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        ULONGLONG dupIova = iova;
        if (OutIova != NULL) *OutIova = v->Iova;
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        HwAsUnmap(As, dupIova, size);
        HwAsVaFree(As, dupIova, size);
        HwAsRelease(As);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        return STATUS_SUCCESS;
    }

    v = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*v), A740_POOL_TAG);
    if (v == NULL) {
        if (--Bo->Refs == 0) {
            BoFreeLocked(Bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        HwAsUnmap(As, iova, size);
        HwAsVaFree(As, iova, size);
        HwAsRelease(As);
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        return STATUS_NO_MEMORY;
    }
    v->As = As; /* takes ownership of HwAsAddRef(As) */
    v->Iova = iova;
    v->Softpinned = FALSE;
    InsertTailList(&Bo->Vmas, &v->Link);
    BoRecordVmaAsidLocked(Bo, As);
    if (Bo->Iova == 0ULL) {
        Bo->Iova = iova;
        Bo->PrimaryAs = As;
    }
    if (OutIova != NULL) *OutIova = iova;
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
    }
    return STATUS_SUCCESS;
}

static BOOLEAN OwnHasLocked(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;
    PEPROCESS cur = PsGetCurrentProcess();

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner && o->Process == cur) {
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnAdd(PVOID Owner, A740_BO *Bo)
{
    BO_OWN *o;
    A740_DEVICE *dev;

    if (Owner == NULL) {
        return TRUE;
    }
    if (Bo == NULL) {
        return FALSE;
    }
    o = (BO_OWN *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*o), A740_POOL_TAG);
    if (o == NULL) {
        return FALSE;
    }
    dev = (A740_DEVICE *)Owner;
    o->Process = PsGetCurrentProcess();
    ObReferenceObject(o->Process);
    o->Owner = Owner;
    o->Handle = Bo->Handle;
    o->Bo = Bo;
    InsertTailList(&g_Owns, &o->Link);
    InsertTailList(&Bo->Owners, &o->BoLink);
    InsertTailList(&dev->OwnedBos, &o->DevLink);
    return TRUE;
}

static BOOLEAN OwnDel(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;
    PEPROCESS cur = PsGetCurrentProcess();

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner && o->Process == cur) {
            RemoveEntryList(&o->Link);
            RemoveEntryList(&o->BoLink);
            RemoveEntryList(&o->DevLink);
            ObDereferenceObject(o->Process);
            ExFreePoolWithTag(o, A740_POOL_TAG);
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnHasAnyProcessLocked(PVOID Owner, A740_BO *Bo)
{
    PLIST_ENTRY e;

    if (Owner == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Owner == Owner) {
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN OwnProcessStillHoldsLocked(PEPROCESS Proc, A740_BO *Bo)
{
    PLIST_ENTRY e;

    if (Proc == NULL || Bo == NULL) {
        return FALSE;
    }
    for (e = Bo->Owners.Flink; e != &Bo->Owners; e = e->Flink) {
        BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, BoLink);
        if (o->Process == Proc) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID BoFreeLocked(A740_BO *Bo, BOOLEAN ForceCleanup);
static VOID BoFreeLockedEx(A740_BO *Bo, BOOLEAN ForceCleanup, BOOLEAN ReplaceWithDummy);

static VOID MsmSleepUs(ULONG Us)
{
    LARGE_INTEGER dt;
    dt.QuadPart = -(LONGLONG)Us * 10LL;
    KeDelayExecutionThread(KernelMode, FALSE, &dt);
}

/* Wait (with g_BoLock HELD) until no Submit() holds a Phase1..Phase3 SubmitPin on Bo
 * AND all in-flight GPU work referencing Bo (or As, covering BDA buffers not listed in
 * submit->bos[]) has completed. Caller must hold a live reference or guard against
 * Refs==0 return (returns FALSE if Bo was freed while waiting). */
static BOOLEAN BoWaitInFlightLocked(A740_BO *Bo, A740_AS *As)
{
    for (ULONG iter = 0u; iter < 4000u; iter++) {
        if (Bo->SubmitPins > 0u) {
            Bo->Refs++;
            KeReleaseMutex(&g_BoLock, FALSE);
            MsmSleepUs(500u);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (--Bo->Refs == 0) {
                BoFreeLocked(Bo, FALSE);
                return FALSE;
            }
            continue;
        }
        ULONG waitFence = Bo->LastFence;
        if (As != NULL) {
            ULONG asFence = HwAsLastFence(As);
            if (asFence != 0u && (waitFence == 0u || (LONG)(asFence - waitFence) > 0)) {
                waitFence = asFence;
            }
        }
        if (waitFence != 0u && !HwIsFenceDonePublic(waitFence)) {
            Bo->Refs++;
            KeReleaseMutex(&g_BoLock, FALSE);
            (void)HwWaitFence(waitFence, 2000u);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (--Bo->Refs == 0) {
                BoFreeLocked(Bo, FALSE);
                return FALSE;
            }
            if (Bo->SubmitPins > 0u) {
                continue;
            }
        }
        break;
    }
    return TRUE;
}

static VOID BoDetachAsVmaLocked(A740_BO *Bo, A740_AS *As, PLIST_ENTRY OutList)
{
    A740_BO_VMA *v;
    InitializeListHead(OutList);
    if (Bo == NULL || As == NULL) {
        return;
    }
    v = BoFindVmaLocked(Bo, As);
    if (v != NULL) {
        RemoveEntryList(&v->Link);
        if (Bo->PrimaryAs == As) {
            Bo->Iova = 0ULL;
            Bo->PrimaryAs = NULL;
        }
        InsertTailList(OutList, &v->Link);
    }
}

VOID MsmReleaseOwner(PVOID Owner)
{
    ULONG n = 0, freed = 0;
    A740_AS *devAs = NULL;

    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        devAs = (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&dev->MsmAs, NULL, NULL);
        if (devAs != NULL) {
            ULONG lastFence = HwAsLastFence(devAs);
            if (lastFence != 0u && !HwIsFenceDonePublic(lastFence)) {
                (void)HwWaitFence(lastFence, 2000u);
            }
        }
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (Owner != NULL) {
        A740_DEVICE *dev = (A740_DEVICE *)Owner;
        while (!IsListEmpty(&dev->OwnedBos)) {
            BO_OWN *found = CONTAINING_RECORD(dev->OwnedBos.Flink, BO_OWN, DevLink);
            RemoveEntryList(&found->Link);
            RemoveEntryList(&found->BoLink);
            RemoveEntryList(&found->DevLink);
            ULONG handle = found->Handle;
            PEPROCESS proc = found->Process;
            ExFreePoolWithTag(found, A740_POOL_TAG);

            A740_BO *bo = BoGet(handle);
            if (bo != NULL) {
                if (--bo->Refs == 0) {
                    BoFreeLockedEx(bo, FALSE, TRUE);
                    if (BoGet(handle) == NULL) {
                        freed++;
                    }
                } else {
                    LIST_ENTRY procMaps, devVmas;
                    PMDL mdl;
                    SIZE_T sz;
                    InitializeListHead(&procMaps);
                    InitializeListHead(&devVmas);
                    if (devAs != NULL && !OwnHasAnyProcessLocked(Owner, bo) &&
                        BoFindVmaLocked(bo, devAs) != NULL) {
                        if (!BoWaitInFlightLocked(bo, devAs)) {
                            if (BoGet(handle) == NULL) {
                                freed++;
                            }
                            ObDereferenceObject(proc);
                            n++;
                            continue;
                        }
                        BoDetachAsVmaLocked(bo, devAs, &devVmas);
                    }
                    if (!OwnProcessStillHoldsLocked(proc, bo)) {
                        BoDetachMapsLocked(bo, proc, &procMaps);
                    }
                    mdl = bo->Mdl;
                    sz = bo->Size;
                    if (!IsListEmpty(&procMaps) || !IsListEmpty(&devVmas)) {
                        bo->Refs++;
                        KeReleaseMutex(&g_BoLock, FALSE);
                        BoUnmapDetachedMaps(&procMaps, mdl, sz, TRUE);
                        BoUnmapDetachedVmas(&devVmas, sz);
                        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                        if (--bo->Refs == 0) {
                            BoFreeLockedEx(bo, FALSE, TRUE);
                            if (BoGet(handle) == NULL) {
                                freed++;
                            }
                        }
                    }
                }
            }
            ObDereferenceObject(proc);
            n++;
        }
    }
    /* Sweep any remaining VMAs pointing to this dying device AS so devAs->Refs drops cleanly to 1 */
    if (devAs != NULL) {
        for (;;) {
            A740_BO *hitBo = NULL;
            LIST_ENTRY strayVmas;
            SIZE_T hitSz = 0;
            InitializeListHead(&strayVmas);
            for (PLIST_ENTRY be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                if (BoFindVmaLocked(cand, devAs) != NULL) {
                    hitBo = cand;
                    break;
                }
            }
            if (hitBo == NULL) break;
            if (!BoWaitInFlightLocked(hitBo, devAs)) {
                continue;
            }
            hitSz = hitBo->Size;
            BoDetachAsVmaLocked(hitBo, devAs, &strayVmas);
            if (!IsListEmpty(&strayVmas)) {
                KeReleaseMutex(&g_BoLock, FALSE);
                BoUnmapDetachedVmas(&strayVmas, hitSz);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            }
        }
    }
    if (g_LastSubmitOwner == Owner) {
        g_LastSubmitOwner = NULL;
    }
    for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
        if (g_SubmitQueues[qi].Active && g_SubmitQueues[qi].Owner == Owner) {
            RtlZeroMemory(&g_SubmitQueues[qi], sizeof(g_SubmitQueues[qi]));
        }
    }
    ULONG boCountSnap = g_BoCount;
    ULONGLONG boBytesSnap = g_BoBytes;
    ULONGLONG dnSnap = g_DontNeedBytes;
    KeReleaseMutex(&g_BoLock, FALSE);
    if (g_SyncObjs != NULL) {
        BOOLEAN woke = FALSE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs != NULL) {
            for (ULONG si = 1u; si < SYNCOBJ_MAX; si++) {
                if (g_SyncObjs[si].Active && g_SyncObjs[si].Owner == Owner) {
                    RtlZeroMemory(&g_SyncObjs[si], sizeof(g_SyncObjs[si]));
                    woke = TRUE;
                }
            }
            if (woke) {
                KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
            }
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    if (n != 0) {
        LogPrint("msm: device %p released (%u refs, %u freed, %u BOs / %llu KB live, %llu KB dontneed, dummyVa=%ld/%ld)\n",
                 Owner, n, freed, boCountSnap, boBytesSnap / 1024, dnSnap / 1024,
                 InterlockedCompareExchange(&g_CleanupDummyOk, 0, 0),
                 InterlockedCompareExchange(&g_CleanupDummyFail, 0, 0));
    }
}

/* Dynamic non-pageable GPU BO ceiling: 58% of usable RAM across all SKUs (~4118 MiB on 8 GB sheng
 * -> 3990 MiB app softCap + 128 MiB protected DWM headroom reserve, leaving ~3.0 GiB untouched for
 * Windows 11 OS; MmAllocatePagesForMdlEx also gracefully returns STATUS_NO_MEMORY under OS pressure),
 * bounded by VA window (-256 MiB headroom). */
static ULONGLONG MsmMaxBoBytes(VOID)
{
    static ULONGLONG s_MaxBoBytes = 0;
    if (s_MaxBoBytes != 0ULL) {
        return s_MaxBoBytes;
    }
    ULONGLONG totalBytes = 0;
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (ranges != NULL) {
        for (ULONG i = 0; ranges[i].BaseAddress.QuadPart != 0 || ranges[i].NumberOfBytes.QuadPart != 0; i++) {
            totalBytes += (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        }
        ExFreePool(ranges);
    }
    ULONGLONG cap = (totalBytes * 58ULL) / 100ULL;
    ULONGLONG vaMax = (HwUserVaEnd() - A740_VA_USER_START) - (256ULL * 1024ULL * 1024ULL);
    if (cap < (1536ULL * 1024ULL * 1024ULL)) {
        cap = 1536ULL * 1024ULL * 1024ULL;
    }
    if (cap > vaMax) {
        cap = vaMax;
    }
    s_MaxBoBytes = cap;
    return s_MaxBoBytes;
}

/* Mainline drivers/gpu/drm/msm/msm_gem_shrinker.c equivalent:
 * Purges idle MSM_MADV_DONTNEED BOs (including unreferenced contiguous 25 MB cache BOs) in LRU order,
 * returning physical RAM immediately to Windows! Active scanout primaries hold Refs>=2 so are never purged. */
SIZE_T MsmShrinkPurge(SIZE_T TargetBytes)
{
    SIZE_T purgedBytes = 0;
    ULONG purgedCount = 0;

    if (TargetBytes == 0 || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    while (purgedBytes < TargetBytes && !IsListEmpty(&g_DontNeedLru)) {
        A740_BO *victim = NULL;
        for (PLIST_ENTRY e = g_DontNeedLru.Flink; e != &g_DontNeedLru; e = e->Flink) {
            A740_BO *cand = CONTAINING_RECORD(e, A740_BO, PurgeLink);
            /* CRITICAL (Windows VAD safety): Never purge a BO with an active UserMode CPU
             * mapping (!IsListEmpty(&cand->Maps)). Unlike Linux drm_vma_node_unmap() which
             * keeps the VMA reserved, Windows MmUnmapLockedPages() releases the UserVa back
             * to the process VAD allocator immediately; a subsequent new Mmap() can reuse
             * that exact UserVa and then Mesa's stale munmap(old_va) matches & unmaps the
             * NEW live BO out from under dwm.exe (0xC0000005 crash -> 1s black screen)! */
            if (cand->Madv == MSM_MADV_DONTNEED &&
                cand->Mdl != NULL &&
                cand->Refs == 1 &&
                cand->SubmitPins == 0u &&
                IsListEmpty(&cand->Maps)) {
                ULONG candFence = BoMaxInFlightFenceLocked(cand);
                if (candFence == 0u || HwIsFenceDonePublic(candFence)) {
                    victim = cand;
                    break;
                }
            }
        }
        if (victim == NULL) {
            break;
        }

        LIST_ENTRY localMaps, localVmas;
        PMDL mdl = victim->Mdl;
        PVOID kva = victim->KernelVa;
        SIZE_T sz = victim->Size;
        BOOLEAN contig = victim->Contiguous;
        ULONG mdssIova = (ULONG)InterlockedExchange((LONG volatile *)&victim->MdssIova, 0);

        BoRemoveFromPurgeLruLocked(victim);
        BoDetachMapsLocked(victim, NULL, &localMaps);
        BoDetachAllVmasLocked(victim, &localVmas);
        victim->Mdl = NULL;
        victim->KernelVa = NULL;
        victim->Madv = __MSM_MADV_PURGED;
        BoAccountSubLocked(victim->OwnerAsid, sz);

        KeReleaseMutex(&g_BoLock, FALSE);
        if (mdssIova != 0u) {
            DispMdssUnmapIova(mdssIova);
        }
        BoUnmapDetachedMaps(&localMaps, mdl, sz, FALSE);
        BoUnmapDetachedVmas(&localVmas, sz);
        if (contig) {
            TgFreeContiguousMdl(mdl, kva, sz);
        } else {
            TgFreePhysicalMdl(mdl, kva);
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);

        purgedBytes += sz;
        purgedCount++;
    }
    ULONGLONG liveKb = g_BoBytes / 1024ULL;
    ULONGLONG dnKb = g_DontNeedBytes / 1024ULL;
    ULONGLONG contigKb = 0ULL;
    BOOLEAN wantLog = FALSE;
    if (purgedCount > 0u) {
        static ULONG s_ShrinkLogs = 0;
        if (++s_ShrinkLogs <= 32u || (s_ShrinkLogs % 32u) == 0u) {
            wantLog = TRUE;
            for (PLIST_ENTRY e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
                A740_BO *b = CONTAINING_RECORD(e, A740_BO, Link);
                if (b->Mdl != NULL && b->Contiguous) {
                    contigKb += b->Size / 1024ULL;
                }
            }
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (wantLog) {
        LogPrint("msm: shrinker purged %u idle BOs (%llu KB freed, %llu KB live, %llu KB contig, %llu KB dontneed)\n",
                 purgedCount, (ULONGLONG)purgedBytes / 1024ULL, liveKb, contigKb, dnKb);
    }
    return purgedBytes;
}

/* Windows kernel LowMemoryCondition shrinker thread (equivalent to Linux register_shrinker/kswapd) */
static KSTART_ROUTINE MsmShrinkerThread;
static VOID MsmShrinkerThread(PVOID Ctx)
{
    UNICODE_STRING evName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hLowMem = NULL;
    PKEVENT lowMemEvent = NULL;
    PVOID waits[2];
    ULONG waitCount = 1u;
    LARGE_INTEGER timeout;

    UNREFERENCED_PARAMETER(Ctx);
    RtlInitUnicodeString(&evName, L"\\KernelObjects\\LowMemoryCondition");
    InitializeObjectAttributes(&oa, &evName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenEvent(&hLowMem, SYNCHRONIZE, &oa))) {
        if (!NT_SUCCESS(ObReferenceObjectByHandle(hLowMem, SYNCHRONIZE, *ExEventObjectType,
                                                  KernelMode, (PVOID *)&lowMemEvent, NULL))) {
            lowMemEvent = NULL;
        }
        ZwClose(hLowMem);
    }

    waits[0] = &g_ShrinkStopEvent;
    if (lowMemEvent != NULL) {
        waits[1] = lowMemEvent;
        waitCount = 2u;
    }

    for (;;) {
        timeout.QuadPart = -20000000LL; /* 2000 ms */
        NTSTATUS st = KeWaitForMultipleObjects(waitCount, waits, WaitAny, Executive, KernelMode, FALSE, &timeout, NULL);
        if (st == STATUS_WAIT_0 || KeReadStateEvent(&g_ShrinkStopEvent) != 0) {
            break;
        }
        if (st == STATUS_WAIT_1) {
            /* Windows signaled LowMemoryCondition: purge unmapped idle DONTNEED BOs! */
            SIZE_T freed = MsmShrinkPurge((SIZE_T)-1);
            /* Cool-down so we don't spin while level-triggered LowMemoryCondition remains set */
            LARGE_INTEGER cd;
            cd.QuadPart = (freed > 0) ? -5000000LL : -15000000LL; /* 500 ms if work done, 1500 ms if none */
            if (KeWaitForSingleObject(&g_ShrinkStopEvent, Executive, KernelMode, FALSE, &cd) == STATUS_WAIT_0) {
                break;
            }
        } else {
            /* Proactive periodic trim: reclaim idle DONTNEED BOs once cache exceeds 32 MiB and live GPU RAM > 384 MiB
             * instead of waiting for Windows 11 to hit 98% LowMemoryCondition! */
            ULONGLONG dnSnap = g_DontNeedBytes;
            ULONGLONG liveSnap = g_BoBytes;
            if (dnSnap > (32ULL * 1024ULL * 1024ULL) && liveSnap > (384ULL * 1024ULL * 1024ULL)) {
                (void)MsmShrinkPurge((SIZE_T)dnSnap);
            }
        }
    }

    if (lowMemEvent != NULL) {
        ObDereferenceObject(lowMemEvent);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID MsmShrinkerStart(VOID)
{
    HANDLE th = NULL;
    if (g_ShrinkThread != NULL) return;
    if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, MsmShrinkerThread, NULL))) {
        (void)ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&g_ShrinkThread, NULL);
        ZwClose(th);
    }
}

static VOID MsmShrinkerStop(VOID)
{
    if (g_ShrinkThread != NULL) {
        if (g_ShrinkStopInit) {
            KeSetEvent(&g_ShrinkStopEvent, 0, FALSE);
        }
        (void)KeWaitForSingleObject(g_ShrinkThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ShrinkThread);
        g_ShrinkThread = NULL;
    }
}

VOID MsmGetMemoryStats(PULONG OutBoCount, PULONGLONG OutBoBytes, PULONGLONG OutDontNeedBytes)
{
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (OutBoCount != NULL) *OutBoCount = g_BoCount;
    if (OutBoBytes != NULL) *OutBoBytes = g_BoBytes;
    if (OutDontNeedBytes != NULL) *OutDontNeedBytes = g_DontNeedBytes;
    KeReleaseMutex(&g_BoLock, FALSE);
}

/* Diagnostic helper for HwDumpFaultStateLocked(): safely reads up to MaxDwords from a faulting IB1 BO */
ULONG MsmReadIovaDwords(ULONGLONG Ttbr0Pa, ULONGLONG Iova, PULONG OutDwords, ULONG MaxDwords)
{
    LARGE_INTEGER to;
    A740_BO *found = NULL;
    SIZE_T off = 0;
    ULONG count = 0;

    if (OutDwords == NULL || MaxDwords == 0u || Iova == 0ULL || (Iova & 3ULL) != 0ULL ||
        KeGetCurrentIrql() != PASSIVE_LEVEL || g_Bos.Flink == NULL) {
        return 0u;
    }
    to.QuadPart = -1000000LL; /* 100 ms bounded wait so crash dump can never deadlock */
    if (KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, &to) != STATUS_SUCCESS) {
        return 0u;
    }
    for (PLIST_ENTRY eb = g_Bos.Flink; eb != &g_Bos && found == NULL; eb = eb->Flink) {
        A740_BO *bo = CONTAINING_RECORD(eb, A740_BO, Link);
        if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) continue;
        for (PLIST_ENTRY ev = bo->Vmas.Flink; ev != &bo->Vmas; ev = ev->Flink) {
            A740_BO_VMA *v = CONTAINING_RECORD(ev, A740_BO_VMA, Link);
            if (v->As != NULL && (Ttbr0Pa == 0ULL || HwAsTtbr0Pa(v->As) == Ttbr0Pa) &&
                Iova >= v->Iova && (Iova - v->Iova) + 4ULL <= (ULONGLONG)bo->Size) {
                found = bo;
                off = (SIZE_T)(Iova - v->Iova);
                bo->Refs++;
                break;
            }
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (found != NULL) {
        PVOID kva = MsmBoMapKernelVa(found);
        if (kva != NULL && off < found->Size) {
            ULONG avail = (ULONG)((found->Size - off) / 4u);
            count = (avail < MaxDwords) ? avail : MaxDwords;
            RtlCopyMemory(OutDwords, (const UCHAR *)kva + off, (SIZE_T)count * 4u);
        }
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (--found->Refs == 0) {
            BoFreeLocked(found, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    return count;
}

/* Diagnostic 1-line BO memory breakdown (called with g_BoLock HELD) to pinpoint any live BO growth */
static VOID MsmLogBoSummaryLocked(PCSTR Tag)
{
    ULONG totalBos = 0u, purgedStubs = 0u, big16Cnt = 0u;
    ULONGLONG willKb = 0ULL, dnKb = 0ULL, mappedKb = 0ULL, multiRefKb = 0ULL, big16Kb = 0ULL;
    ULONG topH[3] = { 0, 0, 0 };
    ULONGLONG topKb[3] = { 0, 0, 0 };
    ULONG topRefs[3] = { 0, 0, 0 };
    ULONG topMadv[3] = { 0, 0, 0 };
    ULONG topMaps[3] = { 0, 0, 0 };
    ULONG topAsid[3] = { 0, 0, 0 };
    PCSTR topName[3] = { "", "", "" };

    for (PLIST_ENTRY e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
        A740_BO *b = CONTAINING_RECORD(e, A740_BO, Link);
        totalBos++;
        if (b->Mdl == NULL || b->Madv == __MSM_MADV_PURGED) {
            purgedStubs++;
            continue;
        }
        ULONGLONG kb = (ULONGLONG)b->Size / 1024ULL;
        BOOLEAN hasMaps = !IsListEmpty(&b->Maps);
        if (b->Madv == MSM_MADV_DONTNEED) dnKb += kb;
        else willKb += kb;
        if (hasMaps) mappedKb += kb;
        if (b->Refs > 1u) multiRefKb += kb;
        if (b->Size >= (16ULL * 1024ULL * 1024ULL)) {
            big16Cnt++;
            big16Kb += kb;
        }
        for (ULONG k = 0u; k < 3u; k++) {
            if (kb > topKb[k]) {
                for (ULONG j = 2u; j > k; j--) {
                    topH[j] = topH[j - 1u];
                    topKb[j] = topKb[j - 1u];
                    topRefs[j] = topRefs[j - 1u];
                    topMadv[j] = topMadv[j - 1u];
                    topMaps[j] = topMaps[j - 1u];
                    topAsid[j] = topAsid[j - 1u];
                    topName[j] = topName[j - 1u];
                }
                topH[k] = b->Handle;
                topKb[k] = kb;
                topRefs[k] = (ULONG)b->Refs;
                topMadv[k] = b->Madv;
                topMaps[k] = hasMaps ? 1u : 0u;
                topAsid[k] = (ULONG)b->OwnerAsid;
                topName[k] = (b->Name[0] != '\0') ? b->Name : "-";
                break;
            }
        }
    }
    LogPrint("msm: BO-SUM[%s] bos=%u(purged=%u) live=%lluMB will=%lluMB dn=%lluMB mapped=%lluMB multiRef=%lluMB big16=%u(%lluMB) top=[h%u:%lluMB/a%u/r%u/m%u/u%u/%s h%u:%lluMB/a%u/r%u/m%u/u%u/%s h%u:%lluMB/a%u/r%u/m%u/u%u/%s]\n",
             Tag, totalBos, purgedStubs, g_BoBytes / (1024ULL * 1024ULL),
             willKb / 1024ULL, dnKb / 1024ULL, mappedKb / 1024ULL, multiRefKb / 1024ULL,
             big16Cnt, big16Kb / 1024ULL,
             topH[0], topKb[0] / 1024ULL, topAsid[0], topRefs[0], topMadv[0], topMaps[0], topName[0],
             topH[1], topKb[1] / 1024ULL, topAsid[1], topRefs[1], topMadv[1], topMaps[1], topName[1],
             topH[2], topKb[2] / 1024ULL, topAsid[2], topRefs[2], topMadv[2], topMaps[2], topName[2]);
}

/* Per-thread hint from D3D11 UMD: set strictly around is_primary && use_linear vkAllocateMemory
 * so ONLY true scanout primaries (never DWM offscreen/shared 4K RTs) claim <4 GiB contiguous slots! */
#define MSM_SCANOUT_HINT_SLOTS 4u
static volatile PVOID g_ScanoutHintTids[MSM_SCANOUT_HINT_SLOTS] = { NULL, NULL, NULL, NULL };
static volatile LONG  g_SeenScanoutHint = 0;

static BOOLEAN MsmHasScanoutHint(PVOID Tid)
{
    if (Tid == NULL) return FALSE;
    for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, NULL) == Tid) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID MsmSetScanoutHint(PVOID Tid, BOOLEAN Enable)
{
    if (Tid == NULL) return;
    if (Enable) {
        InterlockedExchange(&g_SeenScanoutHint, 1);
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, NULL) == Tid) {
                return;
            }
        }
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            if (InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], Tid, NULL) == NULL) {
                return;
            }
        }
        InterlockedExchangePointer((PVOID volatile *)&g_ScanoutHintTids[0], Tid);
    } else {
        for (ULONG i = 0u; i < MSM_SCANOUT_HINT_SLOTS; i++) {
            InterlockedCompareExchangePointer((PVOID volatile *)&g_ScanoutHintTids[i], NULL, Tid);
        }
    }
}

/* Lock-free physical allocation + per-process TTBR0 mapping + shrink-on-pressure!
 * Called OUTSIDE g_BoLock; acquires g_BoLock only briefly to insert handle & update counters. */
static NTSTATUS GemNew(struct drm_msm_gem_new *A, PVOID Owner)
{
    A740_BO *bo = NULL;
    PMDL mdl = NULL;
    PVOID kva = NULL;
    BOOLEAN contig = FALSE;
    SIZE_T alignedSize;
    ULONG h;
    ULONGLONG maxBytes = MsmMaxBoBytes();
    BOOLEAN isCritical = OwnerIsCritical(Owner);
    USHORT ownerAsid;
    ULONGLONG effCap = maxBytes;
    ULONGLONG procLiveBytes = 0ULL;
    BOOLEAN reserved = FALSE;

    if (A->size == 0 || A->size > 0x20000000ULL) {
        return STATUS_INVALID_PARAMETER;
    }
    alignedSize = ROUND_TO_PAGES((SIZE_T)A->size);
    ownerAsid = OwnerProcessAsid(Owner);

    /* Atomically enforce dynamic cap + protected DWM/system headroom reserve under g_BoLock,
     * reserving alignedSize in g_BoPendingBytes so concurrent threads cannot overshoot into the reserve. */
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
    effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
    if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
        g_BoPendingBytes += (ULONGLONG)alignedSize;
        reserved = TRUE;
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (!reserved) {
        /* Shrink idle DONTNEED BOs first before enforcing hard memory cap (mainline shrinker behavior) */
        SIZE_T target = (alignedSize * 4 > (64ULL * 1024ULL * 1024ULL))
                        ? (alignedSize * 4) : (64ULL * 1024ULL * 1024ULL);
        (void)MsmShrinkPurge(target);

        BOOLEAN needWait = FALSE;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
        effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
        if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
            g_BoPendingBytes += (ULONGLONG)alignedSize;
            reserved = TRUE;
        } else if (g_DontNeedBytes >= (ULONGLONG)alignedSize) {
            needWait = TRUE;
        }
        KeReleaseMutex(&g_BoLock, FALSE);

        /* If in-flight DONTNEED BOs could satisfy this alloc, wait briefly (15 ms) for GPU retirement and retry shrink */
        if (!reserved && needWait) {
            (void)HwWaitFenceEx(HwLastSubmittedFence(), 15u, FALSE);
            (void)MsmShrinkPurge(target);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
            effCap = MsmEffectiveBoCap(maxBytes, (ULONGLONG)alignedSize, isCritical ? 1 : 0, procLiveBytes);
            if (g_BoBytes + g_BoPendingBytes + (ULONGLONG)alignedSize <= effCap) {
                g_BoPendingBytes += (ULONGLONG)alignedSize;
                reserved = TRUE;
            }
            KeReleaseMutex(&g_BoLock, FALSE);
        }

        if (!reserved) {
            static volatile LONG capLogs = 0;
            ULONG logNo = (ULONG)InterlockedIncrement(&capLogs);
            if (logNo <= 16u || (logNo % 128u) == 0u) {
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                ULONG boCountSnap = g_BoCount;
                ULONGLONG boBytesSnap = g_BoBytes;
                procLiveBytes = (ownerAsid < A740_ASID_TABLE_SIZE) ? g_AsidBoBytes[ownerAsid] : 0ULL;
                if (logNo <= 4u) {
                    MsmLogBoSummaryLocked("cap-hit");
                }
                KeReleaseMutex(&g_BoLock, FALSE);
                LogPrint("msm: GEM_NEW %llu KB hit dynamic cap after shrink (asid=%u crit=%u proc=%llu MB, %u BOs / %llu KB live, effCap %llu MB / max %llu MB)\n",
                         (ULONGLONG)alignedSize / 1024ULL, (ULONG)ownerAsid, isCritical ? 1u : 0u,
                         procLiveBytes / (1024ULL * 1024ULL), boCountSnap, boBytesSnap / 1024ULL,
                         effCap / (1024ULL * 1024ULL), maxBytes / (1024ULL * 1024ULL));
            }
            return STATUS_NO_MEMORY;
        }
    }

    /* Allocate physical pages OUTSIDE g_BoLock and OUTSIDE g_HwLock!
     * Allocate <4 GiB contiguous WC ONLY when explicitly requested via MSM_BO_SCANOUT
     * (D3D12 primaries / scanout BOs) OR when DispNeedsContiguousScanout() confirms this
     * allocation is a native-resolution scanout primary (never Clone scaled sources and never
     * DWM offscreen/shared 4K render targets). Regular app/game & Clone scaled buffers get
     * fast cached-coherent scattered pages (preferring >4 GiB RAM). */
    BOOLEAN scanoutHint = MsmHasScanoutHint(PsGetCurrentThreadId());
    BOOLEAN seenHint = (InterlockedCompareExchange(&g_SeenScanoutHint, 0, 0) != 0);
    BOOLEAN scatteredWc = FALSE;
    if (((A->flags & MSM_BO_SCANOUT) != 0u) ||
        DispNeedsContiguousScanout(alignedSize, scanoutHint, seenHint, isCritical)) {
        if (DispMdssSmmuStage1Active()) {
            /* MDSS SMMU Stage-1 active: allocate scattered 4KB MmWriteCombined pages anywhere in
             * 8..16 GB RAM (preferring >4 GiB) -> ZERO <4 GiB contiguous fragmentation, NEVER fails
             * on hot-plug or long uptime, and 100% zero-copy coherent with GPU + DPU9! */
            mdl = TgAllocScatteredWcMdl(alignedSize);
            if (mdl != NULL) {
                scatteredWc = TRUE;
            }
        }
        if (mdl == NULL) {
            mdl = TgAllocContiguousMdl(alignedSize, &kva);
            if (mdl == NULL) {
                SIZE_T target = (alignedSize * 4 > (128ULL * 1024ULL * 1024ULL))
                                ? (alignedSize * 4) : (128ULL * 1024ULL * 1024ULL);
                if (MsmShrinkPurge(target) > 0) {
                    mdl = TgAllocContiguousMdl(alignedSize, &kva);
                }
            }
            if (mdl != NULL) {
                contig = TRUE;
            } else {
                static ULONG contigFailLog = 0;
                if (++contigFailLog <= 12u) {
                    LogPrint("msm: GEM_NEW contiguous %llu KB failed (crit=%u hint=%u fl=0x%x) -> scattered fallback\n",
                             (ULONGLONG)alignedSize / 1024ULL, isCritical ? 1u : 0u, scanoutHint ? 1u : 0u, A->flags);
                }
            }
        }
    }
    if (mdl == NULL) {
        mdl = TgAllocPhysicalMdl(alignedSize);
        if (mdl == NULL) {
            /* OS memory pressure: purge idle DONTNEED BOs and retry once! */
            SIZE_T target = (alignedSize * 4 > (128ULL * 1024ULL * 1024ULL))
                            ? (alignedSize * 4) : (128ULL * 1024ULL * 1024ULL);
            if (MsmShrinkPurge(target) > 0) {
                mdl = TgAllocPhysicalMdl(alignedSize);
            }
        }
    }
    if (mdl == NULL) {
        BoPendingRelease(alignedSize);
        LogPrint("msm: GEM_NEW %llu KB physical alloc failed (%u BOs / %llu KB live)\n",
                 (ULONGLONG)alignedSize / 1024, g_BoCount, g_BoBytes / 1024);
        return STATUS_NO_MEMORY;
    }

    /* Match Linux mainline msm_gem_new: defer GPU VMA allocation until MSM_INFO_SET_IOVA
     * (Turnip Vulkan/D3D12 softpin) or MSM_INFO_GET_IOVA / GEM_SUBMIT (Gallium D3D11/OpenGL).
     * This guarantees Turnip softpinned VAs never collide with eager dummy auto-allocations. */
    bo = (A740_BO *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*bo), A740_POOL_TAG);
    if (bo == NULL) {
        BoPendingRelease(alignedSize);
        if (contig) TgFreeContiguousMdl(mdl, kva, alignedSize);
        else TgFreePhysicalMdl(mdl, kva);
        return STATUS_NO_MEMORY;
    }

    InitializeListHead(&bo->Maps);
    InitializeListHead(&bo->Vmas);
    InitializeListHead(&bo->Owners);
    bo->Size = alignedSize;
    bo->Flags = A->flags;
    bo->Madv = MSM_MADV_WILLNEED;
    bo->OnPurgeLru = FALSE;
    bo->Refs = 1;
    bo->Mdl = mdl;
    bo->KernelVa = kva;
    bo->Iova = 0ULL;
    bo->PrimaryAs = NULL;
    bo->Contiguous = contig;
    bo->ScatteredWc = scatteredWc;
    bo->MdssIova = 0u;
    bo->OwnerAsid = ownerAsid;
    bo->LastFence = 0u;
    bo->LastRing = 0xFFFFFFFFu;

    /* Brief lock to register handle & owner, transferring pending reservation into live accounting */
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (g_BoPendingBytes >= (ULONGLONG)alignedSize) g_BoPendingBytes -= (ULONGLONG)alignedSize;
    else g_BoPendingBytes = 0ULL;
    for (h = g_NextHandle; h < BO_MAX && g_BoTable[h] != NULL; h++) {}
    if (h == BO_MAX) {
        for (h = 1; h < BO_MAX && g_BoTable[h] != NULL; h++) {}
    }
    if (h == BO_MAX) {
        KeReleaseMutex(&g_BoLock, FALSE);
        ExFreePoolWithTag(bo, A740_POOL_TAG);
        if (contig) TgFreeContiguousMdl(mdl, kva, alignedSize);
        else TgFreePhysicalMdl(mdl, kva);
        return STATUS_NO_MEMORY;
    }
    bo->Handle = h;
    if (!OwnAdd(Owner, bo)) {
        KeReleaseMutex(&g_BoLock, FALSE);
        ExFreePoolWithTag(bo, A740_POOL_TAG);
        if (contig) TgFreeContiguousMdl(mdl, kva, alignedSize);
        else TgFreePhysicalMdl(mdl, kva);
        return STATUS_NO_MEMORY;
    }
    g_NextHandle = (h + 1 < BO_MAX) ? (h + 1) : 1;
    g_BoTable[h] = bo;
    InsertTailList(&g_Bos, &bo->Link);
    g_BoCount++;
    BoAccountAddLocked(bo->OwnerAsid, bo->Size);
    {
        static BOOLEAN s_Logged1G = FALSE, s_Logged2G = FALSE;
        if (!s_Logged1G && g_BoBytes >= (1024ULL * 1024ULL * 1024ULL)) {
            s_Logged1G = TRUE;
            MsmLogBoSummaryLocked("1GB");
        } else if (!s_Logged2G && g_BoBytes >= (2048ULL * 1024ULL * 1024ULL)) {
            s_Logged2G = TRUE;
            MsmLogBoSummaryLocked("2GB");
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    A->handle = h;
    return STATUS_SUCCESS;
}

static NTSTATUS GemInfo(struct drm_msm_gem_info *A, PVOID Owner)
{
    NTSTATUS st = STATUS_SUCCESS;
    A740_AS *as = (A->info == MSM_INFO_GET_IOVA || A->info == MSM_INFO_SET_IOVA)
                      ? OwnerAsEnsure(Owner)
                      : OwnerAsPeek(Owner);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    A740_BO *bo = BoGet(A->handle);
    if (bo == NULL) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_INVALID_HANDLE;
    }

    switch (A->info) {
    case MSM_INFO_GET_OFFSET:
        A->value = (ULONGLONG)bo->Handle << PAGE_SHIFT;
        break;
    case MSM_INFO_GET_IOVA: {
        ULONGLONG iova = 0ULL;
        st = BoEnsureVmaLocked(bo, as, &iova);
        if (NT_SUCCESS(st)) {
            A->value = iova;
        }
        break;
    }
    case MSM_INFO_SET_IOVA: {
        ULONGLONG req = A->value;
        ULONGLONG vaEnd = HwUserVaEnd();
        static ULONG s_SetIovaLogs = 0;
        if (bo->Mdl == NULL) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        /* Match Linux mainline msm_gem_set_iova(..., 0): wait for any in-flight Submit()
         * pins and GPU work on this BO/AS, then clear/unmap the softpinned VMA cleanly. */
        if (req == 0ULL) {
            if (!BoWaitInFlightLocked(bo, as)) {
                st = STATUS_SUCCESS;
                break;
            }
            A740_BO_VMA *v = BoFindVmaLocked(bo, as);
            if (v != NULL) {
                ULONGLONG old = v->Iova;
                SIZE_T sz = bo->Size;
                RemoveEntryList(&v->Link);
                if (bo->PrimaryAs == as) {
                    bo->Iova = 0ULL;
                    bo->PrimaryAs = NULL;
                }
                bo->Softpinned = FALSE;
                bo->Refs++;
                KeReleaseMutex(&g_BoLock, FALSE);
                if (old != 0ULL && sz > 0) {
                    HwAsUnmap(as, old, sz);
                    HwAsVaFree(as, old, sz);
                }
                HwAsRelease(v->As);
                ExFreePoolWithTag(v, A740_POOL_TAG);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (--bo->Refs == 0) {
                    BoFreeLocked(bo, FALSE);
                }
            }
            st = STATUS_SUCCESS;
            break;
        }
        if ((req & (PAGE_SIZE - 1)) != 0 ||
            req < A740_VA_USER_START || req > vaEnd || bo->Size > vaEnd - req) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        A740_BO_VMA *v = BoFindVmaLocked(bo, as);
        if (v != NULL && req == v->Iova) {
            v->Softpinned = TRUE;
            bo->Softpinned = TRUE;
            break;
        }
        /* Match Linux mainline msm_gem_set_iova(): mapping a shared BO into a NEW
         * per-device address space (v == NULL) never disturbs any other device's VMA,
         * so it MUST succeed even while another process's GPU fence (bo->LastFence) is
         * in-flight (e.g. dwm.exe OpenResource right after an app submits to a shared
         * surface). Only wait when relocating an EXISTING VMA in this same `as`. */
        if (v != NULL) {
            if (!BoWaitInFlightLocked(bo, as)) {
                st = STATUS_INVALID_HANDLE;
                break;
            }
            v = BoFindVmaLocked(bo, as);
            if (v != NULL && req == v->Iova) {
                v->Softpinned = TRUE;
                bo->Softpinned = TRUE;
                break;
            }
        }
        BOOLEAN hadOld = (v != NULL);
        ULONGLONG old = hadOld ? v->Iova : 0ULL;
        SIZE_T sz = bo->Size;
        PMDL mdl = bo->Mdl;
        BOOLEAN ro = (bo->Flags & MSM_BO_GPU_READONLY) != 0;
        BOOLEAN coherent = !BoIsWc(bo);
        BOOLEAN rollbackOk = TRUE;
        bo->Refs++;
        HwAsAddRef(as);
        KeReleaseMutex(&g_BoLock, FALSE);

        if (hadOld) {
            HwAsUnmap(as, old, sz);
            HwAsVaFree(as, old, sz); /* Free old BEFORE reserving req so overlapping ranges succeed! */
        }
        if (!HwAsVaReserve(as, req, sz)) {
            if (hadOld) {
                if (HwAsVaReserve(as, old, sz)) {
                    if (!NT_SUCCESS(HwAsMapMdl(as, old, mdl, sz, ro, coherent))) {
                        HwAsVaFree(as, old, sz);
                        rollbackOk = FALSE;
                    }
                } else {
                    rollbackOk = FALSE;
                }
            }
            st = STATUS_DEVICE_BUSY;
        } else if (!NT_SUCCESS(HwAsMapMdl(as, req, mdl, sz, ro, coherent))) {
            HwAsVaFree(as, req, sz);
            if (hadOld) {
                if (HwAsVaReserve(as, old, sz)) {
                    if (!NT_SUCCESS(HwAsMapMdl(as, old, mdl, sz, ro, coherent))) {
                        HwAsVaFree(as, old, sz);
                        rollbackOk = FALSE;
                    }
                } else {
                    rollbackOk = FALSE;
                }
            }
            st = STATUS_NO_MEMORY;
        } else {
            st = STATUS_SUCCESS;
        }

        ULONGLONG staleIova = 0ULL;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN consumedAsRef = FALSE;
        if (NT_SUCCESS(st)) {
            A740_BO_VMA *v2 = BoFindVmaLocked(bo, as);
            if (v2 != NULL) {
                if (!hadOld && v2->Iova != 0ULL && v2->Iova != req) {
                    staleIova = v2->Iova;
                }
                v2->Iova = req;
                v2->Softpinned = TRUE;
            } else {
                v2 = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*v2), A740_POOL_TAG);
                if (v2 == NULL) {
                    KeReleaseMutex(&g_BoLock, FALSE);
                    HwAsUnmap(as, req, sz);
                    HwAsVaFree(as, req, sz);
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    st = STATUS_NO_MEMORY;
                } else {
                    v2->As = as; /* takes ownership of HwAsAddRef(as) */
                    v2->Iova = req;
                    v2->Softpinned = TRUE;
                    InsertTailList(&bo->Vmas, &v2->Link);
                    BoRecordVmaAsidLocked(bo, as);
                    consumedAsRef = TRUE;
                }
            }
            if (NT_SUCCESS(st)) {
                if (bo->Iova == 0ULL || bo->PrimaryAs == as) {
                    bo->Iova = req;
                    bo->PrimaryAs = as;
                }
                bo->Softpinned = TRUE;
            }
        } else if (hadOld && !rollbackOk) {
            A740_BO_VMA *v2 = BoFindVmaLocked(bo, as);
            if (v2 != NULL) {
                RemoveEntryList(&v2->Link);
                if (bo->PrimaryAs == as) {
                    bo->Iova = 0ULL;
                    bo->PrimaryAs = NULL;
                }
                HwAsRelease(v2->As);
                ExFreePoolWithTag(v2, A740_POOL_TAG);
            }
        }
        if (staleIova != 0ULL) {
            KeReleaseMutex(&g_BoLock, FALSE);
            HwAsUnmap(as, staleIova, sz);
            HwAsVaFree(as, staleIova, sz);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        }
        USHORT logAsid = HwAsId(as);
        if (!consumedAsRef) {
            HwAsRelease(as);
        }
        if (--bo->Refs == 0) {
            BoFreeLocked(bo, FALSE);
        }
        ULONG logIdx = InterlockedIncrement((volatile LONG *)&s_SetIovaLogs);
        if (logIdx <= 16u || !NT_SUCCESS(st)) {
            LogPrint("msm: SET_IOVA #%u h=%u asid=%u sz=%llu req=0x%llx hadOld=%u -> %08x\n",
                     logIdx, A->handle, (ULONG)logAsid, (ULONGLONG)sz, req, hadOld ? 1u : 0u, st);
            if (logIdx <= 4u || !NT_SUCCESS(st)) {
                KeReleaseMutex(&g_BoLock, FALSE);
                LogFlush();
                return st;
            }
        }
        break;
    }
    case MSM_INFO_GET_FLAGS:
        A->value = bo->Flags;
        break;
    case MSM_INFO_SET_NAME:
        if (A->value != 0ULL && A->len > 0u) {
            ULONG copyLen = (A->len < sizeof(bo->Name) - 1u) ? A->len : (ULONG)(sizeof(bo->Name) - 1u);
            CHAR tmp[32];
            RtlZeroMemory(tmp, sizeof(tmp));
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForRead((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory(tmp, (PVOID)(ULONG_PTR)A->value, copyLen);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(st) && BoGet(A->handle) == bo) {
                RtlCopyMemory(bo->Name, tmp, sizeof(bo->Name));
            }
        }
        break;
    case MSM_INFO_GET_NAME:
        if (A->value != 0ULL && A->len > 0u) {
            CHAR tmp[32];
            ULONG nameLen = MsmStrLen(bo->Name, (ULONG)(sizeof(bo->Name) - 1u));
            ULONG copyLen = (A->len < nameLen) ? A->len : nameLen;
            RtlCopyMemory(tmp, bo->Name, copyLen);
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory((PVOID)(ULONG_PTR)A->value, tmp, copyLen);
                A->len = nameLen;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        } else {
            A->len = MsmStrLen(bo->Name, (ULONG)(sizeof(bo->Name) - 1u));
        }
        break;
    case MSM_INFO_SET_METADATA:
        if (A->value != 0ULL && A->len > 0u && A->len <= sizeof(bo->Metadata)) {
            UCHAR tmp[256];
            ULONG copyLen = A->len;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForRead((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory(tmp, (PVOID)(ULONG_PTR)A->value, copyLen);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (NT_SUCCESS(st) && BoGet(A->handle) == bo) {
                RtlCopyMemory(bo->Metadata, tmp, copyLen);
                bo->MetadataLen = copyLen;
            }
        }
        break;
    case MSM_INFO_GET_METADATA:
        if (A->value != 0ULL && bo->MetadataLen > 0u) {
            UCHAR tmp[256];
            ULONG copyLen = (A->len < bo->MetadataLen) ? A->len : bo->MetadataLen;
            RtlCopyMemory(tmp, bo->Metadata, copyLen);
            ULONG metaLen = bo->MetadataLen;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)A->value, copyLen, 1);
                RtlCopyMemory((PVOID)(ULONG_PTR)A->value, tmp, copyLen);
                A->len = metaLen;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        } else {
            A->len = bo->MetadataLen;
        }
        break;
    default:
        st = STATUS_NOT_SUPPORTED;
        break;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return st;
}

static NTSTATUS Mmap(struct topazgpu_mmap *A)
{
    ULONGLONG h = A->offset >> PAGE_SHIFT;
    A740_BO *bo;
    A740_MAP *m;
    PMDL mdl;
    BOOLEAN contig;
    PVOID va = NULL;

    if (h == 0 || h >= BO_MAX || (A->offset & (PAGE_SIZE - 1)) != 0) {
        return STATUS_INVALID_HANDLE;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    bo = BoGet((ULONG)h);
    if (bo == NULL) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_INVALID_HANDLE;
    }
    if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_NO_MEMORY;
    }
    /* Pin BO out of purge LRU before establishing a UserMode CPU mapping */
    if (bo->Madv == MSM_MADV_DONTNEED) {
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
    }
    bo->Refs++;
    mdl = bo->Mdl;
    contig = BoIsWc(bo);
    KeReleaseMutex(&g_BoLock, FALSE);

    m = (A740_MAP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*m), A740_POOL_TAG);
    if (m != NULL) {
        __try {
            va = MmMapLockedPagesSpecifyCache(mdl, UserMode,
                                              contig ? MmWriteCombined : MmCached,
                                              NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            va = NULL;
        }
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (m == NULL || va == NULL) {
        if (m != NULL) ExFreePoolWithTag(m, A740_POOL_TAG);
        if (--bo->Refs == 0) {
            BoFreeLocked(bo, FALSE);
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        return STATUS_NO_MEMORY;
    }
    m->Process = PsGetCurrentProcess();
    ObReferenceObject(m->Process);
    m->UserVa = va;
    m->Bo = bo;
    InsertTailList(&bo->Maps, &m->Link);
    InsertTailList(&g_MapHash[A740MapHashBucket((ULONG_PTR)m->Process, (ULONG_PTR)m->UserVa, MAP_HASH_MASK)],
                   &m->HashLink);
    if (--bo->Refs == 0) {
        BoFreeLocked(bo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    A->addr = (ULONGLONG)(ULONG_PTR)va;
    return STATUS_SUCCESS;
}

static NTSTATUS Munmap(struct topazgpu_mmap *A)
{
    PLIST_ENTRY em;
    PEPROCESS cur = PsGetCurrentProcess();
    A740_MAP *foundMap = NULL;
    PMDL foundMdl = NULL;
    A740_BO *foundBo = NULL;
    ULONG bucket = A740MapHashBucket((ULONG_PTR)cur, (ULONG_PTR)A->addr, MAP_HASH_MASK);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (em = g_MapHash[bucket].Flink; em != &g_MapHash[bucket]; em = em->Flink) {
        A740_MAP *m = CONTAINING_RECORD(em, A740_MAP, HashLink);
        if (m->Process == cur && (ULONGLONG)(ULONG_PTR)m->UserVa == A->addr) {
            A740_BO *bo = m->Bo;
            RemoveEntryList(&m->Link);
            RemoveEntryList(&m->HashLink);
            foundMap = m;
            foundMdl = bo->Mdl;
            foundBo = bo;
            bo->Refs++;
            break;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (foundMap == NULL) {
        return STATUS_NOT_FOUND;
    }
    if (foundMdl != NULL) {
        MmUnmapLockedPages(foundMap->UserVa, foundMdl);
    }
    ObDereferenceObject(foundMap->Process);
    ExFreePoolWithTag(foundMap, A740_POOL_TAG);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (--foundBo->Refs == 0) {
        BoFreeLocked(foundBo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return STATUS_SUCCESS;
}

/* ---- Mainline Linux DRM Syncobj + Timeline Syncobj kernel engine (drivers/gpu/drm/drm_syncobj.c) ---- */
static VOID SyncobjRetireLocked(A740_SYNCOBJ *S)
{
    if (S->BinaryFence != 0u && HwIsFenceDonePublic(S->BinaryFence)) {
        S->BinaryFence = 0u;
        S->BinarySignaled = TRUE;
    }
    /* Strict contiguous timeline retirement (exact Linux dma_fence_chain / Vulkan timeline semantics):
     * NEVER allow TimelineSignaled to overtake an earlier pending point whose GPU fence is still in flight! */
    ULONGLONG minPendingPt = ~0ULL;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence != 0u && HwIsFenceDonePublic(S->Pts[i].Fence)) {
            S->Pts[i].Fence = 0u;
        }
        if (S->Pts[i].Fence != 0u && S->Pts[i].Point < minPendingPt) {
            minPendingPt = S->Pts[i].Point;
        }
    }
    ULONG keep = 0u;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence == 0u && S->Pts[i].Point < minPendingPt) {
            if (S->Pts[i].Point > S->TimelineSignaled) {
                S->TimelineSignaled = S->Pts[i].Point;
            }
        } else {
            S->Pts[keep++] = S->Pts[i];
        }
    }
    S->PtCount = keep;
}

static BOOLEAN SyncobjCheckPointLocked(A740_SYNCOBJ *S, ULONGLONG Point, ULONG Flags, PULONG OutFence)
{
    SyncobjRetireLocked(S);
    if (Point == 0ULL) {
        if (S->BinarySignaled) {
            if (OutFence) *OutFence = 0u;
            return TRUE;
        }
        if (S->BinaryFence != 0u) {
            if (OutFence) *OutFence = S->BinaryFence;
            return (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) != 0u;
        }
        if (OutFence) *OutFence = 0u;
        return FALSE;
    }
    if (S->TimelineSignaled >= Point) {
        if (OutFence) *OutFence = 0u;
        return TRUE;
    }
    if ((Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) && S->TimelineSubmitted >= Point) {
        if (OutFence) *OutFence = 0u;
        return TRUE;
    }
    /* First prefer any in-flight earlier point <= Point (blocking contiguous retirement),
     * otherwise pick the lowest pending point >= Point with an active GPU fence. */
    ULONG waitFence = 0u;
    ULONGLONG bestLePt = ~0ULL;
    ULONGLONG bestGePt = ~0ULL;
    ULONG geFence = 0u;
    for (ULONG i = 0u; i < S->PtCount; i++) {
        if (S->Pts[i].Fence == 0u) {
            continue;
        }
        if (S->Pts[i].Point <= Point) {
            if (S->Pts[i].Point < bestLePt) {
                bestLePt = S->Pts[i].Point;
                waitFence = S->Pts[i].Fence;
            }
        } else if (S->Pts[i].Point < bestGePt) {
            bestGePt = S->Pts[i].Point;
            geFence = S->Pts[i].Fence;
        }
    }
    if (waitFence == 0u) {
        waitFence = geFence;
    }
    if (OutFence) *OutFence = waitFence;
    return FALSE;
}

static VOID SyncobjSignalPointLocked(A740_SYNCOBJ *S, ULONGLONG Point, ULONG Fence)
{
    if (Point == 0ULL) {
        if (Fence == 0u || HwIsFenceDonePublic(Fence)) {
            S->BinaryFence = 0u;
            S->BinarySignaled = TRUE;
        } else {
            S->BinaryFence = Fence;
            S->BinarySignaled = FALSE;
        }
    } else {
        BOOLEAN fenceDone = (Fence == 0u || HwIsFenceDonePublic(Fence));
        BOOLEAN earlierPending = FALSE;
        if (Point > S->TimelineSubmitted) S->TimelineSubmitted = Point;
        SyncobjRetireLocked(S);
        for (ULONG i = 0u; i < S->PtCount; i++) {
            if (S->Pts[i].Point < Point && S->Pts[i].Fence != 0u) {
                earlierPending = TRUE;
                break;
            }
        }
        if (fenceDone && !earlierPending) {
            if (Point > S->TimelineSignaled) S->TimelineSignaled = Point;
        } else {
            ULONG storeFence = fenceDone ? 0u : Fence;
            if (S->PtCount < SYNCOBJ_MAX_PTS) {
                S->Pts[S->PtCount].Point = Point;
                S->Pts[S->PtCount].Fence = storeFence;
                S->PtCount++;
            } else {
                /* Keep highest active fence in slot 0 so no in-flight GPU fence is ever dropped */
                ULONG keepF = S->Pts[0].Fence;
                if (storeFence != 0u && (keepF == 0u || (LONG)(storeFence - keepF) > 0)) {
                    keepF = storeFence;
                }
                if (Point > S->Pts[0].Point) {
                    S->Pts[0].Point = Point;
                }
                S->Pts[0].Fence = keepF;
            }
        }
    }
}

static ULONG SyncobjTimeoutMs(__s64 AbsTimeoutNsec)
{
    if (AbsTimeoutNsec <= 0) return 0u;
    if (AbsTimeoutNsec >= 0x7FFFFFFFFFFFFFF0LL) return 5000u;
    LARGE_INTEGER freq = { 0 }, now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) return 5000u;
    LONGLONG nowNs = (now.QuadPart / freq.QuadPart) * 1000000000LL +
                     ((now.QuadPart % freq.QuadPart) * 1000000000LL) / freq.QuadPart;
    LONGLONG diff = AbsTimeoutNsec - nowNs;
    if (diff <= 0) return 0u;
    LONGLONG ms = (diff + 999999LL) / 1000000LL;
    return (ms > 5000LL) ? 5000u : (ULONG)ms;
}

static NTSTATUS SyncobjWaitArray(const __u32 *Handles, const __u64 *Points, ULONG Count,
                                 __s64 AbsTimeoutNsec, ULONG Flags, __u32 *OutFirst)
{
    if (g_SyncObjs == NULL) return STATUS_NO_MEMORY;
    if (Count == 0u) return STATUS_SUCCESS;
    if (Count > 64u) return STATUS_INVALID_PARAMETER;

    BOOLEAN waitAll = (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL) != 0u;
    BOOLEAN waitForSub = (Flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT) != 0u;
    ULONG maxMs = SyncobjTimeoutMs(AbsTimeoutNsec);
    LARGE_INTEGER freq = { 0 }, t0 = KeQueryPerformanceCounter(&freq);
    ULONGLONG limitTicks = (freq.QuadPart > 0) ? ((ULONGLONG)maxMs * (ULONGLONG)freq.QuadPart) / 1000ULL : 0ULL;

    for (;;) {
        ULONG readyCount = 0u;
        ULONG waitFence = 0u;
        BOOLEAN missingSubmit = FALSE;
        ULONG firstSig = 0u;
        BOOLEAN hasFirst = FALSE;

        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs == NULL) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_DEVICE_REMOVED;
        }
        for (ULONG i = 0u; i < Count; i++) {
            ULONG h = Handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            ULONG f = 0u;
            ULONGLONG pt = Points ? Points[i] : 0ULL;
            if (SyncobjCheckPointLocked(&g_SyncObjs[h], pt, Flags, &f)) {
                readyCount++;
                if (!hasFirst) { firstSig = i; hasFirst = TRUE; }
            } else if (f != 0u) {
                if (waitFence == 0u) waitFence = f;
            } else {
                missingSubmit = TRUE;
            }
        }
        if ((waitAll && readyCount == Count) || (!waitAll && readyCount > 0u)) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            if (OutFirst) *OutFirst = firstSig;
            return STATUS_SUCCESS;
        }
        if (missingSubmit && !waitForSub && waitFence == 0u) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_INVALID_PARAMETER;
        }
        KeResetEvent(&g_SyncEvent);
        KeReleaseMutex(&g_SyncLock, FALSE);

        if (maxMs == 0u) {
            return STATUS_TIMEOUT;
        }
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        ULONGLONG elapsed = (ULONGLONG)(now.QuadPart - t0.QuadPart);
        if (limitTicks > 0ULL && elapsed >= limitTicks) {
            return STATUS_TIMEOUT;
        }
        ULONG remMs = (freq.QuadPart > 0 && limitTicks > elapsed)
                      ? (ULONG)(((limitTicks - elapsed) * 1000ULL) / (ULONGLONG)freq.QuadPart) + 1u
                      : 1u;
        if (waitFence != 0u) {
            ULONG slice = (remMs < 10u) ? remMs : 10u;
            (void)HwWaitFenceEx(waitFence, slice, FALSE);
        } else {
            LARGE_INTEGER to;
            to.QuadPart = -10000LL * ((remMs < 5u) ? remMs : 5u);
            (void)KeWaitForSingleObject(&g_SyncEvent, Executive, KernelMode, FALSE, &to);
        }
    }
}

static NTSTATUS SyncobjHandleIoctl(ULONG Nr, PVOID Data, PVOID Owner)
{
    if (g_SyncObjs == NULL) return STATUS_NO_MEMORY;
    switch (Nr) {
    case TOPAZGPU_NR_SYNCOBJ_CREATE: {
        struct drm_syncobj_create *a = (struct drm_syncobj_create *)Data;
        ULONG slot = 0u;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 1u; i < SYNCOBJ_MAX; i++) {
            if (!g_SyncObjs[i].Active) { slot = i; break; }
        }
        if (slot == 0u) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_NO_MEMORY;
        }
        RtlZeroMemory(&g_SyncObjs[slot], sizeof(g_SyncObjs[slot]));
        g_SyncObjs[slot].Active = TRUE;
        g_SyncObjs[slot].Owner = Owner;
        g_SyncObjs[slot].BinarySignaled = (a->flags & DRM_SYNCOBJ_CREATE_SIGNALED) != 0u;
        a->handle = slot;
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_DESTROY: {
        const struct drm_syncobj_destroy *a = (const struct drm_syncobj_destroy *)Data;
        if (a->handle == 0u || a->handle >= SYNCOBJ_MAX) return STATUS_INVALID_HANDLE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        RtlZeroMemory(&g_SyncObjs[a->handle], sizeof(g_SyncObjs[a->handle]));
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_RESET:
    case TOPAZGPU_NR_SYNCOBJ_SIGNAL: {
        const struct drm_syncobj_array *a = (const struct drm_syncobj_array *)Data;
        __u32 handles[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || a->handles == 0ULL) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            if (Nr == TOPAZGPU_NR_SYNCOBJ_RESET) {
                g_SyncObjs[h].BinarySignaled = FALSE;
                g_SyncObjs[h].BinaryFence = 0u;
                g_SyncObjs[h].TimelineSignaled = 0ULL;
                g_SyncObjs[h].TimelineSubmitted = 0ULL;
                g_SyncObjs[h].PtCount = 0u;
            } else {
                SyncobjSignalPointLocked(&g_SyncObjs[h], 0ULL, 0u);
            }
        }
        if (Nr == TOPAZGPU_NR_SYNCOBJ_SIGNAL) KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL: {
        const struct drm_syncobj_timeline_array *a = (const struct drm_syncobj_timeline_array *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
            ProbeForRead((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory(points, (PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            SyncobjSignalPointLocked(&g_SyncObjs[h], points[i], 0u);
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_QUERY: {
        const struct drm_syncobj_timeline_array *a = (const struct drm_syncobj_timeline_array *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0u; i < a->count_handles; i++) {
            ULONG h = handles[i];
            if (h == 0u || h >= SYNCOBJ_MAX || !g_SyncObjs[h].Active) {
                KeReleaseMutex(&g_SyncLock, FALSE);
                return STATUS_INVALID_HANDLE;
            }
            SyncobjRetireLocked(&g_SyncObjs[h]);
            points[i] = (a->flags & DRM_SYNCOBJ_QUERY_FLAGS_LAST_SUBMITTED)
                        ? g_SyncObjs[h].TimelineSubmitted
                        : g_SyncObjs[h].TimelineSignaled;
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
        __try {
            ProbeForWrite((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory((PVOID)(ULONG_PTR)a->points, points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_TRANSFER: {
        const struct drm_syncobj_transfer *a = (const struct drm_syncobj_transfer *)Data;
        if (a->src_handle == 0u || a->src_handle >= SYNCOBJ_MAX ||
            a->dst_handle == 0u || a->dst_handle >= SYNCOBJ_MAX) return STATUS_INVALID_HANDLE;
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (!g_SyncObjs[a->src_handle].Active || !g_SyncObjs[a->dst_handle].Active) {
            KeReleaseMutex(&g_SyncLock, FALSE);
            return STATUS_INVALID_HANDLE;
        }
        A740_SYNCOBJ *src = &g_SyncObjs[a->src_handle];
        A740_SYNCOBJ *dst = &g_SyncObjs[a->dst_handle];
        ULONGLONG srcPt = a->src_point;
        if (srcPt == 0ULL && !src->BinarySignaled && src->BinaryFence == 0u && src->TimelineSubmitted > 0ULL) {
            srcPt = src->TimelineSubmitted;
        }
        ULONG f = 0u;
        BOOLEAN sig = SyncobjCheckPointLocked(src, srcPt, 0u, &f);
        if (sig || f != 0u) {
            SyncobjSignalPointLocked(dst, a->dst_point, sig ? 0u : f);
        } else if (a->dst_point == 0ULL) {
            dst->BinarySignaled = FALSE;
            dst->BinaryFence = 0u;
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_WAIT: {
        struct drm_syncobj_wait *a = (struct drm_syncobj_wait *)Data;
        __u32 handles[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return SyncobjWaitArray(handles, NULL, a->count_handles, a->timeout_nsec, a->flags, &a->first_signaled);
    }
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT: {
        struct drm_syncobj_timeline_wait *a = (struct drm_syncobj_timeline_wait *)Data;
        __u32 handles[64];
        __u64 points[64];
        if (a->count_handles == 0u) return STATUS_SUCCESS;
        if (a->count_handles > 64u || !a->handles || !a->points) return STATUS_INVALID_PARAMETER;
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32), 4);
            RtlCopyMemory(handles, (PVOID)(ULONG_PTR)a->handles, a->count_handles * sizeof(__u32));
            ProbeForRead((PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64), 4);
            RtlCopyMemory(points, (PVOID)(ULONG_PTR)a->points, a->count_handles * sizeof(__u64));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
        return SyncobjWaitArray(handles, points, a->count_handles, a->timeout_nsec, a->flags, &a->first_signaled);
    }
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Fine-grained lock Submit(): copies user arrays outside g_BoLock, pins BO refs & resolves
 * per-process TTBR0 VMAs under g_BoLock, RELEASES g_BoLock BEFORE HwSubmitPrioEx()! */
static NTSTATUS Submit(struct drm_msm_gem_submit *A, PVOID Owner)
{
    struct drm_msm_gem_submit_bo *bos = NULL;
    struct drm_msm_gem_submit_cmd *cmds = NULL;
    struct drm_msm_gem_submit_syncobj inSyncs[64];
    struct drm_msm_gem_submit_syncobj outSyncs[64];
    UCHAR *submitSlab = NULL;
    ULONGLONG ibStack[SUBMIT_STACK_CMDS];
    ULONG dwStack[SUBMIT_STACK_CMDS];
    BOOLEAN ibCtxRestoreStack[SUBMIT_STACK_CMDS];
    struct drm_msm_gem_submit_cmd cmdsStack[SUBMIT_STACK_CMDS];
    struct drm_msm_gem_submit_bo bosStack[SUBMIT_STACK_BOS];
    A740_BO *pinnedBosStack[SUBMIT_STACK_BOS];
    ULONGLONG boIovasStack[SUBMIT_STACK_BOS];
    A740_BO **pinnedBos = NULL;
    ULONGLONG *boIovas = NULL;
    ULONGLONG *ib = NULL;
    ULONG *dw = NULL, i, n_ib = 0, pinnedCount = 0, fence = 0;
    BOOLEAN *ibCtxRestore = NULL;
    BOOLEAN pinsDropped = FALSE;
    NTSTATUS st = STATUS_SUCCESS;
    struct drm_msm_gem_submit snapshot = *A;
    __u64 boBytes = 0, cmdBytes = 0;
    int validation;
    A740_DEVICE *dev = (A740_DEVICE *)Owner;
    A740_AS *submitAs = OwnerAsEnsure(Owner);
    ULONG submitPrio = 2u;

    validation = MsmValidateSubmit(&snapshot, MM_USER_PROBE_ADDRESS, &boBytes, &cmdBytes);
    if (validation != 0) {
        LogPrint("msm: GEM_SUBMIT validate=%d flags=%x q=%u bos=%u cmds=%u in=%u out=%u\n",
                 validation, snapshot.flags, snapshot.queueid, snapshot.nr_bos, snapshot.nr_cmds,
                 snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs);
        return validation == -38 ? STATUS_NOT_SUPPORTED :
               validation == -14 ? STATUS_ACCESS_VIOLATION : STATUS_INVALID_PARAMETER;
    }

    if (snapshot.nr_in_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.in_syncobjs,
                         (SIZE_T)snapshot.nr_in_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
                RtlCopyMemory(&inSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.in_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(inSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_out_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.out_syncobjs,
                         (SIZE_T)snapshot.nr_out_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                RtlCopyMemory(&outSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.out_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(outSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }

    /* Wait for all IN syncobjs before submitting to hardware ring; apply MSM_SUBMIT_SYNCOBJ_RESET */
    if (snapshot.nr_in_syncobjs > 0u && g_SyncObjs != NULL) {
        __u32 hIn[64];
        __u64 pIn[64];
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            hIn[i] = inSyncs[i].handle;
            pIn[i] = inSyncs[i].point;
        }
        st = SyncobjWaitArray(hIn, pIn, snapshot.nr_in_syncobjs, 0x7FFFFFFFFFFFFFF0LL,
                              DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL | DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT, NULL);
        if (!NT_SUCCESS(st)) {
            LogPrint("msm: GEM_SUBMIT in_syncobj wait failed %08x (n=%u)\n", st, snapshot.nr_in_syncobjs);
            return st;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            if ((inSyncs[i].flags & MSM_SUBMIT_SYNCOBJ_RESET) != 0u && inSyncs[i].point == 0ULL) {
                ULONG h = inSyncs[i].handle;
                if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                    g_SyncObjs[h].BinarySignaled = FALSE;
                    g_SyncObjs[h].BinaryFence = 0u;
                }
            }
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }

    /* Syncobj-only submit (nr_cmds == 0, e.g. Vulkan empty vkQueueSubmit / DXVK Present timeline signal):
     * MUST inherit the queue's last submitted hardware fence (exact Vulkan FIFO queue ordering!),
     * NEVER signal with Fence=0u while earlier submits on the same queue are still mid-execution! */
    if (snapshot.nr_cmds == 0u) {
        ULONG qFence = 0u;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
            g_SubmitQueues[snapshot.queueid].Active) {
            qFence = g_SubmitQueues[snapshot.queueid].LastFence;
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (qFence == 0u && Owner != NULL) {
            A740_AS *oAs = OwnerAsEnsure(Owner);
            if (oAs != NULL) {
                qFence = HwAsLastFence(oAs);
            }
        }
        if (qFence != 0u && HwIsFenceDonePublic(qFence)) {
            qFence = 0u;
        }
        if (snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
            KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                ULONG h = outSyncs[i].handle;
                if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                    SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, qFence);
                }
            }
            KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
            KeReleaseMutex(&g_SyncLock, FALSE);
        }
        A->fence = (qFence != 0u) ? qFence : HwCompletedFence();
        A->fence_fd = -1;
        return STATUS_SUCCESS;
    }

    if (snapshot.nr_cmds <= SUBMIT_STACK_CMDS && snapshot.nr_bos <= SUBMIT_STACK_BOS) {
        ib = ibStack;
        dw = dwStack;
        ibCtxRestore = ibCtxRestoreStack;
        cmds = cmdsStack;
        bos = bosStack;
        pinnedBos = pinnedBosStack;
        boIovas = boIovasStack;
    } else {
        SIZE_T szIb = sizeof(*ib) * snapshot.nr_cmds;
        SIZE_T szBoIovas = sizeof(*boIovas) * snapshot.nr_bos;
        SIZE_T szPinned = sizeof(*pinnedBos) * snapshot.nr_bos;
        SIZE_T szBos = ((SIZE_T)boBytes + 7u) & ~(SIZE_T)7u;
        SIZE_T szCmds = ((SIZE_T)cmdBytes + 7u) & ~(SIZE_T)7u;
        SIZE_T szDw = (sizeof(*dw) * snapshot.nr_cmds + 7u) & ~(SIZE_T)7u;
        SIZE_T szCtx = (sizeof(*ibCtxRestore) * snapshot.nr_cmds + 7u) & ~(SIZE_T)7u;
        SIZE_T totalSlab = szIb + szBoIovas + szPinned + szBos + szCmds + szDw + szCtx;
        if (totalSlab == 0 || totalSlab > (16ULL * 1024ULL * 1024ULL)) {
            st = STATUS_INVALID_PARAMETER;
            goto out;
        }
        submitSlab = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, totalSlab, A740_POOL_TAG);
        if (submitSlab == NULL) {
            st = STATUS_NO_MEMORY;
            goto out;
        }
        SIZE_T off = 0;
        ib = (ULONGLONG *)(submitSlab + off);                      off += szIb;
        boIovas = (ULONGLONG *)(submitSlab + off);                 off += szBoIovas;
        pinnedBos = (A740_BO **)(submitSlab + off);                off += szPinned;
        bos = (struct drm_msm_gem_submit_bo *)(submitSlab + off);  off += szBos;
        cmds = (struct drm_msm_gem_submit_cmd *)(submitSlab + off); off += szCmds;
        dw = (ULONG *)(submitSlab + off);                          off += szDw;
        ibCtxRestore = (BOOLEAN *)(submitSlab + off);
    }

    __try {
        ProbeForRead((PVOID)(ULONG_PTR)snapshot.bos, (SIZE_T)boBytes, 4);
        RtlCopyMemory(bos, (PVOID)(ULONG_PTR)snapshot.bos, (SIZE_T)boBytes);
        ProbeForRead((PVOID)(ULONG_PTR)snapshot.cmds, (SIZE_T)cmdBytes, 4);
        RtlCopyMemory(cmds, (PVOID)(ULONG_PTR)snapshot.cmds, (SIZE_T)cmdBytes);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        st = STATUS_ACCESS_VIOLATION;
        goto out;
    }

    HwAsAddRef(submitAs);

    /* Phase 1 (under g_BoLock): validate handles, pin temporary BO refs, resolve per-AS VMAs */
    ULONG targetRing = 2u;
    ULONG crossRingWaitFence = 0u;
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
        g_SubmitQueues[snapshot.queueid].Active) {
        submitPrio = g_SubmitQueues[snapshot.queueid].Prio;
    } else if (dev != NULL && dev->Process != NULL && (dev->Process->Flags & 0x1u) != 0u) {
        submitPrio = 0u; /* Compositor / system high-priority ring 0 */
    }
    targetRing = A740SchedClampPrio(submitPrio);
    for (i = 0; i < snapshot.nr_bos; i++) {
        if (MsmValidateSubmitBo(&bos[i]) != 0) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        A740_BO *bo = BoGet(bos[i].handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
            break;
        }
        if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
            st = STATUS_NO_MEMORY;
            break;
        }
        bo->Refs++;
        bo->SubmitPins++;
        pinnedBos[pinnedCount++] = bo;
        if (bo->LastFence != 0u && bo->LastRing != 0xFFFFFFFFu &&
            bo->LastRing != targetRing &&
            !HwIsFenceDonePublic(bo->LastFence)) {
            if (crossRingWaitFence == 0u || (LONG)(bo->LastFence - crossRingWaitFence) > 0) {
                crossRingWaitFence = bo->LastFence;
            }
        }
        st = BoEnsureVmaLocked(bo, submitAs, &boIovas[i]);
        if (!NT_SUCCESS(st)) {
            break;
        }
    }
    if (NT_SUCCESS(st)) {
        for (i = 0; i < snapshot.nr_cmds; i++) {
            if (cmds[i].submit_idx >= snapshot.nr_bos) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
            A740_BO *bo = pinnedBos[cmds[i].submit_idx];
            ULONGLONG iova = boIovas[cmds[i].submit_idx];
            validation = MsmValidateSubmitCmd(&cmds[i], snapshot.nr_bos, bo->Size, iova);
            if (validation != 0) {
                LogPrint("msm: GEM_SUBMIT cmd[%u] invalid val=%d type=%u relocs=%u sz=%u off=%u boSz=%llu\n",
                         i, validation, cmds[i].type, cmds[i].nr_relocs, cmds[i].size,
                         cmds[i].submit_offset, (ULONGLONG)bo->Size);
                st = validation == -38 ? STATUS_NOT_SUPPORTED : STATUS_INVALID_PARAMETER;
                break;
            }
            if (cmds[i].type == MSM_SUBMIT_CMD_IB_TARGET_BUF) {
                continue;
            }
            /* NEVER skip MSM_SUBMIT_CMD_CTX_RESTORE_BUF here under g_BoLock!
             * HwSubmitPrioEx() decides strictly under g_HwLock against g_RingCtxSeqno[ring]
             * so concurrent submits or HwRecover() can never omit CTX_RESTORE_BUF after
             * CP_RESET_CONTEXT_STATE(ALL). */
            ib[n_ib] = iova + cmds[i].submit_offset;
            dw[n_ib] = cmds[i].size / 4;
            ibCtxRestore[n_ib] = (cmds[i].type == MSM_SUBMIT_CMD_CTX_RESTORE_BUF) ? TRUE : FALSE;
            n_ib++;
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);

    if (!NT_SUCCESS(st)) {
        goto unpin;
    }

    if (n_ib == 0) {
        ULONG qFence = 0u;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
            g_SubmitQueues[snapshot.queueid].Active) {
            qFence = g_SubmitQueues[snapshot.queueid].LastFence;
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        if (qFence == 0u && submitAs != NULL) {
            qFence = HwAsLastFence(submitAs);
        }
        if (qFence != 0u && HwIsFenceDonePublic(qFence)) {
            qFence = 0u;
        }
        fence = qFence;
        A->fence = (qFence != 0u) ? qFence : HwCompletedFence();
        A->fence_fd = -1;
        st = STATUS_SUCCESS;
        goto signal_out;
    }

    /* Phase 2 (OUTSIDE g_BoLock!): recover if wedged, submit to ring with real CP_SMMU_TABLE_UPDATE! */
    if (HwWedged()) {
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES) {
            InterlockedIncrement((volatile LONG *)&g_SubmitQueues[snapshot.queueid].Faults);
        }
        if (!HwRecover()) {
            st = STATUS_DEVICE_HARDWARE_ERROR;
            goto unpin;
        }
        g_LastSubmitOwner = NULL;
    }

    /* Phase 1.5 (OUTSIDE g_BoLock & g_HwLock): mainline Linux drm_sched cross-ring BO dependency sync.
     * Wait on any shared BO's in-flight fence from another hardware ring BEFORE submitting to
     * targetRing, preventing both cross-ring tearing and GPU-side priority-inversion deadlocks.
     * Matching Linux msm_gem_submit.c + drm_sched: a cross-ring dependency waiter NEVER wedges/resets
     * the GPU on timeout; the producer ring's own hangcheck wait (5000ms + a6xx_progress) is authoritative. */
    if (crossRingWaitFence != 0u) {
        (void)HwWaitFenceEx(crossRingWaitFence, A740_CROSS_RING_SYNC_TIMEOUT_MS, FALSE);
    }

    st = HwSubmitPrioEx(submitPrio, submitAs, ib, dw, ibCtxRestore, n_ib, &fence);

    if (snapshot.nr_in_syncobjs > 0u || snapshot.nr_out_syncobjs > 0u ||
        (snapshot.flags & MSM_SUBMIT_NO_IMPLICIT) != 0u) {
        static ULONG s_TuSubmitLogs = 0;
        ULONG idx = InterlockedIncrement((volatile LONG *)&s_TuSubmitLogs);
        if (idx <= 8u || !NT_SUCCESS(st)) {
            LogPrint("msm: turnip SUBMIT #%u q=%u prio=%u asid=%u bos=%u cmds=%u(ib=%u) in=%u out=%u ib0=0x%llx dw0=%u fence=%u -> %08x\n",
                     idx, snapshot.queueid, submitPrio, (ULONG)HwAsId(submitAs),
                     snapshot.nr_bos, snapshot.nr_cmds, n_ib,
                     snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs,
                     n_ib > 0 ? ib[0] : 0ULL, n_ib > 0 ? dw[0] : 0u, fence, st);
            if (idx <= 4u || !NT_SUCCESS(st)) {
                LogFlush();
            }
        }
    }

    /* Stamp LastFence monotonically AND release SubmitPins + non-final Refs in a single
     * g_BoLock acquisition BEFORE signaling out_syncobjs (cuts per-submit g_BoLock roundtrips
     * from 3 -> 2 while deferring any Refs==1->0 BoFreeLocked() until after out_syncobjs). */
    if (NT_SUCCESS(st) && n_ib > 0) {
        ULONG deferredCount = 0u;
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        g_LastSubmitOwner = Owner;
        if (dev != NULL) {
            dev->CtxRestoreDone = TRUE;
        }
        if (snapshot.queueid >= 1u && snapshot.queueid <= A740_MAX_SUBMITQUEUES &&
            g_SubmitQueues[snapshot.queueid].Active) {
            ULONG prevQf = g_SubmitQueues[snapshot.queueid].LastFence;
            if (prevQf == 0u || (LONG)(fence - prevQf) > 0) {
                g_SubmitQueues[snapshot.queueid].LastFence = fence;
            }
        }
        for (i = 0; i < pinnedCount; i++) {
            A740_BO *bo = pinnedBos[i];
            if (bo->LastFence == 0u || (LONG)(fence - bo->LastFence) > 0) {
                bo->LastFence = fence;
                bo->LastRing = targetRing;
            }
            if (bo->SubmitPins > 0u) {
                bo->SubmitPins--;
            }
            if (bo->Refs > 1) {
                bo->Refs--;
            } else {
                pinnedBos[deferredCount++] = bo;
            }
        }
        pinnedCount = deferredCount;
        pinsDropped = TRUE;
        A->fence = fence;
        A->fence_fd = -1;
        KeReleaseMutex(&g_BoLock, FALSE);
    }

signal_out:
    if (NT_SUCCESS(st) && snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
            ULONG h = outSyncs[i].handle;
            if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, fence);
            }
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
    }

unpin:
    /* Phase 3 (skipped on normal fast path when pinnedCount == 0): drop remaining pins/refs */
    if (pinnedCount > 0u) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0; i < pinnedCount; i++) {
            if (!pinsDropped && pinnedBos[i]->SubmitPins > 0u) {
                pinnedBos[i]->SubmitPins--;
            }
            if (--pinnedBos[i]->Refs == 0) {
                BoFreeLocked(pinnedBos[i], FALSE);
            }
        }
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    HwAsRelease(submitAs);

out:
    if (submitSlab != NULL) {
        ExFreePoolWithTag(submitSlab, A740_POOL_TAG);
    }
    if (!NT_SUCCESS(st)) {
        LogPrint("msm: GEM_SUBMIT failed %08x (cmds %u)\n", st, snapshot.nr_cmds);
    }
    return st;
}

static NTSTATUS VmBind(struct drm_msm_vm_bind *A, PVOID Owner)
{
    struct drm_msm_vm_bind snapshot = *A;
    struct drm_msm_vm_bind_op *ops = NULL;
    struct drm_msm_gem_submit_syncobj inSyncs[64];
    struct drm_msm_gem_submit_syncobj outSyncs[64];
    __u64 opBytes = 0;
    int validation;
    NTSTATUS st = STATUS_SUCCESS;
    A740_AS *targetAs = OwnerAsEnsure(Owner);
    ULONG i;

    validation = MsmValidateVmBind(&snapshot, MM_USER_PROBE_ADDRESS, &opBytes);
    if (validation != 0) {
        LogPrint("msm: VM_BIND validate=%d ops=%u in=%u out=%u\n",
                 validation, snapshot.nr_ops, snapshot.nr_in_syncobjs, snapshot.nr_out_syncobjs);
        return validation == -14 ? STATUS_ACCESS_VIOLATION : STATUS_INVALID_PARAMETER;
    }
    if (targetAs == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    if (snapshot.nr_in_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.in_syncobjs,
                         (SIZE_T)snapshot.nr_in_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
                RtlCopyMemory(&inSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.in_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(inSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_out_syncobjs > 0u) {
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.out_syncobjs,
                         (SIZE_T)snapshot.nr_out_syncobjs * snapshot.syncobj_stride, 4);
            for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
                RtlCopyMemory(&outSyncs[i],
                              (const UCHAR *)(ULONG_PTR)snapshot.out_syncobjs + (SIZE_T)i * snapshot.syncobj_stride,
                              sizeof(outSyncs[i]));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return STATUS_ACCESS_VIOLATION;
        }
    }
    if (snapshot.nr_ops > 0u) {
        ops = (struct drm_msm_vm_bind_op *)ExAllocatePool2(POOL_FLAG_NON_PAGED, (SIZE_T)opBytes, A740_POOL_TAG);
        if (ops == NULL) {
            return STATUS_NO_MEMORY;
        }
        __try {
            ProbeForRead((PVOID)(ULONG_PTR)snapshot.ops, (SIZE_T)opBytes, 4);
            RtlCopyMemory(ops, (PVOID)(ULONG_PTR)snapshot.ops, (SIZE_T)opBytes);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            ExFreePoolWithTag(ops, A740_POOL_TAG);
            return STATUS_ACCESS_VIOLATION;
        }
    }

    /* Wait on all IN syncobjs before mutating SMMU page tables */
    if (snapshot.nr_in_syncobjs > 0u && g_SyncObjs != NULL) {
        __u32 hIn[64];
        __u64 pIn[64];
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            hIn[i] = inSyncs[i].handle;
            pIn[i] = inSyncs[i].point;
        }
        st = SyncobjWaitArray(hIn, pIn, snapshot.nr_in_syncobjs, 0x7FFFFFFFFFFFFFF0LL,
                              DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL | DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT, NULL);
        if (!NT_SUCCESS(st)) {
            if (ops != NULL) ExFreePoolWithTag(ops, A740_POOL_TAG);
            return st;
        }
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_in_syncobjs; i++) {
            if ((inSyncs[i].flags & MSM_SUBMIT_SYNCOBJ_RESET) != 0u && inSyncs[i].point == 0ULL) {
                ULONG h = inSyncs[i].handle;
                if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                    g_SyncObjs[h].BinarySignaled = FALSE;
                    g_SyncObjs[h].BinaryFence = 0u;
                }
            }
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }

    HwAsAddRef(targetAs);
    ULONGLONG vaEnd = HwUserVaEnd();
    BOOLEAN needTlbFlush = FALSE;
    BOOLEAN waitedAsFence = FALSE;

    for (i = 0u; i < snapshot.nr_ops; i++) {
        const struct drm_msm_vm_bind_op *op = &ops[i];
        if (op->range == 0ULL || (op->iova & (PAGE_SIZE - 1u)) != 0ULL ||
            (op->range & (PAGE_SIZE - 1u)) != 0ULL ||
            op->iova < A740_VA_USER_START || op->iova > vaEnd ||
            op->range > vaEnd - op->iova || op->range > (ULONGLONG)((SIZE_T)~0ULL)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        switch (op->op) {
        case MSM_VM_BIND_OP_RESERVE:
            if (!HwAsVaReserve(targetAs, op->iova, (SIZE_T)op->range)) {
                st = STATUS_NO_MEMORY;
                break;
            }
            if ((op->flags & MSM_VM_BIND_FLAG_MAP_NULL) != 0u) {
                st = HwAsMapNullNoFlush(targetAs, op->iova, (SIZE_T)op->range, &needTlbFlush);
                if (!NT_SUCCESS(st)) {
                    HwAsVaFree(targetAs, op->iova, (SIZE_T)op->range);
                }
            }
            break;
        case MSM_VM_BIND_OP_RELEASE: {
            if (!waitedAsFence) {
                ULONG asFence = HwAsLastFence(targetAs);
                if (asFence != 0u && !HwIsFenceDonePublic(asFence)) {
                    (void)HwWaitFence(asFence, 2000u);
                }
                waitedAsFence = TRUE;
            }
            if (HwAsUnmapNoFlush(targetAs, op->iova, (SIZE_T)op->range)) {
                needTlbFlush = TRUE;
            }
            HwAsVaFree(targetAs, op->iova, (SIZE_T)op->range);
            break;
        }
        case MSM_VM_BIND_OP_MAP: {
            A740_BO *bo = NULL;
            PMDL mdl = NULL;
            BOOLEAN ro = FALSE, coherent = TRUE;
            if ((op->obj_offset & (PAGE_SIZE - 1u)) != 0ULL) {
                st = STATUS_INVALID_PARAMETER;
                break;
            }
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            bo = BoGet(op->handle);
            if (bo == NULL) {
                st = STATUS_INVALID_HANDLE;
            } else if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
                st = STATUS_NO_MEMORY;
            } else if (op->obj_offset > (ULONGLONG)bo->Size || op->range > (ULONGLONG)bo->Size - op->obj_offset) {
                st = STATUS_INVALID_PARAMETER;
            } else {
                BoRemoveFromPurgeLruLocked(bo);
                bo->Madv = MSM_MADV_WILLNEED;
                bo->Refs++;
                mdl = bo->Mdl;
                ro = ((bo->Flags & MSM_BO_GPU_READONLY) != 0u) || ((op->flags & MSM_VM_BIND_FLAG_READONLY) != 0u);
                coherent = !BoIsWc(bo);
            }
            KeReleaseMutex(&g_BoLock, FALSE);
            if (!NT_SUCCESS(st)) {
                break;
            }
            st = HwAsMapMdlSubrangeNoFlush(targetAs, op->iova, mdl, (SIZE_T)op->obj_offset,
                                           (SIZE_T)op->range, ro, coherent, &needTlbFlush);
            KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
            if (--bo->Refs == 0) {
                BoFreeLocked(bo, FALSE);
            }
            KeReleaseMutex(&g_BoLock, FALSE);
            break;
        }
        case MSM_VM_BIND_OP_MAP_NULL:
            st = HwAsMapNullNoFlush(targetAs, op->iova, (SIZE_T)op->range, &needTlbFlush);
            break;
        case MSM_VM_BIND_OP_UNMAP: {
            if (!waitedAsFence) {
                ULONG asFence = HwAsLastFence(targetAs);
                if (asFence != 0u && !HwIsFenceDonePublic(asFence)) {
                    (void)HwWaitFence(asFence, 2000u);
                }
                waitedAsFence = TRUE;
            }
            if (HwAsUnmapNoFlush(targetAs, op->iova, (SIZE_T)op->range)) {
                needTlbFlush = TRUE;
            }
            break;
        }
        default:
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!NT_SUCCESS(st)) {
            LogPrint("msm: VM_BIND op[%u] kind=%u h=%u iova=0x%llx range=0x%llx off=0x%llx failed %08x\n",
                     i, op->op, op->handle, op->iova, op->range, op->obj_offset, st);
            break;
        }
    }

    /* Defer SMMU CB0 TLBIASID to once at the end of the VM_BIND op batch */
    if (needTlbFlush) {
        HwAsFlushTlb(targetAs);
    }

    HwAsRelease(targetAs);
    if (ops != NULL) {
        ExFreePoolWithTag(ops, A740_POOL_TAG);
    }

    if (NT_SUCCESS(st) && snapshot.nr_out_syncobjs > 0u && g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        for (i = 0u; i < snapshot.nr_out_syncobjs; i++) {
            ULONG h = outSyncs[i].handle;
            if (h > 0u && h < SYNCOBJ_MAX && g_SyncObjs[h].Active) {
                SyncobjSignalPointLocked(&g_SyncObjs[h], outSyncs[i].point, 0u);
            }
        }
        KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    return st;
}

static NTSTATUS GetParam(struct drm_msm_param *A)
{
    switch (A->param) {
    case MSM_PARAM_GPU_ID:           A->value = A740_GPU_ID; break;
    case MSM_PARAM_GMEM_SIZE:        A->value = A740_GMEM_SIZE; break;
    case MSM_PARAM_CHIP_ID:          A->value = A740_CHIP_ID; break;
    case MSM_PARAM_MAX_FREQ:         A->value = A740_MAX_FREQ_HZ; break;
    case MSM_PARAM_TIMESTAMP:        A->value = HwTimestamp(); break;
    case MSM_PARAM_GMEM_BASE:        A->value = A740_GMEM_BASE; break;
    case MSM_PARAM_PRIORITIES:       A->value = A740_NR_RINGS; break;
    case MSM_PARAM_PP_PGTABLE:       A->value = HwSplitPagetables() ? 1ULL : 0ULL; break;
    case MSM_PARAM_FAULTS:           A->value = HwFaultCount(); break;
    case MSM_PARAM_SUSPENDS:         A->value = HwSuspendCount(); break;
    case MSM_PARAM_VA_START:         A->value = A740_VA_USER_START; break;
    case MSM_PARAM_VA_SIZE:          A->value = HwUserVaEnd() - A740_VA_USER_START; break;
    case MSM_PARAM_HIGHEST_BANK_BIT: A->value = A740_HBB; break;
    case MSM_PARAM_RAYTRACING:       A->value = 1ULL; break;
    case MSM_PARAM_UBWC_SWIZZLE:     A->value = 0x6ULL; break;
    case MSM_PARAM_MACROTILE_MODE:   A->value = 1ULL; break;
    case MSM_PARAM_UCHE_TRAP_BASE:   A->value = A740_UCHE_TRAP; break;
    case MSM_PARAM_VM_BIND:          A->value = HwPrrSupported() ? (HwPrrHwActive() ? 2ULL : 1ULL) : 0ULL; break;
    default:
        return STATUS_NOT_SUPPORTED;
    }
    return STATUS_SUCCESS;
}

static ULONG ComputeWaitMs(const struct drm_msm_timespec *Ts)
{
    LARGE_INTEGER freq, now;
    LONGLONG nowSec, nowNsec, dSec, dNs;

    if (Ts->tv_sec == 0 && Ts->tv_nsec == 0) {
        return 5000u;
    }
    if (Ts->tv_sec < 0) {
        return 0u;
    }
    freq.QuadPart = 0;
    now = KeQueryPerformanceCounter(&freq);
    if (freq.QuadPart <= 0) {
        return 5000u;
    }
    nowSec = now.QuadPart / freq.QuadPart;
    nowNsec = ((now.QuadPart % freq.QuadPart) * 1000000000LL) / freq.QuadPart;
    dSec = Ts->tv_sec - nowSec;
    if (dSec > 10LL) {
        return 5000u;
    }
    if (dSec < -10LL) {
        return 0u;
    }
    dNs = dSec * 1000000000LL + (Ts->tv_nsec - nowNsec);
    if (dNs <= 0) {
        return 0u;
    }
    {
        ULONGLONG ms = (ULONGLONG)(dNs + 999999LL) / 1000000ULL;
        return (ULONG)(ms > 5000ULL ? 5000ULL : ms);
    }
}

static int NtStatusToErrno(NTSTATUS St)
{
    switch (St) {
    case STATUS_SUCCESS:               return 0;
    case STATUS_INVALID_HANDLE:        return -2;
    case STATUS_NOT_FOUND:             return -2;
    case STATUS_NO_MEMORY:             return -12;
    case STATUS_ACCESS_VIOLATION:      return -14;
    case STATUS_DEVICE_BUSY:           return -16;
    case STATUS_TIMEOUT:               return -62;
    case STATUS_DEVICE_HARDWARE_ERROR: return -5;
    case STATUS_NOT_SUPPORTED:         return -38;
    default:                           return -22;
    }
}

NTSTATUS MsmEscape(struct topazgpu_escape *E, PVOID Owner)
{
    NTSTATUS st = STATUS_SUCCESS;
    PVOID d;
    A740_BO *bo;
    int validation;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || E == NULL || ((ULONG_PTR)E & 7u) != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    validation = MsmValidateEscape(E);
    if (validation != 0) {
        E->ret = validation;
        return STATUS_SUCCESS;
    }
    d = E->data;
    if (!HwStart()) {
        E->ret = -19;
        return STATUS_SUCCESS;
    }

    /* Fast-path & fine-grained locked commands that manage their own locking */
    switch (E->nr) {
    case TOPAZGPU_NR_VERSION: {
        struct topazgpu_version *v = (struct topazgpu_version *)d;
        v->major = 1;
        v->minor = MSM_VERSION_MINOR;
        v->patch = 0;
        RtlStringCbCopyA(v->name, sizeof(v->name), "msm");
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SCANOUT_HINT: {
        ULONG en = *(const ULONG *)d;
        MsmSetScanoutHint(PsGetCurrentThreadId(), (BOOLEAN)(en != 0u));
        E->ret = 0;
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_GET_CAP: {
        struct drm_get_cap *cap = (struct drm_get_cap *)d;
        if (cap->capability == DRM_CAP_SYNCOBJ || cap->capability == DRM_CAP_SYNCOBJ_TIMELINE) {
            cap->value = 1ULL;
            E->ret = 0;
        } else {
            cap->value = 0ULL;
            E->ret = 0;
        }
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_SYNCOBJ_CREATE:
    case TOPAZGPU_NR_SYNCOBJ_DESTROY:
    case TOPAZGPU_NR_SYNCOBJ_HANDLE_TO_FD:
    case TOPAZGPU_NR_SYNCOBJ_FD_TO_HANDLE:
    case TOPAZGPU_NR_SYNCOBJ_WAIT:
    case TOPAZGPU_NR_SYNCOBJ_RESET:
    case TOPAZGPU_NR_SYNCOBJ_SIGNAL:
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_WAIT:
    case TOPAZGPU_NR_SYNCOBJ_QUERY:
    case TOPAZGPU_NR_SYNCOBJ_TRANSFER:
    case TOPAZGPU_NR_SYNCOBJ_TIMELINE_SIGNAL:
        E->ret = NtStatusToErrno(SyncobjHandleIoctl(E->nr, d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GET_PARAM:
        E->ret = NtStatusToErrno(GetParam((struct drm_msm_param *)d));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_SET_PARAM: {
        struct drm_msm_param *sp = (struct drm_msm_param *)d;
        st = (sp->param == MSM_PARAM_COMM || sp->param == MSM_PARAM_CMDLINE)
             ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
        E->ret = NtStatusToErrno(st);
        return STATUS_SUCCESS;
    }
    case DRM_COMMAND_BASE + DRM_MSM_GEM_NEW:
        E->ret = NtStatusToErrno(GemNew((struct drm_msm_gem_new *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_INFO:
        E->ret = NtStatusToErrno(GemInfo((struct drm_msm_gem_info *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_FINI:
        E->ret = 0;
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_GEM_SUBMIT:
        E->ret = NtStatusToErrno(Submit((struct drm_msm_gem_submit *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_VM_BIND:
        E->ret = NtStatusToErrno(VmBind((struct drm_msm_vm_bind *)d, Owner));
        return STATUS_SUCCESS;
    case DRM_COMMAND_BASE + DRM_MSM_WAIT_FENCE: {
        const struct drm_msm_wait_fence *w = (const struct drm_msm_wait_fence *)d;
        ULONG waitMs = ComputeWaitMs(&w->timeout);
        st = HwWaitFenceEx(w->fence, waitMs, waitMs >= 5000u) ? STATUS_SUCCESS
             : (HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_TIMEOUT);
        /* Mainline Linux msm_ioctl_wait_fence() returns -ETIMEDOUT (-110), NOT -ETIME (-62)!
         * Turnip tu_wait_fence() checks (ret == -ETIMEDOUT) for VK_TIMEOUT on zombie VMA polls. */
        E->ret = (st == STATUS_TIMEOUT) ? -110 : NtStatusToErrno(st);
        return STATUS_SUCCESS;
    }
    case TOPAZGPU_NR_MMAP:
        E->ret = NtStatusToErrno(Mmap((struct topazgpu_mmap *)d));
        return STATUS_SUCCESS;
    case TOPAZGPU_NR_MUNMAP:
        E->ret = NtStatusToErrno(Munmap((struct topazgpu_mmap *)d));
        return STATUS_SUCCESS;
    default:
        break;
    }

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    switch (E->nr) {
    case DRM_COMMAND_BASE + DRM_MSM_GEM_CPU_PREP: {
        struct drm_msm_gem_cpu_prep *p = (struct drm_msm_gem_cpu_prep *)d;
        bo = BoGet(p->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
        } else if (p->op & MSM_PREP_NOSYNC) {
            st = (bo->SubmitPins == 0u &&
                  (bo->LastFence == 0u || HwIsFenceDonePublic(bo->LastFence)))
                 ? STATUS_SUCCESS : STATUS_DEVICE_BUSY;
        } else {
            ULONG waitIter = 0u;
            while (bo->SubmitPins > 0u && waitIter++ < 2000u) {
                bo->Refs++;
                KeReleaseMutex(&g_BoLock, FALSE);
                MsmSleepUs(500u);
                KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                if (--bo->Refs == 0) {
                    BoFreeLocked(bo, FALSE);
                    bo = NULL;
                    break;
                }
            }
            if (bo == NULL) {
                st = STATUS_INVALID_HANDLE;
                break;
            }
            ULONG fence = bo->LastFence;
            KeReleaseMutex(&g_BoLock, FALSE);
            st = HwWaitFence(fence, 5000u) ? STATUS_SUCCESS
                 : (HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_TIMEOUT);
            E->ret = (st == STATUS_TIMEOUT) ? -110 : NtStatusToErrno(st);
            return STATUS_SUCCESS;
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_GEM_MADVISE: {
        struct drm_msm_gem_madvise *ma = (struct drm_msm_gem_madvise *)d;
        bo = BoGet(ma->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
            ma->retained = 0;
        } else if (ma->madv == MSM_MADV_DONTNEED) {
            if (bo->Madv == __MSM_MADV_PURGED || bo->Mdl == NULL) {
                ma->retained = 0;
            } else {
                if (bo->Madv == MSM_MADV_WILLNEED && !bo->OnPurgeLru) {
                    bo->Madv = MSM_MADV_DONTNEED;
                    InsertTailList(&g_DontNeedLru, &bo->PurgeLink);
                    bo->OnPurgeLru = TRUE;
                    g_DontNeedBytes += bo->Size;
                }
                ma->retained = 1;
            }
        } else if (ma->madv == MSM_MADV_WILLNEED) {
            if (bo->Madv == __MSM_MADV_PURGED || bo->Mdl == NULL) {
                ma->retained = 0;
            } else {
                BoRemoveFromPurgeLruLocked(bo);
                bo->Madv = MSM_MADV_WILLNEED;
                ma->retained = 1;
            }
        } else {
            st = STATUS_INVALID_PARAMETER;
            ma->retained = 0;
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_NEW: {
        struct drm_msm_submitqueue *sq = (struct drm_msm_submitqueue *)d;
        ULONG slot = 0;
        if (sq->prio >= A740_NR_RINGS) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
            if (!g_SubmitQueues[qi].Active) {
                slot = qi;
                break;
            }
        }
        if (slot == 0u) {
            st = STATUS_NO_MEMORY;
            break;
        }
        g_SubmitQueues[slot].Active = TRUE;
        g_SubmitQueues[slot].Id = slot;
        g_SubmitQueues[slot].Prio = A740SchedClampPrio(sq->prio);
        g_SubmitQueues[slot].Flags = sq->flags;
        g_SubmitQueues[slot].Faults = 0u;
        g_SubmitQueues[slot].LastFence = 0u;
        g_SubmitQueues[slot].Owner = Owner;
        sq->id = slot;
        if (g_SubmitQueues[slot].Prio != 2u) {
            static ULONG s_PrioSqLogs = 0;
            if (InterlockedIncrement((volatile LONG *)&s_PrioSqLogs) <= 12u) {
                LogPrint("msm: SUBMITQUEUE_NEW id=%u prio=%u (req=%u)\n",
                         slot, g_SubmitQueues[slot].Prio, sq->prio);
            }
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_CLOSE: {
        ULONG qid = *(__u32 *)d;
        if (qid >= 1u && qid <= A740_MAX_SUBMITQUEUES && g_SubmitQueues[qid].Active) {
            RtlZeroMemory(&g_SubmitQueues[qid], sizeof(g_SubmitQueues[qid]));
        }
        break;
    }
    case DRM_COMMAND_BASE + DRM_MSM_SUBMITQUEUE_QUERY: {
        struct drm_msm_submitqueue_query *sqq = (struct drm_msm_submitqueue_query *)d;
        if (sqq->id >= 1u && sqq->id <= A740_MAX_SUBMITQUEUES && g_SubmitQueues[sqq->id].Active &&
            sqq->param == 0u /* MSM_SUBMITQUEUE_PARAM_FAULTS */ &&
            sqq->data != 0ULL && sqq->len >= sizeof(__u32)) {
            __u32 faults = g_SubmitQueues[sqq->id].Faults;
            KeReleaseMutex(&g_BoLock, FALSE);
            __try {
                ProbeForWrite((PVOID)(ULONG_PTR)sqq->data, sizeof(faults), 4);
                *(__u32 *)(ULONG_PTR)sqq->data = faults;
                sqq->len = sizeof(faults);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = STATUS_ACCESS_VIOLATION;
            }
            E->ret = NtStatusToErrno(st);
            return STATUS_SUCCESS;
        } else {
            sqq->len = 0;
        }
        break;
    }
    case TOPAZGPU_NR_GEM_CLOSE:
        bo = BoGet(((struct drm_gem_close *)d)->handle);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
        } else if (Owner != NULL && !OwnDel(Owner, bo)) {
            /* Guard against duplicate GEM_CLOSE after idempotent GEM_OPEN: never underflow bo->Refs
             * or free a BO still referenced by another owner / WDDM A740_ALLOCATION! */
            st = STATUS_INVALID_HANDLE;
        } else {
            if (--bo->Refs == 0) {
                BoFreeLocked(bo, FALSE);
            } else {
                LIST_ENTRY procMaps, devVmas;
                PMDL mdl;
                SIZE_T sz;
                PEPROCESS curProc = PsGetCurrentProcess();
                A740_AS *devAs = (Owner != NULL)
                    ? (A740_AS *)InterlockedCompareExchangePointer((PVOID volatile *)&((A740_DEVICE *)Owner)->MsmAs, NULL, NULL)
                    : NULL;
                InitializeListHead(&procMaps);
                InitializeListHead(&devVmas);
                if (devAs != NULL && !OwnHasAnyProcessLocked(Owner, bo) &&
                    BoFindVmaLocked(bo, devAs) != NULL) {
                    if (!BoWaitInFlightLocked(bo, devAs)) {
                        break;
                    }
                    BoDetachAsVmaLocked(bo, devAs, &devVmas);
                }
                if (!OwnProcessStillHoldsLocked(curProc, bo)) {
                    BoDetachMapsLocked(bo, curProc, &procMaps);
                }
                mdl = bo->Mdl;
                sz = bo->Size;
                if (!IsListEmpty(&procMaps) || !IsListEmpty(&devVmas)) {
                    bo->Refs++;
                    KeReleaseMutex(&g_BoLock, FALSE);
                    BoUnmapDetachedMaps(&procMaps, mdl, sz, FALSE);
                    BoUnmapDetachedVmas(&devVmas, sz);
                    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
                    if (--bo->Refs == 0) {
                        BoFreeLocked(bo, FALSE);
                    }
                }
            }
        }
        break;
    case TOPAZGPU_NR_GEM_FLINK: {
        struct drm_gem_flink *f = (struct drm_gem_flink *)d;
        st = (BoGet(f->handle) != NULL) ? STATUS_SUCCESS : STATUS_INVALID_HANDLE;
        f->name = f->handle;
        break;
    }
    case TOPAZGPU_NR_GEM_OPEN: {
        struct drm_gem_open *o = (struct drm_gem_open *)d;
        bo = BoGet(o->name);
        if (bo == NULL) {
            st = STATUS_INVALID_HANDLE;
        } else if (bo->Mdl == NULL || bo->Madv == __MSM_MADV_PURGED) {
            st = STATUS_NO_MEMORY;
        } else if (OwnHasLocked(Owner, bo)) {
            /* Match Linux DRM per-fd idempotent handle table: Mesa fd_bo_from_name()
             * reuses its existing handle_table entry and only issues one GEM_CLOSE,
             * so re-opening an already-owned handle must NOT leak a duplicate Refs++. */
            BoRemoveFromPurgeLruLocked(bo);
            bo->Madv = MSM_MADV_WILLNEED;
            o->handle = bo->Handle;
            o->size = bo->Size;
        } else if (!OwnAdd(Owner, bo)) {
            st = STATUS_NO_MEMORY;
        } else {
            /* Shared BOs are unpurgeable while shared across owners */
            BoRemoveFromPurgeLruLocked(bo);
            bo->Madv = MSM_MADV_WILLNEED;
            bo->Refs++;
            o->handle = bo->Handle;
            o->size = bo->Size;
        }
        break;
    }
    case TOPAZGPU_NR_GEM_BY_IOVA: {
        struct topazgpu_gem_by_iova *q = (struct topazgpu_gem_by_iova *)d;
        A740_AS *callerAs = OwnerAsPeek(Owner);
        PVOID callerProc = (Owner != NULL) ? ((A740_DEVICE *)Owner)->Process : NULL;
        PLIST_ENTRY be;
        q->handle = 0;
        q->offset = 0;
        st = STATUS_NOT_FOUND;
        if (q->iova != 0ULL && callerAs != NULL) {
            for (be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                A740_BO_VMA *v;
                if (cand->Mdl == NULL || cand->Madv == __MSM_MADV_PURGED) {
                    continue;
                }
                v = BoFindVmaLocked(cand, callerAs);
                if (v != NULL && q->iova >= v->Iova && (q->iova - v->Iova) < (ULONGLONG)cand->Size) {
                    BoRemoveFromPurgeLruLocked(cand);
                    cand->Madv = MSM_MADV_WILLNEED;
                    q->handle = cand->Handle;
                    q->offset = (unsigned)(q->iova - v->Iova);
                    st = STATUS_SUCCESS;
                    break;
                }
            }
        }
        /* Cross-device same-process fallback (WDDM D3D12 device resolving vkd3d-proton Turnip IOVA) */
        if (st == STATUS_NOT_FOUND && q->iova != 0ULL && callerProc != NULL) {
            for (be = g_Bos.Flink; be != &g_Bos; be = be->Flink) {
                A740_BO *cand = CONTAINING_RECORD(be, A740_BO, Link);
                PLIST_ENTRY ve;
                if (cand->Mdl == NULL || cand->Madv == __MSM_MADV_PURGED) {
                    continue;
                }
                for (ve = cand->Vmas.Flink; ve != &cand->Vmas; ve = ve->Flink) {
                    A740_BO_VMA *v = CONTAINING_RECORD(ve, A740_BO_VMA, Link);
                    if (v->As != NULL && HwAsProcessTag(v->As) == callerProc &&
                        q->iova >= v->Iova && (q->iova - v->Iova) < (ULONGLONG)cand->Size) {
                        BoRemoveFromPurgeLruLocked(cand);
                        cand->Madv = MSM_MADV_WILLNEED;
                        q->handle = cand->Handle;
                        q->offset = (unsigned)(q->iova - v->Iova);
                        st = STATUS_SUCCESS;
                        break;
                    }
                }
                if (NT_SUCCESS(st)) break;
            }
        }
        break;
    }
    default:
        st = STATUS_NOT_SUPPORTED;
        break;
    }

    KeReleaseMutex(&g_BoLock, FALSE);
    E->ret = NtStatusToErrno(st);
    return STATUS_SUCCESS;
}

VOID MsmEnsureStarted(VOID)
{
    if (g_SyncObjs == NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs == NULL) {
            g_SyncObjs = (A740_SYNCOBJ *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                         sizeof(A740_SYNCOBJ) * SYNCOBJ_MAX, A740_POOL_TAG);
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
    if (g_ShrinkStopInit && g_ShrinkThread == NULL) {
        KeClearEvent(&g_ShrinkStopEvent);
        MsmShrinkerStart();
    }
    MsmDmaBufInit();
}

/* Cross-driver kernel DMA-BUF callback (\Callback\Adreno740GemDmaBuf):
 * Allows QcomIris VPU (or other SM8550 engines) to pin an Adreno 740 GEM BO's physical
 * pages (PMDL) directly into their own SMMU for true hardware zero-copy DMA. */
static VOID MsmDmaBufCallback(PVOID CallbackContext, PVOID Argument1, PVOID Argument2)
{
    UNREFERENCED_PARAMETER(CallbackContext);
    UNREFERENCED_PARAMETER(Argument2);

    A740_DMABUF_REQ *req = (A740_DMABUF_REQ *)Argument1;
    if (req == NULL || req->Magic != A740_DMABUF_MAGIC || req->Version != A740_DMABUF_VERSION) {
        return;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || g_Bos.Flink == NULL) {
        req->OutStatus = (int)STATUS_INVALID_DEVICE_STATE;
        return;
    }

    if (req->Op == A740_DMABUF_OP_PIN) {
        req->OutMdl = NULL;
        req->OutSize = 0ULL;
        req->OutFlags = 0u;
        req->Cookie = NULL;

        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        A740_BO *bo = BoGet(req->GemHandle);
        if (bo == NULL || bo->Mdl == NULL || bo->Size == 0) {
            KeReleaseMutex(&g_BoLock, FALSE);
            req->OutStatus = (int)STATUS_NOT_FOUND;
            return;
        }
        /* Strict process isolation: verify calling process owns this GEM handle */
        if (req->OwnerProcess != NULL) {
            BOOLEAN owned = FALSE;
            for (PLIST_ENTRY oe = bo->Owners.Flink; oe != &bo->Owners; oe = oe->Flink) {
                BO_OWN *own = CONTAINING_RECORD(oe, BO_OWN, BoLink);
                if (own->Process == (PEPROCESS)req->OwnerProcess) {
                    owned = TRUE;
                    break;
                }
            }
            if (!owned) {
                KeReleaseMutex(&g_BoLock, FALSE);
                req->OutStatus = (int)STATUS_ACCESS_DENIED;
                return;
            }
        }
        /* Pin against shrinker purge & lifetime free while external engine holds SMMU mapping */
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
        bo->Refs++;
        req->OutMdl    = bo->Mdl;
        req->OutSize   = (unsigned long long)bo->Size;
        req->OutFlags  = bo->Flags;
        req->Cookie    = bo;
        req->OutStatus = (int)STATUS_SUCCESS;
        KeReleaseMutex(&g_BoLock, FALSE);
        return;
    }

    if (req->Op == A740_DMABUF_OP_UNPIN) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        A740_BO *bo = BoGet(req->GemHandle);
        if (bo == NULL || (req->Cookie != NULL && (PVOID)bo != req->Cookie)) {
            KeReleaseMutex(&g_BoLock, FALSE);
            req->OutStatus = (int)STATUS_NOT_FOUND;
            return;
        }
        if (bo->Refs > 0) {
            if (--bo->Refs == 0) {
                BoFreeLockedEx(bo, FALSE, TRUE);
            }
        }
        KeReleaseMutex(&g_BoLock, FALSE);
        req->OutStatus = (int)STATUS_SUCCESS;
        return;
    }

    req->OutStatus = (int)STATUS_INVALID_PARAMETER;
}

static VOID MsmDmaBufInit(VOID)
{
    if (g_DmaBufCbReg != NULL) {
        return;
    }
    UNICODE_STRING cbName;
    OBJECT_ATTRIBUTES oa;
    RtlInitUnicodeString(&cbName, A740_DMABUF_CALLBACK_NAME);
    InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
    NTSTATUS st = ExCreateCallback(&g_DmaBufCbObj, &oa, TRUE, TRUE);
    if (NT_SUCCESS(st) && g_DmaBufCbObj != NULL) {
        g_DmaBufCbReg = ExRegisterCallback(g_DmaBufCbObj, MsmDmaBufCallback, NULL);
        LogPrint("msm: DMA-BUF kernel export callback ready (%wZ reg=%p)\n", &cbName, g_DmaBufCbReg);
    } else {
        LogPrint("msm: DMA-BUF ExCreateCallback failed st=0x%08x\n", st);
    }
}

static VOID MsmDmaBufCleanup(VOID)
{
    if (g_DmaBufCbReg != NULL) {
        ExUnregisterCallback(g_DmaBufCbReg);
        g_DmaBufCbReg = NULL;
    }
    if (g_DmaBufCbObj != NULL) {
        ObDereferenceObject(g_DmaBufCbObj);
        g_DmaBufCbObj = NULL;
    }
}

VOID MsmCleanup(VOID)
{
    PLIST_ENTRY e, next;

    MsmDmaBufCleanup();
    MsmShrinkerStop();
    if (g_Bos.Flink != NULL) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        for (e = g_Owns.Flink; e != &g_Owns; e = next) {
            BO_OWN *o = CONTAINING_RECORD(e, BO_OWN, Link);
            next = e->Flink;
            RemoveEntryList(&o->Link);
            RemoveEntryList(&o->BoLink);
            RemoveEntryList(&o->DevLink);
            ObDereferenceObject(o->Process);
            ExFreePoolWithTag(o, A740_POOL_TAG);
        }
        while (!IsListEmpty(&g_Bos)) {
            A740_BO *bo = CONTAINING_RECORD(g_Bos.Flink, A740_BO, Link);
            bo->Refs = 0;
            BoFreeLocked(bo, TRUE);
        }
        g_BoPendingBytes = 0ULL;
        RtlZeroMemory(g_AsidBoBytes, sizeof(g_AsidBoBytes));
        g_LastSubmitOwner = NULL;
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    if (g_SyncObjs != NULL) {
        KeWaitForSingleObject(&g_SyncLock, Executive, KernelMode, FALSE, NULL);
        if (g_SyncObjs != NULL) {
            ExFreePoolWithTag(g_SyncObjs, A740_POOL_TAG);
            g_SyncObjs = NULL;
            KeSetEvent(&g_SyncEvent, IO_NO_INCREMENT, FALSE);
        }
        KeReleaseMutex(&g_SyncLock, FALSE);
    }
}

A740_BO *MsmBoAcquire(ULONG Name)
{
    A740_BO *bo;

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    bo = BoGet(Name);
    if (bo != NULL && bo->Mdl != NULL && bo->Madv != __MSM_MADV_PURGED) {
        BoRemoveFromPurgeLruLocked(bo);
        bo->Madv = MSM_MADV_WILLNEED;
        bo->Refs++;
    } else {
        bo = NULL;
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return bo;
}

VOID MsmBoRelease(A740_BO *Bo)
{
    if (Bo == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    if (--Bo->Refs == 0) {
        BoFreeLocked(Bo, FALSE);
    }
    KeReleaseMutex(&g_BoLock, FALSE);
}

ULONG MsmBoMaxInFlightFence(A740_BO *Bo)
{
    ULONG fence = 0u;
    if (Bo == NULL) {
        return 0u;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return MsmBoLastFenceFast(Bo);
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    fence = BoMaxInFlightFenceLocked(Bo);
    KeReleaseMutex(&g_BoLock, FALSE);
    return fence;
}

ULONG MsmBoLastFenceFast(A740_BO *Bo)
{
    ULONG fence;
    if (Bo == NULL) {
        return 0u;
    }
    fence = Bo->LastFence;
    if (Bo->OwnerAsid != 0u) {
        ULONG asFence = HwAsidLastFence(Bo->OwnerAsid);
        if (asFence != 0u && (fence == 0u || (LONG)(asFence - fence) > 0)) {
            fence = asFence;
        }
    }
    {
        LONG cnt = InterlockedCompareExchange(&Bo->VmaAsidCount, 0, 0);
        LONG scan = (cnt < 4) ? cnt : 4;
        for (LONG i = 0; i < scan; i++) {
            USHORT asid = Bo->VmaAsids[i];
            if (asid != 0u && asid != Bo->OwnerAsid) {
                ULONG asFence = HwAsidLastFence(asid);
                if (asFence != 0u && (fence == 0u || (LONG)(asFence - fence) > 0)) {
                    fence = asFence;
                }
            }
        }
    }
    return fence;
}

BOOLEAN MsmBoFastFenceDone(A740_BO *Bo)
{
    if (Bo == NULL) {
        return TRUE;
    }
    if (InterlockedCompareExchange(&Bo->VmaAsidCount, 0, 0) > 4) {
        return FALSE; /* >4 ASIDs mapped: defer to PASSIVE_LEVEL BoMaxInFlightFenceLocked */
    }
    {
        ULONG fastFence = MsmBoLastFenceFast(Bo);
        if (fastFence != 0u && !HwIsFenceDonePublic(fastFence)) {
            return FALSE;
        }
    }
    return TRUE;
}

/* Lazy KernelVa mapping for WDDM scanout/Blt BOs only (avoids burning 1.4+ GB of Kernel System PTEs
 * on pure-GPU textures/shaders/buffers that the kernel never accesses via CPU). */
PVOID MsmBoMapKernelVa(A740_BO *Bo)
{
    PVOID kva;
    if (Bo == NULL || Bo->Mdl == NULL) {
        return NULL;
    }
    kva = InterlockedCompareExchangePointer((PVOID volatile *)&Bo->KernelVa, NULL, NULL);
    if (kva != NULL) {
        return kva;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return NULL;
    }
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    kva = Bo->KernelVa;
    if (kva == NULL && Bo->Mdl != NULL) {
        kva = MmMapLockedPagesSpecifyCache(Bo->Mdl, KernelMode,
                                           BoIsWc(Bo) ? MmWriteCombined : MmCached,
                                           NULL, FALSE,
                                           NormalPagePriority | MdlMappingNoExecute);
        if (kva != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&Bo->KernelVa, kva);
        }
    }
    KeReleaseMutex(&g_BoLock, FALSE);
    return kva;
}

A740_BO *MsmBoCreate(SIZE_T Size)
{
    struct drm_msm_gem_new n;
    A740_BO *bo = NULL;

    if (!HwStart()) {
        return NULL;
    }
    RtlZeroMemory(&n, sizeof(n));
    n.size = Size;
    n.flags = MSM_BO_WC;
    if (NT_SUCCESS(GemNew(&n, NULL))) {
        KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
        bo = BoGet(n.handle);
        KeReleaseMutex(&g_BoLock, FALSE);
    }
    return bo;
}

A740_BO *MsmBoCreateContiguous(SIZE_T Size)
{
    A740_BO *bo;
    A740_BO_VMA *vma;
    A740_AS *as;
    PMDL mdl;
    PVOID kva = NULL;
    ULONGLONG iova;
    ULONG h;
    SIZE_T sz = ROUND_TO_PAGES(Size);

    if (!HwStart() || sz == 0 || sz > (64ULL * 1024ULL * 1024ULL)) {
        return MsmBoCreate(Size);
    }
    as = HwDefaultAs();
    if (as == NULL) return NULL;

    mdl = TgAllocContiguousMdl(sz, &kva);
    if (mdl == NULL) {
        return MsmBoCreate(Size); /* graceful fallback when <4GB RAM is fragmented */
    }
    HwAsAddRef(as);
    iova = HwAsVaAlloc(as, sz);
    if (iova == 0ULL || !NT_SUCCESS(HwAsMapMdl(as, iova, mdl, sz, FALSE, FALSE))) {
        if (iova != 0ULL) HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return MsmBoCreate(Size);
    }

    bo = (A740_BO *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*bo), A740_POOL_TAG);
    vma = (A740_BO_VMA *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*vma), A740_POOL_TAG);
    if (bo == NULL || vma == NULL) {
        if (bo != NULL) ExFreePoolWithTag(bo, A740_POOL_TAG);
        if (vma != NULL) ExFreePoolWithTag(vma, A740_POOL_TAG);
        HwAsUnmap(as, iova, sz);
        HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return NULL;
    }

    InitializeListHead(&bo->Maps);
    InitializeListHead(&bo->Vmas);
    InitializeListHead(&bo->Owners);
    bo->Size = sz;
    bo->Flags = MSM_BO_WC;
    bo->Madv = MSM_MADV_WILLNEED;
    bo->Refs = 1;
    bo->Contiguous = TRUE;
    bo->OwnerAsid = HwAsId(as);
    bo->Mdl = mdl;
    bo->KernelVa = kva;
    bo->Iova = iova;
    bo->PrimaryAs = as;
    vma->As = as;
    vma->Iova = iova;
    vma->Softpinned = FALSE;
    InsertTailList(&bo->Vmas, &vma->Link);
    BoRecordVmaAsidLocked(bo, as);

    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (h = g_NextHandle; h < BO_MAX && g_BoTable[h] != NULL; h++) {}
    if (h == BO_MAX) {
        for (h = 1; h < BO_MAX && g_BoTable[h] != NULL; h++) {}
    }
    if (h == BO_MAX) {
        KeReleaseMutex(&g_BoLock, FALSE);
        ExFreePoolWithTag(vma, A740_POOL_TAG);
        ExFreePoolWithTag(bo, A740_POOL_TAG);
        HwAsUnmap(as, iova, sz);
        HwAsVaFree(as, iova, sz);
        HwAsRelease(as);
        TgFreeContiguousMdl(mdl, kva, sz);
        return NULL;
    }
    g_NextHandle = (h + 1 < BO_MAX) ? (h + 1) : 1;
    bo->Handle = h;
    g_BoTable[h] = bo;
    InsertTailList(&g_Bos, &bo->Link);
    g_BoCount++;
    BoAccountAddLocked(bo->OwnerAsid, bo->Size);
    KeReleaseMutex(&g_BoLock, FALSE);
    return bo;
}

VOID MsmRemapAllBos(VOID)
{
    PLIST_ENTRY e;
    ULONG cleared = 0;

    if (g_Bos.Flink == NULL) {
        return;
    }
    /* Because HwRecover() preserves g_DefaultAs and all per-process A740_AS TTBR0 page tables
     * in physical RAM, we only need to clear stale LastFence counters and reset g_LastSubmitOwner
     * so the next submit re-emits CP_SMMU_TABLE_UPDATE cleanly! */
    KeWaitForSingleObject(&g_BoLock, Executive, KernelMode, FALSE, NULL);
    for (e = g_Bos.Flink; e != &g_Bos; e = e->Flink) {
        A740_BO *bo = CONTAINING_RECORD(e, A740_BO, Link);
        bo->LastFence = 0u;
        cleared++;
    }
    for (ULONG qi = 1u; qi <= A740_MAX_SUBMITQUEUES; qi++) {
        g_SubmitQueues[qi].LastFence = 0u;
    }
    g_LastSubmitOwner = NULL;
    KeReleaseMutex(&g_BoLock, FALSE);
    LogPrint("msm: post-recovery BO state refreshed (bos=%u, TTBR0 pagetables preserved)\n", cleared);
}
