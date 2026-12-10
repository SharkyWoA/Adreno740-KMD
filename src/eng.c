/*
 * eng.c - Async WDDM 2.4 Paging, Blt/Fill & 120 Hz Scanout Worker Engine (Adreno 740 KMD)
 * Genuine hardware fence synchronization (zero artificial busy-sleep hacks).
 */
#include "adreno740.h"

typedef struct _ENG_ITEM {
    LIST_ENTRY    Link;
    LARGE_INTEGER SubmitQpc;
    ULONG         NodeOrdinal;
    ULONG         Fence;
    ULONG         HwFence;
    ULONG         OwnerPid;
    ULONG         Bytes;
    ULONG         Prio;
    BOOLEAN       IsPaging;
    BOOLEAN       IsPreempt;
    BOOLEAN       IsStatic;
    BOOLEAN       IsCritical;
    UCHAR         Cmds[1];
} ENG_ITEM;

static LIST_ENTRY       g_NodeQueues[A740_NUM_NODES];
static ULONG            g_NodeHighPrioCount[A740_NUM_NODES];
static KSPIN_LOCK       g_QueueLock;
static KEVENT           g_Kick;
static KEVENT           g_Stop;
static KEVENT           g_PerfWake;
static KEVENT           g_PerfTimerEvent;
static PEX_TIMER        g_PerfTimer = NULL;
static PKTHREAD         g_Thread = NULL;

static EXT_CALLBACK EngPerfTimerCb;
static VOID EngPerfTimerCb(PEX_TIMER Timer, PVOID Context)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Context);
    KeSetEvent(&g_PerfTimerEvent, IO_NO_INCREMENT, FALSE);
}
static A740_FENCE_DONE  g_Done = NULL;
static PVOID            g_DoneCtx = NULL;
static volatile LONG    g_ScanKick = 0;
static volatile LONG    g_FStatePending = -1;
static volatile LONG    g_AbortStall = 0;
static volatile LONG    g_QueueDepth = 0;
static volatile LONG    g_RealWorkPending = 0;
static LONGLONG         g_PerfLastDoneQpc = 0LL;
static ENG_ITEM         g_PreemptSlots[8];
static ENG_ITEM         g_RenderSlots[32];

static ENG_ITEM *DequeueHighestPrioLocked(VOID)
{
    ULONG bestNode = A740_NUM_NODES;
    ULONG bestPrio = 0xFFFFFFFFu;

    /* Schedule across WDDM nodes by priority while strictly preserving FIFO
     * submission order WITHIN each NodeOrdinal. WDDM dxgmms2 requires
     * SubmissionFenceId completions on a given node to be strictly monotonic;
     * executing a high-priority Flip/ContextSwitch packet ahead of an earlier
     * 3D packet on the same node causes BugCheck 0x119 (1, INVALID_FENCE_ID).
     * Priority inheritance boosts a node whose queue contains any Prio==0 or
     * Preempt item so its FIFO head drains ahead of lower-priority nodes. */
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (IsListEmpty(&g_NodeQueues[n])) {
            continue;
        }
        ENG_ITEM *head = CONTAINING_RECORD(g_NodeQueues[n].Flink, ENG_ITEM, Link);
        ULONG effPrio;
        if (head->IsPreempt) {
            effPrio = 0u;
        } else if (g_NodeHighPrioCount[n] > 0u) {
            effPrio = 1u;
        } else {
            effPrio = head->Prio + 2u;
        }
        if (effPrio < bestPrio) {
            bestPrio = effPrio;
            bestNode = n;
        }
    }
    if (bestNode >= A740_NUM_NODES) {
        return NULL;
    }
    ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[bestNode]), ENG_ITEM, Link);
    if ((it->IsPreempt || it->Prio == 0u) && g_NodeHighPrioCount[bestNode] > 0u) {
        g_NodeHighPrioCount[bestNode]--;
    }
    return it;
}

static BOOLEAN AllQueuesEmptyLocked(VOID)
{
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        if (!IsListEmpty(&g_NodeQueues[n])) {
            return FALSE;
        }
    }
    return TRUE;
}

static VOID PurgeNodeNonPreemptLocked(ULONG Node, PLIST_ENTRY ToFree)
{
    PLIST_ENTRY cur = g_NodeQueues[Node].Flink;
    while (cur != &g_NodeQueues[Node]) {
        PLIST_ENTRY next = cur->Flink;
        ENG_ITEM *q = CONTAINING_RECORD(cur, ENG_ITEM, Link);
        if (!q->IsPreempt) {
            RemoveEntryList(cur);
            InterlockedDecrement(&g_QueueDepth);
            if (q->IsPaging || q->Bytes != 0u || q->Prio == 0u) {
                if (InterlockedDecrement(&g_RealWorkPending) < 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                }
            }
            if (q->Prio == 0u && g_NodeHighPrioCount[Node] > 0u) {
                g_NodeHighPrioCount[Node]--;
            }
            if (q->IsStatic) {
                q->IsStatic = FALSE;
            } else {
                InsertTailList(ToFree, &q->Link);
            }
        }
        cur = next;
    }
}

static VOID FreePurgedList(PLIST_ENTRY ToFree)
{
    while (!IsListEmpty(ToFree)) {
        ENG_ITEM *q = CONTAINING_RECORD(RemoveHeadList(ToFree), ENG_ITEM, Link);
        ExFreePoolWithTag(q, A740_POOL_TAG);
    }
}

static PUCHAR View(A740_ALLOCATION *Al, ULONG Seg, ULONGLONG Addr, PMDL *Tmp)
{
    PUCHAR p = AllocPixels(Al);

    *Tmp = NULL;
    if (p == NULL && Al != NULL && Seg == 1u) {
        p = (PUCHAR)GartMapVa(Addr, Al->Size, Tmp);
    }
    return p;
}

static BOOLEAN IsRgba32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == D3DDDIFMT_A8B8G8R8 || Fmt == D3DDDIFMT_X8B8G8R8);
}

static BOOLEAN IsBgra32Format(ULONG Fmt)
{
    return (BOOLEAN)(Fmt == 0u || Fmt == D3DDDIFMT_A8R8G8B8 || Fmt == D3DDDIFMT_X8R8G8B8);
}

static VOID BltRowSwizzle64(PULONG Dst, const ULONG *Src, LONGLONG Count, BOOLEAN SwapRb, BOOLEAN ForceOpaque)
{
    LONGLONG x = 0;
    const ULONG or32 = ForceOpaque ? 0xFF000000u : 0u;
    const ULONGLONG or64 = ForceOpaque ? 0xFF000000FF000000ULL : 0ULL;

    /* Align destination to 8-byte boundary for optimal 64-bit stores on ARM64 */
    if (Count > 0 && (((ULONG_PTR)Dst) & 7u) != 0u) {
        ULONG px = Src[0];
        Dst[0] = SwapRb
            ? (((px & 0xFF00FF00u) | ((px & 0x00FF0000u) >> 16) | ((px & 0x000000FFu) << 16)) | or32)
            : (px | or32);
        x = 1;
    }

    if (SwapRb) {
        const ULONGLONG rMask = 0x000000FF000000FFULL;
        const ULONGLONG bMask = 0x00FF000000FF0000ULL;
        const ULONGLONG gaMask = 0xFF00FF00FF00FF00ULL;

        /* 4x unrolled 64-bit SWAR: 8 pixels (32 bytes) per iteration */
        for (; x + 8 <= Count; x += 8) {
            const ULONGLONG *s64 = (const ULONGLONG *)(Src + x);
            ULONGLONG *d64 = (ULONGLONG *)(Dst + x);
#if defined(__clang__) || defined(__GNUC__)
            __builtin_prefetch(s64 + 32, 0, 0);
#endif
            ULONGLONG v0 = s64[0];
            ULONGLONG v1 = s64[1];
            ULONGLONG v2 = s64[2];
            ULONGLONG v3 = s64[3];
            d64[0] = ((v0 & rMask) << 16) | ((v0 & bMask) >> 16) | (v0 & gaMask) | or64;
            d64[1] = ((v1 & rMask) << 16) | ((v1 & bMask) >> 16) | (v1 & gaMask) | or64;
            d64[2] = ((v2 & rMask) << 16) | ((v2 & bMask) >> 16) | (v2 & gaMask) | or64;
            d64[3] = ((v3 & rMask) << 16) | ((v3 & bMask) >> 16) | (v3 & gaMask) | or64;
        }
        for (; x + 2 <= Count; x += 2) {
            ULONGLONG v = *(const ULONGLONG *)(Src + x);
            *(ULONGLONG *)(Dst + x) = ((v & rMask) << 16) | ((v & bMask) >> 16) | (v & gaMask) | or64;
        }
        for (; x < Count; x++) {
            ULONG px = Src[x];
            Dst[x] = ((px & 0xFF00FF00u) | ((px & 0x00FF0000u) >> 16) | ((px & 0x000000FFu) << 16)) | or32;
        }
    } else {
        for (; x + 8 <= Count; x += 8) {
            const ULONGLONG *s64 = (const ULONGLONG *)(Src + x);
            ULONGLONG *d64 = (ULONGLONG *)(Dst + x);
#if defined(__clang__) || defined(__GNUC__)
            __builtin_prefetch(s64 + 32, 0, 0);
#endif
            d64[0] = s64[0] | or64;
            d64[1] = s64[1] | or64;
            d64[2] = s64[2] | or64;
            d64[3] = s64[3] | or64;
        }
        for (; x + 2 <= Count; x += 2) {
            *(ULONGLONG *)(Dst + x) = *(const ULONGLONG *)(Src + x) | or64;
        }
        for (; x < Count; x++) {
            Dst[x] = Src[x] | or32;
        }
    }
}

static VOID Blt(const A740_CMD *C)
{
    PMDL ms = NULL, md = NULL;
    PUCHAR s, d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;
    LONGLONG dx = (LONGLONG)C->SrcRect.left - (LONGLONG)C->DstRect.left;
    LONGLONG dy = (LONGLONG)C->SrcRect.top - (LONGLONG)C->DstRect.top;
    BOOLEAN swapRb;
    BOOLEAN forceOpaque;

    if (C->Src == NULL || C->Dst == NULL) {
        return;
    }
    if (C->Src->Bo != NULL) {
        ULONG waitFence = MsmBoMaxInFlightFence(C->Src->Bo);
        if (waitFence != 0u) {
            (void)HwWaitFenceEx(waitFence, 2000u, FALSE);
        }
    }
    s = View(C->Src, C->SrcSeg, C->SrcAddr, &ms);
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (s == NULL || d == NULL || C->Src->Desc.pitch < 4u || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(s, ms);
        GartUnmapVa(d, md);
        return;
    }
    swapRb = (BOOLEAN)((IsRgba32Format(C->Src->Desc.format) && IsBgra32Format(C->Dst->Desc.format)) ||
                       (IsBgra32Format(C->Src->Desc.format) && IsRgba32Format(C->Dst->Desc.format)));
    forceOpaque = (BOOLEAN)(C->Dst->Desc.format == D3DDDIFMT_X8R8G8B8 ||
                            C->Dst->Desc.format == D3DDDIFMT_X8B8G8R8);
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG srcMaxW = (LONG)C->Src->Desc.width;
        LONG srcMaxH = (LONG)C->Src->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG srcPitchW = (LONG)(C->Src->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        LONG srcSizeH = (LONG)(C->Src->Size / C->Src->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (srcPitchW < srcMaxW) srcMaxW = srcPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;
        if (srcSizeH < srcMaxH) srcMaxH = srcSizeH;

        for (i = 0; i < n; i++) {
            const RECT *rr = C->NumRects ? &C->Rects[i] : &C->DstRect;
            LONGLONG left = rr->left, top = rr->top, right = rr->right, bottom = rr->bottom;
            LONGLONG w;

            if (left < 0) left = 0;
            if (top < 0) top = 0;
            if (right > dstMaxW) right = dstMaxW;
            if (bottom > dstMaxH) bottom = dstMaxH;
            if (left + dx < 0) left = -dx;
            if (top + dy < 0) top = -dy;
            if (right + dx > srcMaxW) right = srcMaxW - dx;
            if (bottom + dy > srcMaxH) bottom = srcMaxH - dy;
            w = right - left;
            if (w <= 0 || bottom <= top) {
                continue;
            }
            for (LONGLONG y = top; y < bottom; y++) {
                PUCHAR dstRow = d + (SIZE_T)y * C->Dst->Desc.pitch + (SIZE_T)left * 4u;
                const UCHAR *srcRow = s + (SIZE_T)(y + dy) * C->Src->Desc.pitch + (SIZE_T)(left + dx) * 4u;
                if (swapRb || forceOpaque) {
                    BltRowSwizzle64((PULONG)dstRow, (const ULONG *)srcRow, w, swapRb, forceOpaque);
                } else {
                    RtlCopyMemory(dstRow, srcRow, (SIZE_T)w * 4u);
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Rects : &C->DstRect, n);
    GartUnmapVa(s, ms);
    GartUnmapVa(d, md);
}

static VOID Fill(const A740_CMD *C)
{
    PMDL md = NULL;
    PUCHAR d;
    ULONG i, n = C->NumRects ? C->NumRects : 1u;

    if (C->Dst == NULL) {
        return;
    }
    d = View(C->Dst, C->DstSeg, C->DstAddr, &md);
    if (d == NULL || C->Dst->Desc.pitch < 4u) {
        GartUnmapVa(d, md);
        return;
    }
    {
        LONG dstMaxW = (LONG)C->Dst->Desc.width;
        LONG dstMaxH = (LONG)C->Dst->Desc.height;
        LONG dstPitchW = (LONG)(C->Dst->Desc.pitch / 4u);
        LONG dstSizeH = (LONG)(C->Dst->Size / C->Dst->Desc.pitch);
        if (dstPitchW < dstMaxW) dstMaxW = dstPitchW;
        if (dstSizeH < dstMaxH) dstMaxH = dstSizeH;

        for (i = 0; i < n; i++) {
            RECT r = C->NumRects ? C->Rects[i] : C->DstRect;
            if (r.left < 0) r.left = 0;
            if (r.top < 0) r.top = 0;
            if (r.right > dstMaxW) r.right = dstMaxW;
            if (r.bottom > dstMaxH) r.bottom = dstMaxH;
            for (LONG y = r.top; y < r.bottom; y++) {
                PULONG row = (PULONG)(d + (SIZE_T)y * C->Dst->Desc.pitch);
                for (LONG x = r.left; x < r.right; x++) {
                    row[x] = C->Color;
                }
            }
        }
    }
    DispPresentRects(C->Dst, d, C->NumRects ? C->Rects : &C->DstRect, n);
    GartUnmapVa(d, md);
}

static VOID PagingFill(const A740_CMD *C)
{
    PULONG d = (PULONG)AllocPixels(C->Dst);
    SIZE_T i, n = C->Bytes / 4u;

    if (d == NULL || C->Dst == NULL) {
        return;
    }
    if (n * 4u > C->Dst->Size) {
        n = C->Dst->Size / 4u;
    }
    for (i = 0; i < n; i++) {
        d[i] = C->Color;
    }
}

static VOID Execute(const ENG_ITEM *It)
{
    ULONG off;

    for (off = 0; off + sizeof(A740_CMD) <= It->Bytes; off += (ULONG)sizeof(A740_CMD)) {
        const A740_CMD *c = (const A740_CMD *)(It->Cmds + off);
        switch (c->Op) {
        case A740_CMD_BLT:
            Blt(c);
            break;
        case A740_CMD_FILL:
            Fill(c);
            break;
        case A740_CMD_PG_FILL:
            PagingFill(c);
            break;
        default:
            break;
        }
    }
}

static KSTART_ROUTINE EngThread;
static VOID EngThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_Kick, &g_Stop };
    KIRQL irql;
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        for (;;) {
            ENG_ITEM *it = NULL;
            KeAcquireSpinLock(&g_QueueLock, &irql);
            it = DequeueHighestPrioLocked();
            if (it != NULL) {
                InterlockedDecrement(&g_QueueDepth);
            }
            KeReleaseSpinLock(&g_QueueLock, irql);
            if (it == NULL) {
                break;
            }
            if (it->IsPreempt) {
                ULONG fence = it->Fence;
                ULONG node = it->NodeOrdinal;
                BOOLEAN wasStatic = it->IsStatic;
                HwTriggerPreempt(0u);
                KeAcquireSpinLock(&g_QueueLock, &irql);
                if (wasStatic) {
                    it->IsStatic = FALSE;
                }
                if (InterlockedDecrement(&g_RealWorkPending) <= 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                    InterlockedExchange(&g_AbortStall, 0);
                } else if (AllQueuesEmptyLocked()) {
                    InterlockedExchange(&g_AbortStall, 0);
                }
                KeReleaseSpinLock(&g_QueueLock, irql);
                if (!wasStatic) {
                    ExFreePoolWithTag(it, A740_POOL_TAG);
                }
                g_Done(g_DoneCtx, node, fence, TRUE);
                continue;
            }
            BOOLEAN isRealWork = (BOOLEAN)(it->IsPaging || it->Bytes != 0u || it->Prio == 0u);
            Execute(it);
            if (isRealWork) {
                if (InterlockedDecrement(&g_RealWorkPending) <= 0) {
                    InterlockedExchange(&g_RealWorkPending, 0);
                    InterlockedExchange(&g_AbortStall, 0);
                }
            }
            /* Synchronize on genuine in-flight Adreno 740 hardware fence via GIC_SPI 300 IRQ
             * and account exact per-PID GMU hardware GPU busy cycles (plus orphan non-D3D11
             * Vulkan/OpenGL/D3D12 busy cycles) on Node 0 (3D) telemetry submits for Task Manager.
             * Any real Blt/Flip/Paging/Scanout/Preempt immediately wakes g_PerfWake (<5 us) and
             * refunds any unspent microseconds so zero GPU busy time is lost under high-FPS Flip. */
            if (!isRealWork &&
                InterlockedCompareExchange(&g_RealWorkPending, 0, 0) == 0 &&
                InterlockedCompareExchange(&g_ScanKick, 0, 0) == 0 &&
                InterlockedCompareExchange(&g_QueueDepth, 0, 0) == 0) {
                /* High-resolution closed-loop GMU busy-cycle pacing for Task Manager Node 0:
                 *   1. Never sleep while another Node 0 item is already queued (g_QueueDepth > 0)
                 *      so concurrent D3D11/DWM/browser submissions cannot back up behind telemetry.
                 *   2. Cap each pacing slice at 3000 us and coalesce <400 us slivers.
                 *   3. Use EX_TIMER_HIGH_RESOLUTION and strictly debit any timer oversleep
                 *      (actualUs > remUs) via HwDebitPidBusyUs() so DXGK Node 0 utilization
                 *      tracks real GMU busyCycles 1:1 instead of inflating on coarse timer ticks. */
                LARGE_INTEGER freq = { 0 };
                LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
                ULONG budgetUs = HwTakePidBusyUs(it->OwnerPid, it->IsCritical, 3000u);
                if (budgetUs > 0u && freq.QuadPart > 0) {
                    LONGLONG activeStart = (g_PerfLastDoneQpc > it->SubmitQpc.QuadPart)
                        ? g_PerfLastDoneQpc : it->SubmitQpc.QuadPart;
                    ULONGLONG countedUs = (now.QuadPart > activeStart)
                        ? (((ULONGLONG)(now.QuadPart - activeStart) * 1000000ULL) / (ULONGLONG)freq.QuadPart)
                        : 0ULL;
                    if ((ULONGLONG)budgetUs > countedUs) {
                        ULONGLONG remUs = (ULONGLONG)budgetUs - countedUs;
                        if (remUs < 400ULL) {
                            HwRefundPidBusyUs(it->OwnerPid, (ULONG)remUs);
                        } else {
                            BOOLEAN canWait = FALSE;
                            KeAcquireSpinLock(&g_QueueLock, &irql);
                            if (InterlockedCompareExchange(&g_RealWorkPending, 0, 0) == 0 &&
                                InterlockedCompareExchange(&g_ScanKick, 0, 0) == 0 &&
                                InterlockedCompareExchange(&g_QueueDepth, 0, 0) == 0) {
                                KeResetEvent(&g_PerfWake);
                                canWait = TRUE;
                            }
                            KeReleaseSpinLock(&g_QueueLock, irql);
                            if (canWait) {
                                LARGE_INTEGER waitStart = KeQueryPerformanceCounter(NULL);
                                if (g_PerfTimer != NULL) {
                                    EXT_SET_PARAMETERS tp;
                                    ExInitializeSetTimerParameters(&tp);
                                    KeResetEvent(&g_PerfTimerEvent);
                                    ExSetTimer(g_PerfTimer, -((LONGLONG)remUs * 10LL), 0LL, &tp);
                                    PVOID waitObjs[3] = { &g_Stop, &g_PerfWake, &g_PerfTimerEvent };
                                    (void)KeWaitForMultipleObjects(3, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
                                    (void)ExCancelTimer(g_PerfTimer, NULL);
                                } else {
                                    PVOID waitObjs[2] = { &g_Stop, &g_PerfWake };
                                    LARGE_INTEGER delay;
                                    delay.QuadPart = -((LONGLONG)remUs * 10LL);
                                    (void)KeWaitForMultipleObjects(2, waitObjs, WaitAny, Executive, KernelMode, FALSE, &delay, NULL);
                                }
                                LARGE_INTEGER waitEnd = KeQueryPerformanceCounter(NULL);
                                ULONGLONG actualUs = (waitEnd.QuadPart > waitStart.QuadPart)
                                    ? (((ULONGLONG)(waitEnd.QuadPart - waitStart.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart)
                                    : 0ULL;
                                if (actualUs + 50ULL < remUs) {
                                    HwRefundPidBusyUs(it->OwnerPid, (ULONG)(remUs - actualUs));
                                } else if (actualUs > remUs + 50ULL) {
                                    HwDebitPidBusyUs(it->OwnerPid, (ULONG)(actualUs - remUs));
                                }
                            } else {
                                HwRefundPidBusyUs(it->OwnerPid, (ULONG)remUs);
                            }
                        }
                    }
                }
                g_PerfLastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
            }
            g_Done(g_DoneCtx, it->NodeOrdinal, it->Fence, FALSE);
            if (it->IsStatic) {
                KeAcquireSpinLock(&g_QueueLock, &irql);
                it->IsStatic = FALSE;
                KeReleaseSpinLock(&g_QueueLock, irql);
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        if (InterlockedExchange(&g_ScanKick, 0)) {
            DispScanoutWork();
        }
        {
            LONG targetF = InterlockedExchange(&g_FStatePending, -1);
            if (targetF >= 0) {
                (void)HwSetPowerFState((UINT)targetF);
            }
        }
        if (st == STATUS_WAIT_1) {
            break;
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS EngStart(A740_FENCE_DONE Done, PVOID Ctx)
{
    HANDLE th = NULL;
    NTSTATUS st;

    if (g_Thread != NULL) {
        return STATUS_SUCCESS;
    }
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        InitializeListHead(&g_NodeQueues[n]);
        g_NodeHighPrioCount[n] = 0u;
    }
    KeInitializeSpinLock(&g_QueueLock);
    KeInitializeEvent(&g_Kick, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_Stop, NotificationEvent, FALSE);
    KeInitializeEvent(&g_PerfWake, NotificationEvent, FALSE);
    KeInitializeEvent(&g_PerfTimerEvent, NotificationEvent, FALSE);
    if (g_PerfTimer == NULL) {
        g_PerfTimer = ExAllocateTimer(EngPerfTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION | EX_TIMER_NO_WAKE);
    }
    g_Done = Done;
    g_DoneCtx = Ctx;
    g_ScanKick = 0;
    g_FStatePending = -1;
    g_AbortStall = 0;
    g_QueueDepth = 0;
    g_RealWorkPending = 0;
    g_PerfLastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    RtlZeroMemory(g_PreemptSlots, sizeof(g_PreemptSlots));
    RtlZeroMemory(g_RenderSlots, sizeof(g_RenderSlots));
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, EngThread, NULL);
    if (!NT_SUCCESS(st)) {
        if (g_PerfTimer != NULL) {
            ExDeleteTimer(g_PerfTimer, TRUE, TRUE, NULL);
            g_PerfTimer = NULL;
        }
        return st;
    }
    st = ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&g_Thread, NULL);
    ZwClose(th);
    if (!NT_SUCCESS(st)) {
        g_Thread = NULL;
    }
    return st;
}

VOID EngStop(VOID)
{
    if (g_Thread == NULL) {
        return;
    }
    InterlockedExchange(&g_AbortStall, 1);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&g_Stop, IO_NO_INCREMENT, FALSE);
    KeWaitForSingleObject(g_Thread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(g_Thread);
    g_Thread = NULL;
    if (g_PerfTimer != NULL) {
        ExDeleteTimer(g_PerfTimer, TRUE, TRUE, NULL);
        g_PerfTimer = NULL;
    }
    for (ULONG n = 0; n < A740_NUM_NODES; n++) {
        while (!IsListEmpty(&g_NodeQueues[n])) {
            ENG_ITEM *it = CONTAINING_RECORD(RemoveHeadList(&g_NodeQueues[n]), ENG_ITEM, Link);
            if (it->IsStatic) {
                it->IsStatic = FALSE;
            } else {
                ExFreePoolWithTag(it, A740_POOL_TAG);
            }
        }
        g_NodeHighPrioCount[n] = 0u;
    }
    g_QueueDepth = 0;
    g_RealWorkPending = 0;
    g_AbortStall = 0;
    g_FStatePending = -1;
}

NTSTATUS EngSubmitNodePrioEx(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence,
                             BOOLEAN IsPaging, ULONG Prio, ULONG OwnerPid, BOOLEAN IsCritical)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    ULONG ring = A740SchedClampPrio(IsPaging ? 0u : Prio);
    BOOLEAN isRealWork = (BOOLEAN)(IsPaging || Bytes != 0u || ring == 0u);
    ULONG hwFence = (!IsPaging && Bytes == 0u)
        ? (OwnerPid ? HwLastSubmittedFenceForPid(OwnerPid) : HwRingLastSubmittedFence(ring))
        : 0u;
    LARGE_INTEGER subQpc = KeQueryPerformanceCounter(NULL);

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (isRealWork) {
        InterlockedExchange(&g_AbortStall, 1);
    }
    if (Bytes == 0u) {
        KeAcquireSpinLock(&g_QueueLock, &irql);
        for (ULONG i = 0; i < RTL_NUMBER_OF(g_RenderSlots); i++) {
            if (!g_RenderSlots[i].IsStatic) {
                it = &g_RenderSlots[i];
                it->IsStatic = TRUE;
                break;
            }
        }
        if (it != NULL) {
            it->SubmitQpc = subQpc;
            it->NodeOrdinal = node;
            it->Fence = Fence;
            it->HwFence = hwFence;
            it->OwnerPid = OwnerPid;
            it->Bytes = 0u;
            it->Prio = ring;
            it->IsPaging = IsPaging;
            it->IsPreempt = FALSE;
            it->IsCritical = IsCritical;
            InsertTailList(&g_NodeQueues[node], &it->Link);
            if (ring == 0u) {
                g_NodeHighPrioCount[node]++;
            }
            InterlockedIncrement(&g_QueueDepth);
            if (isRealWork) {
                InterlockedIncrement(&g_RealWorkPending);
                KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
            }
            KeReleaseSpinLock(&g_QueueLock, irql);
            KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
            return STATUS_SUCCESS;
        }
        KeReleaseSpinLock(&g_QueueLock, irql);
    }
    it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                     FIELD_OFFSET(ENG_ITEM, Cmds) + (SIZE_T)Bytes + 1u,
                                     A740_POOL_TAG);
    if (it == NULL) {
        return STATUS_NO_MEMORY;
    }
    it->SubmitQpc = subQpc;
    it->NodeOrdinal = node;
    it->Fence = Fence;
    it->HwFence = hwFence;
    it->OwnerPid = OwnerPid;
    it->Bytes = Bytes;
    it->Prio = ring;
    it->IsPaging = IsPaging;
    it->IsPreempt = FALSE;
    it->IsStatic = FALSE;
    it->IsCritical = IsCritical;
    if (Bytes != 0u && Cmds != NULL) {
        RtlCopyMemory(it->Cmds, Cmds, Bytes);
    }
    KeAcquireSpinLock(&g_QueueLock, &irql);
    InsertTailList(&g_NodeQueues[node], &it->Link);
    if (ring == 0u) {
        g_NodeHighPrioCount[node]++;
    }
    InterlockedIncrement(&g_QueueDepth);
    if (isRealWork) {
        InterlockedIncrement(&g_RealWorkPending);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&g_QueueLock, irql);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS EngSubmitNodePrio(ULONG NodeOrdinal, const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging, ULONG Prio)
{
    return EngSubmitNodePrioEx(NodeOrdinal, Cmds, Bytes, Fence, IsPaging, Prio, 0u, FALSE);
}

NTSTATUS EngSubmit(const VOID *Cmds, ULONG Bytes, ULONG Fence, BOOLEAN IsPaging)
{
    return EngSubmitNodePrio(IsPaging ? A740_NODE_PAGING : A740_NODE_3D, Cmds, Bytes, Fence, IsPaging, IsPaging ? 0u : 2u);
}

NTSTATUS EngPreemptNode(ULONG NodeOrdinal, ULONG PreemptFence)
{
    ENG_ITEM *it = NULL;
    KIRQL irql;
    ULONG node = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    InitializeListHead(&toFree);
    InterlockedExchange(&g_AbortStall, 1);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_PreemptSlots); i++) {
        if (!g_PreemptSlots[i].IsStatic) {
            it = &g_PreemptSlots[i];
            it->IsStatic = TRUE;
            break;
        }
    }
    if (it != NULL) {
        /* WDDM preemption cancels all unstarted DMA packets on this node prior to
         * signaling DXGK_INTERRUPT_DMA_PREEMPTED(LastCompletedFenceId). Leaving
         * older queued packets behind would later report DMA_COMPLETED for fences
         * dxgmms2 already preempted/re-submitted -> BugCheck 0x119(1). */
        PurgeNodeNonPreemptLocked(node, &toFree);
        it->NodeOrdinal = node;
        it->Fence = PreemptFence;
        it->Bytes = 0;
        it->Prio = 0u;
        it->IsPaging = TRUE;
        it->IsPreempt = TRUE;
        InsertTailList(&g_NodeQueues[node], &it->Link);
        g_NodeHighPrioCount[node]++;
        InterlockedIncrement(&g_QueueDepth);
        InterlockedIncrement(&g_RealWorkPending);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeReleaseSpinLock(&g_QueueLock, irql);
        FreePurgedList(&toFree);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
        return STATUS_SUCCESS;
    }
    KeReleaseSpinLock(&g_QueueLock, irql);

    it = (ENG_ITEM *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*it), A740_POOL_TAG);
    if (it == NULL) {
        return STATUS_NO_MEMORY;
    }
    it->NodeOrdinal = node;
    it->Fence = PreemptFence;
    it->Bytes = 0;
    it->Prio = 0u;
    it->IsPaging = TRUE;
    it->IsPreempt = TRUE;
    it->IsStatic = FALSE;
    KeAcquireSpinLock(&g_QueueLock, &irql);
    PurgeNodeNonPreemptLocked(node, &toFree);
    InsertTailList(&g_NodeQueues[node], &it->Link);
    g_NodeHighPrioCount[node]++;
    InterlockedIncrement(&g_QueueDepth);
    InterlockedIncrement(&g_RealWorkPending);
    KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
    KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

VOID EngPurgeNode(ULONG NodeOrdinal)
{
    KIRQL irql;
    LIST_ENTRY toFree;

    if (g_Thread == NULL) {
        return;
    }
    InitializeListHead(&toFree);
    InterlockedExchange(&g_AbortStall, 1);
    KeAcquireSpinLock(&g_QueueLock, &irql);
    if (NodeOrdinal < A740_NUM_NODES) {
        PurgeNodeNonPreemptLocked(NodeOrdinal, &toFree);
    } else {
        for (ULONG n = 0; n < A740_NUM_NODES; n++) {
            PurgeNodeNonPreemptLocked(n, &toFree);
        }
    }
    KeReleaseSpinLock(&g_QueueLock, irql);
    FreePurgedList(&toFree);
}

VOID EngKickScanout(VOID)
{
    if (g_Thread != NULL) {
        InterlockedExchange(&g_ScanKick, 1);
        KeSetEvent(&g_PerfWake, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}

VOID EngNotifyFState(UINT FState)
{
    if (g_Thread != NULL) {
        InterlockedExchange(&g_FStatePending, (LONG)FState);
        KeSetEvent(&g_Kick, IO_NO_INCREMENT, FALSE);
    }
}
