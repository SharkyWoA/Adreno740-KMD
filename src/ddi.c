/*
 * ddi.c - WDDM 2.7 Full Display (3048x2032 @ 120Hz Dual-DSI + DP) + 3D Adreno 740 DDI Layer
 *         with Per-Process 39-bit GpuMmu Virtual Address Isolation & WSL2 GPU-PV Support
 */
#include "adreno740.h"
#include "disp_cursor.h"
#include "disp_mpo.h"
#include "a740_memory.h"
#include <aux_klib.h>
#include "a740_vram.h"
#include "a740_dmi.h"

/* Official WDK 10.0.26100 structs from d3dkmdt.h (DXGK_NODE_PERFDATA, DXGK_ADAPTER_PERFDATA,
 * DXGK_ADAPTER_PERFDATACAPS, DXGK_GPUVERSION) — zero hand-packed layout mismatches! */

typedef struct _NOTIFY_CTX {
    A740_ADAPTER *Adapter;
    ULONG           NodeOrdinal;
    ULONG           Fence;
    BOOLEAN         IsPreempt;
} NOTIFY_CTX;

#define GART_PAGES ((ULONG)(A740_APERTURE_SIZE / PAGE_SIZE))
static PPFN_NUMBER g_Gart = NULL;
static KMUTEX g_GartLock;
static BOOLEAN g_GartLockInit = FALSE;

static __inline BOOLEAN FenceIsNewer(ULONG Fence, ULONG LastFence)
{
    return (BOOLEAN)(Fence != 0u && ((LONG)(Fence - LastFence) > 0));
}

static BOOLEAN AdvanceFenceRoutine(PVOID Ctx)
{
    NOTIFY_CTX *n = (NOTIFY_CTX *)Ctx;
    ULONG node = (n->NodeOrdinal < A740_NUM_NODES) ? n->NodeOrdinal : 0u;

    if (FenceIsNewer(n->Fence, n->Adapter->LastCompletedFence[node])) {
        n->Adapter->LastCompletedFence[node] = n->Fence;
    }
    return TRUE;
}

static BOOLEAN NotifyRoutine(PVOID Ctx)
{
    NOTIFY_CTX *n = (NOTIFY_CTX *)Ctx;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    ULONG node = (n->NodeOrdinal < A740_NUM_NODES) ? n->NodeOrdinal : 0u;

    RtlZeroMemory(&d, sizeof(d));
    if (n->IsPreempt) {
        d.InterruptType = DXGK_INTERRUPT_DMA_PREEMPTED;
        d.DmaPreempted.PreemptionFenceId = n->Fence;
        d.DmaPreempted.NodeOrdinal = node;
        d.DmaPreempted.EngineOrdinal = 0;
        d.DmaPreempted.LastCompletedFenceId = n->Adapter->LastCompletedFence[node];
        n->Adapter->Dxgk.DxgkCbNotifyInterrupt(n->Adapter->Dxgk.DeviceHandle, &d);
        n->Adapter->Dxgk.DxgkCbQueueDpc(n->Adapter->Dxgk.DeviceHandle);
        return TRUE;
    }
    if (n->Fence != 0u) {
        if (!FenceIsNewer(n->Fence, n->Adapter->LastCompletedFence[node])) {
            /* Never report a duplicate or older SubmissionFenceId to dxgmms2
             * (doing so triggers BugCheck 0x119(1, INVALID_FENCE_ID_REPORTED)). */
            return FALSE;
        }
        d.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
        d.DmaCompleted.SubmissionFenceId = n->Fence;
        d.DmaCompleted.NodeOrdinal = node;
        d.DmaCompleted.EngineOrdinal = 0;
        n->Adapter->Dxgk.DxgkCbNotifyInterrupt(n->Adapter->Dxgk.DeviceHandle, &d);
        n->Adapter->LastCompletedFence[node] = n->Fence;
        n->Adapter->Dxgk.DxgkCbQueueDpc(n->Adapter->Dxgk.DeviceHandle);
    }
    return TRUE;
}

static VOID AdvanceAbortedFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG AbortedFence)
{
    NOTIFY_CTX n;
    BOOLEAN ret = FALSE;

    if (A == NULL || AbortedFence == 0u || A->Dxgk.DxgkCbSynchronizeExecution == NULL) {
        return;
    }
    n.Adapter = A;
    n.NodeOrdinal = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    n.Fence = AbortedFence;
    n.IsPreempt = FALSE;
    (void)A->Dxgk.DxgkCbSynchronizeExecution(A->Dxgk.DeviceHandle, AdvanceFenceRoutine, &n, 0, &ret);
}

static VOID CompleteFenceEx(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence, BOOLEAN IsPreempt)
{
    NOTIFY_CTX n;
    BOOLEAN ret = FALSE;
    NTSTATUS st;
    static volatile LONG errLog = 0;
    static volatile LONG dupLog = 0;

    n.Adapter = A;
    n.NodeOrdinal = (NodeOrdinal < A740_NUM_NODES) ? NodeOrdinal : 0u;
    n.Fence = Fence;
    n.IsPreempt = IsPreempt;
    st = A->Dxgk.DxgkCbSynchronizeExecution(A->Dxgk.DeviceHandle, NotifyRoutine, &n, 0, &ret);
    if (!NT_SUCCESS(st) && KeGetCurrentIrql() == PASSIVE_LEVEL &&
        InterlockedIncrement(&errLog) <= 10) {
        LogPrint("CompleteFence n=%u f=%u (preempt=%u): SynchronizeExecution -> %08x ret=%u\n",
                 n.NodeOrdinal, Fence, IsPreempt ? 1u : 0u, st, ret);
    } else if (NT_SUCCESS(st) && !ret && !IsPreempt && Fence != 0u &&
               KeGetCurrentIrql() == PASSIVE_LEVEL &&
               InterlockedIncrement(&dupLog) <= 16) {
        LogPrint("CompleteFence: suppressed non-monotonic fence n=%u f=0x%x last=0x%x\n",
                 n.NodeOrdinal, Fence, A->LastCompletedFence[n.NodeOrdinal]);
    }
}

static VOID CompleteFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence)
{
    CompleteFenceEx(A, NodeOrdinal, Fence, FALSE);
}

static VOID PreemptFence(A740_ADAPTER *A, ULONG NodeOrdinal, ULONG Fence)
{
    CompleteFenceEx(A, NodeOrdinal, Fence, TRUE);
}

static VOID FenceDone(PVOID Ctx, ULONG NodeOrdinal, ULONG Fence, BOOLEAN IsPreempt)
{
    CompleteFenceEx((A740_ADAPTER *)Ctx, NodeOrdinal, Fence, IsPreempt);
}

static BOOLEAN TgWideContainsAsciiI(const WCHAR *Buf, ULONG CharCount, const CHAR *Needle)
{
    ULONG nLen = 0u;
    if (Buf == NULL || Needle == NULL) return FALSE;
    while (Needle[nLen] != '\0') nLen++;
    if (nLen == 0u || CharCount < nLen) return FALSE;
    for (ULONG i = 0u; i + nLen <= CharCount; i++) {
        ULONG j = 0u;
        for (; j < nLen; j++) {
            WCHAR wc = Buf[i + j];
            CHAR nc = Needle[j];
            if (wc >= L'A' && wc <= L'Z') wc = (WCHAR)(wc + (L'a' - L'A'));
            if (nc >= 'A' && nc <= 'Z') nc = (CHAR)(nc + ('a' - 'A'));
            if (wc != (WCHAR)(UCHAR)nc) break;
        }
        if (j == nLen) return TRUE;
    }
    return FALSE;
}

static VOID TgSetRegValue(HANDLE hKey, const WCHAR *Name, ULONG Type, const VOID *Data, ULONG DataSize)
{
    UNICODE_STRING uName;
    RtlInitUnicodeString(&uName, Name);
    (void)ZwSetValueKey(hKey, &uName, 0, Type, (PVOID)Data, DataSize);
}

static VOID TgEnsureOpenGlDriver(HANDLE hKey, const WCHAR *Name, const WCHAR *Default, ULONG Bytes)
{
    ULONG buf[128], len;
    UNICODE_STRING value;
    RtlInitUnicodeString(&value, Name);
    NTSTATUS st = ZwQueryValueKey(hKey, &value, KeyValuePartialInformation, buf, sizeof(buf), &len);
    if (NT_SUCCESS(st)) {
        const KEY_VALUE_PARTIAL_INFORMATION *kv = (const KEY_VALUE_PARTIAL_INFORMATION *)buf;
        if ((kv->Type == REG_MULTI_SZ || kv->Type == REG_SZ || kv->Type == REG_EXPAND_SZ) &&
            TgWideContainsAsciiI((const WCHAR *)kv->Data, kv->DataLength / sizeof(WCHAR), "adreno740_ogl")) {
            return;
        }
    } else if (st != STATUS_OBJECT_NAME_NOT_FOUND) {
        /* Leave unreadable or oversized selections intact. */
        return;
    }
    TgSetRegValue(hKey, Name, REG_MULTI_SZ, Default, Bytes);
}

/* Self-healing migration for in-place upgrades from legacy d3d10umd -> Pure-DXVK adreno740_d3d11umd.dll:
 * runs inside DxgkDdiAddDevice BEFORE dxgkrnl / dwm.exe queries UserModeDriverName, so the login screen
 * binds adreno740_d3d11umd.dll immediately on first boot even before pnputil finishes re-binding the INF. */
static VOID TgMigrateLegacyUmdRegistry(PDEVICE_OBJECT Pdo)
{
    HANDLE hKey = NULL;
    ULONG qBuf[128];
    ULONG retLen = 0u;
    UNICODE_STRING valName;
    BOOLEAN needMigrate = FALSE;

    if (Pdo == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    if (!NT_SUCCESS(IoOpenDeviceRegistryKey(Pdo, PLUGPLAY_REGKEY_DRIVER, KEY_READ | KEY_WRITE, &hKey)) ||
        hKey == NULL) {
        return;
    }

    RtlInitUnicodeString(&valName, L"UserModeDriverName");
    RtlZeroMemory(qBuf, sizeof(qBuf));
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, qBuf, sizeof(qBuf), &retLen))) {
        const KEY_VALUE_PARTIAL_INFORMATION *kv = (const KEY_VALUE_PARTIAL_INFORMATION *)qBuf;
        const WCHAR *wdata = (const WCHAR *)kv->Data;
        ULONG wchars = kv->DataLength / sizeof(WCHAR);
        if (TgWideContainsAsciiI(wdata, wchars, "d3d10umd") ||
            !TgWideContainsAsciiI(wdata, wchars, "adreno740_d3d11umd")) {
            needMigrate = TRUE;
        }
    } else {
        needMigrate = TRUE;
    }

    if (needMigrate) {
        static const WCHAR kInst[]    = L"adreno740_d3d11umd\0adreno740_d3d12umd\0";
        static const WCHAR kInstWow[] = L"adreno740_d3d11umd_x86\0adreno740_d3d12umd_x86\0";
        static const WCHAR kUmd[]     = L"<>\0adreno740_d3d11umd.dll\0adreno740_d3d11umd.dll\0adreno740_d3d12umd.dll\0";
        static const WCHAR kUmdWow[]  = L"<>\0adreno740_d3d11umd_x86.dll\0adreno740_d3d11umd_x86.dll\0adreno740_d3d12umd_x86.dll\0";
        static const WCHAR kD12[]     = L"adreno740_d3d12umd.dll";
        static const WCHAR kD12Wow[]  = L"adreno740_d3d12umd_x86.dll";
        static const WCHAR kOgl[]     = L"adreno740_ogl.dll\0";
        static const WCHAR kOglWow[]  = L"adreno740_ogl_x86.dll\0";

        TgSetRegValue(hKey, L"InstalledDisplayDrivers",    REG_MULTI_SZ, kInst,    sizeof(kInst));
        TgSetRegValue(hKey, L"InstalledDisplayDriversWow", REG_MULTI_SZ, kInstWow, sizeof(kInstWow));
        TgSetRegValue(hKey, L"UserModeDriverName",         REG_MULTI_SZ, kUmd,     sizeof(kUmd));
        TgSetRegValue(hKey, L"UserModeDriverNameWow",      REG_MULTI_SZ, kUmdWow,  sizeof(kUmdWow));
        TgSetRegValue(hKey, L"UserModeDriverNameD3D12",    REG_SZ,       kD12,     sizeof(kD12));
        TgSetRegValue(hKey, L"UserModeDriverNameD3D12Wow", REG_SZ,       kD12Wow,  sizeof(kD12Wow));
        TgEnsureOpenGlDriver(hKey, L"OpenGLDriverName",    kOgl,    sizeof(kOgl));
        TgEnsureOpenGlDriver(hKey, L"OpenGLDriverNameWoW", kOglWow, sizeof(kOglWow));
        (void)ZwFlushKey(hKey);
        LogPrint("AddDevice: migrated legacy d3d10umd registry -> adreno740_d3d11umd.dll (Pure-DXVK v2.13)\n");
        LogFlush();
    }

    ZwClose(hKey);
}

static NTSTATUS TgAddDevice(const PDEVICE_OBJECT Pdo, PVOID *Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*a), A740_POOL_TAG);

    if (a == NULL) {
        return STATUS_NO_MEMORY;
    }
    a->Pdo = Pdo;
    *Ctx = a;
    LogPrint("AddDevice pdo=%p\n", Pdo);
    TgMigrateLegacyUmdRegistry(Pdo);
    return STATUS_SUCCESS;
}

/* Run once per start at PASSIVE_LEVEL. No MMIO or physical mapping. */
static ULONGLONG A740GetReservation(VOID)
{
    UCHAR table[A740_RESERVATION_RECORD_LENGTH] = {0};
    ULONG length = 0, i;
    PPHYSICAL_MEMORY_RANGE ranges;
    ULONGLONG reservation, valid = 0;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !NT_SUCCESS(AuxKlibInitialize()) ||
        !NT_SUCCESS(AuxKlibGetSystemFirmwareTable(0x41435049u, 0x52564753u,
            table, sizeof(table), &length))) return 0;
    reservation = A740ReservationBase(table, length);
    if (!reservation) return 0;
    ranges = MmGetPhysicalMemoryRanges();
    if (!ranges) return 0;
    for (i = 0; ; ++i) {
        LONGLONG base = ranges[i].BaseAddress.QuadPart;
        LONGLONG size = ranges[i].NumberOfBytes.QuadPart;
        if (!base && !size) {
            if (i) valid = reservation;
            break;
        }
        if (base < 0 || size <= 0 || !A740OutsideRam(reservation, base, size)) break;
    }
    ExFreePool(ranges);
    return valid;
}

/* Device properties are volatile and republished on each adapter start. */
static VOID A740SetProperty(PDEVICE_OBJECT pdo, ULONG id, DEVPROPTYPE type, ULONG length, PVOID data)
{
    DEVPROPKEY key = {{0x4265e5c8,0x0794,0x4268,{0x86,0x43,0x97,0x90,0x87,0x06,0xa9,0x1d}},0};
    NTSTATUS status;
    key.pid = id;
    status = IoSetDevicePropertyData(pdo, &key, 0, 0, type, length, data);
    if (!NT_SUCCESS(status)) LogPrint("GPU property %lu status=%08x\n", id, status);
}

static VOID A740PublishGpu(A740_ADAPTER *a)
{
    A740_DDR_INFO dmi = {0};
    ULONG size = 65536, actual = 0, sp = 6, chip = (ULONG)A740_CHIP_ID;
    ULONG rate = (ULONG)(A740_DDR_MAX_HZ / 1000000ULL);
    ULONG reserved = a->VramReservationBase ? (ULONG)(A740_VRAM_SIZE >> 20) : 0;
    if (!a->Pdo || !a->VramReservationBase || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (NT_SUCCESS(AuxKlibInitialize())) {
        UCHAR *raw = (UCHAR *)ExAllocatePool2(POOL_FLAG_PAGED, size, A740_POOL_TAG);
        if (raw) {
            if (NT_SUCCESS(AuxKlibGetSystemFirmwareTable(0x52534d42u, 0, raw, size, &actual)) && actual <= size)
                (void)A740ReadDmi(raw, actual, &dmi);
            ExFreePool(raw);
        }
    }
#define GPU_STR(id, str) A740SetProperty(a->Pdo, id, DEVPROP_TYPE_STRING, sizeof(str), (PVOID)(str))
#define GPU_U32(id, v) A740SetProperty(a->Pdo, id, DEVPROP_TYPE_UINT32, sizeof(ULONG), &(v))
    GPU_STR(2, L"C510v2");
    GPU_STR(3, L"4 nm");
    GPU_U32(4, sp);
    GPU_U32(5, chip);
    GPU_U32(6, reserved);
    GPU_U32(7, rate);

    switch (dmi.vendor) {
    case 1: GPU_STR(9, L"Micron"); break;
    case 2: GPU_STR(9, L"Samsung"); break;
    case 3: GPU_STR(9, L"SK hynix"); break;
    case 4: GPU_STR(9, L"CXMT"); break;
    default: break;
    }
    if (dmi.width) GPU_U32(10, dmi.width);
    if (dmi.family == 0x23) GPU_STR(11, L"LPDDR5");
    if (dmi.platform5x) GPU_STR(12, L"LPDDR5X");
#undef GPU_STR
#undef GPU_U32
}


static NTSTATUS TgStartDevice(const PVOID Ctx, PDXGK_START_INFO StartInfo, PDXGKRNL_INTERFACE Dxgk,
                              PULONG NumSources, PULONG NumChildren)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    NTSTATUS st;

    UNREFERENCED_PARAMETER(StartInfo);
    MsmEnsureStarted();
    RtlCopyMemory(&a->Dxgk, Dxgk, sizeof(a->Dxgk));
    HwBindInterruptLock(&a->Dxgk);
    if (!g_GartLockInit) {
        KeInitializeMutex(&g_GartLock, 0);
        g_GartLockInit = TRUE;
    }
    if (g_Gart == NULL) {
        g_Gart = (PPFN_NUMBER)ExAllocatePool2(POOL_FLAG_NON_PAGED, (SIZE_T)GART_PAGES * sizeof(PFN_NUMBER), A740_POOL_TAG);
    }
    st = EngStart(FenceDone, a);
    if (!NT_SUCCESS(st)) {
        LogPrint("StartDevice: EngStart failed %08x\n", st);
        return st;
    }
    st = DispStart(&a->Dxgk);
    if (!NT_SUCCESS(st)) {
        LogPrint("StartDevice: DispStart failed %08x (falling back to NumSources=0)\n", st);
        *NumSources = 0;
        *NumChildren = 0;
    } else {
        *NumSources = 2;
        *NumChildren = 2;
    }
    a->VramReservationBase = A740GetReservation();
    A740PublishGpu(a);
    LogPrint("StartDevice: VRAM reservation base=%llx\n", a->VramReservationBase);
    a->Started = TRUE;
    LogPrint("StartDevice: Adreno 740 WDDM 2.7 Full Display+3D GpuMmu adapter ready (NumSources=%u NumChildren=%u)\n",
             *NumSources, *NumChildren);
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS TgStopDevice(const PVOID Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;

    LogPrint("StopDevice\n");
    if (a != NULL) {
        a->VramReservationBase = 0;
        a->Started = FALSE;
    }
    HwBindInterruptLock(NULL);
    DispStop();
    EngStop();
    HwHaltForCleanup();
    MsmCleanup();
    TgContigPoolCleanup();
    HwStop();
    if (g_GartLockInit) {
        KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
        if (g_Gart != NULL) {
            ExFreePoolWithTag(g_Gart, A740_POOL_TAG);
            g_Gart = NULL;
        }
        KeReleaseMutex(&g_GartLock, FALSE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS TgRemoveDevice(const PVOID Ctx)
{
    LogPrint("RemoveDevice\n");
    if (Ctx != NULL) {
        ExFreePoolWithTag(Ctx, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS TgDispatchIoRequest(const PVOID Ctx, ULONG Src, PVIDEO_REQUEST_PACKET Vrp)
{
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Src);
    UNREFERENCED_PARAMETER(Vrp);
    return STATUS_NOT_SUPPORTED;
}

static BOOLEAN TgInterruptRoutine(const PVOID Ctx, ULONG Msg)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    BOOLEAN queueDpc = FALSE;
    UNREFERENCED_PARAMETER(Msg);
    /* When Dxgkrnl owns SPI 83 instead of letting IoConnectInterruptEx bind it,
     * DispHwVsyncIsrShared() handles the MDSS line without skipping RBBM. */
    BOOLEAN dispHandled = DispHwVsyncIsrShared();
    if (HwIsr(&queueDpc)) {
        if (queueDpc && a != NULL && a->Started && a->Dxgk.DxgkCbQueueDpc != NULL) {
            a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
        }
        return TRUE;
    }
    return dispHandled;
}

static VOID TgDpcRoutine(const PVOID Ctx)
{
    A740_ADAPTER *a = (A740_ADAPTER *)Ctx;
    HwDpc();
    if (a != NULL && a->Started) {
        a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
    }
}

static NTSTATUS TgSetPowerState(const PVOID Ctx, ULONG Uid, DEVICE_POWER_STATE Ps, POWER_ACTION Action)
{
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Action);
    return DispSetPowerState(Uid, Ps);
}

static VOID TgResetDevice(const PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Ctx);
    DispCursorReset();
}

static VOID TgUnload(VOID)
{
    LogPrint("DriverUnload\n");
    HwBindInterruptLock(NULL);
    DispStop();
    EngStop();
    HwHaltForCleanup();
    MsmCleanup();
    TgContigPoolCleanup();
    HwStop();
    KeFlushQueuedDpcs();
    LogClose();
}

static NTSTATUS TgQueryInterface(const PVOID Ctx, PQUERY_INTERFACE Qi)
{
    return DispQueryInterface(Ctx, Qi);
}

/* Dynamically compute UMA shared GPU CommitLimit = 56% of actual Windows usable physical RAM
 * (3968 MiB on 8 GB sheng, matching KMD MsmMaxBoBytes 58% ceiling minus 128 MiB DWM reserve). */
static SIZE_T ComputeSharedGpuCommitLimit(VOID)
{
    static SIZE_T s_CachedLimit = 0;
    if (s_CachedLimit != 0) {
        return s_CachedLimit;
    }
    ULONGLONG totalBytes = 0;
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (ranges != NULL) {
        for (ULONG i = 0; ranges[i].BaseAddress.QuadPart != 0 || ranges[i].NumberOfBytes.QuadPart != 0; i++) {
            totalBytes += (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        }
        ExFreePool(ranges);
    }
    ULONGLONG limitBytes = ((totalBytes * 56ULL) / 100ULL) & ~((64ULL * 1024ULL * 1024ULL) - 1ULL);
    if (limitBytes < (1536ULL * 1024ULL * 1024ULL)) {
        limitBytes = 1536ULL * 1024ULL * 1024ULL;
    }
    if (limitBytes > (16ULL * 1024ULL * 1024ULL * 1024ULL)) {
        limitBytes = 16ULL * 1024ULL * 1024ULL * 1024ULL;
    }
    s_CachedLimit = (SIZE_T)limitBytes;
    LogPrint("QueryAdapterInfo: usableRam=%llu MiB -> GPU CommitLimit=%llu MiB\n",
             totalBytes / (1024ULL * 1024ULL), limitBytes / (1024ULL * 1024ULL));
    return s_CachedLimit;
}

static NTSTATUS QueryAdapterInfoInner(const A740_ADAPTER *A, const DXGKARG_QUERYADAPTERINFO *Q)
{
    switch (Q->Type) {
    case DXGKQAITYPE_DRIVERCAPS: {
        DXGK_DRIVERCAPS *c = (DXGK_DRIVERCAPS *)Q->pOutputData;
        if ((SIZE_T)Q->OutputDataSize < FIELD_OFFSET(DXGK_DRIVERCAPS, SupportSmoothRotation)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(c, Q->OutputDataSize);
        c->WDDMVersion = DXGKDDI_WDDMv2_7;
        c->HighestAcceptableAddress.QuadPart = A740_SMMU_PA_LIMIT;
        c->MaxAllocationListSlotId = 16;
        if (DispCursorSupported()) {
            c->MaxPointerWidth = c->MaxPointerHeight = A740_CURSOR_SIZE;
            c->PointerCaps.Color = 1;
        }
        c->SchedulingCaps.MultiEngineAware = 1;
        c->SchedulingCaps.PreemptionAware = 1;
        c->SchedulingCaps.NoDmaPatching = 1; /* Required by WDDM 2.x D3D12Core pre-OpenAdapter12 gate; proven stable with DWM/D3D11 */
        c->SchedulingCaps.CancelCommandAware = 1;
        c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_PRIMITIVE_BOUNDARY;
        c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        c->SupportNonVGA = TRUE;
        c->SupportSmoothRotation = TRUE;
        c->SupportPerEngineTDR = FALSE;
        c->SupportDirectFlip = TRUE;
        c->SupportMultiPlaneOverlay = TRUE;
        c->SupportMultiPlaneOverlayImmediateFlip = FALSE; /* DPU9 Video-Mode DSI CTL_FLUSH latches strictly on VBlank; FALSE prevents early front-buffer release */
        c->MaxOverlayPlanes = DPU9_MPO_MAX_PLANES;
        c->GpuEngineTopology.NbAsymetricProcessingNodes = A740_NUM_NODES;
        c->GammaRampCaps.Gamma_Rgb256x3x16 = 1;
        c->FlipCaps.FlipOnVSyncMmIo = 1;
        c->FlipCaps.FlipImmediateMmIo = 1;
        c->FlipCaps.FlipIndependent = 1;
        c->MaxQueuedFlipOnVSync = 1;
        c->MaxQueuedMultiPlaneOverlayFlipVSync = 1;
        c->MemoryManagementCaps.DedicatedPagingEngine = 0; /* MUST be 0 on WDDM 2.0+ or dxgkrnl rejects user CreateContextVirtual on Copy/Paging node! */
        c->MemoryManagementCaps.SectionBackedPrimary = 1;
        c->MemoryManagementCaps.CrossAdapterResource = 0;
        c->MemoryManagementCaps.VirtualAddressingSupported = 1;
        c->MemoryManagementCaps.GpuMmuSupported = 1;
        c->MemoryManagementCaps.IoMmuSupported = 0; /* SM8550 ACPI does not expose Windows HAL IOMMU for KGSL SMMU CB0 */
        c->MemoryManagementCaps.ParavirtualizationSupported = 1; /* WSL2 / GPU-PV ready */
        c->MemoryManagementCaps.PagingNode = A740_NODE_PAGING;
        c->PresentationCaps.NoScreenToScreenBlt = 1;
        c->PresentationCaps.NoOverlapScreenBlt = 1;
        c->PresentationCaps.AlignmentShift = 2;
        c->PresentationCaps.MaxTextureWidthShift = 2;
        c->PresentationCaps.MaxTextureHeightShift = 2;
        if ((SIZE_T)Q->OutputDataSize >= FIELD_OFFSET(DXGK_DRIVERCAPS, SupportSurpriseRemoval) + sizeof(c->SupportSurpriseRemoval)) {
            c->HybridIntegrated = FALSE;
            c->InternalGpuVirtualAddressRangeStart = 0;
            c->InternalGpuVirtualAddressRangeEnd = 0;
        }
        if ((SIZE_T)Q->OutputDataSize >= FIELD_OFFSET(DXGK_DRIVERCAPS, MiscCaps) + sizeof(c->MiscCaps)) {
            c->MiscCaps.IndependentVidPnVSyncControl = 1u;
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYSEGMENT3: {
        DXGK_QUERYSEGMENTOUT3 *s = (DXGK_QUERYSEGMENTOUT3 *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*s)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (s->pSegmentDescriptor == NULL) {
            s->NbSegment = 1;
        } else {
            DXGK_SEGMENTDESCRIPTOR3 *d = s->pSegmentDescriptor;
            RtlZeroMemory(&d[0], sizeof(d[0]));
            s->PagingBufferPrivateDataSize = 16 * sizeof(A740_CMD);
            s->PagingBufferSegmentId = 1;
            s->PagingBufferSize = 16 * PAGE_SIZE;
            d[0].BaseAddress.QuadPart = A740_APERTURE_BASE;
            d[0].Size = A740_APERTURE_SIZE;
            d[0].CommitLimit = ComputeSharedGpuCommitLimit();
            d[0].Flags.Aperture = TRUE;
            d[0].Flags.CacheCoherent = TRUE;
            d[0].Flags.DirectFlip = TRUE;
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYSEGMENT4: {
        DXGK_QUERYSEGMENTOUT4 *s = (DXGK_QUERYSEGMENTOUT4 *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*s)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        const UINT count = (A && A->VramReservationBase) ? 2u : 1u;
        /* First query sets the count only, per DXGK_QUERYSEGMENTOUT4. */
        if (!s->NbSegment) {
            s->NbSegment = count;
            return STATUS_SUCCESS;
        }
        if (s->NbSegment != count || !s->pSegmentDescriptor ||
            s->SegmentDescriptorStride < sizeof(DXGK_SEGMENTDESCRIPTOR4) ||
            s->SegmentDescriptorStride % __alignof(DXGK_SEGMENTDESCRIPTOR4) ||
            s->SegmentDescriptorStride > (MAXULONG_PTR - (ULONG_PTR)s->pSegmentDescriptor) / count) {
            return STATUS_INVALID_PARAMETER;
        }
        s->PagingBufferSegmentId = 0;
        s->PagingBufferSize = 16 * PAGE_SIZE;
        s->PagingBufferPrivateDataSize = 16 * sizeof(A740_CMD);
        if (s->pSegmentDescriptor != NULL) {
            DXGK_SEGMENTDESCRIPTOR4 *d = (DXGK_SEGMENTDESCRIPTOR4 *)s->pSegmentDescriptor;
            RtlZeroMemory(&d[0], sizeof(d[0]));
            d[0].BaseAddress.QuadPart = A740_APERTURE_BASE;
            d[0].Size = A740_APERTURE_SIZE;
            d[0].CommitLimit = ComputeSharedGpuCommitLimit();
            d[0].Flags.Aperture = TRUE;
            d[0].Flags.CacheCoherent = TRUE;
            d[0].Flags.DirectFlip = TRUE;
            if (count == 2u) {
                /* Firmware-owned DDR is exposed for adapter-memory reporting only.
                 * Allocation/eviction masks stay on segment 1. A zero commit limit
                 * makes this second descriptor display-only, with no CPU mapping,
                 * paging buffers, page tables or scanout ownership. */
                DXGK_SEGMENTDESCRIPTOR4 *local = (DXGK_SEGMENTDESCRIPTOR4 *)(
                    s->pSegmentDescriptor + s->SegmentDescriptorStride);
                RtlZeroMemory(local, sizeof(*local));
                local->BaseAddress.QuadPart = A->VramReservationBase;
                local->Size = A740_VRAM_SIZE;
                local->CommitLimit = 0;
            }
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_PHYSICALADAPTERCAPS: {
        DXGK_PHYSICALADAPTERCAPS *p = (DXGK_PHYSICALADAPTERCAPS *)Q->pOutputData;
        SIZE_T need = FIELD_OFFSET(DXGK_PHYSICALADAPTERCAPS, Flags) + sizeof(p->Flags);
        if (Q->OutputDataSize < need) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        HANDLE inHandle = p->DxgkPhysicalAdapterHandle;
        LogPrint("QueryAdapterInfo PHYSICALADAPTERCAPS inHandle=%p size=%u need=%u\n",
                 inHandle, Q->OutputDataSize, (ULONG)need);
        RtlZeroMemory(p, Q->OutputDataSize);
        p->DxgkPhysicalAdapterHandle = (inHandle != NULL) ? inHandle : (A != NULL ? A->Dxgk.DeviceHandle : NULL);
        p->NumExecutionNodes = A740_NUM_NODES;
        p->PagingNodeIndex = A740_NODE_PAGING;
        p->Flags.Value = 0;
        p->Flags.GpuMmuSupported = 1;
        /* VirtualCopyEngineSupported=0 and VPRPagingContextRequired=0: keep VPRPagingNode=0, VirtualCopyNodeIndex=0 */
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUMMUCAPS: {
        DXGK_GPUMMUCAPS *g = (DXGK_GPUMMUCAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*g)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(g, Q->OutputDataSize);
        g->ReadOnlyMemorySupported = 1;
        g->NoExecuteMemorySupported = 1;
        g->ZeroInPteSupported = 1;
        g->CacheCoherentMemorySupported = 1;
        g->ExplicitPageTableInvalidation = 1;
        g->InvalidTlbEntriesNotCached = 1;
        g->PageTableUpdateMode = DXGK_PAGETABLEUPDATE_CPU_VIRTUAL;
        g->VirtualAddressBitCount = A740_VA_BITS;
        g->LeafPageTableSizeFor64KPagesInBytes = 0;
        g->PageTableLevelCount = A740_PT_LEVELS;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_PAGETABLELEVELDESC: {
        const DXGK_QUERYPAGETABLELEVELDESCIN *in = (const DXGK_QUERYPAGETABLELEVELDESCIN *)Q->pInputData;
        DXGK_PAGE_TABLE_LEVEL_DESC *d = (DXGK_PAGE_TABLE_LEVEL_DESC *)Q->pOutputData;
        if (in == NULL || Q->InputDataSize < sizeof(*in) || in->LevelIndex >= 3u) {
            return STATUS_INVALID_PARAMETER;
        }
        if (Q->OutputDataSize < sizeof(*d)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(d, Q->OutputDataSize);
        d->PageTableIndexBitCount = 9;
        d->PageTableSegmentId = 0;
        d->PagingProcessPageTableSegmentId = 0;
        d->PageTableSizeInBytes = PAGE_SIZE;
        d->PageTableAlignmentInBytes = PAGE_SIZE;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_QUERYCOLORIMETRYOVERRIDES:
        if (Q->OutputDataSize < sizeof(DXGK_COLORIMETRY)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(Q->pOutputData, Q->OutputDataSize);
        return STATUS_SUCCESS;
    case DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION: {
        DXGK_DISPLAY_DRIVERCAPS_EXTENSION *ext = (DXGK_DISPLAY_DRIVERCAPS_EXTENSION *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*ext)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(ext, Q->OutputDataSize);
        ext->HdrARGB10ScanoutSupport = 1u;
        ext->Hdr10MetadataSupport = 1u;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_NODEPERFDATA: {
        DXGK_NODE_PERFDATA *np = (DXGK_NODE_PERFDATA *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*np)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(np, Q->OutputDataSize);
        np->Frequency = HwCurrentFreqHz();
        np->MaxFrequency = A740_MAX_FREQ_HZ;
        np->MaxFrequencyOC = A740_MAX_FREQ_HZ;
        np->Voltage = (HwCurrentFState() == 0u) ? 850u : (HwCurrentFState() == 1u ? 720u : 600u);
        np->VoltageMax = 950u;
        np->VoltageMaxOC = 950u;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_ADAPTERPERFDATA: {
        DXGK_ADAPTER_PERFDATA *ap = (DXGK_ADAPTER_PERFDATA *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*ap)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(ap, Q->OutputDataSize);
        ap->MemoryFrequency = (A && A->VramReservationBase) ? A740_DDR_REPORTED_HZ : 3200000000ULL;
        ap->MaxMemoryFrequency = (A && A->VramReservationBase) ? A740_DDR_MAX_HZ : 3200000000ULL;
        ap->Power = (HwCurrentFState() == 0u) ? 3500u : (HwCurrentFState() == 1u ? 800u : 150u);

        ULONG temp = HwReadTsens();
        if (temp > 0 && temp < 1500) {
            ap->Temperature = temp; /* 0.1C deci-Celsius */
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_ADAPTERPERFDATA_CAPS: {
        DXGK_ADAPTER_PERFDATACAPS *pc = (DXGK_ADAPTER_PERFDATACAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*pc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(pc, Q->OutputDataSize);
        pc->MaxMemoryBandwidth = (A && A->VramReservationBase) ? A740_DDR_PEAK_BYTES_PER_SEC : 51200000000ULL;
        pc->TemperatureMax = 1150u;              /* 115.0 C in deci-Celsius */
        pc->TemperatureWarning = 950u;           /* 95.0 C in deci-Celsius */
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUVERSION: {
        DXGK_GPUVERSION *gv = (DXGK_GPUVERSION *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*gv)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(gv, Q->OutputDataSize);
        RtlStringCbCopyW(gv->BiosVersion, sizeof(gv->BiosVersion), L"A740.4001.0018");
        RtlStringCbCopyW(gv->GpuArchitecture, sizeof(gv->GpuArchitecture), L"Adreno 740");
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_DEVICE_TYPE_CAPS: {
        DXGK_DEVICE_TYPE_CAPS *dt = (DXGK_DEVICE_TYPE_CAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*dt)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(dt, Q->OutputDataSize);
        dt->Discrete = 0u;
        dt->Detachable = 0u;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_WDDMDEVICECAPS: {
        DXGK_WDDMDEVICECAPS *wdc = (DXGK_WDDMDEVICECAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*wdc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(wdc, Q->OutputDataSize);
        wdc->WDDMVersion = DXGKDDI_WDDMv2_7;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_GPUPCAPS: {
        DXGK_GPUPCAPS *gp = (DXGK_GPUPCAPS *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*gp)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(gp, Q->OutputDataSize);
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_SCANOUT_CAPS: {
        DXGK_QUERY_SCANOUT_CAPS_OUT *sc = (DXGK_QUERY_SCANOUT_CAPS_OUT *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*sc)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(sc, Q->OutputDataSize);
        return STATUS_SUCCESS;
    }
    case 6: /* DXGKQAITYPE_NUMPOWERCOMPONENTS */
        if (Q->OutputDataSize < sizeof(UINT)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *(UINT *)Q->pOutputData = 2u; /* Component 0 = 3D Engine (GMU IFPC F0/F1/F2), Component 1 = GPU_TSENS */
        return STATUS_SUCCESS;
    case 7: { /* DXGKQAITYPE_POWERCOMPONENTINFO */
        UINT compIdx = 0u;
        DXGK_POWER_RUNTIME_COMPONENT *pc = (DXGK_POWER_RUNTIME_COMPONENT *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(DXGK_POWER_RUNTIME_COMPONENT)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (Q->pInputData != NULL && Q->InputDataSize >= sizeof(UINT)) {
            compIdx = *(const UINT *)Q->pInputData;
        }
        if (compIdx >= 2u) {
            return STATUS_INVALID_PARAMETER;
        }
        RtlZeroMemory(pc, sizeof(*pc));
        if (compIdx == 0u) {
            /* Adreno 740 3D Engine with GMU IFPC millisecond power collapse (F0/F1/F2) */
            pc->StateCount = 3u;
            pc->States[0].TransitionLatency = 0ULL;
            pc->States[0].ResidencyRequirement = 0ULL;
            pc->States[0].NominalPower = 4500000u;     /* F0: 680 MHz active (4.5 W) */
            pc->States[1].TransitionLatency = 1000ULL;  /* 100 us */
            pc->States[1].ResidencyRequirement = 10000ULL; /* 1 ms IFPC idle */
            pc->States[1].NominalPower = 800000u;      /* F1: 401 MHz + IFPC */
            pc->States[2].TransitionLatency = 10000ULL; /* 1 ms */
            pc->States[2].ResidencyRequirement = 100000ULL; /* 10 ms GX collapse */
            pc->States[2].NominalPower = 150000u;      /* F2: 124.8 MHz idle */
            pc->ComponentMapping.ComponentType = DXGK_POWER_COMPONENT_ENGINE;
            pc->ComponentMapping.EngineDesc.NodeIndex = 0u;
            pc->Flags.Value = 0u;
            RtlStringCbCopyA((LPSTR)pc->ComponentName, sizeof(pc->ComponentName), "ADRENO740_3D_IFPC");
        } else {
            pc->StateCount = 1u;
            pc->States[0].TransitionLatency = 0ULL;
            pc->States[0].ResidencyRequirement = 0ULL;
            pc->States[0].NominalPower = 50000u;
            pc->ComponentMapping.ComponentType = DXGK_POWER_COMPONENT_OTHER;
            pc->Flags.Value = 0u;
            pc->Flags.ActiveInD3 = 1u;
            RtlStringCbCopyA((LPSTR)pc->ComponentName, sizeof(pc->ComponentName), "GPU_TSENS");
        }
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_HISTORYBUFFERPRECISION: {
        DXGKARG_HISTORYBUFFERPRECISION *h = (DXGKARG_HISTORYBUFFERPRECISION *)Q->pOutputData;
        if (Q->OutputDataSize < sizeof(*h)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        h->PrecisionBits = 64;
        return STATUS_SUCCESS;
    }
    case DXGKQAITYPE_UMDRIVERPRIVATE:
        if (Q->OutputDataSize < sizeof(ULONG)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *(PULONG)Q->pOutputData = TOPAZGPU_ESC_MAGIC;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS APIENTRY TgQueryAdapterInfo(const HANDLE hAdapter, const DXGKARG_QUERYADAPTERINFO *Q)
{
    NTSTATUS st;
    static ULONG qaLog = 0;

    st = QueryAdapterInfoInner((const A740_ADAPTER *)hAdapter, Q);
    if ((Q->Type != 24u && Q->Type != 25u) || ++qaLog <= 40u) {
        LogPrint("QueryAdapterInfo type=%u in=%u out=%u -> %08x\n", Q->Type, Q->InputDataSize, Q->OutputDataSize, st);
    }
    return st;
}

static NTSTATUS APIENTRY TgEscape(const HANDLE hAdapter, const DXGKARG_ESCAPE *E)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (E == NULL || E->PrivateDriverDataSize < sizeof(struct topazgpu_escape) || E->pPrivateDriverData == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    return MsmEscape((struct topazgpu_escape *)E->pPrivateDriverData, E->hDevice);
}

static BOOLEAN WstrEndsWithI(const WCHAR *Buf, USHORT Chars, const WCHAR *Suffix)
{
    USHORT sufLen = 0u;
    while (Suffix[sufLen] != L'\0') {
        sufLen++;
    }
    if (Chars < sufLen) {
        return FALSE;
    }
    const WCHAR *tail = Buf + (Chars - sufLen);
    for (USHORT i = 0u; i < sufLen; i++) {
        WCHAR a = tail[i];
        WCHAR b = Suffix[i];
        if (a >= L'A' && a <= L'Z') a = (WCHAR)(a + (L'a' - L'A'));
        if (b >= L'A' && b <= L'Z') b = (WCHAR)(b + (L'a' - L'A'));
        if (a != b) {
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN DetectCriticalProcess(VOID)
{
    PUNICODE_STRING img = NULL;
    BOOLEAN crit = FALSE;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    if (NT_SUCCESS(SeLocateProcessImageName(PsGetCurrentProcess(), &img)) && img != NULL) {
        if (img->Buffer != NULL && img->Length >= sizeof(WCHAR)) {
            USHORT chars = (USHORT)(img->Length / sizeof(WCHAR));
            if (WstrEndsWithI(img->Buffer, chars, L"\\dwm.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\csrss.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\winlogon.exe") ||
                WstrEndsWithI(img->Buffer, chars, L"\\logonui.exe")) {
                crit = TRUE;
            }
        }
        ExFreePool(img);
    }
    return crit;
}

static NTSTATUS APIENTRY TgCreateDevice(const HANDLE hAdapter, DXGKARG_CREATEDEVICE *A)
{
    A740_DEVICE *d = (A740_DEVICE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), A740_POOL_TAG);

    if (d == NULL) {
        return STATUS_NO_MEMORY;
    }
    d->Adapter = (A740_ADAPTER *)hAdapter;
    d->Process = (A740_PROCESS *)A->hKmdProcess;
    InitializeListHead(&d->OwnedBos);
    d->Pasid = A->Pasid;
    d->hRtDevice = A->hDevice;
    d->CtxRestoreDone = FALSE;
    if (d->Process != NULL && !d->Process->IsCritical && DetectCriticalProcess()) {
        d->Process->IsCritical = TRUE;
    }
    A->hDevice = d;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyDevice(const HANDLE hDevice)
{
    A740_DEVICE *dev = (A740_DEVICE *)hDevice;
    MsmReleaseOwner(hDevice);
    if (dev != NULL) {
        A740_AS *as = (A740_AS *)InterlockedExchangePointer((PVOID volatile *)&dev->MsmAs, NULL);
        if (as != NULL) {
            HwAsRelease(as);
        }
        ExFreePoolWithTag(dev, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCreateContext(const HANDLE hDevice, DXGKARG_CREATECONTEXT *A)
{
    static ULONG ctxLog = 0;
    A740_DEVICE *dev = (A740_DEVICE *)hDevice;
    A740_CONTEXT *c = (A740_CONTEXT *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*c), A740_POOL_TAG);

    if (c == NULL) {
        return STATUS_NO_MEMORY;
    }
    c->Device = dev;
    c->Process = (dev != NULL) ? dev->Process : NULL;
    c->NodeOrdinal = A->NodeOrdinal;
    c->OwnerPid = (ULONG)(ULONG_PTR)PsGetCurrentProcessId();
    c->VirtualAddressing = (BOOLEAN)(A->Flags.VirtualAddressing != 0u);
    A->hContext = c;
    RtlZeroMemory(&A->ContextInfo, sizeof(A->ContextInfo));
    if (A->Flags.VirtualAddressing) {
        /* Full GpuMmu virtual addressing context (supported on BOTH Node 0 3D and Node 1 Copy) */
        A->ContextInfo.DmaBufferSize = 0u;
        A->ContextInfo.DmaBufferPrivateDataSize = 4 * sizeof(A740_CMD);
        A->ContextInfo.DmaBufferSegmentSet = 0u;
        A->ContextInfo.AllocationListSize = 0u;
        A->ContextInfo.PatchLocationListSize = 0u;
        A->ContextInfo.Caps.NoPatchingRequired = 1u;
        A->ContextInfo.Caps.DriverManagesResidency = 1u;
        A->ContextInfo.PagingCompanionNodeId = A740_NODE_PAGING;
    } else {
        /* Physical/GDI/System/legacy CreateContextCb DMA context (DWM + D3D11 + DX12 compat) */
        A->ContextInfo.DmaBufferSize = 16 * PAGE_SIZE;
        A->ContextInfo.DmaBufferPrivateDataSize = 4 * sizeof(A740_CMD);
        A->ContextInfo.DmaBufferSegmentSet = 0u;
        A->ContextInfo.AllocationListSize = 64u;
        A->ContextInfo.PatchLocationListSize = 64u;
        A->ContextInfo.PagingCompanionNodeId = A740_NODE_PAGING;
    }
    if (++ctxLog <= 48u || A->Flags.VirtualAddressing) {
        LogPrint("CreateContext: node=%u aff=0x%x flags=0x%x va=%u noPatch=%u proc=%p asid=%u\n",
                 A->NodeOrdinal, A->EngineAffinity, A->Flags.Value,
                 A->Flags.VirtualAddressing, A->ContextInfo.Caps.NoPatchingRequired,
                 c->Process, c->Process ? (ULONG)c->Process->Asid : 0u);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyContext(const HANDLE hContext)
{
    if (hContext != NULL) {
        ExFreePoolWithTag(hContext, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

/* Aperture page table ("GART") serialized by g_GartLock */
static VOID GartMap(SIZE_T OffsetInPages, PMDL Mdl, ULONG MdlOffset, SIZE_T Pages)
{
    PPFN_NUMBER pfn;
    SIZE_T i;

    if (!g_GartLockInit || Mdl == NULL || OffsetInPages > GART_PAGES || Pages > GART_PAGES - OffsetInPages) {
        return;
    }
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart == NULL) {
        g_Gart = (PPFN_NUMBER)ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                              (SIZE_T)GART_PAGES * sizeof(PFN_NUMBER),
                                              A740_POOL_TAG);
    }
    if (g_Gart != NULL) {
        pfn = MmGetMdlPfnArray(Mdl);
        for (i = 0; i < Pages; i++) {
            g_Gart[OffsetInPages + i] = pfn[MdlOffset + i];
        }
    }
    KeReleaseMutex(&g_GartLock, FALSE);
}

static VOID GartUnmap(SIZE_T OffsetInPages, SIZE_T Pages)
{
    if (!g_GartLockInit || OffsetInPages > GART_PAGES || Pages > GART_PAGES - OffsetInPages) {
        return;
    }
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart != NULL) {
        RtlZeroMemory(&g_Gart[OffsetInPages], Pages * sizeof(PFN_NUMBER));
    }
    KeReleaseMutex(&g_GartLock, FALSE);
}

PVOID GartMapVa(ULONGLONG Addr, SIZE_T Bytes, PMDL *Mdl)
{
    SIZE_T first, pages, i;
    PMDL m;
    PPFN_NUMBER pfn;
    PVOID va;
    BOOLEAN ok = TRUE;

    *Mdl = NULL;
    if (!g_GartLockInit || Addr < A740_APERTURE_BASE || (Addr & (PAGE_SIZE - 1)) != 0 ||
        Bytes == 0 || Bytes > A740_APERTURE_SIZE) {
        return NULL;
    }
    first = (SIZE_T)((Addr - A740_APERTURE_BASE) / PAGE_SIZE);
    pages = ROUND_TO_PAGES(Bytes) / PAGE_SIZE;
    if (first > GART_PAGES || pages > GART_PAGES - first) {
        return NULL;
    }
    m = (PMDL)ExAllocatePool2(POOL_FLAG_NON_PAGED, MmSizeOfMdl(NULL, pages * PAGE_SIZE), A740_POOL_TAG);
    if (m == NULL) {
        return NULL;
    }
    MmInitializeMdl(m, NULL, pages * PAGE_SIZE);
    pfn = MmGetMdlPfnArray(m);
    KeWaitForSingleObject(&g_GartLock, Executive, KernelMode, FALSE, NULL);
    if (g_Gart == NULL) {
        ok = FALSE;
    } else {
        for (i = 0; i < pages; i++) {
            pfn[i] = g_Gart[first + i];
            if (pfn[i] == 0) {
                ok = FALSE;
                break;
            }
        }
    }
    KeReleaseMutex(&g_GartLock, FALSE);
    if (!ok) {
        ExFreePoolWithTag(m, A740_POOL_TAG);
        return NULL;
    }
    m->MdlFlags |= MDL_PAGES_LOCKED;
    va = MmMapLockedPagesSpecifyCache(m, KernelMode, MmCached, NULL, FALSE,
                                      NormalPagePriority | MdlMappingNoExecute);
    if (va == NULL) {
        ExFreePoolWithTag(m, A740_POOL_TAG);
        return NULL;
    }
    *Mdl = m;
    return va;
}

VOID GartUnmapVa(PVOID Va, PMDL Mdl)
{
    if (Va != NULL && Mdl != NULL) {
        MmUnmapLockedPages(Va, Mdl);
        ExFreePoolWithTag(Mdl, A740_POOL_TAG);
    }
}

PUCHAR AllocPixels(A740_ALLOCATION *Al)
{
    if (Al == NULL) {
        return NULL;
    }
    if (Al->Bo != NULL) {
        PVOID kva;
        if ((ULONGLONG)Al->Desc.bo_offset >= (ULONGLONG)Al->Bo->Size) {
            return NULL;
        }
        kva = MsmBoMapKernelVa(Al->Bo);
        return kva != NULL ? (PUCHAR)kva + Al->Desc.bo_offset : NULL;
    }
    if (Al->ApVa != NULL) {
        return (PUCHAR)Al->ApVa;
    }
    return (PUCHAR)Al->PtVa;
}

static VOID AllocUnmapPt(A740_ALLOCATION *Al)
{
    if (Al == NULL || (Al->PtVa == NULL && Al->PtMdl == NULL)) {
        return;
    }
    DispScanoutLock();
    if (Al->PtVa != NULL && Al->PtMdl != NULL) {
        MmUnmapLockedPages(Al->PtVa, Al->PtMdl);
        Al->PtVa = NULL;
    }
    if (Al->PtMdl != NULL) {
        IoFreeMdl(Al->PtMdl);
        Al->PtMdl = NULL;
    }
    Al->PtMappedPages = 0;
    DispScanoutUnlock();
}

static VOID AllocUnmapAperture(A740_ALLOCATION *Al)
{
    if (Al == NULL || Al->ApVa == NULL) {
        return;
    }
    DispScanoutLock();
    if (Al->ApVa != NULL) {
        MmUnmapLockedPages(Al->ApVa, Al->ApMdl);
        if (Al->ApPartial != NULL) {
            IoFreeMdl(Al->ApPartial);
        }
        Al->ApVa = NULL;
        Al->ApMdl = NULL;
        Al->ApPartial = NULL;
        Al->ApBytes = 0;
    }
    DispScanoutUnlock();
}

static VOID AllocMapAperture(A740_ALLOCATION *Al, PMDL Mdl, ULONG MdlOffset, SIZE_T Pages)
{
    PMDL m = Mdl;
    PVOID va;

    if (Al == NULL || Mdl == NULL || Al->Bo != NULL || Pages == 0u || Pages > (0x40000000ULL / PAGE_SIZE)) {
        return;
    }
    AllocUnmapAperture(Al);
    if (MdlOffset != 0u) {
        PUCHAR baseVa = (PUCHAR)MmGetMdlVirtualAddress(Mdl) + (SIZE_T)MdlOffset * PAGE_SIZE;
        m = IoAllocateMdl(baseVa, (ULONG)(Pages * PAGE_SIZE), FALSE, FALSE, NULL);
        if (m == NULL) {
            return;
        }
        IoBuildPartialMdl(Mdl, m, baseVa, (ULONG)(Pages * PAGE_SIZE));
        Al->ApPartial = m;
    }
    va = MmMapLockedPagesSpecifyCache(m, KernelMode, MmCached, NULL, FALSE,
                                      NormalPagePriority | MdlMappingNoExecute);
    if (va == NULL) {
        if (Al->ApPartial != NULL) {
            IoFreeMdl(Al->ApPartial);
            Al->ApPartial = NULL;
        }
        return;
    }
    Al->ApMdl = m;
    Al->ApVa = va;
    Al->ApBytes = Pages * PAGE_SIZE;
}

VOID AllocRelease(A740_ALLOCATION *Al)
{
    if (Al == NULL || InterlockedDecrement(&Al->Refs) != 0) {
        return;
    }
    if (Al->OnVidMmProcList && Al->VidMmOwnerProcess != NULL) {
        A740_PROCESS *ownerProc = (A740_PROCESS *)InterlockedExchangePointer(
            (PVOID volatile *)&Al->VidMmOwnerProcess, NULL);
        if (ownerProc != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&ownerProc->VmLock, &oldIrql);
            if (Al->OnVidMmProcList) {
                RemoveEntryList(&Al->VidMmProcLink);
                Al->OnVidMmProcList = FALSE;
            }
            KeReleaseSpinLock(&ownerProc->VmLock, oldIrql);
        }
    }
    if (Al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && Al->Bo != NULL && Al->Bo->VidMmBacked) {
        /* Only the genuine VidMm backing allocation may detach dxgmms2 pages; never let
         * a TOPAZGPU_ALLOC_UMD shared/present wrapper rip backing out from under a live BO! */
        MsmBoVidMmUpdatePages(Al, NULL, TRUE);
    }
    AllocUnmapAperture(Al);
    AllocUnmapPt(Al);
    if (Al->Bo != NULL) {
        MsmBoRelease(Al->Bo);
    }
    ExFreePoolWithTag(Al, A740_POOL_TAG);
}

static const struct topazgpu_alloc *FindAllocDesc(const VOID *Priv, UINT Size)
{
    const struct topazgpu_alloc *d = (const struct topazgpu_alloc *)Priv;
    return (d != NULL && Size >= sizeof(*d) && d->magic == TOPAZGPU_ALLOC_MAGIC) ? d : NULL;
}

static NTSTATUS APIENTRY TgCreateAllocation(const HANDLE hAdapter, DXGKARG_CREATEALLOCATION *A)
{
    ULONG i;
    static ULONG logCount = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    for (i = 0; i < A->NumAllocations; i++) {
        DXGK_ALLOCATIONINFO *ai = &A->pAllocationInfo[i];
        const struct topazgpu_alloc *d = FindAllocDesc(ai->pPrivateDriverData, ai->PrivateDriverDataSize);
        A740_ALLOCATION *al;

        if (d == NULL) {
            d = FindAllocDesc(A->pPrivateDriverData, A->PrivateDriverDataSize);
        }
        al = (A740_ALLOCATION *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*al), A740_POOL_TAG);
        if (al == NULL) {
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                A->pAllocationInfo[j].hAllocation = NULL;
            }
            return STATUS_NO_MEMORY;
        }
        al->Refs = 1;
        if (d != NULL) {
            al->Desc = *d;
        } else {
            al->Desc.magic = TOPAZGPU_ALLOC_MAGIC;
            al->Desc.size = PAGE_SIZE;
        }
        if (al->Desc.size == 0) {
            ULONGLONG prod = (ULONGLONG)al->Desc.pitch * (ULONGLONG)al->Desc.height;
            if (prod > 0x20000000ULL) {
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
            al->Desc.size = (ULONG)prod;
        }
        if (al->Desc.size > 0x20000000u) {
            ExFreePoolWithTag(al, A740_POOL_TAG);
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                A->pAllocationInfo[j].hAllocation = NULL;
            }
            return STATUS_INVALID_PARAMETER;
        }
        al->Size = ROUND_TO_PAGES(al->Desc.size != 0 ? al->Desc.size : PAGE_SIZE);

        /* GDI texture surfaces (window redirection) get a BO so DWM on the UMD can sample them.
         * Never fabricate a private BO for bo==0 standard PRIMARY allocations created by win32k/dxgkrnl:
         * dxgmms2 owns their backing pages, so a private zero-filled BO would scan out pure black. */
        if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && al->Desc.bo != 0) {
            al->Bo = MsmBoAcquireVidMmShell(al->Desc.bo, al->Size, al);
            if (al->Bo == NULL) {
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
        } else if (al->Desc.bo == 0 && al->Desc.kind == TOPAZGPU_ALLOC_GDI &&
            al->Desc.reserved[0] == D3DKMDT_GDISURFACE_TEXTURE &&
            d != NULL && ai->pPrivateDriverData != NULL &&
            ai->PrivateDriverDataSize >= sizeof(*d)) {
            al->Bo = MsmBoCreate(al->Size);
            if (al->Bo == NULL) {
                LogPrint("CreateAllocation: GDI texture MsmBoCreate(%llu) FAILED (%ux%u pitch=%u)\n",
                         (ULONGLONG)al->Size, al->Desc.width, al->Desc.height, al->Desc.pitch);
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_NO_MEMORY;
            }
            al->Desc.bo = al->Bo->Handle;
            al->Desc.bo_offset = 0;
            ((struct topazgpu_alloc *)ai->pPrivateDriverData)->bo = al->Desc.bo;
        } else if (al->Desc.bo != 0) {
            SIZE_T checkSize = al->Desc.size != 0 ? (SIZE_T)al->Desc.size : PAGE_SIZE;
            al->Bo = MsmBoAcquire(al->Desc.bo);
            /* 64-bit sum: bo_offset and size are 32-bit values from the (user-mode) allocation private
             * data; a 32-bit sum can wrap and let AllocPixels() point far outside the BO. */
            if (al->Bo == NULL ||
                (ULONGLONG)al->Bo->Size < (ULONGLONG)al->Desc.bo_offset + (ULONGLONG)checkSize) {
                if (al->Bo != NULL) {
                    MsmBoRelease(al->Bo);
                }
                ExFreePoolWithTag(al, A740_POOL_TAG);
                for (ULONG j = 0; j < i; j++) {
                    AllocRelease((A740_ALLOCATION *)A->pAllocationInfo[j].hAllocation);
                    A->pAllocationInfo[j].hAllocation = NULL;
                }
                return STATUS_INVALID_PARAMETER;
            }
        }
        ai->hAllocation = al;
        ai->Alignment = 0;
        ai->PitchAlignedSize = 0;
        ai->HintedBank.Value = 0;
        ai->MaximumRenamingListLength = 0;
        ai->AllocationPriority = D3DDDI_ALLOCATIONPRIORITY_NORMAL;
        ai->Flags.Value = 0;
        ai->Flags.CpuVisible = 1;
        if (al->Desc.kind == TOPAZGPU_ALLOC_SYSMEM) {
            /* Caller-provided ExistingSysMem (e.g. D3D12 CPU-visible texture pages wrapped via AllocateCb). */
            ai->Size = al->Size;
            ai->PreferredSegment.Value = 0;
            ai->SupportedReadSegmentSet = 0;
            ai->SupportedWriteSegmentSet = 0;
            ai->EvictionSegmentSet = 0;
            ai->Flags.ExistingSysMem = 1;
            ai->Flags.Cached = 1;
        } else if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO) {
            /* WDDM 2.7 VidMm-managed GPU BO: dxgmms2 owns demand-zero pageable system memory,
             * Task Manager per-process Shared GPU Memory accounting, and Evict/MakeResident paging. */
            ai->Size = al->Size;
            ai->PreferredSegment.Value = 0;
            ai->PreferredSegment.SegmentId0 = 1;
            ai->SupportedReadSegmentSet = 1;
            ai->SupportedWriteSegmentSet = 1;
            ai->EvictionSegmentSet = 1;
            ai->Flags.Cached = 1;
        } else {
            /* Avoid 2x RAM double-allocation in dxgmms2 for UMD-owned non-primary/non-present shared surfaces:
             * physical backing already lives in al->Bo (MsmBoCreate/GemNew) and AllocPixels/topaz_wddm
             * always access al->Bo directly, never dxgmms2's Aperture backing pages. Keep full al->Size
             * for PRIMARY, PRESENT (swapchain backbuffers), GDI, and bo==0 standard surfaces so
             * win32k/dxgkrnl BitBlt-present validation stays intact. */
            ai->Size = (al->Bo != NULL && al->Desc.kind == TOPAZGPU_ALLOC_UMD &&
                        (al->Desc.flags & (TOPAZGPU_ALLOC_F_PRIMARY | TOPAZGPU_ALLOC_F_PRESENT)) == 0)
                       ? PAGE_SIZE : al->Size;
            ai->PreferredSegment.Value = 0;
            ai->PreferredSegment.SegmentId0 = 1;
            ai->SupportedReadSegmentSet = 1;
            ai->SupportedWriteSegmentSet = 1;
            ai->EvictionSegmentSet = 1;
        }
        if (++logCount <= 30) {
            LogPrint("CreateAllocation %p: kind=%u %ux%u pitch=%u fmt=%u bo=%u sz=%u%s\n",
                     al, al->Desc.kind, al->Desc.width, al->Desc.height, al->Desc.pitch,
                     al->Desc.format, al->Desc.bo, (ULONG)al->Size,
                     (al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) ? " PRIMARY" : "");
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyAllocation(const HANDLE hAdapter, const DXGKARG_DESTROYALLOCATION *A)
{
    ULONG i;

    UNREFERENCED_PARAMETER(hAdapter);
    for (i = 0; i < A->NumAllocations; i++) {
        A740_ALLOCATION *al = (A740_ALLOCATION *)A->pAllocationList[i];
        DispAllocDestroyed(al);
        AllocRelease(al);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDescribeAllocation(const HANDLE hAdapter, DXGKARG_DESCRIBEALLOCATION *A)
{
    A740_ALLOCATION *al = (A740_ALLOCATION *)A->hAllocation;
    static ULONG descLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    A->Width = al->Desc.width;
    A->Height = al->Desc.height;
    A->Format = al->Desc.format != 0 ? (D3DDDIFORMAT)al->Desc.format : D3DDDIFMT_X8R8G8B8;
    A->MultisampleMethod.NumSamples = 0;
    A->MultisampleMethod.NumQualityLevels = 0;
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u &&
        al->Desc.reserved[2] != 0u && al->Desc.reserved[3] != 0u) {
        A->RefreshRate.Numerator = al->Desc.reserved[2];
        A->RefreshRate.Denominator = al->Desc.reserved[3];
    } else {
        UINT hz = DispGetSourceRefreshHz(al->Desc.vidpn);
        A->RefreshRate.Numerator = hz ? hz : 60u;
        A->RefreshRate.Denominator = 1u;
    }
    A->PrivateDriverFormatAttribute = 0;
    A->Rotation = D3DDDI_ROTATION_IDENTITY;
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u) {
        ULONG rot = (al->Desc.flags & TOPAZGPU_ALLOC_ROT_MASK) >> TOPAZGPU_ALLOC_ROT_SHIFT;
        if (rot >= 1u && rot <= 4u) {
            A->Rotation = (D3DDDI_ROTATION)rot;
        } else if (A->Flags.CheckDisplayMode) {
            A->Rotation = DispGetSourceRotation(al->Desc.vidpn);
        }
    }
    if ((al->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u &&
        (++descLog <= 20u || A->Rotation != D3DDDI_ROTATION_IDENTITY)) {
        LogPrint("DescribeAllocation src=%u %ux%u fmt=%u hz=%u/%u rot=%u kind=%u fl=0x%x\n",
                 al->Desc.vidpn, A->Width, A->Height, (ULONG)A->Format,
                 A->RefreshRate.Numerator, A->RefreshRate.Denominator,
                 (ULONG)A->Rotation, al->Desc.kind, A->Flags.Value);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetStandardAllocationDriverData(const HANDLE hAdapter,
                                                           DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA *A)
{
    struct topazgpu_alloc d;

    UNREFERENCED_PARAMETER(hAdapter);
    RtlZeroMemory(&d, sizeof(d));
    d.magic = TOPAZGPU_ALLOC_MAGIC;
    d.kind = A->StandardAllocationType;
    switch (A->StandardAllocationType) {
    case D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE:
        d.width = A->pCreateSharedPrimarySurfaceData->Width;
        d.height = A->pCreateSharedPrimarySurfaceData->Height;
        d.format = A->pCreateSharedPrimarySurfaceData->Format;
        d.vidpn = A->pCreateSharedPrimarySurfaceData->VidPnSourceId;
        d.flags = TOPAZGPU_ALLOC_F_PRIMARY;
        d.reserved[2] = A->pCreateSharedPrimarySurfaceData->RefreshRate.Numerator;
        d.reserved[3] = A->pCreateSharedPrimarySurfaceData->RefreshRate.Denominator;
        break;
    case D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE:
        d.width = A->pCreateShadowSurfaceData->Width;
        d.height = A->pCreateShadowSurfaceData->Height;
        d.format = A->pCreateShadowSurfaceData->Format;
        A->pCreateShadowSurfaceData->Pitch = d.width * 4;
        break;
    case D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE:
        d.width = A->pCreateStagingSurfaceData->Width;
        d.height = A->pCreateStagingSurfaceData->Height;
        d.format = D3DDDIFMT_X8R8G8B8;
        A->pCreateStagingSurfaceData->Pitch = d.width * 4;
        break;
    case D3DKMDT_STANDARDALLOCATION_GDISURFACE:
        d.width = A->pCreateGdiSurfaceData->Width;
        d.height = A->pCreateGdiSurfaceData->Height;
        d.format = A->pCreateGdiSurfaceData->Format;
        d.reserved[0] = A->pCreateGdiSurfaceData->Type;
        /* Adreno 740 / Turnip linear 2D textures require 256-byte row pitch alignment
         * (e.g. 3048x2032 -> pitch 12288, size 24,969,216 B; 1524x1016 -> pitch 6144).
         * Without alignment, DWM's OpenResource import of GDI redirection textures
         * (such as desktop wallpaper) fails with VK_ERROR_INVALID_EXTERNAL_HANDLE. */
        if (d.width <= 16384u &&
            (A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE ||
             A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE_CPUVISIBLE ||
             A->pCreateGdiSurfaceData->Type == D3DKMDT_GDISURFACE_TEXTURE_CROSSADAPTER)) {
            d.pitch = (d.width * 4u + 255u) & ~255u;
        } else {
            d.pitch = d.width * 4u;
        }
        A->pCreateGdiSurfaceData->Pitch = d.pitch;
        break;
    default:
        return STATUS_NOT_SUPPORTED;
    }
    if (d.width == 0u || d.height == 0u || d.width > 16384u || d.height > 16384u) {
        return STATUS_INVALID_PARAMETER;
    }
    if (d.pitch == 0u) {
        d.pitch = d.width * 4u;
    }
    {
        ULONGLONG sz64 = (ULONGLONG)d.pitch * (ULONGLONG)d.height;
        if (sz64 == 0ULL || sz64 > 0x20000000ULL) {
            return STATUS_INVALID_PARAMETER;
        }
        d.size = (unsigned)sz64;
    }
    if (A->pAllocationPrivateDriverData != NULL) {
        RtlCopyMemory(A->pAllocationPrivateDriverData, &d, sizeof(d));
    }
    A->AllocationPrivateDriverDataSize = sizeof(d);
    A->ResourcePrivateDriverDataSize = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgOpenAllocation(const HANDLE hDevice, const DXGKARG_OPENALLOCATION *A)
{
    ULONG i;
    A740_DEVICE *d = (A740_DEVICE *)hDevice;

    if (d == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    for (i = 0; i < A->NumAllocations; i++) {
        DXGKARGCB_GETHANDLEDATA g;
        A740_ALLOCATION *al = NULL;

        g.hObject = A->pOpenAllocation[i].hAllocation;
        g.Type = DXGK_HANDLE_ALLOCATION;
        g.Flags.Value = 0;
        /* WDDM 2.0+ forbids calling legacy DxgkCbGetHandleData (dxgkrnl logs
         * "WDDM2 driver calls WDDM1.x DDI!" and returns NULL, breaking all
         * TgPresent Blt src/dst handles). Use DxgkCbAcquireHandleData /
         * DxgkCbReleaseHandleData whenever available. */
        if (d->Adapter->Dxgk.DxgkCbAcquireHandleData != NULL &&
            d->Adapter->Dxgk.DxgkCbReleaseHandleData != NULL) {
            DXGKARG_RELEASE_HANDLE relHandle = NULL;
            al = (A740_ALLOCATION *)d->Adapter->Dxgk.DxgkCbAcquireHandleData(&g, &relHandle);
            if (al != NULL) {
                InterlockedIncrement(&al->Refs);
            }
            if (relHandle != NULL) {
                DXGKARGCB_RELEASEHANDLEDATA rel;
                rel.ReleaseHandle = relHandle;
                rel.Type = DXGK_HANDLE_ALLOCATION;
                d->Adapter->Dxgk.DxgkCbReleaseHandleData(rel);
            }
        } else {
            al = (A740_ALLOCATION *)d->Adapter->Dxgk.DxgkCbGetHandleData(&g);
            if (al != NULL) {
                InterlockedIncrement(&al->Refs);
            }
        }
        if (al == NULL) {
            for (ULONG j = 0; j < i; j++) {
                AllocRelease((A740_ALLOCATION *)A->pOpenAllocation[j].hDeviceSpecificAllocation);
                A->pOpenAllocation[j].hDeviceSpecificAllocation = NULL;
            }
            return STATUS_INVALID_HANDLE;
        }
        if (al->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && A->Flags.Create && al->Bo != NULL) {
            al->VidMmOwnerProcess = d->Process;
            if (d->Process != NULL && !al->OnVidMmProcList) {
                KIRQL oldIrql;
                KeAcquireSpinLock(&d->Process->VmLock, &oldIrql);
                if (!al->OnVidMmProcList) {
                    InsertTailList(&d->Process->VidMmAllocs, &al->VidMmProcLink);
                    al->OnVidMmProcList = TRUE;
                }
                KeReleaseSpinLock(&d->Process->VmLock, oldIrql);
            }
        }
        A->pOpenAllocation[i].hDeviceSpecificAllocation = al;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCloseAllocation(const HANDLE hDevice, const DXGKARG_CLOSEALLOCATION *A)
{
    ULONG i;

    UNREFERENCED_PARAMETER(hDevice);
    if (A != NULL && A->pOpenHandleList != NULL) {
        for (i = 0; i < A->NumAllocations; i++) {
            AllocRelease((A740_ALLOCATION *)A->pOpenHandleList[i]);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRender(const HANDLE hContext, DXGKARG_RENDER *A)
{
    A740_CONTEXT *ctx = (A740_CONTEXT *)hContext;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->pDmaBuffer == NULL || A->DmaSize < A->CommandLength) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    if (A->pCommand != NULL && A->CommandLength == 8u &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSize >= sizeof(A740_CMD)) {
        ULONG magic = 0u;
        __try {
            ProbeForRead((PVOID)A->pCommand, 8u, 4u);
            magic = ((const ULONG *)A->pCommand)[0];
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            magic = 0u;
        }
        if (magic == A740_TELEM_MAGIC) {
            A740_CMD *tc = (A740_CMD *)A->pDmaBufferPrivateData;
            RtlZeroMemory(tc, sizeof(*tc));
            tc->Op = A740_CMD_TELEM;
            tc->Color = (ctx != NULL && ctx->OwnerPid != 0u)
                ? ctx->OwnerPid : (ULONG)(ULONG_PTR)PsGetCurrentProcessId();
            tc->NumRects = (ctx != NULL && ctx->Process != NULL && ctx->Process->IsCritical) ? 1u : 0u;
            A->pDmaBufferPrivateData = tc + 1;
        }
    }
    A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + A->CommandLength;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPresent(const HANDLE hContext, DXGKARG_PRESENT *A)
{
    static ULONG presLog = 0;
    A740_CONTEXT *ctx = (A740_CONTEXT *)hContext;
    A740_CMD *c = (A740_CMD *)A->pDmaBufferPrivateData;
    const DXGK_ALLOCATIONLIST *src = A->pAllocationList ? &A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX] : NULL;
    const DXGK_ALLOCATIONLIST *dst = A->pAllocationList ? &A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX] : NULL;
    ULONG i;

    if (A->Flags.Flip || A->Flags.RedirectedFlip) {
        /* RedirectedFlip (client Flip-Model -> DWM composition):
         * Turnip/DXVK uses VM_BIND (MSM_SUBMIT_NO_IMPLICIT), so DWM's Ring 0 compositor
         * submit does not carry the client's BO in snapshot.bos[] and can preempt Ring 2
         * mid-frame before the client finishes drawing (e.g. missing top/bottom UI bars).
         * Wait on the source BO's in-flight producer GPU fence before releasing the buffer
         * to dxgkrnl/DWM; never block DWM's own direct Flip path. */
        if (A->Flags.RedirectedFlip && src != NULL && src->hDeviceSpecificAllocation != NULL) {
            A740_ALLOCATION *srcAl = (A740_ALLOCATION *)src->hDeviceSpecificAllocation;
            if (srcAl->Bo != NULL) {
                if (KeGetCurrentIrql() == PASSIVE_LEVEL && !MsmWaitPresentReady(srcAl, 100u))
                    return HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
                MsmMarkRedirected(srcAl->Bo);
            }
        }
        return STATUS_SUCCESS;
    }
    if (A->DmaSize < 8u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) || c == NULL || A->pDmaBuffer == NULL) {
        if (++presLog <= 32u) {
            LogPrint("TgPresent INSUF: fl=0x%x va=%u dma=%p/%u priv=%p/%u need=%u patch=%p/%u\n",
                     A->Flags.Value, ctx ? (ULONG)ctx->VirtualAddressing : 0u,
                     A->pDmaBuffer, A->DmaSize, A->pDmaBufferPrivateData,
                     A->DmaBufferPrivateDataSize, (ULONG)sizeof(A740_CMD),
                     A->pPatchLocationListOut, A->PatchLocationListOutSize);
        }
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    RtlZeroMemory(c, sizeof(*c));
    c->Op = A740_CMD_NOP;
    if ((A->Flags.Blt || A->Flags.ColorFill) && dst != NULL && dst->hDeviceSpecificAllocation != NULL) {
        c->Op = A->Flags.Blt ? A740_CMD_BLT : A740_CMD_FILL;
        c->Src = src ? (A740_ALLOCATION *)src->hDeviceSpecificAllocation : NULL;
        c->Dst = (A740_ALLOCATION *)dst->hDeviceSpecificAllocation;
        c->SrcRect = A->SrcRect;
        c->DstRect = A->DstRect;
        c->Color = A->Color;
        if (A->SubRectCnt > 0u && A->SubRectCnt <= A740_CMD_MAX_RECTS && A->pDstSubRects != NULL) {
            c->NumRects = A->SubRectCnt;
            for (i = 0; i < A->SubRectCnt; i++) {
                c->Rects[i] = A->pDstSubRects[i];
            }
        } else if (A->SubRectCnt > A740_CMD_MAX_RECTS && A->pDstSubRects != NULL) {
            ULONG maxSub = (A->SubRectCnt > 65536u) ? 65536u : A->SubRectCnt;
            RECT b = A->pDstSubRects[0];
            for (i = 1; i < maxSub; i++) {
                if (A->pDstSubRects[i].left < b.left)     b.left = A->pDstSubRects[i].left;
                if (A->pDstSubRects[i].top < b.top)       b.top = A->pDstSubRects[i].top;
                if (A->pDstSubRects[i].right > b.right)   b.right = A->pDstSubRects[i].right;
                if (A->pDstSubRects[i].bottom > b.bottom) b.bottom = A->pDstSubRects[i].bottom;
            }
            c->NumRects = 1u;
            c->Rects[0] = b;
        }
        if (c->Op == A740_CMD_BLT && c->Src == NULL) {
            c->Op = A740_CMD_NOP;
        }
        /* Legacy BitBlt swapchains (Composed: Copy with GPU GDI, e.g. Flutter/ANGLE/FlClash):
         * Wait for the source BO's in-flight producer GPU fence on the calling app's own thread
         * at PASSIVE_LEVEL before dxgkrnl submits A740_CMD_BLT onto Node 0, so a slow client
         * GPU frame never blocks EngThread (DWM Node 0 / Paging Node 1 / 3D-VA Node 2). */
        if (c->Op == A740_CMD_BLT && c->Src->Bo != NULL &&
            KeGetCurrentIrql() == PASSIVE_LEVEL) {
            if (!MsmWaitPresentReady(c->Src, 250u))
                return HwWedged() ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
        }
    }
    if (c->Op != A740_CMD_NOP && A->pPatchLocationListOut != NULL && A->PatchLocationListOutSize >= 2u &&
        (ctx == NULL || !ctx->VirtualAddressing)) {
        D3DDDI_PATCHLOCATIONLIST *pl = A->pPatchLocationListOut;
        RtlZeroMemory(pl, 2u * sizeof(*pl));
        pl[0].AllocationIndex = (c->Op == A740_CMD_FILL) ? DXGK_PRESENT_DESTINATION_INDEX : DXGK_PRESENT_SOURCE_INDEX;
        pl[0].SlotId = 1u;
        pl[0].DriverId = 1u;
        pl[0].PatchOffset = 0u;
        if (c->Op == A740_CMD_FILL) {
            A->pPatchLocationListOut = pl + 1;
        } else {
            pl[1].AllocationIndex = DXGK_PRESENT_DESTINATION_INDEX;
            pl[1].SlotId = 2u;
            pl[1].DriverId = 2u;
            pl[1].PatchOffset = 4u;
            A->pPatchLocationListOut = pl + 2;
        }
    }
    ((PULONG)A->pDmaBuffer)[0] = c->Op;
    ((PULONG)A->pDmaBuffer)[1] = 0u;
    A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 8;
    A->pDmaBufferPrivateData = c + 1;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPatch(const HANDLE hAdapter, const DXGKARG_PATCH *A)
{
    ULONG off;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A->pDmaBufferPrivateData == NULL || A->pAllocationList == NULL) {
        return STATUS_SUCCESS;
    }
    for (off = A->DmaBufferPrivateDataSubmissionStartOffset;
         off + sizeof(A740_CMD) <= A->DmaBufferPrivateDataSubmissionEndOffset;
         off += (ULONG)sizeof(A740_CMD)) {
        A740_CMD *c = (A740_CMD *)((PUCHAR)A->pDmaBufferPrivateData + off);
        if (c->Op != A740_CMD_BLT && c->Op != A740_CMD_FILL) {
            continue;
        }
        if (A->AllocationListSize > DXGK_PRESENT_DESTINATION_INDEX) {
            c->SrcSeg = A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX].SegmentId;
            c->SrcAddr = (ULONGLONG)A->pAllocationList[DXGK_PRESENT_SOURCE_INDEX].PhysicalAddress.QuadPart;
            c->DstSeg = A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX].SegmentId;
            c->DstAddr = (ULONGLONG)A->pAllocationList[DXGK_PRESENT_DESTINATION_INDEX].PhysicalAddress.QuadPart;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSubmitCommand(const HANDLE hAdapter, const DXGKARG_SUBMITCOMMAND *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    const UCHAR *cmds = NULL;
    ULONG bytes = 0;
    ULONG ownerPid = 0u;
    BOOLEAN isCrit = FALSE;
    BOOLEAN isPaging = (BOOLEAN)(A->Flags.Paging || A->Flags.ContextSwitch ||
                                 A->Flags.NullRendering || A->Flags.Flip);

    if (!A->Flags.NullRendering &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSubmissionEndOffset > A->DmaBufferPrivateDataSubmissionStartOffset &&
        A->DmaBufferPrivateDataSubmissionEndOffset <= A->DmaBufferPrivateDataSize) {
        cmds = (const UCHAR *)A->pDmaBufferPrivateData + A->DmaBufferPrivateDataSubmissionStartOffset;
        bytes = A->DmaBufferPrivateDataSubmissionEndOffset - A->DmaBufferPrivateDataSubmissionStartOffset;
        if (bytes == sizeof(A740_CMD) && ((const A740_CMD *)cmds)->Op == A740_CMD_TELEM) {
            const A740_CMD *tc = (const A740_CMD *)cmds;
            ownerPid = tc->Color;
            isCrit = (BOOLEAN)(tc->NumRects != 0u);
            cmds = NULL;
            bytes = 0u;
        }
    }
    ULONG prio = (A->Flags.Paging || A->Flags.ContextSwitch || A->Flags.Flip) ? 0u : 2u;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    if (A->SubmissionFenceId != 0u) {
        a->LastSubmittedFence[node] = A->SubmissionFenceId;
    }
    if (!NT_SUCCESS(EngSubmitNodePrioEx(node, cmds, bytes, A->SubmissionFenceId, isPaging, prio, ownerPid, isCrit))) {
        CompleteFence(a, node, A->SubmissionFenceId);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPreemptCommand(const HANDLE hAdapter, const DXGKARG_PREEMPTCOMMAND *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;

    if (!NT_SUCCESS(EngPreemptNode(node, A->PreemptionFenceId))) {
        EngPurgeNode(node);
        PreemptFence(a, node, A->PreemptionFenceId);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgBuildPagingBuffer(const HANDLE hAdapter, DXGKARG_BUILDPAGINGBUFFER *A)
{
    A740_CMD *c;

    UNREFERENCED_PARAMETER(hAdapter);
    switch (A->Operation) {
    case DXGK_OPERATION_MAP_APERTURE_SEGMENT:
        GartMap(A->MapApertureSegment.OffsetInPages,
                A->MapApertureSegment.pMdl,
                A->MapApertureSegment.MdlOffset,
                A->MapApertureSegment.NumberOfPages);
        AllocMapAperture((A740_ALLOCATION *)A->MapApertureSegment.hAllocation,
                         A->MapApertureSegment.pMdl,
                         A->MapApertureSegment.MdlOffset,
                         A->MapApertureSegment.NumberOfPages);
        break;
    case DXGK_OPERATION_UNMAP_APERTURE_SEGMENT:
        GartUnmap(A->UnmapApertureSegment.OffsetInPages,
                  A->UnmapApertureSegment.NumberOfPages);
        AllocUnmapAperture((A740_ALLOCATION *)A->UnmapApertureSegment.hAllocation);
        break;
    case DXGK_OPERATION_FILL:
        if (A->Fill.hAllocation == NULL) {
            break;
        }
        if (A->DmaSize < 4u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) ||
            A->pDmaBuffer == NULL || A->pDmaBufferPrivateData == NULL) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        c = (A740_CMD *)A->pDmaBufferPrivateData;
        RtlZeroMemory(c, sizeof(*c));
        c->Op = A740_CMD_PG_FILL;
        c->Dst = (A740_ALLOCATION *)A->Fill.hAllocation;
        c->Bytes = A->Fill.FillSize;
        c->Color = A->Fill.FillPattern;
        *(PULONG)A->pDmaBuffer = c->Op;
        A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 4;
        A->pDmaBufferPrivateData = c + 1;
        break;
    case DXGK_OPERATION_VIRTUAL_FILL:
        if (A->FillVirtual.hAllocation == NULL) {
            break;
        }
        if (A->DmaSize < 4u || A->DmaBufferPrivateDataSize < sizeof(A740_CMD) ||
            A->pDmaBuffer == NULL || A->pDmaBufferPrivateData == NULL) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        c = (A740_CMD *)A->pDmaBufferPrivateData;
        RtlZeroMemory(c, sizeof(*c));
        c->Op = A740_CMD_PG_FILL;
        c->Dst = (A740_ALLOCATION *)A->FillVirtual.hAllocation;
        c->Bytes = (SIZE_T)A->FillVirtual.FillSizeInBytes;
        c->Color = A->FillVirtual.FillPattern;
        *(PULONG)A->pDmaBuffer = c->Op;
        A->pDmaBuffer = (PUCHAR)A->pDmaBuffer + 4;
        A->pDmaBufferPrivateData = c + 1;
        break;
    case DXGK_OPERATION_VIRTUAL_TRANSFER: {
        static ULONG tvLog = 0;
        const DXGK_BUILDPAGINGBUFFER_TRANSFERVIRTUAL *tv = &A->TransferVirtual;
        if (++tvLog <= 16u) {
            LogPrint("BuildPaging TRANSFER_VIRTUAL alloc=%p dir=%u sz=%llu srcVa=0x%llx dstVa=0x%llx\n",
                     tv->hAllocation, (ULONG)tv->TransferDirection, (ULONGLONG)tv->TransferSizeInBytes,
                     (ULONGLONG)tv->SourceVirtualAddress, (ULONGLONG)tv->DestinationVirtualAddress);
        }
        /* Aperture segment 1 is system-RAM-backed & cache-coherent: no device-local copy required */
        break;
    }
    case DXGK_OPERATION_UPDATE_PAGE_TABLE: {
        static ULONG uptLog = 0;
        const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *u = &A->UpdatePageTable;
        A740_PROCESS *proc = (A740_PROCESS *)u->hProcess;
        if (++uptLog <= 24u) {
            LogPrint("BuildPaging UPDATE_PT proc=%p asid=%u mode=%u lvl=%u start=%u num=%u va=%p firstVa=0x%llx\n",
                     proc, proc ? (ULONG)proc->Asid : 0u, u->UpdateMode, u->PageTableLevel,
                     u->StartIndex, u->NumPageTableEntries, u->PageTableAddress.CpuVirtual,
                     (ULONGLONG)u->FirstPteVirtualAddress);
        }
        if (u->UpdateMode == DXGK_PAGETABLEUPDATE_CPU_VIRTUAL &&
            u->PageTableAddress.CpuVirtual != NULL &&
            u->pPageTableEntries != NULL && u->NumPageTableEntries != 0u) {
            volatile ULONGLONG *pt = (volatile ULONGLONG *)u->PageTableAddress.CpuVirtual;
            A740_ALLOCATION *vidMmAl = NULL;
            BOOLEAN vidMmAlAddedRef = FALSE;
            if (u->PageTableLevel == 0u && u->hAllocation != NULL) {
                A740_ALLOCATION *cand = (A740_ALLOCATION *)u->hAllocation;
                if (cand->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO && cand->Bo != NULL && cand->Bo->VidMmBacked) {
                    vidMmAl = cand;
                }
            } else if (u->PageTableLevel == 0u && u->hAllocation == NULL && proc != NULL &&
                       u->FirstPteVirtualAddress != 0ULL && !u->pPageTableEntries[0].Valid) {
                /* Fallback: dxgmms2 may pass hAllocation==NULL when invalidating PTEs on eviction/unmap */
                KIRQL oldIrql;
                KeAcquireSpinLock(&proc->VmLock, &oldIrql);
                for (PLIST_ENTRY e = proc->VidMmAllocs.Flink; e != &proc->VidMmAllocs; e = e->Flink) {
                    A740_ALLOCATION *cand = CONTAINING_RECORD(e, A740_ALLOCATION, VidMmProcLink);
                    if (cand->VidMmGpuVa != 0ULL &&
                        u->FirstPteVirtualAddress >= cand->VidMmGpuVa &&
                        u->FirstPteVirtualAddress < cand->VidMmGpuVa + (ULONGLONG)cand->Size) {
                        LONG prevRefs = InterlockedCompareExchange(&cand->Refs, 0, 0);
                        while (prevRefs > 0) {
                            LONG cur = InterlockedCompareExchange(&cand->Refs, prevRefs + 1, prevRefs);
                            if (cur == prevRefs) {
                                vidMmAl = cand;
                                vidMmAlAddedRef = TRUE;
                                break;
                            }
                            prevRefs = cur;
                        }
                        if (vidMmAl != NULL) {
                            break;
                        }
                    }
                }
                KeReleaseSpinLock(&proc->VmLock, oldIrql);
            }
            for (UINT idx = 0; idx < u->NumPageTableEntries; idx++) {
                if (u->StartIndex + idx >= A740_PT_ENTRIES) {
                    break;
                }
                const DXGK_PTE *pte = &u->pPageTableEntries[u->Flags.Repeat ? 0u : idx];
                ULONGLONG pfn = pte->PageAddress;
                ULONGLONG pa = pfn << PAGE_SHIFT;
                ULONGLONG desc = A740BuildArm64Pte(pa, u->PageTableLevel,
                                                  (int)pte->Valid, (int)pte->Zero,
                                                  (int)pte->ReadOnly, (int)pte->NoExecute,
                                                  (int)pte->CacheCoherent);
                pt[u->StartIndex + idx] = desc;

                /* Track leaf VA->PA mappings in the isolated per-process VM space (skip VidMm BOs
                 * whose PFNs are mapped directly into the hardware SMMU A740_AS page tables). */
                if (vidMmAl == NULL && u->PageTableLevel == 0u && proc != NULL && u->FirstPteVirtualAddress != 0ULL) {
                    ULONGLONG gpuVa = u->FirstPteVirtualAddress + ((ULONGLONG)idx << PAGE_SHIFT);
                    KIRQL oldIrql;
                    KeAcquireSpinLock(&proc->VmLock, &oldIrql);
                    if (desc != 0ULL) {
                        uint32_t vmFlags = 0u;
                        if (pte->ReadOnly)      vmFlags |= A740_VM_FLAG_READONLY;
                        if (pte->NoExecute)     vmFlags |= A740_VM_FLAG_NOEXECUTE;
                        if (pte->CacheCoherent) vmFlags |= A740_VM_FLAG_COHERENT;
                        (void)A740VmMapRange(&proc->Vm, gpuVa, pa, PAGE_SIZE, vmFlags);
                    } else {
                        (void)A740VmUnmapRange(&proc->Vm, gpuVa, PAGE_SIZE);
                    }
                    KeReleaseSpinLock(&proc->VmLock, oldIrql);
                }
            }
            /* WDDM 2.x GpuMmu standard surfaces & VidMm-backed GEM BOs */
            if (vidMmAl != NULL) {
                if (vidMmAl->VidMmOwnerProcess == NULL || proc == vidMmAl->VidMmOwnerProcess) {
                    MsmBoVidMmUpdatePages(vidMmAl, u, FALSE);
                }
                if (vidMmAlAddedRef) {
                    AllocRelease(vidMmAl);
                }
            } else if (u->PageTableLevel == 0u && u->hAllocation != NULL) {
                A740_ALLOCATION *ptAl = (A740_ALLOCATION *)u->hAllocation;
                if (ptAl->Bo == NULL && ptAl->Size >= PAGE_SIZE &&
                    ptAl->Size <= (64ULL * 1024ULL * 1024ULL) &&
                    ((ptAl->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0 ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE ||
                     ptAl->Desc.kind == D3DKMDT_STANDARDALLOCATION_GDISURFACE)) {
                    SIZE_T totalPages = ptAl->Size >> PAGE_SHIFT;
                    SIZE_T startPage = (SIZE_T)(u->AllocationOffsetInBytes >> PAGE_SHIFT);
                    const DXGK_PTE *firstPte = &u->pPageTableEntries[0];
                    if (firstPte->Valid) {
                        if (ptAl->PtMdl == NULL) {
                            PMDL m = IoAllocateMdl(NULL, (ULONG)ptAl->Size, FALSE, FALSE, NULL);
                            if (m != NULL) {
                                m->MdlFlags |= MDL_PAGES_LOCKED;
                                RtlZeroMemory(MmGetMdlPfnArray(m), totalPages * sizeof(PFN_NUMBER));
                                ptAl->PtMdl = m;
                                ptAl->PtMappedPages = 0;
                            }
                        }
                        if (ptAl->PtMdl != NULL) {
                            PPFN_NUMBER pfns = MmGetMdlPfnArray(ptAl->PtMdl);
                            for (UINT idx = 0; idx < u->NumPageTableEntries; idx++) {
                                SIZE_T pg = startPage + (SIZE_T)idx;
                                if (pg >= totalPages) {
                                    break;
                                }
                                const DXGK_PTE *pte = &u->pPageTableEntries[u->Flags.Repeat ? 0u : idx];
                                PFN_NUMBER pfn = (PFN_NUMBER)pte->PageAddress;
                                if (pte->Valid && pfn != 0) {
                                    if (pfns[pg] == 0) {
                                        ptAl->PtMappedPages++;
                                    }
                                    pfns[pg] = pfn;
                                }
                            }
                            if (ptAl->PtVa == NULL && ptAl->PtMappedPages >= totalPages) {
                                PVOID va = MmMapLockedPagesSpecifyCache(
                                    ptAl->PtMdl, KernelMode, MmCached, NULL, FALSE,
                                    NormalPagePriority | MdlMappingNoExecute);
                                if (va != NULL) {
                                    static ULONG uptMapLog = 0;
                                    ptAl->PtVa = va;
                                    if (++uptMapLog <= 32u) {
                                        LogPrint("UpdatePT: mapped %p kind=%u (%llu pages) -> PtVa=%p\n",
                                                 ptAl, ptAl->Desc.kind, (ULONGLONG)totalPages, va);
                                    }
                                }
                            }
                        }
                    } else if (ptAl->PtVa != NULL) {
                        AllocUnmapPt(ptAl);
                    }
                }
            }
        }
        break;
    }
    case DXGK_OPERATION_FLUSH_TLB: {
        A740_PROCESS *proc = (A740_PROCESS *)A->FlushTlb.hProcess;
        if (proc != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&proc->VmLock, &oldIrql);
            A740VmFlushTlb(&proc->Vm);
            KeReleaseSpinLock(&proc->VmLock, oldIrql);
        }
        break;
    }
    case DXGK_OPERATION_NOTIFY_RESIDENCY: {
        A740_ALLOCATION *nrAl = (A740_ALLOCATION *)A->NotifyResidency.hAllocation;
        if (nrAl != NULL && nrAl->Desc.kind == TOPAZGPU_ALLOC_VIDMM_BO &&
            nrAl->Bo != NULL && nrAl->Bo->VidMmBacked &&
            !A->NotifyResidency.Resident) {
            MsmBoVidMmUpdatePages(nrAl, NULL, FALSE);
        }
        break;
    }
    case DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES:
    case DXGK_OPERATION_UPDATE_CONTEXT_ALLOCATION:
    case DXGK_OPERATION_SIGNAL_MONITORED_FENCE:
        break;
    default:
        break;
    }
    return STATUS_SUCCESS;
}


static NTSTATUS APIENTRY TgCreateProcess(const HANDLE hAdapter, DXGKARG_CREATEPROCESS *A)
{
    static ULONG cpLog = 0;
    A740_PROCESS *p;
    USHORT asid = 0u;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    p = (A740_PROCESS *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*p), A740_POOL_TAG);
    if (p == NULL) {
        return STATUS_NO_MEMORY;
    }
    if (!A->Flags.VirtualMachineWorkerProcess) {
        asid = HwAsidAlloc();
    }
    p->hDxgkProcess = A->hDxgkProcess;
    p->hKmdVmWorkerProcess = A->hKmdVmWorkerProcess;
    p->Flags = A->Flags.Value;
    p->Asid = asid;
    p->CtxSeqno = HwNextCtxSeqno();
    p->As = (asid != 0u) ? HwAsCreate(asid, p->CtxSeqno) : NULL;
    p->Ttbr0Pa = (p->As != NULL) ? HwAsTtbr0Pa(p->As) : 0ULL;
    p->IsCritical = (BOOLEAN)(((A->Flags.Value & 0x3u) != 0u) || DetectCriticalProcess());
    p->IsVmProcess = (BOOLEAN)(A->Flags.VirtualMachineProcess != 0u);
    p->IsLinuxVm = FALSE;
    KeInitializeSpinLock(&p->VmLock);
    InitializeListHead(&p->VidMmAllocs);
    A740VmInit(&p->Vm, asid, p->Ttbr0Pa);
    A->hKmdProcess = p;
    if (++cpLog <= 32u || p->IsVmProcess || p->IsCritical) {
        LogPrint("CreateProcess: p=%p dxgk=%p asid=%u ttbr0=0x%llx seq=%u flags=0x%x crit=%u vm=%u worker=%u\n",
                 p, A->hDxgkProcess, (ULONG)asid, p->Ttbr0Pa, p->CtxSeqno, A->Flags.Value,
                 p->IsCritical ? 1u : 0u, A->Flags.VirtualMachineProcess,
                 A->Flags.VirtualMachineWorkerProcess);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDestroyProcess(const HANDLE hAdapter, const HANDLE hKmdProcess)
{
    A740_PROCESS *p = (A740_PROCESS *)hKmdProcess;
    UNREFERENCED_PARAMETER(hAdapter);
    if (p != NULL) {
        /* Detach any surviving VidMm allocations from this process list before freeing p
         * so later AllocRelease() never touches a freed A740_PROCESS::VmLock. */
        {
            KIRQL oldIrql;
            KeAcquireSpinLock(&p->VmLock, &oldIrql);
            while (!IsListEmpty(&p->VidMmAllocs)) {
                PLIST_ENTRY e = RemoveHeadList(&p->VidMmAllocs);
                A740_ALLOCATION *al = CONTAINING_RECORD(e, A740_ALLOCATION, VidMmProcLink);
                al->OnVidMmProcList = FALSE;
                InterlockedExchangePointer((PVOID volatile *)&al->VidMmOwnerProcess, NULL);
            }
            KeReleaseSpinLock(&p->VmLock, oldIrql);
        }
        if (p->As != NULL) {
            HwAsRelease(p->As);
            p->As = NULL;
        }
        if (p->Asid != 0u) {
            HwAsidFree(p->Asid);
        }
        ExFreePoolWithTag(p, A740_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetVirtualMachineData(const HANDLE hAdapter,
                                                 const DXGKARG_SETVIRTUALMACHINEDATA *Args)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (Args == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Args->hKmdVmWorkerProcess != NULL) {
        A740_PROCESS *p = (A740_PROCESS *)Args->hKmdVmWorkerProcess;
        p->IsVmProcess = TRUE;
        p->IsLinuxVm = (BOOLEAN)(Args->Flags.LinuxVirtualMachine != 0u);
        if (Args->pVmGuid != NULL) {
            p->VmGuid = *Args->pVmGuid;
        }
    }
    LogPrint("SetVirtualMachineData: worker=%p linux=%u secure=%u\n",
             Args->hKmdVmWorkerProcess, Args->Flags.LinuxVirtualMachine, Args->Flags.SecureVirtualMachine);
    return STATUS_SUCCESS;
}

static SIZE_T APIENTRY TgGetRootPageTableSize(const HANDLE hAdapter, DXGKARG_GETROOTPAGETABLESIZE *A)
{
    static ULONG rptLog = 0;
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        if (A->NumberOfPte == 0u || A->NumberOfPte > A740_PT_ENTRIES) {
            A->NumberOfPte = A740_PT_ENTRIES;
        }
    }
    if (++rptLog <= 16u) {
        LogPrint("GetRootPageTableSize: pte=%u -> 4096\n", A ? A->NumberOfPte : 0u);
    }
    return PAGE_SIZE;
}

static VOID APIENTRY TgSetRootPageTable(const HANDLE hAdapter, const DXGKARG_SETROOTPAGETABLE *A)
{
    static ULONG srptLog = 0;
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL && A->hContext != NULL) {
        A740_CONTEXT *c = (A740_CONTEXT *)A->hContext;
        c->RootPageTable = A->Address;
        c->NumRootEntries = A->NumEntries;
        if (c->Process != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&c->Process->VmLock, &oldIrql);
            c->Process->RootPageTable = A->Address;
            c->Process->NumRootEntries = A->NumEntries;
            c->Process->Ttbr0Pa = A->Address.SegmentOffset;
            c->Process->Vm.ttbr0_pa = A->Address.SegmentOffset;
            KeReleaseSpinLock(&c->Process->VmLock, oldIrql);
        }
    }
    if (++srptLog <= 24u) {
        A740_CONTEXT *c = (A != NULL) ? (A740_CONTEXT *)A->hContext : NULL;
        LogPrint("SetRootPageTable: ctx=%p proc=%p asid=%u seg=%u ttbr0=0x%llx entries=%u\n",
                 c, (c != NULL) ? c->Process : NULL,
                 (c != NULL && c->Process != NULL) ? (ULONG)c->Process->Asid : 0u,
                 A ? A->Address.SegmentId : 0u,
                 A ? (ULONGLONG)A->Address.SegmentOffset : 0ULL, A ? A->NumEntries : 0u);
    }
}

static NTSTATUS APIENTRY TgSubmitCommandVirtual(const HANDLE hAdapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *A)
{
    static ULONG scvLog = 0;
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    A740_CONTEXT *ctx = (A740_CONTEXT *)A->hContext;
    A740_PROCESS *proc = (ctx != NULL) ? ctx->Process : NULL;
    const UCHAR *cmds = NULL;
    ULONG bytes = 0;
    BOOLEAN isPaging = (BOOLEAN)(A->Flags.Paging || A->Flags.ContextSwitch ||
                                 A->Flags.NullRendering || A->Flags.Flip);
    uint32_t smmuPkt[A740_SMMU_SWITCH_MAX_DWORDS];
    uint32_t smmuDwords = 0u;
    ULONGLONG resolvedPa = 0ULL;

    /* Per-process TTBR0 / ASID switch preparation (mainline a6xx_set_pagetable CP_SMMU_TABLE_UPDATE 0x53) */
    if (proc != NULL && proc->Ttbr0Pa != 0ULL && proc->Asid != 0u) {
        if (ctx->LastTtbr0Pa != proc->Ttbr0Pa || ctx->LastAsid != proc->Asid) {
            smmuDwords = A740EmitSmmuTableUpdate(smmuPkt, A740_SMMU_SWITCH_MAX_DWORDS,
                                                 proc->Ttbr0Pa, proc->Asid, 0u,
                                                 A740_VA_MEMPTRS + 16ULL,
                                                 (A->SubmissionFenceId > 0u) ? (A->SubmissionFenceId - 1u) : 0u,
                                                 A740_VA_SCRATCH, proc->CtxSeqno);
            if (smmuDwords > 0u) {
                KIRQL oldIrql;
                ctx->LastTtbr0Pa = proc->Ttbr0Pa;
                ctx->LastAsid = proc->Asid;
                KeAcquireSpinLock(&proc->VmLock, &oldIrql);
                proc->Vm.switch_count++;
                KeReleaseSpinLock(&proc->VmLock, oldIrql);
            }
        }
        if (A->DmaBufferVirtualAddress != 0ULL) {
            KIRQL oldIrql;
            uint64_t paTmp = 0ULL;
            KeAcquireSpinLock(&proc->VmLock, &oldIrql);
            if (A740VmResolveVa(&proc->Vm, A->DmaBufferVirtualAddress, &paTmp, NULL) == 0) {
                resolvedPa = paTmp;
            }
            KeReleaseSpinLock(&proc->VmLock, oldIrql);
        }
    }

    if (++scvLog <= 32u || smmuDwords > 0u) {
        LogPrint("SubmitCommandVirtual: ctx=%p proc=%p asid=%u ttbr0=0x%llx smmuDw=%u fence=%u va=0x%llx->pa=0x%llx sz=%u priv=%u flags=0x%x node=%u\n",
                 ctx, proc, proc ? (ULONG)proc->Asid : 0u, proc ? proc->Ttbr0Pa : 0ULL,
                 smmuDwords, A->SubmissionFenceId, (ULONGLONG)A->DmaBufferVirtualAddress,
                 resolvedPa, A->DmaBufferSize, A->DmaBufferPrivateDataSize, A->Flags.Value, A->NodeOrdinal);
    }
    if (!A->Flags.NullRendering &&
        A->pDmaBufferPrivateData != NULL &&
        A->DmaBufferPrivateDataSize >= sizeof(A740_CMD)) {
        cmds = (const UCHAR *)A->pDmaBufferPrivateData;
        bytes = A->DmaBufferPrivateDataSize;
    }
    ULONG prio = (A->Flags.Paging || A->Flags.ContextSwitch || A->Flags.Flip) ? 0u : 2u;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    if (A->SubmissionFenceId != 0u) {
        a->LastSubmittedFence[node] = A->SubmissionFenceId;
    }
    if (!NT_SUCCESS(EngSubmitNodePrio(node, cmds, bytes, A->SubmissionFenceId, isPaging, prio))) {
        CompleteFence(a, node, A->SubmissionFenceId);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgResetFromTimeout(const HANDLE hAdapter)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    DispCursorReset();
    LogPrint("TDR: ResetFromTimeout invoked (wedged=%u done=%u last=%u)\n",
             HwWedged() ? 1u : 0u, HwCompletedFence(), HwLastSubmittedFence());
    EngPurgeNode(A740_NUM_NODES);
    if (a != NULL) {
        for (ULONG node = 0; node < A740_NUM_NODES; node++) {
            AdvanceAbortedFence(a, node, a->LastSubmittedFence[node]);
        }
    }
    if (HwReady() || HwWedged()) {
        (void)HwRecover();
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRestartFromTimeout(const HANDLE hAdapter)
{
    UNREFERENCED_PARAMETER(hAdapter);
    LogPrint("TDR: RestartFromTimeout invoked (ready=%u wedged=%u)\n",
             HwReady() ? 1u : 0u, HwWedged() ? 1u : 0u);
    if (!HwReady() || HwWedged()) {
        (void)HwRecover();
    }
    DispCursorRestart();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCollectDbgInfo(const HANDLE hAdapter, const DXGKARG_COLLECTDBGINFO *A)
{
    A740_FAULT_INFO fi;
    ULONG boCount = 0;
    ULONGLONG boBytes = 0, dnBytes = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    HwGetLastFaultInfo(&fi);
    MsmGetMemoryStats(&boCount, &boBytes, &dnBytes);
    LogPrint("TDR: CollectDbgInfo reason=0x%x block=%s fsr=0x%x far=0x%llx asid=%u bo=%u/%lluKB dn=%lluKB\n",
             A ? A->Reason : 0u, fi.BlockName, fi.Fsr, fi.Far, (ULONG)fi.ActiveAsid,
             boCount, boBytes / 1024ULL, dnBytes / 1024ULL);
    DispLogMpoState();
    if (A != NULL && A->pBuffer != NULL && A->BufferSize > 0u) {
        CHAR summary[512];
        SIZE_T len = 0;
        RtlZeroMemory(summary, sizeof(summary));
        (void)RtlStringCbPrintfA(summary, sizeof(summary),
            "Adreno740 TDR: split=%u wedged=%u done=%u last=%u faults=%u block=%s fsr=0x%x far=0x%llx fsynr0=0x%x fsynr1=0x%x uche=0x%x rbbm=0x%x rptr=0x%x asid=%u ttbr0=0x%llx bos=%u liveKB=%llu dnKB=%llu\n",
            HwSplitPagetables() ? 1u : 0u, HwWedged() ? 1u : 0u,
            HwCompletedFence(), HwLastSubmittedFence(), fi.Count,
            fi.BlockName, fi.Fsr, fi.Far, fi.Fsynr0, fi.Fsynr1, fi.UcheClientPf,
            fi.RbbmStatus, fi.CpRptr, (ULONG)fi.ActiveAsid, fi.ActiveTtbr0,
            boCount, boBytes / 1024ULL, dnBytes / 1024ULL);
        if (NT_SUCCESS(RtlStringCbLengthA(summary, sizeof(summary), &len)) && len > 0) {
            SIZE_T copy = (len < A->BufferSize) ? len : A->BufferSize;
            RtlCopyMemory(A->pBuffer, summary, copy);
        }
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryCurrentFence(const HANDLE hAdapter, DXGKARG_QUERYCURRENTFENCE *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    A->CurrentFence = a->LastCompletedFence[node];
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt(const HANDLE hAdapter, const DXGK_INTERRUPT_TYPE Type, BOOLEAN Enable)
{
    static ULONG ctlLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++ctlLog <= 40 || Type != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt: type=%u enable=%u\n", Type, Enable);
    }
    if (Type == DXGK_INTERRUPT_CRTC_VSYNC) {
        DispVsyncEnable(Enable);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt2(const HANDLE hAdapter, const DXGKARG_CONTROLINTERRUPT2 A)
{
    static ULONG ctl2Log = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++ctl2Log <= 40u || A.InterruptType != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt2: type=%u state=%u\n",
                 (ULONG)A.InterruptType, (ULONG)A.CrtcVsyncState);
    }
    if (A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        A.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        DispVsyncEnable(A.CrtcVsyncState == DXGK_VSYNC_ENABLE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgValidateSubmitCommand(const HANDLE hAdapter, DXGKARG_VALIDATESUBMITCOMMAND *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryDiagnosticTypesSupport(
    IN_CONST_PVOID MiniportDeviceContext,
    INOUT_PDXGKARG_QUERYDIAGNOSTICTYPESSUPPORT A)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    if (A != NULL) {
        A->NoninvasiveTypes.Value = 0u;
        A->InvasiveTypes.Value = 0u;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlDiagnosticReporting(
    IN_CONST_PVOID MiniportDeviceContext,
    IN_PDXGKARG_CONTROLDIAGNOSTICREPORTING A)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCollectDiagnosticInfo(
    IN_CONST_PDEVICE_OBJECT PhysicalDeviceObject,
    INOUT_PDXGKARG_COLLECTDIAGNOSTICINFO A)
{
    UNREFERENCED_PARAMETER(PhysicalDeviceObject);
    if (A != NULL) {
        A->BufferSizeOut = 0u;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgControlInterrupt3(const HANDLE hAdapter, const DXGKARG_CONTROLINTERRUPT3 *A)
{
    static ULONG ctl3Log = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (++ctl3Log <= 40u || A->InterruptType != DXGK_INTERRUPT_CRTC_VSYNC) {
        LogPrint("ControlInterrupt3: type=%u state=%u src=%u\n",
                 (ULONG)A->InterruptType, (ULONG)A->CrtcVsyncState, (ULONG)A->VidPnSourceId);
    }
    if (A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        A->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        DispVsyncEnableSource(A->VidPnSourceId, A->CrtcVsyncState == DXGK_VSYNC_ENABLE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetNodeMetadata(const HANDLE hAdapter, UINT NodeOrdinalAndAdapterIndex, DXGKARG_GETNODEMETADATA *A)
{
    static ULONG nmLog = 0;
    UINT node = DXGKNODEMETADATA_GETNODEORDINAL(NodeOrdinalAndAdapterIndex);

    UNREFERENCED_PARAMETER(hAdapter);
    if (node >= A740_NUM_NODES) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(A, sizeof(*A));
    if (node == A740_NODE_3D) {
        A->EngineType = DXGK_ENGINE_TYPE_3D;
        A->GpuMmuSupported = FALSE; /* Physical/legacy 3D node for DWM (200% DPI + rounded corners), D3D11, DX12, OpenGL 4.6 */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"3D");
    } else if (node == A740_NODE_PAGING) {
        A->EngineType = DXGK_ENGINE_TYPE_COPY;
        A->GpuMmuSupported = TRUE;  /* Copy/Paging engine exposes WDDM 2.7 GpuMmu virtual addressing */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"Copy");
    } else {
        A->EngineType = DXGK_ENGINE_TYPE_3D;
        A->GpuMmuSupported = TRUE;  /* Full WDDM 2.7 3D Node GpuMmu Virtual Address Isolation + WSL2 GPU-PV */
        A->IoMmuSupported = FALSE;
        RtlStringCbCopyW(A->FriendlyName, sizeof(A->FriendlyName), L"3D Virtual");
    }
    if (++nmLog <= 24u) {
        const char *tag = (node == A740_NODE_3D) ? "3D" : (node == A740_NODE_PAGING ? "Copy" : "3D-VA");
        LogPrint("GetNodeMetadata node=%u -> %s (GpuMmu=%u IoMmu=%u)\n",
                 node, tag,
                 (ULONG)A->GpuMmuSupported, (ULONG)A->IoMmuSupported);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCancelCommand(const HANDLE hAdapter, const DXGKARG_CANCELCOMMAND *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgQueryEngineStatus(const HANDLE hAdapter, DXGKARG_QUERYENGINESTATUS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    A->EngineStatus.Responsive = HwWedged() ? 0u : 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgResetEngine(const HANDLE hAdapter, DXGKARG_RESETENGINE *A)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    ULONG node = (A != NULL && A->NodeOrdinal < A740_NUM_NODES) ? A->NodeOrdinal : 0u;
    ULONG aborted = (a != NULL) ? a->LastSubmittedFence[node] : 0u;
    LogPrint("TDR: ResetEngine node=%u wedged=%u done=%u aborted=0x%x\n",
             node, HwWedged() ? 1u : 0u, HwCompletedFence(), aborted);
    EngPurgeNode(node);
    AdvanceAbortedFence(a, node, aborted);
    if (HwWedged() && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        (void)HwRecover();
    }
    if (A != NULL) {
        A->LastAbortedFenceId = aborted;
    }
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgCalibrateGpuClock(const HANDLE hAdapter, UINT32 NodeOrdinal, UINT32 EngineOrdinal,
                                             DXGKARG_CALIBRATEGPUCLOCK *Clock)
{
    LARGE_INTEGER freq = {0}, cpu;

    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(NodeOrdinal);
    UNREFERENCED_PARAMETER(EngineOrdinal);
    if (Clock == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    cpu = KeQueryPerformanceCounter(&freq);
    Clock->GpuFrequency = HwReady() ? 19200000ULL : (ULONGLONG)(freq.QuadPart > 0 ? freq.QuadPart : 19200000LL);
    Clock->GpuClockCounter = HwReady() ? HwTimestamp() : (ULONGLONG)cpu.QuadPart;
    Clock->CpuClockCounter = (ULONGLONG)cpu.QuadPart;
    return STATUS_SUCCESS;
}

static VOID APIENTRY TgSetStablePowerState(const HANDLE hAdapter,
                                           const DXGKARG_SETSTABLEPOWERSTATE *A)
{
    static ULONG spsLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    if (++spsLog <= 16u) {
        LogPrint("SetStablePowerState enabled=%u\n", A ? (ULONG)A->Enabled : 0u);
    }
    if (A != NULL && A->Enabled) {
        EngNotifyFState(0u);
    }
}

static NTSTATUS APIENTRY TgSetPowerComponentFState(const HANDLE hAdapter, UINT ComponentIndex, UINT FState)
{
    A740_ADAPTER *a = (A740_ADAPTER *)hAdapter;
    if (ComponentIndex == 0u) {
        EngNotifyFState(FState);
    }
    if (a != NULL && a->Dxgk.DxgkCbCompleteFStateTransition != NULL) {
        a->Dxgk.DxgkCbCompleteFStateTransition(a->Dxgk.DeviceHandle, ComponentIndex);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPowerRuntimeControlRequest(
    const HANDLE hAdapter, LPCGUID PowerControlCode,
    PVOID InBuffer, SIZE_T InBufferSize,
    PVOID OutBuffer, SIZE_T OutBufferSize, PSIZE_T BytesReturned)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(PowerControlCode);
    UNREFERENCED_PARAMETER(InBuffer);
    UNREFERENCED_PARAMETER(InBufferSize);
    UNREFERENCED_PARAMETER(OutBuffer);
    UNREFERENCED_PARAMETER(OutBufferSize);
    if (BytesReturned != NULL) {
        *BytesReturned = 0;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgPowerRuntimeSetDeviceHandle(const HANDLE hAdapter, HANDLE PoDeviceHandle)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(PoDeviceHandle);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgGetMultiPlaneOverlayCaps(const HANDLE hAdapter, DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetMultiPlaneOverlayCaps(A);
}

static NTSTATUS APIENTRY TgGetPostCompositionCaps(const HANDLE hAdapter, DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetPostCompositionCaps(A);
}

static NTSTATUS APIENTRY TgCheckMultiPlaneOverlaySupport3(const HANDLE hAdapter,
                                                          DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispCheckMultiPlaneOverlaySupport3(A);
}

static NTSTATUS APIENTRY TgSetVidPnSourceAddressWithMultiPlaneOverlay3(
    const HANDLE hAdapter, DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetVidPnSourceAddressWithMultiPlaneOverlay3(A);
}

/* Display DDIs wired to disp.c (Xiaomi Pad 6S Pro 3048x2032 @ 120 Hz Dual-DSI + DP Alt-Mode) */
static NTSTATUS TgQueryChildRelations(const PVOID Ctx, PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    UNREFERENCED_PARAMETER(Ctx);
    return DispQueryChildRelations(Rel, Size);
}

static NTSTATUS TgQueryChildStatus(const PVOID Ctx, PDXGK_CHILD_STATUS St, BOOLEAN NonDestructive)
{
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(NonDestructive);
    return DispQueryChildStatus(St);
}

static NTSTATUS TgQueryDeviceDescriptor(const PVOID Ctx, ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UNREFERENCED_PARAMETER(Ctx);
    return DispQueryDeviceDescriptor(Uid, Desc);
}

static NTSTATUS APIENTRY TgIsSupportedVidPn(const HANDLE hAdapter, DXGKARG_ISSUPPORTEDVIDPN *A)
{
    static ULONG supLog = 0;

    UNREFERENCED_PARAMETER(hAdapter);
    A->IsVidPnSupported = TRUE;
    if (++supLog <= 20) {
        LogPrint("IsSupportedVidPn %p -> TRUE\n", A->hDesiredVidPn);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgRecommendFunctionalVidPn(const HANDLE hAdapter,
                                                    const DXGKARG_RECOMMENDFUNCTIONALVIDPN *const A)
{
    return DispRecommendFunctionalVidPn(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgRecommendVidPnTopology(const HANDLE hAdapter,
                                                  const DXGKARG_RECOMMENDVIDPNTOPOLOGY *const A)
{
    return DispRecommendVidPnTopology(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgRecommendMonitorModes(const HANDLE hAdapter,
                                                 const DXGKARG_RECOMMENDMONITORMODES *const A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    LogPrint("RecommendMonitorModes target=%u\n", A->VideoPresentTargetId);
    return DispRecommendMonitorModes(A);
}

static NTSTATUS APIENTRY TgEnumVidPnCofuncModality(const HANDLE hAdapter,
                                                   const DXGKARG_ENUMVIDPNCOFUNCMODALITY *const A)
{
    static ULONG enumLog = 0;

    if (++enumLog <= 20) {
        LogPrint("EnumVidPnCofuncModality pivot=%u\n", A->EnumPivotType);
    }
    return DispEnumCofuncModality(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgCommitVidPn(const HANDLE hAdapter, const DXGKARG_COMMITVIDPN *const A)
{
    return DispCommitVidPn(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgSetTimingsFromVidPn(const HANDLE hAdapter, DXGKARG_SETTIMINGSFROMVIDPN *A)
{
    return DispSetTimingsFromVidPn(&((A740_ADAPTER *)hAdapter)->Dxgk, A);
}

static NTSTATUS APIENTRY TgSetTargetGamma(const HANDLE hAdapter, const DXGKARG_SETTARGETGAMMA *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetTargetContentType(const HANDLE hAdapter, const DXGKARG_SETTARGETCONTENTTYPE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetTargetAnalogCopyProtection(const HANDLE hAdapter,
                                                         const DXGKARG_SETTARGETANALOGCOPYPROTECTION *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetTargetAdjustedColorimetry(const HANDLE hAdapter,
                                                        D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
                                                        DXGK_COLORIMETRY AdjustedColorimetry)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetTargetAdjustedColorimetry(TargetId, AdjustedColorimetry);
}

static NTSTATUS APIENTRY TgSetTargetAdjustedColorimetry2(const HANDLE hAdapter,
                                                         PDXGKARG_SETTARGETADJUSTEDCOLORIMETRY2 A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetTargetAdjustedColorimetry2(A);
}

static NTSTATUS APIENTRY TgSetVidPnSourceAddress(const HANDLE hAdapter,
                                                 const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetSourceAddress(A);
}

static NTSTATUS APIENTRY TgSetVidPnSourceVisibility(const HANDLE hAdapter,
                                                    const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetVisibility(A);
}

static NTSTATUS APIENTRY TgUpdateActiveVidPnPresentPath(const HANDLE hAdapter,
                                                        const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *const A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispUpdateActiveVidPnPresentPath(A);
}

static NTSTATUS APIENTRY TgGetScanLine(const HANDLE hAdapter, DXGKARG_GETSCANLINE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispGetScanLine(A);
}

static NTSTATUS APIENTRY TgStopCapture(const HANDLE hAdapter, const DXGKARG_STOPCAPTURE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetPalette(const HANDLE hAdapter, const DXGKARG_SETPALETTE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgSetPointerPosition(const HANDLE hAdapter, const DXGKARG_SETPOINTERPOSITION *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetPointerPosition(A);
}

static NTSTATUS APIENTRY TgSetPointerShape(const HANDLE hAdapter, const DXGKARG_SETPOINTERSHAPE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispSetPointerShape(A);
}

static NTSTATUS APIENTRY TgControlModeBehavior(const HANDLE hAdapter, DXGKARG_CONTROLMODEBEHAVIOR *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (A != NULL) {
        A->Satisfied.Value = 0;
        A->NotSatisfied.Value = A->Request.Value;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgUpdateMonitorLinkInfo(const HANDLE hAdapter, DXGKARG_UPDATEMONITORLINKINFO *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    DispUpdateMonitorLinkInfo(A);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY TgDisplayDetectControl(const HANDLE hAdapter, const DXGKARG_DISPLAYDETECTCONTROL *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispDisplayDetectControl(A);
}

static NTSTATUS APIENTRY TgQueryConnectionChange(const HANDLE hAdapter, DXGKARG_QUERYCONNECTIONCHANGE *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    return DispQueryConnectionChange(A);
}

static NTSTATUS APIENTRY TgQueryVidPnHWCapability(const HANDLE hAdapter, DXGKARG_QUERYVIDPNHWCAPABILITY *A)
{
    UNREFERENCED_PARAMETER(hAdapter);
    RtlZeroMemory(&A->VidPnHWCaps, sizeof(A->VidPnHWCaps));
    A->VidPnHWCaps.DriverRotation = 1u;
    A->VidPnHWCaps.DriverScaling  = 1u;
    A->VidPnHWCaps.DriverCloning  = 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS TgStopDeviceAndReleasePostDisplayOwnership(PVOID Ctx, D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
                                                           PDXGK_DISPLAY_INFORMATION Info)
{
    UNREFERENCED_PARAMETER(TargetId);
    LogPrint("StopDeviceAndReleasePostDisplayOwnership\n");
    DispGetPostInfo(Info);
    (void)TgStopDevice(Ctx);
    LogFlush();
    return STATUS_SUCCESS;
}

static NTSTATUS TgSystemDisplayEnable(PVOID Ctx, D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
                                      PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS Flags, UINT *Width, UINT *Height,
                                      D3DDDIFORMAT *Format)
{
    DXGK_DISPLAY_INFORMATION i;

    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(TargetId);
    UNREFERENCED_PARAMETER(Flags);
    DispSystemDisplayEnable();
    DispGetPostInfo(&i);
    *Width = i.Width;
    *Height = i.Height;
    *Format = D3DDDIFMT_X8R8G8B8;
    return STATUS_SUCCESS;
}

static VOID TgSystemDisplayWrite(PVOID Ctx, PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UNREFERENCED_PARAMETER(Ctx);
    DispSystemWrite(Src, W, H, Stride, X, Y);
}

DRIVER_INITIALIZE DriverEntry;

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    DRIVER_INITIALIZATION_DATA d;
    NTSTATUS st;

    LogOpen();
    LogPrint("==== Adreno 740 WDDM 2.7 KMD v2.19.23.0 (rotation hold + shared VSYNC fallback) ====\n");
    LogFlush();
    MsmInit();

    RtlZeroMemory(&d, sizeof(d));
    d.Version = DXGKDDI_INTERFACE_VERSION_WDDM2_7;
    d.DxgkDdiAddDevice = TgAddDevice;
    d.DxgkDdiStartDevice = TgStartDevice;
    d.DxgkDdiStopDevice = TgStopDevice;
    d.DxgkDdiRemoveDevice = TgRemoveDevice;
    d.DxgkDdiDispatchIoRequest = TgDispatchIoRequest;
    d.DxgkDdiInterruptRoutine = TgInterruptRoutine;
    d.DxgkDdiDpcRoutine = TgDpcRoutine;
    d.DxgkDdiQueryChildRelations = TgQueryChildRelations;
    d.DxgkDdiQueryChildStatus = TgQueryChildStatus;
    d.DxgkDdiQueryDeviceDescriptor = TgQueryDeviceDescriptor;
    d.DxgkDdiIsSupportedVidPn = TgIsSupportedVidPn;
    d.DxgkDdiRecommendFunctionalVidPn = TgRecommendFunctionalVidPn;
    d.DxgkDdiEnumVidPnCofuncModality = TgEnumVidPnCofuncModality;
    d.DxgkDdiSetVidPnSourceAddress = TgSetVidPnSourceAddress;
    d.DxgkDdiSetVidPnSourceVisibility = TgSetVidPnSourceVisibility;
    d.DxgkDdiCommitVidPn = TgCommitVidPn;
    d.DxgkDdiSetTimingsFromVidPn = TgSetTimingsFromVidPn;
    d.DxgkDdiSetTargetGamma = TgSetTargetGamma;
    d.DxgkDdiSetTargetContentType = TgSetTargetContentType;
    d.DxgkDdiSetTargetAnalogCopyProtection = TgSetTargetAnalogCopyProtection;
    d.DxgkDdiSetTargetAdjustedColorimetry = TgSetTargetAdjustedColorimetry;
    d.DxgkDdiSetTargetAdjustedColorimetry2 = TgSetTargetAdjustedColorimetry2;
    d.DxgkDdiUpdateActiveVidPnPresentPath = TgUpdateActiveVidPnPresentPath;
    d.DxgkDdiRecommendMonitorModes = TgRecommendMonitorModes;
    d.DxgkDdiRecommendVidPnTopology = TgRecommendVidPnTopology;
    d.DxgkDdiGetScanLine = TgGetScanLine;
    d.DxgkDdiStopCapture = TgStopCapture;
    d.DxgkDdiSetPalette = TgSetPalette;
    d.DxgkDdiSetPointerPosition = TgSetPointerPosition;
    d.DxgkDdiSetPointerShape = TgSetPointerShape;
    d.DxgkDdiQueryVidPnHWCapability = TgQueryVidPnHWCapability;
    d.DxgkDdiStopDeviceAndReleasePostDisplayOwnership = TgStopDeviceAndReleasePostDisplayOwnership;
    d.DxgkDdiSystemDisplayEnable = TgSystemDisplayEnable;
    d.DxgkDdiSystemDisplayWrite = TgSystemDisplayWrite;
    d.DxgkDdiSetPowerState = TgSetPowerState;
    d.DxgkDdiResetDevice = TgResetDevice;
    d.DxgkDdiUnload = TgUnload;
    d.DxgkDdiQueryInterface = TgQueryInterface;
    d.DxgkDdiQueryAdapterInfo = TgQueryAdapterInfo;
    d.DxgkDdiEscape = TgEscape;
    d.DxgkDdiCreateDevice = TgCreateDevice;
    d.DxgkDdiDestroyDevice = TgDestroyDevice;
    d.DxgkDdiCreateContext = TgCreateContext;
    d.DxgkDdiDestroyContext = TgDestroyContext;
    d.DxgkDdiCreateAllocation = TgCreateAllocation;
    d.DxgkDdiDestroyAllocation = TgDestroyAllocation;
    d.DxgkDdiDescribeAllocation = TgDescribeAllocation;
    d.DxgkDdiGetStandardAllocationDriverData = TgGetStandardAllocationDriverData;
    d.DxgkDdiOpenAllocation = TgOpenAllocation;
    d.DxgkDdiCloseAllocation = TgCloseAllocation;
    d.DxgkDdiRender = TgRender;
    d.DxgkDdiPresent = TgPresent;
    d.DxgkDdiPatch = TgPatch;
    d.DxgkDdiSubmitCommand = TgSubmitCommand;
    d.DxgkDdiSubmitCommandVirtual = TgSubmitCommandVirtual;
    d.DxgkDdiCreateProcess = TgCreateProcess;
    d.DxgkDdiDestroyProcess = TgDestroyProcess;
    d.DxgkDdiGetRootPageTableSize = TgGetRootPageTableSize;
    d.DxgkDdiSetRootPageTable = TgSetRootPageTable;
    d.DxgkDdiPreemptCommand = TgPreemptCommand;
    d.DxgkDdiBuildPagingBuffer = TgBuildPagingBuffer;
    d.DxgkDdiResetFromTimeout = TgResetFromTimeout;
    d.DxgkDdiRestartFromTimeout = TgRestartFromTimeout;
    d.DxgkDdiCollectDbgInfo = TgCollectDbgInfo;
    d.DxgkDdiQueryCurrentFence = TgQueryCurrentFence;
    d.DxgkDdiControlInterrupt = TgControlInterrupt;
    /* WDDM 2.7 IndependentVidPnVSyncControl=1 -> expose ControlInterrupt3 alongside ControlInterrupt2 */
    d.DxgkDdiControlInterrupt2 = TgControlInterrupt2;
    d.DxgkDdiControlInterrupt3 = TgControlInterrupt3;
    d.DxgkDdiValidateSubmitCommand = TgValidateSubmitCommand;
    d.DxgkDdiGetNodeMetadata = TgGetNodeMetadata;
    d.DxgkDdiCancelCommand = TgCancelCommand;
    d.DxgkDdiQueryEngineStatus = TgQueryEngineStatus;
    d.DxgkDdiResetEngine = TgResetEngine;
    d.DxgkDdiCalibrateGpuClock = TgCalibrateGpuClock;
    d.DxgkDdiSetStablePowerState = TgSetStablePowerState;
    d.DxgkDdiSetVirtualMachineData = TgSetVirtualMachineData;
    d.DxgkDdiQueryDiagnosticTypesSupport = TgQueryDiagnosticTypesSupport;
    d.DxgkDdiControlDiagnosticReporting = TgControlDiagnosticReporting;
    d.DxgkDdiCollectDiagnosticInfo = TgCollectDiagnosticInfo;
    d.DxgkDdiControlModeBehavior = TgControlModeBehavior;
    d.DxgkDdiUpdateMonitorLinkInfo = TgUpdateMonitorLinkInfo;
    d.DxgkDdiDisplayDetectControl = TgDisplayDetectControl;
    d.DxgkDdiQueryConnectionChange = TgQueryConnectionChange;
    d.DxgkDdiSetPowerComponentFState = TgSetPowerComponentFState;
    d.DxgkDdiPowerRuntimeControlRequest = TgPowerRuntimeControlRequest;
    d.DxgkDdiPowerRuntimeSetDeviceHandle = TgPowerRuntimeSetDeviceHandle;
    d.DxgkDdiGetMultiPlaneOverlayCaps = TgGetMultiPlaneOverlayCaps;
    d.DxgkDdiGetPostCompositionCaps = TgGetPostCompositionCaps;
    d.DxgkDdiCheckMultiPlaneOverlaySupport3 = TgCheckMultiPlaneOverlaySupport3;
    d.DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3 = TgSetVidPnSourceAddressWithMultiPlaneOverlay3;

    st = DxgkInitialize(DriverObject, RegistryPath, &d);
    LogPrint("DxgkInitialize -> %08x\n", st);
    return st;
}
