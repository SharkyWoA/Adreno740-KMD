/*
 * disp.c - WDDM 2.4 Display & 120 Hz Dual-DSI Scanout Engine for Xiaomi Pad 6S Pro (Adreno 740)
 *
 * Owns VidPN Source 0 / Target 0 (3048x2032 @ 120 Hz Dual-DSI IPS panel via
 * MDP_VIG0+VIG1 zero-copy direct scanout + dual KTZ8866A/B I2C backlight).
 * Supports both Direct Flip (DxgkDdiSetVidPnSourceAddress -> DispScanoutWork) and
 * Blt/Dirty-Rect Present (DxgkDdiPresent -> EngThread Blt/Fill -> DispPresentRects),
 * plus a 120 Hz periodic VSync timer notifying DXGK_INTERRUPT_CRTC_VSYNC.
 */
#include "adreno740.h"
#include "dp.h"
#include "dp_hw_core.h"
#include "disp_flip_sync.h"
#include "disp_rotate.h"
#include "disp_mpo.h"

#include "../mdp_scanout.h"
#define SHENG_FB_PA_DEFAULT   0xB8000000ULL
#define SHENG_FB_WIDTH        3048u
#define SHENG_FB_HEIGHT       2032u
#define SHENG_FB_PITCH        (SHENG_FB_WIDTH * 4u)

#define SHENG_PA_DISP_CC      0x0AF00000ULL
#define SHENG_SZ_DISP_CC      0x10000u
#define SHENG_CC_CORE_BCR     0x8000u
#define SHENG_CC_MDP_CBCR     0x800Cu
#define SHENG_CC_ESC0_CBCR    0x8038u
#define SHENG_CC_AHB_CBCR     0x80A4u
#define SHENG_CC_CORE_GDSCR   0x9000u
#define SHENG_CC_CFG_GDSCR    0x9004u

#define SHENG_DBV_MIN         0x0008u
#define SHENG_DBV_MAX         0x07FFu

static DXGKRNL_INTERFACE        g_DispDxgk;
static DXGK_DISPLAY_INFORMATION g_PostInfo;
static PVOID                    g_FbVa = NULL;
static PUCHAR                   g_ShadowVa = NULL;
static BOOLEAN                  g_ShadowDirty = TRUE;
static SIZE_T                   g_FbBytes = 0;
static KMUTEX                   g_ScanLock;
static BOOLEAN                  g_ScanLockInit = FALSE;
static KMUTEX                   g_BacklightLock;
static BOOLEAN                  g_BacklightLockInit = FALSE;
static KSPIN_LOCK               g_VsyncLock;
static KSPIN_LOCK               g_DirectFlipLock;
static BOOLEAN                  g_DispStarted = FALSE;
static BOOLEAN                  g_TimerResSet = FALSE;
static volatile LONG            g_VsyncEnabled = 0;
static volatile LONG            g_TargetHz = 120;
static volatile LONG            g_BrightnessPct = 73; /* Matches mainline ktz8866.c DEFAULT_BRIGHTNESS=1500/2047 */
static BOOLEAN                  g_LutActive = FALSE;
static BOOLEAN                  g_LastScanRgba = FALSE;
static ULONG                    g_LutR[256];
static ULONG                    g_LutG[256];
static ULONG                    g_LutB[256];
static ULONG                    g_LutRowBuf[4096];
static ULONG                    g_RotTile[32][32];
static volatile LONG            g_ActiveRotation = (LONG)D3DKMDT_VPPR_IDENTITY;
static UINT                     g_HwPanelHz = 0;
static ULONG                    g_ScanCount = 0;
static ULONG                    g_ScanWinCount = 0;
static ULONGLONG                g_ScanUsSum = 0;
static ULONG                    g_ScanUsMax = 0;
static ULONGLONG                g_ScanRowsSum = 0;
static volatile LONG            g_FlipCount = 0;
static A740_ALLOCATION * volatile g_FlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_FlipAddr = {0};
static PHYSICAL_ADDRESS         g_CommittedFlipAddr = {0};
static PHYSICAL_ADDRESS         g_LatchedFlipAddr = {0};
static volatile LONG            g_DirectFlipBusy = 0;
static PEX_TIMER                g_VsyncTimer = NULL;
static PEX_TIMER                g_DpVsyncTimer = NULL;
static volatile LONG            g_DpVsyncEnabled = 0;
static volatile LONGLONG        g_LastVsyncQpc = 0;
static KEVENT                   g_BrightKick;
static KEVENT                   g_BrightStop;
static PKTHREAD                 g_BrightThread = NULL;
static volatile LONG            g_TargetDbv = -1;
static volatile LONG            g_AppliedDbv = -1;
static KEVENT                   g_ScanKickEvent;
static KEVENT                   g_ScanStopEvent;
static PKTHREAD                 g_ScanThread = NULL;
static KEVENT                   g_CloneKickEvent;
static KEVENT                   g_CloneDoneEvent;
static KEVENT                   g_CloneStopEvent;
static PKTHREAD                 g_CloneThread = NULL;
static ULONG                    g_ScaleRowBuf2[4096];
static volatile LONG            g_ScanPending = 0;
static KDPC                     g_ScanDpc;
static volatile UCHAR          *g_MdpVa = NULL;
static volatile UCHAR          *g_DispCcVa = NULL;
static volatile UCHAR          *g_AppsSmmuVa = NULL;
static ULONG                    g_MdssSmmuCbOff = 0u;
static ULONG                    g_MdssSmmuSlotCnt = 0u;
static ULONG                    g_MdssSmmuSlots[8];
static ULONG                    g_MdssSmmuOrigS2cr[8];
static BOOLEAN                  g_MdssSmmuAllocatedSmr[8];
static BOOLEAN                  g_MdssSmmuAttempted = FALSE;
static BOOLEAN                  g_MdssSmmuActive = FALSE;
static volatile LONG            g_MdssSmmuStage1 = 0;
static KMUTEX                   g_MdssIovaLock;
static BOOLEAN                  g_MdssIovaLockInit = FALSE;
static ULONGLONG               *g_MdssL1Va = NULL;
static ULONGLONG                g_MdssL1Pa = 0ULL;
static ULONGLONG               *g_MdssL2Va = NULL;
static ULONGLONG                g_MdssL2Pa = 0ULL;

#define MDSS_IOVA_BASE          0x40000000u
#define MDSS_IOVA_SLOTS         64u
#define MDSS_L2_TOTAL_ENTRIES   512u                    /* 512 x 2 MiB L2 entries = 1 GiB aperture 0x40000000..0x7FFFFFFF */
#define MDSS_L2_SHIFT           21u                     /* 2 MiB per L2 entry */
#define MDSS_IOVA_SLOT_BYTES    (32u << MDSS_L2_SHIFT)  /* Max 64 MiB per allocation */
#define MDSS_L2_PER_SLOT        32u                     /* Max 32 x 2 MiB L2 entries per allocation */
#define MDSS_PTE_L1_BLOCK_NC    0x0060000000000641ULL   /* 1 GiB Block: UXN|PXN AF=1 SH=OSH AP=RW MAIR0[0]=0x44(NC) */
#define MDSS_PTE_L3_PAGE_NC     0x0060000000000643ULL   /* 4 KiB Page:  UXN|PXN AF=1 SH=OSH AP=RW MAIR0[0]=0x44(NC) */
#define MDSS_PTE_L3_PAGE_WB     0x0060000000000747ULL   /* 4 KiB Page:  UXN|PXN AF=1 SH=ISH AP=RW MAIR0[1]=0xFF(WB) */
#define MDSS_SMMU_TCR_39B_NC    0x80802019u             /* EPD1=1, TG0=4K, SH0=OSH, ORGN0=NC, IRGN0=NC, T0SZ=25 (39b VA) */
#define MDSS_SMMU_TCR2_36B      0x00038011u             /* SEP=UPSTREAM, AS=16b, PASIZE=36b (64 GiB PA) */
#define MDSS_SMMU_SCTLR_S1      0x00001167u             /* ASIDPNE|HUPCF|CFIE|CFRE|AFE|TRE|M=1 (CFCFG=0 no stall) */

typedef struct _MDSS_IOVA_SLOT {
    BOOLEAN    InUse;
    ULONG      StartL2;
    ULONG      L3Count;
    ULONGLONG *L3Va[MDSS_L2_PER_SLOT];
} MDSS_IOVA_SLOT;

static MDSS_IOVA_SLOT           g_MdssSlots[MDSS_IOVA_SLOTS];
static UCHAR                    g_MdssL2Used[MDSS_L2_TOTAL_ENTRIES];
static ULONG                    g_DirectFlipCount = 0;
static ULONGLONG                g_LastDirectPa = 0;
static BOOLEAN                  g_ZeroCopyHwVerified = FALSE;

#define PA_APPS_SMMU            0x15000000ULL
#define SZ_APPS_SMMU            0x00100000u
static ULONG                    g_LeftSsppOff = DPU_SSPP_VIG0_OFFSET;
static ULONG                    g_RightSsppOff = DPU_SSPP_VIG1_OFFSET;
static ULONG                    g_OrigLeftUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_OrigRightUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_CurLeftUnpack = DPU_SSPP_UNPACK_BGRA;
static ULONG                    g_CurRightUnpack = DPU_SSPP_UNPACK_BGRA;
static BOOLEAN                  g_OrigUnpackValid = FALSE;
static ULONG                    g_OrigLm0Op = 0u;
static ULONG                    g_OrigLm1Op = (1u << 31);
static BOOLEAN                  g_OrigLmValid = FALSE;
static ULONG                    g_ActiveCtlOff = DPU_CTL0_OFFSET;
static ULONG                    g_ActiveFlushMask = DPU_FLUSH_DUAL_VIG;
static BOOLEAN                  g_RightUsesSrcXy = FALSE;
static BOOLEAN                  g_IntfTimingValid = FALSE;
static ULONG                    g_IntfVtotal = 2198u;
static volatile LONG            g_DisplayBlank = 0;
static volatile LONG            g_FreezeInFb = 0;
static volatile LONGLONG        g_ModeSwitchUntilQpc = 0;
static volatile LONG            g_DfpsHoldLogCnt = 0;

static BOOLEAN DispIsSampledBlack(A740_ALLOCATION *Al)
{
    PUCHAR src;
    ULONG srcPitch, w, h;
    if (Al == NULL) {
        return TRUE;
    }
    src = AllocPixels(Al);
    if (src == NULL) {
        return FALSE; /* cannot inspect -> do not block */
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    w = g_PostInfo.Width;
    h = g_PostInfo.Height;
    if (Al->Desc.width != 0 && Al->Desc.width < w) w = Al->Desc.width;
    if (Al->Desc.height != 0 && Al->Desc.height < h) h = Al->Desc.height;
    if ((srcPitch / 4u) < w) w = srcPitch / 4u;
    if ((ULONG)(Al->Size / srcPitch) < h) h = (ULONG)(Al->Size / srcPitch);
    if (w < 16u || h < 16u) {
        return FALSE;
    }
    for (ULONG iy = 1u; iy <= 4u; iy++) {
        ULONG y = (h * iy) / 5u;
        const ULONG *row = (const ULONG *)(src + (SIZE_T)y * srcPitch);
        for (ULONG ix = 1u; ix <= 4u; ix++) {
            ULONG x = (w * ix) / 5u;
            if ((row[x] & 0x00FFFFFFu) != 0u) {
                return FALSE;
            }
        }
    }
    return TRUE;
}
static volatile LONG            g_MpoActive = 0;

/* Mainline Linux dpu_hw_intf.c & SM8550 DPU 9.0 / DSI 6G v2.7.0 verified register offsets */
#define DPU_INTF_TIMING_EN          0x000u
#define DPU_INTF_HSYNC_CTL          0x008u
#define DPU_INTF_VSYNC_PERIOD_F0    0x00Cu
#define DPU_INTF_VSYNC_PULSE_W_F0   0x014u
#define DPU_INTF_UNDERFLOW_COLOR    0x018u
#define DPU_INTF_DISPLAY_V_START_F0 0x01Cu
#define DPU_INTF_DISPLAY_V_END_F0   0x024u
#define DPU_INTF_FRAME_UNDERRUN_CNT 0x03Cu
#define DPU_INTF_FRAME_LINE_CNT_EN  0x0A8u
#define DPU_INTF_FRAME_COUNT_REG    0x0ACu
#define DPU_INTF_LINE_COUNT_REG     0x0B0u
#define DPU_INTF_PROG_FETCH_START   0x170u
#define DPU_CTL_INTF_FLUSH          0x110u

#define PA_DSI0_BASE                0x0AE94000ULL
#define PA_DSI1_BASE                0x0AE96000ULL
#define SZ_DSI_CTRL                 0x400u
/* SM8550 DSI 6G v2.7.0 (HW_VERSION at 0x000, all other regs shifted +0x4 vs DSIv2) */
#define DSI6G_CTRL                  0x0004u
#define DSI6G_STATUS                0x0008u
#define DSI6G_FIFO_STATUS           0x000Cu
#define DSI6G_VID_TOTAL             0x002Cu
#define DSI6G_CMD_DMA_CTRL          0x003Cu
#define DSI6G_DMA_CMD_LENGTH        0x004Cu
#define DSI6G_TRIG_CTRL             0x0084u
#define DSI6G_CMD_DMA_SW_TRIGGER    0x0090u
#define DSI6G_DMA_SCHEDULE_CTRL     0x0100u
#define DSI6G_DMA_SCHEDULE_CTRL2    0x0104u
#define DSI6G_INT_CTRL              0x0110u
#define DSI6G_TPG_CTRL              0x015Cu
#define DSI6G_TPG_CMD_DMA_INIT_VAL  0x017Cu
#define DSI6G_TPG_DMA_FIFO_STATUS   0x01DCu
#define DSI6G_TIMING_FLUSH          0x01E4u
#define DSI6G_TIMING_DB_MODE        0x01E8u
#define DSI6G_TPG_DMA_FIFO_RESET    0x01ECu

static ULONG g_IntfBootHtotal = 752u;
static ULONG g_IntfBootVtotal = 2198u;

static BOOLEAN DispHwSetRefreshHz(UINT Hz);
static VOID DispDpScanoutWork(VOID);
static VOID DispDpPipelineDisable(VOID);
static BOOLEAN DispDpEnsureStaging(UINT W, UINT H);
static BOOLEAN DispDpEnsureCloneBack(UINT W, UINT H);
static VOID DispDpFreeCloneBack(VOID);
static VOID DispDpResetCloneSwapState(VOID);
static ULONG DispDpWaitCloneFlipLatch(VOID);
static VOID DispDpFreeStaging(VOID);
static BOOLEAN DispDpPipelineEnable(const A740_DP_TIMING *Timing);
static VOID DispDpMakeMdpIo(A740_DP_HW_IO *io);
static volatile LONG            g_MpoPlaneCount = 0;
static volatile ULONGLONG       g_MpoPresentIds[4] = { 0, 0, 0, 0 };
static volatile ULONG           g_MpoLayerIds[4] = { 0, 1, 2, 3 };
static volatile LONG64          g_MpoPendingPresentId = 0;
static volatile LONG64          g_MpoCommittedPresentId = 0;
static volatile LONG64          g_MpoLatchedPresentId = 0;
static volatile LONG            g_MpoSeqGen = 0;
static volatile LONG            g_MpoFlushPendingSeq = 0;
static volatile LONG            g_MpoPendingTicks = 0;
static volatile LONG            g_MpoFlushFrameCount = 0;
static volatile LONG            g_MpoFlushNeedsHwCheck = 0;

/* Target 0 Hardware MPO3 + Independent Flip per-layer state (0..3, lock-free DIRQL-safe) */
typedef struct _A740_MPO_LAYER_STATE {
    BOOLEAN          Enabled;
    BOOLEAN          Touched;
    A740_ALLOCATION *Alloc;
    PHYSICAL_ADDRESS SegAddr;
    ULONGLONG        PresentId;
    RECT             SrcRect;
    RECT             DstRect;
    RECT             ClipRect;
    BOOLEAN          HasClipRect;
    ULONG            Rotation;
    ULONG            AlphaBlend;
    ULONG            FlipFlags;
    ULONG            ColorSpace;
    ULONG            InputFlags;
} A740_MPO_LAYER_STATE;

typedef struct _A740_MPO_LAYER_LATCH {
    volatile LONG    Active;
    volatile LONG64  CommittedPresentId;
    volatile LONG64  LatchedPresentId;
    volatile LONG    FlushPendingSeq;
    volatile LONG    FlushFrameCount;
    volatile LONG    FlushMask;
    volatile LONG    PendingTicks;
    volatile LONG    NeedsHwCheck;
} A740_MPO_LAYER_LATCH;

static A740_MPO_LAYER_STATE     g_MpoLayers[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoLayerSeq = 0;      /* Seqlock: odd=writer active, even=stable */
static volatile LONG            g_MpoLastCommittedSeq = 0; /* Last g_MpoLayerSeq committed to DPU9 HW */
static A740_MPO_LAYER_LATCH     g_MpoLayerLatch[DPU9_MPO_MAX_PLANES];
static A740_BO * volatile       g_MpoActiveScanBo[DPU9_MPO_MAX_PLANES];  /* BO currently scanned out by DPU9 */
static A740_BO * volatile       g_MpoPendingScanBo[DPU9_MPO_MAX_PLANES]; /* BO armed in CTL_FLUSH awaiting VBlank */
static volatile LONG            g_MpoActiveScanOwnerAsid[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoPendingScanOwnerAsid[DPU9_MPO_MAX_PLANES];
static volatile LONG            g_MpoScanReleased = 0;
static volatile LONG            g_MpoScanWaitHits = 0;
static volatile LONG            g_MpoScanWaiters = 0;
static volatile LONG            g_MpoScanWaitSkipped = 0;
static volatile LONG            g_MpoScanWaitTimeouts = 0;
static volatile LONG            g_MpoBusyFlushWaits = 0;
static KEVENT                   g_MpoScanReleaseEvt;
static BOOLEAN                  g_MpoScanReleaseEvtInit = FALSE;
static PEX_TIMER                g_MpoScanWaitTimer = NULL;
static KEVENT                   g_MpoFlushEvt;
static BOOLEAN                  g_MpoFlushEvtInit = FALSE;
static PEX_TIMER                g_MpoFlushTimer = NULL;
static A740_MPO_FRAME_PLAN      g_ActiveMpoPlan;        /* Guarded by g_DirectFlipBusy */
static ULONG                    g_MpoHwCommitCount = 0u;
static ULONG                    g_MpoFastIflipCount = 0u;
static ULONG                    g_MpoMultiPlaneCommitCount = 0u;
static BOOLEAN                  DispIsTarget0CloneMode(VOID);
static BOOLEAN                  DispIsTarget0ScaledMode(VOID);
static BOOLEAN                  DispTryImmediateMpoCommit(LONG SnapSeq);
static BOOLEAN                  DispCommitMpoSnapshotPassive(VOID);

/* Active VidPN topology mapping: which VidPnSourceId drives each VidPnTargetId (-1 = inactive) */
static volatile LONG            g_Tgt0SrcId = 0;
static volatile LONG            g_Tgt1SrcId = -1;
static volatile LONG            g_SrcWidth[2] = { SHENG_FB_WIDTH, 0 };
static volatile LONG            g_SrcHeight[2] = { SHENG_FB_HEIGHT, 0 };
static volatile LONG            g_PostCommitDiag = 0;
static ULONG                    g_ScaleRowBuf[4096];
static ULONG                    g_ScaleSrcRowBuf[4096];
static ULONG                    g_ScaleXMap[4096];
static ULONG                    g_ScaleXMapDp[4096];
static ULONG                    g_CloneShadowW = 0u;
static ULONG                    g_CloneShadowH = 0u;
static BOOLEAN                  g_CloneLastLut = FALSE;
static ULONGLONG                g_CloneUsSum = 0ULL;
static ULONG                    g_CloneUsCount = 0u;
static ULONG                    g_DpCurUnpack = DPU9_UNPACK_BGRX;
static ULONG                    g_DpZeroCopyCount = 0u;

/* Independent Target 1 state (External DP on DPU 9.0 VIG2[+VIG3]->LM2[+LM3]->PP2[+PP3]->[MERGE3D_1]->INTF_0->CTL_2) */
static A740_ALLOCATION * volatile g_DpFlipAlloc = NULL;
static PHYSICAL_ADDRESS         g_DpFlipAddr = { 0 };
static PHYSICAL_ADDRESS         g_DpCommittedAddr = { 0 };
static PHYSICAL_ADDRESS         g_DpLatchedAddr = { 0 };
static volatile LONG            g_DpActive = 0;
static volatile LONG            g_DpActiveDualLm = 0;
static volatile LONG            g_DpVisible = 1;
static volatile LONG            g_VsyncEnabledSrc[2] = { 0, 0 };
static volatile LONG            g_DpScanPending = 0;
static volatile LONG            g_DpMpoActive = 0;
static volatile LONG            g_DpMpoPlaneCount = 0;
static volatile LONG            g_DpMpoFlipCount = 0;
static volatile ULONGLONG       g_DpMpoPresentIds[4] = { 0, 0, 0, 0 };
static volatile ULONG           g_DpMpoLayerIds[4] = { 0, 1, 2, 3 };
static volatile LONG64          g_DpMpoPendingPresentId = 0;
static volatile LONG64          g_DpMpoCommittedPresentId = 0;
static volatile LONG64          g_DpMpoLatchedPresentId = 0;
static volatile LONG            g_DpMpoSeqGen = 0;
static volatile LONG            g_DpMpoFlushPendingSeq = 0;
static volatile LONG            g_DpMpoPendingTicks = 0;
static volatile LONG            g_DpMpoFlushFrameCount = 0;
static volatile LONG            g_DpMpoFlushNeedsHwCheck = 0;
static A740_BO * volatile       g_DpActiveScanBo = NULL;  /* BO currently scanned out by DPU9 VIG2/VIG3 (DP) */
static A740_BO * volatile       g_DpPendingScanBo = NULL; /* BO armed in CTL2_FLUSH awaiting DP INTF_0 VBlank */
static volatile LONG            g_DpActiveScanOwnerAsid = 0;
static volatile LONG            g_DpPendingScanOwnerAsid = 0;
static ULONG                    g_DpScanCount = 0;
static volatile LONG            g_DpDirectFlipBusy = 0;
static A740_DP_TIMING           g_DpCommitTiming;
static PMDL                     g_DpStagingMdl = NULL;
static PVOID                    g_DpStagingVa = NULL;
static ULONGLONG                g_DpStagingPa = 0ULL;
static SIZE_T                   g_DpStagingBytes = 0u;
static ULONG                    g_DpStagingPitch = 0u;
static BOOLEAN                  g_DpStagingScattered = FALSE;
/* Second DP staging buffer allocated lazily in Clone/scaled staging mode for tear-free
 * VSync-latched double-buffered ping-pong flips on DPU9 INTF_0 (0 B overhead otherwise). */
static PMDL                     g_DpCloneBackMdl = NULL;
static PVOID                    g_DpCloneBackVa = NULL;
static ULONGLONG                g_DpCloneBackPa = 0ULL;
static SIZE_T                   g_DpCloneBackBytes = 0u;
static ULONG                    g_DpCloneBackPitch = 0u;
static BOOLEAN                  g_DpCloneBackScattered = FALSE;
static ULONG                    g_DpCloneFrontIdx = 0u;
static BOOLEAN                  g_DpCloneSlotValid[2] = { FALSE, FALSE };
static BOOLEAN                  g_DpCloneFlipPending = FALSE;
static ULONG                    g_DpCloneFlipFrame = 0u;
static ULONG                    g_DpClonePrevDirty[128]; /* 4096-row dirty bitmask from previous Clone frame */
static ULONGLONG                g_DpLastDirectPa = 0ULL;
static ULONG                    g_DpLastScaledSrcW = 0u;
static ULONG                    g_DpLastScaledSrcH = 0u;
static ULONG                    g_Tgt0LastScaledSrcW = 0u;
static ULONG                    g_Tgt0LastScaledSrcH = 0u;

static VOID DispExitLowPower(VOID);
static VOID DispEnterLowPower(VOID);

/* Mainline Linux ktz8866.c BACKLIGHT_SCALE_LINEAR mapping (100..2047):
 * Xiaomi Pad 6S Pro ABL already configures dual KTZ8866A/B in hardware exponential mode
 * (BL_CFG1 bit 3 BLED_MAP=0), so 11-bit DBV is perceptually linear — passing linear
 * 100..2047 prevents double-exponential collapse across the left half of the slider
 * (0% = 100 dim-readable, 50% = 1074, boot default 73% = 1521 ~ DEFAULT_BRIGHTNESS 1500, 100% = 2047). */
static const USHORT g_PctToDbv[101] = {
     100u,  119u,  139u,  158u,  178u,  197u,  217u,  236u,  256u,  275u,
     295u,  314u,  334u,  353u,  373u,  392u,  412u,  431u,  450u,  470u,
     489u,  509u,  528u,  548u,  567u,  587u,  606u,  626u,  645u,  665u,
     684u,  704u,  723u,  743u,  762u,  781u,  801u,  820u,  840u,  859u,
     879u,  898u,  918u,  937u,  957u,  976u,  996u, 1015u, 1035u, 1054u,
    1074u, 1093u, 1112u, 1132u, 1151u, 1171u, 1190u, 1210u, 1229u, 1249u,
    1268u, 1288u, 1307u, 1327u, 1346u, 1366u, 1385u, 1405u, 1424u, 1443u,
    1463u, 1482u, 1502u, 1521u, 1541u, 1560u, 1580u, 1599u, 1619u, 1638u,
    1658u, 1677u, 1697u, 1716u, 1736u, 1755u, 1774u, 1794u, 1813u, 1833u,
    1852u, 1872u, 1891u, 1911u, 1930u, 1950u, 1969u, 1989u, 2008u, 2028u,
    2047u
};

static __inline ULONG MmioR32(volatile UCHAR *Base, ULONG Off)
{
    ULONG v;
    __dmb(_ARM64_BARRIER_SY);
    v = *(volatile ULONG *)(Base + Off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline VOID MmioW32(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
    __dmb(_ARM64_BARRIER_SY);
    *(volatile ULONG *)(Base + Off) = Val;
    __dmb(_ARM64_BARRIER_SY);
}

static BOOLEAN IsG116GateOpen(volatile UCHAR *Cc, BOOLEAN RequireEsc0)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    if ((coreBcr & 1u) != 0u ||
        (mdpCbcr & 0x80000001u) != 1u ||
        (ahbCbcr & 0x80000001u) != 1u ||
        (gdscr & 0x80000007u) != 0x80000000u ||
        (cfgGdscr & 0x00018000u) != 0x00010000u) {
        LogPrint("disp: G116Gate CLOSED (bcr=%08x mdp=%08x ahb=%08x gdsc=%08x cfg=%08x)\n",
                 coreBcr, mdpCbcr, ahbCbcr, gdscr, cfgGdscr);
        return FALSE;
    }
    if (RequireEsc0) {
        ULONG escCbcr = MmioR32(Cc, SHENG_CC_ESC0_CBCR);
        if ((escCbcr & 0x80000001u) != 1u) {
            LogPrint("disp: ESC0 gate CLOSED (esc0=%08x)\n", escCbcr);
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN IsG116GateOpenQuiet(volatile UCHAR *Cc)
{
    ULONG coreBcr  = MmioR32(Cc, SHENG_CC_CORE_BCR);
    ULONG mdpCbcr  = MmioR32(Cc, SHENG_CC_MDP_CBCR);
    ULONG ahbCbcr  = MmioR32(Cc, SHENG_CC_AHB_CBCR);
    ULONG gdscr    = MmioR32(Cc, SHENG_CC_CORE_GDSCR);
    ULONG cfgGdscr = MmioR32(Cc, SHENG_CC_CFG_GDSCR);

    return ((coreBcr & 1u) == 0u &&
            (mdpCbcr & 0x80000001u) == 1u &&
            (ahbCbcr & 0x80000001u) == 1u &&
            (gdscr & 0x80000007u) == 0x80000000u &&
            (cfgGdscr & 0x00018000u) == 0x00010000u) ? TRUE : FALSE;
}

static uint32_t DispMpoMmioRd32(void *ctx, uint32_t mdp_off)
{
    volatile UCHAR *mdp = (volatile UCHAR *)ctx;
    return (mdp != NULL) ? (uint32_t)MmioR32(mdp, mdp_off) : 0u;
}

static void DispMpoMmioWr32(void *ctx, uint32_t mdp_off, uint32_t val)
{
    volatile UCHAR *mdp = (volatile UCHAR *)ctx;
    if (mdp != NULL) {
        MmioW32(mdp, mdp_off, val);
    }
}

static VOID DispMpoMakeHwIo(A740_MPO_HW_IO *io)
{
    io->ctx  = (void *)g_MdpVa;
    io->rd32 = DispMpoMmioRd32;
    io->wr32 = DispMpoMmioWr32;
}

/* Must be called with g_DirectFlipBusy held.
 * Returns TRUE if g_ActiveMpoPlan differs from plain 2-pipe linear RGB VIG0+VIG1 scanout. */
static BOOLEAN DispMpoNeedsSinglePlaneReconfig(VOID)
{
    if (!g_ActiveMpoPlan.valid) {
        return FALSE;
    }
    if (g_ActiveMpoPlan.stage_count > 1u ||
        g_ActiveMpoPlan.fetch_pipe_active != ((1u << 16) | (1u << 17)) ||
        g_ActiveMpoPlan.pipe_count != 2u) {
        return TRUE;
    }
    if (g_ActiveMpoPlan.pipes[0].pipe_id != A740_PIPE_VIG0 ||
        g_ActiveMpoPlan.pipes[1].pipe_id != A740_PIPE_VIG1 ||
        g_ActiveMpoPlan.pipes[0].is_yuv || g_ActiveMpoPlan.pipes[1].is_yuv ||
        g_ActiveMpoPlan.pipes[0].scaler_en || g_ActiveMpoPlan.pipes[1].scaler_en) {
        return TRUE;
    }
    return FALSE;
}

/* Must be called with g_DirectFlipBusy held (or at HIGH_LEVEL in BugCheck).
 * Atomically restores Target 0 to single-plane full-screen VIG0+VIG1 and unstages DMA0..5. */
static VOID DispMpoRestoreSinglePlaneLocked(ULONG FbPa, ULONG Pitch, ULONG Format)
{
    ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    if (g_MdpVa == NULL) {
        return;
    }
    if (DispMpoNeedsSinglePlaneReconfig()) {
        A740_MPO_FRAME_PLAN spPlan;
        A740_MPO_HW_IO io;
        DispMpoMakeHwIo(&io);
        a740_mpo_build_single_plane_plan(panelW, panelH, Format, Pitch, FbPa,
                                         g_RightUsesSrcXy ? 1u : 0u, &spPlan);
        a740_mpo_commit_plan(&io, &spPlan, &g_ActiveMpoPlan, g_OrigLm0Op, g_OrigLm1Op, NULL);
        g_ActiveMpoPlan = spPlan;
        g_CurLeftUnpack = spPlan.pipes[0].src_unpack;
        g_CurRightUnpack = spPlan.pipes[1].src_unpack;
        return;
    }
    {
        ULONG rightPa = g_RightUsesSrcXy ? FbPa : (FbPa + mdp_compute_dual_dsi_right_offset(panelW, 4u));
        ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Format, g_OrigLeftUnpack);
        ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Format, g_OrigRightUnpack);
        if (g_CurLeftUnpack != wantLeftUnpack || g_CurRightUnpack != wantRightUnpack) {
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantLeftUnpack);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantRightUnpack);
            g_CurLeftUnpack = wantLeftUnpack;
            g_CurRightUnpack = wantRightUnpack;
        }
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, FbPa);
        MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, Pitch);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, rightPa);
        MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, Pitch);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
        RtlZeroMemory(&g_ActiveMpoPlan, sizeof(g_ActiveMpoPlan));
    }
}

static VOID DispRevertToSplashFbEx(BOOLEAN WaitLatch, A740_ALLOCATION *ExpectedAlloc)
{
    BOOLEAN reverted = FALSE;
    if (g_MdpVa != NULL && g_LastDirectPa != 0ULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
            KeStallExecutionProcessor(1u);
        }
        if (g_LastDirectPa != 0ULL &&
            (ExpectedAlloc == NULL ||
             InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL) == ExpectedAlloc)) {
            DispMpoRestoreSinglePlaneLocked(fbPa, g_PostInfo.Pitch, D3DDDIFMT_X8R8G8B8);
            g_LastDirectPa = 0ULL;
            if (ExpectedAlloc == NULL) {
                g_ShadowDirty = TRUE;
            }
            reverted = TRUE;
        }
        InterlockedExchange(&g_DirectFlipBusy, 0);
        /* Wait >1 VSync (8.33 ms @ 120 Hz) so DPU9 latches splash FB before caller frees/unmaps old BO */
        if (WaitLatch && reverted && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            LARGE_INTEGER latchDelay;
            latchDelay.QuadPart = -100000LL; /* 10 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &latchDelay);
        }
    }
}

static VOID DispRevertToSplashFb(VOID)
{
    DispRevertToSplashFbEx(TRUE, NULL);
}

static VOID DispMdssFreePageTables(VOID)
{
    InterlockedExchange(&g_MdssSmmuStage1, 0);
    for (ULONG s = 0u; s < MDSS_IOVA_SLOTS; s++) {
        for (ULONG k = 0u; k < g_MdssSlots[s].L3Count && k < MDSS_L2_PER_SLOT; k++) {
            if (g_MdssSlots[s].L3Va[k] != NULL) {
                MmFreeContiguousMemorySpecifyCache(g_MdssSlots[s].L3Va[k], PAGE_SIZE, MmWriteCombined);
                g_MdssSlots[s].L3Va[k] = NULL;
            }
        }
        g_MdssSlots[s].InUse = FALSE;
        g_MdssSlots[s].StartL2 = 0u;
        g_MdssSlots[s].L3Count = 0u;
    }
    RtlZeroMemory(g_MdssL2Used, sizeof(g_MdssL2Used));
    if (g_MdssL2Va != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_MdssL2Va, PAGE_SIZE, MmWriteCombined);
        g_MdssL2Va = NULL;
        g_MdssL2Pa = 0ULL;
    }
    if (g_MdssL1Va != NULL) {
        MmFreeContiguousMemorySpecifyCache(g_MdssL1Va, PAGE_SIZE, MmWriteCombined);
        g_MdssL1Va = NULL;
        g_MdssL1Pa = 0ULL;
    }
}

static VOID DispMdssCbTlbiAllLocked(VOID)
{
    if (g_AppsSmmuVa == NULL || g_MdssSmmuCbOff == 0u) return;
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x618u, 0u);          /* CB_S1_TLBIALL */
    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x7F0u, 0xFFFFFFFFu); /* CB_TLBSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x7F4u) & 1u) == 0u) break;
    }
}

BOOLEAN DispMdssSmmuStage1Active(VOID)
{
    return (BOOLEAN)(InterlockedCompareExchange(&g_MdssSmmuStage1, 0, 0) != 0);
}

static ULONG DispMdssMapMdl(PMDL Mdl, SIZE_T Size, BOOLEAN Coherent)
{
    PPFN_NUMBER pfns;
    SIZE_T pageCount;
    ULONG l3Count, slot = MDSS_IOVA_SLOTS;
    ULONGLONG *l3Vas[MDSS_L2_PER_SLOT];
    ULONGLONG  l3Pas[MDSS_L2_PER_SLOT];
    ULONGLONG  pteAttr = Coherent ? MDSS_PTE_L3_PAGE_WB : MDSS_PTE_L3_PAGE_NC;
    PHYSICAL_ADDRESS lo, hi, bound;

    if (!DispMdssSmmuStage1Active() || !g_MdssIovaLockInit || g_MdssL2Va == NULL ||
        Mdl == NULL || Size == 0u || Size > MDSS_IOVA_SLOT_BYTES ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return 0u;
    }
    pageCount = ROUND_TO_PAGES(Size) / PAGE_SIZE;
    l3Count = (ULONG)((pageCount + 511u) / 512u);
    if (pageCount == 0u || l3Count == 0u || l3Count > MDSS_L2_PER_SLOT) {
        return 0u;
    }
    pfns = MmGetMdlPfnArray(Mdl);
    if (pfns == NULL) {
        return 0u;
    }

    lo.QuadPart = 0;
    hi.QuadPart = A740_SMMU_PA_LIMIT;
    bound.QuadPart = 0;
    RtlZeroMemory(l3Vas, sizeof(l3Vas));
    RtlZeroMemory(l3Pas, sizeof(l3Pas));

    for (ULONG k = 0u; k < l3Count; k++) {
        ULONGLONG *pt = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        if (pt == NULL) {
            for (ULONG j = 0u; j < k; j++) {
                MmFreeContiguousMemorySpecifyCache(l3Vas[j], PAGE_SIZE, MmWriteCombined);
            }
            return 0u;
        }
        PHYSICAL_ADDRESS ptPa = MmGetPhysicalAddress(pt);
        if (ptPa.QuadPart == 0 || (ULONGLONG)ptPa.QuadPart >= 0x1000000000ULL) {
            MmFreeContiguousMemorySpecifyCache(pt, PAGE_SIZE, MmWriteCombined);
            for (ULONG j = 0u; j < k; j++) {
                MmFreeContiguousMemorySpecifyCache(l3Vas[j], PAGE_SIZE, MmWriteCombined);
            }
            return 0u;
        }
        RtlZeroMemory(pt, PAGE_SIZE);
        SIZE_T basePage = (SIZE_T)k * 512u;
        SIZE_T endPage = basePage + 512u;
        if (endPage > pageCount) endPage = pageCount;
        for (SIZE_T p = basePage; p < endPage; p++) {
            pt[p - basePage] = (((ULONGLONG)pfns[p]) << PAGE_SHIFT) | pteAttr;
        }
        l3Vas[k] = pt;
        l3Pas[k] = (ULONGLONG)ptPa.QuadPart;
    }
    KeMemoryBarrier();

    ULONG startL2 = MDSS_L2_TOTAL_ENTRIES;
    KeWaitForSingleObject(&g_MdssIovaLock, Executive, KernelMode, FALSE, NULL);
    if (DispMdssSmmuStage1Active() && g_MdssL2Va != NULL) {
        for (ULONG s = 0u; s < MDSS_IOVA_SLOTS; s++) {
            if (!g_MdssSlots[s].InUse) {
                slot = s;
                break;
            }
        }
        if (slot < MDSS_IOVA_SLOTS) {
            /* First-fit contiguous run of l3Count 2-MiB L2 entries inside 1 GiB aperture */
            ULONG run = 0u;
            for (ULONG idx = 0u; idx < MDSS_L2_TOTAL_ENTRIES; idx++) {
                if (g_MdssL2Used[idx] == 0u) {
                    run++;
                    if (run == l3Count) {
                        startL2 = idx + 1u - l3Count;
                        break;
                    }
                } else {
                    run = 0u;
                }
            }
            if (startL2 < MDSS_L2_TOTAL_ENTRIES) {
                g_MdssSlots[slot].InUse = TRUE;
                g_MdssSlots[slot].StartL2 = startL2;
                g_MdssSlots[slot].L3Count = l3Count;
                for (ULONG k = 0u; k < l3Count; k++) {
                    g_MdssL2Used[startL2 + k] = 1u;
                    g_MdssSlots[slot].L3Va[k] = l3Vas[k];
                    g_MdssL2Va[startL2 + k] = l3Pas[k] | 0x3ULL;
                }
                KeMemoryBarrier();
                DispMdssCbTlbiAllLocked();
            } else {
                slot = MDSS_IOVA_SLOTS;
            }
        }
    }
    KeReleaseMutex(&g_MdssIovaLock, FALSE);

    if (slot >= MDSS_IOVA_SLOTS) {
        for (ULONG k = 0u; k < l3Count; k++) {
            MmFreeContiguousMemorySpecifyCache(l3Vas[k], PAGE_SIZE, MmWriteCombined);
        }
        return 0u;
    }
    return MDSS_IOVA_BASE + (startL2 << MDSS_L2_SHIFT);
}

VOID DispMdssUnmapIova(ULONG Iova)
{
    ULONGLONG *toFree[MDSS_L2_PER_SLOT];
    ULONG freeCount = 0u;

    if (Iova < MDSS_IOVA_BASE || !g_MdssIovaLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    ULONG offset = Iova - MDSS_IOVA_BASE;
    if ((offset & ((1u << MDSS_L2_SHIFT) - 1u)) != 0u) {
        return;
    }
    ULONG startL2 = offset >> MDSS_L2_SHIFT;
    if (startL2 >= MDSS_L2_TOTAL_ENTRIES) {
        return;
    }

    KeWaitForSingleObject(&g_MdssIovaLock, Executive, KernelMode, FALSE, NULL);
    for (ULONG slot = 0u; slot < MDSS_IOVA_SLOTS; slot++) {
        if (g_MdssSlots[slot].InUse && g_MdssSlots[slot].StartL2 == startL2) {
            freeCount = g_MdssSlots[slot].L3Count;
            if (freeCount > MDSS_L2_PER_SLOT) freeCount = MDSS_L2_PER_SLOT;
            for (ULONG k = 0u; k < freeCount; k++) {
                if (startL2 + k < MDSS_L2_TOTAL_ENTRIES) {
                    if (g_MdssL2Va != NULL) {
                        g_MdssL2Va[startL2 + k] = 0ULL;
                    }
                    g_MdssL2Used[startL2 + k] = 0u;
                }
                toFree[k] = g_MdssSlots[slot].L3Va[k];
                g_MdssSlots[slot].L3Va[k] = NULL;
            }
            g_MdssSlots[slot].InUse = FALSE;
            g_MdssSlots[slot].StartL2 = 0u;
            g_MdssSlots[slot].L3Count = 0u;
            KeMemoryBarrier();
            if (DispMdssSmmuStage1Active()) {
                DispMdssCbTlbiAllLocked();
            }
            break;
        }
    }
    KeReleaseMutex(&g_MdssIovaLock, FALSE);

    for (ULONG k = 0u; k < freeCount; k++) {
        if (toFree[k] != NULL) {
            MmFreeContiguousMemorySpecifyCache(toFree[k], PAGE_SIZE, MmWriteCombined);
        }
    }
}

static ULONG DispMdssEnsureBoIova(A740_BO *Bo)
{
    if (Bo == NULL || Bo->Mdl == NULL) return 0u;
    ULONG existing = (ULONG)InterlockedCompareExchange((LONG volatile *)&Bo->MdssIova, 0, 0);
    if (existing != 0u) return existing;
    if (!DispMdssSmmuStage1Active()) return 0u;
    ULONG mapped = DispMdssMapMdl(Bo->Mdl, Bo->Size, (BOOLEAN)(!BoIsWc(Bo)));
    if (mapped == 0u) return 0u;
    ULONG prev = (ULONG)InterlockedCompareExchange((LONG volatile *)&Bo->MdssIova, (LONG)mapped, 0);
    if (prev != 0u) {
        DispMdssUnmapIova(mapped);
        return prev;
    }
    return mapped;
}

static VOID DispRestoreMdssSmmu(VOID)
{
    DispRevertToSplashFb();
    InterlockedExchange(&g_MdssSmmuStage1, 0);
    if (g_AppsSmmuVa != NULL && g_MdssSmmuSlotCnt > 0u) {
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            ULONG slot = g_MdssSmmuSlots[i];
            if (g_MdssSmmuAllocatedSmr[i]) {
                MmioW32(g_AppsSmmuVa, 0x0800u + 4u * slot, 0u);
            }
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * slot, g_MdssSmmuOrigS2cr[i]);
        }
        if (g_MdssSmmuCbOff != 0u) {
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x000u, 0u);
        }
        MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
        MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
        for (ULONG n = 0u; n < 100000u; n++) {
            if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
        }
        g_MdssSmmuSlotCnt = 0u;
        g_MdssSmmuCbOff = 0u;
    }
    if (g_AppsSmmuVa != NULL) {
        MmUnmapIoSpace((PVOID)g_AppsSmmuVa, SZ_APPS_SMMU);
        g_AppsSmmuVa = NULL;
    }
    DispMdssFreePageTables();
    g_MdssSmmuActive = FALSE;
}

/* Mainline sm8550.dtsi: mdss@ae00000 { iommus = <&apps_smmu 0x1c00 0x2>; }
 * Atomically switch MDSS SIDs (0x1c00/0x1c02) from ABL's splash-only CB (0xB8000000 only)
 * to a dedicated M=0 coherent identity bypass CB (same proven G735 profile as PCIe0/ADSP/CAMSS)
 * so 0xB8000000 stays 1:1 glitch-free AND DPU9 can zero-copy direct-scanout any <4GB primary BO. */
static BOOLEAN DispSetupMdssSmmuBypass(VOID)
{
    PHYSICAL_ADDRESS smmuPa;
    ULONG idr0, idr1, numSmr, numCb, pgSize, numPage, cbBase;
    ULONG cbUsedMask[4] = { 0, 0, 0, 0 };
    ULONG freeSlot = 0xFFFFFFFFu;
    ULONG cbIdx = 0xFFFFFFFFu;

    g_MdssSmmuSlotCnt = 0u;
    g_MdssSmmuCbOff = 0u;

    smmuPa.QuadPart = (LONGLONG)PA_APPS_SMMU;
    g_AppsSmmuVa = (volatile UCHAR *)MmMapIoSpaceEx(smmuPa, SZ_APPS_SMMU, PAGE_READWRITE | PAGE_NOCACHE);
    if (g_AppsSmmuVa == NULL) {
        LogPrint("disp: MDSS SMMU map 0x15000000 failed\n");
        return FALSE;
    }

    idr0 = MmioR32(g_AppsSmmuVa, 0x020u);
    idr1 = MmioR32(g_AppsSmmuVa, 0x024u);
    if (idr0 == 0u || idr0 == 0xFFFFFFFFu || (idr0 & (1u << 30)) == 0u) {
        LogPrint("disp: MDSS SMMU bad idr0=0x%x idr1=0x%x\n", idr0, idr1);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    numSmr  = idr0 & 0xFFu;
    numCb   = idr1 & 0xFFu;
    pgSize  = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
    numPage = 1u << (((idr1 >> 28) & 7u) + 1u);
    cbBase  = numPage * pgSize;
    if (numSmr == 0u || numSmr > 128u || numCb < 4u || numCb > 128u || cbBase + pgSize > SZ_APPS_SMMU) {
        LogPrint("disp: MDSS SMMU geom unsupported smr=%u cb=%u pg=0x%x\n", numSmr, numCb, pgSize);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    for (ULONG i = 0u; i < numSmr; i++) {
        ULONG smr  = MmioR32(g_AppsSmmuVa, 0x0800u + 4u * i);
        ULONG s2cr = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * i);
        if ((smr & 0x80000000u) != 0u) {
            ULONG id   = smr & 0x7FFFu;
            ULONG mask = (smr >> 16) & 0x7FFFu;
            if (((s2cr >> 16) & 3u) == 0u) {
                ULONG cb = s2cr & 0xFFu;
                if (cb < 128u) cbUsedMask[cb >> 5] |= (1u << (cb & 31u));
            }
            /* Match mainline sm8550.dtsi MDSS SID 0x1c00 mask 0x2 (0x1c00 / 0x1c02) */
            if (((0x1c00u ^ id) & ~(mask | 0x0002u)) == 0u || ((0x1c02u ^ id) & ~mask) == 0u) {
                LogPrint("disp: MDSS SMMU found ABL SMR[%u]=0x%08x S2CR=0x%08x (id=0x%x mask=0x%x)\n",
                         i, smr, s2cr, id, mask);
                if (g_MdssSmmuSlotCnt < 8u) {
                    g_MdssSmmuSlots[g_MdssSmmuSlotCnt] = i;
                    g_MdssSmmuOrigS2cr[g_MdssSmmuSlotCnt] = s2cr;
                    g_MdssSmmuAllocatedSmr[g_MdssSmmuSlotCnt] = FALSE;
                    g_MdssSmmuSlotCnt++;
                }
            }
        } else if (freeSlot == 0xFFFFFFFFu && smr == 0u) {
            freeSlot = i;
        }
    }

    /* Pick a clean inactive Context Bank (never touch hardware ACTLR == 3) */
    for (ULONG cb = 1u; cb < numCb; cb++) {
        if ((cbUsedMask[cb >> 5] & (1u << (cb & 31u))) != 0u) continue;
        if (cbBase + (cb + 1u) * pgSize > SZ_APPS_SMMU) break;
        ULONG off   = cbBase + cb * pgSize;
        ULONG sctlr = MmioR32(g_AppsSmmuVa, off + 0x00u);
        ULONG actlr = MmioR32(g_AppsSmmuVa, off + 0x04u);
        ULONG fsr   = MmioR32(g_AppsSmmuVa, off + 0x58u);
        ULONG cbar  = MmioR32(g_AppsSmmuVa, pgSize + 4u * cb);
        ULONG cba2r = MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cb);
        if ((sctlr & 0x61u) == 0u && actlr == 3u && (fsr & ~0x400u) == 0u && cbar == 0u && cba2r == 0u) {
            cbIdx = cb;
            break;
        }
    }
    if (cbIdx == 0xFFFFFFFFu || (g_MdssSmmuSlotCnt == 0u && freeSlot == 0xFFFFFFFFu)) {
        LogPrint("disp: MDSS SMMU no free CB/slot (cb=%u slots=%u free=%u)\n", cbIdx, g_MdssSmmuSlotCnt, freeSlot);
        DispRestoreMdssSmmu();
        return FALSE;
    }

    /* Log ABL's original MDSS CB state before switching so we have full telemetry */
    if (g_MdssSmmuSlotCnt > 0u) {
        ULONG ablCb = g_MdssSmmuOrigS2cr[0] & 0xFFu;
        ULONG ablOff = cbBase + ablCb * pgSize;
        if (ablOff + 0x60u <= SZ_APPS_SMMU) {
            LogPrint("disp: MDSS ABL CB%u cbar=0x%x cba2r=0x%x sctlr=0x%x actlr=0x%x fsr=0x%x\n",
                     ablCb,
                     MmioR32(g_AppsSmmuVa, pgSize + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, pgSize + 0x800u + 4u * ablCb),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x00u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x04u),
                     MmioR32(g_AppsSmmuVa, ablOff + 0x58u));
        }
    }

    /* Try AArch64 4KB Stage-1 translation on CB[cbIdx] first:
     * - L1[0,2,3]: 1 GiB NC identity blocks (keeps 0xB8000000 splash FB & <4 GiB 1:1 glitch-free)
     * - L1[1]:     1 GiB dynamic scatter IOVA aperture (0x40000000..0x7FFFFFFF) for ANY >4 GiB
     *              scattered MDL (eliminates <4 GiB contiguous fragmentation & hot-plug failures!).
     * Automatically falls back to proven M=0 identity bypass if Stage-1 reports any CB_FSR fault. */
    g_MdssSmmuCbOff = cbBase + cbIdx * pgSize;
    BOOLEAN wantStage1 = FALSE;
    {
        PHYSICAL_ADDRESS lo, hi, bound;
        lo.QuadPart = 0x80000000LL;
        hi.QuadPart = 0xFFFFFFFFLL;
        bound.QuadPart = 0;
        g_MdssL1Va = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        g_MdssL2Va = (ULONGLONG *)MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, lo, hi, bound, MmWriteCombined);
        if (g_MdssL1Va != NULL && g_MdssL2Va != NULL) {
            PHYSICAL_ADDRESS l1Pa = MmGetPhysicalAddress(g_MdssL1Va);
            PHYSICAL_ADDRESS l2Pa = MmGetPhysicalAddress(g_MdssL2Va);
            if (l1Pa.QuadPart != 0 && l2Pa.QuadPart != 0 &&
                (ULONGLONG)l1Pa.QuadPart < 0x1000000000ULL &&
                (ULONGLONG)l2Pa.QuadPart < 0x1000000000ULL) {
                g_MdssL1Pa = (ULONGLONG)l1Pa.QuadPart;
                g_MdssL2Pa = (ULONGLONG)l2Pa.QuadPart;
                RtlZeroMemory(g_MdssL1Va, PAGE_SIZE);
                RtlZeroMemory(g_MdssL2Va, PAGE_SIZE);
                g_MdssL1Va[0] = 0x00000000ULL | MDSS_PTE_L1_BLOCK_NC;
                g_MdssL1Va[1] = g_MdssL2Pa    | 0x3ULL;
                g_MdssL1Va[2] = 0x80000000ULL | MDSS_PTE_L1_BLOCK_NC;
                g_MdssL1Va[3] = 0xC0000000ULL | MDSS_PTE_L1_BLOCK_NC;
                KeMemoryBarrier();
                wantStage1 = TRUE;
            }
        }
        if (!wantStage1) {
            DispMdssFreePageTables();
        }
    }

    MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0u);               /* SCTLR = 0 */
    MmioW32(g_AppsSmmuVa, pgSize + 0x800u + 4u * cbIdx, 1u);          /* CBA2R = AArch64 */
    MmioW32(g_AppsSmmuVa, pgSize + 4u * cbIdx, 0x0001F300u | (cbIdx & 0xFFu)); /* CBAR = S1+S2-bypass WB-RWA + VMID */
    if (wantStage1) {
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, MDSS_SMMU_TCR2_36B);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, (ULONG)(g_MdssL1Pa & 0xFFFFFFFFULL));
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, (ULONG)(g_MdssL1Pa >> 32));
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, MDSS_SMMU_TCR_39B_NC);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0x0000FF44u);  /* MAIR0: [0]=0x44 NC, [1]=0xFF WB-RWA */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);  /* clear stale CB_FSR */
        DispMdssCbTlbiAllLocked();
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, MDSS_SMMU_SCTLR_S1); /* M=1 Stage-1 active */
    } else {
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x10u, 0x00000060u);  /* TCR2 = TBI1|TBI0 */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x20u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x24u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x28u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x2Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x30u, 0x80A000A0u);  /* TCR = 4K walks disabled */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x34u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x38u, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x3Cu, 0u);
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);  /* SCTLR = coherent M=0 identity */
        MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);
    }
    KeMemoryBarrier();

    if (g_MdssSmmuSlotCnt > 0u) {
        /* Atomically switch existing ABL MDSS S2CRs to our CB (SMR stays VALID!) */
        for (ULONG i = 0u; i < g_MdssSmmuSlotCnt; i++) {
            MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * g_MdssSmmuSlots[i], cbIdx);
        }
    } else {
        g_MdssSmmuSlots[0] = freeSlot;
        g_MdssSmmuOrigS2cr[0] = MmioR32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot);
        g_MdssSmmuAllocatedSmr[0] = TRUE;
        g_MdssSmmuSlotCnt = 1u;
        MmioW32(g_AppsSmmuVa, 0x0C00u + 4u * freeSlot, cbIdx);
        KeMemoryBarrier();
        MmioW32(g_AppsSmmuVa, 0x0800u + 4u * freeSlot, 0x80021C00u); /* VALID | mask 0x2 | SID 0x1c00 */
    }
    KeMemoryBarrier();

    /* Global TLB invalidate + sync */
    MmioW32(g_AppsSmmuVa, 0x007Cu, 0u); /* TLBIALLNSNH */
    MmioW32(g_AppsSmmuVa, 0x0070u, 0u); /* TLBGSYNC */
    for (ULONG n = 0u; n < 100000u; n++) {
        if ((MmioR32(g_AppsSmmuVa, 0x0074u) & 1u) == 0u) break;
    }

    if (wantStage1) {
        KeStallExecutionProcessor(500u); /* let live DPU9 fetch splash FB through L1[2] Stage-1! */
    }
    {
        ULONG gfsr  = MmioR32(g_AppsSmmuVa, 0x048u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if (wantStage1 && (cbFsr & ~0x400u) != 0u) {
            ULONG farLo = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x60u);
            ULONG farHi = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x64u);
            LogPrint("disp: MDSS SMMU Stage-1 fault cb=%u cbFsr=0x%x far=0x%x:%08x -> fallback M=0 bypass\n",
                     cbIdx, cbFsr, farHi, farLo);
            /* Immediately switch CB[cbIdx] to proven M=0 identity bypass */
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x00u, 0x0A5F00E0u);
            MmioW32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u, 0xFFFFFFFFu);
            DispMdssCbTlbiAllLocked();
            DispMdssFreePageTables();
            wantStage1 = FALSE;
            cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        }
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            return FALSE;
        }
        if (wantStage1) {
            InterlockedExchange(&g_MdssSmmuStage1, 1);
            LogPrint("disp: MDSS SMMU Stage-1 ACTIVE cb=%u l1Pa=0x%llx slots=%u gfsr=0x%x cbFsr=0x%x (1 GiB scatter 0x40000000..0x7FFFFFFF)\n",
                     cbIdx, g_MdssL1Pa, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        } else {
            LogPrint("disp: MDSS SMMU identity bypass ACTIVE cb=%u slots=%u gfsr=0x%x cbFsr=0x%x\n",
                     cbIdx, g_MdssSmmuSlotCnt, gfsr, cbFsr);
        }
    }
    g_MdssSmmuActive = TRUE;
    return TRUE;
}

static BOOLEAN ShengI2cWriteReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR Val, ULONG *OutStat)
{
    ULONG proto = (MmioR32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = MmioR32(Se, 0x0064u);
    ULONG st = 0;

    if (OutStat != NULL) *OutStat = 0;
    if (proto != 3u || (ifDis & 1u) != 0u) {
        if (OutStat != NULL) *OutStat = 0xDEAD0000u | (proto << 8) | (ifDis & 0xFFu);
        return FALSE;
    }
    if ((MmioR32(Se, 0x0048u) & 1u) == 0u) {
        MmioW32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (MmioR32(Se, 0x0278u) == 0u) {
        MmioW32(Se, 0x0278u, (5u << 20) | (11u << 10) | 22u);
    }
    /* Standard 2-byte I2C register write {Reg, Val} matching GeniI2c.c + mainline ktz8866.c */
    MmioW32(Se, 0x0258u, 0u);
    MmioW32(Se, 0x0260u, 0x0007F8FEu);
    MmioW32(Se, 0x0264u, 0x000FFEFEu);
    MmioW32(Se, 0x0254u, 0u);
    MmioW32(Se, 0x080Cu, 0u);
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x026Cu, 2u);
    MmioW32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9));
    MmioW32(Se, 0x0700u, (ULONG)Reg | ((ULONG)Val << 8));
    for (ULONG poll = 0; poll < 500u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if (OutStat != NULL) *OutStat = st;
    if ((st & 0x7E0Fu) == 0u) {
        MmioW32(Se, 0x0604u, (1u << 2)); /* CANCEL */
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    return ((st & 1u) != 0u && (st & 0x7E0Eu) == 0u) ? TRUE : FALSE;
}

static BOOLEAN DispHwSetDbv(USHORT Dbv)
{
    /* Xiaomi Pad 6S Pro (sheng) dual KTZ8866A/B backlight ICs:
     *   - KTZ8866A @ 0x11 on i2c1     (QUP1 SE1, 0x00A84000)
     *   - KTZ8866B @ 0x11 on i2c_hub2 (QUP0 SE2, 0x00988000)
     * Matches mainline Linux drivers/video/backlight/ktz8866.c:
     *   reg 0x04 = BL_BRT_LSB (bits 2:0), reg 0x05 = BL_BRT_MSB (bits 10:3),
     *   reg 0x08 = BL_EN (bit 6 = BL_EN_BIT, bits 4:0 = 5 current sinks 0x1F). */
    static const ULONGLONG kSePa[2] = { 0x00A84000ULL, 0x00988000ULL };
    static const ULONG kHalt[8] = { 0x23294u, 0x23284u, 0x2327Cu, 0x23280u, 0x1813Cu, 0x23140u, 0x23144u, 0x1703Cu };
    const ULONG kVoteBits = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 23) | (1u << 7) | (1u << 8) | (1u << 12);
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    BOOLEAN ok = FALSE;
    ULONG stChip[2] = { 0, 0 };
    ULONG i, level = (Dbv > 2047u) ? 2047u : (ULONG)Dbv;
    UCHAR lsb = (UCHAR)(level & 0x07u);
    UCHAR msb = (UCHAR)((level >> 3) & 0xFFu);
    UCHAR blEn = (level > 0u) ? 0x5Fu : 0x1Fu;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);

    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        MmioW32(gcc, 0x52008u, MmioR32(gcc, 0x52008u) | kVoteBits);
        BOOLEAN clksOk = FALSE;
        for (ULONG t = 0; t < 500u && !clksOk; t++) {
            clksOk = TRUE;
            for (i = 0; i < 8u; i++) {
                ULONG v = MmioR32(gcc, kHalt[i]);
                if ((v & 0x80000000u) && !(v & 2u)) { clksOk = FALSE; break; }
            }
            if (!clksOk) KeStallExecutionProcessor(10u);
        }
        if (clksOk) {
            static BOOLEAN s_KtzInitDone = FALSE;
            ok = TRUE;
            for (i = 0; i < 2u; i++) {
                PHYSICAL_ADDRESS spa; spa.QuadPart = (LONGLONG)kSePa[i];
                volatile UCHAR *se = (volatile UCHAR *)MmMapIoSpaceEx(spa, 0x4000u, PAGE_READWRITE | PAGE_NOCACHE);
                if (se == NULL) { ok = FALSE; continue; }
                if (!s_KtzInitDone) {
                    /* Mainline sm8550-xiaomi-sheng.dts KTZ8866A/B init registers for smooth dimming */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x03u, 0xCDu, &stChip[i]); /* BL_CFG2 */
                    (void)ShengI2cWriteReg(se, 0x11u, 0x14u, 0x44u, &stChip[i]); /* BL_DIMMING */
                }
                BOOLEAN w1, w2, w3;
                if (level == 0u) {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x04u, 0u, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x05u, 0u, &stChip[i]);
                } else {
                    w1 = ShengI2cWriteReg(se, 0x11u, 0x04u, lsb, &stChip[i]);
                    w2 = ShengI2cWriteReg(se, 0x11u, 0x05u, msb, &stChip[i]);
                    w3 = ShengI2cWriteReg(se, 0x11u, 0x08u, blEn, &stChip[i]);
                }
                if (!(w1 && w2 && w3)) ok = FALSE;
                MmUnmapIoSpace((PVOID)se, 0x4000u);
            }
            if (ok) s_KtzInitDone = TRUE;
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    LogPrint("disp: sheng KTZ8866 backlight level=%u blEn=0x%02x ok=%u stA=0x%x stB=0x%x\n",
             level, (ULONG)blEn, ok ? 1u : 0u, stChip[0], stChip[1]);
    return ok;
}

static BOOLEAN ShengI2cReadReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR *OutVal)
{
    ULONG proto = (MmioR32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = MmioR32(Se, 0x0064u);
    ULONG st = 0;

    if (proto != 3u || (ifDis & 1u) != 0u || OutVal == NULL) {
        return FALSE;
    }
    if ((MmioR32(Se, 0x0048u) & 1u) == 0u) {
        MmioW32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (MmioR32(Se, 0x0278u) == 0u) {
        MmioW32(Se, 0x0278u, (5u << 20) | (11u << 10) | 22u);
    }
    MmioW32(Se, 0x0258u, 0u);
    MmioW32(Se, 0x0260u, 0x0007F8FEu);
    MmioW32(Se, 0x0264u, 0x000FFEFEu);
    MmioW32(Se, 0x0284u, 0x0007F8FEu);
    MmioW32(Se, 0x0288u, 0x000FFEFEu);
    MmioW32(Se, 0x0254u, 0u);
    MmioW32(Se, 0x080Cu, 0u);
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x026Cu, 1u);
    MmioW32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9) | (1u << 2));
    MmioW32(Se, 0x0700u, (ULONG)Reg);
    for (ULONG poll = 0; poll < 400u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        MmioW32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
    MmioW32(Se, 0x0270u, 1u);
    MmioW32(Se, 0x0600u, (2u << 27) | ((ULONG)Addr << 9));
    st = 0;
    for (ULONG poll = 0; poll < 400u; poll++) {
        st = MmioR32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            MmioW32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        MmioW32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        MmioW32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    if ((MmioR32(Se, 0x0804u) & 0x01FFFFFFu) == 0u) {
        return FALSE;
    }
    *OutVal = (UCHAR)(MmioR32(Se, 0x0780u) & 0xFFu);
    return TRUE;
}

static BOOLEAN DispI2cHub2Xfer(BOOLEAN IsWrite, UCHAR Addr, UCHAR Reg, UCHAR *Val)
{
    /* QUP0 SE2 / i2c_hub_2 (0x00988000): shared by KTZ8866B @ 0x11 and FSA4480 @ 0x42.
     * Serialized under g_BacklightLock with strict GCC clock-gate checks. */
    static const ULONG kHalt[3] = { 0x23140u, 0x23144u, 0x1703Cu };
    const ULONG kVoteBits = (1u << 7) | (1u << 8) | (1u << 12);
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    volatile UCHAR *se  = NULL;
    BOOLEAN ok = FALSE;

    if (Val == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL || !g_BacklightLockInit) {
        return FALSE;
    }
    KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        MmioW32(gcc, 0x52008u, MmioR32(gcc, 0x52008u) | kVoteBits);
        BOOLEAN clksOk = FALSE;
        for (ULONG t = 0; t < 500u && !clksOk; t++) {
            clksOk = TRUE;
            for (ULONG i = 0; i < 3u; i++) {
                ULONG v = MmioR32(gcc, kHalt[i]);
                if ((v & 0x80000000u) && !(v & 2u)) { clksOk = FALSE; break; }
            }
            if (!clksOk) KeStallExecutionProcessor(10u);
        }
        if (clksOk) {
            pa.QuadPart = 0x00988000LL;
            se = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x4000u, PAGE_READWRITE | PAGE_NOCACHE);
            if (se != NULL) {
                if (IsWrite) {
                    ok = ShengI2cWriteReg(se, Addr, Reg, *Val, NULL);
                } else {
                    ok = ShengI2cReadReg(se, Addr, Reg, Val);
                }
                MmUnmapIoSpace((PVOID)se, 0x4000u);
            }
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }
    KeReleaseMutex(&g_BacklightLock, FALSE);
    return ok;
}

BOOLEAN DispI2cHub2ReadReg(UCHAR Addr, UCHAR Reg, UCHAR *OutVal)
{
    return DispI2cHub2Xfer(FALSE, Addr, Reg, OutVal);
}

BOOLEAN DispI2cHub2WriteReg(UCHAR Addr, UCHAR Reg, UCHAR Val)
{
    return DispI2cHub2Xfer(TRUE, Addr, Reg, &Val);
}

static KSTART_ROUTINE DispBrightThread;
static VOID DispBrightThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_BrightKick, &g_BrightStop };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    for (;;) {
        st = KeWaitForMultipleObjects(2, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        for (;;) {
            LONG target = InterlockedCompareExchange(&g_TargetDbv, 0, 0);
            LONG applied = InterlockedCompareExchange(&g_AppliedDbv, 0, 0);
            if (!g_DispStarted || target < 0 || target == applied) {
                break;
            }
            if (DispHwSetDbv((USHORT)target)) {
                InterlockedExchange(&g_AppliedDbv, target);
            } else {
                break;
            }
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DispKickScanout(VOID)
{
    if (!g_DispStarted) {
        return;
    }
    InterlockedExchange(&g_ScanPending, 1);
    if (g_MpoFlushEvtInit) {
        KeSetEvent(&g_MpoFlushEvt, IO_NO_INCREMENT, FALSE);
    }
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanKickEvent, IO_VIDEO_INCREMENT, FALSE);
    } else {
        EngKickScanout();
    }
}

typedef struct _CLONE_SLICE_JOB {
    PUCHAR       Dst0;
    ULONG        Dst0W, Dst0H, Dst0Pitch;
    BOOLEAN      UseLut0;
    ULONG        Ox0, Oy0, Ow0, Oh0;
    PUCHAR       Dst1;
    ULONG        Dst1W, Dst1H, Dst1Pitch;
    ULONG        Ox1, Oy1, Ow1, Oh1;
    const UCHAR *Src;
    ULONG        SrcW, SrcH, SrcPitch;
    BOOLEAN      IsRgba;
    BOOLEAN      ForceAll0;
    BOOLEAN      ForceAll1;
    const ULONG *PrevDirtyBits;
    ULONG       *CurDirtyBits;
    ULONG        SyStart;
    ULONG        SyEnd;
    ULONG        OutDirtyRows;
    ULONG        OutDst1Rows;
} CLONE_SLICE_JOB;
static CLONE_SLICE_JOB          g_CloneSliceJob;

static VOID DispBlitCloneSlice(CLONE_SLICE_JOB *Job, ULONG *RowBuf);

static KSTART_ROUTINE DispCloneWorkerThread;
static VOID DispCloneWorkerThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_CloneKickEvent, &g_CloneStopEvent };
    NTSTATUS st;
    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        DispBlitCloneSlice(&g_CloneSliceJob, g_ScaleRowBuf2);
        KeSetEvent(&g_CloneDoneEvent, IO_VIDEO_INCREMENT, FALSE);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KSTART_ROUTINE DispScanThread;
static VOID DispScanThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_ScanKickEvent, &g_ScanStopEvent };
    NTSTATUS st;

    UNREFERENCED_PARAMETER(Ctx);
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 8u) {
        KeSetSystemAffinityThreadEx((KAFFINITY)0xF8u); /* SM8550 Gold (A715/A710) + Prime (X3) */
    }
    for (;;) {
        st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        while (InterlockedExchange(&g_ScanPending, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispScanoutWork();
            if (InterlockedExchange(&g_DpScanPending, 0) != 0) {
                DispDpScanoutWork();
            }
        }
        while (InterlockedExchange(&g_DpScanPending, 0) != 0) {
            if (!g_DispStarted) {
                break;
            }
            DispDpScanoutWork();
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static KDEFERRED_ROUTINE ScanDpc;
static VOID ScanDpc(PKDPC Dpc, PVOID Ctx, PVOID Arg1, PVOID Arg2)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);

    if (g_DispStarted) {
        DispKickScanout();
    }
}

static VOID DispRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                    BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                    ULONG CtlFlushBefore, BOOLEAN HwCheck)
{
    /* Before recording a newer flip N+1, check if the previous pending flip N already
     * latched at hardware VBlank between the last software VSync tick and now.
     * Promoting N immediately prevents PresentId starvation during continuous 120 Hz
     * flips that arrive out-of-phase with the software VSync timer. */
    {
        LONG prevSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, g_ActiveFlushMask, FrameBeforeFlush, prevFrame, 0)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
                PHYSICAL_ADDRESS prevCommAddr = g_CommittedFlipAddr;
                if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, prevSeq) == prevSeq) {
                    if (prevCommId != 0LL) {
                        InterlockedExchange64(&g_MpoLatchedPresentId, prevCommId);
                    }
                    g_LatchedFlipAddr = prevCommAddr;
                    InterlockedExchange(&g_MpoPendingTicks, 0);
                }
            }
        }
    }

    g_CommittedFlipAddr = PrimaryAddr;
    if (PresentId != 0ULL) {
        InterlockedExchange64(&g_MpoCommittedPresentId, (LONG64)PresentId);
    }
    if (HwAddrChanged) {
        LONG seq = InterlockedIncrement(&g_MpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_MpoSeqGen);
        }
        InterlockedExchange(&g_MpoFlushFrameCount, (LONG)FrameBeforeFlush);
        InterlockedExchange(&g_MpoFlushNeedsHwCheck, HwCheck ? 1 : 0);
        InterlockedExchange(&g_MpoPendingTicks, 0);
        KeMemoryBarrier();
        InterlockedExchange(&g_MpoFlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0) == 0) {
        g_LatchedFlipAddr = PrimaryAddr;
        if (PresentId != 0ULL) {
            InterlockedExchange64(&g_MpoLatchedPresentId, (LONG64)PresentId);
        }
    }
}

static VOID DispMpoRecordLayerCommit(ULONG LayerIdx, ULONGLONG PresentId,
                                     A740_BO *NewBo,
                                     BOOLEAN HwChanged, ULONG FrameBeforeFlush,
                                     ULONG FrameAfterFlush,
                                     ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck)
{
    A740_MPO_LAYER_LATCH *st;
    if (LayerIdx >= DPU9_MPO_MAX_PLANES) {
        return;
    }
    st = &g_MpoLayerLatch[LayerIdx];
    {
        LONG prevSeq = InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&st->FlushFrameCount, 0, 0);
            ULONG prevMask = (ULONG)InterlockedCompareExchange(&st->FlushMask, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&st->NeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, prevMask ? prevMask : g_ActiveFlushMask,
                                         FrameBeforeFlush, prevFrame, 0)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&st->CommittedPresentId, 0, 0);
                if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, prevSeq) == prevSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NULL);
                    LONG latchedAsid = InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoActiveScanBo[LayerIdx], latchedBo);
                    InterlockedExchange(&g_MpoActiveScanOwnerAsid[LayerIdx], latchedAsid);
                    InterlockedExchange64(&st->LatchedPresentId, prevCommId);
                    InterlockedExchange(&st->PendingTicks, 0);
                    if (oldBo != latchedBo) {
                        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                        } else {
                            InterlockedExchange(&g_MpoScanReleased, 1);
                        }
                    }
                }
            }
        }
    }
    InterlockedExchange(&st->Active, 1);
    InterlockedExchange64(&st->CommittedPresentId, (LONG64)PresentId);
    if (HwChanged) {
        LONG seq = InterlockedIncrement(&g_MpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_MpoSeqGen);
        }
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NewBo);
        InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], NewBo ? (LONG)NewBo->OwnerAsid : 0);
        InterlockedExchange(&st->FlushFrameCount, (LONG)FrameAfterFlush);
        InterlockedExchange(&st->FlushMask, (LONG)(FlushMask ? FlushMask : g_ActiveFlushMask));
        InterlockedExchange(&st->NeedsHwCheck, HwCheck ? 1 : 0);
        InterlockedExchange(&st->PendingTicks, 0);
        KeMemoryBarrier();
        InterlockedExchange(&st->FlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0) == 0) {
        A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
            (PVOID volatile *)&g_MpoActiveScanBo[LayerIdx], NewBo);
        InterlockedExchange(&g_MpoActiveScanOwnerAsid[LayerIdx], NewBo ? (LONG)NewBo->OwnerAsid : 0);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[LayerIdx], NULL);
        InterlockedExchange(&g_MpoPendingScanOwnerAsid[LayerIdx], 0);
        InterlockedExchange64(&st->LatchedPresentId, (LONG64)PresentId);
        if (oldBo != NewBo) {
            if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
            } else {
                InterlockedExchange(&g_MpoScanReleased, 1);
            }
        }
    }
    if (LayerIdx == 0u && HwChanged && NewBo != NULL && NewBo->IsCompositorBo) {
        MsmNotifyCompositorFlip();
    }
}

static VOID DispMpoSyncTouchedLayers(BOOLEAN HwChanged, ULONG FrameBefore,
                                     ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck)
{
    if (InterlockedCompareExchange(&g_MpoActive, 0, 0) == 0) {
        return;
    }
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (g_MpoLayers[l].Touched) {
            A740_BO *bo = (g_MpoLayers[l].Enabled && g_MpoLayers[l].Alloc != NULL)
                        ? g_MpoLayers[l].Alloc->Bo : NULL;
            DispMpoRecordLayerCommit(l, g_MpoLayers[l].PresentId, bo, HwChanged,
                                     FrameBefore, FrameBefore, CtlFlushBefore, FlushMask, HwCheck);
        }
    }
}

VOID DispLogMpoState(VOID)
{
    if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
        return;
    }
    LogPrint("disp: MPO3 state active=%ld commits=%u iflips=%u multi=%u stages=%u pipes=%u vsync0=%ld\n",
             InterlockedCompareExchange(&g_MpoActive, 0, 0),
             g_MpoHwCommitCount, g_MpoFastIflipCount, g_MpoMultiPlaneCommitCount,
             g_ActiveMpoPlan.stage_count, g_ActiveMpoPlan.pipe_count,
             InterlockedCompareExchange(&g_VsyncEnabledSrc[0], 0, 0));
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (g_MpoLayers[l].Touched || InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0) != 0) {
            LogPrint("disp:   L%u en=%u tch=%u pid=%llu latchAct=%ld comm=%lld latch=%lld pendSeq=%ld ticks=%ld mask=0x%lx\n",
                     l, g_MpoLayers[l].Enabled ? 1u : 0u, g_MpoLayers[l].Touched ? 1u : 0u,
                     g_MpoLayers[l].PresentId,
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0),
                     InterlockedCompareExchange64(&g_MpoLayerLatch[l].CommittedPresentId, 0, 0),
                     InterlockedCompareExchange64(&g_MpoLayerLatch[l].LatchedPresentId, 0, 0),
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].FlushPendingSeq, 0, 0),
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].PendingTicks, 0, 0),
                     InterlockedCompareExchange(&g_MpoLayerLatch[l].FlushMask, 0, 0));
        }
    }
}

static BOOLEAN VsyncNotifyRoutine(PVOID Ctx)
{
    DXGKARGCB_NOTIFY_INTERRUPT_DATA d;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 mpoInfo[4];
    LONG flushSeq;
    ULONG hwCtlFlush = 0u;
    ULONG hwCurFrame = 0u;
    BOOLEAN hwCanCheck = FALSE;
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || g_DispDxgk.DeviceHandle == NULL) {
        return FALSE;
    }
    LARGE_INTEGER qFreq = { 0 };
    LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
    InterlockedExchange64(&g_LastVsyncQpc, qNow.QuadPart);

    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpenQuiet(g_DispCcVa)) {
        hwCtlFlush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
        hwCurFrame = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
        hwCanCheck = TRUE;
    }

    /* Promote Committed -> Hardware-Latched ONLY after DPU9 VBlank actually latches
     * DPU_CTL_FLUSH (or INTF_1 frame counter advances), preventing DWM from overwriting
     * the active front buffer on an early software VSync timer tick or deferred fence wait. */
    flushSeq = InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, 0);
    if (flushSeq != 0) {
        BOOLEAN latched = TRUE;
        LONG ticks = InterlockedIncrement(&g_MpoPendingTicks);
        if (InterlockedCompareExchange(&g_MpoFlushNeedsHwCheck, 0, 0) != 0 && hwCanCheck) {
            ULONG flipFrame = (ULONG)InterlockedCompareExchange(&g_MpoFlushFrameCount, 0, 0);
            latched = a740_dpu_is_flip_latched(hwCtlFlush, g_ActiveFlushMask, hwCurFrame, flipFrame, ticks) ? TRUE : FALSE;
        }
        if (latched) {
            LONG64 commId = InterlockedCompareExchange64(&g_MpoCommittedPresentId, 0, 0);
            PHYSICAL_ADDRESS commAddr = g_CommittedFlipAddr;
            if (InterlockedCompareExchange(&g_MpoFlushPendingSeq, 0, flushSeq) == flushSeq) {
                InterlockedExchange64(&g_MpoLatchedPresentId, commId);
                g_LatchedFlipAddr = commAddr;
                InterlockedExchange(&g_MpoPendingTicks, 0);
            }
        }
    }

    /* Per-layer MPO3 / Independent Flip hardware latch confirmation */
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        A740_MPO_LAYER_LATCH *st = &g_MpoLayerLatch[l];
        LONG lSeq = InterlockedCompareExchange(&st->FlushPendingSeq, 0, 0);
        if (lSeq != 0) {
            BOOLEAN latched = TRUE;
            LONG ticks = InterlockedIncrement(&st->PendingTicks);
            if (InterlockedCompareExchange(&st->NeedsHwCheck, 0, 0) != 0 && hwCanCheck) {
                ULONG flipFrame = (ULONG)InterlockedCompareExchange(&st->FlushFrameCount, 0, 0);
                ULONG fMask = (ULONG)InterlockedCompareExchange(&st->FlushMask, 0, 0);
                latched = a740_dpu_is_flip_latched(hwCtlFlush, fMask ? fMask : g_ActiveFlushMask,
                                                   hwCurFrame, flipFrame, ticks) ? TRUE : FALSE;
            }
            if (latched) {
                LONG64 commId = InterlockedCompareExchange64(&st->CommittedPresentId, 0, 0);
                if (InterlockedCompareExchange(&st->FlushPendingSeq, 0, lSeq) == lSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
                    LONG latchedAsid = InterlockedExchange(&g_MpoPendingScanOwnerAsid[l], 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_MpoActiveScanBo[l], latchedBo);
                    InterlockedExchange(&g_MpoActiveScanOwnerAsid[l], latchedAsid);
                    if (oldBo != latchedBo) {
                        InterlockedExchange(&g_MpoScanReleased, 1);
                    }
                    InterlockedExchange64(&st->LatchedPresentId, commId);
                    InterlockedExchange(&st->PendingTicks, 0);
                }
            }
        }
    }

    BOOLEAN notified = FALSE;
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    BOOLEAN t0En = (BOOLEAN)(t0Src >= 0 && t0Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t0Src], 0, 0) != 0);

    if (t0En) {
        RtlZeroMemory(&d, sizeof(d));
        if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
            UINT outCnt = 0u;
            RtlZeroMemory(mpoInfo, sizeof(mpoInfo));
            for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
                if (InterlockedCompareExchange(&g_MpoLayerLatch[l].Active, 0, 0) != 0) {
                    ULONGLONG lId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoLayerLatch[l].LatchedPresentId, 0, 0);
                    mpoInfo[outCnt].LayerIndex = (DWORD)l;
                    mpoInfo[outCnt].PresentId = lId;
                    mpoInfo[outCnt].Flags.Value = 0u;
                    outCnt++;
                }
            }
            if (outCnt == 0u) {
                /* Fallback before first multi-plane commit completes */
                ULONGLONG latchedId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoLatchedPresentId, 0, 0);
                mpoInfo[0].LayerIndex = (DWORD)g_MpoLayerIds[0];
                mpoInfo[0].PresentId = latchedId;
                mpoInfo[0].Flags.Value = 0u;
                outCnt = 1u;
            }
            d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
            d.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0;
            d.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
            d.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = outCnt;
            d.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = mpoInfo;
            d.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = 19200000ULL;
            d.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = HwReady() ? HwTimestamp() : (ULONGLONG)g_LastVsyncQpc;
        } else {
            d.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
            d.CrtcVsync.VidPnTargetId = 0;
            d.CrtcVsync.PhysicalAddress = (g_LatchedFlipAddr.QuadPart != 0) ? g_LatchedFlipAddr
                                        : ((g_CommittedFlipAddr.QuadPart != 0) ? g_CommittedFlipAddr : g_FlipAddr);
        }
        g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &d);
        notified = TRUE;
    }
    if (notified) {
        g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    }
    return notified;
}

static VOID DispDpRecordCommittedFlip(PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId,
                                      BOOLEAN HwAddrChanged, ULONG FrameBeforeFlush,
                                      ULONG CtlFlushBefore, ULONG FlushMask, BOOLEAN HwCheck,
                                      A740_BO *NewBo, BOOLEAN UpdateScanBo)
{
    /* Mirror Target 0 DispRecordCommittedFlip for Target 1 (External DP INTF_0 / CTL_2):
     * promote an already-latched prior flip N before recording N+1, then gate N+1 behind
     * hardware CTL2_FLUSH clear / INTF_0 frame-counter advance so DWM/clients never overwrite
     * an actively scanning DP front buffer (eliminates fullscreen/overlay flicker). */
    {
        LONG prevSeq = InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0);
        if (prevSeq != 0) {
            ULONG prevFrame = (ULONG)InterlockedCompareExchange(&g_DpMpoFlushFrameCount, 0, 0);
            BOOLEAN prevHwCheck = (InterlockedCompareExchange(&g_DpMpoFlushNeedsHwCheck, 0, 0) != 0);
            if (!prevHwCheck || !HwCheck ||
                a740_dpu_is_flip_latched(CtlFlushBefore, FlushMask, FrameBeforeFlush, prevFrame, 0)) {
                LONG64 prevCommId = InterlockedCompareExchange64(&g_DpMpoCommittedPresentId, 0, 0);
                PHYSICAL_ADDRESS prevCommAddr = g_DpCommittedAddr;
                if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, prevSeq) == prevSeq) {
                    A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_DpPendingScanBo, NULL);
                    LONG latchedAsid = InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
                    A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                        (PVOID volatile *)&g_DpActiveScanBo, latchedBo);
                    InterlockedExchange(&g_DpActiveScanOwnerAsid, latchedAsid);
                    if (prevCommId != 0LL) {
                        InterlockedExchange64(&g_DpMpoLatchedPresentId, prevCommId);
                    }
                    g_DpLatchedAddr = prevCommAddr;
                    InterlockedExchange(&g_DpMpoPendingTicks, 0);
                    if (oldBo != latchedBo) {
                        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                        } else {
                            InterlockedExchange(&g_MpoScanReleased, 1);
                        }
                    }
                }
            }
        }
    }

    g_DpCommittedAddr = PrimaryAddr;
    if (PresentId != 0ULL) {
        InterlockedExchange64(&g_DpMpoCommittedPresentId, (LONG64)PresentId);
    }
    if (HwAddrChanged) {
        LONG seq = InterlockedIncrement(&g_DpMpoSeqGen);
        if (seq == 0) {
            seq = InterlockedIncrement(&g_DpMpoSeqGen);
        }
        if (UpdateScanBo) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NewBo);
            InterlockedExchange(&g_DpPendingScanOwnerAsid, NewBo ? (LONG)NewBo->OwnerAsid : 0);
        }
        InterlockedExchange(&g_DpMpoFlushFrameCount, (LONG)FrameBeforeFlush);
        InterlockedExchange(&g_DpMpoFlushNeedsHwCheck, HwCheck ? 1 : 0);
        InterlockedExchange(&g_DpMpoPendingTicks, 0);
        KeMemoryBarrier();
        InterlockedExchange(&g_DpMpoFlushPendingSeq, seq);
    } else if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0) == 0) {
        if (UpdateScanBo) {
            A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                (PVOID volatile *)&g_DpActiveScanBo, NewBo);
            InterlockedExchange(&g_DpActiveScanOwnerAsid, NewBo ? (LONG)NewBo->OwnerAsid : 0);
            InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
            InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
            if (oldBo != NewBo) {
                if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
                    KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
                } else {
                    InterlockedExchange(&g_MpoScanReleased, 1);
                }
            }
        }
        g_DpLatchedAddr = PrimaryAddr;
        if (PresentId != 0ULL) {
            InterlockedExchange64(&g_DpMpoLatchedPresentId, (LONG64)PresentId);
        }
    }
    if (UpdateScanBo && HwAddrChanged && NewBo != NULL && NewBo->IsCompositorBo) {
        MsmNotifyCompositorFlip();
    }
}

static BOOLEAN DpVsyncNotifyRoutine(PVOID Ctx)
{
    LARGE_INTEGER qFreq = { 0 };
    LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN t1En = (BOOLEAN)(t1Src >= 0 && t1Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t1Src], 0, 0) != 0);
    LONG dpFlushSeq;

    UNREFERENCED_PARAMETER(Ctx);
    if (!t1En || !g_DispStarted || g_DispDxgk.DxgkCbNotifyInterrupt == NULL) {
        return FALSE;
    }

    /* Promote Committed -> Hardware-Latched ONLY after DPU9 INTF_0 VBlank latches
     * CTL2_FLUSH (or INTF_0 frame counter advances), matching Target 0 VsyncNotifyRoutine. */
    dpFlushSeq = InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, 0);
    if (dpFlushSeq != 0) {
        BOOLEAN latched = TRUE;
        LONG ticks = InterlockedIncrement(&g_DpMpoPendingTicks);
        if (InterlockedCompareExchange(&g_DpMpoFlushNeedsHwCheck, 0, 0) != 0 &&
            InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_MdpVa != NULL && g_DispCcVa != NULL &&
            IsG116GateOpenQuiet(g_DispCcVa)) {
            int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
            ULONG dpFlushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
            ULONG ctlFlush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
            ULONG curFrame = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
            ULONG flipFrame = (ULONG)InterlockedCompareExchange(&g_DpMpoFlushFrameCount, 0, 0);
            latched = a740_dpu_is_flip_latched(ctlFlush, dpFlushMask, curFrame, flipFrame, ticks) ? TRUE : FALSE;
        }
        if (latched) {
            LONG64 commId = InterlockedCompareExchange64(&g_DpMpoCommittedPresentId, 0, 0);
            PHYSICAL_ADDRESS commAddr = g_DpCommittedAddr;
            if (InterlockedCompareExchange(&g_DpMpoFlushPendingSeq, 0, dpFlushSeq) == dpFlushSeq) {
                A740_BO *latchedBo = (A740_BO *)InterlockedExchangePointer(
                    (PVOID volatile *)&g_DpPendingScanBo, NULL);
                LONG latchedAsid = InterlockedExchange(&g_DpPendingScanOwnerAsid, 0);
                A740_BO *oldBo = (A740_BO *)InterlockedExchangePointer(
                    (PVOID volatile *)&g_DpActiveScanBo, latchedBo);
                InterlockedExchange(&g_DpActiveScanOwnerAsid, latchedAsid);
                if (oldBo != latchedBo) {
                    InterlockedExchange(&g_MpoScanReleased, 1);
                }
                InterlockedExchange64(&g_DpMpoLatchedPresentId, commId);
                g_DpLatchedAddr = commAddr;
                InterlockedExchange(&g_DpMpoPendingTicks, 0);
            }
        }
    }

    DXGKARGCB_NOTIFY_INTERRUPT_DATA dpV;
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 dpMpoInfo[4];
    RtlZeroMemory(&dpV, sizeof(dpV));
    if (InterlockedCompareExchange(&g_DpMpoActive, 0, 0) != 0) {
        LONG dcnt = InterlockedCompareExchange(&g_DpMpoPlaneCount, 0, 0);
        ULONGLONG dLatchId = (ULONGLONG)InterlockedCompareExchange64(&g_DpMpoLatchedPresentId, 0, 0);
        if (dcnt < 1) dcnt = 1;
        if (dcnt > 4) dcnt = 4;
        RtlZeroMemory(dpMpoInfo, sizeof(dpMpoInfo));
        for (LONG i = 0; i < dcnt; i++) {
            dpMpoInfo[i].LayerIndex = (DWORD)g_DpMpoLayerIds[i];
            dpMpoInfo[i].PresentId = (i == 0) ? dLatchId : g_DpMpoPresentIds[i];
            dpMpoInfo[i].Flags.Value = 0u;
        }
        dpV.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 1u;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = (UINT)dcnt;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = dpMpoInfo;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency = 19200000ULL;
        dpV.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = HwReady() ? HwTimestamp() : (ULONGLONG)qNow.QuadPart;
    } else {
        dpV.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
        dpV.CrtcVsync.VidPnTargetId = 1u;
        dpV.CrtcVsync.PhysicalAddress = (g_DpLatchedAddr.QuadPart != 0) ? g_DpLatchedAddr
                                      : ((g_DpCommittedAddr.QuadPart != 0) ? g_DpCommittedAddr : g_DpFlipAddr);
    }
    g_DispDxgk.DxgkCbNotifyInterrupt(g_DispDxgk.DeviceHandle, &dpV);
    g_DispDxgk.DxgkCbQueueDpc(g_DispDxgk.DeviceHandle);
    return TRUE;
}

static LONGLONG DispComputeNextDpVsyncDelay100ns(BOOLEAN InitialSnap)
{
    UINT hTot = g_DpCommitTiming.h_active + g_DpCommitTiming.h_blank;
    UINT vTot = g_DpCommitTiming.v_active + g_DpCommitTiming.v_blank;
    UINT vAct = g_DpCommitTiming.v_active;
    UINT pclkKhz = g_DpCommitTiming.pixel_clk_khz;
    UINT dpHz = (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u)
              ? g_DpCommitTiming.refresh_hz : 60u;
    LONGLONG basePeriod = (hTot > 0u && vTot > 0u && pclkKhz > 0u)
                        ? (LONGLONG)(((ULONGLONG)hTot * (ULONGLONG)vTot * 10000ULL) / (ULONGLONG)pclkKhz)
                        : (10000000LL / (LONGLONG)dpHz);
    if (basePeriod < 25000LL) basePeriod = 25000LL;     /* <= 400 Hz cap */
    if (basePeriod > 500000LL) basePeriod = 500000LL;   /* >= 20 Hz floor */

    /* Phase-lock Target 1 VSync ~0.55 ms AFTER line 0 hardware VSync / CTL2_FLUSH latch.
     * On 1080p@144Hz (vTot=1125, 6.17 us/line), VBP alone (vStart-4 ~= 37 lines = 0.23 ms)
     * is narrower than Windows ExSetTimer jitter (+/-0.35-0.45 ms), so early wakeups fired
     * before line 0, found CTL2_FLUSH unlatched, and stalled dxgkrnl for 1-2 extra VBlanks.
     * Targeting max(vStart - 4, ~8% of vTot) (~line 90 = 0.55 ms on 1080p@144Hz) guarantees
     * curLine > 0 after hardware latch on every single VSync tick while leaving >91% of the
     * frame for DWM/app flips. */
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa) &&
        vAct > 0u && vTot > vAct && vTot <= 6000u) {
        ULONG curLine = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_LINE_COUNT);
        if (curLine < vTot) {
            UINT vStart = (g_DpCommitTiming.v_blank > g_DpCommitTiming.v_front_porch)
                        ? (g_DpCommitTiming.v_blank - g_DpCommitTiming.v_front_porch) : 0u;
            ULONG vbpLine = (vStart >= 8u) ? (vStart - 4u)
                          : ((vStart >= 2u) ? (vStart / 2u) : 1u);
            ULONG safeLine = (vTot * 8u) / 100u;
            if (safeLine < 48u) safeLine = 48u;
            if (safeLine > 160u) safeLine = 160u;
            if (safeLine > (vTot / 4u)) safeLine = vTot / 4u;
            ULONG targetLine = (vbpLine > safeLine) ? vbpLine : safeLine;
            if (InitialSnap) {
                ULONG linesRem = (curLine < targetLine)
                               ? (targetLine - curLine)
                               : (vTot - curLine + targetLine);
                if (linesRem < (vTot / 4u)) {
                    linesRem += vTot;
                }
                return ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vTot;
            }
            LONG errLines = (LONG)curLine - (LONG)targetLine;
            LONG halfV = (LONG)(vTot / 2u);
            if (errLines > halfV) errLines -= (LONG)vTot;
            if (errLines < -halfV) errLines += (LONG)vTot;
            LONGLONG err100ns = ((LONGLONG)errLines * basePeriod) / (LONGLONG)vTot;
            LONGLONG corr = err100ns / 2LL;
            LONGLONG maxCorr = basePeriod / 12LL;
            if (corr > maxCorr) corr = maxCorr;
            if (corr < -maxCorr) corr = -maxCorr;
            return basePeriod - corr;
        }
    }
    return basePeriod;
}

static EXT_CALLBACK DpVsyncTimerCb;
static VOID DpVsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_DpVsyncEnabled, 0, 0) == 0) {
        return;
    }
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, DpVsyncNotifyRoutine, NULL, 0, &ret);
    }
    if (g_MpoScanReleaseEvtInit &&
        (InterlockedExchange(&g_MpoScanReleased, 0) != 0 ||
         InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0)) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_DpVsyncTimer != NULL && InterlockedCompareExchange(&g_DpVsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONGLONG delay100ns = DispComputeNextDpVsyncDelay100ns(FALSE);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_DpVsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static LONGLONG DispComputeNextVsyncDelay100ns(LONG Hz, BOOLEAN InitialSnap)
{
    /* Exact panel period: 144Hz (htotal=627 -> 143.92Hz = 69480), 120Hz (83333), 60Hz (166667) */
    LONGLONG basePeriod = (Hz >= 135) ? 69480LL : ((Hz >= 100) ? 83333LL : 166667LL);

    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        ULONG vtotal = g_IntfVtotal;
        ULONG vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        if (vtotal > vAct && vtotal <= 6000u) {
            ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            if (curLine < vtotal) {
                /* Lock software VSync to line 120 inside VBP (hardware VSync edge & CTL_FLUSH
                 * latch occur at line 0; active scanout starts at line 140). Firing ~0.40-0.45 ms
                 * after line 0 keeps curLine > 0 even under +/-0.35 ms OS timer jitter while
                 * still completing before active scanout, and the continuous signed phase loop
                 * eliminates the discontinuous vtotal/8 cliff stutter at 60/120/144 Hz. */
                const ULONG targetLine = 120u;
                if (InitialSnap) {
                    ULONG linesRem = (curLine < targetLine)
                                   ? (targetLine - curLine)
                                   : (vtotal - curLine + targetLine);
                    if (linesRem < (vtotal / 4u)) {
                        linesRem += vtotal;
                    }
                    return ((LONGLONG)linesRem * basePeriod) / (LONGLONG)vtotal;
                }
                LONG errLines = (LONG)curLine - (LONG)targetLine;
                LONG halfV = (LONG)(vtotal / 2u);
                if (errLines > halfV) errLines -= (LONG)vtotal;
                if (errLines < -halfV) errLines += (LONG)vtotal;
                LONGLONG err100ns = ((LONGLONG)errLines * basePeriod) / (LONGLONG)vtotal;
                LONGLONG corr = err100ns / 2LL; /* smooth K=0.5 proportional phase lock */
                LONGLONG maxCorr = basePeriod / 12LL; /* +/-8.3% max slew */
                if (corr > maxCorr) corr = maxCorr;
                if (corr < -maxCorr) corr = -maxCorr;
                return basePeriod - corr;
            }
        }
    }
    return basePeriod;
}

static EXT_CALLBACK MpoScanWaitTimerCb;
static VOID MpoScanWaitTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
}

static EXT_CALLBACK MpoFlushTimerCb;
static VOID MpoFlushTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);
    if (g_MpoFlushEvtInit) {
        KeSetEvent(&g_MpoFlushEvt, IO_NO_INCREMENT, FALSE);
    }
}

static EXT_CALLBACK VsyncTimerCb;
static VOID VsyncTimerCb(PEX_TIMER Timer, PVOID Ctx)
{
    BOOLEAN ret = FALSE;
    KIRQL irql;
    UNREFERENCED_PARAMETER(Timer);
    UNREFERENCED_PARAMETER(Ctx);

    if (!g_DispStarted || InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) == 0) {
        return;
    }
    if (g_DispDxgk.DxgkCbSynchronizeExecution != NULL) {
        (void)g_DispDxgk.DxgkCbSynchronizeExecution(
            g_DispDxgk.DeviceHandle, VsyncNotifyRoutine, NULL, 0, &ret);
    }
    if (g_MpoScanReleaseEvtInit &&
        (InterlockedExchange(&g_MpoScanReleased, 0) != 0 ||
         InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0)) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    if (g_MpoFlushEvtInit) {
        KeSetEvent(&g_MpoFlushEvt, IO_NO_INCREMENT, FALSE);
    }
    /* Re-arm one-shot high-res timer phase-locked to hardware DPU9 INTF_1 VBlank */
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (g_DispStarted && g_VsyncTimer != NULL && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
        EXT_SET_PARAMETERS params;
        LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
        LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, FALSE);
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

static volatile LONG g_DispLowPower = 0;
static PVOID g_DispPowerCbReg = NULL;
/* Shared internal-panel / external-DP state broadcast -> NovatekTouch (\Callback\WinShengPanelState):
 * bits [31:24] = 0x50 ('P') magic, bit 0 = internal panel ON, bit 1 = external DP active.
 * Enables NovatekTouch to switch seamlessly into 12.4" Windows Precision Touchpad mode during Second-screen-only! */
#define WINSHENG_PANEL_STATE_MAGIC  0x50u
#define WINSHENG_PANEL_STATE_PACK(_panelOn, _dpOn) \
    (((ULONG)WINSHENG_PANEL_STATE_MAGIC << 24) | ((_panelOn) ? 1u : 0u) | ((_dpOn) ? 2u : 0u))
static PCALLBACK_OBJECT g_PanelStateCbObj = NULL;
static PCALLBACK_OBJECT g_PanelStateReqObj = NULL;
static PVOID            g_PanelStateReqReg = NULL;
static volatile LONG    g_LastPanelStatePacked = 0;

static VOID DispPublishPanelState(BOOLEAN Force)
{
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN tgt0InTopo = (BOOLEAN)(t0Src >= 0);
    BOOLEAN dpLive     = (BOOLEAN)(t1Src >= 0 && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0);
    BOOLEAN panelOn    = (BOOLEAN)(tgt0InTopo && InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0);
    /* STRICT: bit 1 (Precision Touchpad trigger) is ONLY set in Second-screen-only (!tgt0InTopo && dpLive) —
     * NEVER in PC-only, Extend, Clone, or sleep! */
    BOOLEAN secondOnly = (BOOLEAN)(!tgt0InTopo && dpLive);
    ULONG packed = WINSHENG_PANEL_STATE_PACK(panelOn, secondOnly);
    LONG prev = InterlockedExchange(&g_LastPanelStatePacked, (LONG)packed);
    if ((Force || (ULONG)prev != packed) && g_PanelStateCbObj != NULL) {
        ExNotifyCallback(g_PanelStateCbObj, (PVOID)(ULONG_PTR)packed, NULL);
        LogPrint("disp: PanelState -> panelOn=%u secondOnly=%u (t0=%ld t1=%ld dpAct=%ld packed=0x%08x)\n",
                 panelOn ? 1u : 0u, secondOnly ? 1u : 0u, t0Src, t1Src,
                 InterlockedCompareExchange(&g_DpActive, 0, 0), packed);
    }
}

static VOID DispPanelStateReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2)
{
    UNREFERENCED_PARAMETER(CallbackContext);
    UNREFERENCED_PARAMETER(Argument1);
    UNREFERENCED_PARAMETER(Argument2);
    DispPublishPanelState(TRUE);
}
/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const GUID kDispGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};
static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context);

NTSTATUS DispStart(PDXGKRNL_INTERFACE Dxgk)
{
    NTSTATUS st;

    if (Dxgk == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlCopyMemory(&g_DispDxgk, Dxgk, sizeof(g_DispDxgk));
    if (!g_ScanLockInit) {
        KeInitializeMutex(&g_ScanLock, 0);
        g_ScanLockInit = TRUE;
    }
    if (!g_BacklightLockInit) {
        KeInitializeMutex(&g_BacklightLock, 0);
        g_BacklightLockInit = TRUE;
    }
    KeInitializeSpinLock(&g_VsyncLock);
    KeInitializeSpinLock(&g_DirectFlipLock);
    g_LutActive = FALSE;
    RtlZeroMemory(&g_PostInfo, sizeof(g_PostInfo));

    if (g_DispDxgk.DxgkCbAcquirePostDisplayOwnership != NULL) {
        st = g_DispDxgk.DxgkCbAcquirePostDisplayOwnership(g_DispDxgk.DeviceHandle, &g_PostInfo);
        LogPrint("disp: AcquirePostDisplayOwnership -> %08x (%ux%u pitch=%u pa=0x%llx fmt=%u)\n",
                 st, g_PostInfo.Width, g_PostInfo.Height, g_PostInfo.Pitch,
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_PostInfo.ColorFormat);
    }
    if (g_PostInfo.Width == 0 || g_PostInfo.Height == 0) {
        g_PostInfo.Width = SHENG_FB_WIDTH;
        g_PostInfo.Height = SHENG_FB_HEIGHT;
    }
    if (g_PostInfo.Pitch < g_PostInfo.Width * 4u) {
        g_PostInfo.Pitch = g_PostInfo.Width * 4u;
    }
    if (g_PostInfo.ColorFormat == D3DDDIFMT_UNKNOWN) {
        g_PostInfo.ColorFormat = D3DDDIFMT_X8R8G8B8;
    }
    if (g_PostInfo.PhysicAddress.QuadPart == 0) {
        g_PostInfo.PhysicAddress.QuadPart = (LONGLONG)SHENG_FB_PA_DEFAULT;
    }
    if (g_PostInfo.PhysicAddress.QuadPart != (LONGLONG)SHENG_FB_PA_DEFAULT) {
        LogPrint("disp: WARNING post FB pa=0x%llx != expected 0x%llx\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)SHENG_FB_PA_DEFAULT);
    }
    g_PostInfo.TargetId = 0;
    g_PostInfo.AcpiId = 0;

    g_FbBytes = (SIZE_T)g_PostInfo.Pitch * (SIZE_T)g_PostInfo.Height;
    g_FbVa = MmMapIoSpaceEx(g_PostInfo.PhysicAddress, g_FbBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (g_FbVa == NULL) {
        LogPrint("disp: MmMapIoSpaceEx(0x%llx, %llu) failed!\n",
                 (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, (ULONGLONG)g_FbBytes);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    g_ShadowVa = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, g_FbBytes, A740_POOL_TAG);
    g_ShadowDirty = TRUE;
    {
        PHYSICAL_ADDRESS mdpPa, ccPa;
        mdpPa.QuadPart = (LONGLONG)MDP_BASE_PA;
        ccPa.QuadPart  = (LONGLONG)DISP_CC_BASE_PA;
        g_MdpVa    = (volatile UCHAR *)MmMapIoSpaceEx(mdpPa, MDP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DispCcVa = (volatile UCHAR *)MmMapIoSpaceEx(ccPa, DISP_CC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        g_DirectFlipCount = 0;
        g_LastDirectPa = 0;
        g_ZeroCopyHwVerified = FALSE;
        g_OrigUnpackValid = FALSE;
        /* Auto-discover exact active DPU 9.0 SSPP pipes & CTL_n carrying ABL splash FB
         * (mainline dpu_9_0_sm8550.h, dpu_hw_ctl.c CTL_FETCH_PIPE_ACTIVE=0x0FC,
         * dpu_hw_sspp.c SRC_SIZE=0x00, SRC_XY=0x08, SRC0_ADDR=0x14, MULTIRECT=0x170) */
        if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
            static const ULONG kPipeOff[8] = {
                DPU_SSPP_VIG0_OFFSET, DPU_SSPP_VIG0_OFFSET + DPU_SSPP_STRIDE,
                DPU_SSPP_VIG0_OFFSET + 2u * DPU_SSPP_STRIDE, DPU_SSPP_VIG0_OFFSET + 3u * DPU_SSPP_STRIDE,
                DPU_SSPP_DMA0_OFFSET, DPU_SSPP_DMA0_OFFSET + DPU_SSPP_STRIDE,
                DPU_SSPP_DMA0_OFFSET + 2u * DPU_SSPP_STRIDE, DPU_SSPP_DMA0_OFFSET + 3u * DPU_SSPP_STRIDE
            };
            static const ULONG kPipeFlush[8] = {
                DPU_FLUSH_VIG0, DPU_FLUSH_VIG1, DPU_FLUSH_VIG2, DPU_FLUSH_VIG3,
                DPU_FLUSH_DMA0, DPU_FLUSH_DMA1, DPU_FLUSH_DMA2, DPU_FLUSH_DMA3
            };
            ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
            ULONG rightFbPa = fbPa + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4u);
            ULONG leftOff = 0, rightOff = 0, flushMask = 0, ctlOff = 0, fetchAct = 0;
            BOOLEAN rightUsesSrcXy = FALSE;
            for (ULONG c = 0; c < DPU_CTL_COUNT; c++) {
                ULONG off = DPU_CTL0_OFFSET + c * DPU_CTL_STRIDE;
                if (MmioR32(g_MdpVa, off + DPU_CTL_INTF_ACTIVE) != 0u) {
                    ctlOff = off;
                    fetchAct = MmioR32(g_MdpVa, off + 0x0FCu); /* CTL_FETCH_PIPE_ACTIVE */
                    break;
                }
            }
            for (ULONG p = 0; p < 8u; p++) {
                ULONG a = MmioR32(g_MdpVa, kPipeOff[p] + DPU_SSPP_SRC0_ADDR);
                ULONG sz = MmioR32(g_MdpVa, kPipeOff[p] + 0x00u);   /* SSPP_SRC_SIZE */
                ULONG xy = MmioR32(g_MdpVa, kPipeOff[p] + 0x08u);   /* SSPP_SRC_XY */
                ULONG mr = MmioR32(g_MdpVa, kPipeOff[p] + 0x170u);  /* SSPP_MULTIRECT_OPMODE */
                if (a != 0u) {
                    LogPrint("disp: DPU9 pipe[%u]@0x%x src0=0x%x sz=0x%x xy=0x%x mr=0x%x\n",
                             p, kPipeOff[p], a, sz, xy, mr);
                }
                if (a == fbPa && leftOff == 0) {
                    leftOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == rightFbPa && rightOff == 0) {
                    rightOff = kPipeOff[p];
                    flushMask |= kPipeFlush[p];
                } else if (a == fbPa && leftOff != 0 && rightOff == 0) {
                    /* Dual-DSI right half using same base PA + SSPP_SRC_XY horizontal offset */
                    rightOff = kPipeOff[p];
                    rightUsesSrcXy = TRUE;
                    flushMask |= kPipeFlush[p];
                }
            }
            if (leftOff != 0 && rightOff != 0 && ctlOff != 0) {
                g_LeftSsppOff = leftOff;
                g_RightSsppOff = rightOff;
                g_OrigLeftUnpack = MmioR32(g_MdpVa, leftOff + DPU_SSPP_SRC_UNPACK_PATTERN);
                g_OrigRightUnpack = MmioR32(g_MdpVa, rightOff + DPU_SSPP_SRC_UNPACK_PATTERN);
                g_CurLeftUnpack = g_OrigLeftUnpack;
                g_CurRightUnpack = g_OrigRightUnpack;
                g_OrigUnpackValid = TRUE;
                g_OrigLm0Op = MmioR32(g_MdpVa, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OP_MODE);
                g_OrigLm1Op = MmioR32(g_MdpVa, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OP_MODE);
                g_OrigLmValid = TRUE;
                g_ActiveCtlOff = ctlOff;
                g_ActiveFlushMask = flushMask;
                g_RightUsesSrcXy = rightUsesSrcXy;
                /* Keep ABL's MDSS SMMU CB intact during boot/splash; defer M=0 identity switch
                 * until the first contiguous <4GB GPU primary BO flip in DispTryZeroCopyDirectScanout. */
                g_ZeroCopyHwVerified = TRUE;
                g_MdssSmmuAttempted = FALSE;
                g_MdssSmmuActive = FALSE;
                {
                    ULONG ctlLm0 = MmioR32(g_MdpVa, ctlOff + DPU9_MPO_CTL_LAYER_LM0);
                    ULONG ctlLm1 = MmioR32(g_MdpVa, ctlOff + DPU9_MPO_CTL_LAYER_LM1);
                    ULONG lOutXy = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_OUT_XY);
                    ULONG rOutXy = MmioR32(g_MdpVa, rightOff + DPU9_MPO_SSPP_OUT_XY);
                    ULONG lFmt   = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SRC_FORMAT);
                    ULONG lm0Sz  = MmioR32(g_MdpVa, DPU9_MPO_LM0_OFF + DPU9_MPO_LM_OUT_SIZE);
                    ULONG lm1Sz  = MmioR32(g_MdpVa, DPU9_MPO_LM1_OFF + DPU9_MPO_LM_OUT_SIZE);
                    ULONG ablOp  = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SRC_OP_MODE);
                    ULONG ablDng = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_DANGER_LUT);
                    ULONG ablSaf = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_SAFE_LUT);
                    ULONG ablCq0 = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CREQ_LUT_0);
                    ULONG ablCq1 = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CREQ_LUT_1);
                    ULONG ablQos = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_QOS_CTRL);
                    ULONG ablCdp = MmioR32(g_MdpVa, leftOff + DPU9_MPO_SSPP_CDP_CNTL);
                    ULONG ablUfc = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_UNDERFLOW_COLOR);
                    ULONG ablUdr = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_UNDERRUN_CNT);
                    LogPrint("disp: DPU9 pipes discovered left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x unpack=0x%08x/0x%08x zeroCopy=deferred\n",
                             leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct,
                             g_OrigLeftUnpack, g_OrigRightUnpack);
                    LogPrint("disp: DPU9 ABL state ctlLm=0x%08x/0x%08x lmOp=0x%08x/0x%08x lmSz=0x%08x/0x%08x outXy=0x%08x/0x%08x fmt=0x%08x\n",
                             ctlLm0, ctlLm1, g_OrigLm0Op, g_OrigLm1Op, lm0Sz, lm1Sz, lOutXy, rOutXy, lFmt);
                    LogPrint("disp: DPU9 ABL qos op=0x%x dng=0x%x saf=0x%x cq=0x%x/0x%x qos=0x%x cdp=0x%x ufCol=0x%x udr=%u\n",
                             ablOp, ablDng, ablSaf, ablCq0, ablCq1, ablQos, ablCdp, ablUfc, ablUdr);
                }
            } else {
                LogPrint("disp: DPU9 probe fb=0x%x/0x%x -> left=0x%x right=0x%x xyMode=%u ctl=0x%x fetch=0x%x (using safe copy)\n",
                         fbPa, rightFbPa, leftOff, rightOff, rightUsesSrcXy ? 1u : 0u, ctlOff, fetchAct);
            }
            /* Probe live DPU9 INTF_1 (DSI0) timing engine for hardware VSync PLL + 120Hz verification */
            {
                ULONG en = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_TIMING_EN);
                ULONG hsync = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL);
                ULONG vper = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_VSYNC_PERIOD_F0);
                ULONG htotal = (hsync >> 16) & 0xFFFFu;
                ULONG vtotal = (htotal >= 500u && htotal <= 8000u) ? (vper / htotal) : 0u;
                if ((en & 1u) != 0u && vtotal > SHENG_FB_HEIGHT && vtotal <= 6000u) {
                    MmioW32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_LINE_CNT_EN, 1u);
                    ULONG lcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                    ULONG fcnt = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG);
                    g_IntfVtotal = vtotal;
                    g_IntfBootHtotal = htotal;
                    g_IntfBootVtotal = vtotal;
                    g_IntfTimingValid = TRUE;
                    LogPrint("disp: DPU9 INTF1 LIVE en=%u htotal=%u vtotal=%u line=%u frame=%u (PLL active)\n",
                             en, htotal, vtotal, lcnt, fcnt);
                    if (vtotal >= 4250u && vtotal <= 4550u) {
                        /* Panel booted at 60 Hz — switch immediately to native 120 Hz! */
                        DispHwSetRefreshHz(120u);
                    }
                } else {
                    g_IntfTimingValid = FALSE;
                    LogPrint("disp: DPU9 INTF1 probe en=%u hsync=0x%x vper=0x%x htotal=%u vtotal=%u\n",
                             en, hsync, vper, htotal, vtotal);
                }
            }
        }
        LogPrint("disp: sheng zero-copy MDP direct scanout mapped mdp=%p cc=%p verified=%u\n",
                 g_MdpVa, g_DispCcVa, g_ZeroCopyHwVerified ? 1u : 0u);
    }

    g_FlipAlloc = NULL;
    g_FlipAddr.QuadPart = 0;
    g_CommittedFlipAddr.QuadPart = 0;
    g_LatchedFlipAddr.QuadPart = 0;
    g_MpoActive = 0;
    g_MpoPlaneCount = 0;
    g_MpoPendingPresentId = 0;
    g_MpoCommittedPresentId = 0;
    g_MpoLatchedPresentId = 0;
    g_MpoFlushPendingSeq = 0;
    g_MpoPendingTicks = 0;
    g_MpoFlushFrameCount = 0;
    g_MpoFlushNeedsHwCheck = 0;
    g_VsyncEnabled = 0;
    g_DpVsyncEnabled = 0;
    g_TargetHz = 120;
    g_HwPanelHz = 0;
    g_ScanCount = 0;
    g_ScanWinCount = 0;
    g_ScanUsSum = 0;
    g_ScanUsMax = 0;
    g_ScanRowsSum = 0;
    g_FlipCount = 0;
    g_LastVsyncQpc = 0;
    g_TargetDbv = -1;
    g_AppliedDbv = -1;
    g_ScanPending = 0;

    g_VsyncTimer = ExAllocateTimer(VsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    g_DpVsyncTimer = ExAllocateTimer(DpVsyncTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    if (g_VsyncTimer == NULL || g_DpVsyncTimer == NULL) {
        LogPrint("disp: ExAllocateTimer(EX_TIMER_HIGH_RESOLUTION) failed!\n");
        if (g_VsyncTimer != NULL) {
            (void)ExDeleteTimer(g_VsyncTimer, TRUE, TRUE, NULL);
            g_VsyncTimer = NULL;
        }
        if (g_DpVsyncTimer != NULL) {
            (void)ExDeleteTimer(g_DpVsyncTimer, TRUE, TRUE, NULL);
            g_DpVsyncTimer = NULL;
        }
        if (g_ShadowVa != NULL) {
            ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
            g_ShadowVa = NULL;
        }
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    KeInitializeDpc(&g_ScanDpc, ScanDpc, NULL);
    KeInitializeEvent(&g_MpoScanReleaseEvt, NotificationEvent, FALSE);
    g_MpoScanReleaseEvtInit = TRUE;
    g_MpoScanWaitTimer = ExAllocateTimer(MpoScanWaitTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    KeInitializeEvent(&g_MpoFlushEvt, NotificationEvent, FALSE);
    g_MpoFlushEvtInit = TRUE;
    g_MpoFlushTimer = ExAllocateTimer(MpoFlushTimerCb, NULL, EX_TIMER_HIGH_RESOLUTION);
    InterlockedExchange(&g_MpoScanWaiters, 0);
    InterlockedExchange(&g_MpoScanWaitSkipped, 0);
    InterlockedExchange(&g_MpoScanWaitTimeouts, 0);
    InterlockedExchange(&g_MpoBusyFlushWaits, 0);
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        InterlockedExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
    }
    InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
    InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
    InterlockedExchange(&g_MpoScanReleased, 0);
    g_DispStarted = TRUE;

    /* Hardware-backed EX_TIMER_HIGH_RESOLUTION timers (g_VsyncTimer / g_DpVsyncTimer) already deliver
     * sub-millisecond VSync precision on ARM64 without raising global OS timer tick resolution to 0.5 ms!
     * Leaving global ExSetTimerResolution at Windows default (15.625 ms) cuts idle timer interrupts dramatically. */
    g_TimerResSet = FALSE;

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_CloneKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_CloneDoneEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_CloneStopEvent, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispCloneWorkerThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_CloneThread, NULL))) {
                g_CloneThread = NULL;
                KeSetEvent(&g_CloneStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_ScanKickEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_ScanStopEvent, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispScanThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_ScanThread, NULL))) {
                g_ScanThread = NULL;
                KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    {
        HANDLE th = NULL;
        KeInitializeEvent(&g_BrightKick, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_BrightStop, NotificationEvent, FALSE);
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DispBrightThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_BrightThread, NULL))) {
                g_BrightThread = NULL;
                KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    if (g_IntfTimingValid && g_IntfBootHtotal >= 600u && g_IntfBootHtotal <= 660u) {
        g_HwPanelHz = 144u;
    } else if (g_IntfTimingValid && g_IntfBootVtotal >= 4250u) {
        g_HwPanelHz = 60u;
    } else {
        g_HwPanelHz = 120u;
    }
    KeInitializeMutex(&g_MdssIovaLock, 0);
    g_MdssIovaLockInit = TRUE;
    RtlZeroMemory(g_MdssSlots, sizeof(g_MdssSlots));
    if (g_ZeroCopyHwVerified && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE) && !g_MdssSmmuAttempted) {
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
        }
    }
    DpInitAndProbe();

    InterlockedExchange(&g_DispLowPower, 0);
    if (g_DispPowerCbReg == NULL) {
        NTSTATUS pst = PoRegisterPowerSettingCallback(
            NULL, &kDispGuidConsoleDisplayState, DispConsoleDisplayCb, NULL, &g_DispPowerCbReg);
        LogPrint("disp: PoRegisterPowerSettingCallback(CONSOLE_DISPLAY_STATE) -> 0x%08x\n", pst);
    }
    if (g_PanelStateCbObj == NULL) {
        UNICODE_STRING pubName, reqName;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&pubName, L"\\Callback\\WinShengPanelState");
        InitializeObjectAttributes(&oa, &pubName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&g_PanelStateCbObj, &oa, TRUE, TRUE);
        RtlInitUnicodeString(&reqName, L"\\Callback\\WinShengPanelStateReq");
        InitializeObjectAttributes(&oa, &reqName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&g_PanelStateReqObj, &oa, TRUE, TRUE)) && g_PanelStateReqObj != NULL) {
            g_PanelStateReqReg = ExRegisterCallback(g_PanelStateReqObj, DispPanelStateReqCb, NULL);
        }
        DispPublishPanelState(TRUE);
    }

    LogPrint("disp: started %ux%u @ %uHz (fb=0x%llx->%p shadow=%p bytes=%llu hiResVsync=1 scanThread=%u brightAsync=1 dp=target1)\n",
             g_PostInfo.Width, g_PostInfo.Height,
             g_HwPanelHz ? g_HwPanelHz : 120u,
             (ULONGLONG)g_PostInfo.PhysicAddress.QuadPart, g_FbVa, g_ShadowVa, (ULONGLONG)g_FbBytes,
             (g_ScanThread != NULL) ? 1u : 0u);
    return STATUS_SUCCESS;
}

VOID DispStop(VOID)
{
    KIRQL irql;
    PEX_TIMER vt = NULL;
    PEX_TIMER dvt = NULL;

    if (!g_DispStarted) {
        return;
    }
    if (g_DispPowerCbReg != NULL) {
        (void)PoUnregisterPowerSettingCallback(g_DispPowerCbReg);
        g_DispPowerCbReg = NULL;
    }
    if (g_PanelStateReqReg != NULL) {
        ExUnregisterCallback(g_PanelStateReqReg);
        g_PanelStateReqReg = NULL;
    }
    if (g_PanelStateReqObj != NULL) {
        ObDereferenceObject(g_PanelStateReqObj);
        g_PanelStateReqObj = NULL;
    }
    if (g_PanelStateCbObj != NULL) {
        ObDereferenceObject(g_PanelStateCbObj);
        g_PanelStateCbObj = NULL;
    }
    /* MUST stop DPU9 INTF_0 (VIG2->LM2->PP2->CTL2) and let 1 frame drain BEFORE DpStop()
     * gates DISP_CC DPTX0 pixel/link clocks, otherwise MDSS hangs on gated INTF_0! */
    if (g_ScanLockInit && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        DispDpPipelineDisable();
        KeReleaseMutex(&g_ScanLock, FALSE);
        {
            LARGE_INTEGER dt;
            dt.QuadPart = -250000LL; /* 25 ms (> 1 frame at 60 Hz) */
            KeDelayExecutionThread(KernelMode, FALSE, &dt);
        }
    }
    DpStop();
    PEX_TIMER swt = NULL;
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    g_DispStarted = FALSE;
    InterlockedExchange(&g_VsyncEnabledSrc[0], 0);
    InterlockedExchange(&g_VsyncEnabledSrc[1], 0);
    InterlockedExchange(&g_VsyncEnabled, 0);
    InterlockedExchange(&g_DpVsyncEnabled, 0);
    vt = g_VsyncTimer;
    g_VsyncTimer = NULL;
    dvt = g_DpVsyncTimer;
    g_DpVsyncTimer = NULL;
    swt = g_MpoScanWaitTimer;
    g_MpoScanWaitTimer = NULL;
    if (vt != NULL) {
        (void)ExCancelTimer(vt, NULL);
    }
    if (dvt != NULL) {
        (void)ExCancelTimer(dvt, NULL);
    }
    if (swt != NULL) {
        (void)ExCancelTimer(swt, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);

    if (vt != NULL) {
        (void)ExDeleteTimer(vt, TRUE, TRUE, NULL);
    }
    if (dvt != NULL) {
        (void)ExDeleteTimer(dvt, TRUE, TRUE, NULL);
    }
    if (swt != NULL) {
        (void)ExDeleteTimer(swt, TRUE, TRUE, NULL);
    }
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }

    KeFlushQueuedDpcs();

    if (g_MpoFlushEvtInit) {
        KeSetEvent(&g_MpoFlushEvt, IO_NO_INCREMENT, FALSE);
    }
    if (g_ScanThread != NULL) {
        KeSetEvent(&g_ScanStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_ScanThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_ScanThread);
        g_ScanThread = NULL;
    }
    if (g_MpoFlushTimer != NULL) {
        (void)ExDeleteTimer(g_MpoFlushTimer, TRUE, TRUE, NULL);
        g_MpoFlushTimer = NULL;
    }

    if (g_CloneThread != NULL) {
        KeSetEvent(&g_CloneStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_CloneThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_CloneThread);
        g_CloneThread = NULL;
    }

    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightStop, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_BrightThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_BrightThread);
        g_BrightThread = NULL;
    }

    /* Final DPC barrier after all display threads have exited so g_ScanDpc can never survive unload. */
    KeFlushQueuedDpcs();

    if (g_TimerResSet) {
        (void)ExSetTimerResolution(0u, FALSE);
        g_TimerResSet = FALSE;
    }

    if (g_BacklightLockInit) {
        KeWaitForSingleObject(&g_BacklightLock, Executive, KernelMode, FALSE, NULL);
        KeReleaseMutex(&g_BacklightLock, FALSE);
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    DispDpPipelineDisable();
    DispDpFreeStaging();
    g_DpFlipAlloc = NULL;
    g_FlipAlloc = NULL;
    RtlZeroMemory(g_MpoLayers, sizeof(g_MpoLayers));
    RtlZeroMemory(g_MpoLayerLatch, sizeof(g_MpoLayerLatch));
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        InterlockedExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
    }
    InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
    InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
    if (g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
    RtlZeroMemory(&g_ActiveMpoPlan, sizeof(g_ActiveMpoPlan));
    g_LutActive = FALSE;
    if (g_ShadowVa != NULL) {
        ExFreePoolWithTag(g_ShadowVa, A740_POOL_TAG);
        g_ShadowVa = NULL;
    }
    if (g_FbVa != NULL) {
        MmUnmapIoSpace(g_FbVa, g_FbBytes);
        g_FbVa = NULL;
        g_FbBytes = 0;
    }
    DispRestoreMdssSmmu();
    if (g_MdpVa != NULL) {
        MmUnmapIoSpace((PVOID)g_MdpVa, MDP_SIZE);
        g_MdpVa = NULL;
    }
    if (g_DispCcVa != NULL) {
        MmUnmapIoSpace((PVOID)g_DispCcVa, DISP_CC_SIZE);
        g_DispCcVa = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    LogPrint("disp: stopped\n");
}

VOID DispGetPostInfo(DXGK_DISPLAY_INFORMATION *Info)
{
    if (Info != NULL) {
        *Info = g_PostInfo;
    }
}

VOID DispAllocDestroyed(A740_ALLOCATION *Al)
{
    BOOLEAN mpoHit = FALSE;
    BOOLEAN mpoHasRemaining = FALSE;
    BOOLEAN dpBoHit = FALSE;
    if (!g_DispStarted || Al == NULL) {
        return;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    InterlockedIncrement(&g_MpoLayerSeq);
    KeMemoryBarrier();
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (Al->Bo != NULL) {
            (void)InterlockedCompareExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL, Al->Bo);
            (void)InterlockedCompareExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL, Al->Bo);
        }
        if (g_MpoLayers[l].Alloc == Al) {
            g_MpoLayers[l].Enabled = FALSE;
            g_MpoLayers[l].Alloc = NULL;
            mpoHit = TRUE;
        }
        if (g_MpoLayers[l].Enabled && g_MpoLayers[l].Alloc != NULL) {
            mpoHasRemaining = TRUE;
        }
    }
    if (Al->Bo != NULL) {
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL, Al->Bo) == Al->Bo) {
            dpBoHit = TRUE;
        }
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL, Al->Bo) == Al->Bo) {
            dpBoHit = TRUE;
        }
    }
    KeMemoryBarrier();
    InterlockedIncrement(&g_MpoLayerSeq);
    InterlockedExchange(&g_MpoLastCommittedSeq, 0);

    if (mpoHit) {
        if (mpoHasRemaining && DispCommitMpoSnapshotPassive()) {
            /* Wait >1 VSync (10 ms @ 120 Hz) so DPU9 latches unstaging of the destroyed plane */
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                LARGE_INTEGER latchDelay;
                latchDelay.QuadPart = -100000LL;
                KeDelayExecutionThread(KernelMode, FALSE, &latchDelay);
            }
        } else {
            DispRevertToSplashFb();
        }
    }
    if (g_FlipAlloc == Al) {
        if (!mpoHit) {
            DispRevertToSplashFb();
        }
        g_FlipAlloc = NULL;
    }
    if (g_DpFlipAlloc == Al) {
        if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_DpStagingPa != 0ULL &&
            g_DpLastDirectPa != g_DpStagingPa &&
            g_DpLastDirectPa != g_DpCloneBackPa &&
            g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
            A740_DP_HW_IO mdpIo;
            DispDpMakeMdpIo(&mdpIo);
            a740_dpu9_dp_flip_dual(&mdpIo, (uint32_t)g_DpStagingPa, g_DpStagingPitch,
                                   g_DpCommitTiming.h_active,
                                   (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0));
            g_DpLastDirectPa = g_DpStagingPa;
            DispDpResetCloneSwapState();
        }
        g_DpFlipAlloc = NULL;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    if ((mpoHit || dpBoHit) && g_MpoScanReleaseEvtInit) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }
}

static BOOLEAN DispIsBoScanningWithFlipInFlight(const A740_BO *Bo, BOOLEAN AllowNoFlipSkip, BOOLEAN *OutHasPendingDiff, BOOLEAN *OutSkippedDeadlock)
{
    if (OutHasPendingDiff != NULL) *OutHasPendingDiff = FALSE;
    if (OutSkippedDeadlock != NULL) *OutSkippedDeadlock = FALSE;
    if (Bo == NULL || !g_DispStarted) {
        return FALSE;
    }

    /* Target 0 (Internal Dual-DSI Panel) */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
        BOOLEAN flipQueued = (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) !=
                              InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0));
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            A740_BO *pendBo = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL, NULL);
            A740_BO *actBo  = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL, NULL);
            int res = a740_disp_bo_scan_wait_needed(
                pendBo == Bo, actBo == Bo,
                (pendBo != NULL && pendBo != Bo),
                flipQueued, AllowNoFlipSkip);
            if (res == 2) {
                if (OutHasPendingDiff != NULL) *OutHasPendingDiff = TRUE;
                return TRUE;
            }
            if (res == 1) {
                return TRUE;
            }
            if (res < 0) {
                if (OutSkippedDeadlock != NULL) *OutSkippedDeadlock = TRUE;
            }
        }
    }

    /* Target 1 (External DP INTF_0 / CTL_2) — independent of g_DisplayBlank so Second-screen-only
     * and Extend modes protect active DP zero-copy front buffers from mid-scanout GPU overwrites. */
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0) {
        A740_BO *dpPendBo = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL, NULL);
        A740_BO *dpActBo  = (A740_BO *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL, NULL);
        BOOLEAN dpFlipQueued = (InterlockedCompareExchange(&g_DpScanPending, 0, 0) != 0);
        int res = a740_disp_bo_scan_wait_needed(
            dpPendBo == Bo, dpActBo == Bo,
            (dpPendBo != NULL && dpPendBo != Bo),
            dpFlipQueued, AllowNoFlipSkip);
        if (res == 2) {
            if (OutHasPendingDiff != NULL) *OutHasPendingDiff = TRUE;
            return TRUE;
        }
        if (res == 1) {
            return TRUE;
        }
        if (res < 0) {
            if (OutSkippedDeadlock != NULL) *OutSkippedDeadlock = TRUE;
        }
    }
    return FALSE;
}

/* Emulate dxgmms2 primary-scanout write lock for Turnip/DXVK swapchains that submit GPU
 * rendering via DxgkDdiEscape(DRM_MSM_GEM_SUBMIT): block recycling a BO that DPU9 is
 * actively scanning (or has armed in CTL_FLUSH) until VBlank latches the next plane buffer. */
VOID DispWaitBoNotScanning(A740_BO *Bo, ULONG TimeoutMs, BOOLEAN AllowNoFlipSkip)
{
    BOOLEAN hasPend = FALSE, skippedDeadlock = FALSE;
    if (Bo == NULL || !g_MpoScanReleaseEvtInit || KeGetCurrentIrql() != PASSIVE_LEVEL ||
        !DispIsBoScanningWithFlipInFlight(Bo, AllowNoFlipSkip, &hasPend, &skippedDeadlock)) {
        if (skippedDeadlock) {
            InterlockedIncrement(&g_MpoScanWaitSkipped);
        }
        return;
    }
    InterlockedIncrement(&g_MpoScanWaitHits);
    InterlockedIncrement(&g_MpoScanWaiters);
    if (TimeoutMs == 0u || TimeoutMs > 40u) {
        TimeoutMs = 25u;
    }
    LARGE_INTEGER freq = { 0 };
    LARGE_INTEGER t0 = KeQueryPerformanceCounter(&freq);
    LONGLONG maxTicks = (freq.QuadPart > 0) ? ((freq.QuadPart * (LONGLONG)TimeoutMs) / 1000LL) : 0LL;
    BOOLEAN timedOut = FALSE;

    for (ULONG iter = 0u; iter < 32u; iter++) {
        hasPend = FALSE;
        skippedDeadlock = FALSE;
        if (!DispIsBoScanningWithFlipInFlight(Bo, AllowNoFlipSkip, &hasPend, &skippedDeadlock)) {
            if (skippedDeadlock) {
                InterlockedIncrement(&g_MpoScanWaitSkipped);
            }
            break;
        }
        KeClearEvent(&g_MpoScanReleaseEvt);
        if (!DispIsBoScanningWithFlipInFlight(Bo, AllowNoFlipSkip, &hasPend, &skippedDeadlock)) {
            if (skippedDeadlock) {
                InterlockedIncrement(&g_MpoScanWaitSkipped);
            }
            break;
        }
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        LONGLONG rem100ns = (maxTicks > 0 && now.QuadPart >= t0.QuadPart)
                          ? (((t0.QuadPart + maxTicks - now.QuadPart) * 10000000LL) / freq.QuadPart)
                          : ((LONGLONG)TimeoutMs * 10000LL);
        if (rem100ns <= 0LL) {
            timedOut = TRUE;
            break;
        }
        LONGLONG wake100ns = hasPend ? 80000LL : 15000LL; /* VsyncTimerCb wakes immediately; hi-res cap prevents 15.6ms coarse stall */
        if (wake100ns > rem100ns) {
            wake100ns = rem100ns;
        }
        KIRQL irql;
        KeAcquireSpinLock(&g_VsyncLock, &irql);
        if (g_DispStarted && g_MpoScanWaitTimer != NULL) {
            EXT_SET_PARAMETERS params;
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_MpoScanWaitTimer, -wake100ns, 0, &params);
        }
        KeReleaseSpinLock(&g_VsyncLock, irql);
        LARGE_INTEGER cap;
        cap.QuadPart = -((rem100ns > 200000LL) ? 200000LL : rem100ns);
        (void)KeWaitForSingleObject(&g_MpoScanReleaseEvt, Executive, KernelMode, FALSE, &cap);
    }
    InterlockedDecrement(&g_MpoScanWaiters);
    if (timedOut) {
        InterlockedIncrement(&g_MpoScanWaitTimeouts);
    }
}

BOOLEAN DispIsOwnerAsidScanning(USHORT OwnerAsid)
{
    if (OwnerAsid == 0u || !g_DispStarted) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            if (InterlockedCompareExchange(&g_MpoActiveScanOwnerAsid[l], 0, 0) == (LONG)OwnerAsid ||
                InterlockedCompareExchange(&g_MpoPendingScanOwnerAsid[l], 0, 0) == (LONG)OwnerAsid) {
                return TRUE;
            }
        }
    }
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0) {
        if (InterlockedCompareExchange(&g_DpActiveScanOwnerAsid, 0, 0) == (LONG)OwnerAsid ||
            InterlockedCompareExchange(&g_DpPendingScanOwnerAsid, 0, 0) == (LONG)OwnerAsid) {
            return TRUE;
        }
    }
    return FALSE;
}

VOID DispScanoutLock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    }
}

VOID DispScanoutUnlock(VOID)
{
    if (g_ScanLockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeReleaseMutex(&g_ScanLock, FALSE);
    }
}

static VOID DispVsyncRecomputeLocked(BOOLEAN RearmIfRunning)
{
    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN t0En = (BOOLEAN)(t0Src >= 0 && t0Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t0Src], 0, 0) != 0);
    BOOLEAN t1En = (BOOLEAN)(t1Src >= 0 && t1Src < 2 &&
                             InterlockedCompareExchange(&g_VsyncEnabledSrc[t1Src], 0, 0) != 0);
    LONG wasT0 = InterlockedExchange(&g_VsyncEnabled, t0En ? 1 : 0);
    LONG wasT1 = InterlockedExchange(&g_DpVsyncEnabled, t1En ? 1 : 0);

    if (g_DispStarted && g_VsyncTimer != NULL) {
        if (t0En && (!wasT0 || RearmIfRunning)) {
            EXT_SET_PARAMETERS params;
            LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
            LONGLONG delay100ns = DispComputeNextVsyncDelay100ns(hz, TRUE);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_VsyncTimer, -delay100ns, 0, &params);
        } else if (!t0En) {
            (void)ExCancelTimer(g_VsyncTimer, NULL);
        }
    }
    if (g_DispStarted && g_DpVsyncTimer != NULL) {
        if (t1En && (!wasT1 || RearmIfRunning)) {
            EXT_SET_PARAMETERS params;
            LONGLONG delay100ns = DispComputeNextDpVsyncDelay100ns(TRUE);
            ExInitializeSetTimerParameters(&params);
            params.NoWakeTolerance = 0;
            (void)ExSetTimer(g_DpVsyncTimer, -delay100ns, 0, &params);
        } else if (!t1En) {
            (void)ExCancelTimer(g_DpVsyncTimer, NULL);
        }
    }
}

VOID DispVsyncEnableSource(UINT SrcId, BOOLEAN Enable)
{
    KIRQL irql;

    if (!g_DispStarted) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    if (SrcId < 2u) {
        InterlockedExchange(&g_VsyncEnabledSrc[SrcId], Enable ? 1 : 0);
    } else {
        InterlockedExchange(&g_VsyncEnabledSrc[0], Enable ? 1 : 0);
        InterlockedExchange(&g_VsyncEnabledSrc[1], Enable ? 1 : 0);
    }
    DispVsyncRecomputeLocked(Enable);
    KeReleaseSpinLock(&g_VsyncLock, irql);
}

VOID DispVsyncEnable(BOOLEAN Enable)
{
    DispVsyncEnableSource(0xFFFFFFFFu, Enable);
}

static VOID CopyRowWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
    }
}

static VOID CopyRowRgbaToBgra(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            g_LutRowBuf[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
        Dst[i + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
        Dst[i + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
        Dst[i + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
    }
}

static VOID CopyRowRgbaWithLut(ULONG *Dst, const ULONG *Src, ULONG Pixels)
{
    ULONG i = 0;

    if (Pixels <= 4096u) {
        for (; i + 4u <= Pixels; i += 4u) {
            ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
            g_LutRowBuf[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            g_LutRowBuf[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            g_LutRowBuf[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            g_LutRowBuf[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; i < Pixels; i++) {
            ULONG p = Src[i];
            g_LutRowBuf[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
        RtlCopyMemory(Dst, g_LutRowBuf, (SIZE_T)Pixels * 4u);
        return;
    }

    for (; i + 4u <= Pixels; i += 4u) {
        ULONG p0 = Src[i], p1 = Src[i + 1u], p2 = Src[i + 2u], p3 = Src[i + 3u];
        Dst[i]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
        Dst[i + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
        Dst[i + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
        Dst[i + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
    }
    for (; i < Pixels; i++) {
        ULONG p = Src[i];
        Dst[i] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
    }
}

/* Aspect-ratio-preserving centered nearest-neighbor blit into a WC/staging framebuffer.
 * Must be called under g_ScanLock (uses g_ScaleRowBuf / g_ScaleXMap). */
/* Exact scanout-primary classifier for msm.c GemNew():
 * - Unplugged (!DpIsConnected()): 100% identical to v1.2.3 (only internal 3048x2032 24..26 MiB).
 * - Clone mode (t0Src == t1Src >= 0): scaled Clone sources (e.g. 2560x1440) get fast MmCached RAM
 *   instead of uncacheable WC so CPU scaling runs >10x faster!
 * - Extend / Second-screen-only: ONLY true DWM swapchain primaries (ScanoutHint from D3D11 UMD)
 *   claim <4 GiB contiguous slots — DWM offscreen/shared 4K RTs stay in fast >4 GiB scattered RAM! */
BOOLEAN DispNeedsContiguousScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical)
{
    SIZE_T t0Min = ROUND_TO_PAGES((SIZE_T)SHENG_FB_WIDTH * (SIZE_T)SHENG_FB_HEIGHT * 4u);
    SIZE_T t0Max = 26ULL * 1024ULL * 1024ULL;
    BOOLEAN isNativeT0 = (BOOLEAN)(AlignedSize >= t0Min && AlignedSize <= t0Max);
    BOOLEAN allowed = SeenHint ? ScanoutHint : IsCritical;

    if (!DpIsConnected()) {
        /* Unplugged: strictly internal 3048x2032 scanout primaries (100% identical to v1.2.3) */
        return (BOOLEAN)(allowed && isNativeT0);
    }

    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    BOOLEAN isClone = (BOOLEAN)(t0Src >= 0 && t1Src == t0Src);

    BOOLEAN isNativeT1 = FALSE;
    ULONG dpW = g_DpCommitTiming.h_active;
    ULONG dpH = g_DpCommitTiming.v_active;
    if (dpW == 0u || dpH == 0u) {
        A740_DP_TIMING pref;
        RtlZeroMemory(&pref, sizeof(pref));
        if (DpGetPreferredTiming(&pref)) {
            dpW = pref.h_active;
            dpH = pref.v_active;
        }
    }
    if (dpW > 0u && dpH > 0u) {
        SIZE_T dpBase = ROUND_TO_PAGES((SIZE_T)dpW * (SIZE_T)dpH * 4u);
        /* Allow up to +1 MiB linear stride alignment padding (e.g. 256B-aligned rowPitch) */
        if (AlignedSize >= dpBase && AlignedSize <= dpBase + (1024ULL * 1024ULL)) {
            isNativeT1 = TRUE;
        }
    }

    /* Non-native surfaces (e.g. 2560x1440 Clone source on 3048x2032 + 3840x2160) can NEVER use
     * hardware zero-copy and MUST stay in fast MmCached RAM for >10x faster CPU scaling! */
    if (!isNativeT0 && !isNativeT1) {
        return FALSE;
    }

    /* In Clone mode, if a source fits in g_ShadowVa (<=24.7 MiB, e.g. 1080p Clone on a 1080p monitor),
     * Target 0 still has to CPU-read it to scale to 3048x2032; keep it MmCached so fused-clone blit flies! */
    if (isClone && !isNativeT0 && g_FbBytes > 0u && AlignedSize <= g_FbBytes) {
        return FALSE;
    }

    return (BOOLEAN)(allowed && (isNativeT0 || isNativeT1));
}

/* Mainline-aligned WC scanout classifier for MDSS SMMU Stage-1 + MPO3:
 * SM8550 MDSS DPU9 (apps_smmu) is NON-COHERENT with Adreno 740 (kgsl_smmu) / CPU L2/LLCC caches
 * (sm8550.dtsi: &gpu is dma-coherent, &mdss is NOT). Every surface scanned directly by DPU9
 * (DWM primary 3048x2032, Edge DirectComposition 3048x1936, video overlays, sub-window MPO planes)
 * MUST be allocated as Write-Combined (GPU NC + MDSS NC) so GPU writes bypass cache directly to
 * DRAM and never leave stale/white tiles in cache. Because Stage-1 SMMU scatters 4KB WC pages
 * anywhere in 8..16 GB RAM, this consumes ZERO <4 GiB contiguous RAM! */
BOOLEAN DispNeedsWcScanout(SIZE_T AlignedSize, BOOLEAN ScanoutHint, BOOLEAN SeenHint, BOOLEAN IsCritical)
{
    if (!DispMdssSmmuStage1Active()) {
        return DispNeedsContiguousScanout(AlignedSize, ScanoutHint, SeenHint, IsCritical);
    }
    if (AlignedSize < PAGE_SIZE || AlignedSize > MDSS_IOVA_SLOT_BYTES) {
        return FALSE;
    }
    if (ScanoutHint) {
        if ((DpIsConnected() && DispIsTarget0CloneMode()) || (!DpIsConnected() && DispIsTarget0ScaledMode())) {
            SIZE_T t0Min = ROUND_TO_PAGES((SIZE_T)SHENG_FB_WIDTH * (SIZE_T)SHENG_FB_HEIGHT * 4u);
            SIZE_T t0Max = 26ULL * 1024ULL * 1024ULL;
            BOOLEAN isNativeT0 = (BOOLEAN)(AlignedSize >= t0Min && AlignedSize <= t0Max);
            if (!isNativeT0 && g_FbBytes > 0u && AlignedSize <= g_FbBytes) {
                return FALSE; /* Clone or non-native scaled internal mode: keep MmCached for fast CPU scaling */
            }
        }
        return TRUE;
    }
    if (!SeenHint) {
        return DispNeedsContiguousScanout(AlignedSize, ScanoutHint, SeenHint, IsCritical);
    }
    return FALSE;
}

static VOID DispScaleRow4x(ULONG *RowOut, const ULONG *SrcRow, const ULONG *XMap,
                           ULONG OutW, BOOLEAN IsRgba, BOOLEAN UseLut)
{
    ULONG x = 0u;
    if (!IsRgba && !UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            RowOut[x]      = SrcRow[XMap[x]];
            RowOut[x + 1u] = SrcRow[XMap[x + 1u]];
            RowOut[x + 2u] = SrcRow[XMap[x + 2u]];
            RowOut[x + 3u] = SrcRow[XMap[x + 3u]];
        }
        for (; x < OutW; x++) RowOut[x] = SrcRow[XMap[x]];
    } else if (IsRgba && !UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = (p0 & 0xFF00FF00u) | ((p0 & 0x00FF0000u) >> 16) | ((p0 & 0x000000FFu) << 16);
            RowOut[x + 1u] = (p1 & 0xFF00FF00u) | ((p1 & 0x00FF0000u) >> 16) | ((p1 & 0x000000FFu) << 16);
            RowOut[x + 2u] = (p2 & 0xFF00FF00u) | ((p2 & 0x00FF0000u) >> 16) | ((p2 & 0x000000FFu) << 16);
            RowOut[x + 3u] = (p3 & 0xFF00FF00u) | ((p3 & 0x00FF0000u) >> 16) | ((p3 & 0x000000FFu) << 16);
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
        }
    } else if (!IsRgba && UseLut) {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = 0xFF000000u | g_LutR[(p0 >> 16) & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[p0 & 0xFFu];
            RowOut[x + 1u] = 0xFF000000u | g_LutR[(p1 >> 16) & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[p1 & 0xFFu];
            RowOut[x + 2u] = 0xFF000000u | g_LutR[(p2 >> 16) & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[p2 & 0xFFu];
            RowOut[x + 3u] = 0xFF000000u | g_LutR[(p3 >> 16) & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[p3 & 0xFFu];
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
        }
    } else {
        for (; x + 4u <= OutW; x += 4u) {
            ULONG p0 = SrcRow[XMap[x]], p1 = SrcRow[XMap[x + 1u]];
            ULONG p2 = SrcRow[XMap[x + 2u]], p3 = SrcRow[XMap[x + 3u]];
            RowOut[x]      = 0xFF000000u | g_LutR[p0 & 0xFFu] | g_LutG[(p0 >> 8) & 0xFFu] | g_LutB[(p0 >> 16) & 0xFFu];
            RowOut[x + 1u] = 0xFF000000u | g_LutR[p1 & 0xFFu] | g_LutG[(p1 >> 8) & 0xFFu] | g_LutB[(p1 >> 16) & 0xFFu];
            RowOut[x + 2u] = 0xFF000000u | g_LutR[p2 & 0xFFu] | g_LutG[(p2 >> 8) & 0xFFu] | g_LutB[(p2 >> 16) & 0xFFu];
            RowOut[x + 3u] = 0xFF000000u | g_LutR[p3 & 0xFFu] | g_LutG[(p3 >> 8) & 0xFFu] | g_LutB[(p3 >> 16) & 0xFFu];
        }
        for (; x < OutW; x++) {
            ULONG p = SrcRow[XMap[x]];
            RowOut[x] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
        }
    }
}

static VOID DispComputeAspectRect(ULONG SrcW, ULONG SrcH, ULONG DstW, ULONG DstH,
                                  ULONG *OutX, ULONG *OutY, ULONG *OutW, ULONG *OutH)
{
    ULONGLONG lhs = (ULONGLONG)SrcW * (ULONGLONG)DstH;
    ULONGLONG rhs = (ULONGLONG)DstW * (ULONGLONG)SrcH;
    ULONG ow, oh;
    if (lhs >= rhs) {
        ow = DstW;
        oh = (ULONG)(((ULONGLONG)DstW * (ULONGLONG)SrcH) / (ULONGLONG)SrcW);
        if (oh == 0u) oh = 1u;
        if (oh > DstH) oh = DstH;
    } else {
        oh = DstH;
        ow = (ULONG)(((ULONGLONG)DstH * (ULONGLONG)SrcW) / (ULONGLONG)SrcH);
        if (ow == 0u) ow = 1u;
        if (ow > DstW) ow = DstW;
    }
    *OutW = ow;
    *OutH = oh;
    *OutX = (DstW - ow) / 2u;
    *OutY = (DstH - oh) / 2u;
}

/* Single-pass fused dirty-row Clone blit: reads each cached source row ONCE, skips unchanged rows
 * via g_ShadowVa (0 extra RAM!), and scales dirty rows to BOTH Target 0 and Target 1 in one pass! */
static VOID DispBlitCloneSlice(CLONE_SLICE_JOB *Job, ULONG *RowBuf)
{
    SIZE_T srcRowBytes = (SIZE_T)Job->SrcW * 4u;
    ULONG dirtyRows = 0u;
    ULONG dst1Rows = 0u;
    ULONG y0 = 0u, y1 = 0u;

    if (Job->SyStart > 0u) {
        if (Job->Oh0 > 0u) {
            y0 = (ULONG)(((ULONGLONG)Job->SyStart * (ULONGLONG)Job->Oh0 + (ULONGLONG)Job->SrcH - 1ULL) / (ULONGLONG)Job->SrcH);
            while (y0 > 0u && (ULONG)(((ULONGLONG)(y0 - 1u) * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) >= Job->SyStart) y0--;
            while (y0 < Job->Oh0 && (ULONG)(((ULONGLONG)y0 * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) < Job->SyStart) y0++;
        }
        if (Job->Oh1 > 0u) {
            y1 = (ULONG)(((ULONGLONG)Job->SyStart * (ULONGLONG)Job->Oh1 + (ULONGLONG)Job->SrcH - 1ULL) / (ULONGLONG)Job->SrcH);
            while (y1 > 0u && (ULONG)(((ULONGLONG)(y1 - 1u) * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) >= Job->SyStart) y1--;
            while (y1 < Job->Oh1 && (ULONG)(((ULONGLONG)y1 * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) < Job->SyStart) y1++;
        }
    }

    for (ULONG sy = Job->SyStart; sy < Job->SyEnd; sy++) {
        ULONG y0End = y0;
        ULONG y1End = y1;
        while (y0End < Job->Oh0 && (ULONG)(((ULONGLONG)y0End * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh0) == sy) y0End++;
        while (y1End < Job->Oh1 && (ULONG)(((ULONGLONG)y1End * (ULONGLONG)Job->SrcH) / (ULONGLONG)Job->Oh1) == sy) y1End++;

        const UCHAR *srcRow = Job->Src + (SIZE_T)sy * Job->SrcPitch;
        PUCHAR shRow = g_ShadowVa + (SIZE_T)sy * srcRowBytes;
        BOOLEAN rowChanged = Job->ForceAll0 || (RtlCompareMemory(shRow, srcRow, srcRowBytes) != srcRowBytes);
        BOOLEAN prevChanged = (!Job->ForceAll1 && Job->PrevDirtyBits != NULL && sy < 4096u &&
                               ((Job->PrevDirtyBits[sy >> 5] & (1u << (sy & 31u))) != 0u));
        if (!rowChanged && !Job->ForceAll1 && !prevChanged) {
            y0 = y0End;
            y1 = y1End;
            continue;
        }
        if (rowChanged) {
            RtlCopyMemory(shRow, srcRow, srcRowBytes);
            if (sy < 4096u) {
                Job->CurDirtyBits[sy >> 5] |= (1u << (sy & 31u));
            }
            dirtyRows++;
        }
        const ULONG *sRow = (const ULONG *)shRow;

        if (rowChanged && y0 < y0End) {
            if (Job->Ox0 > 0u) RtlZeroMemory(RowBuf, (SIZE_T)Job->Ox0 * 4u);
            if (Job->Ox0 + Job->Ow0 < Job->Dst0W) RtlZeroMemory(&RowBuf[Job->Ox0 + Job->Ow0], (SIZE_T)(Job->Dst0W - (Job->Ox0 + Job->Ow0)) * 4u);
            DispScaleRow4x(&RowBuf[Job->Ox0], sRow, g_ScaleXMap, Job->Ow0, Job->IsRgba, Job->UseLut0);
            for (ULONG y = y0; y < y0End; y++) {
                RtlCopyMemory(Job->Dst0 + (SIZE_T)(Job->Oy0 + y) * Job->Dst0Pitch, RowBuf, (SIZE_T)Job->Dst0W * 4u);
            }
        }
        if (y1 < y1End) {
            dst1Rows++;
            if (Job->Ox1 == 0u && Job->Oy1 == 0u && Job->Ow1 == Job->SrcW && Job->Oh1 == Job->SrcH && !Job->IsRgba && (y1End - y1) == 1u) {
                RtlCopyMemory(Job->Dst1 + (SIZE_T)y1 * Job->Dst1Pitch, sRow, srcRowBytes);
            } else {
                if (Job->Ox1 > 0u) RtlZeroMemory(RowBuf, (SIZE_T)Job->Ox1 * 4u);
                if (Job->Ox1 + Job->Ow1 < Job->Dst1W) RtlZeroMemory(&RowBuf[Job->Ox1 + Job->Ow1], (SIZE_T)(Job->Dst1W - (Job->Ox1 + Job->Ow1)) * 4u);
                DispScaleRow4x(&RowBuf[Job->Ox1], sRow, g_ScaleXMapDp, Job->Ow1, Job->IsRgba, FALSE);
                for (ULONG y = y1; y < y1End; y++) {
                    RtlCopyMemory(Job->Dst1 + (SIZE_T)(Job->Oy1 + y) * Job->Dst1Pitch, RowBuf, (SIZE_T)Job->Dst1W * 4u);
                }
            }
        }
        y0 = y0End;
        y1 = y1End;
    }
    Job->OutDirtyRows = dirtyRows;
    Job->OutDst1Rows = dst1Rows;
}

static ULONG DispBlitCloneDualDirty(
    PUCHAR Dst0, ULONG Dst0W, ULONG Dst0H, ULONG Dst0Pitch, BOOLEAN UseLut0,
    PUCHAR Dst1, ULONG Dst1W, ULONG Dst1H, ULONG Dst1Pitch,
    const UCHAR *Src, ULONG SrcW, ULONG SrcH, ULONG SrcPitch,
    BOOLEAN IsRgba, BOOLEAN ForceAll0, BOOLEAN ForceAll1,
    ULONG *PrevDirtyBits, ULONG *OutDst1Rows)
{
    ULONG ox0, oy0, ow0, oh0;
    ULONG ox1, oy1, ow1, oh1;
    ULONG curDirtyBits[128];
    CLONE_SLICE_JOB topJob;

    RtlZeroMemory(curDirtyBits, sizeof(curDirtyBits));

    DispComputeAspectRect(SrcW, SrcH, Dst0W, Dst0H, &ox0, &oy0, &ow0, &oh0);
    DispComputeAspectRect(SrcW, SrcH, Dst1W, Dst1H, &ox1, &oy1, &ow1, &oh1);

    for (ULONG x = 0u; x < ow0; x++) {
        ULONG sx = (ULONG)(((ULONGLONG)x * (ULONGLONG)SrcW) / (ULONGLONG)ow0);
        if (sx >= SrcW) sx = SrcW - 1u;
        g_ScaleXMap[x] = sx;
    }
    for (ULONG x = 0u; x < ow1; x++) {
        ULONG sx = (ULONG)(((ULONGLONG)x * (ULONGLONG)SrcW) / (ULONGLONG)ow1);
        if (sx >= SrcW) sx = SrcW - 1u;
        g_ScaleXMapDp[x] = sx;
    }

    if (ForceAll0) {
        for (ULONG y = 0u; y < oy0; y++) RtlZeroMemory(Dst0 + (SIZE_T)y * Dst0Pitch, (SIZE_T)Dst0W * 4u);
        for (ULONG y = oy0 + oh0; y < Dst0H; y++) RtlZeroMemory(Dst0 + (SIZE_T)y * Dst0Pitch, (SIZE_T)Dst0W * 4u);
    }
    if (ForceAll1) {
        for (ULONG y = 0u; y < oy1; y++) RtlZeroMemory(Dst1 + (SIZE_T)y * Dst1Pitch, (SIZE_T)Dst1W * 4u);
        for (ULONG y = oy1 + oh1; y < Dst1H; y++) RtlZeroMemory(Dst1 + (SIZE_T)y * Dst1Pitch, (SIZE_T)Dst1W * 4u);
    }

    topJob.Dst0 = Dst0; topJob.Dst0W = Dst0W; topJob.Dst0H = Dst0H; topJob.Dst0Pitch = Dst0Pitch; topJob.UseLut0 = UseLut0;
    topJob.Ox0 = ox0; topJob.Oy0 = oy0; topJob.Ow0 = ow0; topJob.Oh0 = oh0;
    topJob.Dst1 = Dst1; topJob.Dst1W = Dst1W; topJob.Dst1H = Dst1H; topJob.Dst1Pitch = Dst1Pitch;
    topJob.Ox1 = ox1; topJob.Oy1 = oy1; topJob.Ow1 = ow1; topJob.Oh1 = oh1;
    topJob.Src = Src; topJob.SrcW = SrcW; topJob.SrcH = SrcH; topJob.SrcPitch = SrcPitch;
    topJob.IsRgba = IsRgba; topJob.ForceAll0 = ForceAll0; topJob.ForceAll1 = ForceAll1;
    topJob.PrevDirtyBits = PrevDirtyBits; topJob.CurDirtyBits = curDirtyBits;
    topJob.OutDirtyRows = 0u; topJob.OutDst1Rows = 0u;

    ULONG midSy = (SrcH / 2u) & ~31u; /* 32-row aligned so curDirtyBits[] words never overlap between threads */
    if (g_CloneThread != NULL && midSy >= 64u && midSy < SrcH) {
        g_CloneSliceJob = topJob;
        g_CloneSliceJob.SyStart = midSy;
        g_CloneSliceJob.SyEnd = SrcH;
        KeMemoryBarrier();
        KeSetEvent(&g_CloneKickEvent, IO_VIDEO_INCREMENT, FALSE);

        topJob.SyStart = 0u;
        topJob.SyEnd = midSy;
        DispBlitCloneSlice(&topJob, g_ScaleRowBuf);

        KeWaitForSingleObject(&g_CloneDoneEvent, Executive, KernelMode, FALSE, NULL);
        topJob.OutDirtyRows += g_CloneSliceJob.OutDirtyRows;
        topJob.OutDst1Rows += g_CloneSliceJob.OutDst1Rows;
    } else {
        topJob.SyStart = 0u;
        topJob.SyEnd = SrcH;
        DispBlitCloneSlice(&topJob, g_ScaleRowBuf);
    }

    if (PrevDirtyBits != NULL) {
        RtlCopyMemory(PrevDirtyBits, curDirtyBits, sizeof(curDirtyBits));
    }
    if (OutDst1Rows != NULL) {
        *OutDst1Rows = topJob.OutDst1Rows;
    }
    return topJob.OutDirtyRows;
}

static VOID DispBlitScaledAspect(PUCHAR Dst, ULONG DstW, ULONG DstH, ULONG DstPitch,
                                 const UCHAR *Src, ULONG SrcW, ULONG SrcH, ULONG SrcPitch,
                                 BOOLEAN IsRgba, BOOLEAN UseLut, BOOLEAN ClearBorders)
{
    ULONGLONG lhs, rhs;
    ULONG outW, outH, outX, outY;

    if (Dst == NULL || Src == NULL || DstW == 0u || DstH == 0u || SrcW == 0u || SrcH == 0u ||
        DstW > 4096u || DstPitch < DstW * 4u || SrcPitch < SrcW * 4u) {
        return;
    }

    lhs = (ULONGLONG)SrcW * (ULONGLONG)DstH;
    rhs = (ULONGLONG)DstW * (ULONGLONG)SrcH;
    if (lhs >= rhs) {
        outW = DstW;
        outH = (ULONG)(((ULONGLONG)DstW * (ULONGLONG)SrcH) / (ULONGLONG)SrcW);
        if (outH == 0u) outH = 1u;
        if (outH > DstH) outH = DstH;
    } else {
        outH = DstH;
        outW = (ULONG)(((ULONGLONG)DstH * (ULONGLONG)SrcW) / (ULONGLONG)SrcH);
        if (outW == 0u) outW = 1u;
        if (outW > DstW) outW = DstW;
    }
    outX = (DstW - outW) / 2u;
    outY = (DstH - outH) / 2u;

    for (ULONG x = 0u; x < outW; x++) {
        ULONG sx = (ULONG)(((ULONGLONG)x * (ULONGLONG)SrcW) / (ULONGLONG)outW);
        if (sx >= SrcW) sx = SrcW - 1u;
        g_ScaleXMap[x] = sx;
    }

    if (ClearBorders) {
        for (ULONG y = 0u; y < outY; y++) {
            RtlZeroMemory(Dst + (SIZE_T)y * DstPitch, (SIZE_T)DstW * 4u);
        }
        for (ULONG y = outY + outH; y < DstH; y++) {
            RtlZeroMemory(Dst + (SIZE_T)y * DstPitch, (SIZE_T)DstW * 4u);
        }
    }
    if (outX > 0u) {
        RtlZeroMemory(g_ScaleRowBuf, (SIZE_T)outX * 4u);
    }
    if (outX + outW < DstW) {
        RtlZeroMemory(&g_ScaleRowBuf[outX + outW], (SIZE_T)(DstW - (outX + outW)) * 4u);
    }

    ULONG prevSy = ~0u;
    for (ULONG y = 0u; y < outH; y++) {
        ULONG sy = (ULONG)(((ULONGLONG)y * (ULONGLONG)SrcH) / (ULONGLONG)outH);
        if (sy >= SrcH) sy = SrcH - 1u;
        if (sy != prevSy) {
            const ULONG *srcRow = (const ULONG *)(Src + (SIZE_T)sy * SrcPitch);
            if (SrcW <= 4096u) {
                /* Burst-copy once from potentially Write-Combined (WC) primary BO into L1-cached
                 * line buffer so per-pixel horizontal resampling never issues uncached WC loads! */
                RtlCopyMemory(g_ScaleSrcRowBuf, srcRow, (SIZE_T)SrcW * 4u);
                srcRow = g_ScaleSrcRowBuf;
            }
            ULONG *rowOut = &g_ScaleRowBuf[outX];
            if (!IsRgba && !UseLut) {
                for (ULONG x = 0u; x < outW; x++) {
                    rowOut[x] = srcRow[g_ScaleXMap[x]];
                }
            } else if (IsRgba && !UseLut) {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG p = srcRow[g_ScaleXMap[x]];
                    rowOut[x] = (p & 0xFF00FF00u) | ((p & 0x00FF0000u) >> 16) | ((p & 0x000000FFu) << 16);
                }
            } else if (!IsRgba && UseLut) {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG p = srcRow[g_ScaleXMap[x]];
                    rowOut[x] = 0xFF000000u | g_LutR[(p >> 16) & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[p & 0xFFu];
                }
            } else {
                for (ULONG x = 0u; x < outW; x++) {
                    ULONG p = srcRow[g_ScaleXMap[x]];
                    rowOut[x] = 0xFF000000u | g_LutR[p & 0xFFu] | g_LutG[(p >> 8) & 0xFFu] | g_LutB[(p >> 16) & 0xFFu];
                }
            }
            prevSy = sy;
        }
        RtlCopyMemory(Dst + (SIZE_T)(outY + y) * DstPitch, g_ScaleRowBuf, (SIZE_T)DstW * 4u);
    }
}

VOID DispPresentRects(A740_ALLOCATION *Dst, const UCHAR *DstPixels, const RECT *Rects, ULONG Count)
{
    ULONG i;
    ULONG dstPitch;
    A740_ALLOCATION *curTgt0, *curTgt1;
    BOOLEAN isPrimary, forTgt0, forTgt1;

    if (!g_DispStarted || g_FbVa == NULL || Dst == NULL || DstPixels == NULL || Rects == NULL || Count == 0) {
        return;
    }
    isPrimary = (BOOLEAN)((Dst->Desc.flags & TOPAZGPU_ALLOC_F_PRIMARY) != 0u);
    curTgt0 = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL);
    curTgt1 = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL);
    forTgt0 = (BOOLEAN)(a740_disp_present_matches_target(
        Dst == curTgt0, isPrimary,
        (int32_t)InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0),
        (uint32_t)Dst->Desc.vidpn) != 0);
    forTgt1 = (BOOLEAN)(a740_disp_present_matches_target(
        Dst == curTgt1, isPrimary,
        (int32_t)InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0),
        (uint32_t)Dst->Desc.vidpn) != 0);
    if (forTgt1 && InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        if (Dst != curTgt1) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, Dst);
        }
        InterlockedExchange(&g_DpScanPending, 1);
        DispKickScanout();
    }
    if (!forTgt0) {
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (g_FbVa != NULL) {
        g_FlipAlloc = Dst;
        dstPitch = Dst->Desc.pitch ? Dst->Desc.pitch : g_PostInfo.Pitch;
        if (dstPitch >= 4u) {
            LONG maxW = (LONG)g_PostInfo.Width;
            LONG maxH = (LONG)g_PostInfo.Height;
            LONG pitchW = (LONG)(dstPitch / 4u);
            LONG sizeH = (LONG)(Dst->Size / dstPitch);
            if (Dst->Desc.width != 0 && (LONG)Dst->Desc.width < maxW) maxW = (LONG)Dst->Desc.width;
            if (Dst->Desc.height != 0 && (LONG)Dst->Desc.height < maxH) maxH = (LONG)Dst->Desc.height;
            if (pitchW < maxW) maxW = pitchW;
            if (sizeH < maxH) maxH = sizeH;

            ULONG fbW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
            ULONG fbH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
            ULONG rawW = Dst->Desc.width ? Dst->Desc.width : fbW;
            ULONG rawH = Dst->Desc.height ? Dst->Desc.height : fbH;
            ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
            ULONG swRot = a740_rot_needs_sw_transform(activeRot, rawW, rawH, fbW, fbH);
            if ((ULONG)pitchW < rawW) rawW = (ULONG)pitchW;
            if ((ULONG)sizeH < rawH) rawH = (ULONG)sizeH;
            if (swRot == 0u && rawW > 0u && rawH > 0u && (rawW != fbW || rawH != fbH)) {
                BOOLEAN isRgba = (Dst->Desc.format == 32u);
                BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                BOOLEAN clearBorders = (BOOLEAN)(needRevert ||
                                                 g_Tgt0LastScaledSrcW != rawW || g_Tgt0LastScaledSrcH != rawH);
                DispBlitScaledAspect((PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch,
                                     DstPixels, rawW, rawH, dstPitch, isRgba, g_LutActive, clearBorders);
                g_Tgt0LastScaledSrcW = rawW;
                g_Tgt0LastScaledSrcH = rawH;
                g_ShadowDirty = TRUE;
                if (needRevert) {
                    KeMemoryBarrier();
                    DispRevertToSplashFbEx(FALSE, Dst);
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
            for (i = 0; i < Count; i++) {
                RECT r = Rects[i];
                LONGLONG w;

                if (r.left < 0) r.left = 0;
                if (r.top < 0) r.top = 0;
                if (r.right > maxW) r.right = maxW;
                if (r.bottom > maxH) r.bottom = maxH;
                /* 64-bit: e.g. left = 1, right = INT32_MIN overflowed to a huge positive width */
                w = (LONGLONG)r.right - (LONGLONG)r.left;
                if (w <= 0 || r.bottom <= r.top) {
                    continue;
                }
                {
                    LONG y;
                    SIZE_T rectBytes = (SIZE_T)w * 4u;
                    BOOLEAN isRgba = (Dst->Desc.format == 32u);
                    if (isRgba != g_LastScanRgba) {
                        g_ShadowDirty = TRUE;
                        g_LastScanRgba = isRgba;
                    }
                    if (g_ShadowVa != NULL) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory(g_ShadowVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    }
                    if (isRgba) {
                        if (!g_LutActive) {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaToBgra((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                  (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                  (ULONG)w);
                            }
                        } else {
                            for (y = r.top; y < r.bottom; y++) {
                                CopyRowRgbaWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                                   (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                                   (ULONG)w);
                            }
                        }
                    } else if (!g_LutActive) {
                        for (y = r.top; y < r.bottom; y++) {
                            RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u,
                                          DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u,
                                          rectBytes);
                        }
                    } else {
                        for (y = r.top; y < r.bottom; y++) {
                            CopyRowWithLut((PULONG)((PUCHAR)g_FbVa + (SIZE_T)y * g_PostInfo.Pitch + (SIZE_T)r.left * 4u),
                                           (const ULONG *)(DstPixels + (SIZE_T)y * dstPitch + (SIZE_T)r.left * 4u),
                                           (ULONG)w);
                        }
                    }
                }
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

static BOOLEAN DispComputeDirectScanoutPa(ULONGLONG MdlBasePa, ULONGLONG BoSize, BOOLEAN HasBo,
                                          ULONG BoOffset, ULONG SrcPitch, ULONG CopyH,
                                          ULONGLONG *OutBasePa, ULONGLONG *OutEndOff)
{
    ULONGLONG boOff = (ULONGLONG)BoOffset;
    ULONGLONG copyBytes = (ULONGLONG)SrcPitch * (ULONGLONG)CopyH;
    ULONGLONG endOff = boOff + copyBytes;

    if (copyBytes == 0ULL || endOff < boOff) {
        return FALSE;
    }
    if (HasBo) {
        if (endOff > BoSize) {
            return FALSE;
        }
    } else if (boOff != 0ULL) {
        return FALSE;
    }
    if (MdlBasePa == 0ULL || MdlBasePa > 0xFFFFFFFFULL ||
        boOff > (0xFFFFFFFFULL - MdlBasePa)) {
        return FALSE;
    }
    if (copyBytes > (0xFFFFFFFFULL - (MdlBasePa + boOff))) {
        return FALSE;
    }
    *OutBasePa = MdlBasePa + boOff;
    if (OutEndOff != NULL) {
        *OutEndOff = endOff;
    }
    return TRUE;
}

static BOOLEAN DispTryZeroCopyDirectScanout(A740_ALLOCATION *Al, ULONG SrcPitch, ULONG CopyW, ULONG CopyH,
                                            BOOLEAN *OutAddrChanged, ULONG *OutFrameBeforeFlush,
                                            ULONG *OutCtlFlushBefore)
{
    PMDL mdl;
    PPFN_NUMBER pfns;
    SIZE_T pageCount, i;
    ULONGLONG basePa, rightPa, endOff;
    BOOLEAN knownContig = FALSE;
    ULONG flipNum;

    if (!g_ZeroCopyHwVerified || g_MdpVa == NULL || g_DispCcVa == NULL || g_LutActive || Al == NULL) {
        return FALSE;
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width ? Al->Desc.width : CopyW,
            Al->Desc.height ? Al->Desc.height : CopyH,
            g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT) != 0u) {
        return FALSE;
    }
    if (Al->Bo != NULL) {
        if (Al->Bo->Mdl == NULL) {
            return FALSE;
        }
        mdl = Al->Bo->Mdl;
        knownContig = Al->Bo->Contiguous;
    } else {
        if (Al->Desc.bo_offset != 0u) {
            return FALSE;
        }
        mdl = Al->ApMdl;
    }
    if (mdl == NULL || CopyW < 2u || CopyH == 0u) {
        return FALSE;
    }
    if (!IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }
    if (!g_MdssSmmuActive) {
        if (g_MdssSmmuAttempted) {
            return FALSE;
        }
        g_MdssSmmuAttempted = TRUE;
        if (!DispSetupMdssSmmuBypass()) {
            g_ZeroCopyHwVerified = FALSE;
            return FALSE;
        }
    }
    ULONGLONG mdlBase = 0ULL;
    if (Al->Bo != NULL && !knownContig && DispMdssSmmuStage1Active()) {
        ULONG iova = DispMdssEnsureBoIova(Al->Bo);
        if (iova == 0u) {
            return FALSE;
        }
        mdlBase = (ULONGLONG)iova;
        knownContig = TRUE;
    } else {
        pfns = MmGetMdlPfnArray(mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(mdlBase,
                                    Al->Bo != NULL ? (ULONGLONG)Al->Bo->Size : 0ULL,
                                    (BOOLEAN)(Al->Bo != NULL),
                                    Al->Desc.bo_offset, SrcPitch, CopyH,
                                    &basePa, &endOff)) {
        return FALSE;
    }
    if (endOff > (ULONGLONG)MmGetMdlByteCount(mdl)) {
        return FALSE;
    }
    pageCount = ADDRESS_AND_SIZE_TO_SPAN_PAGES(MmGetMdlVirtualAddress(mdl), (SIZE_T)endOff);
    if (pageCount == 0u) {
        return FALSE;
    }
    if (!knownContig) {
        pfns = MmGetMdlPfnArray(mdl);
        for (i = 1u; i < pageCount; i++) {
            if (pfns[i] != pfns[i - 1u] + 1u) {
                return FALSE; /* non-contiguous pages: fall back safely to dirty-row copy */
            }
        }
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(CopyW, 4u));
    ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigLeftUnpack);
    ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigRightUnpack);
    while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        KeStallExecutionProcessor(1u);
    }
    BOOLEAN mpoWasMulti = DispMpoNeedsSinglePlaneReconfig();
    BOOLEAN fmtChanged = (BOOLEAN)(wantLeftUnpack != g_CurLeftUnpack || wantRightUnpack != g_CurRightUnpack);
    BOOLEAN addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || fmtChanged || mpoWasMulti);
    ULONG frameBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                      : 0u;
    ULONG ctlFlushBefore = (g_IntfTimingValid && g_MdpVa != NULL)
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;
    if (addrChanged) {
        if (mpoWasMulti) {
            DispMpoRestoreSinglePlaneLocked((ULONG)basePa, SrcPitch, Al->Desc.format);
        } else {
            if (fmtChanged) {
                MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantLeftUnpack);
                MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantRightUnpack);
                g_CurLeftUnpack = wantLeftUnpack;
                g_CurRightUnpack = wantRightUnpack;
            }
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)basePa);
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)rightPa);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, SrcPitch);
            MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
            /* Invalidate cached MPO3 plan so the next MPO3 commit reprograms SRC_UNPACK/ADDR cleanly
             * instead of taking fast iFlip with stale BGRA/RGBA unpack state! */
            RtlZeroMemory(&g_ActiveMpoPlan, sizeof(g_ActiveMpoPlan));
        }
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    InterlockedExchange(&g_DirectFlipBusy, 0);
    if (OutAddrChanged != NULL) *OutAddrChanged = addrChanged;
    if (OutFrameBeforeFlush != NULL) *OutFrameBeforeFlush = frameBefore;
    if (OutCtlFlushBefore != NULL) *OutCtlFlushBefore = ctlFlushBefore;

    if (flipNum == 1u && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: ZERO-COPY SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to 0x%x WC scanout\n",
                     cbFsr, (ULONG)g_PostInfo.PhysicAddress.QuadPart);
            return FALSE;
        }
    }
    if (flipNum == 1u || (flipNum % 241u) == 0u) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, CopyW, CopyH, SrcPitch);
    }
    return TRUE;
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DPU9 flip fast-path: eliminates the
 * 3-hop DIRQL->DPC->Thread->Mutex latency so 120 Hz DWM flips latch directly into MDP VIG0/VIG1! */
static BOOLEAN DispTryImmediateDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId)
{
    ULONG srcPitch, pitchW, sizeH, copyW, copyH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa, rightPa;
    ULONG flipNum;
    BOOLEAN addrChanged;
    ULONG frameBefore;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0 ||
        Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }
    ULONG boIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (!Al->Bo->Contiguous && boIova == 0u) {
        return FALSE; /* First flip of a scattered BO maps MDSS Stage-1 IOVA at PASSIVE_LEVEL */
    }
    if (a740_rot_needs_sw_transform(
            (uint32_t)InterlockedCompareExchange(&g_ActiveRotation, 0, 0),
            Al->Desc.width, Al->Desc.height,
            g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH,
            g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT) != 0u) {
        return FALSE;
    }
    if (!BoIsWc(Al->Bo) || Al->Bo->SubmitPins > 0u) {
        return FALSE;
    }
    {
        ULONG fastFence = MsmBoLastFenceFast(Al->Bo);
        if (fastFence != 0u && !HwIsFenceDonePublic(fastFence)) {
            return FALSE; /* GPU still rendering this buffer (explicit or BDA/VM_BIND): let DispScanThread wait cleanly */
        }
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_PostInfo.Pitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    copyW = g_PostInfo.Width;
    copyH = g_PostInfo.Height;
    if (Al->Desc.width != 0u && Al->Desc.width != g_PostInfo.Width) {
        return FALSE; /* Scaled/Clone source mode -> must use DispScanoutWork scaler */
    }
    if (Al->Desc.height != 0u && Al->Desc.height != g_PostInfo.Height) {
        return FALSE;
    }
    if (pitchW < copyW) copyW = pitchW;
    if (sizeH < copyH) copyH = sizeH;
    if (copyW != g_PostInfo.Width || copyH != g_PostInfo.Height) {
        return FALSE;
    }
    ULONGLONG mdlBase = 0ULL;
    if (boIova != 0u) {
        mdlBase = (ULONGLONG)boIova;
    } else {
        pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(mdlBase,
                                    (ULONGLONG)Al->Bo->Size,
                                    TRUE,
                                    Al->Desc.bo_offset, srcPitch, copyH,
                                    &basePa, NULL)) {
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        return FALSE;
    }
    ULONG wantLeftUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigLeftUnpack);
    ULONG wantRightUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, g_OrigRightUnpack);
    /* Non-blocking atomic try-lock: safe at DIRQL (never spins against lower-IRQL holder!) */
    if (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        return FALSE;
    }
    rightPa = g_RightUsesSrcXy ? basePa : (basePa + (ULONGLONG)mdp_compute_dual_dsi_right_offset(copyW, 4u));
    BOOLEAN mpoWasMulti = DispMpoNeedsSinglePlaneReconfig();
    BOOLEAN fmtChanged = (BOOLEAN)(wantLeftUnpack != g_CurLeftUnpack || wantRightUnpack != g_CurRightUnpack);
    addrChanged = (BOOLEAN)(basePa != g_LastDirectPa || fmtChanged || mpoWasMulti);
    frameBefore = g_IntfTimingValid
                ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                : 0u;
    ULONG ctlFlushBefore = g_IntfTimingValid
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;
    if (addrChanged) {
        if (mpoWasMulti) {
            DispMpoRestoreSinglePlaneLocked((ULONG)basePa, srcPitch, Al->Desc.format);
        } else {
            if (fmtChanged) {
                MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantLeftUnpack);
                MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_UNPACK_PATTERN, wantRightUnpack);
                g_CurLeftUnpack = wantLeftUnpack;
                g_CurRightUnpack = wantRightUnpack;
            }
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)basePa);
            MmioW32(g_MdpVa, g_LeftSsppOff + DPU_SSPP_SRC_YSTRIDE0, srcPitch);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC0_ADDR, (ULONG)rightPa);
            MmioW32(g_MdpVa, g_RightSsppOff + DPU_SSPP_SRC_YSTRIDE0, srcPitch);
            MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, g_ActiveFlushMask);
            /* Keep cached MPO3 plan strictly coherent with direct VIG0/VIG1 writes */
            RtlZeroMemory(&g_ActiveMpoPlan, sizeof(g_ActiveMpoPlan));
        }
    }
    g_DirectFlipCount++;
    flipNum = g_DirectFlipCount;
    g_LastDirectPa = basePa;
    DispRecordCommittedFlip(PrimaryAddr, PresentId, addrChanged, frameBefore, ctlFlushBefore, g_IntfTimingValid);
    g_ScanCount++;
    g_ShadowDirty = TRUE;
    InterlockedExchange(&g_DirectFlipBusy, 0);

    if (KeGetCurrentIrql() == PASSIVE_LEVEL && (flipNum == 1u || (flipNum % 241u) == 0u)) {
        LogPrint("disp: ZERO-COPY MDP direct flip #%u vig0=0x%llx vig1=0x%llx (%ux%u pitch=%u)\n",
                 flipNum, basePa, rightPa, copyW, copyH, srcPitch);
    }
    return TRUE;
}

/* Mainline Linux drm_atomic_helper_wait_for_fences() equivalent:
 * Wait in 50ms slices up to 2000ms (matching WDDM TdrDelay / 4x hangcheck) so heavy
 * frames (>200ms, e.g. VolumeShaderBM) NEVER flip an unrendered stale backbuffer (which
 * causes visible frame-rollback / twitching), while immediately yielding if superseded by
 * a newer flip or display blank. */
static BOOLEAN DispWaitFlipFence(A740_ALLOCATION *Al,
                                 PVOID volatile *ActiveFlipPtr,
                                 ULONG WaitFence,
                                 BOOLEAN IsDpTarget,
                                 BOOLEAN *OutSuperseded)
{
    const ULONG sliceMs   = 50u;
    const ULONG maxWaitMs = A740_CROSS_RING_SYNC_TIMEOUT_MS;
    ULONG waitedMs = 0u;

    if (OutSuperseded != NULL) {
        *OutSuperseded = FALSE;
    }
    if (WaitFence == 0u || HwIsFenceDonePublic(WaitFence)) {
        return TRUE;
    }
    while (waitedMs < maxWaitMs) {
        if (a740_disp_flip_wait_aborted(
                g_DispStarted ? 1 : 0,
                IsDpTarget ? 1 : 0,
                InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ? 1 : 0,
                InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 ? 1 : 0,
                InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0 ? 1 : 0)) {
            return FALSE;
        }
        if (ActiveFlipPtr != NULL &&
            InterlockedCompareExchangePointer(ActiveFlipPtr, NULL, NULL) != Al) {
            if (OutSuperseded != NULL) {
                *OutSuperseded = TRUE;
            }
            return FALSE;
        }
        if (HwWaitFenceEx(WaitFence, sliceMs, FALSE)) {
            return TRUE;
        }
        waitedMs += sliceMs;
    }
    return HwIsFenceDonePublic(WaitFence);
}

VOID DispScanoutWork(VOID)
{
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    ULONGLONG pendingId;
    PUCHAR src;
    PMDL tmpMdl = NULL;
    ULONG srcPitch, copyW, copyH;

    if (!g_DispStarted || g_FbVa == NULL ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0) {
        return;
    }
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        /* Never starve Target 0's VSync flip/PresentId completion while SetVidPnSourceVisibility(0)
         * is active during a mode or Clone switch; record the committed flip without touching FB. */
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        al = g_FlipAlloc;
        addr = g_FlipAddr;
        pendingId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0);
        if (al != NULL || pendingId != 0ULL) {
            DispRecordCommittedFlip(addr, pendingId, FALSE, 0u, 0u, FALSE);
        }
        if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
            DispMpoSyncTouchedLayers(FALSE, 0u, 0u, 0u, FALSE);
        }
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    /* During a DFPS refresh-rate switch, Windows/DWM briefly presents 1-2 cleared all-black
     * swapchain frames across SetVidPnSourceVisibility(0->1) cycles (both legacy and MPO3).
     * Stay frozen on the live desktop snapshot in g_FbVa until the first real non-black frame
     * arrives (or 500 ms cap), while acknowledging PresentId so dxgkrnl never stalls. */
    if (InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0) {
        A740_ALLOCATION *fAl = g_FlipAlloc;
        PHYSICAL_ADDRESS fAddr = g_FlipAddr;
        ULONGLONG fPid = (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0);
        LARGE_INTEGER nowQpc = KeQueryPerformanceCounter(NULL);
        LONGLONG untilQpc = InterlockedCompareExchange64(&g_ModeSwitchUntilQpc, 0, 0);
        if (fAl != NULL && fAl->Bo != NULL) {
            ULONG waitFence = MsmBoMaxInFlightFence(fAl->Bo);
            if (waitFence != 0u) {
                (void)HwWaitFenceEx(waitFence, 30u, FALSE);
            }
        }
        if (untilQpc != 0 && nowQpc.QuadPart < untilQpc && DispIsSampledBlack(fAl)) {
            if (InterlockedIncrement(&g_DfpsHoldLogCnt) <= 6) {
                LogPrint("disp: DFPS hold-black-flip id=%llu (staying frozen in g_FbVa)\n", fPid);
            }
            if (fAl != NULL || fPid != 0ULL) {
                DispRecordCommittedFlip(fAddr, fPid, FALSE, 0u, 0u, FALSE);
            }
            if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0) {
                DispMpoSyncTouchedLayers(FALSE, 0u, 0u, 0u, FALSE);
            }
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        InterlockedExchange(&g_FreezeInFb, 0);
        LogPrint("disp: DFPS unfreeze id=%llu (non-black or window ended)\n", fPid);
    }
    /* Try full hardware SM8550 DPU 9.0 Multi-Plane Overlay commit when MPO3 is active! */
    if (InterlockedCompareExchange(&g_MpoActive, 0, 0) != 0 &&
        DispCommitMpoSnapshotPassive()) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return;
    }
    al = g_FlipAlloc;
    addr = g_FlipAddr;
    pendingId = (ULONGLONG)InterlockedCompareExchange64(&g_MpoPendingPresentId, 0, 0);
    if (al != NULL && g_FbVa != NULL) {
        if (al->Bo != NULL) {
            ULONG waitFence = MsmBoMaxInFlightFence(al->Bo);
            if (waitFence != 0u) {
                BOOLEAN superseded = FALSE;
                if (!DispWaitFlipFence(al, (PVOID volatile *)&g_FlipAlloc, waitFence, FALSE, &superseded)) {
                    if (!superseded) {
                        /* Never flip an unrendered stale backbuffer (prevents frame rollback/twitch);
                         * keep current valid frame on panel while acknowledging DWM PresentId cleanly. */
                        DispRecordCommittedFlip(addr, pendingId, FALSE, 0u, 0u, FALSE);
                        DispMpoSyncTouchedLayers(FALSE, 0u, 0u, 0u, FALSE);
                    }
                    KeReleaseMutex(&g_ScanLock, FALSE);
                    return;
                }
            }
        }
        /* If a newer flip superseded 'al' while waiting on its GPU fence, never scan out stale 'al'! */
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL) != al) {
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
        if (srcPitch >= 4u) {
            ULONG pitchW = srcPitch / 4u;
            ULONG sizeH = (ULONG)(al->Size / srcPitch);
            ULONG srcW = al->Desc.width ? al->Desc.width : g_PostInfo.Width;
            ULONG srcH = al->Desc.height ? al->Desc.height : g_PostInfo.Height;
            if (pitchW < srcW) srcW = pitchW;
            if (sizeH < srcH) srcH = sizeH;
            BOOLEAN isNativeSize = (BOOLEAN)(srcW == g_PostInfo.Width && srcH == g_PostInfo.Height);
            BOOLEAN addrChanged = FALSE;
            ULONG frameBefore = 0u;
            ULONG ctlFlushBefore = 0u;
            if (isNativeSize &&
                DispTryZeroCopyDirectScanout(al, srcPitch, srcW, srcH, &addrChanged, &frameBefore, &ctlFlushBefore)) {
                DispRecordCommittedFlip(addr, pendingId, addrChanged, frameBefore, ctlFlushBefore, g_IntfTimingValid);
                DispMpoSyncTouchedLayers(addrChanged, frameBefore, ctlFlushBefore, g_ActiveFlushMask, g_IntfTimingValid);
                g_ScanCount++;
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
        }
        src = AllocPixels(al);
        if (src == NULL && addr.QuadPart != 0) {
            src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
        }
        if (src != NULL) {
            srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
            if (srcPitch >= 4u) {
                ULONG pitchW = srcPitch / 4u;
                ULONG sizeH = (ULONG)(al->Size / srcPitch);
                ULONG fbW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
                ULONG fbH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
                ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
                ULONG rawW = al->Desc.width ? al->Desc.width : (a740_rot_is_portrait(activeRot) ? fbH : fbW);
                ULONG rawH = al->Desc.height ? al->Desc.height : (a740_rot_is_portrait(activeRot) ? fbW : fbH);
                ULONG swRot = a740_rot_needs_sw_transform(activeRot, rawW, rawH, fbW, fbH);
                if (pitchW < rawW) rawW = pitchW;
                if (sizeH < rawH) rawH = sizeH;

                if (swRot == 0u && rawW > 0u && rawH > 0u && (rawW != fbW || rawH != fbH)) {
                    /* Scaled / Clone mode: aspect-ratio-preserving centered blit into panel FB.
                     * When Clone mode is active on both Target 0 and Target 1, fuse both targets into a
                     * single-pass dirty-row cached blit (reusing g_ShadowVa, 0 extra RAM) -> 10x faster! */
                    BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                    BOOLEAN isRgba = (al->Desc.format == 32u);
                    LONG t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
                    LONG t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
                    ULONG dst1W = g_DpCommitTiming.h_active;
                    ULONG dst1H = g_DpCommitTiming.v_active;
                    BOOLEAN canFusedClone = (BOOLEAN)(
                        t0Src >= 0 && t1Src == t0Src &&
                        InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
                        InterlockedCompareExchange(&g_DpVisible, 0, 0) != 0 &&
                        dst1W > 0u && dst1W <= 4096u && dst1H > 0u &&
                        g_ShadowVa != NULL && rawW <= 4096u &&
                        ((SIZE_T)rawW * 4u * (SIZE_T)rawH) <= g_FbBytes &&
                        (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL) == al));
                    BOOLEAN fusedClone = FALSE;
                    if (canFusedClone && DispDpEnsureStaging(dst1W, dst1H) &&
                        g_DpStagingVa != NULL && g_DpStagingPa != 0ULL &&
                        g_DpStagingPitch >= dst1W * 4u &&
                        g_DpStagingBytes >= (SIZE_T)dst1W * (SIZE_T)dst1H * 4u) {
                        fusedClone = TRUE;
                    }

                    if (fusedClone) {
                        LARGE_INTEGER freq = { 0 }, t0, t1;
                        BOOLEAN useDoubleBuf = DispDpEnsureCloneBack(dst1W, dst1H);
                        ULONG backIdx = useDoubleBuf ? (1u - g_DpCloneFrontIdx) : 0u;
                        PUCHAR dst1Va = (backIdx != 0u) ? (PUCHAR)g_DpCloneBackVa : (PUCHAR)g_DpStagingVa;
                        ULONGLONG dst1Pa = (backIdx != 0u) ? g_DpCloneBackPa : g_DpStagingPa;
                        ULONG dst1Pitch = (backIdx != 0u) ? g_DpCloneBackPitch : g_DpStagingPitch;
                        ULONG waitUs = useDoubleBuf ? DispDpWaitCloneFlipLatch() : 0u;
                        BOOLEAN onCloneBuf = (BOOLEAN)(g_DpLastDirectPa == g_DpStagingPa ||
                                                       (useDoubleBuf && g_DpLastDirectPa == g_DpCloneBackPa));
                        BOOLEAN forceAll0 = (BOOLEAN)(
                            g_ShadowDirty || needRevert || !onCloneBuf ||
                            g_CloneShadowW != rawW || g_CloneShadowH != rawH ||
                            g_Tgt0LastScaledSrcW != rawW || g_Tgt0LastScaledSrcH != rawH ||
                            g_DpLastScaledSrcW != rawW || g_DpLastScaledSrcH != rawH ||
                            isRgba != g_LastScanRgba || g_LutActive != g_CloneLastLut);
                        if (forceAll0) {
                            g_DpCloneSlotValid[0] = FALSE;
                            g_DpCloneSlotValid[1] = FALSE;
                            RtlZeroMemory(g_DpClonePrevDirty, sizeof(g_DpClonePrevDirty));
                        }
                        BOOLEAN forceAll1 = (BOOLEAN)(forceAll0 || !g_DpCloneSlotValid[backIdx]);
                        ULONG dst1Rows = 0u;

                        t0 = KeQueryPerformanceCounter(&freq);
                        ULONG dirtyRows = DispBlitCloneDualDirty(
                            (PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch, g_LutActive,
                            dst1Va, dst1W, dst1H, dst1Pitch,
                            src, rawW, rawH, srcPitch, isRgba, forceAll0, forceAll1,
                            useDoubleBuf ? g_DpClonePrevDirty : NULL, &dst1Rows);
                        t1 = KeQueryPerformanceCounter(NULL);
                        ULONG us = (freq.QuadPart > 0)
                                 ? (ULONG)(((t1.QuadPart - t0.QuadPart) * 1000000LL) / freq.QuadPart) : 0u;
                        g_CloneUsSum += us;
                        g_CloneUsCount++;
                        g_LastScanRgba = isRgba;
                        g_CloneLastLut = g_LutActive;
                        g_CloneShadowW = rawW;
                        g_CloneShadowH = rawH;
                        g_Tgt0LastScaledSrcW = rawW;
                        g_Tgt0LastScaledSrcH = rawH;
                        g_DpLastScaledSrcW = rawW;
                        g_DpLastScaledSrcH = rawH;
                        g_ShadowDirty = FALSE;
                        g_DpCloneSlotValid[backIdx] = TRUE;

                        KeMemoryBarrier();
                        /* Atomically flip Target 1 (DP) to back staging buffer on next INTF_0 VSync */
                        {
                            int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
                            BOOLEAN fmtChanged = (BOOLEAN)(g_DpCurUnpack != DPU9_UNPACK_BGRX);
                            BOOLEAN needFlip = (BOOLEAN)((!onCloneBuf) || fmtChanged ||
                                                         (useDoubleBuf ? (dst1Rows > 0u) : (g_DpLastDirectPa != dst1Pa)));
                            ULONG dpFrameBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                                ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                            ULONG dpCtlFlushBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                                   ? MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) : 0u;
                            ULONG dpFlushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
                            if (needFlip) {
                                A740_DP_HW_IO dpIo;
                                DispDpMakeMdpIo(&dpIo);
                                if (fmtChanged && g_MdpVa != NULL) {
                                    MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                                    if (dualLm) {
                                        MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                                    }
                                    g_DpCurUnpack = DPU9_UNPACK_BGRX;
                                }
                                if (useDoubleBuf && g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
                                    g_DpCloneFlipFrame = dpFrameBefore;
                                    g_DpCloneFlipPending = TRUE;
                                }
                                a740_dpu9_dp_flip_dual(&dpIo, (uint32_t)dst1Pa, dst1Pitch, dst1W, dualLm);
                                g_DpLastDirectPa = dst1Pa;
                                g_DpCloneFrontIdx = backIdx;
                            }
                            LONG64 dpPend = InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
                            DispDpRecordCommittedFlip(g_DpFlipAddr, (ULONGLONG)dpPend, needFlip,
                                                      dpFrameBefore, dpCtlFlushBefore, dpFlushMask,
                                                      (g_MdpVa != NULL) ? TRUE : FALSE, NULL, TRUE);
                            g_DpScanCount++;
                            InterlockedExchange(&g_DpScanPending, 0);
                        }

                        ULONG revertFrame = (g_IntfTimingValid && g_MdpVa != NULL)
                                          ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                                          : 0u;
                        ULONG revertCtlFlush = (g_IntfTimingValid && g_MdpVa != NULL)
                                             ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                                             : 0u;
                        if (g_LastDirectPa != 0ULL) {
                            DispRevertToSplashFbEx(FALSE, al);
                        }
                        DispRecordCommittedFlip(addr, pendingId, needRevert, revertFrame, revertCtlFlush, g_IntfTimingValid);
                        DispMpoSyncTouchedLayers(needRevert, revertFrame, revertCtlFlush, g_ActiveFlushMask, g_IntfTimingValid);
                        g_ScanCount++;
                        if (g_ScanCount <= 10u || (g_ScanCount % 120u) == 0u ||
                            InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                            if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                                InterlockedDecrement(&g_PostCommitDiag);
                            }
                            ULONG avgUs = g_CloneUsCount ? (ULONG)(g_CloneUsSum / g_CloneUsCount) : us;
                            LogPrint("disp: fused-clone scanout #%u (%ux%u->%ux%u+%ux%u dirty=%u/%u last=%u us avg=%u us wait=%u us db=%u contig=%u pid=%llu)\n",
                                     g_ScanCount, rawW, rawH, fbW, fbH, dst1W, dst1H, dirtyRows, rawH,
                                     us, avgUs, waitUs, useDoubleBuf ? 1u : 0u,
                                     (al->Bo && al->Bo->Contiguous) ? 1u : 0u, pendingId);
                        }
                    } else {
                        BOOLEAN clearBorders = (BOOLEAN)(needRevert ||
                                                         g_Tgt0LastScaledSrcW != rawW || g_Tgt0LastScaledSrcH != rawH);
                        DispBlitScaledAspect((PUCHAR)g_FbVa, fbW, fbH, g_PostInfo.Pitch,
                                             src, rawW, rawH, srcPitch, isRgba, g_LutActive, clearBorders);
                        g_Tgt0LastScaledSrcW = rawW;
                        g_Tgt0LastScaledSrcH = rawH;
                        g_CloneShadowW = 0u;
                        g_CloneShadowH = 0u;
                        g_ShadowDirty = TRUE;
                        ULONG revertFrame = (g_IntfTimingValid && g_MdpVa != NULL)
                                          ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                                          : 0u;
                        ULONG revertCtlFlush = (g_IntfTimingValid && g_MdpVa != NULL)
                                             ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                                             : 0u;
                        if (g_LastDirectPa != 0ULL) {
                            KeMemoryBarrier();
                            DispRevertToSplashFbEx(FALSE, al);
                        }
                        DispRecordCommittedFlip(addr, pendingId, needRevert, revertFrame, revertCtlFlush, g_IntfTimingValid);
                        DispMpoSyncTouchedLayers(needRevert, revertFrame, revertCtlFlush, g_ActiveFlushMask, g_IntfTimingValid);
                        g_ScanCount++;
                        if (g_ScanCount <= 10u || (g_ScanCount % 120u) == 0u ||
                            InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                            if (InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0) {
                                InterlockedDecrement(&g_PostCommitDiag);
                            }
                            LogPrint("disp: scaled/clone scanout #%u (%ux%u->%ux%u pitch=%u pid=%llu)\n",
                                     g_ScanCount, rawW, rawH, fbW, fbH, srcPitch, pendingId);
                        }
                    }
                } else {
                    g_CloneShadowW = 0u;
                    g_CloneShadowH = 0u;
                    if (swRot != 0u) {
                        copyW = rawW;
                        copyH = rawH;
                    } else {
                        copyW = fbW;
                        copyH = fbH;
                        if (rawW < copyW) copyW = rawW;
                        if (rawH < copyH) copyH = rawH;
                    }
                    g_Tgt0LastScaledSrcW = 0u;
                    g_Tgt0LastScaledSrcH = 0u;
                    if (copyW > 0u && copyH > 0u) {
                        LARGE_INTEGER freq = {0}, t0, t1;
                        ULONG us = 0, row, dirtyRows = 0;
                        BOOLEAN needRevert = (BOOLEAN)(g_LastDirectPa != 0ULL);
                        BOOLEAN forceAll = (BOOLEAN)(g_ShadowDirty || needRevert);
                        BOOLEAN isRgba = (al->Desc.format == 32u);
                        SIZE_T rowBytes = (SIZE_T)copyW * 4u;

                        if (isRgba != g_LastScanRgba) {
                            forceAll = TRUE;
                            g_LastScanRgba = isRgba;
                        }
                        g_ShadowDirty = FALSE;
                        t0 = KeQueryPerformanceCounter(&freq);
                        if (swRot != 0u) {
                            dirtyRows = a740_rot_blit_32x32(
                                swRot, src, copyW, copyH, srcPitch,
                                (uint8_t *)g_FbVa, g_ShadowVa, fbW, fbH, g_PostInfo.Pitch,
                                forceAll ? 1 : 0, isRgba ? 1 : 0, g_LutActive ? 1 : 0,
                                (const uint32_t *)g_LutR, (const uint32_t *)g_LutG, (const uint32_t *)g_LutB,
                                (uint32_t (*)[32])g_RotTile);
                        } else {
                            for (row = 0; row < copyH; row++) {
                                const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                                PUCHAR fbRow = (PUCHAR)g_FbVa + (SIZE_T)row * g_PostInfo.Pitch;
                                if (g_ShadowVa != NULL) {
                                    PUCHAR shRow = g_ShadowVa + (SIZE_T)row * g_PostInfo.Pitch;
                                    if (!forceAll && RtlCompareMemory(shRow, srcRow, rowBytes) == rowBytes) {
                                        continue;
                                    }
                                    RtlCopyMemory(shRow, srcRow, rowBytes);
                                }
                                dirtyRows++;
                                if (isRgba) {
                                    if (!g_LutActive) {
                                        CopyRowRgbaToBgra((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                    } else {
                                        CopyRowRgbaWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                    }
                                } else if (!g_LutActive) {
                                    RtlCopyMemory(fbRow, srcRow, rowBytes);
                                } else {
                                    CopyRowWithLut((PULONG)fbRow, (const ULONG *)srcRow, copyW);
                                }
                            }
                        }
                        t1 = KeQueryPerformanceCounter(NULL);
                        ULONG revertFrame = (g_IntfTimingValid && g_MdpVa != NULL)
                                          ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                                          : 0u;
                        ULONG revertCtlFlush = (g_IntfTimingValid && g_MdpVa != NULL)
                                             ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                                             : 0u;
                        if (g_LastDirectPa != 0ULL) {
                            KeMemoryBarrier();
                            DispRevertToSplashFbEx(FALSE, al);
                        }
                        DispRecordCommittedFlip(addr, pendingId, needRevert, revertFrame, revertCtlFlush, g_IntfTimingValid);
                        DispMpoSyncTouchedLayers(needRevert, revertFrame, revertCtlFlush, g_ActiveFlushMask, g_IntfTimingValid);
                        g_ScanCount++;
                        g_ScanWinCount++;
                        g_ScanRowsSum += dirtyRows;
                        if (freq.QuadPart > 0) {
                            us = (ULONG)(((ULONGLONG)(t1.QuadPart - t0.QuadPart) * 1000000ULL) / (ULONGLONG)freq.QuadPart);
                            g_ScanUsSum += us;
                            if (us > g_ScanUsMax) {
                                g_ScanUsMax = us;
                            }
                        }
                        if (g_ScanCount == 1u || g_ScanCount == 10u ||
                            ((g_ScanCount % 120u) == 0u && g_ScanCount <= 3600u) ||
                            ((g_ScanCount % 600u) == 0u)) {
                            volatile ULONG *fb = (volatile ULONG *)g_FbVa;
                            SIZE_T stridePx = g_PostInfo.Pitch / 4u;
                            SIZE_T totalPx = g_FbBytes / 4u;
                            SIZE_T midIdx = (SIZE_T)(fbH / 2u) * stridePx + (SIZE_T)(fbW / 2u);
                            SIZE_T botIdx = (SIZE_T)(fbH > 8u ? (fbH - 8u) : 0u) * stridePx + (SIZE_T)(fbW / 2u);
                            ULONG p0 = (totalPx > 0u) ? fb[0] : 0u;
                            ULONG p1 = (midIdx < totalPx) ? fb[midIdx] : 0u;
                            ULONG p2 = (botIdx < totalPx) ? fb[botIdx] : 0u;
                            ULONG avg = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanUsSum / g_ScanWinCount) : us;
                            ULONG avgRows = (g_ScanWinCount > 0u) ? (ULONG)(g_ScanRowsSum / g_ScanWinCount) : dirtyRows;
                            ULONG flips = (ULONG)InterlockedCompareExchange(&g_FlipCount, 0, 0);
                            LogPrint("disp: scanout #%u flips=%u last=%u us avg=%u us max=%u us rows=%u/%u (%ux%u rot=%u pitch=%u->%u bo=%u px=%08x/%08x/%08x)\n",
                                     g_ScanCount, flips, us, avg, g_ScanUsMax, avgRows, copyH, copyW, copyH, swRot,
                                     srcPitch, g_PostInfo.Pitch, (al->Bo != NULL) ? 1u : 0u, p0, p1, p2);
                            g_ScanWinCount = 0;
                            g_ScanUsSum = 0;
                            g_ScanUsMax = 0;
                            g_ScanRowsSum = 0;
                        }
                    }
                }
            }
            if (tmpMdl != NULL) {
                GartUnmapVa(src, tmpMdl);
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispSystemDisplayEnable(VOID)
{
    /* Called at HIGH_LEVEL during Windows BugCheck (DxgkDdiSystemDisplayEnable) with other CPUs
     * halted: never block on any mutex/spinlock, and revert MDP VIG0/VIG1 from zero-copy direct
     * scanout back to the GOP splash framebuffer (0xb8000000) so the BSOD screen is visible! */
    g_ZeroCopyHwVerified = FALSE;
    InterlockedExchange(&g_DisplayBlank, 0);
    if (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
        ULONG fbPa = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
        DispMpoRestoreSinglePlaneLocked(fbPa, g_PostInfo.Pitch, D3DDDIFMT_X8R8G8B8);
        g_LastDirectPa = 0ULL;
        g_ShadowDirty = TRUE;
        KeMemoryBarrier();
    }
}

VOID DispSystemWrite(PVOID Src, UINT W, UINT H, UINT Stride, UINT X, UINT Y)
{
    UINT row, copyW, copyH;

    if (g_FbVa == NULL || Src == NULL || X >= g_PostInfo.Width || Y >= g_PostInfo.Height) {
        return;
    }
    if (g_LastDirectPa != 0ULL) {
        DispSystemDisplayEnable();
    }
    g_ShadowDirty = TRUE;
    copyW = (X + W > g_PostInfo.Width) ? (g_PostInfo.Width - X) : W;
    copyH = (Y + H > g_PostInfo.Height) ? (g_PostInfo.Height - Y) : H;
    for (row = 0; row < copyH; row++) {
        RtlCopyMemory((PUCHAR)g_FbVa + (SIZE_T)(Y + row) * g_PostInfo.Pitch + (SIZE_T)X * 4u,
                      (const UCHAR *)Src + (SIZE_T)row * Stride,
                      (SIZE_T)copyW * 4u);
    }
    KeMemoryBarrier();
}

/* ============================================================================
 * Target 1 / Source 1 External DisplayPort DPU 9.0 INTF_0 Pipeline
 * Independent hardware path: VIG2 -> LM2 -> PINGPONG_2 -> INTF_0 -> CTL_2
 * (ZERO overlap with Target 0's VIG0+VIG1 / LM0+LM1 / INTF_1+2 / CTL_0).
 * ========================================================================== */

static uint32_t DispMdpIoRd32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off)
{
    UNREFERENCED_PARAMETER(ctx);
    if (reg != A740_DP_MMIO_MDP || g_MdpVa == NULL || g_DispCcVa == NULL ||
        off >= MDP_SIZE || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return 0U;
    }
    return MmioR32(g_MdpVa, off);
}

static void DispMdpIoWr32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off, uint32_t val)
{
    UNREFERENCED_PARAMETER(ctx);
    if (reg != A740_DP_MMIO_MDP || g_MdpVa == NULL || g_DispCcVa == NULL ||
        off >= MDP_SIZE || !IsG116GateOpenQuiet(g_DispCcVa)) {
        return;
    }
    MmioW32(g_MdpVa, off, val);
}

static void DispMdpIoUdelay(void *ctx, uint32_t us)
{
    UNREFERENCED_PARAMETER(ctx);
    if (us == 0U) return;
    if (us <= 500U || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        KeStallExecutionProcessor(us);
    } else {
        LARGE_INTEGER dt;
        dt.QuadPart = -(LONGLONG)us * 10LL;
        KeDelayExecutionThread(KernelMode, FALSE, &dt);
    }
}

static VOID DispDpMakeMdpIo(A740_DP_HW_IO *io)
{
    RtlZeroMemory(io, sizeof(*io));
    io->rd32 = DispMdpIoRd32;
    io->wr32 = DispMdpIoWr32;
    io->udelay = DispMdpIoUdelay;
}

static VOID DispDpResetCloneSwapState(VOID)
{
    g_DpCloneFrontIdx = 0u;
    g_DpCloneSlotValid[0] = FALSE;
    g_DpCloneSlotValid[1] = FALSE;
    g_DpCloneFlipPending = FALSE;
    g_DpCloneFlipFrame = 0u;
    RtlZeroMemory(g_DpClonePrevDirty, sizeof(g_DpClonePrevDirty));
}

static ULONG DispDpWaitCloneFlipLatch(VOID)
{
    if (!g_DpCloneFlipPending || g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpenQuiet(g_DispCcVa)) {
        g_DpCloneFlipPending = FALSE;
        return 0u;
    }
    int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
    ULONG flushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
    LARGE_INTEGER freq = { 0 }, t0 = KeQueryPerformanceCounter(&freq);
    LONGLONG maxTicks = (freq.QuadPart > 0) ? ((freq.QuadPart * 22LL) / 1000LL) : 0LL;

    while (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        ULONG fl = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG fc = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        if ((fl & flushMask) == 0u && fc != g_DpCloneFlipFrame) {
            break;
        }
        if (maxTicks > 0LL && (KeQueryPerformanceCounter(NULL).QuadPart - t0.QuadPart) >= maxTicks) {
            break;
        }
        LARGE_INTEGER dly;
        dly.QuadPart = -5000LL; /* 0.5 ms */
        KeDelayExecutionThread(KernelMode, FALSE, &dly);
    }
    g_DpCloneFlipPending = FALSE;
    if (freq.QuadPart > 0) {
        LARGE_INTEGER t1 = KeQueryPerformanceCounter(NULL);
        return (ULONG)(((t1.QuadPart - t0.QuadPart) * 1000000LL) / freq.QuadPart);
    }
    return 0u;
}

static VOID DispDpFreeCloneBack(VOID)
{
    if (g_DpCloneBackMdl != NULL) {
        if (g_DpCloneBackScattered) {
            if (g_DpCloneBackPa != 0ULL) {
                DispMdssUnmapIova((ULONG)g_DpCloneBackPa);
            }
            TgFreePhysicalMdl(g_DpCloneBackMdl, g_DpCloneBackVa);
        } else {
            TgFreeContiguousMdl(g_DpCloneBackMdl, g_DpCloneBackVa, g_DpCloneBackBytes);
        }
        g_DpCloneBackMdl = NULL;
        g_DpCloneBackVa = NULL;
        g_DpCloneBackPa = 0ULL;
        g_DpCloneBackBytes = 0u;
        g_DpCloneBackPitch = 0u;
        g_DpCloneBackScattered = FALSE;
    }
    DispDpResetCloneSwapState();
}

static BOOLEAN DispDpEnsureCloneBack(UINT W, UINT H)
{
    ULONG pitch = W * 4u;
    SIZE_T bytes = ROUND_TO_PAGES((SIZE_T)pitch * (SIZE_T)H);
    PMDL mdl = NULL;
    PVOID va = NULL;
    ULONGLONG pa = 0ULL;
    BOOLEAN scattered = FALSE;

    if (W == 0u || H == 0u || bytes == 0u) {
        return FALSE;
    }
    if (g_DpCloneBackMdl != NULL && g_DpCloneBackBytes >= bytes && g_DpCloneBackVa != NULL && g_DpCloneBackPa != 0ULL) {
        if (g_DpCloneBackPitch != pitch) {
            RtlZeroMemory(g_DpCloneBackVa, bytes);
            KeMemoryBarrier();
            g_DpCloneBackPitch = pitch;
            g_DpCloneSlotValid[1] = FALSE;
        }
        return TRUE;
    }
    DispDpFreeCloneBack();

    if (DispMdssSmmuStage1Active()) {
        mdl = TgAllocScatteredWcMdl(bytes);
        if (mdl != NULL) {
            va = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
            ULONG iova = (va != NULL) ? DispMdssMapMdl(mdl, bytes, FALSE) : 0u;
            if (va != NULL && iova != 0u) {
                pa = (ULONGLONG)iova;
                scattered = TRUE;
                LogPrint("disp: DP clone back-buffer scattered WC %ux%u (%llu KB) -> MDSS IOVA=0x%llx\n",
                         W, H, (ULONGLONG)bytes / 1024ULL, pa);
            } else {
                if (iova != 0u) DispMdssUnmapIova(iova);
                TgFreePhysicalMdl(mdl, va);
                mdl = NULL;
                va = NULL;
            }
        }
    }
    if (mdl == NULL) {
        mdl = TgAllocContiguousMdl(bytes, &va);
        if (mdl != NULL && va != NULL) {
            PPFN_NUMBER pfns = MmGetMdlPfnArray(mdl);
            pa = (pfns != NULL) ? (((ULONGLONG)pfns[0]) << PAGE_SHIFT) : 0ULL;
            if (pa == 0ULL || pa > 0xFFFFFFFFULL || (pa + bytes) > 0x100000000ULL) {
                TgFreeContiguousMdl(mdl, va, bytes);
                mdl = NULL;
                va = NULL;
                pa = 0ULL;
            }
        } else if (mdl != NULL) {
            TgFreeContiguousMdl(mdl, va, bytes);
            mdl = NULL;
            va = NULL;
        }
    }
    if (mdl == NULL || va == NULL || pa == 0ULL) {
        return FALSE;
    }
    RtlZeroMemory(va, bytes);
    KeMemoryBarrier();
    g_DpCloneBackMdl = mdl;
    g_DpCloneBackVa = va;
    g_DpCloneBackPa = pa;
    g_DpCloneBackBytes = bytes;
    g_DpCloneBackPitch = pitch;
    g_DpCloneBackScattered = scattered;
    g_DpCloneSlotValid[1] = FALSE;
    return TRUE;
}

static VOID DispDpFreeStaging(VOID)
{
    DispDpFreeCloneBack();
    if (g_DpStagingMdl != NULL) {
        if (g_DpStagingScattered) {
            if (g_DpStagingPa != 0ULL) {
                DispMdssUnmapIova((ULONG)g_DpStagingPa);
            }
            TgFreePhysicalMdl(g_DpStagingMdl, g_DpStagingVa);
        } else {
            TgFreeContiguousMdl(g_DpStagingMdl, g_DpStagingVa, g_DpStagingBytes);
        }
        g_DpStagingMdl = NULL;
        g_DpStagingVa = NULL;
        g_DpStagingPa = 0ULL;
        g_DpStagingBytes = 0u;
        g_DpStagingPitch = 0u;
        g_DpStagingScattered = FALSE;
    }
}

static BOOLEAN DispDpEnsureStaging(UINT W, UINT H)
{
    ULONG pitch = W * 4u;
    SIZE_T bytes = ROUND_TO_PAGES((SIZE_T)pitch * (SIZE_T)H);
    PMDL mdl = NULL;
    PVOID va = NULL;
    PPFN_NUMBER pfns;
    ULONGLONG pa = 0ULL;
    BOOLEAN scattered = FALSE;

    if (W == 0u || H == 0u || bytes == 0u) {
        return FALSE;
    }
    if (g_DpStagingMdl != NULL && g_DpStagingBytes >= bytes) {
        if (g_DpStagingPitch != pitch) {
            RtlZeroMemory(g_DpStagingVa, bytes);
            KeMemoryBarrier();
            g_DpStagingPitch = pitch;
            DispDpFreeCloneBack();
        }
        return TRUE;
    }
    DispDpFreeStaging();

    if (DispMdssSmmuStage1Active()) {
        /* MDSS SMMU Stage-1 active: allocate scattered 4KB MmWriteCombined pages anywhere in
         * 8..16 GB RAM -> NEVER fails on hot-plug or fragmented <4 GiB memory! */
        mdl = TgAllocScatteredWcMdl(bytes);
        if (mdl != NULL) {
            va = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                              NormalPagePriority | MdlMappingNoExecute);
            ULONG iova = (va != NULL) ? DispMdssMapMdl(mdl, bytes, FALSE) : 0u;
            if (va != NULL && iova != 0u) {
                pa = (ULONGLONG)iova;
                scattered = TRUE;
                LogPrint("disp: DP staging scattered WC %ux%u (%llu KB) -> MDSS IOVA=0x%llx\n",
                         W, H, (ULONGLONG)bytes / 1024ULL, pa);
            } else {
                if (iova != 0u) DispMdssUnmapIova(iova);
                TgFreePhysicalMdl(mdl, va);
                mdl = NULL;
                va = NULL;
            }
        }
    }

    if (mdl == NULL) {
        mdl = TgAllocContiguousMdl(bytes, &va);
        if (mdl == NULL || va == NULL) {
            if (mdl != NULL) {
                TgFreeContiguousMdl(mdl, va, bytes);
                mdl = NULL;
                va = NULL;
            }
            SIZE_T target = (bytes * 4 > (128ULL * 1024ULL * 1024ULL))
                            ? (bytes * 4) : (128ULL * 1024ULL * 1024ULL);
            if (MsmShrinkPurge(target) > 0) {
                mdl = TgAllocContiguousMdl(bytes, &va);
            }
        }
        if (mdl == NULL || va == NULL) {
            if (mdl != NULL) TgFreeContiguousMdl(mdl, va, bytes);
            LogPrint("disp: DP staging contiguous alloc %ux%u (%llu B) failed\n", W, H, (ULONGLONG)bytes);
            return FALSE;
        }
        pfns = MmGetMdlPfnArray(mdl);
        pa = (pfns != NULL) ? (((ULONGLONG)pfns[0]) << PAGE_SHIFT) : 0ULL;
        if (pa == 0ULL || pa > 0xFFFFFFFFULL || (pa + bytes) > 0x100000000ULL) {
            TgFreeContiguousMdl(mdl, va, bytes);
            LogPrint("disp: DP staging PA 0x%llx outside 32-bit MDP range\n", pa);
            return FALSE;
        }
    }

    RtlZeroMemory(va, bytes);
    KeMemoryBarrier();
    g_DpStagingMdl = mdl;
    g_DpStagingVa = va;
    g_DpStagingPa = pa;
    g_DpStagingBytes = bytes;
    g_DpStagingPitch = pitch;
    g_DpStagingScattered = scattered;
    return TRUE;
}

static VOID DispDpPipelineDisable(VOID)
{
    A740_DP_HW_IO io;
    if (InterlockedExchange(&g_DpActive, 0) != 0) {
        /* Drain any in-flight DIRQL immediate DP flip, then release the atomic flag BEFORE
         * polling INTF_STATUS (which sleeps via KeDelayExecutionThread up to 1 frame). */
        while (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0) != 0) {
            KeStallExecutionProcessor(1u);
        }
        g_DpLastDirectPa = 0ULL;
        InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
        InterlockedExchange(&g_DpDirectFlipBusy, 0);
        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
        }

        DispDpMakeMdpIo(&io);
        a740_dpu9_dp_disable(&io);
        LogPrint("disp: DPU9 INTF_0 (DP) pipeline disabled (intfSt=0x%x)\n",
                 (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                     ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) : 0u);
    }
}

/* Safe pre-clock-gate quiesce: stops DPU9 INTF_0 and waits >1 frame (25 ms) BEFORE
 * DISP_CC DPTX0 pixel/link clocks are gated or reprogrammed, preventing SM8550 MDSS hangs! */
VOID DispDpQuiescePipelineBeforeClockGate(VOID)
{
    BOOLEAN wasActive = FALSE;
    if (!g_DispStarted || !g_ScanLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0) {
        return;
    }
    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        DispDpPipelineDisable();
        wasActive = TRUE;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    if (wasActive) {
        LARGE_INTEGER dt;
        DispPublishPanelState(FALSE);
        dt.QuadPart = -250000LL; /* 25 ms (> 1 full frame at 60 Hz) */
        KeDelayExecutionThread(KernelMode, FALSE, &dt);
    }
}

static BOOLEAN DispDpPipelineEnable(const A740_DP_TIMING *Timing)
{
    A740_DP_HW_IO io;
    NTSTATUS st;

    if (Timing == NULL || Timing->h_active == 0u || Timing->v_active == 0u) {
        return FALSE;
    }

    /* Ensure GPU/VSync are awake (e.g. if Target 0 entered D3 before Target 1 came up) */
    DispExitLowPower();

    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }

    /* CRITICAL: If INTF_0 is already running (mode/refresh change), quiesce INTF_0 and drain
     * 1 frame BEFORE DpStartVideoStream() reprograms DISP_CC DPTX0_PIXEL0_RCGR! */
    DispDpQuiescePipelineBeforeClockGate();

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    if (!g_MdssSmmuActive) {
        if (!g_MdssSmmuAttempted) {
            g_MdssSmmuAttempted = TRUE;
            (void)DispSetupMdssSmmuBypass();
        }
    }
    if (!DispDpEnsureStaging(Timing->h_active, Timing->v_active)) {
        KeReleaseMutex(&g_ScanLock, FALSE);
        return FALSE;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);

    st = DpStartVideoStream(Timing);
    if (!NT_SUCCESS(st)) {
        LogPrint("disp: DP StartVideoStream failed 0x%08x\n", st);
        return FALSE;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    DispDpMakeMdpIo(&io);
    if (a740_dpu9_dp_setup_pipeline(&io, Timing, (uint32_t)g_DpStagingPa, g_DpStagingPitch) == 0) {
        ULONG vig2Addr = MmioR32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR);
        ULONG vig3Addr = MmioR32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR);
        ULONG ctlFlush = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG intfEn   = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN);
        ULONG m3dMode  = MmioR32(g_MdpVa, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE);
        int dualLm     = a740_dpu9_dp_needs_dual_lm(Timing);
        g_DpCommitTiming = *Timing;
        g_DpLastDirectPa = g_DpStagingPa;
        DispDpResetCloneSwapState();
        g_DpCurUnpack = DPU9_UNPACK_BGRX;
        g_DpZeroCopyCount = 0u;
        g_DpLastScaledSrcW = 0u;
        g_DpLastScaledSrcH = 0u;
        g_DpScanCount = 0u;
        InterlockedExchange(&g_DpActiveDualLm, dualLm ? 1 : 0);
        InterlockedExchange(&g_DpMpoActive, 0);
        InterlockedExchange(&g_DpMpoFlipCount, 0);
        InterlockedExchange64(&g_DpMpoPendingPresentId, 0);
        InterlockedExchange64(&g_DpMpoCommittedPresentId, 0);
        InterlockedExchange64(&g_DpMpoLatchedPresentId, 0);
        InterlockedExchange(&g_DpMpoFlushPendingSeq, 0);
        InterlockedExchange(&g_DpMpoPendingTicks, 0);
        InterlockedExchange(&g_DpMpoFlushFrameCount, 0);
        InterlockedExchange(&g_DpMpoFlushNeedsHwCheck, 0);
        InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
        InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
        g_DpCommittedAddr.QuadPart = 0;
        g_DpLatchedAddr.QuadPart = 0;
        InterlockedExchange(&g_DpVisible, 1);
        InterlockedExchange(&g_DpActive, 1);
        ULONG mdpRcgr  = (g_DispCcVa != NULL) ? MmioR32(g_DispCcVa, 0x80DCu) : 0u;
        ULONG intfIntr = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + 0x2C4u) : 0u;
        LogPrint("disp: DPU9 INTF_0 (%s) LIVE %ux%u@%uHz fbPa=0x%llx vig2=0x%x vig3=0x%x m3d=0x%x intfEn=%u ctlFl=0x%x mdpCfg=0x%x intr=0x%x\n",
                 dualLm ? "DUAL-LM VIG2+3->LM2+3->M3D1->CTL2" : "VIG2->LM2->PP2->CTL2",
                 Timing->h_active, Timing->v_active, Timing->refresh_hz, g_DpStagingPa,
                 vig2Addr, vig3Addr, m3dMode, intfEn, ctlFlush, mdpRcgr, intfIntr);
        KeReleaseMutex(&g_ScanLock, FALSE);
        {
            KIRQL vsIrql;
            KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
            DispVsyncRecomputeLocked(TRUE);
            KeReleaseSpinLock(&g_VsyncLock, vsIrql);
        }
        return TRUE;
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
    return FALSE;
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate zero-copy DP flip fast-path on VIG2 (+VIG3):
 * eliminates DIRQL->DPC->Thread->g_ScanLock contention so 4K60 & 1080p240 latch in <5 us! */
static BOOLEAN DispTryImmediateDpDirectFlip(A740_ALLOCATION *Al, PHYSICAL_ADDRESS PrimaryAddr, ULONGLONG PresentId)
{
    ULONG dstW, dstH, srcPitch, pitchW, sizeH, srcW, srcH;
    PPFN_NUMBER pfns;
    ULONGLONG basePa = 0ULL;
    A740_DP_HW_IO io;

    if (!g_DispStarted || !g_MdssSmmuActive || g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 ||
        InterlockedCompareExchange(&g_DpVisible, 0, 0) == 0 ||
        Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }
    ULONG dpBoIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (!Al->Bo->Contiguous && dpBoIova == 0u) {
        return FALSE; /* First flip maps MDSS Stage-1 IOVA at PASSIVE_LEVEL in DispDpScanoutWork */
    }
    {
        ULONG fastFence = MsmBoLastFenceFast(Al->Bo);
        if (fastFence != 0u && !HwIsFenceDonePublic(fastFence)) {
            return FALSE; /* GPU still rendering this buffer: let DispScanThread wait cleanly */
        }
    }
    dstW = g_DpCommitTiming.h_active;
    dstH = g_DpCommitTiming.v_active;
    if (dstW == 0u || dstH == 0u) {
        return FALSE;
    }
    srcPitch = Al->Desc.pitch ? Al->Desc.pitch : g_DpStagingPitch;
    if (srcPitch < 4u) {
        return FALSE;
    }
    pitchW = srcPitch / 4u;
    sizeH = (ULONG)(Al->Size / srcPitch);
    srcW = Al->Desc.width ? Al->Desc.width : dstW;
    srcH = Al->Desc.height ? Al->Desc.height : dstH;
    if (pitchW < srcW) srcW = pitchW;
    if (sizeH < srcH) srcH = sizeH;
    if (srcW != dstW || srcH != dstH) {
        return FALSE; /* Scaled/Clone mode -> must use DispDpScanoutWork scaler */
    }
    ULONGLONG dpMdlBase = 0ULL;
    if (dpBoIova != 0u) {
        dpMdlBase = (ULONGLONG)dpBoIova;
    } else {
        pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) {
            return FALSE;
        }
        dpMdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    }
    if (!DispComputeDirectScanoutPa(dpMdlBase,
                                    (ULONGLONG)Al->Bo->Size, TRUE,
                                    Al->Desc.bo_offset, srcPitch, srcH, &basePa, NULL)) {
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        return FALSE;
    }
    ULONG wantUnpack = mdp_sspp_unpack_for_format(Al->Desc.format, DPU9_UNPACK_BGRX);
    /* Non-blocking atomic try-lock: safe at DIRQL */
    if (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0) != 0) {
        return FALSE;
    }
    ULONG zcNum = 0u;
    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
        int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
        BOOLEAN fmtChanged = (BOOLEAN)(wantUnpack != g_DpCurUnpack);
        BOOLEAN addrChanged = (BOOLEAN)(basePa != g_DpLastDirectPa || fmtChanged);
        ULONG frameBefore = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT);
        ULONG ctlFlushBefore = MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH);
        ULONG dpFlushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
        if (addrChanged) {
            if (fmtChanged) {
                MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                if (dualLm) {
                    MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                }
                g_DpCurUnpack = wantUnpack;
            }
            DispDpMakeMdpIo(&io);
            a740_dpu9_dp_flip_dual(&io, (uint32_t)basePa, srcPitch, dstW, dualLm);
            g_DpLastDirectPa = basePa;
        }
        DispDpRecordCommittedFlip(PrimaryAddr, PresentId, addrChanged, frameBefore, ctlFlushBefore, dpFlushMask, TRUE, Al->Bo, TRUE);
        g_DpScanCount++;
        g_DpZeroCopyCount++;
        zcNum = g_DpZeroCopyCount;
    }
    InterlockedExchange(&g_DpDirectFlipBusy, 0);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && (zcNum == 1u || (zcNum % 300u) == 0u)) {
        LogPrint("disp: DP ZERO-COPY immediate flip #%u pa=0x%llx (%ux%u pitch=%u fmt=%u)\n",
                 zcNum, basePa, srcW, srcH, srcPitch, Al->Desc.format);
    }
    return TRUE;
}

static VOID DispDpScanoutWork(VOID)
{
    A740_ALLOCATION *al;
    PHYSICAL_ADDRESS addr;
    A740_DP_HW_IO io;

    if (!g_DispStarted || InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 ||
        InterlockedCompareExchange(&g_DpVisible, 0, 0) == 0) {
        /* Even while DP pipeline is quiesced/blanked (e.g. during unplug or mode-switch),
         * still retire pending PresentId/address so dxgkrnl never hits TDR 0x117 waiting on Target 1! */
        if (g_DispStarted) {
            LONG64 pendingId = InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
            DispDpRecordCommittedFlip(g_DpFlipAddr, (ULONGLONG)pendingId, FALSE, 0u, 0u, 0u, FALSE, NULL, TRUE);
        }
        return;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    LONG64 dpPendingId = InterlockedCompareExchange64(&g_DpMpoPendingPresentId, 0, 0);
    al = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL);
    addr = g_DpFlipAddr;
    if (al != NULL && g_DpCommitTiming.h_active > 0u && g_DpCommitTiming.v_active > 0u) {
        ULONG dstW = g_DpCommitTiming.h_active;
        ULONG dstH = g_DpCommitTiming.v_active;
        ULONG srcPitch = al->Desc.pitch ? al->Desc.pitch : g_DpStagingPitch;
        ULONG srcW = al->Desc.width ? al->Desc.width : dstW;
        ULONG srcH = al->Desc.height ? al->Desc.height : dstH;
        if (al->Bo != NULL) {
            ULONG waitFence = MsmBoMaxInFlightFence(al->Bo);
            if (waitFence != 0u) {
                BOOLEAN superseded = FALSE;
                if (!DispWaitFlipFence(al, (PVOID volatile *)&g_DpFlipAlloc, waitFence, TRUE, &superseded)) {
                    if (!superseded) {
                        /* Never flip an unrendered stale backbuffer, while still promoting
                         * latched PresentId/address so dxgkrnl never hits VSync TDR 0x117. */
                        DispDpRecordCommittedFlip(addr, (ULONGLONG)dpPendingId, FALSE, 0u, 0u, 0u, FALSE, NULL, FALSE);
                    }
                    KeReleaseMutex(&g_ScanLock, FALSE);
                    return;
                }
            }
        }
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_DpFlipAlloc, NULL, NULL) != al) {
            KeReleaseMutex(&g_ScanLock, FALSE);
            return;
        }
        if (srcPitch >= 4u) {
            ULONG pitchW = srcPitch / 4u;
            ULONG sizeH = (ULONG)(al->Size / srcPitch);
            if (pitchW < srcW) srcW = pitchW;
            if (sizeH < srcH) srcH = sizeH;
        }
        DispDpMakeMdpIo(&io);

        /* Ensure MDSS SMMU bypass is active even in Second-screen-only mode before Target 0 ever scans out */
        if (!g_MdssSmmuActive && !g_MdssSmmuAttempted && g_DispCcVa != NULL && IsG116GateOpen(g_DispCcVa, FALSE)) {
            g_MdssSmmuAttempted = TRUE;
            if (!DispSetupMdssSmmuBypass()) {
                g_ZeroCopyHwVerified = FALSE;
            }
        }

        /* Fast path: 1:1 zero-copy direct scanout on VIG2 (+VIG3 for >2560px) via either
         * MDSS SMMU Stage-1 scattered WC IOVA (0x40000000+) or contiguous <4GB PA! */
        if (g_MdssSmmuActive && al->Bo != NULL && al->Bo->Mdl != NULL &&
            (al->Bo->Contiguous || (DispMdssSmmuStage1Active() && BoIsWc(al->Bo))) &&
            srcW == dstW && srcH == dstH) {
            ULONGLONG dpMdlBase = 0ULL;
            if (!al->Bo->Contiguous) {
                ULONG iova = DispMdssEnsureBoIova(al->Bo);
                if (iova != 0u) dpMdlBase = (ULONGLONG)iova;
            } else {
                PPFN_NUMBER pfns = MmGetMdlPfnArray(al->Bo->Mdl);
                if (pfns != NULL) dpMdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
            }
            ULONGLONG basePa = 0ULL;
            if (dpMdlBase != 0ULL &&
                DispComputeDirectScanoutPa(dpMdlBase,
                                           (ULONGLONG)al->Bo->Size, TRUE,
                                           al->Desc.bo_offset, srcPitch, srcH, &basePa, NULL)) {
                ULONG wantUnpack = mdp_sspp_unpack_for_format(al->Desc.format, DPU9_UNPACK_BGRX);
                int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
                while (InterlockedCompareExchange(&g_DpDirectFlipBusy, 1, 0) != 0) {
                    KeStallExecutionProcessor(1u);
                }
                BOOLEAN fmtChanged = (BOOLEAN)(wantUnpack != g_DpCurUnpack);
                BOOLEAN addrChanged = (BOOLEAN)(basePa != g_DpLastDirectPa || fmtChanged);
                ULONG frameBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                  ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                ULONG ctlFlushBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                     ? MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) : 0u;
                ULONG dpFlushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
                if (addrChanged) {
                    if (fmtChanged && g_MdpVa != NULL) {
                        MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                        if (dualLm) {
                            MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, wantUnpack);
                        }
                        g_DpCurUnpack = wantUnpack;
                    }
                    a740_dpu9_dp_flip_dual(&io, (uint32_t)basePa, srcPitch, dstW, dualLm);
                    g_DpLastDirectPa = basePa;
                }
                DispDpRecordCommittedFlip(addr, (ULONGLONG)dpPendingId, addrChanged,
                                          frameBefore, ctlFlushBefore, dpFlushMask,
                                          (g_MdpVa != NULL) ? TRUE : FALSE, al->Bo, TRUE);
                g_DpScanCount++;
                g_DpZeroCopyCount++;
                InterlockedExchange(&g_DpDirectFlipBusy, 0);
                if (g_DpZeroCopyCount <= 10u || (g_DpZeroCopyCount % 300u) == 0u) {
                    ULONG fcnt = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                    ULONG intr = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + 0x2C4u) : 0u;
                    ULONG p0 = 0u, pMid = 0u;
                    if (al->Bo->KernelVa != NULL) {
                        const volatile ULONG *pix = (const volatile ULONG *)((const UCHAR *)al->Bo->KernelVa + al->Desc.bo_offset);
                        p0 = pix[0];
                        pMid = pix[(SIZE_T)(srcH / 2u) * (srcPitch / 4u) + (srcW / 2u)];
                    }
                    LogPrint("disp: DP ZERO-COPY scanout #%u pa=0x%llx (%ux%u pitch=%u fmt=%u) pid=%llu px=%08x/%08x intf0Frame=%u intr=0x%x\n",
                             g_DpZeroCopyCount, basePa, srcW, srcH, srcPitch, al->Desc.format,
                             (ULONGLONG)dpPendingId, p0, pMid, fcnt, intr);
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
                return;
            }
        }

        /* Safe fallback & scaled/Clone blit: double-buffered ping-pong on DP staging + VSync-latched flip */
        if (g_DpStagingVa != NULL && g_DpStagingPa != 0ULL && srcW > 0u && srcH > 0u) {
            PMDL tmpMdl = NULL;
            PUCHAR src = AllocPixels(al);
            if (src == NULL && addr.QuadPart != 0) {
                src = (PUCHAR)GartMapVa((ULONGLONG)addr.QuadPart, al->Size, &tmpMdl);
            }
            if (src != NULL) {
                BOOLEAN isRgba = (al->Desc.format == 32u);
                BOOLEAN useDb = (srcW != dstW || srcH != dstH) ? DispDpEnsureCloneBack(dstW, dstH) : FALSE;
                ULONG bIdx = useDb ? (1u - g_DpCloneFrontIdx) : 0u;
                PUCHAR dstVa = (bIdx != 0u) ? (PUCHAR)g_DpCloneBackVa : (PUCHAR)g_DpStagingVa;
                ULONGLONG dstPa = (bIdx != 0u) ? g_DpCloneBackPa : g_DpStagingPa;
                ULONG dstPitch = (bIdx != 0u) ? g_DpCloneBackPitch : g_DpStagingPitch;
                if (useDb) {
                    (VOID)DispDpWaitCloneFlipLatch();
                }
                if (srcW != dstW || srcH != dstH) {
                    BOOLEAN clearBorders = (BOOLEAN)(!g_DpCloneSlotValid[bIdx] || g_DpLastScaledSrcW != srcW || g_DpLastScaledSrcH != srcH);
                    DispBlitScaledAspect(dstVa, dstW, dstH, dstPitch,
                                         src, srcW, srcH, srcPitch, isRgba, FALSE, clearBorders);
                    g_DpLastScaledSrcW = srcW;
                    g_DpLastScaledSrcH = srcH;
                    g_DpCloneSlotValid[bIdx] = TRUE;
                } else {
                    SIZE_T rowBytes = (SIZE_T)dstW * 4u;
                    g_DpLastScaledSrcW = 0u;
                    g_DpLastScaledSrcH = 0u;
                    for (ULONG y = 0u; y < dstH; y++) {
                        const UCHAR *srcRow = src + (SIZE_T)y * srcPitch;
                        PUCHAR dstRow = dstVa + (SIZE_T)y * dstPitch;
                        if (isRgba) {
                            CopyRowRgbaToBgra((PULONG)dstRow, (const ULONG *)srcRow, dstW);
                        } else {
                            RtlCopyMemory(dstRow, srcRow, rowBytes);
                        }
                    }
                }
                KeMemoryBarrier();
                {
                    int dualLm = (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0);
                    BOOLEAN fmtChanged = (BOOLEAN)(g_DpCurUnpack != DPU9_UNPACK_BGRX);
                    BOOLEAN addrChanged = (BOOLEAN)(g_DpLastDirectPa != dstPa || fmtChanged);
                    ULONG frameBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                      ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                    ULONG ctlFlushBefore = (g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa))
                                         ? MmioR32(g_MdpVa, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) : 0u;
                    ULONG dpFlushMask = dualLm ? ((1u << 2) | (1u << 18)) : (1u << 2);
                    if (addrChanged) {
                        if (fmtChanged && g_MdpVa != NULL) {
                            MmioW32(g_MdpVa, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                            if (dualLm) {
                                MmioW32(g_MdpVa, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
                            }
                            g_DpCurUnpack = DPU9_UNPACK_BGRX;
                        }
                        if (useDb && g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
                            g_DpCloneFlipFrame = frameBefore;
                            g_DpCloneFlipPending = TRUE;
                        }
                        a740_dpu9_dp_flip_dual(&io, (uint32_t)dstPa, dstPitch, dstW, dualLm);
                        g_DpLastDirectPa = dstPa;
                        g_DpCloneFrontIdx = bIdx;
                    }
                    DispDpRecordCommittedFlip(addr, (ULONGLONG)dpPendingId, addrChanged,
                                              frameBefore, ctlFlushBefore, dpFlushMask,
                                              (g_MdpVa != NULL) ? TRUE : FALSE, NULL, TRUE);
                }
                g_DpScanCount++;
                if (g_DpScanCount <= 10u || (g_DpScanCount % 300u) == 0u) {
                    volatile ULONG *fb = (volatile ULONG *)dstVa;
                    ULONG p0 = fb[0];
                    ULONG pMid = fb[(SIZE_T)(dstH / 2u) * (dstPitch / 4u) + (dstW / 2u)];
                    ULONG fcnt = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_COUNT) : 0u;
                    LogPrint("disp: DP staging scanout #%u pa=0x%llx (%ux%u->%ux%u) pid=%llu px=%08x/%08x intf0Frame=%u\n",
                             g_DpScanCount, dstPa, srcW, srcH, dstW, dstH, (ULONGLONG)dpPendingId, p0, pMid, fcnt);
                }
                if (tmpMdl != NULL) {
                    GartUnmapVa(src, tmpMdl);
                }
            }
        }
    }
    KeReleaseMutex(&g_ScanLock, FALSE);
}

VOID DispNotifyDpHotplug(BOOLEAN Connected)
{
    DXGK_CHILD_STATUS cs;

    if (!g_DispStarted) {
        return;
    }
    if (!Connected && KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit) {
        KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
        DispDpPipelineDisable();
        DispDpFreeStaging();
        g_DpFlipAlloc = NULL;
        g_CloneShadowW = 0u;
        g_CloneShadowH = 0u;
        KeReleaseMutex(&g_ScanLock, FALSE);
        DispPublishPanelState(FALSE);
    }
    if (g_DispDxgk.DxgkCbIndicateChildStatus != NULL && g_DispDxgk.DeviceHandle != NULL) {
        RtlZeroMemory(&cs, sizeof(cs));
        cs.Type = StatusConnection;
        cs.ChildUid = 1u;
        cs.HotPlug.Connected = Connected;
        NTSTATUS st = g_DispDxgk.DxgkCbIndicateChildStatus(g_DispDxgk.DeviceHandle, &cs);
        LogPrint("disp: DxgkCbIndicateChildStatus(target=1, connected=%u) -> 0x%08x\n",
                 Connected ? 1u : 0u, st);
    }
    /* If HPD bounced 0->1 while Target 1 was already committed in the active VidPN,
     * Windows may not re-issue CommitVidPn — re-enable DPU9 INTF_0 + DP video immediately! */
    if (Connected && KeGetCurrentIrql() == PASSIVE_LEVEL &&
        InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) >= 0 &&
        InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
        DpIsConnected()) {
        A740_DP_TIMING t;
        RtlZeroMemory(&t, sizeof(t));
        if (g_DpCommitTiming.h_active > 0u && g_DpCommitTiming.v_active > 0u && g_DpCommitTiming.pixel_clk_khz > 0u) {
            t = g_DpCommitTiming;
        } else {
            (void)DpGetPreferredTiming(&t);
        }
        if (t.h_active > 0u && t.v_active > 0u && DispDpPipelineEnable(&t)) {
            InterlockedExchange(&g_DpVisible, 1);
            InterlockedExchange(&g_DpScanPending, 1);
            DispKickScanout();
            DispPublishPanelState(FALSE);
        }
    }
}

NTSTATUS DispSetSourceAddress(const DXGKARG_SETVIDPNSOURCEADDRESS *A)
{
    static ULONG flipLog = 0;
    BOOLEAN forTgt0, forTgt1;
    BOOLEAN needKick = FALSE;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        /* Fallback before first CommitVidPn */
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    if (forTgt1) {
        InterlockedExchange(&g_DpMpoActive, 0);
        g_DpFlipAddr = A->PrimaryAddress;
        if (A->hAllocation != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, A->hAllocation);
            InterlockedExchange(&g_DpVisible, 1);
        }
        if (!DispTryImmediateDpDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, 0ULL)) {
            InterlockedExchange(&g_DpScanPending, 1);
            needKick = TRUE;
        }
    }
    if (forTgt0) {
        /* Legacy SetVidPnSourceAddress MUST clear g_MpoActive so VsyncNotifyRoutine delivers
         * DXGK_INTERRUPT_CRTC_VSYNC (not stale MPO2 with old PresentId) during Clone/mode switches! */
        InterlockedExchange(&g_MpoActive, 0);
        InterlockedIncrement(&g_MpoLayerSeq);
        KeMemoryBarrier();
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            g_MpoLayers[l].Enabled = FALSE;
            g_MpoLayers[l].Touched = FALSE;
            g_MpoLayers[l].Alloc = NULL;
            g_MpoLayers[l].PresentId = 0ULL;
            InterlockedExchange(&g_MpoLayerLatch[l].Active, 0);
            InterlockedExchangePointer((PVOID volatile *)&g_MpoActiveScanBo[l], NULL);
            InterlockedExchangePointer((PVOID volatile *)&g_MpoPendingScanBo[l], NULL);
        }
        if (g_MpoScanReleaseEvtInit && KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
        } else {
            InterlockedExchange(&g_MpoScanReleased, 1);
        }
        KeMemoryBarrier();
        InterlockedIncrement(&g_MpoLayerSeq);
        InterlockedExchange(&g_MpoLastCommittedSeq, 0);
        InterlockedIncrement(&g_FlipCount);
        g_FlipAddr = A->PrimaryAddress;
        if (A->hAllocation != NULL) {
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, A->hAllocation);
        }
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL &&
            (++flipLog <= 16 || InterlockedCompareExchange(&g_PostCommitDiag, 0, 0) > 0)) {
            if (flipLog > 16) InterlockedDecrement(&g_PostCommitDiag);
            LogPrint("disp: SetVidPnSourceAddress src=%u alloc=%p addr=0x%llx flags=0x%x irql=%u\n",
                     A->VidPnSourceId, A->hAllocation, (ULONGLONG)A->PrimaryAddress.QuadPart,
                     A->Flags.Value, KeGetCurrentIrql());
        }
        if (!DispTryImmediateDirectFlip((A740_ALLOCATION *)A->hAllocation, A->PrimaryAddress, 0ULL)) {
            needKick = TRUE;
        }
    }
    if (needKick && g_DispStarted) {
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}

static volatile LONG g_VsyncSuspended = 0;

static VOID DispEnterLowPower(VOID)
{
    KIRQL irql;
    if (InterlockedExchange(&g_DispLowPower, 1) != 0) {
        return;
    }
    KeAcquireSpinLock(&g_VsyncLock, &irql);
    {
        LONG mask = (InterlockedCompareExchange(&g_VsyncEnabledSrc[0], 0, 0) ? 1 : 0) |
                    (InterlockedCompareExchange(&g_VsyncEnabledSrc[1], 0, 0) ? 2 : 0);
        if (mask != 0) {
            InterlockedExchange(&g_VsyncSuspended, mask);
        }
        InterlockedExchange(&g_VsyncEnabled, 0);
        InterlockedExchange(&g_DpVsyncEnabled, 0);
    }
    if (g_VsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_VsyncTimer, NULL);
    }
    if (g_DpVsyncTimer != NULL) {
        (VOID)ExCancelTimer(g_DpVsyncTimer, NULL);
    }
    KeReleaseSpinLock(&g_VsyncLock, irql);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_TimerResSet) {
        (VOID)ExSetTimerResolution(5000u, FALSE);
        g_TimerResSet = FALSE;
        LogPrint("disp: S0ix low-power: VSync paused, timer res released, GPU->F2\n");
    }
    EngNotifyFState(2u);
}

static VOID DispExitLowPower(VOID)
{
    LONG mask;
    if (InterlockedExchange(&g_DispLowPower, 0) == 0) {
        return;
    }
    EngNotifyFState(0u);
    /* No global ExSetTimerResolution(5000, TRUE) needed: EX_TIMER_HIGH_RESOLUTION handles VSync pacing directly. */
    LogPrint("disp: S0ix resume: GPU->F0\n");
    mask = InterlockedExchange(&g_VsyncSuspended, 0);
    if (mask != 0) {
        KIRQL irql;
        KeAcquireSpinLock(&g_VsyncLock, &irql);
        if ((mask & 1) != 0) InterlockedExchange(&g_VsyncEnabledSrc[0], 1);
        if ((mask & 2) != 0) InterlockedExchange(&g_VsyncEnabledSrc[1], 1);
        DispVsyncRecomputeLocked(TRUE);
        KeReleaseSpinLock(&g_VsyncLock, irql);
    }
}

static NTSTATUS DispConsoleDisplayCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context)
{
    UNREFERENCED_PARAMETER(SettingGuid);
    UNREFERENCED_PARAMETER(Context);
    if (!g_DispStarted || Value == NULL || ValueLength < sizeof(ULONG)) {
        return STATUS_SUCCESS;
    }
    ULONG st = *(const ULONG *)Value;
    if (st == 0u) {
        LogPrint("disp: ConsoleDisplay OFF -> entering low power\n");
        DispEnterLowPower();
    } else {
        LogPrint("disp: ConsoleDisplay ON(%u) -> exiting low power\n", st);
        DispExitLowPower();
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispSetPowerState(ULONG Uid, DEVICE_POWER_STATE Ps)
{
    LogPrint("disp: SetPowerState uid=0x%x ps=%u (tgt0Src=%ld tgt1Src=%ld dpAct=%ld)\n",
             Uid, (ULONG)Ps,
             InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0),
             InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0),
             InterlockedCompareExchange(&g_DpActive, 0, 0));
    if (Uid == 0u || Uid == DISPLAY_ADAPTER_HW_ID) {
        if (Ps != PowerDeviceD0) {
            InterlockedExchange(&g_DisplayBlank, 1);
            InterlockedExchange(&g_FreezeInFb, 0);
            InterlockedExchange(&g_TargetDbv, 0);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(0u);
                InterlockedExchange(&g_AppliedDbv, 0);
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    DispRevertToSplashFb();
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            if (Uid == DISPLAY_ADAPTER_HW_ID) {
                if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit &&
                    InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
                    DispDpQuiescePipelineBeforeClockGate();
                    DpStopVideoStream();
                }
                DispEnterLowPower();
            } else if (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
                       InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) < 0) {
                /* Only pause VSync / drop GPU to F2 when Target 1 (DP) is NOT active!
                 * In "Second screen only", Target 0 enters D3 while Target 1 needs live VSync + F0. */
                DispEnterLowPower();
            }
        } else {
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            USHORT dbv = g_PctToDbv[pct];
            DispExitLowPower();
            InterlockedExchange(&g_DisplayBlank, 0);
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            g_ShadowDirty = TRUE;
            DispKickScanout();
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                (VOID)DispHwSetDbv(dbv);
                InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
        }
    } else if (Uid == 1u) {
        if (Ps != PowerDeviceD0) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit) {
                DispDpQuiescePipelineBeforeClockGate();
                DpStopVideoStream();
            }
            if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 &&
                InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0) {
                DispEnterLowPower();
            }
        } else {
            DispExitLowPower();
            if (DpIsConnected() && g_DpCommitTiming.h_active > 0u &&
                InterlockedCompareExchange(&g_DpActive, 0, 0) == 0 &&
                KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (DispDpPipelineEnable(&g_DpCommitTiming)) {
                    InterlockedExchange(&g_DpScanPending, 1);
                    DispKickScanout();
                }
            }
        }
    }
    DispPublishPanelState(FALSE);
    return STATUS_SUCCESS;
}

UINT DispGetTargetHz(VOID)
{
    LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    return (hz >= 30 && hz <= 240) ? (UINT)hz : 120u;
}

UINT DispGetSourceRefreshHz(UINT SrcId)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1 = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    if (t0 >= 0 && t1 >= 0 && t0 == t1 && (LONG)SrcId == t0) {
        /* Clone mode: one VidPnSource drives both internal panel and external DP.
         * Report min(tgt0Hz, dpHz) (never 0/0, which dxgkrnl CheckDisplayMode rejects)
         * so DWM's Clone primary passes SetDisplayMode validation cleanly. */
        UINT hz0 = DispGetTargetHz();
        UINT hz1 = (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u)
                 ? g_DpCommitTiming.refresh_hz : 60u;
        return (hz0 < hz1) ? hz0 : hz1;
    }
    if ((LONG)SrcId == t1 && (LONG)SrcId != t0) {
        if (g_DpCommitTiming.refresh_hz >= 24u && g_DpCommitTiming.refresh_hz <= 360u) {
            return g_DpCommitTiming.refresh_hz;
        }
        {
            A740_DP_TIMING t;
            DpGetPreferredTiming(&t);
            if (t.refresh_hz >= 24u && t.refresh_hz <= 360u) {
                return t.refresh_hz;
            }
        }
        return 60u;
    }
    return DispGetTargetHz();
}

NTSTATUS DispSetVisibility(const DXGKARG_SETVIDPNSOURCEVISIBILITY *A)
{
    static LONG s_LastVis0 = -1;
    static LONG s_LastVis1 = -1;
    BOOLEAN forTgt0, forTgt1;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    if (forTgt1) {
        LONG v = A->Visible ? 1 : 0;
        if (InterlockedExchange(&s_LastVis1, v) != v) {
            LogPrint("disp: SetVidPnSourceVisibility(tgt1) src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
        }
        InterlockedExchange(&g_DpVisible, v);
        if (!A->Visible) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                if (g_DpStagingVa != NULL && g_DpStagingBytes > 0u) {
                    RtlZeroMemory(g_DpStagingVa, g_DpStagingBytes);
                    KeMemoryBarrier();
                    if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 && g_DpStagingPa != 0ULL) {
                        A740_DP_HW_IO io;
                        DispDpMakeMdpIo(&io);
                        a740_dpu9_dp_flip_dual(&io, (uint32_t)g_DpStagingPa, g_DpStagingPitch,
                                               g_DpCommitTiming.h_active,
                                               (int)InterlockedCompareExchange(&g_DpActiveDualLm, 0, 0));
                        g_DpLastDirectPa = g_DpStagingPa;
                        DispDpResetCloneSwapState();
                    }
                }
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        } else {
            DispExitLowPower();
            if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
                InterlockedExchange(&g_DpScanPending, 1);
                DispKickScanout();
            }
        }
    }
    if (forTgt0) {
        LONG v = A->Visible ? 1 : 0;
        if (InterlockedExchange(&s_LastVis0, v) != v) {
            LogPrint("disp: SetVidPnSourceVisibility(tgt0) src=%u vis=%u\n", A->VidPnSourceId, A->Visible);
        }
        if (!A->Visible) {
            /* Do NOT power off KTZ8866 physical backlight or copy 24 MB from WC memory here:
             * DWM/dxgkrnl toggles SetVidPnSourceVisibility(0->1) repeatedly on ESC / fullscreen
             * transitions / UAC with no refresh-rate change! True panel power-off is handled by
             * DispCommitVidPn (!hasTgt0 / PathPoweredOff), DispSetPowerState, and ConsoleDisplayCb,
             * while DFPS freeze-frame snapshot is taken strictly in DispCommitVidPn when g_HwPanelHz != hz. */
            InterlockedExchange(&g_DisplayBlank, 1);
            g_ShadowDirty = TRUE;
        } else {
            DispExitLowPower();
            InterlockedExchange(&g_DisplayBlank, 0);
            g_ShadowDirty = TRUE;
            if (InterlockedCompareExchange(&g_FreezeInFb, 0, 0) == 0) {
                DispKickScanout();
            }
            if (InterlockedCompareExchange(&g_AppliedDbv, 0, 0) == 0 &&
                InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) >= 0) {
                LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
                if (pct < 0) pct = 0;
                if (pct > 100) pct = 100;
                USHORT dbv = g_PctToDbv[pct];
                InterlockedExchange(&g_TargetDbv, (LONG)dbv);
                if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                    (VOID)DispHwSetDbv(dbv);
                    InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
                } else if (g_BrightThread != NULL) {
                    KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
                }
            }
            /* Re-publish panelOn=1 so NovatekTouch leaves Suppressed mode after transient vis=0->CommitVidPn->vis=1 switches. */
            DispPublishPanelState(FALSE);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispApplyGammaRamp(const D3DKMDT_GAMMA_RAMP *Ramp, BOOLEAN Kick)
{
    static ULONG grLog = 0;
    NTSTATUS st = STATUS_SUCCESS;
    BOOLEAN prevActive = FALSE;
    BOOLEAN active = FALSE;
    ULONG r255 = 0xFFu, g255 = 0xFFu, b255 = 0xFFu;

    if (!g_ScanLockInit) {
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
    prevActive = g_LutActive;
    if (Ramp == NULL || Ramp->Type == D3DDDI_GAMMARAMP_DEFAULT || Ramp->Type == D3DDDI_GAMMARAMP_UNINITIALIZED) {
        g_LutActive = FALSE;
        if (prevActive) {
            g_ShadowDirty = TRUE;
        }
    } else if (Ramp->Type == D3DDDI_GAMMARAMP_RGB256x3x16) {
        const D3DDDI_GAMMA_RAMP_RGB256x3x16 *tbl = Ramp->Data.pRgb256x3x16;
        if (tbl == NULL || Ramp->DataSize < sizeof(*tbl)) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG i;
            BOOLEAN isIdentity = TRUE;
            for (i = 0; i < 256u; i++) {
                ULONG r8 = (ULONG)(tbl->Red[i] >> 8);
                ULONG g8 = (ULONG)(tbl->Green[i] >> 8);
                ULONG b8 = (ULONG)(tbl->Blue[i] >> 8);
                g_LutR[i] = r8 << 16;
                g_LutG[i] = g8 << 8;
                g_LutB[i] = b8;
                if (r8 != i || g8 != i || b8 != i) {
                    isIdentity = FALSE;
                }
            }
            g_LutActive = !isIdentity;
            g_ShadowDirty = TRUE;
        }
    } else {
        st = STATUS_NOT_SUPPORTED;
    }
    active = g_LutActive;
    if (active) {
        r255 = g_LutR[255] >> 16;
        g255 = g_LutG[255] >> 8;
        b255 = g_LutB[255];
    }
    KeReleaseMutex(&g_ScanLock, FALSE);

    if (NT_SUCCESS(st) && ((active != prevActive) || grLog < 8u) && grLog < 64u) {
        grLog++;
        LogPrint("disp: GammaRamp type=%u active=%u r255=0x%02x g255=0x%02x b255=0x%02x\n",
                 Ramp ? (ULONG)Ramp->Type : 0u, active ? 1u : 0u,
                 r255, g255, b255);
    }
    if (NT_SUCCESS(st) && Kick && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

NTSTATUS DispUpdateActiveVidPnPresentPath(const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *A)
{
    NTSTATUS st = STATUS_SUCCESS;
    ULONG rawRot;
    BOOLEAN rotChanged = FALSE;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnPresentPathInfo.VidPnTargetId != 0u) {
        return STATUS_SUCCESS;
    }
    rawRot = (ULONG)A->VidPnPresentPathInfo.ContentTransformation.Rotation;
    if (a740_rot_is_pinned(rawRot)) {
        ULONG normRot = a740_rot_normalize(rawRot);
        LONG prev = InterlockedExchange(&g_ActiveRotation, (LONG)normRot);
        if ((ULONG)prev != normRot) {
            rotChanged = TRUE;
            LogPrint("disp: UpdateActiveVidPnPresentPath rotation %ld -> %u (raw=%u)\n",
                     prev, normRot, rawRot);
            if (g_ScanLockInit) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
        }
    }
    if (A->VidPnPresentPathInfo.GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
        st = DispApplyGammaRamp(&A->VidPnPresentPathInfo.GammaRamp, !rotChanged);
    }
    if (rotChanged && g_DispStarted) {
        DispKickScanout();
    }
    return st;
}

static VOID DispInspectVidPnTopology(PDXGKRNL_INTERFACE Dxgk, D3DKMDT_HVIDPN VidPn,
                                     BOOLEAN *HasTarget0, LONG *Target0SrcId, UINT *Target0Hz, UINT *Target0Rot,
                                     BOOLEAN *HasTarget1, LONG *Target1SrcId, A740_DP_TIMING *Target1Timing,
                                     UINT SrcW[2], UINT SrcH[2])
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;

    *HasTarget0 = FALSE;
    *Target0SrcId = -1;
    *Target0Hz = 120u;
    if (Target0Rot != NULL) {
        *Target0Rot = A740_ROT_UNINITIALIZED;
    }
    *HasTarget1 = FALSE;
    *Target1SrcId = -1;
    SrcW[0] = 0u; SrcH[0] = 0u;
    SrcW[1] = 0u; SrcH[1] = 0u;
    DpGetPreferredTiming(Target1Timing);

    if (Dxgk == NULL || Dxgk->DxgkCbQueryVidPnInterface == NULL || VidPn == NULL) {
        return;
    }
    if (!NT_SUCCESS(Dxgk->DxgkCbQueryVidPnInterface(VidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf)) || vidpnIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(vidpnIf->pfnGetTopology(VidPn, &topo, &topoIf)) || topoIf == NULL) {
        return;
    }
    if (!NT_SUCCESS(topoIf->pfnAcquireFirstPathInfo(topo, &path)) || path == NULL) {
        return;
    }

    while (path != NULL) {
        D3DKMDT_HVIDPNTARGETMODESET tset = NULL;
        const DXGK_VIDPNTARGETMODESET_INTERFACE *tsetIf = NULL;
        const D3DKMDT_VIDPN_TARGET_MODE *tmode = NULL;

        if (path->VidPnSourceId < 2u && SrcW[path->VidPnSourceId] == 0u) {
            D3DKMDT_HVIDPNSOURCEMODESET sset = NULL;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *ssetIf = NULL;
            const D3DKMDT_VIDPN_SOURCE_MODE *smode = NULL;
            if (NT_SUCCESS(vidpnIf->pfnAcquireSourceModeSet(VidPn, path->VidPnSourceId, &sset, &ssetIf)) && ssetIf != NULL) {
                if (NT_SUCCESS(ssetIf->pfnAcquirePinnedModeInfo(sset, &smode)) && smode != NULL) {
                    if (smode->Type == D3DKMDT_RMT_GRAPHICS) {
                        SrcW[path->VidPnSourceId] = smode->Format.Graphics.PrimSurfSize.cx;
                        SrcH[path->VidPnSourceId] = smode->Format.Graphics.PrimSurfSize.cy;
                    }
                    ssetIf->pfnReleaseModeInfo(sset, smode);
                }
                vidpnIf->pfnReleaseSourceModeSet(VidPn, sset);
            }
        }

        if (path->VidPnTargetId == 0u) {
            *HasTarget0 = TRUE;
            *Target0SrcId = (LONG)path->VidPnSourceId;
            if (Target0Rot != NULL && a740_rot_is_pinned((ULONG)path->ContentTransformation.Rotation)) {
                *Target0Rot = a740_rot_normalize((ULONG)path->ContentTransformation.Rotation);
            }
            if (path->GammaRamp.Type != D3DDDI_GAMMARAMP_UNINITIALIZED) {
                (VOID)DispApplyGammaRamp(&path->GammaRamp, FALSE);
            }
            if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, 0u, &tset, &tsetIf)) && tsetIf != NULL) {
                if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
                    UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
                    UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
                    *Target0Hz = den ? (num / den) : 120u;
                    tsetIf->pfnReleaseModeInfo(tset, tmode);
                }
                vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
            }
        } else if (path->VidPnTargetId == 1u) {
            *HasTarget1 = TRUE;
            *Target1SrcId = (LONG)path->VidPnSourceId;
            if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(VidPn, 1u, &tset, &tsetIf)) && tsetIf != NULL) {
                if (NT_SUCCESS(tsetIf->pfnAcquirePinnedModeInfo(tset, &tmode)) && tmode != NULL) {
                    UINT aw = tmode->VideoSignalInfo.ActiveSize.cx;
                    UINT ah = tmode->VideoSignalInfo.ActiveSize.cy;
                    UINT tw = tmode->VideoSignalInfo.TotalSize.cx;
                    UINT th = tmode->VideoSignalInfo.TotalSize.cy;
                    UINT num = tmode->VideoSignalInfo.VSyncFreq.Numerator;
                    UINT den = tmode->VideoSignalInfo.VSyncFreq.Denominator;
                    UINT hz = den ? ((num + den / 2u) / den) : 60u;
                    if (aw > 0u && ah > 0u) {
                        A740_DP_TIMING modes[A740_DP_MAX_MODES];
                        ULONG mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
                        BOOLEAN matched = FALSE;
                        for (ULONG mi = 0u; mi < mCnt; mi++) {
                            if (modes[mi].h_active == aw && modes[mi].v_active == ah &&
                                modes[mi].refresh_hz == hz) {
                                *Target1Timing = modes[mi];
                                matched = TRUE;
                                break;
                            }
                        }
                        if (!matched &&
                            (aw != Target1Timing->h_active || ah != Target1Timing->v_active ||
                             hz != Target1Timing->refresh_hz)) {
                            UINT hblank = (tw > aw) ? (tw - aw) : 160u;
                            UINT vblank = (th > ah) ? (th - ah) : 45u;
                            UINT pclk = (UINT)(((ULONGLONG)(aw + hblank) *
                                                (ULONGLONG)(ah + vblank) *
                                                (ULONGLONG)(hz ? hz : 60u)) / 1000ULL);
                            if (pclk <= A740_DP_MAX_PIXEL_CLK_KHZ) {
                                Target1Timing->h_active = aw;
                                Target1Timing->h_blank = hblank;
                                Target1Timing->h_front_porch = hblank / 4u;
                                Target1Timing->h_sync_width = hblank / 4u;
                                Target1Timing->v_active = ah;
                                Target1Timing->v_blank = vblank;
                                Target1Timing->v_front_porch = (vblank > 8u) ? 4u : 1u;
                                Target1Timing->v_sync_width = (vblank > 8u) ? 5u : 2u;
                                Target1Timing->refresh_hz = hz ? hz : 60u;
                                Target1Timing->pixel_clk_khz = pclk;
                            }
                        }
                    }
                    tsetIf->pfnReleaseModeInfo(tset, tmode);
                }
                vidpnIf->pfnReleaseTargetModeSet(VidPn, tset);
            }
        }

        nextPath = NULL;
        NTSTATUS st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || !NT_SUCCESS(st)) {
            break;
        }
        path = nextPath;
    }
}


static VOID DispDsiResetCmdFifo(volatile UCHAR *Dsi)
{
    MmioW32(Dsi, DSI6G_TPG_CTRL, 0u);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 1u);
    KeStallExecutionProcessor(2u);
    MmioW32(Dsi, DSI6G_TPG_DMA_FIFO_RESET, 0u);
}

static VOID DispWaitActiveLine(ULONG MinLine, ULONG MaxLine)
{
    if (g_MdpVa == NULL || !g_IntfTimingValid) return;
    for (ULONG w = 0u; w < 3000u; w++) {
        ULONG line = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (line >= MinLine && line < MaxLine) break;
        KeStallExecutionProcessor(5u);
    }
}

/*
 * Send a batched HS-mode MIPI DCS packet sequence to Dual-DSI NT36532E via SM8550 DSI 6G v2.7.0
 * pure-MMIO TPG Command FIFO (matching Xiaomi SM8550 dsi_ctrl_hw_cmn_kickoff_fifo_command — zero SMMU/DMA).
 */
static BOOLEAN DispDsiSendBroadcastHsDcs(volatile UCHAR *Dsi0, volatile UCHAR *Dsi1,
                                         const ULONG *Pkt, ULONG DwordCount, ULONG SchedLine)
{
    volatile UCHAR *ctrls[2] = { Dsi1, Dsi0 }; /* slave first, master second */
    ULONG origInt0, origInt1, origTrig0, origTrig1;
    ULONG byteLen = DwordCount * 4u;
    BOOLEAN done = FALSE;

    origTrig0 = MmioR32(Dsi0, DSI6G_TRIG_CTRL);
    origTrig1 = MmioR32(Dsi1, DSI6G_TRIG_CTRL);
    origInt0  = MmioR32(Dsi0, DSI6G_INT_CTRL);
    origInt1  = MmioR32(Dsi1, DSI6G_INT_CTRL);

    /* Ensure SW DMA trigger (DMA_TRIGGER = 4) and clear stale CMD_DMA_DONE (bit 0) */
    MmioW32(Dsi0, DSI6G_TRIG_CTRL, (origTrig0 & ~7u) | 4u);
    MmioW32(Dsi1, DSI6G_TRIG_CTRL, (origTrig1 & ~7u) | 4u);
    MmioW32(Dsi0, DSI6G_INT_CTRL, (origInt0 & ~0x01110101u) | 1u);
    MmioW32(Dsi1, DSI6G_INT_CTRL, (origInt1 & ~0x01110101u) | 1u);

    /* Schedule HS DCS burst cleanly on VFP line 1 (vsw+vbp+vact+1 = 2173), matching SM8550 dsi_ctrl_hw_22_schedule_dma_cmd */
    for (ULONG c = 0u; c < 2u; c++) {
        volatile UCHAR *d = ctrls[c];
        BOOLEAN isMaster = (d == Dsi0);
        DispDsiResetCmdFifo(d);
        MmioW32(d, DSI6G_DMA_SCHEDULE_CTRL2, 0u);
        MmioW32(d, DSI6G_DMA_SCHEDULE_CTRL, (1u << 28) | (SchedLine & 0xFFFFu));
        /* CMD_DMA_TPG_EN (bit1) | TPG_DMA_FIFO_MODE (bit2) | CMD_DMA_PATTERN_SEL=3 (bits 17:16) */
        MmioW32(d, DSI6G_TPG_CTRL, (1u << 1) | (1u << 2) | (3u << 16));
        for (ULONG k = 0u; k < DwordCount; k++) {
            MmioW32(d, DSI6G_TPG_CMD_DMA_INIT_VAL, Pkt[k]);
        }
        if ((DwordCount & 1u) != 0u) {
            MmioW32(d, DSI6G_TPG_CMD_DMA_INIT_VAL, 0u);
        }
        ULONG dma = MmioR32(d, DSI6G_CMD_DMA_CTRL);
        dma |= (1u << 31);  /* BROADCAST_EN */
        if (isMaster) dma |= (1u << 30); else dma &= ~(1u << 30); /* IS_MASTER */
        dma &= ~(1u << 29); /* WC_SEL = 0 */
        dma |= (1u << 28);  /* EMBEDDED_MODE */
        dma &= ~(1u << 26); /* LOW_POWER = 0 -> HS mode */
        dma &= ~(1u << 24); /* PACKET_TYPE = 0 */
        MmioW32(d, DSI6G_CMD_DMA_CTRL, dma);
        MmioW32(d, DSI6G_DMA_CMD_LENGTH, byteLen);
    }

    /* Dual-DSI broadcast trigger order (Xiaomi SM8550 dsi_display_broadcast_cmd): slave (DSI1) first, then master (DSI0) */
    MmioW32(Dsi1, DSI6G_CMD_DMA_SW_TRIGGER, 1u);
    MmioW32(Dsi0, DSI6G_CMD_DMA_SW_TRIGGER, 1u);

    for (ULONG poll = 0u; poll < 5000u; poll++) {
        ULONG ic0 = MmioR32(Dsi0, DSI6G_INT_CTRL);
        ULONG ic1 = MmioR32(Dsi1, DSI6G_INT_CTRL);
        ULONG st0 = MmioR32(Dsi0, DSI6G_STATUS);
        ULONG st1 = MmioR32(Dsi1, DSI6G_STATUS);
        if ((ic0 & 1u) != 0u && (ic1 & 1u) != 0u && (st0 & 2u) == 0u && (st1 & 2u) == 0u) {
            done = TRUE;
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    LogPrint("disp: DSI_DCS done=%u len=%u sched=%u line=%u st=(0x%x,0x%x) int=(0x%x,0x%x) tpgFifo=(0x%x,0x%x)\n",
             done ? 1u : 0u, byteLen, SchedLine,
             MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG),
             MmioR32(Dsi0, DSI6G_STATUS), MmioR32(Dsi1, DSI6G_STATUS),
             MmioR32(Dsi0, DSI6G_INT_CTRL), MmioR32(Dsi1, DSI6G_INT_CTRL),
             MmioR32(Dsi0, DSI6G_TPG_DMA_FIFO_STATUS), MmioR32(Dsi1, DSI6G_TPG_DMA_FIFO_STATUS));

    MmioW32(Dsi0, DSI6G_DMA_SCHEDULE_CTRL, 0u);
    MmioW32(Dsi1, DSI6G_DMA_SCHEDULE_CTRL, 0u);
    MmioW32(Dsi0, DSI6G_INT_CTRL, (origInt0 & ~0x01110101u) | 1u);
    MmioW32(Dsi1, DSI6G_INT_CTRL, (origInt1 & ~0x01110101u) | 1u);
    DispDsiResetCmdFifo(Dsi0);
    DispDsiResetCmdFifo(Dsi1);
    return done;
}

/*
 * Seamless hardware 60Hz / 120Hz / 144Hz DFPS switching for Xiaomi Pad 6S Pro (N81A_PANEL_PA, NT36532E Dual-DSI 3:1 DSC).
 * Exact sequence matching Xiaomi SM8550 sde_encoder.c (N81A_PANEL_PA) + dtbo.img (identical ~198.4 MHz PLL):
 *   1. Wait for ACTIVE scanout region (line 150..1500) so double-buffered timing + VFP DCS land on the SAME VSync edge.
 *   2. When leaving 60 Hz for 144 Hz, send PEN_CLEAR (FF 10, FB 01, B2 80) and wait one frame, matching N81A_PANEL_PA.
 *   3. Program DSI0/DSI1 double-buffered timing (TIMING_DB_MODE=1, VID_TOTAL, TIMING_FLUSH=1)
 *      + DPU9 INTF1/INTF2 timing + two-level CTL flush (CTL_INTF_FLUSH + CTL_FLUSH bit 31).
 *   4. Immediately schedule HS-mode MIPI DCS timing-switch command on VFP line 1 (line 2173) via Dual-DSI broadcast.
 *   - 144 Hz: HFP=71  -> htotal=627, vtotal=2198 (VFP=26),   HS DCS: FF 10, B2 00, B3 00
 *   - 120 Hz: HFP=196 -> htotal=752, vtotal=2198 (VFP=26),   HS DCS: FF 10, B2 91, B3 40
 *   -  60 Hz: HFP=196 -> htotal=752, vtotal=4396 (VFP=2224), HS DCS: FF 10, B2 91, B3 40
 */
static BOOLEAN DispHwSetRefreshHz(UINT Hz)
{
    /* Official Xiaomi sheng dtbo.img qcom,mdss-dsi-timing-switch-video-command (dsi_hs_mode):
     * MSM embedded packet format: [WC_LSB, WC_MSB, DT=0x39, flags(0x40=LONG, 0xC0=LAST|LONG)], [cmd, val, 0xFF, 0xFF] */
    static const ULONG kCmd144[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF00B2u,
        0xC0390002u, 0xFFFF00B3u
    };
    static const ULONG kCmd120[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF91B2u,
        0xC0390002u, 0xFFFF40B3u
    };
    static const ULONG kCmdPenClear[6] = {
        0x40390002u, 0xFFFF10FFu,
        0x40390002u, 0xFFFF01FBu,
        0xC0390002u, 0xFFFF80B2u
    };
    static const ULONG kIntfOff[2] = { DPU_INTF1_OFFSET, DPU_INTF2_OFFSET };
    ULONG newHtotal = (Hz == 144u) ? 627u : 752u;
    ULONG newVtotal = (Hz == 60u) ? 4396u : 2198u;
    ULONG activeCnt = 0u;
    PHYSICAL_ADDRESS dpa0, dpa1;
    volatile UCHAR *dsi0 = NULL, *dsi1 = NULL;
    BOOLEAN ok = FALSE;

    if (g_MdpVa == NULL || g_DispCcVa == NULL || !IsG116GateOpen(g_DispCcVa, FALSE) ||
        (Hz != 60u && Hz != 120u && Hz != 144u)) {
        return FALSE;
    }

    dpa0.QuadPart = (LONGLONG)PA_DSI0_BASE;
    dpa1.QuadPart = (LONGLONG)PA_DSI1_BASE;
    dsi0 = (volatile UCHAR *)MmMapIoSpaceEx(dpa0, SZ_DSI_CTRL, PAGE_READWRITE | PAGE_NOCACHE);
    dsi1 = (volatile UCHAR *)MmMapIoSpaceEx(dpa1, SZ_DSI_CTRL, PAGE_READWRITE | PAGE_NOCACHE);

    /* Safety pre-check: refuse 144 Hz if DSI CMD engine is busy so we never desync DDIC vs DPU */
    if (Hz == 144u && (dsi0 == NULL || dsi1 == NULL ||
                       (MmioR32(dsi0, DSI6G_STATUS) & 3u) != 0u ||
                       (MmioR32(dsi1, DSI6G_STATUS) & 3u) != 0u)) {
        LogPrint("disp: ABORT 144Hz: DSI CMD engine busy st=(0x%x,0x%x)\n",
                 dsi0 ? MmioR32(dsi0, DSI6G_STATUS) : 0xDEADu,
                 dsi1 ? MmioR32(dsi1, DSI6G_STATUS) : 0xDEADu);
        if (dsi0 != NULL) MmUnmapIoSpace((PVOID)dsi0, SZ_DSI_CTRL);
        if (dsi1 != NULL) MmUnmapIoSpace((PVOID)dsi1, SZ_DSI_CTRL);
        return FALSE;
    }

    /* Step 1: Wait for ACTIVE scanout window (Xiaomi sde_encoder_vid_wait_for_active) */
    DispWaitActiveLine(150u, 1500u);

    /* Xiaomi N81A_PANEL_PA guard: send PEN_CLEAR before leaving 60 Hz for non-120 Hz (e.g. 60 -> 144 Hz) */
    if (g_HwPanelHz == 60u && Hz == 144u && dsi0 != NULL && dsi1 != NULL) {
        (void)DispDsiSendBroadcastHsDcs(dsi0, dsi1, kCmdPenClear, 6u, 2173u);
        DispWaitActiveLine(150u, 1500u);
    }

    /* Step 2: Arm double-buffered DSI0/DSI1 + DPU9 INTF1/INTF2 timing update for the upcoming VSync */
    if (dsi0 != NULL && dsi1 != NULL) {
        ULONG vidTotal = ((newVtotal - 1u) << 16) | (newHtotal - 1u);
        MmioW32(dsi0, DSI6G_TIMING_DB_MODE, 1u);
        MmioW32(dsi0, DSI6G_VID_TOTAL, vidTotal);
        MmioW32(dsi0, DSI6G_TIMING_FLUSH, 1u);

        MmioW32(dsi1, DSI6G_TIMING_DB_MODE, 1u);
        MmioW32(dsi1, DSI6G_VID_TOTAL, vidTotal);
        MmioW32(dsi1, DSI6G_TIMING_FLUSH, 1u);
    }

    for (ULONG i = 0u; i < 2u; i++) {
        ULONG base = kIntfOff[i];
        ULONG en = MmioR32(g_MdpVa, base + DPU_INTF_TIMING_EN);
        if ((en & 1u) == 0u) continue;
        ULONG hline = MmioR32(g_MdpVa, base + DPU_INTF_HSYNC_CTL);
        ULONG htotal = (hline >> 16) & 0xFFFFu;
        ULONG vper = MmioR32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0);
        if (htotal < 500u || htotal > 8000u) continue;
        ULONG curVtotal = vper / htotal;
        if ((curVtotal >= 2100u && curVtotal <= 2300u) || (curVtotal >= 4250u && curVtotal <= 4550u)) {
            ULONG hpw = hline & 0xFFFFu;
            MmioW32(g_MdpVa, base + DPU_INTF_HSYNC_CTL, (newHtotal << 16) | hpw);
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PERIOD_F0, newVtotal * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_VSYNC_PULSE_W_F0, 2u * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_DISPLAY_V_START_F0, 140u * newHtotal);
            MmioW32(g_MdpVa, base + DPU_INTF_DISPLAY_V_END_F0, (2172u * newHtotal) - 1u);
            MmioW32(g_MdpVa, base + DPU_INTF_PROG_FETCH_START, (2173u * newHtotal) + 1u);
            activeCnt++;
        }
    }

    if (activeCnt > 0u) {
        ULONG intfAct = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE);
        if (intfAct == 0u) intfAct = (1u << 1) | (1u << 2);
        g_IntfVtotal = newVtotal;
        /* SM8550 DPU 9.0 two-level CTL flush: CTL_INTF_FLUSH (0x110) then CTL_FLUSH bit 31 */
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_FLUSH, intfAct);
        MmioW32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH, (1u << 31));
        ok = TRUE;
    }

    /* Step 3: Immediately send HS-mode MIPI DCS timing-switch command scheduled on VFP line 1 (2173)
     * so NT36532E DDIC latches B2/B3 on the EXACT same VSync edge as DPU9 + DSI0/DSI1. */
    if (dsi0 != NULL && dsi1 != NULL) {
        const ULONG *pkt = (Hz == 144u) ? kCmd144 : kCmd120;
        (void)DispDsiSendBroadcastHsDcs(dsi0, dsi1, pkt, 6u, 2173u);
        /* Wait for Frame 1 VSync wrap (line < 150) so double-buffered DSI timing latches before clearing DB_MODE */
        DispWaitActiveLine(1u, 150u);
        MmioW32(dsi0, DSI6G_TIMING_DB_MODE, 0u);
        MmioW32(dsi1, DSI6G_TIMING_DB_MODE, 0u);
        /* Wait one full settled frame at the new timing so NT36532E DDIC TCON/gate driver finishes
         * locking onto the new HFP/VFP cleanly before resuming live flips. */
        DispWaitActiveLine(500u, 1500u);
        DispWaitActiveLine(1u, 150u);
    }

    if (ok) {
        ULONG rdHtot = (MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_HSYNC_CTL) >> 16) & 0xFFFFu;
        ULONG rdDsiTot = (dsi0 != NULL) ? MmioR32(dsi0, DSI6G_VID_TOTAL) : 0u;
        ULONG fifo0 = (dsi0 != NULL) ? MmioR32(dsi0, DSI6G_FIFO_STATUS) : 0u;
        ULONG fifo1 = (dsi1 != NULL) ? MmioR32(dsi1, DSI6G_FIFO_STATUS) : 0u;
        LogPrint("disp: HW DFPS switch -> %u Hz (htotal=%u vtotal=%u dsiTot=0x%x fifo=0x%x/0x%x intf=%u ctl=0x%x)\n",
                 Hz, rdHtot, newVtotal, rdDsiTot, fifo0, fifo1, activeCnt, g_ActiveCtlOff);
    }

    if (dsi0 != NULL) MmUnmapIoSpace((PVOID)dsi0, SZ_DSI_CTRL);
    if (dsi1 != NULL) MmUnmapIoSpace((PVOID)dsi1, SZ_DSI_CTRL);
    return ok;
}

NTSTATUS DispCommitVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_COMMITVIDPN *A)
{
    BOOLEAN hasTgt0 = FALSE, hasTgt1 = FALSE;
    LONG tgt0Src = -1, tgt1Src = -1;
    UINT hz = 120u;
    UINT tgt0Rot = A740_ROT_UNINITIALIZED;
    UINT srcW[2] = { 0u, 0u };
    UINT srcH[2] = { 0u, 0u };
    A740_DP_TIMING dpTiming;
    RtlZeroMemory(&dpTiming, sizeof(dpTiming));

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    DispInspectVidPnTopology(Dxgk, A->hFunctionalVidPn,
                             &hasTgt0, &tgt0Src, &hz, &tgt0Rot,
                             &hasTgt1, &tgt1Src, &dpTiming,
                             srcW, srcH);
    if (hasTgt0 && a740_rot_is_pinned(tgt0Rot)) {
        LONG prevRot = InterlockedExchange(&g_ActiveRotation, (LONG)tgt0Rot);
        if ((UINT)prevRot != tgt0Rot) {
            LogPrint("disp: CommitVidPn rotation %ld -> %u\n", prevRot, tgt0Rot);
        }
    }
    /* Update live topology mapping (supports PC-only, Second-only, Extend, and Clone!) */
    InterlockedExchange(&g_PostCommitDiag, 10);
    LONG prevTgt0Src = InterlockedExchange(&g_Tgt0SrcId, hasTgt0 ? tgt0Src : -1);
    LONG prevTgt1Src = InterlockedExchange(&g_Tgt1SrcId, hasTgt1 ? tgt1Src : -1);
    if (prevTgt0Src != (hasTgt0 ? tgt0Src : -1) || prevTgt1Src != (hasTgt1 ? tgt1Src : -1)) {
        KIRQL vsIrql;
        KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
        DispVsyncRecomputeLocked(TRUE);
        KeReleaseSpinLock(&g_VsyncLock, vsIrql);
    }
    if (srcW[0] > 0u && srcH[0] > 0u) {
        InterlockedExchange(&g_SrcWidth[0], (LONG)srcW[0]);
        InterlockedExchange(&g_SrcHeight[0], (LONG)srcH[0]);
    }
    if (srcW[1] > 0u && srcH[1] > 0u) {
        InterlockedExchange(&g_SrcWidth[1], (LONG)srcW[1]);
        InterlockedExchange(&g_SrcHeight[1], (LONG)srcH[1]);
    }

    LogPrint("disp: CommitVidPn src=%u prim=%p pwr=(%u,%u) tgt0=%u(src=%ld hz=%u rot=%u) tgt1=%u(src=%ld %ux%u@%u) src0=%ux%u src1=%ux%u\n",
             A->AffectedVidPnSourceId, A->hPrimaryAllocation,
             A->Flags.PathPowerTransition, A->Flags.PathPoweredOff,
             hasTgt0 ? 1u : 0u, tgt0Src, hz, tgt0Rot,
             hasTgt1 ? 1u : 0u, tgt1Src, dpTiming.h_active, dpTiming.v_active, dpTiming.refresh_hz,
             srcW[0], srcH[0], srcW[1], srcH[1]);

    if (hasTgt0 && (hz == 60u || hz == 120u || hz == 144u)) {
        LONG prev = InterlockedExchange(&g_TargetHz, (LONG)hz);
        if (g_HwPanelHz != hz) {
            /* Snapshot live desktop into g_FbVa ONLY on actual DFPS refresh-rate switches
             * so 120<->144Hz mode switches stay zero-flash without stalling ESC/fullscreen vis=0! */
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                if (g_LastDirectPa != 0ULL) {
                    A740_ALLOCATION *al = (A740_ALLOCATION *)InterlockedCompareExchangePointer((PVOID volatile *)&g_FlipAlloc, NULL, NULL);
                    if (al != NULL && InterlockedCompareExchange(&g_FreezeInFb, 0, 0) == 0) {
                        if (al->Bo != NULL && al->Bo->LastFence != 0u) {
                            (void)HwWaitFenceEx(al->Bo->LastFence, 50u, FALSE);
                        }
                        if (!DispIsSampledBlack(al)) {
                            PUCHAR src = AllocPixels(al);
                            ULONG srcPitch = al->Desc.pitch ? al->Desc.pitch : g_PostInfo.Pitch;
                            if (src != NULL && srcPitch >= 4u) {
                                ULONG copyW = g_PostInfo.Width;
                                ULONG copyH = g_PostInfo.Height;
                                ULONG pitchW = srcPitch / 4u;
                                ULONG sizeH = (ULONG)(al->Size / srcPitch);
                                if (al->Desc.width != 0 && al->Desc.width < copyW) copyW = al->Desc.width;
                                if (al->Desc.height != 0 && al->Desc.height < copyH) copyH = al->Desc.height;
                                if (pitchW < copyW) copyW = pitchW;
                                if (sizeH < copyH) copyH = sizeH;
                                BOOLEAN isRgba = (al->Desc.format == 32u);
                                SIZE_T rowBytes = (SIZE_T)copyW * 4u;
                                for (ULONG row = 0; row < copyH; row++) {
                                    const UCHAR *srcRow = src + (SIZE_T)row * srcPitch;
                                    PUCHAR fbRow = (PUCHAR)g_FbVa + (SIZE_T)row * g_PostInfo.Pitch;
                                    if (isRgba) {
                                        const ULONG *s32 = (const ULONG *)srcRow;
                                        PULONG d32 = (PULONG)fbRow;
                                        for (ULONG x = 0; x < copyW; x++) {
                                            ULONG px = s32[x];
                                            d32[x] = (px & 0xFF00FF00u) | ((px & 0x00FF0000u) >> 16) | ((px & 0x000000FFu) << 16);
                                        }
                                    } else {
                                        RtlCopyMemory(fbRow, srcRow, rowBytes);
                                    }
                                }
                            }
                        }
                    }
                    DispRevertToSplashFb();
                    InterlockedExchange(&g_FreezeInFb, 1);
                }
                g_ShadowDirty = TRUE;
                KeReleaseMutex(&g_ScanLock, FALSE);
            }
            if (DispHwSetRefreshHz(hz)) {
                g_HwPanelHz = hz;
            }
            {
                LARGE_INTEGER qFreq = {0};
                LARGE_INTEGER qNow = KeQueryPerformanceCounter(&qFreq);
                if (qFreq.QuadPart > 0) {
                    InterlockedExchange64(&g_ModeSwitchUntilQpc, qNow.QuadPart + (qFreq.QuadPart / 2LL)); /* 500 ms */
                }
                InterlockedExchange(&g_DfpsHoldLogCnt, 0);
            }
        }
        if (prev != (LONG)hz && InterlockedCompareExchange(&g_VsyncEnabled, 0, 0) != 0) {
            KIRQL vsIrql;
            KeAcquireSpinLock(&g_VsyncLock, &vsIrql);
            DispVsyncRecomputeLocked(TRUE);
            KeReleaseSpinLock(&g_VsyncLock, vsIrql);
        }
    }
    /* Route committed primary allocation independently to Target 0 and/or Target 1 */
    {
        BOOLEAN matchTgt0 = (hasTgt0 && ((LONG)A->AffectedVidPnSourceId == tgt0Src ||
                             (A->AffectedVidPnSourceId == D3DDDI_ID_ALL && A->hPrimaryAllocation != NULL)));
        BOOLEAN matchTgt1 = (hasTgt1 && ((LONG)A->AffectedVidPnSourceId == tgt1Src ||
                             (A->AffectedVidPnSourceId == D3DDDI_ID_ALL && A->hPrimaryAllocation != NULL)));
        BOOLEAN kick = FALSE;
        if (matchTgt0 || matchTgt1) {
            KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
            if (matchTgt0) {
                /* Reset stale MPO state across mode/topology switches so Target 0 & Target 1
                 * start on identical VSync notification semantics (especially in Clone mode). */
                InterlockedExchange(&g_MpoActive, 0);
                InterlockedExchange(&g_MpoFlushPendingSeq, 0);
                InterlockedExchange64(&g_MpoPendingPresentId, 0);
                InterlockedExchange64(&g_MpoCommittedPresentId, 0);
                InterlockedExchange64(&g_MpoLatchedPresentId, 0);
                if (g_ScanCount > 0u && InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0) {
                    /* Keep frozen live desktop in g_FbVa across DFPS switch until first live flip */
                    g_FlipAlloc = NULL;
                    g_ShadowDirty = TRUE;
                } else {
                    g_FlipAlloc = (A740_ALLOCATION *)A->hPrimaryAllocation;
                    g_ShadowDirty = TRUE;
                    if (A->hPrimaryAllocation != NULL) {
                        kick = TRUE;
                    }
                }
            }
            if (matchTgt1) {
                /* Mirror matchTgt0: reset stale DP MPO / latch state across mode or topology
                 * switches (even when g_DpActive stays 1 and DispDpPipelineEnable is skipped). */
                InterlockedExchange(&g_DpMpoActive, 0);
                InterlockedExchange(&g_DpMpoFlushPendingSeq, 0);
                InterlockedExchange(&g_DpMpoPendingTicks, 0);
                InterlockedExchange64(&g_DpMpoPendingPresentId, 0);
                InterlockedExchange64(&g_DpMpoCommittedPresentId, 0);
                InterlockedExchange64(&g_DpMpoLatchedPresentId, 0);
                InterlockedExchangePointer((PVOID volatile *)&g_DpActiveScanBo, NULL);
                InterlockedExchangePointer((PVOID volatile *)&g_DpPendingScanBo, NULL);
                g_DpCommittedAddr.QuadPart = 0;
                g_DpLatchedAddr.QuadPart = 0;
                g_DpFlipAlloc = (A740_ALLOCATION *)A->hPrimaryAllocation;
                if (A->hPrimaryAllocation != NULL) {
                    InterlockedExchange(&g_DpVisible, 1);
                    InterlockedExchange(&g_DpScanPending, 1);
                    kick = TRUE;
                }
            }
            KeReleaseMutex(&g_ScanLock, FALSE);
        }
        if (kick) {
            DispKickScanout();
        }
    }

    /* Target 0 (Internal Dual-DSI Panel): blank framebuffer & power off KTZ8866 backlight when
     * removed from active topology (e.g. "Second screen only") or powered off; restore when back! */
    if (!hasTgt0 || A->Flags.PathPoweredOff) {
        if (prevTgt0Src >= 0 || InterlockedCompareExchange(&g_AppliedDbv, 0, 0) != 0) {
            InterlockedExchange(&g_DisplayBlank, 1);
            InterlockedExchange(&g_TargetDbv, 0);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (g_ScanLockInit && g_FbVa != NULL && g_FbBytes > 0u) {
                    KeWaitForSingleObject(&g_ScanLock, Executive, KernelMode, FALSE, NULL);
                    g_FlipAlloc = NULL;
                    DispRevertToSplashFb();
                    RtlZeroMemory(g_FbVa, g_FbBytes);
                    g_ShadowDirty = TRUE;
                    KeReleaseMutex(&g_ScanLock, FALSE);
                }
                if (DispHwSetDbv(0u)) {
                    InterlockedExchange(&g_AppliedDbv, 0);
                }
                LogPrint("disp: CommitVidPn Target 0 OFF (hasTgt0=%u pwrOff=%u) -> FB blanked & backlight=0\n",
                         hasTgt0 ? 1u : 0u, A->Flags.PathPoweredOff);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
        }
        /* Second-screen-only active-stylus guard: NT36532E in-cell TDDI disables active-pen LHB
         * uplink scanning in 144 Hz timing (B2=00, B3=00). While the internal backlight is off,
         * drop Target 0 timing to 120 Hz (B2=91, B3=40) so Pen Tablet mode always works even if
         * the internal panel was at 144 Hz or 60 Hz; returning to the internal display restores
         * the user's chosen refresh rate cleanly in CommitVidPn (g_HwPanelHz != hz). */
        if (!hasTgt0 && hasTgt1 && !A->Flags.PathPoweredOff &&
            KeGetCurrentIrql() == PASSIVE_LEVEL && g_HwPanelHz != 120u) {
            if (DispHwSetRefreshHz(120u)) {
                g_HwPanelHz = 120u;
                InterlockedExchange(&g_TargetHz, 120);
                LogPrint("disp: Second-screen-only -> lowered internal NT36532E TDDI to 120Hz for active pen\n");
            }
        }
    } else {
        InterlockedExchange(&g_DisplayBlank, 0);
        if (prevTgt0Src < 0 || InterlockedCompareExchange(&g_AppliedDbv, 0, 0) == 0) {
            LONG pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            USHORT dbv = g_PctToDbv[pct];
            InterlockedExchange(&g_TargetDbv, (LONG)dbv);
            g_ShadowDirty = TRUE;
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                if (DispHwSetDbv(dbv)) {
                    InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
                }
                LogPrint("disp: CommitVidPn Target 0 ON -> restored backlight pct=%ld dbv=0x%03x\n", pct, dbv);
            } else if (g_BrightThread != NULL) {
                KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
            }
            DispKickScanout();
        }
    }

    /* Target 1 (External DisplayPort): start/reconfigure or tear down DPU9 INTF_0 + DP video */
    if (hasTgt1 && !A->Flags.PathPoweredOff) {
        if (DpIsConnected()) {
            BOOLEAN needEnable = (InterlockedCompareExchange(&g_DpActive, 0, 0) == 0) ||
                                 (g_DpCommitTiming.h_active != dpTiming.h_active) ||
                                 (g_DpCommitTiming.v_active != dpTiming.v_active) ||
                                 (g_DpCommitTiming.pixel_clk_khz != dpTiming.pixel_clk_khz);
            if (needEnable) {
                if (DispDpPipelineEnable(&dpTiming)) {
                    InterlockedExchange(&g_DpScanPending, 1);
                    DispKickScanout();
                }
            }
        } else if (dpTiming.h_active > 0u && dpTiming.v_active > 0u && dpTiming.pixel_clk_khz > 0u) {
            g_DpCommitTiming = dpTiming;
        }
    } else if (!hasTgt1 || A->Flags.PathPoweredOff) {
        if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0) {
            DispDpQuiescePipelineBeforeClockGate();
            DpStopVideoStream();
        }
    }

    DispPublishPanelState(FALSE);
    return STATUS_SUCCESS;
}

static VOID FillVideoSignal(D3DKMDT_VIDEO_SIGNAL_INFO *V, UINT Hz)
{
    UINT w = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT h = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT hTotal = w + 120u;
    UINT vTotal = h + 60u;

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_OTHER;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = Hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = vTotal * Hz;
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)hTotal * (SIZE_T)vTotal * (SIZE_T)Hz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static VOID FillVideoSignalFromDpTiming(D3DKMDT_VIDEO_SIGNAL_INFO *V, const A740_DP_TIMING *T)
{
    UINT w = (T != NULL && T->h_active > 0u) ? T->h_active : 1920u;
    UINT h = (T != NULL && T->v_active > 0u) ? T->v_active : 1080u;
    UINT hTotal = (T != NULL && T->h_active > 0u) ? (T->h_active + T->h_blank) : 2200u;
    UINT vTotal = (T != NULL && T->v_active > 0u) ? (T->v_active + T->v_blank) : 1125u;
    UINT hz = (T != NULL && T->refresh_hz > 0u) ? T->refresh_hz : 60u;
    ULONGLONG pclkHz = (T != NULL && T->pixel_clk_khz > 0u)
                     ? ((ULONGLONG)T->pixel_clk_khz * 1000ULL)
                     : ((ULONGLONG)hTotal * (ULONGLONG)vTotal * (ULONGLONG)hz);

    RtlZeroMemory(V, sizeof(*V));
    V->VideoStandard = D3DKMDT_VSS_VESA_DMT;
    V->TotalSize.cx = hTotal;
    V->TotalSize.cy = vTotal;
    V->ActiveSize.cx = w;
    V->ActiveSize.cy = h;
    V->VSyncFreq.Numerator = hz;
    V->VSyncFreq.Denominator = 1;
    V->HSyncFreq.Numerator = (hTotal > 0u) ? (UINT)(pclkHz / hTotal) : (vTotal * hz);
    V->HSyncFreq.Denominator = 1;
    V->PixelRate = (SIZE_T)pclkHz;
    V->ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
}

static NTSTATUS AddSourceModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                               UINT TargetMask,
                               D3DKMDT_VIDPN_PRESENT_PATH_ROTATION PathRot,
                               UINT FilterW, UINT FilterH)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
    NTSTATUS st;
    static const D3DDDIFORMAT kFmts[3] = {
        D3DDDIFMT_A8R8G8B8,
        D3DDDIFMT_X8R8G8B8,
        D3DDDIFMT_A8B8G8R8
    };
    static const struct { UINT w; UINT h; } kScaledInternal[] = {
        { 1920u, 1280u },
        { 1920u, 1080u },
        { 1600u,  900u },
        { 1440u,  960u },
        { 1280u,  720u },
        { 1024u,  768u },
        {  800u,  600u },
    };
    UINT modeW[32], modeH[32], modeStride[32];
    ULONG modeCount = 0u;
    UINT panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT panelStride = g_PostInfo.Pitch ? g_PostInfo.Pitch : SHENG_FB_PITCH;
    A740_DP_TIMING dpModes[A740_DP_MAX_MODES];
    A740_DP_TIMING dpT;
    ULONG dpModeCnt = 0u;
    UINT maxDpW = 0u, maxDpH = 0u;

    st = VidPnIf->pfnAcquireSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);

    RtlZeroMemory(dpModes, sizeof(dpModes));
    RtlZeroMemory(&dpT, sizeof(dpT));

    /* Helper macro to append deduplicated (w, h, stride) source mode */
#define APPEND_SRC_MODE(_w, _h, _st) do { \
        BOOLEAN _dup = FALSE; \
        for (ULONG _k = 0u; _k < modeCount; _k++) { \
            if (modeW[_k] == (_w) && modeH[_k] == (_h)) { _dup = TRUE; break; } \
        } \
        if (!_dup && modeCount < 32u && (_w) > 0u && (_h) > 0u) { \
            modeW[modeCount] = (_w); \
            modeH[modeCount] = (_h); \
            modeStride[modeCount] = (_st); \
            modeCount++; \
        } \
    } while (0)

    if (TargetMask == (1u << 1) && FilterW > 0u && FilterH > 0u) {
        /* Dedicated DP/HDMI with Identity-only scaling and a pinned Target 1 mode:
         * expose the exact cofunctional source resolution first. */
        APPEND_SRC_MODE(FilterW, FilterH, FilterW * 4u);
    } else {
        if ((TargetMask & 1u) != 0u) {
            ULONG orientMask = a740_rot_source_mode_mask((uint32_t)PathRot);
            if ((orientMask & A740_SRC_MODE_LANDSCAPE) != 0u) {
                APPEND_SRC_MODE(panelW, panelH, panelStride);
                if (a740_rot_normalize((uint32_t)PathRot) == A740_ROT_IDENTITY) {
                    for (ULONG si = 0u; si < (ULONG)(sizeof(kScaledInternal) / sizeof(kScaledInternal[0])); si++) {
                        UINT sw = kScaledInternal[si].w;
                        UINT sh = kScaledInternal[si].h;
                        if (sw < panelW && sh <= panelH) {
                            APPEND_SRC_MODE(sw, sh, sw * 4u);
                        }
                    }
                }
            }
            if ((orientMask & A740_SRC_MODE_PORTRAIT) != 0u) {
                APPEND_SRC_MODE(panelH, panelW, panelH * 4u);
            }
        }
        if ((TargetMask & 2u) != 0u) {
            dpModeCnt = DpGetSupportedTimings(dpModes, A740_DP_MAX_MODES);
            for (ULONG di = 0u; di < dpModeCnt; di++) {
                UINT w = dpModes[di].h_active;
                UINT h = dpModes[di].v_active;
                if (w > 0u && h > 0u) {
                    if (w > maxDpW) maxDpW = w;
                    if (h > maxDpH) maxDpH = h;
                    APPEND_SRC_MODE(w, h, w * 4u);
                }
            }
            if (dpModeCnt == 0u) {
                UINT dpW = 1920u, dpH = 1080u;
                if (DpGetPreferredTiming(&dpT) && dpT.h_active > 0u && dpT.v_active > 0u) {
                    dpW = dpT.h_active;
                    dpH = dpT.v_active;
                }
                maxDpW = dpW;
                maxDpH = dpH;
                APPEND_SRC_MODE(dpW, dpH, dpW * 4u);
            }
        }
        if (modeCount == 0u) {
            APPEND_SRC_MODE(panelW, panelH, panelStride);
        }
        /* Common standard modes for Clone / scaled selection across mismatched aspect ratios */
        if ((TargetMask & 2u) != 0u) {
            if (maxDpW >= 2560u && maxDpH >= 1440u) {
                APPEND_SRC_MODE(2560u, 1440u, 2560u * 4u);
            }
            APPEND_SRC_MODE(1920u, 1080u, 1920u * 4u);
        }
    }
#undef APPEND_SRC_MODE

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    for (ULONG mIdx = 0u; mIdx < modeCount; mIdx++) {
        for (ULONG i = 0u; i < 3u; i++) {
            D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            m->Type = D3DKMDT_RMT_GRAPHICS;
            m->Format.Graphics.PrimSurfSize.cx = modeW[mIdx];
            m->Format.Graphics.PrimSurfSize.cy = modeH[mIdx];
            m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
            m->Format.Graphics.Stride = modeStride[mIdx];
            m->Format.Graphics.PixelFormat = kFmts[i];
            m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
            m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
                return st;
            }
        }
    }
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS AddTargetModes(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                               D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                               UINT FilterW, UINT FilterH)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
    NTSTATUS st;
    static const UINT kHz[3] = { 120u, 144u, 60u };
    ULONG i;

    st = VidPnIf->pfnAcquireTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    st = setIf->pfnAcquirePinnedModeInfo(hSet, &pinned);
    if (NT_SUCCESS(st) && pinned != NULL) {
        setIf->pfnReleaseModeInfo(hSet, pinned);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return STATUS_SUCCESS;
    }
    VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    if (TgtId == 1u) {
        A740_DP_TIMING modes[A740_DP_MAX_MODES];
        ULONG mCnt;
        BOOLEAN useFilter = FALSE;
        ULONG added = 0u;
        RtlZeroMemory(modes, sizeof(modes));
        mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
        if (mCnt == 0u) {
            DpGetPreferredTiming(&modes[0]);
            mCnt = 1u;
        }
        if (FilterW > 0u && FilterH > 0u) {
            for (i = 0u; i < mCnt; i++) {
                if (modes[i].h_active == FilterW && modes[i].v_active == FilterH) {
                    useFilter = TRUE;
                    break;
                }
            }
        }
        for (i = 0u; i < mCnt; i++) {
            D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
            if (useFilter && (modes[i].h_active != FilterW || modes[i].v_active != FilterH)) {
                continue;
            }
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignalFromDpTiming(&m->VideoSignalInfo, &modes[i]);
            m->Preference = (added == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return st;
            }
            added++;
        }
    } else {
        for (i = 0; i < 3; i++) {
            D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
            st = setIf->pfnCreateNewModeInfo(hSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
            m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = setIf->pfnAddMode(hSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                setIf->pfnReleaseModeInfo(hSet, m);
                VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
                return st;
            }
        }
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispEnumCofuncModality(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    UINT srcTgtMask[2] = { 0u, 0u };
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    st = Dxgk->DxgkCbQueryVidPnInterface(A->hConstrainingVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hConstrainingVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }

    /* Pass 1: collect target bitmask, pinned source/target sizes, & Target 0 rotation so
     * Clone and Extend topologies report strictly WDDM-cofunctional mode sets. */
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION srcRot[2] = { D3DKMDT_VPPR_UNPINNED, D3DKMDT_VPPR_UNPINNED };
    BOOLEAN hasPinnedSrc[2] = { FALSE, FALSE };
    UINT pinnedSrcW[2] = { 0u, 0u }, pinnedSrcH[2] = { 0u, 0u };
    BOOLEAN hasPinnedTgt1 = FALSE;
    UINT pinnedTgt1W = 0u, pinnedTgt1H = 0u;
    while (path != NULL) {
        if (path->VidPnSourceId < 2u && path->VidPnTargetId < 2u) {
            srcTgtMask[path->VidPnSourceId] |= (1u << path->VidPnTargetId);
            if (path->VidPnTargetId == 0u) {
                srcRot[path->VidPnSourceId] = path->ContentTransformation.Rotation;
            } else if (path->VidPnTargetId == 1u && !hasPinnedTgt1) {
                D3DKMDT_HVIDPNTARGETMODESET tSet = NULL;
                const DXGK_VIDPNTARGETMODESET_INTERFACE *tSetIf = NULL;
                const D3DKMDT_VIDPN_TARGET_MODE *tPinned = NULL;
                if (NT_SUCCESS(vidpnIf->pfnAcquireTargetModeSet(A->hConstrainingVidPn, 1u, &tSet, &tSetIf)) &&
                    tSetIf != NULL) {
                    if (NT_SUCCESS(tSetIf->pfnAcquirePinnedModeInfo(tSet, &tPinned)) && tPinned != NULL) {
                        if (tPinned->VideoSignalInfo.ActiveSize.cx > 0u &&
                            tPinned->VideoSignalInfo.ActiveSize.cy > 0u) {
                            hasPinnedTgt1 = TRUE;
                            pinnedTgt1W = tPinned->VideoSignalInfo.ActiveSize.cx;
                            pinnedTgt1H = tPinned->VideoSignalInfo.ActiveSize.cy;
                        }
                        tSetIf->pfnReleaseModeInfo(tSet, tPinned);
                    }
                    vidpnIf->pfnReleaseTargetModeSet(A->hConstrainingVidPn, tSet);
                }
            }
            if (!hasPinnedSrc[path->VidPnSourceId]) {
                D3DKMDT_HVIDPNSOURCEMODESET sSet = NULL;
                const DXGK_VIDPNSOURCEMODESET_INTERFACE *sSetIf = NULL;
                const D3DKMDT_VIDPN_SOURCE_MODE *sPinned = NULL;
                if (NT_SUCCESS(vidpnIf->pfnAcquireSourceModeSet(A->hConstrainingVidPn, path->VidPnSourceId, &sSet, &sSetIf)) &&
                    sSetIf != NULL) {
                    if (NT_SUCCESS(sSetIf->pfnAcquirePinnedModeInfo(sSet, &sPinned)) && sPinned != NULL) {
                        if (sPinned->Type == D3DKMDT_RMT_GRAPHICS) {
                            hasPinnedSrc[path->VidPnSourceId] = TRUE;
                            pinnedSrcW[path->VidPnSourceId] = sPinned->Format.Graphics.PrimSurfSize.cx;
                            pinnedSrcH[path->VidPnSourceId] = sPinned->Format.Graphics.PrimSurfSize.cy;
                        }
                        sSetIf->pfnReleaseModeInfo(sSet, sPinned);
                    }
                    vidpnIf->pfnReleaseSourceModeSet(A->hConstrainingVidPn, sSet);
                }
            }
        }
        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }

    for (UINT srcId = 0u; srcId < 2u; srcId++) {
        if (srcTgtMask[srcId] != 0u &&
            (A->EnumPivotType != D3DKMDT_EPT_VIDPNSOURCE || A->EnumPivot.VidPnSourceId != srcId)) {
            UINT fW = (srcTgtMask[srcId] == (1u << 1) && hasPinnedTgt1) ? pinnedTgt1W : 0u;
            UINT fH = (srcTgtMask[srcId] == (1u << 1) && hasPinnedTgt1) ? pinnedTgt1H : 0u;
            st = AddSourceModes(vidpnIf, A->hConstrainingVidPn, srcId, srcTgtMask[srcId], srcRot[srcId], fW, fH);
            if (!NT_SUCCESS(st)) {
                return st;
            }
        }
    }

    /* Pass 2: target mode sets & path scaling/rotation support */
    st = topoIf->pfnAcquireFirstPathInfo(topo, &path);
    if (st == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }
    while (path != NULL) {
        if (A->EnumPivotType != D3DKMDT_EPT_VIDPNTARGET || A->EnumPivot.VidPnTargetId != path->VidPnTargetId) {
            BOOLEAN isDedicatedDpTgt = (BOOLEAN)(path->VidPnTargetId == 1u &&
                                                 path->VidPnSourceId < 2u &&
                                                 srcTgtMask[path->VidPnSourceId] == (1u << 1));
            UINT fW = (isDedicatedDpTgt && hasPinnedSrc[path->VidPnSourceId]) ? pinnedSrcW[path->VidPnSourceId] : 0u;
            UINT fH = (isDedicatedDpTgt && hasPinnedSrc[path->VidPnSourceId]) ? pinnedSrcH[path->VidPnSourceId] : 0u;
            st = AddTargetModes(vidpnIf, A->hConstrainingVidPn, path->VidPnTargetId, fW, fH);
            if (!NT_SUCCESS(st)) {
                topoIf->pfnReleasePathInfo(topo, path);
                return st;
            }
        }
        {
            D3DKMDT_VIDPN_PRESENT_PATH p = *path;
            BOOLEAN changed = FALSE;
            if ((A->EnumPivotType != D3DKMDT_EPT_SCALING ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
                BOOLEAN isDedicatedDp = (BOOLEAN)(path->VidPnTargetId == 1u &&
                                                  path->VidPnSourceId < 2u &&
                                                  srcTgtMask[path->VidPnSourceId] == (1u << 1));
                RtlZeroMemory(&p.ContentTransformation.ScalingSupport, sizeof(p.ContentTransformation.ScalingSupport));
                p.ContentTransformation.ScalingSupport.Identity = 1;
                if (!isDedicatedDp) {
                    /* Keep aspect-preserving scaling for Target 0 & Clone topologies; dedicated DP
                     * (Extend / Second-only) advertises Identity-only so Windows switches native DP
                     * signal timing (e.g. 1080p@240Hz / 1440p@144Hz zero-copy) instead of CPU-scaling to 4K! */
                    p.ContentTransformation.ScalingSupport.Centered = 1;
                    p.ContentTransformation.ScalingSupport.Stretched = 1;
                    p.ContentTransformation.ScalingSupport.AspectRatioCenteredMax = 1;
                }
                changed = TRUE;
            }
            if ((A->EnumPivotType != D3DKMDT_EPT_ROTATION ||
                 A->EnumPivot.VidPnSourceId != path->VidPnSourceId ||
                 A->EnumPivot.VidPnTargetId != path->VidPnTargetId) &&
                path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
                RtlZeroMemory(&p.ContentTransformation.RotationSupport, sizeof(p.ContentTransformation.RotationSupport));
                if (path->VidPnTargetId == 0u && path->VidPnSourceId < 2u) {
                    UINT sId = path->VidPnSourceId;
                    UINT panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
                    UINT panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
                    BOOLEAN isScaledSrc = (BOOLEAN)(hasPinnedSrc[sId] &&
                                                    pinnedSrcW[sId] > 0u && pinnedSrcH[sId] > 0u &&
                                                    (pinnedSrcW[sId] != panelW || pinnedSrcH[sId] != panelH));
                    if (isScaledSrc) {
                        p.ContentTransformation.RotationSupport.Identity = 1u;
                        p.ContentTransformation.RotationSupport.Offset0  = 1u;
                    } else {
                        UINT supMask = a740_rot_support_mask(hasPinnedSrc[sId] ? 1 : 0, pinnedSrcW[sId], pinnedSrcH[sId]);
                        p.ContentTransformation.RotationSupport.Identity  = (supMask & A740_ROT_SUP_IDENTITY) ? 1u : 0u;
                        p.ContentTransformation.RotationSupport.Rotate90  = (supMask & A740_ROT_SUP_90)       ? 1u : 0u;
                        p.ContentTransformation.RotationSupport.Rotate180 = (supMask & A740_ROT_SUP_180)      ? 1u : 0u;
                        p.ContentTransformation.RotationSupport.Rotate270 = (supMask & A740_ROT_SUP_270)      ? 1u : 0u;
                        p.ContentTransformation.RotationSupport.Offset0   = 1u;
                    }
                } else {
                    p.ContentTransformation.RotationSupport.Identity = 1u;
                    p.ContentTransformation.RotationSupport.Offset0  = 1u;
                }
                changed = TRUE;
            }
            if (changed) {
                st = topoIf->pfnUpdatePathSupportInfo(topo, &p);
                if (!NT_SUCCESS(st)) {
                    topoIf->pfnReleasePathInfo(topo, path);
                    return st;
                }
            }
        }

        nextPath = NULL;
        st = topoIf->pfnAcquireNextPathInfo(topo, path, &nextPath);
        topoIf->pfnReleasePathInfo(topo, path);
        if (st == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
            break;
        }
        if (!NT_SUCCESS(st)) {
            return st;
        }
        path = nextPath;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispAddTopologyPath(const DXGK_VIDPNTOPOLOGY_INTERFACE *TopoIf,
                                    D3DKMDT_HVIDPNTOPOLOGY Topo,
                                    D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                                    D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                                    D3DKMDT_VIDPN_PRESENT_PATH_IMPORTANCE Imp,
                                    BOOLEAN PinIdentity)
{
    D3DDDI_VIDEO_PRESENT_SOURCE_ID existingSrc = D3DDDI_ID_UNINITIALIZED;
    D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    NTSTATUS st;

    st = TopoIf->pfnGetPathSourceFromTarget(Topo, TgtId, &existingSrc);
    if (NT_SUCCESS(st)) {
        return STATUS_SUCCESS; /* Target already mapped in topology */
    }
    st = TopoIf->pfnCreateNewPathInfo(Topo, &path);
    if (!NT_SUCCESS(st) || path == NULL) {
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    path->VidPnSourceId = SrcId;
    path->VidPnTargetId = TgtId;
    path->ImportanceOrdinal = Imp;
    path->ContentTransformation.Scaling = PinIdentity ? D3DKMDT_VPPS_IDENTITY : D3DKMDT_VPPS_UNPINNED;
    RtlZeroMemory(&path->ContentTransformation.ScalingSupport, sizeof(path->ContentTransformation.ScalingSupport));
    path->ContentTransformation.ScalingSupport.Identity = 1u;
    if (TgtId == 0u) {
        path->ContentTransformation.ScalingSupport.Centered = 1u;
        path->ContentTransformation.ScalingSupport.Stretched = 1u;
        path->ContentTransformation.ScalingSupport.AspectRatioCenteredMax = 1u;
    }
    path->ContentTransformation.Rotation = PinIdentity ? D3DKMDT_VPPR_IDENTITY : D3DKMDT_VPPR_UNPINNED;
    RtlZeroMemory(&path->ContentTransformation.RotationSupport, sizeof(path->ContentTransformation.RotationSupport));
    path->ContentTransformation.RotationSupport.Identity = 1u;
    path->ContentTransformation.RotationSupport.Offset0  = 1u;
    if (TgtId == 0u) {
        path->ContentTransformation.RotationSupport.Rotate90  = 1u;
        path->ContentTransformation.RotationSupport.Rotate180 = 1u;
        path->ContentTransformation.RotationSupport.Rotate270 = 1u;
    }
    path->Content = D3DKMDT_VPPC_GRAPHICS;
    path->CopyProtection.CopyProtectionType = D3DKMDT_VPPMT_NOPROTECTION;
    path->GammaRamp.Type = D3DDDI_GAMMARAMP_DEFAULT;

    st = TopoIf->pfnAddPath(Topo, path);
    if (!NT_SUCCESS(st)) {
        TopoIf->pfnReleasePathInfo(Topo, path);
        if (st == STATUS_GRAPHICS_PATH_ALREADY_IN_TOPOLOGY ||
            st == STATUS_GRAPHICS_TARGET_ALREADY_IN_SET) {
            return STATUS_SUCCESS;
        }
        return st;
    }
    return STATUS_SUCCESS;
}

/*
 * Always recommend EXTEND (Src 0 -> Tgt 0, Src 1 -> Tgt 1) for any newly plugged external
 * DP or HDMI display rather than declining and letting Windows Slate CCD default to Clone.
 */
NTSTATUS DispRecommendVidPnTopology(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDVIDPNTOPOLOGY *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    BOOLEAN dpConn = DpIsConnected();
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL || A->hVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: RecommendVidPnTopology src=%u reason=%u dp=%u -> Extend\n",
             A->VidPnSourceId, (ULONG)A->RequestReason, dpConn ? 1u : 0u);

    st = Dxgk->DxgkCbQueryVidPnInterface(A->hVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }

    if (A->VidPnSourceId == 0u) {
        /* Source 0 ALWAYS drives internal panel Target 0 ONLY (never Clone Target 1 onto Source 0) */
        return DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, FALSE);
    }
    if (A->VidPnSourceId == 1u) {
        if (!dpConn) {
            return STATUS_GRAPHICS_NO_RECOMMENDED_VIDPN_TOPOLOGY;
        }
        return DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, FALSE);
    }
    if (A->VidPnSourceId == D3DDDI_ID_ALL) {
        st = DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, FALSE);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (dpConn) {
            st = DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, FALSE);
            if (!NT_SUCCESS(st)) {
                return st;
            }
        }
        return STATUS_SUCCESS;
    }
    return STATUS_GRAPHICS_NO_RECOMMENDED_VIDPN_TOPOLOGY;
}

static NTSTATUS DispCreateAndPinSourceMode(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                                           D3DDDI_VIDEO_PRESENT_SOURCE_ID SrcId,
                                           UINT W, UINT H, UINT Stride)
{
    D3DKMDT_HVIDPNSOURCEMODESET hSet = NULL;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *setIf = NULL;
    D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
    D3DKMDT_VIDEO_PRESENT_SOURCE_MODE_ID modeId;
    NTSTATUS st;

    st = VidPnIf->pfnCreateNewSourceModeSet(VidPn, SrcId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) return st;
    st = setIf->pfnCreateNewModeInfo(hSet, &m);
    if (!NT_SUCCESS(st) || m == NULL) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    m->Type = D3DKMDT_RMT_GRAPHICS;
    m->Format.Graphics.PrimSurfSize.cx = W;
    m->Format.Graphics.PrimSurfSize.cy = H;
    m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
    m->Format.Graphics.Stride = Stride;
    m->Format.Graphics.PixelFormat = D3DDDIFMT_A8R8G8B8;
    m->Format.Graphics.ColorBasis = D3DKMDT_CB_SRGB;
    m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
    modeId = m->Id;
    st = setIf->pfnAddMode(hSet, m);
    if (!NT_SUCCESS(st)) {
        setIf->pfnReleaseModeInfo(hSet, m);
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return st;
    }
    st = setIf->pfnPinMode(hSet, modeId);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
        return st;
    }
    st = VidPnIf->pfnAssignSourceModeSet(VidPn, SrcId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseSourceModeSet(VidPn, hSet);
    }
    return st;
}

static NTSTATUS DispCreateAndPinTargetMode(const DXGK_VIDPN_INTERFACE *VidPnIf, D3DKMDT_HVIDPN VidPn,
                                           D3DDDI_VIDEO_PRESENT_TARGET_ID TgtId,
                                           const A740_DP_TIMING *DpTiming)
{
    D3DKMDT_HVIDPNTARGETMODESET hSet = NULL;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *setIf = NULL;
    D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
    D3DKMDT_VIDEO_PRESENT_TARGET_MODE_ID modeId;
    NTSTATUS st;

    st = VidPnIf->pfnCreateNewTargetModeSet(VidPn, TgtId, &hSet, &setIf);
    if (!NT_SUCCESS(st)) return st;
    st = setIf->pfnCreateNewModeInfo(hSet, &m);
    if (!NT_SUCCESS(st) || m == NULL) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
    }
    if (TgtId == 1u && DpTiming != NULL) {
        FillVideoSignalFromDpTiming(&m->VideoSignalInfo, DpTiming);
    } else {
        FillVideoSignal(&m->VideoSignalInfo, DispGetTargetHz());
    }
    m->Preference = D3DKMDT_MP_PREFERRED;
    modeId = m->Id;
    st = setIf->pfnAddMode(hSet, m);
    if (!NT_SUCCESS(st)) {
        setIf->pfnReleaseModeInfo(hSet, m);
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return st;
    }
    st = setIf->pfnPinMode(hSet, modeId);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
        return st;
    }
    st = VidPnIf->pfnAssignTargetModeSet(VidPn, TgtId, hSet);
    if (!NT_SUCCESS(st)) {
        VidPnIf->pfnReleaseTargetModeSet(VidPn, hSet);
    }
    return st;
}

NTSTATUS DispRecommendFunctionalVidPn(PDXGKRNL_INTERFACE Dxgk, const DXGKARG_RECOMMENDFUNCTIONALVIDPN *A)
{
    const DXGK_VIDPN_INTERFACE *vidpnIf = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIf = NULL;
    BOOLEAN dpConn = DpIsConnected();
    UINT panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    UINT panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    UINT panelStride = g_PostInfo.Pitch ? g_PostInfo.Pitch : SHENG_FB_PITCH;
    NTSTATUS st;

    if (Dxgk == NULL || A == NULL || A->hRecommendedFunctionalVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->RequestReason == DXGK_RFVR_HOTKEY) {
        return STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
    }
    LogPrint("disp: RecommendFunctionalVidPn reason=%u tgts=%u dp=%u -> %s\n",
             (ULONG)A->RequestReason, A->NumberOfVidPnTargets,
             dpConn ? 1u : 0u, dpConn ? "Extend" : "InternalOnly");

    st = Dxgk->DxgkCbQueryVidPnInterface(A->hRecommendedFunctionalVidPn, DXGK_VIDPN_INTERFACE_VERSION_V1, &vidpnIf);
    if (!NT_SUCCESS(st) || vidpnIf == NULL) {
        return st;
    }
    st = vidpnIf->pfnGetTopology(A->hRecommendedFunctionalVidPn, &topo, &topoIf);
    if (!NT_SUCCESS(st) || topoIf == NULL) {
        return st;
    }

    st = DispAddTopologyPath(topoIf, topo, 0u, 0u, D3DKMDT_VPPI_PRIMARY, TRUE);
    if (!NT_SUCCESS(st)) return st;
    st = DispCreateAndPinSourceMode(vidpnIf, A->hRecommendedFunctionalVidPn, 0u, panelW, panelH, panelStride);
    if (!NT_SUCCESS(st)) return st;
    st = DispCreateAndPinTargetMode(vidpnIf, A->hRecommendedFunctionalVidPn, 0u, NULL);
    if (!NT_SUCCESS(st)) return st;

    if (dpConn) {
        A740_DP_TIMING dpModes[A740_DP_MAX_MODES];
        A740_DP_TIMING pref;
        RtlZeroMemory(dpModes, sizeof(dpModes));
        RtlZeroMemory(&pref, sizeof(pref));
        if (DpGetSupportedTimings(dpModes, A740_DP_MAX_MODES) > 0u) {
            pref = dpModes[0];
        } else {
            DpGetPreferredTiming(&pref);
        }
        if (pref.h_active == 0u || pref.v_active == 0u) {
            pref.h_active = 1920u; pref.h_blank = 280u;
            pref.v_active = 1080u; pref.v_blank = 45u;
            pref.pixel_clk_khz = 148500u; pref.refresh_hz = 60u;
        }
        st = DispAddTopologyPath(topoIf, topo, 1u, 1u, D3DKMDT_VPPI_SECONDARY, TRUE);
        if (!NT_SUCCESS(st)) return st;
        st = DispCreateAndPinSourceMode(vidpnIf, A->hRecommendedFunctionalVidPn, 1u,
                                        pref.h_active, pref.v_active, pref.h_active * 4u);
        if (!NT_SUCCESS(st)) return st;
        st = DispCreateAndPinTargetMode(vidpnIf, A->hRecommendedFunctionalVidPn, 1u, &pref);
        if (!NT_SUCCESS(st)) return st;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispRecommendMonitorModes(const DXGKARG_RECOMMENDMONITORMODES *A)
{
    const DXGK_MONITORSOURCEMODESET_INTERFACE *ifm;
    static const UINT kHz[3] = { 120u, 144u, 60u };
    ULONG i;
    NTSTATUS st;

    if (A == NULL || A->pMonitorSourceModeSetInterface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    ifm = A->pMonitorSourceModeSetInterface;
    if (A->VideoPresentTargetId == 1u) {
        A740_DP_TIMING modes[A740_DP_MAX_MODES];
        ULONG mCnt;
        RtlZeroMemory(modes, sizeof(modes));
        mCnt = DpGetSupportedTimings(modes, A740_DP_MAX_MODES);
        if (mCnt == 0u) {
            DpGetPreferredTiming(&modes[0]);
            mCnt = 1u;
        }
        for (i = 0u; i < mCnt; i++) {
            D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
            st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
            if (!NT_SUCCESS(st) || m == NULL) {
                return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
            }
            FillVideoSignalFromDpTiming(&m->VideoSignalInfo, &modes[i]);
            m->ColorBasis = D3DKMDT_CB_SRGB;
            m->ColorCoeffDynamicRanges.FirstChannel = 8;
            m->ColorCoeffDynamicRanges.SecondChannel = 8;
            m->ColorCoeffDynamicRanges.ThirdChannel = 8;
            m->ColorCoeffDynamicRanges.FourthChannel = 0;
            m->Origin = D3DKMDT_MCO_DRIVER;
            m->Preference = (i == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
            if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
                return st;
            }
        }
        return STATUS_SUCCESS;
    }
    for (i = 0; i < 3; i++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
        st = ifm->pfnCreateNewModeInfo(A->hMonitorSourceModeSet, &m);
        if (!NT_SUCCESS(st) || m == NULL) {
            return NT_SUCCESS(st) ? STATUS_NO_MEMORY : st;
        }
        FillVideoSignal(&m->VideoSignalInfo, kHz[i]);
        m->ColorBasis = D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel = 8;
        m->ColorCoeffDynamicRanges.SecondChannel = 8;
        m->ColorCoeffDynamicRanges.ThirdChannel = 8;
        m->ColorCoeffDynamicRanges.FourthChannel = 0;
        m->Origin = D3DKMDT_MCO_DRIVER;
        m->Preference = (i == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        st = ifm->pfnAddMode(A->hMonitorSourceModeSet, m);
        if (!NT_SUCCESS(st) && st != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            ifm->pfnReleaseModeInfo(A->hMonitorSourceModeSet, m);
            return st;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildRelations(PDXGK_CHILD_DESCRIPTOR Rel, ULONG Size)
{
    LogPrint("disp: QueryChildRelations rel=%p size=%u (need=%u)\n",
             Rel, Size, (ULONG)(3 * sizeof(DXGK_CHILD_DESCRIPTOR)));
    if (Rel == NULL || Size < 3 * sizeof(DXGK_CHILD_DESCRIPTOR)) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    RtlZeroMemory(Rel, Size);
    /* Child 0: Internal 12.4" Dual-DSI Panel (3048x2032 @ 120Hz) */
    Rel[0].ChildDeviceType = TypeVideoOutput;
    Rel[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    Rel[0].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[0].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    Rel[0].AcpiUid = 0;
    Rel[0].ChildUid = 0;

    /* Child 1: External USB-C DisplayPort Alt-Mode Output (SM8550 DP 0x0AE90000 + PS5169) */
    Rel[1].ChildDeviceType = TypeVideoOutput;
    Rel[1].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_DISPLAYPORT_EXTERNAL;
    Rel[1].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
    Rel[1].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    Rel[1].ChildCapabilities.HpdAwareness = HpdAwarenessInterruptible;
    Rel[1].AcpiUid = 1;
    Rel[1].ChildUid = 1;
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryChildStatus(PDXGK_CHILD_STATUS St)
{
    if (St == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    LogPrint("disp: QueryChildStatus uid=%u type=%u\n", St->ChildUid, St->Type);
    if (St->ChildUid > 1u) {
        return STATUS_INVALID_PARAMETER;
    }
    switch (St->Type) {
    case StatusConnection:
        St->HotPlug.Connected = (St->ChildUid == 0u) ? TRUE : DpIsConnected();
        return STATUS_SUCCESS;
    case StatusRotation:
        St->Rotation.Angle = 0;
        return STATUS_SUCCESS;
    case StatusMiracastConnection:
        St->Miracast.Connected = FALSE;
        return STATUS_SUCCESS;
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* Synthesize valid 128-byte EDID 1.3 for Xiaomi Pad 6S Pro 12.4" (3048x2032 @ 120 Hz) or live DP EDID */
NTSTATUS DispQueryDeviceDescriptor(ULONG Uid, PDXGK_DEVICE_DESCRIPTOR Desc)
{
    UCHAR edid[128];
    UINT sum = 0, i;

    LogPrint("disp: QueryDeviceDescriptor uid=%u off=%u len=%u\n",
             Uid, Desc ? Desc->DescriptorOffset : 0, Desc ? Desc->DescriptorLength : 0);
    if (Uid > 1u || Desc == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Uid == 1u) {
        UCHAR fullEdid[512];
        ULONG dpLen = 0;
        if ((Desc->DescriptorOffset % 128u) != 0u || Desc->DescriptorOffset >= sizeof(fullEdid)) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        if (Desc->DescriptorBuffer == NULL || Desc->DescriptorLength < 128u) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (!DpGetEdid(fullEdid, sizeof(fullEdid), &dpLen) || dpLen < 128u) {
            return STATUS_MONITOR_NO_DESCRIPTOR;
        }
        if (Desc->DescriptorOffset >= dpLen) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        ULONG avail = dpLen - Desc->DescriptorOffset;
        ULONG copyLen = (avail < Desc->DescriptorLength) ? avail : Desc->DescriptorLength;
        RtlCopyMemory(Desc->DescriptorBuffer, fullEdid + Desc->DescriptorOffset, copyLen);
        return STATUS_SUCCESS;
    }
    if (Desc->DescriptorOffset != 0) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }
    if (Desc->DescriptorLength < sizeof(edid) || Desc->DescriptorBuffer == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlZeroMemory(edid, sizeof(edid));
    /* Header */
    edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
    edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
    /* Mfg "XMI" (0x61A9), Product 0x6500 (sheng), Serial 1, Week 1, Year 2024 (34) */
    edid[8]  = 0x61; edid[9]  = 0xA9;
    edid[10] = 0x00; edid[11] = 0x65;
    edid[12] = 0x01; edid[16] = 0x01; edid[17] = 34;
    /* EDID 1.3, Digital 8-bit, 26x17 cm (12.4" 3:2), Gamma 2.20, RGB444 + Preferred DTD */
    edid[18] = 0x01; edid[19] = 0x03;
    edid[20] = 0x80; edid[21] = 26; edid[22] = 17; edid[23] = 0x78; edid[24] = 0x0A;
    /* Standard sRGB chromaticity */
    edid[25] = 0xEE; edid[26] = 0x91; edid[27] = 0xA3; edid[28] = 0x54;
    edid[29] = 0x4C; edid[30] = 0x99; edid[31] = 0x26; edid[32] = 0x0F;
    edid[33] = 0x50; edid[34] = 0x54;

    /* Detailed Timing Descriptor 1 (bytes 54..71): 3048x2032 @ 120.00 Hz (clamped 16-bit pclk 655.35 MHz max in EDID 1.3;
     * HActive=3048=0xBE8, HBlank=120=0x078, VActive=2032=0x7F0, VBlank=60=0x03C, 261x174 mm = 0x105 x 0x0AE) */
    edid[54] = 0xFF; edid[55] = 0xFF;
    edid[56] = 0xE8; edid[57] = 0x78; edid[58] = 0xB0;
    edid[59] = 0xF0; edid[60] = 0x3C; edid[61] = 0x70;
    edid[62] = 40;   edid[63] = 40;   edid[64] = (10 << 4) | 10; edid[65] = 0x00;
    edid[66] = 0x05; edid[67] = 0xAE; edid[68] = 0x10;
    edid[69] = 0;    edid[70] = 0;    edid[71] = 0x1E;

    /* Detailed Timing Descriptor 2 (bytes 72..89): 3048x2032 @ 60.00 Hz (pclk = 397.81 MHz -> 39781 = 0x9B65) */
    RtlCopyMemory(&edid[72], &edid[54], 18);
    edid[72] = 0x65; edid[73] = 0x9B;

    /* Monitor Name Descriptor (bytes 90..107): "Xiaomi Pad 6S" */
    edid[93] = 0xFC;
    RtlCopyMemory(&edid[95], "Xiaomi Pad 6S", 13);

    /* Unused descriptor 4 (bytes 108..125): dummy text */
    edid[111] = 0x10;

    for (i = 0; i < 127; i++) {
        sum += edid[i];
    }
    edid[127] = (UCHAR)((256u - (sum & 0xFFu)) & 0xFFu);

    RtlCopyMemory(Desc->DescriptorBuffer, edid, sizeof(edid));
    return STATUS_SUCCESS;
}

NTSTATUS DispGetScanLine(DXGKARG_GETSCANLINE *A)
{
    LARGE_INTEGER freq = {0}, now;
    ULONGLONG tpf;
    LONG hz;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (A->VidPnTargetId == 1u) {
        UINT vAct = g_DpCommitTiming.v_active ? g_DpCommitTiming.v_active : 1080u;
        UINT vTot = g_DpCommitTiming.v_active
                  ? (g_DpCommitTiming.v_active + g_DpCommitTiming.v_blank)
                  : 1125u;
        if (InterlockedCompareExchange(&g_DpActive, 0, 0) != 0 &&
            g_MdpVa != NULL && g_DispCcVa != NULL && IsG116GateOpenQuiet(g_DispCcVa)) {
            ULONG curLine = MmioR32(g_MdpVa, DPU9_INTF0_OFFSET + DPU9_INTF_LINE_COUNT);
            if (vTot > vAct && curLine < vTot) {
                UINT vStart = (g_DpCommitTiming.v_blank > g_DpCommitTiming.v_front_porch)
                            ? (g_DpCommitTiming.v_blank - g_DpCommitTiming.v_front_porch) : 0u;
                BOOLEAN inVb = (curLine < vStart || curLine >= (vStart + vAct)) ? TRUE : FALSE;
                A->InVerticalBlank = inVb;
                A->ScanLine = inVb ? 0u : (curLine - vStart);
                return STATUS_SUCCESS;
            }
        }
        hz = (g_DpCommitTiming.refresh_hz >= 24u) ? (LONG)g_DpCommitTiming.refresh_hz : 60;
        now = KeQueryPerformanceCounter(&freq);
        tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
        if (tpf > 0ULL) {
            UINT line = (UINT)((((ULONGLONG)now.QuadPart % tpf) * (ULONGLONG)vTot) / tpf);
            A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
            A->ScanLine = (line < vAct) ? line : 0u;
        } else {
            A->InVerticalBlank = FALSE;
            A->ScanLine = 0u;
        }
        return STATUS_SUCCESS;
    }
    if (g_IntfTimingValid && g_MdpVa != NULL && g_DispCcVa != NULL &&
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
        IsG116GateOpen(g_DispCcVa, FALSE)) {
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        ULONG curLine = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
        if (curLine < g_IntfVtotal) {
            const ULONG vStart = 140u;
            BOOLEAN inVb = (curLine < vStart || curLine >= (vStart + vAct)) ? TRUE : FALSE;
            A->InVerticalBlank = inVb;
            A->ScanLine = inVb ? 0u : (curLine - vStart);
            return STATUS_SUCCESS;
        }
    }
    hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
    if (hz < 30) {
        hz = 120;
    }
    now = KeQueryPerformanceCounter(&freq);
    tpf = (freq.QuadPart > 0) ? ((ULONGLONG)freq.QuadPart / (ULONGLONG)hz) : 0ULL;
    if (tpf > 0ULL) {
        LONGLONG lastV = InterlockedCompareExchange64(&g_LastVsyncQpc, 0, 0);
        ULONGLONG elapsed = (lastV > 0 && now.QuadPart >= lastV)
                          ? (ULONGLONG)(now.QuadPart - lastV)
                          : (ULONGLONG)now.QuadPart;
        UINT vAct = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
        UINT line = (UINT)(((elapsed % tpf) * (ULONGLONG)(vAct + 60u)) / tpf);
        A->InVerticalBlank = (line >= vAct) ? TRUE : FALSE;
        A->ScanLine = (line < vAct) ? line : 0u;
    } else {
        A->InVerticalBlank = FALSE;
        A->ScanLine = 0;
    }
    return STATUS_SUCCESS;
}

static const GUID A740_GUID_BRIGHTNESS =
    { 0xFDE5BBA4u, 0xB3F9u, 0x46FBu, { 0xBDu, 0xAAu, 0x07u, 0x28u, 0xCEu, 0x31u, 0x00u, 0xB4u } };
static const GUID A740_GUID_BRIGHTNESS_2 =
    { 0x148A3C98u, 0x0ECDu, 0x465Au, { 0xB6u, 0x34u, 0xB0u, 0x5Fu, 0x19u, 0x5Fu, 0x77u, 0x39u } };

static BOOLEAN GuidEq(const GUID *A, const GUID *B)
{
    return (A != NULL && B != NULL && RtlCompareMemory(A, B, sizeof(*A)) == sizeof(*A)) ? TRUE : FALSE;
}

static VOID DispBrightnessRef(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static VOID DispBrightnessDeref(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
}

static NTSTATUS DispGetPossibleBrightness(PVOID Context, ULONG BufferSize, PUCHAR LevelCount,
                                          PUCHAR BrightnessLevels)
{
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (LevelCount == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *LevelCount = 101u;
    if (BufferSize < 101u || BrightnessLevels == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    for (i = 0; i < 101u; i++) {
        BrightnessLevels[i] = (UCHAR)i;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightness(PVOID Context, UCHAR Brightness)
{
    static ULONG sbLog = 0;
    USHORT dbv;

    UNREFERENCED_PARAMETER(Context);
    if (Brightness > 100u) {
        Brightness = 100u;
    }
    InterlockedExchange(&g_BrightnessPct, (LONG)Brightness);
    dbv = g_PctToDbv[Brightness];
    if (++sbLog <= 64u) {
        LogPrint("disp: SetBrightness pct=%u -> dbv=0x%03x\n", (ULONG)Brightness, dbv);
    }
    /* Do not wake backlight while display is blanked / powered off */
    if (InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
        return STATUS_SUCCESS;
    }
    InterlockedExchange(&g_TargetDbv, (LONG)dbv);
    if (g_BrightThread != NULL) {
        KeSetEvent(&g_BrightKick, IO_NO_INCREMENT, FALSE);
    } else if (DispHwSetDbv(dbv)) {
        InterlockedExchange(&g_AppliedDbv, (LONG)dbv);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightness(PVOID Context, PUCHAR Brightness)
{
    UNREFERENCED_PARAMETER(Context);
    if (Brightness == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *Brightness = (UCHAR)InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBrightnessCaps(PVOID Context, DXGK_BRIGHTNESS_CAPS *BrightnessCaps)
{
    UNREFERENCED_PARAMETER(Context);
    if (BrightnessCaps == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    BrightnessCaps->Value = 0;
    BrightnessCaps->SmoothBrightness = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBrightnessState(PVOID Context, DXGK_BRIGHTNESS_STATE *BrightnessState)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(BrightnessState);
    return STATUS_SUCCESS;
}

static NTSTATUS DispSetBacklightOptimization(PVOID Context, DXGK_BACKLIGHT_OPTIMIZATION_LEVEL OptimizationLevel)
{
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(OptimizationLevel);
    return STATUS_SUCCESS;
}

static NTSTATUS DispGetBacklightReduction(PVOID Context, DXGK_BACKLIGHT_INFO *BacklightInfo)
{
    LONG pct;
    ULONG i;

    UNREFERENCED_PARAMETER(Context);
    if (BacklightInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pct = InterlockedCompareExchange(&g_BrightnessPct, 0, 0);
    BacklightInfo->BacklightUsersetting = (USHORT)pct;
    BacklightInfo->BacklightEffective = (USHORT)pct;
    for (i = 0; i < 256u; i++) {
        USHORT v = (USHORT)((i * 65535u) / 255u);
        BacklightInfo->GammaRamp.Red[i] = v;
        BacklightInfo->GammaRamp.Green[i] = v;
        BacklightInfo->GammaRamp.Blue[i] = v;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispQueryInterface(PVOID Ctx, PQUERY_INTERFACE Qi)
{
    if (Qi == NULL || Qi->InterfaceType == NULL || Qi->Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS_2)) {
        DXGK_BRIGHTNESS_INTERFACE_2 *b2 = (DXGK_BRIGHTNESS_INTERFACE_2 *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_2 || Qi->Size < sizeof(*b2)) {
            return STATUS_NOT_SUPPORTED;
        }
        b2->Size = sizeof(*b2);
        b2->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_2;
        b2->Context = Ctx;
        b2->InterfaceReference = DispBrightnessRef;
        b2->InterfaceDereference = DispBrightnessDeref;
        b2->GetPossibleBrightness = DispGetPossibleBrightness;
        b2->SetBrightness = DispSetBrightness;
        b2->GetBrightness = DispGetBrightness;
        b2->GetBrightnessCaps = DispGetBrightnessCaps;
        b2->SetBrightnessState = DispSetBrightnessState;
        b2->SetBacklightOptimization = DispSetBacklightOptimization;
        b2->GetBacklightReduction = DispGetBacklightReduction;
        LogPrint("disp: QueryInterface BRIGHTNESS_2 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    if (GuidEq(Qi->InterfaceType, &A740_GUID_BRIGHTNESS)) {
        DXGK_BRIGHTNESS_INTERFACE *b1 = (DXGK_BRIGHTNESS_INTERFACE *)Qi->Interface;
        if (Qi->Version != DXGK_BRIGHTNESS_INTERFACE_VERSION_1 || Qi->Size < sizeof(*b1)) {
            return STATUS_NOT_SUPPORTED;
        }
        b1->Size = sizeof(*b1);
        b1->Version = DXGK_BRIGHTNESS_INTERFACE_VERSION_1;
        b1->Context = Ctx;
        b1->InterfaceReference = DispBrightnessRef;
        b1->InterfaceDereference = DispBrightnessDeref;
        b1->GetPossibleBrightness = DispGetPossibleBrightness;
        b1->SetBrightness = DispSetBrightness;
        b1->GetBrightness = DispGetBrightness;
        LogPrint("disp: QueryInterface BRIGHTNESS_1 uid=0x%x -> OK\n", Qi->DeviceUid);
        return STATUS_SUCCESS;
    }
    LogPrint("disp: QueryInterface unsupported size=%u ver=%u uid=0x%x\n", Qi->Size, Qi->Version, Qi->DeviceUid);
    return STATUS_NOT_SUPPORTED;
}

/*
 * DPU 9.0 Multi-Plane Overlay (MPO3) + Independent Flip (iFlip) Support
 * SM8550 DPU 9.0 (drivers/gpu/drm/msm/disp/dpu1):
 *   - Target 0 Dual-DSI (3048x2032 @ 120 Hz): 4 SSPP pairs (VIG0+1 + DMA0..5) -> LM0+LM1 -> CTL_0
 *     * Pair 0 (VIG0+VIG1): RGB + YUV NV12 (CSC10) + QSEED4 scaling (0.25x..8x)
 *     * Pairs 1..3 (DMA0..5): 1:1 RGB/BGRA/RGBA + Premultiplied Alpha + clipping/cross-seam
 *   - Target 1 External DP: keeps dedicated VIG2+VIG3 -> LM2+LM3 -> CTL_2 (zero collision!)
 */
static volatile LONG g_MpoFlipCount = 0;

static BOOLEAN DispIsTarget0CloneMode(VOID)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    LONG t1 = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    return (BOOLEAN)(t0 >= 0 && t1 == t0 &&
                     InterlockedCompareExchange(&g_DpActive, 0, 0) != 0);
}

static BOOLEAN DispIsTarget0ScaledMode(VOID)
{
    LONG t0 = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    if (t0 < 0 || t0 > 1) {
        return FALSE;
    }
    ULONG panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    ULONG panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;
    ULONG srcW = (ULONG)InterlockedCompareExchange(&g_SrcWidth[t0], 0, 0);
    ULONG srcH = (ULONG)InterlockedCompareExchange(&g_SrcHeight[t0], 0, 0);
    if (srcW == 0u || srcH == 0u) {
        return FALSE;
    }
    if ((srcW == panelW && srcH == panelH) || (srcW == panelH && srcH == panelW)) {
        return FALSE;
    }
    return TRUE;
}

static BOOLEAN DispMpoResolveAllocIova(A740_ALLOCATION *Al, BOOLEAN AllowPassiveMap, ULONG *OutIova)
{
    ULONGLONG mdlBase = 0ULL;
    ULONGLONG finalAddr;

    if (OutIova != NULL) *OutIova = 0u;
    if (Al == NULL || Al->Bo == NULL || Al->Bo->Mdl == NULL) {
        return FALSE;
    }

    ULONG boIova = (ULONG)InterlockedCompareExchange((LONG volatile *)&Al->Bo->MdssIova, 0, 0);
    if (boIova != 0u) {
        mdlBase = (ULONGLONG)boIova;
    } else if (Al->Bo->Contiguous) {
        PPFN_NUMBER pfns = MmGetMdlPfnArray(Al->Bo->Mdl);
        if (pfns == NULL) return FALSE;
        mdlBase = ((ULONGLONG)pfns[0]) << PAGE_SHIFT;
    } else if (AllowPassiveMap && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        if (!g_MdssSmmuActive) {
            if (g_MdssSmmuAttempted) return FALSE;
            g_MdssSmmuAttempted = TRUE;
            if (!DispSetupMdssSmmuBypass()) {
                g_ZeroCopyHwVerified = FALSE;
                return FALSE;
            }
        }
        if (!DispMdssSmmuStage1Active()) {
            return FALSE;
        }
        boIova = DispMdssEnsureBoIova(Al->Bo);
        if (boIova == 0u) {
            return FALSE;
        }
        mdlBase = (ULONGLONG)boIova;
    } else {
        return FALSE;
    }

    if (Al->Desc.bo_offset >= Al->Bo->Size) {
        return FALSE;
    }
    finalAddr = mdlBase + (ULONGLONG)Al->Desc.bo_offset;
    if (finalAddr == 0ULL || finalAddr >= 0x100000000ULL) {
        return FALSE;
    }
    if (OutIova != NULL) {
        *OutIova = (ULONG)finalAddr;
    }
    return TRUE;
}

static VOID DispMpoPopulatePlaneIn(
    ULONG LayerIdx,
    const A740_ALLOCATION *Al,
    const RECT *SrcRect,
    const RECT *DstRect,
    const RECT *ClipRect,
    BOOLEAN HasClipRect,
    ULONG Rotation,
    ULONG AlphaBlend,
    ULONG FlipFlags,
    ULONG ColorSpace,
    ULONG IovaBase,
    A740_MPO_PLANE_IN *Out
)
{
    RtlZeroMemory(Out, sizeof(*Out));
    Out->enabled      = 1u;
    Out->layer_index  = LayerIdx;
    Out->alpha_blend  = AlphaBlend;
    Out->rotation     = Rotation;
    Out->flip_flags   = FlipFlags;
    Out->color_space  = ColorSpace;
    Out->src_l        = SrcRect->left;
    Out->src_t        = SrcRect->top;
    Out->src_r        = SrcRect->right;
    Out->src_b        = SrcRect->bottom;
    Out->dst_l        = DstRect->left;
    Out->dst_t        = DstRect->top;
    Out->dst_r        = DstRect->right;
    Out->dst_b        = DstRect->bottom;
    Out->clip_l       = ClipRect->left;
    Out->clip_t       = ClipRect->top;
    Out->clip_r       = ClipRect->right;
    Out->clip_b       = ClipRect->bottom;
    Out->has_clip_rect = HasClipRect ? 1u : 0u;
    Out->iova_base    = IovaBase;

    if (Al != NULL) {
        Out->format      = Al->Desc.format;
        Out->is_optimal  = (Al->Desc.reserved[0] == 0xA740D111u) ? 1u : 0u;
        Out->surf_w      = Al->Desc.width;
        Out->surf_h      = Al->Desc.height;
        Out->pitch_bytes = Al->Desc.pitch;
        if (Al->Desc.reserved[2] > Al->Desc.bo_offset) {
            Out->uv_offset = Al->Desc.reserved[2] - Al->Desc.bo_offset;
        } else {
            Out->uv_offset = Al->Desc.reserved[2];
        }
        Out->uv_pitch = Al->Desc.reserved[3];
        if (Al->Bo != NULL && Al->Bo->Size > Al->Desc.bo_offset) {
            Out->bo_size = (uint64_t)(Al->Bo->Size - Al->Desc.bo_offset);
        } else {
            Out->bo_size = (uint64_t)Al->Size;
        }
    }
}

static BOOLEAN DispMpoSnapshotLayers(A740_MPO_LAYER_STATE Out[DPU9_MPO_MAX_PLANES], LONG *OutSeq)
{
    for (ULONG tries = 0u; tries < 64u; tries++) {
        LONG s1 = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
        if ((s1 & 1) != 0) {
            KeStallExecutionProcessor(1u);
            continue;
        }
        KeMemoryBarrier();
        RtlCopyMemory(Out, g_MpoLayers, sizeof(g_MpoLayers));
        KeMemoryBarrier();
        LONG s2 = InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0);
        if (s1 == s2) {
            if (OutSeq != NULL) *OutSeq = s1;
            return TRUE;
        }
    }
    return FALSE;
}

static VOID DispMpoCommitPlanLocked(
    const A740_MPO_FRAME_PLAN *Plan,
    const A740_MPO_LAYER_STATE Layers[DPU9_MPO_MAX_PLANES],
    BOOLEAN IsPassive
)
{
    A740_MPO_HW_IO io;
    A740_MPO_COMMIT_RESULT cRes;
    ULONG frameBefore = g_IntfTimingValid
                      ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                      : 0u;
    ULONG ctlFlushBefore = g_IntfTimingValid
                         ? MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH)
                         : 0u;

    DispMpoMakeHwIo(&io);
    a740_mpo_commit_plan(&io, Plan, &g_ActiveMpoPlan, g_OrigLm0Op, g_OrigLm1Op, &cRes);
    ULONG frameAfter = g_IntfTimingValid
                     ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_COUNT_REG)
                     : frameBefore;
    g_ActiveMpoPlan = *Plan;
    {
        ULONG leftUnpack = 0u, rightUnpack = 0u;
        for (ULONG p = 0u; p < Plan->pipe_count; p++) {
            if (Plan->pipes[p].pipe_id == A740_PIPE_VIG0) {
                leftUnpack = Plan->pipes[p].src_unpack;
            } else if (Plan->pipes[p].pipe_id == A740_PIPE_VIG1) {
                rightUnpack = Plan->pipes[p].src_unpack;
            }
        }
        g_CurLeftUnpack  = leftUnpack;
        g_CurRightUnpack = rightUnpack;
    }
    if (Plan->pipe_count > 0u) {
        g_LastDirectPa = (ULONGLONG)Plan->pipes[0].src0_addr;
    }

    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        if (Layers[l].Enabled && Layers[l].Alloc != NULL) {
            BOOLEAN hwChg = (BOOLEAN)((cRes.flush_written != 0u) &&
                                      (cRes.full_reconfig != 0u ||
                                       (cRes.layer_flushed_mask & (1u << l)) != 0u));
            ULONG fMask = Plan->layer_flush_mask[l] ? Plan->layer_flush_mask[l] : cRes.flush_written;
            DispMpoRecordLayerCommit(l, Layers[l].PresentId, Layers[l].Alloc->Bo, hwChg,
                                     frameBefore, frameAfter, ctlFlushBefore, fMask, g_IntfTimingValid);
            if (l == 0u) {
                DispRecordCommittedFlip(Layers[0].SegAddr, Layers[0].PresentId,
                                        hwChg, frameAfter, ctlFlushBefore, g_IntfTimingValid);
            }
        } else if (Layers[l].Touched) {
            /* CRITICAL WDDM MPO3 RULE: When dxgkrnl disables a plane (Enabled=FALSE), it passes
             * a disable PresentId and waits for DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2
             * to report that LayerIndex + PresentId once hardware stops scanning the old buffer!
             * Never clear Active here or dxgkrnl stalls 2000ms and fires TDR 0x117! */
            BOOLEAN hwChg = (BOOLEAN)(cRes.flush_written != 0u && cRes.full_reconfig != 0u);
            ULONG fMask = Plan->sspp_flush_mask | DPU9_MPO_FLUSH_CTL;
            DispMpoRecordLayerCommit(l, Layers[l].PresentId, NULL, hwChg,
                                     frameBefore, frameAfter, ctlFlushBefore, fMask, g_IntfTimingValid);
        }
    }

    if (g_MpoScanReleaseEvtInit && InterlockedCompareExchange(&g_MpoScanWaiters, 0, 0) > 0 &&
        KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        KeSetEvent(&g_MpoScanReleaseEvt, IO_NO_INCREMENT, FALSE);
    }

    g_MpoHwCommitCount++;
    if (cRes.fast_iflip && cRes.flush_written != 0u) {
        g_MpoFastIflipCount++;
    }
    if (Plan->stage_count >= 2u) {
        g_MpoMultiPlaneCommitCount++;
    }
    g_ScanCount++;
    g_ShadowDirty = TRUE;

    if (IsPassive &&
        (g_MpoHwCommitCount <= 12u ||
         (Plan->stage_count >= 2u && g_MpoMultiPlaneCommitCount <= 8u) ||
         (g_MpoHwCommitCount % 300u) == 0u)) {
        ULONG udrCnt = (g_MdpVa != NULL) ? MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_FRAME_UNDERRUN_CNT) : 0u;
        LogPrint("disp: MPO3 HW commit #%u stages=%u pipes=%u iflip=%u(tot=%u) reconfig=%u multiTot=%u fetch=0x%x flush=0x%x udr=%u sw=%ld(sk=%ld to=%ld) bf=%ld\n",
                 g_MpoHwCommitCount, Plan->stage_count, Plan->pipe_count,
                 cRes.fast_iflip, g_MpoFastIflipCount, cRes.full_reconfig,
                 g_MpoMultiPlaneCommitCount, Plan->fetch_pipe_active, cRes.flush_written,
                 udrCnt, InterlockedCompareExchange(&g_MpoScanWaitHits, 0, 0),
                 InterlockedCompareExchange(&g_MpoScanWaitSkipped, 0, 0),
                 InterlockedCompareExchange(&g_MpoScanWaitTimeouts, 0, 0),
                 InterlockedCompareExchange(&g_MpoBusyFlushWaits, 0, 0));
    }
}

/* Return the exact DPU9 CTL_FLUSH bitmask that a740_mpo_commit_plan() will write
 * when transitioning from Prev to Plan (0 if no hardware registers change). */
static ULONG DispMpoComputeWriteFlushMask(
    const A740_MPO_FRAME_PLAN *Plan,
    const A740_MPO_FRAME_PLAN *Prev
)
{
    return (ULONG)a740_mpo_compute_write_flush_mask(Plan, Prev);
}

/* Lock-free ANY-IRQL (including DIRQL!) immediate multi-plane DPU9 commit / Independent Flip */
static BOOLEAN DispTryImmediateMpoCommit(LONG SnapSeq)
{
    A740_MPO_PLANE_IN inPlanes[DPU9_MPO_MAX_PLANES];
    A740_MPO_FRAME_PLAN plan;
    ULONG inCnt = 0u;
    ULONG panelW, panelH;

    if (!g_DispStarted || !g_ZeroCopyHwVerified || !g_MdssSmmuActive || g_LutActive ||
        g_MdpVa == NULL || g_DispCcVa == NULL ||
        InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_FreezeInFb, 0, 0) != 0 ||
        InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) < 0 ||
        DispIsTarget0CloneMode() ||
        DispIsTarget0ScaledMode()) {
        return FALSE;
    }
    if ((ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0) != (ULONG)D3DKMDT_VPPR_IDENTITY) {
        return FALSE;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        const A740_MPO_LAYER_STATE *ls = &g_MpoLayers[l];
        ULONG iova = 0u;
        if (!ls->Enabled) continue;
        if (ls->Alloc == NULL || ls->Alloc->Bo == NULL || ls->Alloc->Bo->Mdl == NULL ||
            !BoIsWc(ls->Alloc->Bo) || ls->Alloc->Bo->SubmitPins > 0u) {
            return FALSE;
        }
        {
            ULONG fastFence = MsmBoLastFenceFast(ls->Alloc->Bo);
            if (fastFence != 0u && !HwIsFenceDonePublic(fastFence)) {
                return FALSE; /* GPU still rendering this plane: let DispScanThread wait cleanly */
            }
        }
        if (!DispMpoResolveAllocIova(ls->Alloc, FALSE, &iova)) {
            return FALSE; /* First flip of a scattered BO needs PASSIVE_LEVEL MDSS IOVA mapping */
        }
        DispMpoPopulatePlaneIn(l, ls->Alloc,
                               &ls->SrcRect, &ls->DstRect, &ls->ClipRect, ls->HasClipRect,
                               ls->Rotation, ls->AlphaBlend, ls->FlipFlags, ls->ColorSpace,
                               iova, &inPlanes[inCnt++]);
    }
    if (inCnt == 0u) {
        return FALSE;
    }
    if (!a740_mpo_plan_frame(inPlanes, inCnt, panelW, panelH,
                             (uint32_t)D3DKMDT_VPPR_IDENTITY, 0u, 0u, 1u, &plan, NULL)) {
        return FALSE;
    }
    if (!IsG116GateOpenQuiet(g_DispCcVa)) {
        return FALSE;
    }
    /* Non-blocking atomic try-lock: safe at DIRQL */
    if (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
        return FALSE;
    }
    {
        ULONG needMask = DispMpoComputeWriteFlushMask(&plan, &g_ActiveMpoPlan);
        if (needMask != 0u && g_IntfTimingValid) {
            ULONG curFlush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
            ULONG curLine  = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
            /* Never overwrite an unlatched CTL_FLUSH bit or race SM8550 DPU9's pre-VBlank PROG_FETCH window */
            if ((curFlush & needMask) != 0u ||
                (g_IntfVtotal > 200u && curLine >= (g_IntfVtotal - 160u))) {
                InterlockedExchange(&g_DirectFlipBusy, 0);
                return FALSE;
            }
        }
    }
    DispMpoCommitPlanLocked(&plan, g_MpoLayers, (BOOLEAN)(KeGetCurrentIrql() == PASSIVE_LEVEL));
    InterlockedExchange(&g_MpoLastCommittedSeq, SnapSeq);
    InterlockedExchange(&g_DirectFlipBusy, 0);
    return TRUE;
}

/* PASSIVE_LEVEL MPO3 commit from DispScanoutWork (waits GPU fences + maps MDSS SMMU IOVAs) */
static BOOLEAN DispCommitMpoSnapshotPassive(VOID)
{
    A740_MPO_LAYER_STATE snap[DPU9_MPO_MAX_PLANES];
    A740_MPO_PLANE_IN inPlanes[DPU9_MPO_MAX_PLANES];
    A740_MPO_FRAME_PLAN plan;
    LONG snapSeq = 0;
    ULONG inCnt = 0u;
    ULONG panelW, panelH;

    if (!g_ZeroCopyHwVerified || g_MdpVa == NULL || g_DispCcVa == NULL ||
        g_LutActive || DispIsTarget0CloneMode() || DispIsTarget0ScaledMode()) {
        return FALSE;
    }
    if ((ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0) != (ULONG)D3DKMDT_VPPR_IDENTITY) {
        return FALSE;
    }
    panelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    panelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    /* 1. Snapshot + wait on in-flight GPU fences for ALL enabled planes before scanning out.
     *    If a newer MPO3 flip arrives while waiting, re-snapshot AND restart from l=0 so
     *    we NEVER commit a newly snapshotted plane whose GPU render is still in flight! */
    BOOLEAN waitComplete = FALSE;
    for (ULONG retry = 0u; retry < 8u; retry++) {
        BOOLEAN restarted = FALSE;
        if (!DispMpoSnapshotLayers(snap, &snapSeq)) {
            return FALSE;
        }
        if (snapSeq != 0 && InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0) == snapSeq) {
            return TRUE; /* DIRQL immediate commit already latched this exact snapshot */
        }
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            if (!snap[l].Enabled || snap[l].Alloc == NULL || snap[l].Alloc->Bo == NULL) continue;
            if (!BoIsWc(snap[l].Alloc->Bo)) {
                return FALSE; /* Never scan out a non-WC cached BO on non-coherent DPU9 */
            }
            ULONG waitFence = MsmBoMaxInFlightFence(snap[l].Alloc->Bo);
            if (waitFence != 0u) {
                BOOLEAN superseded = FALSE;
                if (!DispWaitFlipFence(snap[l].Alloc, NULL, waitFence, FALSE, &superseded)) {
                    return FALSE;
                }
                if (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) != snapSeq) {
                    restarted = TRUE;
                    break;
                }
            }
        }
        if (!restarted) {
            if (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) == snapSeq) {
                waitComplete = TRUE;
                break;
            }
        }
    }
    if (!waitComplete) {
        /* Newer flips kept arriving; re-kick scanout work to commit the latest stable snapshot */
        DispKickScanout();
        return TRUE;
    }

    /* 2. Map MDSS Stage-1 IOVA for all enabled planes & validate geometry */
    if (!IsG116GateOpen(g_DispCcVa, FALSE)) {
        return FALSE;
    }
    for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
        ULONG iova = 0u;
        if (!snap[l].Enabled) continue;
        if (snap[l].Alloc == NULL || snap[l].Alloc->Bo == NULL || !BoIsWc(snap[l].Alloc->Bo) ||
            !DispMpoResolveAllocIova(snap[l].Alloc, TRUE, &iova)) {
            return FALSE;
        }
        DispMpoPopulatePlaneIn(l, snap[l].Alloc,
                               &snap[l].SrcRect, &snap[l].DstRect, &snap[l].ClipRect, snap[l].HasClipRect,
                               snap[l].Rotation, snap[l].AlphaBlend, snap[l].FlipFlags, snap[l].ColorSpace,
                               iova, &inPlanes[inCnt++]);
    }
    if (inCnt == 0u) {
        return FALSE;
    }
    if (!a740_mpo_plan_frame(inPlanes, inCnt, panelW, panelH,
                             (uint32_t)D3DKMDT_VPPR_IDENTITY, 0u, 0u, 1u, &plan, NULL)) {
        return FALSE;
    }

    /* 3. Wait for any unlatched DPU9 CTL_FLUSH on target pipes to latch AND stay clear of
     *    SM8550 DPU9's pre-VBlank PROG_FETCH deadline (last 160 scanlines ~0.6 ms) so we
     *    never overwrite an armed SSPP mid-flush or miss a VBlank latch!
     *    CRITICAL: Never use coarse KeDelayExecutionThread() here — Windows desktop runs at
     *    default 15.625 ms OS timer resolution, so KeDelayExecutionThread(-2500LL) actually
     *    sleeps up to 15.625 ms and drops 2-3 frames at 120/144 Hz! Use EX_TIMER_HIGH_RESOLUTION
     *    (g_MpoFlushTimer) + VsyncTimerCb wakeup on g_MpoFlushEvt for sub-millisecond precision. */
    {
        LARGE_INTEGER waitFreq = { 0 };
        LARGE_INTEGER waitT0 = KeQueryPerformanceCounter(&waitFreq);
        LONGLONG maxWaitTicks = (waitFreq.QuadPart > 0) ? ((waitFreq.QuadPart * 20LL) / 1000LL) : 0LL;

        for (ULONG waitIter = 0u; waitIter < 16u; waitIter++) {
            while (InterlockedCompareExchange(&g_DirectFlipBusy, 1, 0) != 0) {
                KeStallExecutionProcessor(1u);
            }
            if (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) != snapSeq ||
                (snapSeq != 0 && InterlockedCompareExchange(&g_MpoLastCommittedSeq, 0, 0) == snapSeq)) {
                /* A newer DIRQL flip arrived or already committed this exact snapshot; never overwrite! */
                InterlockedExchange(&g_DirectFlipBusy, 0);
                return TRUE;
            }
            ULONG needMask = DispMpoComputeWriteFlushMask(&plan, &g_ActiveMpoPlan);
            ULONG curFlush = 0u;
            ULONG curLine  = 0u;
            BOOLEAN busyFlush = FALSE;
            if (needMask != 0u && g_IntfTimingValid &&
                InterlockedCompareExchange(&g_DisplayBlank, 0, 0) == 0 &&
                IsG116GateOpenQuiet(g_DispCcVa)) {
                curFlush = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
                curLine  = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                if ((curFlush & needMask) != 0u ||
                    (g_IntfVtotal > 200u && curLine >= (g_IntfVtotal - 160u))) {
                    busyFlush = TRUE;
                }
            }
            if (!busyFlush || waitIter + 1u == 16u ||
                (maxWaitTicks > 0LL && (KeQueryPerformanceCounter(NULL).QuadPart - waitT0.QuadPart) >= maxWaitTicks)) {
                break; /* Keep g_DirectFlipBusy held and commit atomically below */
            }
            if (waitIter == 0u) {
                InterlockedIncrement(&g_MpoBusyFlushWaits);
            }
            InterlockedExchange(&g_DirectFlipBusy, 0);
            if (!g_DispStarted || InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
                return FALSE;
            }
            if (g_MpoFlushEvtInit && g_MpoFlushTimer != NULL) {
                LONG hz = InterlockedCompareExchange(&g_TargetHz, 0, 0);
                LONGLONG basePeriod = (hz >= 135) ? 69480LL : ((hz >= 100) ? 83333LL : 166667LL);
                LONGLONG delay100ns = 3000LL; /* 300 us fallback */
                if (g_IntfVtotal > 200u && curLine < g_IntfVtotal) {
                    ULONG targetLine = ((curFlush & needMask) != 0u) ? 40u : 20u;
                    ULONG remLines = (g_IntfVtotal - curLine) + targetLine;
                    delay100ns = ((LONGLONG)remLines * basePeriod) / (LONGLONG)g_IntfVtotal;
                    if (delay100ns < 2500LL) delay100ns = 2500LL;
                    if (delay100ns > 90000LL) delay100ns = 90000LL;
                }
                KeClearEvent(&g_MpoFlushEvt);
                if (InterlockedCompareExchange(&g_MpoLayerSeq, 0, 0) != snapSeq ||
                    !g_DispStarted || InterlockedCompareExchange(&g_DisplayBlank, 0, 0) != 0) {
                    continue;
                }
                if (g_IntfTimingValid && IsG116GateOpenQuiet(g_DispCcVa)) {
                    ULONG cf2 = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_FLUSH);
                    ULONG cl2 = MmioR32(g_MdpVa, DPU_INTF1_OFFSET + DPU_INTF_LINE_COUNT_REG);
                    if ((cf2 & needMask) == 0u &&
                        !(g_IntfVtotal > 200u && cl2 >= (g_IntfVtotal - 160u))) {
                        continue;
                    }
                }
                EXT_SET_PARAMETERS params;
                LARGE_INTEGER cap;
                ExInitializeSetTimerParameters(&params);
                params.NoWakeTolerance = 0;
                (void)ExSetTimer(g_MpoFlushTimer, -delay100ns, 0, &params);
                cap.QuadPart = -200000LL; /* 20 ms safety cap */
                (void)KeWaitForSingleObject(&g_MpoFlushEvt, Executive, KernelMode, FALSE, &cap);
                (void)ExCancelTimer(g_MpoFlushTimer, NULL);
            } else {
                KeStallExecutionProcessor(250u);
            }
        }
    }
    BOOLEAN firstHwCommit = (BOOLEAN)(g_MpoHwCommitCount == 0u && g_DirectFlipCount == 0u);
    DispMpoCommitPlanLocked(&plan, snap, TRUE);
    InterlockedExchange(&g_MpoLastCommittedSeq, snapSeq);
    InterlockedExchange(&g_DirectFlipBusy, 0);

    if (firstHwCommit && g_AppsSmmuVa != NULL && g_MdssSmmuCbOff != 0u) {
        KeStallExecutionProcessor(500u);
        ULONG cbFsr = MmioR32(g_AppsSmmuVa, g_MdssSmmuCbOff + 0x58u);
        if ((cbFsr & ~0x400u) != 0u) {
            DispRestoreMdssSmmu();
            g_ZeroCopyHwVerified = FALSE;
            LogPrint("disp: MPO3 SMMU fault cbFsr=0x%x -> restored ABL CB & reverted to WC scanout\n", cbFsr);
            return FALSE;
        }
    }
    return TRUE;
}

NTSTATUS DispGetMultiPlaneOverlayCaps(DXGKARG_GETMULTIPLANEOVERLAYCAPS *A)
{
    static ULONG mpoCapsLog = 0;
    BOOLEAN isDpOnly;
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    isDpOnly = (BOOLEAN)((LONG)A->VidPnSourceId == InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) &&
                         (LONG)A->VidPnSourceId != InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0));

    A->OverlayCaps.Value = 0u;
    if (isDpOnly) {
        /* Target 1 (External DP on VIG2+VIG3): honest single-plane caps (zero conflict with Target 0) */
        A->MaxPlanes = 1u;
        A->MaxRGBPlanes = 1u;
        A->MaxYUVPlanes = 0u;
        A->MaxStretchFactor = 1.0f;
        A->MaxShrinkFactor = 1.0f;
    } else {
        /* Target 0 (Internal 3K Dual-DSI on VIG0+VIG1 + DMA0..5): full 4-plane MPO3 + VSync iFlip.
         * Leave OverlayCaps.Immediate=0 because DPU9 Video-Mode DSI CTL_FLUSH latches strictly on VBlank! */
        A->MaxPlanes = DPU9_MPO_MAX_PLANES;
        A->MaxRGBPlanes = DPU9_MPO_MAX_PLANES;
        A->MaxYUVPlanes = 1u; /* VIG0+VIG1 NV12 CSC10 + QSEED4 */
        A->OverlayCaps.StretchRGB = 1u;
        A->OverlayCaps.StretchYUV = 1u;
        A->OverlayCaps.BilinearFilter = 1u;
        A->MaxStretchFactor = 8.0f;
        A->MaxShrinkFactor = 0.25f;
    }
    if (++mpoCapsLog <= 12u) {
        LogPrint("disp: GetMultiPlaneOverlayCaps src=%u dpOnly=%u -> MaxPlanes=%u RGB=%u YUV=%u caps=0x%x\n",
                 A->VidPnSourceId, isDpOnly ? 1u : 0u,
                 A->MaxPlanes, A->MaxRGBPlanes, A->MaxYUVPlanes, A->OverlayCaps.Value);
    }
    return STATUS_SUCCESS;
}

NTSTATUS DispGetPostCompositionCaps(DXGKARG_GETPOSTCOMPOSITIONCAPS *A)
{
    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->MaxStretchFactor = 1.0f;
    A->MaxShrinkFactor = 1.0f;
    return STATUS_SUCCESS;
}

NTSTATUS DispCheckMultiPlaneOverlaySupport3(DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *A)
{
    A740_MPO_PLANE_IN t0In[DPU9_MPO_MAX_PLANES];
    ULONG t0OrigIdx[DPU9_MPO_MAX_PLANES];
    ULONG t0Cnt = 0u;
    ULONG dpSeen = 0u;
    UINT t0PanelW, t0PanelH;
    LONG t0Src, t1Src;

    if (A == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    A->Supported = FALSE;
    A->ReturnInfo.Value = 0u;
    if (A->PlaneCount == 0u || A->PlaneCount > 8u || A->ppPlanes == NULL || A->PostCompositionCount > 0u) {
        return STATUS_SUCCESS;
    }

    t0Src = InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0);
    t1Src = InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0);
    t0PanelW = g_PostInfo.Width ? g_PostInfo.Width : SHENG_FB_WIDTH;
    t0PanelH = g_PostInfo.Height ? g_PostInfo.Height : SHENG_FB_HEIGHT;

    for (ULONG i = 0u; i < A->PlaneCount; i++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p = A->ppPlanes[i];
        BOOLEAN isDpOnly;
        if (p == NULL || p->VidPnSourceId > 1u) {
            A->ReturnInfo.FailingPlane = i;
            return STATUS_SUCCESS;
        }
        isDpOnly = (BOOLEAN)((LONG)p->VidPnSourceId == t1Src && (LONG)p->VidPnSourceId != t0Src);
        if (isDpOnly) {
            UINT dpW, dpH;
            if (dpSeen != 0u) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
            dpSeen = 1u;
            dpW = (UINT)InterlockedCompareExchange(&g_SrcWidth[p->VidPnSourceId], 0, 0);
            dpH = (UINT)InterlockedCompareExchange(&g_SrcHeight[p->VidPnSourceId], 0, 0);
            if (dpW == 0u || dpH == 0u) {
                dpW = g_DpCommitTiming.h_active ? g_DpCommitTiming.h_active : 1920u;
                dpH = g_DpCommitTiming.v_active ? g_DpCommitTiming.v_active : 1080u;
            }
            if (!a740_mpo3_validate_single_plane(
                    1u, 0u,
                    p->PlaneAttributes.SrcRect.left, p->PlaneAttributes.SrcRect.top,
                    p->PlaneAttributes.SrcRect.right, p->PlaneAttributes.SrcRect.bottom,
                    p->PlaneAttributes.DstRect.left, p->PlaneAttributes.DstRect.top,
                    p->PlaneAttributes.DstRect.right, p->PlaneAttributes.DstRect.bottom,
                    (ULONG)p->PlaneAttributes.Rotation,
                    (ULONG)p->PlaneAttributes.Blend.AlphaBlend,
                    (ULONG)p->PlaneAttributes.Flags.Value,
                    dpW, dpH)) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
        } else {
            const A740_ALLOCATION *al = (const A740_ALLOCATION *)p->hAllocation;
            BOOLEAN hasClip;
            if (t0Cnt >= DPU9_MPO_MAX_PLANES) {
                A->ReturnInfo.FailingPlane = i;
                return STATUS_SUCCESS;
            }
            hasClip = (BOOLEAN)(p->PlaneAttributes.ClipRect.right > p->PlaneAttributes.ClipRect.left &&
                                p->PlaneAttributes.ClipRect.bottom > p->PlaneAttributes.ClipRect.top);
            DispMpoPopulatePlaneIn(
                p->LayerIndex, al,
                &p->PlaneAttributes.SrcRect, &p->PlaneAttributes.DstRect,
                &p->PlaneAttributes.ClipRect, hasClip,
                (ULONG)p->PlaneAttributes.Rotation,
                (ULONG)p->PlaneAttributes.Blend.AlphaBlend,
                (ULONG)p->PlaneAttributes.Flags.Value,
                (ULONG)p->PlaneAttributes.ColorSpaceType,
                0u, &t0In[t0Cnt]);
            t0OrigIdx[t0Cnt] = i;
            t0Cnt++;
        }
    }

    if (t0Cnt > 0u) {
        ULONG activeRot = (ULONG)InterlockedCompareExchange(&g_ActiveRotation, 0, 0);
        BOOLEAN t0Scaled = DispIsTarget0ScaledMode();
        uint32_t failSub = 0u;
        /* If software rotation / LUT / Clone / non-native scaled mode is active, allow honest
         * 1-plane full-screen so DWM flips single-plane into DispScanoutWork scaler, but reject multi-plane! */
        if (t0Cnt == 1u &&
            (activeRot != (ULONG)D3DKMDT_VPPR_IDENTITY || g_LutActive || DispIsTarget0CloneMode() || t0Scaled)) {
            LONG t0Idx = (t0Src >= 0 && t0Src <= 1) ? t0Src : 0;
            UINT committedW = (UINT)InterlockedCompareExchange(&g_SrcWidth[t0Idx], 0, 0);
            UINT committedH = (UINT)InterlockedCompareExchange(&g_SrcHeight[t0Idx], 0, 0);
            UINT expectW = committedW ? committedW : t0PanelW;
            UINT expectH = committedH ? committedH : t0PanelH;
            const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *p0 = A->ppPlanes[t0OrigIdx[0]];
            if (!a740_mpo3_validate_single_plane(
                    1u, 0u,
                    p0->PlaneAttributes.SrcRect.left, p0->PlaneAttributes.SrcRect.top,
                    p0->PlaneAttributes.SrcRect.right, p0->PlaneAttributes.SrcRect.bottom,
                    p0->PlaneAttributes.DstRect.left, p0->PlaneAttributes.DstRect.top,
                    p0->PlaneAttributes.DstRect.right, p0->PlaneAttributes.DstRect.bottom,
                    (ULONG)p0->PlaneAttributes.Rotation,
                    (ULONG)p0->PlaneAttributes.Blend.AlphaBlend,
                    (ULONG)p0->PlaneAttributes.Flags.Value,
                    expectW, expectH)) {
                A->ReturnInfo.FailingPlane = t0OrigIdx[0];
                return STATUS_SUCCESS;
            }
        } else {
            /* Safety net: SM8550 DPU9 (apps_smmu) is non-coherent with GPU/CPU caches, so
             * NEVER promote a non-WC (MmCached) BO onto a hardware multi-plane MPO overlay. */
            if (t0Cnt >= 2u) {
                for (ULONG k = 0u; k < t0Cnt; k++) {
                    const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *pk = A->ppPlanes[t0OrigIdx[k]];
                    const A740_ALLOCATION *alk = (const A740_ALLOCATION *)pk->hAllocation;
                    if (alk != NULL && alk->Bo != NULL && !BoIsWc(alk->Bo)) {
                        static LONG s_NonWcRejLog = 0;
                        if (InterlockedIncrement(&s_NonWcRejLog) <= 16) {
                            LogPrint("disp: CheckMPO3 REJECT non-WC BO cnt=%u L%u %ux%u boSz=%llu\n",
                                     t0Cnt, pk->LayerIndex, alk->Desc.width, alk->Desc.height,
                                     (ULONGLONG)alk->Bo->Size);
                        }
                        A->ReturnInfo.FailingPlane = t0OrigIdx[k];
                        return STATUS_SUCCESS;
                    }
                }
            }
            if (!a740_mpo_plan_frame(t0In, t0Cnt, t0PanelW, t0PanelH,
                                     activeRot, g_LutActive ? 1u : 0u,
                                     (DispIsTarget0CloneMode() || t0Scaled) ? 1u : 0u,
                                     0u, NULL, &failSub)) {
                static LONG s_MpoRejLog = 0;
                ULONG failOrig = (failSub < t0Cnt) ? t0OrigIdx[failSub] : 0u;
                if (InterlockedIncrement(&s_MpoRejLog) <= 24) {
                    const A740_MPO_PLANE_IN *fp = (failSub < t0Cnt) ? &t0In[failSub] : &t0In[0];
                    LogPrint("disp: CheckMPO3 REJECT cnt=%u failL=%u fmt=0x%x opt=%u cs=%u src=(%d,%d,%d,%d) dst=(%d,%d,%d,%d) rot=%u alpha=%u fl=0x%x\n",
                             t0Cnt, fp->layer_index, fp->format, fp->is_optimal, fp->color_space,
                             fp->src_l, fp->src_t, fp->src_r, fp->src_b,
                             fp->dst_l, fp->dst_t, fp->dst_r, fp->dst_b,
                             fp->rotation, fp->alpha_blend, fp->flip_flags);
                }
                A->ReturnInfo.FailingPlane = failOrig;
                return STATUS_SUCCESS;
            }
            if (t0Cnt >= 2u) {
                static LONG s_MpoAccLog = 0;
                if (InterlockedIncrement(&s_MpoAccLog) <= 24) {
                    const A740_ALLOCATION *a0 = (const A740_ALLOCATION *)A->ppPlanes[t0OrigIdx[0]]->hAllocation;
                    const A740_ALLOCATION *a1 = (const A740_ALLOCATION *)A->ppPlanes[t0OrigIdx[1]]->hAllocation;
                    LogPrint("disp: CheckMPO3 ACCEPT multi-plane cnt=%u L0=(%d,%d,%d,%d fmt=0x%x a=%u wc=%u) L1=(%d,%d,%d,%d fmt=0x%x a=%u wc=%u)\n",
                             t0Cnt,
                             t0In[0].dst_l, t0In[0].dst_t, t0In[0].dst_r, t0In[0].dst_b, t0In[0].format, t0In[0].alpha_blend,
                             (a0 && a0->Bo && BoIsWc(a0->Bo)) ? 1u : 0u,
                             t0In[1].dst_l, t0In[1].dst_t, t0In[1].dst_r, t0In[1].dst_b, t0In[1].format, t0In[1].alpha_blend,
                             (a1 && a1->Bo && BoIsWc(a1->Bo)) ? 1u : 0u);
                }
            }
        }
    }

    A->Supported = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS DispSetVidPnSourceAddressWithMultiPlaneOverlay3(DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *A)
{
    A740_ALLOCATION *primaryAlloc = NULL;
    PHYSICAL_ADDRESS primaryAddr = { 0 };
    ULONGLONG primaryPresentId = 0ULL;
    ULONG primaryLayerId = 0u;
    ULONG i, enabledCount = 0u;
    ULONG layerIds[4] = { 0, 1, 2, 3 };
    ULONGLONG presentIds[4] = { 0, 0, 0, 0 };
    BOOLEAN forTgt0, forTgt1, needKick = FALSE;

    if (A == NULL || A->ppPlanes == NULL || A->PlaneCount == 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    A->OutputFlags.Value = 0u;

    for (i = 0; i < A->PlaneCount; i++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
        if (p == NULL) continue;
        p->OutputFlags.Value = 0u;
        if (!p->InputFlags.Enabled) continue;
        if (enabledCount < 4u) {
            layerIds[enabledCount] = p->LayerIndex;
            presentIds[enabledCount] = p->PresentId;
        }
        enabledCount++;
        if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
            if (primaryAlloc == NULL || p->LayerIndex == 0u) {
                primaryAlloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                primaryAddr = p->ppContextData[0]->SegmentAddress;
                primaryPresentId = p->PresentId;
                primaryLayerId = p->LayerIndex;
            }
        }
    }

    forTgt0 = (InterlockedCompareExchange(&g_Tgt0SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    forTgt1 = (InterlockedCompareExchange(&g_Tgt1SrcId, 0, 0) == (LONG)A->VidPnSourceId);
    if (!forTgt0 && !forTgt1) {
        forTgt0 = (A->VidPnSourceId == 0u);
        forTgt1 = (A->VidPnSourceId == 1u);
    }

    /* Update Target 1 (DP) first so Clone mode never skips DP when Target 0 takes the immediate flip fast-path */
    if (forTgt1) {
        if (enabledCount > 0u) {
            ULONG cnt = (enabledCount > 4u) ? 4u : enabledCount;
            for (i = 0; i < cnt; i++) {
                g_DpMpoLayerIds[i] = layerIds[i];
                g_DpMpoPresentIds[i] = presentIds[i];
            }
            g_DpMpoLayerIds[0] = primaryLayerId;
            InterlockedExchange(&g_DpMpoPlaneCount, (LONG)cnt);
            InterlockedExchange(&g_DpMpoActive, 1);
        }
        if (primaryAlloc != NULL) {
            LONG dpFlips = InterlockedIncrement(&g_DpMpoFlipCount);
            g_DpFlipAddr = primaryAddr;
            InterlockedExchange64(&g_DpMpoPendingPresentId, (LONG64)primaryPresentId);
            InterlockedExchangePointer((PVOID volatile *)&g_DpFlipAlloc, primaryAlloc);
            InterlockedExchange(&g_DpVisible, 1);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && (dpFlips <= 8 || (dpFlips % 300) == 0)) {
                LogPrint("disp: DP MPO3 flip #%ld src=%u planes=%u/%u alloc=%p addr=0x%llx pid=%llu\n",
                         dpFlips, A->VidPnSourceId, enabledCount, A->PlaneCount, primaryAlloc,
                         (ULONGLONG)primaryAddr.QuadPart, primaryPresentId);
            }
            if (!DispTryImmediateDpDirectFlip(primaryAlloc, primaryAddr, primaryPresentId)) {
                InterlockedExchange(&g_DpScanPending, 1);
                needKick = TRUE;
            }
        }
    }

    if (forTgt0) {
        ULONG activeTotal = 0u;
        /* Update per-layer Target 0 state under lock-free seqlock (DIRQL-safe!).
         * Supports BOTH full-snapshot multi-plane updates AND partial single-layer Independent Flips
         * (where dxgkrnl passes only the flipping LayerIndex while unchanged layers remain active). */
        InterlockedIncrement(&g_MpoLayerSeq); /* odd = writer active */
        KeMemoryBarrier();
        for (i = 0u; i < A->PlaneCount; i++) {
            DXGK_MULTIPLANE_OVERLAY_PLANE3 *p = A->ppPlanes[i];
            if (p == NULL || p->LayerIndex >= DPU9_MPO_MAX_PLANES) continue;
            A740_MPO_LAYER_STATE *ls = &g_MpoLayers[p->LayerIndex];
            ls->Touched = TRUE;
            ls->PresentId = p->PresentId; /* Preserve disable PresentId too (required by WDDM MPO3!) */
            ls->InputFlags = p->InputFlags.Value;
            if (!p->InputFlags.Enabled) {
                ls->Enabled = FALSE;
                ls->Alloc = NULL;
            } else {
                ls->Enabled = TRUE;
                if (p->ContextCount > 0u && p->ppContextData != NULL && p->ppContextData[0] != NULL) {
                    if (p->ppContextData[0]->hAllocation != NULL) {
                        ls->Alloc = (A740_ALLOCATION *)p->ppContextData[0]->hAllocation;
                    }
                    ls->SegAddr = p->ppContextData[0]->SegmentAddress;
                }
                ls->SrcRect     = p->PlaneAttributes.SrcRect;
                ls->DstRect     = p->PlaneAttributes.DstRect;
                ls->ClipRect    = p->PlaneAttributes.ClipRect;
                ls->HasClipRect = (BOOLEAN)(p->PlaneAttributes.ClipRect.right > p->PlaneAttributes.ClipRect.left &&
                                            p->PlaneAttributes.ClipRect.bottom > p->PlaneAttributes.ClipRect.top);
                ls->Rotation    = (ULONG)p->PlaneAttributes.Rotation;
                ls->AlphaBlend  = (ULONG)p->PlaneAttributes.Blend.AlphaBlend;
                ls->FlipFlags   = (ULONG)p->PlaneAttributes.Flags.Value;
                ls->ColorSpace  = (ULONG)p->PlaneAttributes.ColorSpaceType;
            }
        }
        for (ULONG l = 0u; l < DPU9_MPO_MAX_PLANES; l++) {
            if (g_MpoLayers[l].Enabled) activeTotal++;
        }
        KeMemoryBarrier();
        LONG curSeq = InterlockedIncrement(&g_MpoLayerSeq); /* even = stable */

        if (activeTotal > 0u) {
            InterlockedExchange(&g_MpoPlaneCount, (LONG)activeTotal);
            InterlockedExchange(&g_MpoActive, 1);
        }
        if (primaryAlloc != NULL) {
            g_FlipAddr = primaryAddr;
            InterlockedExchange64(&g_MpoPendingPresentId, (LONG64)primaryPresentId);
            InterlockedExchangePointer((PVOID volatile *)&g_FlipAlloc, primaryAlloc);
        }
        if (activeTotal > 0u) {
            LONG mpoFlips = InterlockedIncrement(&g_MpoFlipCount);
            InterlockedIncrement(&g_FlipCount);
            if (KeGetCurrentIrql() == PASSIVE_LEVEL && (mpoFlips <= 12 || (mpoFlips % 300) == 0)) {
                LogPrint("disp: MPO3 flip #%ld src=%u in=%u active=%u alloc=%p pid=%llu\n",
                         mpoFlips, A->VidPnSourceId, A->PlaneCount, activeTotal, primaryAlloc, primaryPresentId);
            }
            if (!DispTryImmediateMpoCommit(curSeq)) {
                needKick = TRUE;
            }
        } else {
            /* All planes disabled: acknowledge every touched layer's disable PresentId so dxgkrnl never stalls */
            InterlockedExchange(&g_MpoActive, 1);
            DispMpoSyncTouchedLayers(FALSE, 0u, 0u, 0u, FALSE);
        }
    }

    if (needKick && g_DispStarted) {
        if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
            DispKickScanout();
        } else {
            KeInsertQueueDpc(&g_ScanDpc, NULL, NULL);
        }
    }
    return STATUS_SUCCESS;
}
