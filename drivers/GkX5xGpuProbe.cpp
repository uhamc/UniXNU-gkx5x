// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 685 (SC8180XP / A680-family, HUAWEI MateBook E Go / GK-X5X) full kernel GPU driver bring-up.
// Gated strictly by boot-arg `gkx5x-gpu=<1..12>` (default 0 = completely inactive).
//
// Stage 1 (verified on HW): Read-only GCC_GPU_CFG_AHB + AOP cmd-db @ 0x85f20000 + GPUCC @ 0x02c90000.
// Stage 2 (verified on HW): Enable GPU_CX_GDSC (0x106c) + dump GPU SMMU @ 0x02ca0000 (cb=5, smr=4).
// Stage 3 (verified on HW): Enable GMU 200 MHz clock + map GMU @ 0x02c6a000 + RSCC (+0x23000).
// Stage 4 (verified on HW): GMU SMMU (SID 5/0xc00 -> CB4/SMR[3], priv icache/dcache/dummy + user log/hfi)
//                           + PDC (0x0b290000/0x0b490000) + RSCC + a640_gmu.bin + CM3 boot (0xbabeface).
// Stage 5 (verified on HW): Modern HFI startup handshake (PERF_TABLE, BW_TABLE, CORE_FW_START, START).
// Stage 6 (verified on HW): GX rail ON (HFI GX_BW_PERF_VOTE 514 MHz + modern OOB_GPU_SET) + RBBM_STATUS=0x1.
// Stage 7: GPU SMMU context (CB0, ASID 1, SMR[0], SID 0 / MASK 0x0c01) + MMU-500 ACTLR.CPRE fix.
// Stage 8: A680 hw_init (GBIF, 49-entry a640_hwcg, UBWC 3.1 hbb=16, 32-entry CP_PROTECT, GMEM 2 MiB @ 16 MiB)
//          + a630_sqe.fw + Ring 0 + CP_ME_INIT + first GPU CP_MEM_WRITE (0xA685C0DE).
// Stage 9: ZAP shader (qcdxkmsuc8180.mbn, PAS 13 @ 0x98715000, 8 KiB) + CP_SET_SECURE_MODE(0).
// Stage 10: GPU IRQ (GIC_SPI 300 / INTID 332) attach + interrupt-driven fenced CP_NOP.
// Stage 11: 2-way IO-coherence probe + native_adreno_publish (A680/685 DeviceInfo) + AGXDeviceUserClient IB self-test.
// Stage 12: Load IOGPUFamily + staged AGXAccelerator (IOAcceleratorES) registration for Metal.

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

#include "AdrenoPM4.h"
#include "NativeAdrenoABI.h"
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoCpInit.h"
#include "NativeAdrenoIrq.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoTimer.h"
#include "NativeAdrenoUserClient.h"
#include "GkX5xA685Fw.h"

extern "C" {
uintptr_t ml_io_map(uintptr_t phys_addr, size_t size);
uint64_t kvtophys(uintptr_t addr);
boolean_t ml_set_interrupts_enabled(boolean_t enable);
int printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void delay(int usec);
void gkx5x_bootlog_flush_sync(void) __attribute__((weak_import));
extern uint64_t vm_first_phys;
extern uint64_t vm_last_phys;
extern kmod_info_t g_kernel_kmod_info;

IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                           uint32_t *readback, uint64_t *router);

IOReturn native_adreno_publish(NativeAdrenoVm *, NativeAdrenoSubmit *, NativeAdrenoRing *,
                               const NativeAdrenoRingClock *, NativeAdrenoTimer *,
                               const NativeAdrenoAbiDeviceInfo *, uint32_t input_bits,
                               uint32_t output_bits);
IOService *native_adreno_published_service();
extern volatile uint32_t native_adreno_wc_enabled;
extern volatile uint32_t native_adreno_owned_coherent;
extern volatile uint32_t native_adreno_io_coherent;
extern volatile uint32_t native_adreno_cp_aperture[4];

void native_adreno_accelerator_static_init(void) __asm__("__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp");
IOService *native_adreno_accelerator_allocate(void);
unsigned native_adreno_accelerator_instance_size(void);

// Weak stubs for optional telemetry hooks referenced by generic Adreno6xx objects
__attribute__((weak)) unsigned int native_pmap_user_mappings(unsigned int, void **, uint64_t *, char *) { return 0; }
__attribute__((weak)) int boot_log_export_put(uint32_t, uint32_t, uint32_t, const void *, uint32_t) { return 0; }
__attribute__((weak)) volatile uint32_t native_gpu_dcvs[15] = {};
}

static inline void flush_log() {
    if (&gkx5x_bootlog_flush_sync) gkx5x_bootlog_flush_sync();
}

namespace gkx5x_gpu {

static inline uint32_t rd32(uintptr_t base, uint32_t byte_off) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + byte_off);
    __asm__ volatile("dmb ld" ::: "memory");
    return v;
}

static inline void wr32(uintptr_t base, uint32_t byte_off, uint32_t v) {
    __asm__ volatile("dmb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + byte_off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void wr64(uintptr_t base, uint32_t byte_off, uint64_t v) {
    __asm__ volatile("dmb st" ::: "memory");
    *reinterpret_cast<volatile uint64_t *>(base + byte_off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void dcache_civac(const void *ptr, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(ptr) & ~63ul;
    uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + len;
    __asm__ volatile("dsb ish" ::: "memory");
    for (; p < end; p += 64) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint16_t le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

// Verified SC8180XP physical MMIO addresses (GK-X5X DSDT + Linux sc8180x.dtsi)
static constexpr uintptr_t kPhysGcc     = 0x00100000ul;
static constexpr size_t    kSizeGcc     = 0x00090000ul;
static constexpr uintptr_t kPhysGpu     = 0x02c00000ul;
static constexpr size_t    kSizeGpu     = 0x00040000ul;
static constexpr uintptr_t kPhysGmu     = 0x02c6a000ul;
static constexpr size_t    kSizeGmu     = 0x00030000ul;
static constexpr uintptr_t kPhysGpucc   = 0x02c90000ul;
static constexpr size_t    kSizeGpucc   = 0x00009000ul;
static constexpr uintptr_t kPhysSmmu    = 0x02ca0000ul;
static constexpr size_t    kSizeSmmu    = 0x00010000ul;
static constexpr uintptr_t kPhysPdc     = 0x0b290000ul; // sc8180x.dtsi gmu_pdc
static constexpr size_t    kSizePdc     = 0x00010000ul;
static constexpr uintptr_t kPhysPdcSeq  = 0x0b490000ul; // sc8180x.dtsi gmu_pdc_seq
static constexpr size_t    kSizePdcSeq  = 0x00010000ul;
static constexpr uintptr_t kPhysCmdDb   = 0x85f20000ul;
static constexpr size_t    kSizeCmdDb   = 0x00020000ul;
static constexpr uint64_t  kZapPhys     = 0x98715000ull; // sc8180x.dtsi gpu_mem
static constexpr uint64_t  kZapBytes    = 0x00002000ull;
static constexpr uint32_t  kGpuPasId    = 13u;
static constexpr uint32_t  kGpuSpiIntid = 32u + 300u;    // GIC_SPI 300 = INTID 332

// GCC offsets (gcc-sc8180x.c)
static constexpr uint32_t kGccGpuCfgAhb      = 0x71004;

// GPUCC offsets (gpucc-sm8150 / sc8180x)
static constexpr uint32_t kGpuccPll0Mode     = 0x0000;
static constexpr uint32_t kGpuccPll0LVal     = 0x0004;
static constexpr uint32_t kGpuccGxGdscr      = 0x100c;
static constexpr uint32_t kGpuccCxGdscr      = 0x106c;
static constexpr uint32_t kGpuccAhbClk       = 0x1078;
static constexpr uint32_t kGpuccCxGmuClk     = 0x1098;
static constexpr uint32_t kGpuccCxoClk       = 0x109c;
static constexpr uint32_t kGpuccGmuRcgr      = 0x1120;
static constexpr uint32_t kGpuccCxGdsHwCtrl  = 0x1540;

// GMU dword offsets relative to GMU base (0x02c6a000)
static constexpr uint32_t kGmuGxSptpracClkCtrl     = 0x0080;
static constexpr uint32_t kGmuCm3ItcmStart         = 0x0c00;
static constexpr uint32_t kGmuCm3DtcmStart         = 0x1c00;
static constexpr uint32_t kGmuCoreFwVersion        = 0x2bf8;
static constexpr uint32_t kGmuIcacheConfig         = 0x4c00;
static constexpr uint32_t kGmuDcacheConfig         = 0x4c01;
static constexpr uint32_t kGmuSysBusConfig         = 0x4c0f;
static constexpr uint32_t kGmuCm3Sysreset          = 0x5000;
static constexpr uint32_t kGmuCm3BootConfig        = 0x5001;
static constexpr uint32_t kGmuCm3FwInitResult      = 0x501c;
static constexpr uint32_t kGmuCm3Cfg               = 0x502d;
static constexpr uint32_t kGmuPwrCtrEnable         = 0x5040;
static constexpr uint32_t kGmuPwrCtrSelect0        = 0x5041;
static constexpr uint32_t kGmuPwrCtrSelect1        = 0x5042;
static constexpr uint32_t kGmuPwrColInterFrameCtrl = 0x50c0;
static constexpr uint32_t kGmuSptpracPwrClkStatus  = 0x50d0;
static constexpr uint32_t kGmuRpmhCtrl             = 0x50e8;
static constexpr uint32_t kGmuPwrColCpMsg          = 0x5100;
static constexpr uint32_t kGmuPwrColCpResp         = 0x5101;
static constexpr uint32_t kGmuHfiCtrlStatus        = 0x5180;
static constexpr uint32_t kGmuHfiSfrAddr           = 0x5182;
static constexpr uint32_t kGmuHfiQtblInfo          = 0x5184;
static constexpr uint32_t kGmuHfiQtblAddr          = 0x5185;
static constexpr uint32_t kGmuHfiCtrlInit          = 0x5186;
static constexpr uint32_t kGmuGmu2HostIntrClr      = 0x5191;
static constexpr uint32_t kGmuGmu2HostIntrInfo     = 0x5192;
static constexpr uint32_t kGmuGmu2HostIntrMask     = 0x5193;
static constexpr uint32_t kGmuHost2GmuIntrSet      = 0x5194;
static constexpr uint32_t kGmuGeneral7             = 0x51cc;
static constexpr uint32_t kGmuAoHostIntrClr        = 0x9304;
static constexpr uint32_t kGmuAoHostIntrStatus     = 0x9305;
static constexpr uint32_t kGmuAoHostIntrMask       = 0x9306;
static constexpr uint32_t kGmuRsccControlReq       = 0x9307;
static constexpr uint32_t kGmuRsccControlAck       = 0x9308;
static constexpr uint32_t kGmuAoCgcModeCntl        = 0x9309;
static constexpr uint32_t kGmuAoCgcDelayCntl       = 0x930a;
static constexpr uint32_t kGmuAoCgcHystCntl        = 0x930b;
static constexpr uint32_t kGmuAoGpuCxBusyMask      = 0x930e;
static constexpr uint32_t kGmuAhbFenceRange0       = 0x9311;

// RSCC dword offsets relative to GMU + 0x23000
static constexpr uint32_t kRsccRscStatus0Drv0      = 0x004;
static constexpr uint32_t kRsccPdcSeqStartAddr     = 0x008;
static constexpr uint32_t kRsccPdcMatchValueLo     = 0x009;
static constexpr uint32_t kRsccPdcMatchValueHi     = 0x00a;
static constexpr uint32_t kRsccPdcSlaveIdDrv0      = 0x00b;
static constexpr uint32_t kRsccHiddenTcsCmd0Addr   = 0x00d;
static constexpr uint32_t kRsccHiddenTcsCmd0Data   = 0x00e;
static constexpr uint32_t kRsccOverrideStartAddr   = 0x100;
static constexpr uint32_t kRsccSeqBusyDrv0         = 0x101;
static constexpr uint32_t kRsccSeqMem0Drv0         = 0x180;

// PDC dword offsets relative to PDC base (0x0b290000)
static constexpr uint32_t kPdcGpuEnablePdc         = 0x1140;
static constexpr uint32_t kPdcGpuSeqStartAddr      = 0x1148;
static constexpr uint32_t kPdcGpuTcs1Control       = 0x1572;
static constexpr uint32_t kPdcGpuTcs1CmdEnable     = 0x1573;
static constexpr uint32_t kPdcGpuTcs1CmdWait       = 0x1574;
static constexpr uint32_t kPdcGpuTcs1Cmd0Msgid     = 0x1575;
static constexpr uint32_t kPdcGpuTcs1Cmd0Addr      = 0x1576;
static constexpr uint32_t kPdcGpuTcs1Cmd0Data      = 0x1577;
static constexpr uint32_t kPdcGpuTcs3Control       = 0x15d6;
static constexpr uint32_t kPdcGpuTcs3CmdEnable     = 0x15d7;
static constexpr uint32_t kPdcGpuTcs3CmdWait       = 0x15d8;
static constexpr uint32_t kPdcGpuTcs3Cmd0Msgid     = 0x15d9;
static constexpr uint32_t kPdcGpuTcs3Cmd0Addr      = 0x15da;
static constexpr uint32_t kPdcGpuTcs3Cmd0Data      = 0x15db;

// GMU SMMU IOVA assignments (matching Linux a6xx_gmu.c adreno_is_a640_family)
static constexpr uint32_t kIovaIcache = 0x00004000u; // 240 KiB (60 pages, PRIV AP=00)
static constexpr uint32_t kIovaDcache = 0x00044000u; // 240 KiB (60 pages, PRIV AP=00)
static constexpr uint32_t kIovaDummy  = 0x60000000u; //   4 KiB ( 1 page,  PRIV AP=00)
static constexpr uint32_t kIovaLog    = 0x60008000u; //  16 KiB ( 4 pages, USER AP=01)
static constexpr uint32_t kIovaHfi    = 0x6000c000u; //  16 KiB ( 4 pages, USER AP=01)
static constexpr uint32_t kCacheBytes = 240u * 1024u;

// Persistent driver state (retained for GPU lifetime)
static uintptr_t g_gpu_va  = 0;
static uintptr_t g_gmu_va  = 0;
static uintptr_t g_smmu_va = 0;

static uint64_t g_smmu_l1[512]     __attribute__((aligned(4096)));
static uint64_t g_smmu_l2_lo[512]  __attribute__((aligned(4096)));
static uint64_t g_smmu_l3_lo[512]  __attribute__((aligned(4096)));
static uint64_t g_smmu_l2_hi[512]  __attribute__((aligned(4096)));
static uint64_t g_smmu_l3_hi[512]  __attribute__((aligned(4096)));
static uint8_t  g_gmu_icache[kCacheBytes] __attribute__((aligned(4096)));
static uint8_t  g_gmu_dcache[kCacheBytes] __attribute__((aligned(4096)));
static uint8_t  g_gmu_dummy[4096]  __attribute__((aligned(4096)));
static uint8_t  g_gmu_log[16384]   __attribute__((aligned(4096)));
static uint8_t  g_gmu_hfi[16384]   __attribute__((aligned(4096)));
static uintptr_t g_hfi_io_page[4] = {};

static NativeAdrenoGpuBuffer g_nb[GpuBufferCount];
static OSSharedPtr<IOMemoryMap> g_nb_maps[5];
static volatile uint8_t *g_nb_cpu[5] = {};
static NativeAdrenoRing   *g_ring   = nullptr;
static NativeAdrenoCpInit *g_cpinit = nullptr;
static NativeAdrenoSubmit *g_submit = nullptr;
static NativeAdrenoTimer  *g_timer  = nullptr;
static IOBufferMemoryDescriptor *g_zap_meta = nullptr;

static volatile uint32_t g_irq_count    = 0;
static volatile uint32_t g_irq_seen     = 0;
static volatile uint32_t g_irq_last     = 0;
static volatile uint32_t g_irq_repeat   = 0;
static volatile uint32_t g_irq_masked   = 0;
static volatile bool     g_irq_attached = false;

static inline uint32_t hfi_rd32(uint32_t byte_off) {
    return rd32(g_hfi_io_page[byte_off >> 12], byte_off & 0xfffu);
}

static inline void hfi_wr32(uint32_t byte_off, uint32_t val) {
    wr32(g_hfi_io_page[byte_off >> 12], byte_off & 0xfffu, val);
}

static inline uint32_t gpu_rd(uint32_t dword) { return rd32(g_gpu_va, dword * 4u); }
static inline void     gpu_wr(uint32_t dword, uint32_t val) { wr32(g_gpu_va, dword * 4u, val); }
static inline void     gpu_wr64(uint32_t dword, uint64_t val) {
    gpu_wr(dword, static_cast<uint32_t>(val));
    gpu_wr(dword + 1u, static_cast<uint32_t>(val >> 32));
}

// ---------------------------------------------------------------------------
// NativeAdrenoRing / Timer IO + Cache + Clock Callbacks
// ---------------------------------------------------------------------------
static int na_write32(void *, uint32_t reg, uint32_t val) {
    if (!g_gpu_va || reg * 4u >= kSizeGpu) return 1;
    gpu_wr(reg, val);
    return 0;
}

static int na_read32(void *, uint32_t reg, uint32_t *val) {
    if (!g_gpu_va || !val || reg * 4u >= kSizeGpu) return 1;
    *val = gpu_rd(reg);
    return 0;
}

static int na_barrier(void *) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

static int na_cache_publish(void *, const volatile uint32_t *, size_t) {
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

static int na_cache_acquire(void *, volatile uint32_t *, size_t) {
    __asm__ volatile("dmb ld" ::: "memory");
    return 0;
}

static uint64_t na_now_us(void *) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ull;
}

static int na_idle(void *) {
    if (g_irq_attached) {
        const uint32_t before = __atomic_load_n(&g_irq_count, __ATOMIC_ACQUIRE);
        assert_wait_timeout(reinterpret_cast<event_t>(const_cast<uint32_t *>(&g_irq_count)),
                            THREAD_ABORTSAFE, 100, 1000u /* us -> ns */);
        if (__atomic_load_n(&g_irq_count, __ATOMIC_ACQUIRE) != before) {
            clear_wait(current_thread(), THREAD_AWAKENED);
            return 0;
        }
        const wait_result_t wr = thread_block(THREAD_CONTINUE_NULL);
        return (wr == THREAD_INTERRUPTED) ? 1 : 0;
    } else {
        delay(50);
    }
    return 0;
}

static const NativeAdrenoRingIo    g_rio    = { nullptr, na_write32, na_read32, na_barrier, nullptr, nullptr };
static const NativeAdrenoRingCache g_rcache = { nullptr, na_cache_publish, na_cache_acquire };
static const NativeAdrenoRingClock g_rclock = { nullptr, na_now_us, na_idle };
static const NativeAdrenoTimeIo    g_tio    = { nullptr, na_read32 };

// ---------------------------------------------------------------------------
// AOP cmd-db Parser
// ---------------------------------------------------------------------------
struct ArcTable {
    uint16_t vals[16];
    uint32_t count;
};

struct CmdDbInfo {
    bool valid;
    ArcTable gfx, mx, cx;
    uint32_t addr_gfx, addr_mx, addr_cx;
    uint32_t addr_sh0, addr_mc0, addr_acv, addr_cn0;
};

static bool id_equals(const uint8_t id[8], const char *name) {
    for (unsigned i = 0; i < 8; ++i) {
        if (id[i] != static_cast<uint8_t>(name[i])) return false;
        if (name[i] == 0) return true;
    }
    return true;
}

static uint16_t cmddb_rd16(uintptr_t base, uint32_t off) {
    uint32_t w = rd32(base, off & ~3u);
    return static_cast<uint16_t>((off & 2u) ? (w >> 16) : (w & 0xffffu));
}

static void cmddb_copy_bytes(uintptr_t base, uint32_t off, uint8_t *dst, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) {
        uint32_t w = rd32(base, (off + i) & ~3u);
        dst[i] = static_cast<uint8_t>((w >> (((off + i) & 3u) * 8u)) & 0xffu);
    }
}

static void parse_arc_table(uintptr_t base, uint32_t off, uint32_t len, ArcTable *out) {
    out->count = 0;
    uint32_t n = len / 2;
    if (n > 16) n = 16;
    for (uint32_t i = 0; i < n; ++i) out->vals[i] = cmddb_rd16(base, off + i * 2);
    while (n > 0 && out->vals[n - 1] == 0) --n;
    out->count = n;
}

static void dump_arc(const char *label, uint32_t addr, const ArcTable &t) {
    printf("GkX5xGpu:   %s addr=0x%x cnt=%u [", label, addr, t.count);
    for (uint32_t i = 0; i < t.count; ++i) {
        printf("%s%u", i ? "," : "", static_cast<unsigned>(t.vals[i]));
    }
    printf("]\n");
}

static CmdDbInfo parse_cmd_db(uintptr_t db_va) {
    CmdDbInfo info = {};
    uint32_t ver = rd32(db_va, 0);
    uint32_t magic = rd32(db_va, 4);
    printf("GkX5xGpu: cmd-db @ 0x%lx ver=0x%x magic=0x%x\n",
           static_cast<unsigned long>(kPhysCmdDb), ver, magic);
    if (magic != 0x0c0330dbu) return info;

    static constexpr uint32_t kDataOff = 144;
    for (uint32_t s = 0; s < 8; ++s) {
        uint32_t rec = 8 + s * 16;
        uint16_t slv_id  = cmddb_rd16(db_va, rec + 0);
        uint16_t hdr_off = cmddb_rd16(db_va, rec + 2);
        uint16_t dat_off = cmddb_rd16(db_va, rec + 4);
        uint16_t cnt     = cmddb_rd16(db_va, rec + 6);
        if (!slv_id) break;
        uint32_t entries_at = kDataOff + hdr_off;
        if (entries_at + static_cast<uint32_t>(cnt) * 24u > kSizeCmdDb) break;

        for (uint32_t i = 0; i < cnt; ++i) {
            uint32_t e = entries_at + i * 24u;
            uint8_t id[8];
            cmddb_copy_bytes(db_va, e, id, 8);
            uint32_t addr = rd32(db_va, e + 16);
            uint16_t len  = cmddb_rd16(db_va, e + 20);
            uint16_t aoff = cmddb_rd16(db_va, e + 22);
            uint32_t aux  = kDataOff + dat_off + aoff;
            if (aux + len > kSizeCmdDb) continue;

            if (id_equals(id, "gfx.lvl") && info.gfx.count == 0) {
                info.addr_gfx = addr;
                parse_arc_table(db_va, aux, len, &info.gfx);
            } else if (id_equals(id, "mx.lvl") && info.mx.count == 0) {
                info.addr_mx = addr;
                parse_arc_table(db_va, aux, len, &info.mx);
            } else if (id_equals(id, "cx.lvl") && info.cx.count == 0) {
                info.addr_cx = addr;
                parse_arc_table(db_va, aux, len, &info.cx);
            } else if (id_equals(id, "SH0")) info.addr_sh0 = addr;
            else if (id_equals(id, "MC0")) info.addr_mc0 = addr;
            else if (id_equals(id, "ACV")) info.addr_acv = addr;
            else if (id_equals(id, "CN0")) info.addr_cn0 = addr;
        }
    }
    info.valid = (info.gfx.count > 0 && info.mx.count > 0 && info.cx.count > 0);
    if (info.valid) {
        dump_arc("gfx.lvl", info.addr_gfx, info.gfx);
        dump_arc("mx.lvl",  info.addr_mx,  info.mx);
        dump_arc("cx.lvl",  info.addr_cx,  info.cx);
        printf("GkX5xGpu:   bcm SH0=0x%x MC0=0x%x ACV=0x%x CN0=0x%x\n",
               info.addr_sh0, info.addr_mc0, info.addr_acv, info.addr_cn0);
    }
    return info;
}

static uint32_t arc_find_idx(const ArcTable &t, uint32_t level) {
    for (uint32_t i = 0; i < t.count; ++i) if (t.vals[i] >= level) return i;
    return t.count - 1u;
}

static uint32_t build_arc_vote(const ArcTable &pri, const ArcTable &sec, uint32_t level) {
    if (level == 0) return 0u;
    uint32_t pi = arc_find_idx(pri, level);
    uint32_t si = arc_find_idx(sec, pri.vals[pi]);
    return (static_cast<uint32_t>(pri.vals[pi]) << 16) | (si << 8) | pi;
}

// ---------------------------------------------------------------------------
// GMU SMMU Setup (SID 5 / MASK 0x0c00 -> CB4 / SMR[3])
// ---------------------------------------------------------------------------
static void dump_smmu_ro(uintptr_t smmu_va) {
    uint32_t scr0 = rd32(smmu_va, 0x000);
    uint32_t id0  = rd32(smmu_va, 0x020);
    uint32_t id1  = rd32(smmu_va, 0x024);
    uint32_t id2  = rd32(smmu_va, 0x028);
    uint32_t num_cb  = id1 & 0xffu;
    uint32_t num_smr = id0 & 0xffu;
    uint32_t pg_sz   = (id1 >> 31) ? 65536u : 4096u;
    uint32_t npages  = 1u << (((id1 >> 28) & 7u) + 1u);
    printf("GkX5xGpu: SMMU @ 0x%lx sCR0=0x%x IDR0=0x%x IDR1=0x%x IDR2=0x%x (cb=%u smr=%u pg=%u np=%u)\n",
           static_cast<unsigned long>(kPhysSmmu), scr0, id0, id1, id2, num_cb, num_smr, pg_sz, npages);
    uint32_t show = num_smr < 8u ? num_smr : 8u;
    printf("GkX5xGpu: SMMU SMR/S2CR:");
    for (uint32_t i = 0; i < show; ++i) {
        printf(" [%u]=%x/%x", i, rd32(smmu_va, 0x800 + i * 4u), rd32(smmu_va, 0xc00 + i * 4u));
    }
    printf("\n");
}

static void map_smmu_4k_range(uint64_t *l3, uint32_t iova_base, const void *kva_base, uint32_t pages, bool priv) {
    // Matches Linux a6xx_gmu_memory_alloc():
    //   priv=true  (icache/dcache/dummy): AP[2:1]=00 (EL1 R/W/X — required for CM3 instruction fetch!)
    //   priv=false (log/hfi):             AP[2:1]=01 (EL0+EL1 R/W — required for unprivileged HFI/log!)
    uint64_t leaf_flags =
        (1ull << 10) | (2ull << 8) | ((priv ? 0ull : 1ull) << 6) | (0ull << 2) | 0x3ull;
    for (uint32_t p = 0; p < pages; ++p) {
        uint32_t va = iova_base + p * 4096u;
        uint32_t l3_idx = (va >> 12) & 0x1ffu;
        uint64_t pa = kvtophys(reinterpret_cast<uintptr_t>(kva_base) + p * 4096u);
        l3[l3_idx] = (pa & ~0xfffull) | leaf_flags;
    }
}

static bool setup_gmu_smmu(uintptr_t smmu_va, uint32_t *out_cb_off) {
    uint32_t id0 = rd32(smmu_va, 0x020);
    uint32_t id1 = rd32(smmu_va, 0x024);
    uint32_t id2 = rd32(smmu_va, 0x028);

    uint32_t page_shift = (id1 >> 31) ? 16u : 12u;
    uint32_t num_pages  = 1u << (((id1 >> 28) & 7u) + 1u);
    uint32_t stride     = 1u << page_shift;
    uint32_t num_cb     = id1 & 0xffu;
    uint32_t num_smr    = id0 & 0xffu;
    bool exids          = ((id0 >> 8) & 1u) != 0;
    uint32_t pa_code    = (id2 >> 4) & 0xfu;

    if (num_cb < 2 || num_smr < 2 || 2u * num_pages * stride > kSizeSmmu) return false;

    memset(g_smmu_l1, 0, sizeof(g_smmu_l1));
    memset(g_smmu_l2_lo, 0, sizeof(g_smmu_l2_lo));
    memset(g_smmu_l3_lo, 0, sizeof(g_smmu_l3_lo));
    memset(g_smmu_l2_hi, 0, sizeof(g_smmu_l2_hi));
    memset(g_smmu_l3_hi, 0, sizeof(g_smmu_l3_hi));
    memset(g_gmu_icache, 0, sizeof(g_gmu_icache));
    memset(g_gmu_dcache, 0, sizeof(g_gmu_dcache));
    memset(g_gmu_dummy, 0, sizeof(g_gmu_dummy));
    memset(g_gmu_log, 0, sizeof(g_gmu_log));
    memset(g_gmu_hfi, 0, sizeof(g_gmu_hfi));

    uint64_t l1_pa    = kvtophys(reinterpret_cast<uintptr_t>(g_smmu_l1));
    uint64_t l2_lo_pa = kvtophys(reinterpret_cast<uintptr_t>(g_smmu_l2_lo));
    uint64_t l3_lo_pa = kvtophys(reinterpret_cast<uintptr_t>(g_smmu_l3_lo));
    uint64_t l2_hi_pa = kvtophys(reinterpret_cast<uintptr_t>(g_smmu_l2_hi));
    uint64_t l3_hi_pa = kvtophys(reinterpret_cast<uintptr_t>(g_smmu_l3_hi));

    g_smmu_l1[0]       = (l2_lo_pa & ~0xfffull) | 0x3ull;
    g_smmu_l2_lo[0]    = (l3_lo_pa & ~0xfffull) | 0x3ull;
    map_smmu_4k_range(g_smmu_l3_lo, kIovaIcache, g_gmu_icache, 60, true);
    map_smmu_4k_range(g_smmu_l3_lo, kIovaDcache, g_gmu_dcache, 60, true);

    g_smmu_l1[1]       = (l2_hi_pa & ~0xfffull) | 0x3ull;
    g_smmu_l2_hi[0x100]= (l3_hi_pa & ~0xfffull) | 0x3ull;
    map_smmu_4k_range(g_smmu_l3_hi, kIovaDummy, g_gmu_dummy, 1, true);
    map_smmu_4k_range(g_smmu_l3_hi, kIovaLog,   g_gmu_log,   4, false);
    map_smmu_4k_range(g_smmu_l3_hi, kIovaHfi,   g_gmu_hfi,   4, false);

    dcache_civac(g_smmu_l1, sizeof(g_smmu_l1));
    dcache_civac(g_smmu_l2_lo, sizeof(g_smmu_l2_lo));
    dcache_civac(g_smmu_l3_lo, sizeof(g_smmu_l3_lo));
    dcache_civac(g_smmu_l2_hi, sizeof(g_smmu_l2_hi));
    dcache_civac(g_smmu_l3_hi, sizeof(g_smmu_l3_hi));
    dcache_civac(g_gmu_icache, sizeof(g_gmu_icache));
    dcache_civac(g_gmu_dcache, sizeof(g_gmu_dcache));
    dcache_civac(g_gmu_dummy, sizeof(g_gmu_dummy));
    dcache_civac(g_gmu_log, sizeof(g_gmu_log));
    dcache_civac(g_gmu_hfi, sizeof(g_gmu_hfi));

    for (uint32_t p = 0; p < 4; ++p) {
        uint64_t hfi_pa = kvtophys(reinterpret_cast<uintptr_t>(g_gmu_hfi) + p * 4096u);
        g_hfi_io_page[p] = ml_io_map(static_cast<uintptr_t>(hfi_pa), 4096);
        if (!g_hfi_io_page[p]) return false;
    }

    uint32_t chosen_cb  = num_cb - 1u;
    uint32_t chosen_smr = num_smr - 1u;
    static constexpr uint32_t kGmuSid     = 5u;
    static constexpr uint32_t kGmuSidMask = 0x0c00u;
    uint32_t gr1    = stride;
    uint32_t cb_off = (num_pages + chosen_cb) * stride;
    uint32_t asid   = chosen_cb + 1u;

    wr32(smmu_va, cb_off + 0x00, 0);
    wr32(smmu_va, gr1 + 0x800 + chosen_cb * 4u, 1u);
    wr32(smmu_va, gr1 + chosen_cb * 4u, 0x1f300u);
    wr32(smmu_va, cb_off + 0x10, (7u << 15) | (1u << 4) | pa_code);
    wr32(smmu_va, cb_off + 0x30, (2u << 30) | 0x2000u | (64u - 32u) | (1u << 23));
    wr64(smmu_va, cb_off + 0x20, (static_cast<uint64_t>(asid) << 48) | (l1_pa & ~0xfffull));
    wr64(smmu_va, cb_off + 0x28, (static_cast<uint64_t>(asid) << 48));
    wr32(smmu_va, cb_off + 0x38, 0xff44u);
    wr32(smmu_va, cb_off + 0x3c, 0u);
    wr32(smmu_va, cb_off + 0x58, ~0u);
    wr32(smmu_va, cb_off + 0x04, rd32(smmu_va, cb_off + 0x04) & ~2u);
    wr32(smmu_va, cb_off + 0x618, 0u);
    wr32(smmu_va, cb_off + 0x7f0, ~0u);
    for (int i = 0; i < 1000 && (rd32(smmu_va, cb_off + 0x7f4) & 1u); ++i) delay(1);
    wr32(smmu_va, cb_off + 0x00, 0x1027u);

    uint32_t smr_val  = (exids ? 0u : (1u << 31)) | (kGmuSidMask << 16) | kGmuSid;
    uint32_t s2cr_val = (exids ? (1u << 10) : 0u) | chosen_cb;
    wr32(smmu_va, 0x800 + chosen_smr * 4u, smr_val);
    wr32(smmu_va, 0xc00 + chosen_smr * 4u, s2cr_val);

    uint32_t sctlr_rb = rd32(smmu_va, cb_off + 0x00);
    uint32_t smr_rb   = rd32(smmu_va, 0x800 + chosen_smr * 4u);
    uint32_t s2cr_rb  = rd32(smmu_va, 0xc00 + chosen_smr * 4u);
    printf("GkX5xGpu: [M4] GMU SMMU SID=%u/0x%x -> CB%u SMR[%u]=0x%x(rb=0x%x) S2CR=0x%x(rb=0x%x) sctlr=0x%x\n",
           kGmuSid, kGmuSidMask, chosen_cb, chosen_smr, smr_val, smr_rb, s2cr_val, s2cr_rb, sctlr_rb);
    if (out_cb_off) *out_cb_off = cb_off;
    return (sctlr_rb & 1u) != 0;
}

// ---------------------------------------------------------------------------
// Modern HFI Queue Engine (A640 / A680 / A685: queue IDs 0/1/2, 4-dword padded)
// ---------------------------------------------------------------------------
static uint32_t g_hfi_seq = 0;

static void hfi_init_modern() {
    for (uint32_t off = 0; off < 16384u; off += 4u) hfi_wr32(off, 0u);
    hfi_wr32(0,  0u);
    hfi_wr32(4,  168u);
    hfi_wr32(8,  24u >> 2);
    hfi_wr32(12, 48u >> 2);
    hfi_wr32(16, 3u);
    hfi_wr32(20, 3u);
    for (uint32_t q = 0; q < 3; ++q) {
        uint32_t h = 24u + q * 48u;
        uint32_t q_iova = kIovaHfi + (q + 1u) * 4096u;
        hfi_wr32(h +  0, 1u);
        hfi_wr32(h +  4, q_iova);
        hfi_wr32(h +  8, (10u << 8) | q);
        hfi_wr32(h + 12, 4096u >> 2);
        hfi_wr32(h + 16, 0u);
        hfi_wr32(h + 20, 0u);
        hfi_wr32(h + 24, 1u);
        hfi_wr32(h + 28, 1u);
        hfi_wr32(h + 32, 1u);
        hfi_wr32(h + 36, 0u);
        hfi_wr32(h + 40, 0u);
        hfi_wr32(h + 44, 0u);
    }
    g_hfi_seq = 0;
}

static bool hfi_send_modern(uintptr_t gmu_va, uint32_t id, const uint32_t *payload, uint32_t pwords,
                            uint32_t *out_err) {
    if (out_err) *out_err = 0;
    uint32_t seq = (++g_hfi_seq) % 4095u;
    if (seq == 0) seq = (++g_hfi_seq) % 4095u;
    uint32_t dwords = pwords + 1u;
    uint32_t hdr = (seq << 20) | ((dwords & 0xffu) << 8) | (id & 0xffu);

    uint32_t cmd_hdr = 24u, cmd_sz = hfi_rd32(cmd_hdr + 12), widx = hfi_rd32(cmd_hdr + 44);
    hfi_wr32(4096u + widx * 4u, hdr);
    widx = (widx + 1u) % cmd_sz;
    for (uint32_t i = 0; i < pwords; ++i) {
        hfi_wr32(4096u + widx * 4u, payload[i]);
        widx = (widx + 1u) % cmd_sz;
    }
    while (widx & 3u) {
        hfi_wr32(4096u + widx * 4u, 0xfafafafau);
        widx = (widx + 1u) % cmd_sz;
    }
    hfi_wr32(cmd_hdr + 44, widx);
    wr32(gmu_va, kGmuHost2GmuIntrSet * 4u, 1u);

    uint32_t resp_hdr = 24u + 48u, resp_sz = hfi_rd32(resp_hdr + 12);
    for (int tries = 0; tries < 5000; ++tries) {
        uint32_t info = rd32(gmu_va, kGmuGmu2HostIntrInfo * 4u);
        uint32_t r_ridx = hfi_rd32(resp_hdr + 40);
        uint32_t r_widx = hfi_rd32(resp_hdr + 44);
        if ((info & 1u) || (r_ridx != r_widx)) {
            if (info & 1u) wr32(gmu_va, kGmuGmu2HostIntrClr * 4u, 1u);
            while (r_ridx != r_widx) {
                uint32_t pkt_hdr = hfi_rd32(8192u + r_ridx * 4u);
                uint32_t pkt_id  = pkt_hdr & 0xffu;
                uint32_t pkt_dw  = (pkt_hdr >> 8) & 0xffu;
                if (pkt_dw == 0 || pkt_dw > 64) return false;
                uint32_t buf[64];
                for (uint32_t i = 0; i < pkt_dw; ++i) {
                    buf[i] = hfi_rd32(8192u + r_ridx * 4u);
                    r_ridx = (r_ridx + 1u) % resp_sz;
                }
                r_ridx = ((r_ridx + 3u) & ~3u) % resp_sz;
                hfi_wr32(resp_hdr + 40, r_ridx);
                if (pkt_id == 100u) {
                    printf("GkX5xGpu: HFI FW error pkt hdr=0x%x w1=0x%x w2=0x%x\n",
                           pkt_hdr, pkt_dw > 1 ? buf[1] : 0u, pkt_dw > 2 ? buf[2] : 0u);
                    r_widx = hfi_rd32(resp_hdr + 44);
                    continue;
                }
                uint32_t ret_seq = (pkt_dw > 1) ? ((buf[1] >> 20) & 0xfffu) : 0u;
                uint32_t err     = (pkt_dw > 2) ? buf[2] : 0u;
                if (ret_seq == seq) {
                    if (out_err) *out_err = err;
                    return (err == 0);
                }
                r_widx = hfi_rd32(resp_hdr + 44);
            }
        }
        delay(100);
    }
    return false;
}

// ---------------------------------------------------------------------------
// Stage 8: A640/A680 HWCG (49 entries) + A630/A680 CP_PROTECT (32 entries) + hw_init
// Verified verbatim against Linux mainline a6xx_catalog.c + a6xx_gpu.c + a6xx.xml
// ---------------------------------------------------------------------------
static const uint32_t kA640Hwcg[][2] = {
    {0x00b0, 0x02222222}, {0x00b4, 0x02222220}, {0x00b8, 0x00000080}, {0x00bc, 0x0000f3cf}, // SP0
    {0x00c0, 0x02222222}, {0x00c4, 0x22222222}, {0x00c8, 0x22222222}, {0x00cc, 0x00022222}, // TP0 CNTL
    {0x00d0, 0x11111111}, {0x00d4, 0x11111111}, {0x00d8, 0x11111111}, {0x00dc, 0x00011111}, // TP0 DELAY
    {0x00e0, 0x77777777}, {0x00e4, 0x77777777}, {0x00e8, 0x77777777}, {0x00ec, 0x00077777}, // TP0 HYST
    {0x00f0, 0x22222222}, {0x00f4, 0x01002222}, {0x00f8, 0x00002220}, {0x0100, 0x00040f00}, // RB0 / CCU0
    {0x0104, 0x05222022}, {0x0105, 0x00005555}, {0x0106, 0x00000011}, {0x0107, 0x00445044}, // RAC
    {0x0108, 0x04222222}, {0x0111, 0x00002222}, {0x0114, 0x00222222},                       // TSE/VFD/GPC
    {0x0117, 0x00000002}, {0x011b, 0x00002222},                                             // HLSQ
    {0x0109, 0x00004000}, {0x0112, 0x00002222}, {0x0115, 0x00000200}, {0x011c, 0x00000000}, // DELAY
    {0x010a, 0x00000000}, {0x0113, 0x00000000}, {0x0116, 0x04104004}, {0x011d, 0x00000000}, // HYST
    {0x0120, 0x00000222}, {0x0121, 0x00000111}, {0x0122, 0x00000000},                       // TEX_FCHE
    {0x010b, 0x22222222}, {0x0110, 0x00000004}, {0x010f, 0x00000002},                       // UCHE
    {0x0533, 0x00000182}, {0x0044, 0x00000000}, {0x0042, 0x00000000},                       // ISDB/RAC_THR/SP_HYST
    {0x0118, 0x00000222}, {0x0119, 0x00000111}, {0x011a, 0x00000555},                       // GMU_GX
};

static constexpr uint32_t prot_rdonly(uint32_t reg, uint32_t len) { return ((len & 0x3fffu) << 18) | (reg & 0x3ffffu); }
static constexpr uint32_t prot_nordwr(uint32_t reg, uint32_t len) { return (1u << 31) | prot_rdonly(reg, len); }

static constexpr uint32_t kA630Protect[32] = {
    prot_rdonly(0x00000, 0x04ff), prot_rdonly(0x00501, 0x0005), prot_rdonly(0x0050b, 0x02f4), prot_nordwr(0x0050e, 0x0000),
    prot_nordwr(0x00510, 0x0000), prot_nordwr(0x00534, 0x0000), prot_nordwr(0x00800, 0x0082), prot_nordwr(0x008a0, 0x0008),
    prot_nordwr(0x008ab, 0x0024), prot_rdonly(0x008de, 0x00ae), prot_nordwr(0x00900, 0x004d), prot_nordwr(0x0098d, 0x0272),
    prot_nordwr(0x00e00, 0x0001), prot_nordwr(0x00e03, 0x000c), prot_nordwr(0x03c00, 0x00c3), prot_rdonly(0x03cc4, 0x1fff),
    prot_nordwr(0x08630, 0x01cf), prot_nordwr(0x08e00, 0x0000), prot_nordwr(0x08e08, 0x0000), prot_nordwr(0x08e50, 0x001f),
    prot_nordwr(0x09624, 0x01db), prot_nordwr(0x09e70, 0x0001), prot_nordwr(0x09e78, 0x0187), prot_nordwr(0x0a630, 0x01cf),
    prot_nordwr(0x0ae02, 0x0000), prot_nordwr(0x0ae50, 0x032f), prot_nordwr(0x0b604, 0x0000), prot_nordwr(0x0be02, 0x0001),
    prot_nordwr(0x0be20, 0x17df), prot_nordwr(0x0f000, 0x0bff), prot_rdonly(0x0fc00, 0x1fff), prot_nordwr(0x11c00, 0x0000),
};

static void a680_set_hwcg(uintptr_t gmu_va) {
    unsigned on = 1;
    PE_parse_boot_argn("gkx5x-gpu-hwcg", &on, sizeof(on));
    wr32(gmu_va, kGmuAoCgcModeCntl  * 4u, on ? 0x00020202u : 0u);
    wr32(gmu_va, kGmuAoCgcDelayCntl * 4u, on ? 0x00010111u : 0u);
    wr32(gmu_va, kGmuAoCgcHystCntl  * 4u, on ? 0x00005555u : 0u);

    uint32_t sptp = rd32(gmu_va, kGmuGxSptpracClkCtrl * 4u);
    wr32(gmu_va, kGmuGxSptpracClkCtrl * 4u, sptp & ~1u);
    for (const auto &r : kA640Hwcg) gpu_wr(r[0], on ? r[1] : 0u);
    sptp = rd32(gmu_va, kGmuGxSptpracClkCtrl * 4u);
    wr32(gmu_va, kGmuGxSptpracClkCtrl * 4u, sptp | 1u);
    gpu_wr(0x00ae, on ? 0x8aa8aa82u : 0u); // A640/A680 RBBM_CLOCK_CNTL
}

static void a680_hw_init(uintptr_t gmu_va) {
    // Clear GBIF halt (A640/A680 uses GBIF, not VBIF)
    gpu_wr(0x3c45, 0u); (void)gpu_rd(0x3c45); // GBIF_HALT
    gpu_wr(0x0016, 0u); (void)gpu_rd(0x0016); // RBBM_GBIF_HALT

    gpu_wr(0xf803, 0u);                        // RBBM_SECVID_TSB_CNTL
    gpu_wr64(0xf800, 0ull); gpu_wr(0xf802, 0u);// TSB_TRUSTED_BASE, _SIZE

    static const uint32_t kAddrMode[] = {
        0x842, 0xc01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601, 0xe00, 0xae01, 0xb601, 0xf810
    };
    for (uint32_t reg : kAddrMode) gpu_wr(reg, 1u);

    a680_set_hwcg(gmu_va);

    // A640/A680 GBIF client QoS
    gpu_wr(0x0011, 0x3u); // RBBM_GBIF_CLIENT_QOS_CNTL

    gpu_wr(0x050b, 0xffffffffu);              // RBBM_PERFCTR_GPU_BUSY_MASKED
    gpu_wr64(0x0e05, 0x0001ffffffffffc0ull);  // UCHE_WRITE_RANGE_MAX
    gpu_wr64(0x0e09, 0x0001fffffffff000ull);  // UCHE_TRAP_BASE
    gpu_wr64(0x0e07, 0x0001fffffffff000ull);  // UCHE_WRITE_THRU_BASE

    // GMEM 2 MiB at 16 MiB (0x01000000..0x011fffff): clear of NativeAdreno kernel BOs at 0x100000..0x302fff
    gpu_wr64(0x0e0b, 0x01000000ull);
    gpu_wr64(0x0e0d, 0x01000000ull + 0x200000ull - 1ull);

    gpu_wr(0x0e18, 0x804u);      // UCHE_FILTER_CNTL
    gpu_wr(0x0e17, 0x4u);        // UCHE_CACHE_WAYS
    gpu_wr(0x08c2, 0x02000140u); // A640/A680 CP_ROQ_THRESHOLDS_2
    gpu_wr(0x08c1, 0x8040362cu); // A640/A680 CP_ROQ_THRESHOLDS_1
    gpu_wr(0x08c3, 128u);        // CP_MEM_POOL_SIZE
    gpu_wr(0x9e00, 0x00200200u); // A680 PC_DBG_ECO_CNTL (prim_fifo_threshold)
    gpu_wr(0x098d, 1u);          // CP_AHB_CNTL
    gpu_wr(0x0500, 1u);          // RBBM_PERFCTR_CNTL

    // IFPC counter (countable 4 on XOCLK4)
    uint32_t sel1 = rd32(gmu_va, kGmuPwrCtrSelect1 * 4u);
    wr32(gmu_va, kGmuPwrCtrSelect1 * 4u, (sel1 & ~0xffu) | 0x4u);

    gpu_wr(0x08d0, 0u);          // CP_PERFCTR_CP_SEL(0)

    // SC8180X UBWC 3.1 (highest_bank_bit=16 -> hbb=3, amsbc=1, macrotile_mode=1)
    gpu_wr(0x8e08, 0x16u);       // RB_NC_MODE_CNTL: amsbc(1<<4) | hbb_lo(3<<1)
    gpu_wr(0xb604, 0x06u);       // TPL1_NC_MODE_CNTL: hbb_lo(3<<1)
    gpu_wr(0xae02, 0x06u);       // SP_NC_MODE_CNTL: hbb_lo(3<<1)
    gpu_wr(0x0e01, 3u << 21);    // UCHE_MODE_CNTL: hbb_lo(3<<21)
    gpu_wr(0x0534, 1u);          // RBBM_NC_MODE_CNTL: macrotile_mode=1 (8-channel)

    gpu_wr(0x001f, (1u << 30) | 0x1fffffu); // RBBM_INTERFACE_HANG_INT_CNTL
    gpu_wr(0x0e19, (1u << 7) | 1u);         // UCHE_CLIENT_PF

    // GMU busy counter
    wr32(gmu_va, kGmuAoGpuCxBusyMask * 4u, 0xff000000u);
    uint32_t sel0 = rd32(gmu_va, kGmuPwrCtrSelect0 * 4u);
    wr32(gmu_va, kGmuPwrCtrSelect0 * 4u, (sel0 & ~0xffu) | (1u << 5));
    wr32(gmu_va, kGmuPwrCtrEnable * 4u, 1u);

    // A630/A680 CP_PROTECT (32 entries: 0..30 + slot 31 infinite)
    gpu_wr(0x084f, (1u << 0) | (1u << 1) | (1u << 3));
    for (uint32_t i = 0; i < 32; ++i) gpu_wr(0x0850 + i, kA630Protect[i]);

    gpu_wr(0x0038, NativeAdrenoIrq::maskA6xx()); // RBBM_INT_0_MASK = 0x03d0e242
}

// ---------------------------------------------------------------------------
// Stage 9: QCOM SCM SMC + ZAP Shader (qcdxkmsuc8180.mbn, PAS 13 @ 0x98715000)
// ---------------------------------------------------------------------------
struct ScmRes { int64_t a0; uint64_t a1; uint32_t resumes; };

static ScmRes scm_call(uint64_t fn, uint64_t arginfo, uint64_t p0, uint64_t p1, uint64_t p2, uint64_t p3 = 0) {
    const boolean_t was = ml_set_interrupts_enabled(FALSE);
    ScmRes out{ -1000, 0, 0 };
    uint64_t first = fn, a6 = 0;
    for (uint32_t resume = 0, busy = 0; resume < 10000; ) {
        register uint64_t x0 asm("x0") = first;
        register uint64_t x1 asm("x1") = arginfo;
        register uint64_t x2 asm("x2") = p0;
        register uint64_t x3 asm("x3") = p1;
        register uint64_t x4 asm("x4") = p2;
        register uint64_t x5 asm("x5") = p3;
        register uint64_t x6 asm("x6") = a6;
        register uint64_t x7 asm("x7") = 0;
        asm volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                     :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        if (x0 == 1) { first = 1; a6 = x6; ++resume; continue; }
        if (static_cast<int64_t>(x0) == -12 && busy++ < 20) { first = fn; a6 = 0; delay(30000); continue; }
        out = { static_cast<int64_t>(x0), x1, resume };
        break;
    }
    ml_set_interrupts_enabled(was);
    return out;
}

static constexpr uint64_t scm_pil(uint32_t cmd) { return 0x42000000ull | (0x02ull << 8) | cmd; }
static constexpr uint64_t scm_mp(uint32_t cmd)  { return 0x42000000ull | (0x0cull << 8) | cmd; }

static void scm_set_gpu_smmu_aperture(uint32_t cb) {
    ScmRes r = scm_call(scm_mp(0x1b), 4u, 0xffff0000ull | (cb & 0xffu),
                        0xffffffffull, 0xffffffffull, 0xffffffffull);
    native_adreno_cp_aperture[1] = static_cast<uint32_t>(r.a0);
    printf("GkX5xGpu: [M11] CP SMMU aperture(cb=%u) -> a0=%lld a1=0x%llx resumes=%u (probe-only, tableMode=1)\n",
           cb, static_cast<long long>(r.a0), static_cast<unsigned long long>(r.a1), r.resumes);
}

static bool zap_load() {
#if !GKX5X_HAVE_A685_ZAP_FW
    printf("GkX5xGpu: [M9] SKIP qcdxkmsuc8180.mbn not embedded\n");
    return false;
#else
    if (kZapPhys + kZapBytes > vm_first_phys && kZapPhys < vm_last_phys) {
        printf("GkX5xGpu: [M9] FAIL ZAP phys 0x%llx overlaps XNU RAM [0x%llx..0x%llx]\n",
               static_cast<unsigned long long>(kZapPhys),
               static_cast<unsigned long long>(vm_first_phys),
               static_cast<unsigned long long>(vm_last_phys));
        return false;
    }
    const uint8_t *fw = kGkX5xA685ZapFw;
    const uint64_t size = sizeof(kGkX5xA685ZapFw);
    if (size < 52 || fw[0] != 0x7f || fw[1] != 'E' || fw[2] != 'L' || fw[3] != 'F' || fw[4] != 1) return false;
    const uint32_t phoff = le32(fw + 28);
    const unsigned phent = le16(fw + 42), phnum = le16(fw + 44);
    if (phent != 32 || phnum < 2 || phnum > 16 || phoff + uint64_t(phnum) * 32 > size) return false;
    auto ph = [&](unsigned i, unsigned f) { return le32(fw + phoff + i * 32 + f * 4); };

    unsigned hash = 0;
    for (unsigned i = 1; i < phnum && !hash; ++i) if (((ph(i, 6) >> 24) & 7u) == 2u) hash = i;
    if (!hash) { printf("GkX5xGpu: [M9] FAIL no hash phdr\n"); return false; }

    uint64_t lo = ~0ull, hi = 0;
    bool relocate = false;
    for (unsigned i = 0; i < phnum; ++i) {
        if (ph(i, 0) != 1 || ((ph(i, 6) >> 24) & 7u) == 2u || !ph(i, 5)) continue;
        if (ph(i, 6) & (1u << 27)) relocate = true;
        lo = lo < ph(i, 3) ? lo : ph(i, 3);
        uint64_t end = (uint64_t(ph(i, 3)) + ph(i, 5) + 0xfffu) & ~0xfffull;
        hi = hi > end ? hi : end;
    }
    if (lo >= hi || hi - lo > kZapBytes) {
        printf("GkX5xGpu: [M9] FAIL ZAP span 0x%llx > 0x%llx\n",
               static_cast<unsigned long long>(hi - lo), static_cast<unsigned long long>(kZapBytes));
        return false;
    }

    const uint64_t ehdr = ph(0, 4), hashBytes = ph(hash, 4), hashOff = ph(hash, 1);
    const size_t metaBytes = size_t((ehdr + hashBytes + 0xfffu) & ~0xfffull);
    g_zap_meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        metaBytes, 0xFFFFFFF000ULL);
    if (!g_zap_meta || g_zap_meta->prepare() != kIOReturnSuccess) return false;
    uint8_t *meta = static_cast<uint8_t *>(g_zap_meta->getBytesNoCopy());
    const uint64_t metaPhys = g_zap_meta->getPhysicalSegment(0, nullptr);
    memcpy(meta, fw, size_t(ehdr));
    memcpy(meta + ehdr, fw + hashOff, size_t(hashBytes));
    dcache_civac(meta, metaBytes);

    printf("GkX5xGpu: [M9] ZAP init_image pas=%u meta=0x%llx span=0x%llx reloc=%u\n",
           kGpuPasId, static_cast<unsigned long long>(metaPhys),
           static_cast<unsigned long long>(hi - lo), relocate ? 1u : 0u);
    ScmRes r = scm_call(scm_pil(0x01), 2u | (2u << 6), kGpuPasId, metaPhys, 0);
    printf("GkX5xGpu: [M9]   init_image -> a0=%lld a1=0x%llx resumes=%u\n",
           static_cast<long long>(r.a0), static_cast<unsigned long long>(r.a1), r.resumes);
    if (r.a0 || r.a1) return false;

    if (relocate) {
        r = scm_call(scm_pil(0x02), 3u, kGpuPasId, kZapPhys, hi - lo);
        printf("GkX5xGpu: [M9]   mem_setup(0x%llx, 0x%llx) -> a0=%lld a1=0x%llx\n",
               static_cast<unsigned long long>(kZapPhys), static_cast<unsigned long long>(hi - lo),
               static_cast<long long>(r.a0), static_cast<unsigned long long>(r.a1));
        if (r.a0 || r.a1) return false;
    }

    uintptr_t zap_va = ml_io_map(static_cast<uintptr_t>(kZapPhys), static_cast<size_t>(kZapBytes));
    if (!zap_va) return false;
    volatile uint8_t *region = reinterpret_cast<volatile uint8_t *>(zap_va);
    const uint64_t base = relocate ? lo : kZapPhys;
    for (unsigned i = 0; i < phnum; ++i) {
        if (ph(i, 0) != 1 || ((ph(i, 6) >> 24) & 7u) == 2u || !ph(i, 5)) continue;
        uint64_t at = uint64_t(ph(i, 3)) - base, file = ph(i, 4), mem = ph(i, 5), off = ph(i, 1);
        for (uint64_t b = 0; b < file; ++b) region[at + b] = fw[off + b];
        for (uint64_t b = file; b < mem; ++b) region[at + b] = 0;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    r = scm_call(scm_pil(0x05), 1u, kGpuPasId, 0, 0);
    printf("GkX5xGpu: [M9]   auth_and_reset -> a0=%lld a1=0x%llx resumes=%u\n",
           static_cast<long long>(r.a0), static_cast<unsigned long long>(r.a1), r.resumes);
    return (r.a0 == 0 && r.a1 == 0);
#endif
}

// ---------------------------------------------------------------------------
// Stage 10: GPU Interrupt Handler (GIC_SPI 300 / INTID 332)
// ---------------------------------------------------------------------------
static void gpu_irq(void *) {
    uint32_t st = gpu_rd(0x201);
    if (st) gpu_wr(0x037, st);
    g_irq_repeat = (st == g_irq_last && !(st & (1u << 20))) ? (g_irq_repeat + 1u) : 0u;
    g_irq_last = st;
    g_irq_seen = g_irq_seen | st;
    g_irq_count = g_irq_count + 1u;
    if (g_irq_repeat > 100000u) {
        gpu_wr(0x038, 0u);
        g_irq_masked = 1u;
    }
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&g_irq_count)));
}

// ---------------------------------------------------------------------------
// Stage 11: IO-Coherence Probe + User-Client IB Self-Test
// ---------------------------------------------------------------------------
static IOReturn uc_call(IOUserClient *uc, uint32_t method, const void *in, void *out) {
    IOExternalMethodArguments a{};
    a.version = kIOExternalMethodArgumentsCurrentVersion;
    a.selector = method;
    size_t is = NativeAdrenoUserClient::inputSize(method);
    size_t os = NativeAdrenoUserClient::outputSize(method);
    a.structureInput = is ? in : nullptr;
    a.structureInputSize = static_cast<uint32_t>(is);
    a.structureOutput = os ? out : nullptr;
    a.structureOutputSize = static_cast<uint32_t>(os);
    return uc->externalMethod(method, &a, nullptr, nullptr, nullptr);
}

static bool uc_selftest(IOService *svc, const NativeAdrenoAbiDeviceInfo &expected) {
    IOUserClient *uc = nullptr;
    IOReturn rc = svc->newUserClient(kernel_task, nullptr, 0x4147u /* NativeAdrenoPluginOpenType */, nullptr, &uc);
    if (rc != kIOReturnSuccess || !uc) {
        printf("GkX5xGpu: [M11] uc open failed rc=0x%x\n", static_cast<unsigned>(rc));
        return false;
    }
    NativeAdrenoAbiParams params{};
    NativeAdrenoAbiDeviceInfo info{};
    rc = uc_call(uc, NativeAdrenoMethodQuery, nullptr, &params);
    IOReturn rc2 = uc_call(uc, NativeAdrenoMethodGetDeviceInfo, nullptr, &info);
    printf("GkX5xGpu: [M11] uc query rc=0x%x(abi=%u flags=0x%x in=%u out=%u) devinfo rc=0x%x(chip=0x%x flags=0x%x gmem=0x%x@0x%llx hbb=%u)\n",
           static_cast<unsigned>(rc), params.abi_version, params.flags, params.input_bits, params.output_bits,
           static_cast<unsigned>(rc2), info.chip_id, info.flags, info.gmem_bytes,
           static_cast<unsigned long long>(info.gmem_base), info.highest_bank_bit);

    NativeAdrenoAbiBoAlloc alloc{ 4096, 12, 0 };
    NativeAdrenoAbiBoAllocReply ib{}, tgt{};
    bool ok = (rc == kIOReturnSuccess && rc2 == kIOReturnSuccess &&
               info.chip_id == expected.chip_id &&
               uc_call(uc, NativeAdrenoMethodBoAlloc, &alloc, &ib) == kIOReturnSuccess &&
               uc_call(uc, NativeAdrenoMethodBoAlloc, &alloc, &tgt) == kIOReturnSuccess);

    const uint64_t ib_iova  = 0x20004000ull;
    const uint64_t tgt_iova = 0x20005000ull;
    NativeAdrenoAbiBoMap m_ib{ ib.handle, ib_iova, 1, 0, 2, 0 };
    NativeAdrenoAbiBoMap m_tgt{ tgt.handle, tgt_iova, 3, 0, 2, 0 };
    NativeAdrenoAbiBoMapReply mr{};
    NativeAdrenoAbiBoCpuMap cm_ib{ ib.handle }, cm_tgt{ tgt.handle };
    NativeAdrenoAbiBoCpuMapReply cr_ib{}, cr_tgt{};

    if (ok) {
        ok = (uc_call(uc, NativeAdrenoMethodBoMap, &m_ib, &mr) == kIOReturnSuccess &&
              uc_call(uc, NativeAdrenoMethodBoMap, &m_tgt, &mr) == kIOReturnSuccess &&
              uc_call(uc, NativeAdrenoMethodBoCpuMap, &cm_ib, &cr_ib) == kIOReturnSuccess &&
              uc_call(uc, NativeAdrenoMethodBoCpuMap, &cm_tgt, &cr_tgt) == kIOReturnSuccess);
    }

    IOMemoryDescriptor *desc[2] = {};
    IOMemoryMap *maps[2] = {};
    if (ok) {
        const uint32_t toks[2] = { cr_ib.token, cr_tgt.token };
        for (int i = 0; i < 2; ++i) {
            IOOptionBits opt = 0;
            if (uc->clientMemoryForType(toks[i], &opt, &desc[i]) != kIOReturnSuccess || !desc[i]) { ok = false; break; }
            maps[i] = desc[i]->createMappingInTask(kernel_task, 0, opt);
            if (!maps[i]) { ok = false; break; }
        }
    }

    int matched = 0;
    if (ok) {
        volatile uint32_t *iw = reinterpret_cast<volatile uint32_t *>(maps[0]->getVirtualAddress());
        volatile uint32_t *tw = reinterpret_cast<volatile uint32_t *>(maps[1]->getVirtualAddress());
        for (uint32_t i = 0; i < 16; ++i) tw[i] = 0xdeadbeefu;
        const uint32_t vals[3] = { 0x0badc0deu, 0xfeed0685u, 0x600d0685u };
        uint32_t words[12] = {};
        bool built = true;
        for (unsigned i = 0; i < 3; ++i) {
            built = built && (AdrenoPM4Type7(0x3d, 3, &words[i * 4]) == AdrenoPM4Success);
            words[i * 4 + 1] = static_cast<uint32_t>(tgt_iova + i * 4);
            words[i * 4 + 2] = static_cast<uint32_t>((tgt_iova + i * 4) >> 32);
            words[i * 4 + 3] = vals[i];
        }
        for (unsigned i = 0; i < 12; ++i) iw[i] = words[i];
        __asm__ volatile("dsb sy" ::: "memory");

        NativeAdrenoAbiSubmit sub{};
        sub.buffer_count = 1;
        sub.buffers[0] = { ib.handle, ib_iova, sizeof(words) };
        NativeAdrenoAbiSubmitReply sr{};
        IOReturn s_rc = built ? uc_call(uc, NativeAdrenoMethodSubmit, &sub, &sr) : kIOReturnError;
        IOReturn w_rc = kIOReturnNotReady;
        if (s_rc == kIOReturnSuccess) {
            NativeAdrenoAbiWaitFence wf{ sr.fence, 1000000000ull };
            w_rc = uc_call(uc, NativeAdrenoMethodWaitFence, &wf, nullptr);
        }
        __asm__ volatile("dsb sy" ::: "memory");
        matched = (tw[0] == vals[0]) + (tw[1] == vals[1]) + (tw[2] == vals[2]);
        NativeAdrenoAbiTimestamp ts{};
        (void)uc_call(uc, NativeAdrenoMethodGetTimestamp, nullptr, &ts);
        printf("GkX5xGpu: [M11] IB selftest submit=0x%x(fence=%llu) wait=0x%x matched=%d/3 tgt=[0x%x,0x%x,0x%x] ts=%llu\n",
               static_cast<unsigned>(s_rc), static_cast<unsigned long long>(sr.fence),
               static_cast<unsigned>(w_rc), matched, tw[0], tw[1], tw[2],
               static_cast<unsigned long long>(ts.ticks));
        ok = (s_rc == kIOReturnSuccess && w_rc == kIOReturnSuccess && matched == 3);
    }

    for (int i = 0; i < 2; ++i) {
        if (maps[i]) maps[i]->release();
        if (desc[i]) desc[i]->release();
    }
    uc->clientClose();
    uc->release();
    return ok;
}

static bool coherence_probe(NativeAdrenoVm *vm, unsigned output_bits) {
    NativeAdrenoMemory mem;
    if (mem.allocate(4096, output_bits, true, 4096) != kIOReturnSuccess ||
        !mem.mapping() || !mem.spanCount()) {
        printf("GkX5xGpu: [M11] COH probe alloc failed\n");
        return false;
    }
    const uint64_t pa = mem.spans()[0].physical;
    volatile uint32_t *cached = reinterpret_cast<volatile uint32_t *>(mem.mapping());
    cached[0] = 0x11110685u;
    cached[1] = 0x22220685u;
    cached[2] = 0x33330685u;
    __asm__ volatile("dsb ish" ::: "memory");

    constexpr uint64_t kCohIova = 0x18000000ull;
    uint64_t mh = 0;
    IOReturn mrc = vm->map(&mem, 0, kCohIova, 3u, 1u, 3u, &mh);
    if (mrc != kIOReturnSuccess) {
        printf("GkX5xGpu: [M11] COH probe map failed rc=0x%x\n", static_cast<unsigned>(mrc));
        mem.release();
        return false;
    }

    IOMemoryMap *uc_map = nullptr;
    volatile uint32_t *dram = nullptr;
    if (IODeviceMemory *dm = IODeviceMemory::withRange(pa, 4096)) {
        uc_map = dm->map(kIOMapAnywhere | kIOMapWriteCombineCache);
        dm->release();
        if (uc_map) dram = reinterpret_cast<volatile uint32_t *>(uc_map->getVirtualAddress());
    }

    volatile uint32_t warm = cached[2];
    (void)warm;
    cached[0] = 0xCAFE0685u;
    __asm__ volatile("dsb ish" ::: "memory");

    uint32_t pkts[10] = {};
    bool built = (AdrenoPM4Type7(0x73, 5, &pkts[0]) == AdrenoPM4Success &&
                  AdrenoPM4Type7(0x3d, 3, &pkts[6]) == AdrenoPM4Success);
    pkts[1] = 0u;
    pkts[2] = static_cast<uint32_t>(kCohIova + 4u);
    pkts[3] = static_cast<uint32_t>((kCohIova + 4u) >> 32);
    pkts[4] = static_cast<uint32_t>(kCohIova + 0u);
    pkts[5] = static_cast<uint32_t>((kCohIova + 0u) >> 32);
    pkts[7] = static_cast<uint32_t>(kCohIova + 8u);
    pkts[8] = static_cast<uint32_t>((kCohIova + 8u) >> 32);
    pkts[9] = 0xBEEF0685u;

    uint32_t fence = 0, seen = 0;
    IOReturn src = built ? g_ring->submit(pkts, 10, &fence) : kIOReturnError;
    IOReturn wrc = (src == kIOReturnSuccess) ? g_ring->wait(fence, &g_rclock, 200000, &seen) : src;
    __asm__ volatile("dmb ish" ::: "memory");

    const uint32_t c1 = cached[1];
    const uint32_t c2 = cached[2];
    const uint32_t d0 = dram ? dram[0] : 0u;
    const uint32_t d1 = dram ? dram[1] : 0u;
    const uint32_t d2 = dram ? dram[2] : 0u;
    const bool ok = (wrc == kIOReturnSuccess && c1 == 0xCAFE0685u && c2 == 0xBEEF0685u);

    printf("GkX5xGpu: [M11] COH probe rc=0x%x/0x%x c1=0x%x(want 0xcafe0685) c2=0x%x(want 0xbeef0685) dram=[0x%x,0x%x,0x%x] -> %s\n",
           static_cast<unsigned>(src), static_cast<unsigned>(wrc),
           c1, c2, d0, d1, d2, ok ? "COHERENT" : "NON-COHERENT");

    if (uc_map) uc_map->release();
    (void)vm->unmap(mh);
    (void)mem.release();
    return ok;
}

// ---------------------------------------------------------------------------
// Stage 12: Load IOGPUFamily + Register AGXAccelerator (IOAcceleratorES)
// ---------------------------------------------------------------------------
static bool register_metal_accelerator() {
    kern_return_t kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGPUFamily");
    if (kr != KERN_SUCCESS) {
        printf("GkX5xGpu: [M12] FAIL load IOGPUFamily kr=0x%x\n", static_cast<unsigned>(kr));
        return false;
    }
    const OSSymbol *sym = OSSymbol::withCString("IOAcceleratorES");
    const OSMetaClass *parent = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
    OSSafeReleaseNULL(sym);
    if (!parent || parent->getClassSize() != 136) {
        printf("GkX5xGpu: [M12] FAIL IOAcceleratorES parent=%p sz=%u\n",
               parent, parent ? parent->getClassSize() : 0u);
        return false;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { printf("GkX5xGpu: [M12] FAIL preModLoad\n"); return false; }
    native_adreno_accelerator_static_init();
    IOReturn post = OSMetaClass::postModLoad(handle);
    if (post != kIOReturnSuccess || native_adreno_accelerator_instance_size() != 136) {
        printf("GkX5xGpu: [M12] FAIL postModLoad=0x%x sz=%u\n",
               static_cast<unsigned>(post), native_adreno_accelerator_instance_size());
        return false;
    }
    IOService *accel = native_adreno_accelerator_allocate();
    if (!accel || !accel->init()) {
        if (accel) accel->release();
        printf("GkX5xGpu: [M12] FAIL AGXAccelerator alloc/init\n");
        return false;
    }
    accel->setProperty("MetalPluginName", "NativeAdrenoMetal");
    accel->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
    accel->setProperty("IOGLBundleName", "AppleMetalOpenGLRenderer");
    accel->setProperty("NativeSandboxGrantProcess", "*");
    if (!accel->attach(IOService::getPlatform())) {
        accel->release();
        printf("GkX5xGpu: [M12] FAIL AGXAccelerator attach\n");
        return false;
    }
    accel->registerService();
    printf("GkX5xGpu: [M12] AGXAccelerator (IOAcceleratorES, size=136) REGISTERED!\n");
    return true;
}

// ---------------------------------------------------------------------------
// Main Staged Bring-up (M1 .. M12)
// ---------------------------------------------------------------------------
static void run_probe(uint32_t mode) {
    printf("GkX5xGpu: === Adreno 685 (SC8180XP) bring-up start (mode=%u, gmu=%u sqe=%u zap=%u) ===\n",
           mode,
           static_cast<unsigned>(GKX5X_HAVE_A640_GMU_FW ? sizeof(kGkX5xA640GmuFw) : 0u),
           static_cast<unsigned>(GKX5X_HAVE_A630_SQE_FW ? sizeof(kGkX5xA630SqeFw) : 0u),
           static_cast<unsigned>(GKX5X_HAVE_A685_ZAP_FW ? sizeof(kGkX5xA685ZapFw) : 0u));

    uintptr_t gcc_va   = ml_io_map(kPhysGcc,   kSizeGcc);
    uintptr_t gpucc_va = ml_io_map(kPhysGpucc, kSizeGpucc);
    uintptr_t db_va    = ml_io_map(kPhysCmdDb, kSizeCmdDb);
    if (!gcc_va || !gpucc_va || !db_va) {
        printf("GkX5xGpu: map GCC/GPUCC/cmd-db failed (%lx/%lx/%lx)\n",
               (unsigned long)gcc_va, (unsigned long)gpucc_va, (unsigned long)db_va);
        return;
    }

    // ---- Stage 1: Read-Only Survey ----
    uint32_t cfg_ahb = rd32(gcc_va, kGccGpuCfgAhb);
    printf("GkX5xGpu: [M1] GCC cfg_ahb(0x71004)=0x%x\n", cfg_ahb);
    CmdDbInfo db = parse_cmd_db(db_va);
    printf("GkX5xGpu: [M1] cmd-db valid=%u\n", db.valid ? 1u : 0u);
    if (mode < 2) return;

    // ---- Stage 2: Enable GCC_GPU_CFG_AHB + GPU_CX_GDSC + SMMU ----
    if (!(cfg_ahb & 1u)) {
        wr32(gcc_va, kGccGpuCfgAhb, cfg_ahb | 1u);
        for (int i = 0; i < 100 && (rd32(gcc_va, kGccGpuCfgAhb) & (1u << 31)); ++i) delay(5);
    }
    uint32_t cx_gdscr = rd32(gpucc_va, kGpuccCxGdscr);
    uint32_t cx_hwctrl = rd32(gpucc_va, kGpuccCxGdsHwCtrl);
    if (!(cx_gdscr & (1u << 31)) && !(cx_hwctrl & (1u << 31))) {
        wr32(gpucc_va, kGpuccCxGdscr, cx_gdscr & ~1u);
        delay(1);
        for (int i = 0; i < 500; ++i) {
            cx_hwctrl = rd32(gpucc_va, kGpuccCxGdsHwCtrl);
            cx_gdscr  = rd32(gpucc_va, kGpuccCxGdscr);
            if ((cx_hwctrl & (1u << 31)) || (cx_gdscr & (1u << 31))) break;
            delay(10);
        }
    }
    if (!((cx_gdscr & (1u << 31)) || (cx_hwctrl & (1u << 31)))) {
        printf("GkX5xGpu: [M2] FAIL gpu_cx_gdsc (0x%x / 0x%x)\n", cx_gdscr, cx_hwctrl);
        return;
    }
    uintptr_t smmu_va = ml_io_map(kPhysSmmu, kSizeSmmu);
    if (!smmu_va) return;
    g_smmu_va = smmu_va;
    printf("GkX5xGpu: [M2] CX ON (cx_gdscr=0x%x ahb=0x%x)\n", cx_gdscr, rd32(gpucc_va, kGpuccAhbClk));
    dump_smmu_ro(smmu_va);
    if (mode < 3) return;

    // ---- Stage 3: Enable GMU 200 MHz clock + GMU/RSCC ----
    auto rcg2_set = [&](uint32_t rcgr, uint32_t sel, uint32_t hid) -> bool {
        uint32_t cmd = rd32(gpucc_va, rcgr);
        wr32(gpucc_va, rcgr, cmd | (1u << 1));
        bool ok = false;
        for (int i = 0; i < 500; ++i) {
            cmd = rd32(gpucc_va, rcgr);
            if (!(cmd & (1u << 31))) { ok = true; break; }
            delay(1);
        }
        if (!ok) return false;
        uint32_t cfg = rd32(gpucc_va, rcgr + 4);
        cfg = (cfg & ~0x71fu) | ((sel & 7u) << 8) | (hid & 0x1fu);
        wr32(gpucc_va, rcgr + 4, cfg);
        cmd = rd32(gpucc_va, rcgr);
        wr32(gpucc_va, rcgr, cmd | 1u);
        ok = false;
        for (int i = 0; i < 500; ++i) {
            cmd = rd32(gpucc_va, rcgr);
            if (!(cmd & 1u)) { ok = true; break; }
            delay(1);
        }
        if (!ok) return false;
        wr32(gpucc_va, rcgr, cmd & ~(1u << 1));
        return true;
    };

    bool rcg_ok = rcg2_set(kGpuccGmuRcgr, 6u, 2u);
    if (!rcg_ok) rcg_ok = rcg2_set(kGpuccGmuRcgr, 0u, 0u);
    uint32_t cx_gmu = rd32(gpucc_va, kGpuccCxGmuClk);
    cx_gmu = (cx_gmu & ~0xff0u) | (0xfu << 8) | (0xfu << 4);
    wr32(gpucc_va, kGpuccCxGmuClk, cx_gmu | 1u);
    wr32(gpucc_va, kGpuccCxoClk, rd32(gpucc_va, kGpuccCxoClk) | 1u);
    bool gmu_clk_ok = false;
    for (int i = 0; i < 500; ++i) {
        if ((rd32(gpucc_va, kGpuccCxGmuClk) & (1u << 31)) == 0) { gmu_clk_ok = true; break; }
        delay(1);
    }
    printf("GkX5xGpu: [M3] rcg_ok=%u gmu_clk_ok=%u cx_gmu=0x%x\n",
           rcg_ok ? 1u : 0u, gmu_clk_ok ? 1u : 0u, rd32(gpucc_va, kGpuccCxGmuClk));
    if (!gmu_clk_ok) return;

    uintptr_t gmu_va = ml_io_map(kPhysGmu, kSizeGmu);
    if (!gmu_va) return;
    g_gmu_va = gmu_va;
    uintptr_t rscc_va = gmu_va + 0x23000ul;
    if (mode < 4) return;

    // ---- Stage 4: GMU SMMU + PDC + RSCC + a640_gmu.bin + CM3 boot ----
#if !GKX5X_HAVE_A640_GMU_FW
    printf("GkX5xGpu: [M4] SKIP a640_gmu.bin not embedded\n");
    return;
#else
    uint32_t gmu_cb_off = 0;
    if (!setup_gmu_smmu(smmu_va, &gmu_cb_off)) {
        printf("GkX5xGpu: [M4] FAIL GMU SMMU\n");
        flush_log();
        return;
    }
    hfi_init_modern();

    uintptr_t pdc_va    = ml_io_map(kPhysPdc,    kSizePdc);
    uintptr_t pdcseq_va = ml_io_map(kPhysPdcSeq, kSizePdcSeq);
    if (!pdc_va || !pdcseq_va) {
        printf("GkX5xGpu: [M4] FAIL map PDC\n");
        flush_log();
        return;
    }

    wr32(gmu_va, kGmuAoHostIntrClr * 4u, ~0u);
    wr32(gmu_va, kGmuAoHostIntrMask * 4u, ~0x29u);
    wr32(gmu_va, kGmuGmu2HostIntrClr * 4u, ~0u);

    wr32(rscc_va, kRsccRscStatus0Drv0 * 4u, 1u << 24);
    wr32(rscc_va, kRsccPdcSlaveIdDrv0 * 4u, 1u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Data + 0) * 4u, 0u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Addr + 0) * 4u, 0u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Data + 2) * 4u, 0u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Addr + 2) * 4u, 0u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Data + 4) * 4u, 0x80000000u);
    wr32(rscc_va, (kRsccHiddenTcsCmd0Addr + 4) * 4u, 0u);
    wr32(rscc_va, kRsccOverrideStartAddr * 4u, 0u);
    wr32(rscc_va, kRsccPdcSeqStartAddr * 4u, 0x4520u);
    wr32(rscc_va, kRsccPdcMatchValueLo * 4u, 0x4510u);
    wr32(rscc_va, kRsccPdcMatchValueHi * 4u, 0x4514u);

    static const uint32_t kA6xxRsccSeq[5] = { 0xa7a506a0u, 0xa1e6a6e7u, 0xa2e081e1u, 0xe9a982e2u, 0x0020e8a8u };
    for (uint32_t i = 0; i < 5; ++i) wr32(rscc_va, (kRsccSeqMem0Drv0 + i) * 4u, kA6xxRsccSeq[i]);

    static const uint32_t kA6xxPdcSeq[5] = { 0xfebea1e1u, 0xa5a4a3a2u, 0x8382a6e0u, 0xbce3e284u, 0x002081fcu };
    for (uint32_t i = 0; i < 5; ++i) wr32(pdcseq_va, i * 4u, kA6xxPdcSeq[i]);

    static constexpr uint32_t kPdcAddrOff = 0x30090u;
    wr32(pdc_va, kPdcGpuTcs1CmdEnable * 4u, 7u);
    wr32(pdc_va, kPdcGpuTcs1CmdWait * 4u, 0u);
    wr32(pdc_va, kPdcGpuTcs1Control * 4u, 0u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Msgid + 0) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Addr  + 0) * 4u, 0x30010u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Data  + 0) * 4u, 1u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Msgid + 4) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Addr  + 4) * 4u, 0x30000u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Data  + 4) * 4u, 0u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Msgid + 8) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Addr  + 8) * 4u, kPdcAddrOff);
    wr32(pdc_va, (kPdcGpuTcs1Cmd0Data  + 8) * 4u, 0u);

    wr32(pdc_va, kPdcGpuTcs3CmdEnable * 4u, 7u);
    wr32(pdc_va, kPdcGpuTcs3CmdWait * 4u, 0u);
    wr32(pdc_va, kPdcGpuTcs3Control * 4u, 0u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Msgid + 0) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Addr  + 0) * 4u, 0x30010u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Data  + 0) * 4u, 2u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Msgid + 4) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Addr  + 4) * 4u, 0x30000u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Data  + 4) * 4u, 3u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Msgid + 8) * 4u, 0x10108u);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Addr  + 8) * 4u, kPdcAddrOff);
    wr32(pdc_va, (kPdcGpuTcs3Cmd0Data  + 8) * 4u, 3u);
    wr32(pdc_va, kPdcGpuSeqStartAddr * 4u, 0u);
    wr32(pdc_va, kPdcGpuEnablePdc * 4u, 0x80000001u);

    wr32(gmu_va, kGmuRsccControlReq * 4u, 1u);
    for (int i = 0; i < 100 && !(rd32(rscc_va, kRsccRscStatus0Drv0 * 4u) & (1u << 16)); ++i) delay(100);
    wr32(gmu_va, kGmuRsccControlReq * 4u, 0u);

    wr32(gmu_va, kGmuGeneral7 * 4u, 1u);
    wr32(gmu_va, kGmuRsccControlReq * 4u, 1u << 1);
    bool rsc_ok = false;
    for (int i = 0; i < 100; ++i) {
        if (rd32(gmu_va, kGmuRsccControlAck * 4u) & (1u << 1)) { rsc_ok = true; break; }
        delay(100);
    }
    for (int i = 0; i < 100 && rsc_ok && rd32(rscc_va, kRsccSeqBusyDrv0 * 4u) != 0; ++i) delay(100);
    wr32(gmu_va, kGmuRsccControlReq * 4u, 0u);
    if (!rsc_ok) {
        printf("GkX5xGpu: [M4] FAIL RSCC wakeup\n");
        flush_log();
        return;
    }

    uint32_t blks_loaded = 0, blks_unmapped = 0;
    for (size_t off = 0; off + 16 <= sizeof(kGkX5xA640GmuFw); ) {
        uint32_t baddr = le32(kGkX5xA640GmuFw + off + 0);
        uint32_t bsize = le32(kGkX5xA640GmuFw + off + 4);
        const uint8_t *bdata = kGkX5xA640GmuFw + off + 16;
        if (off + 16 + bsize > sizeof(kGkX5xA640GmuFw)) break;
        if (bsize > 0) {
            if (baddr < 0x4000u && baddr + bsize <= 0x4000u) {
                uint32_t roff = baddr >> 2;
                for (uint32_t i = 0; i < bsize / 4u; ++i)
                    wr32(gmu_va, (kGmuCm3ItcmStart + roff + i) * 4u, le32(bdata + i * 4u));
                blks_loaded++;
            } else if (baddr >= 0x40000u && baddr + bsize <= 0x44000u) {
                uint32_t roff = (baddr - 0x40000u) >> 2;
                for (uint32_t i = 0; i < bsize / 4u; ++i)
                    wr32(gmu_va, (kGmuCm3DtcmStart + roff + i) * 4u, le32(bdata + i * 4u));
                blks_loaded++;
            } else if (baddr >= kIovaIcache && baddr + bsize <= kIovaIcache + kCacheBytes) {
                memcpy(g_gmu_icache + (baddr - kIovaIcache), bdata, bsize);
                blks_loaded++;
            } else if (baddr >= kIovaDcache && baddr + bsize <= kIovaDcache + kCacheBytes) {
                memcpy(g_gmu_dcache + (baddr - kIovaDcache), bdata, bsize);
                blks_loaded++;
            } else {
                blks_unmapped++;
            }
        }
        off += 16u + bsize;
    }
    dcache_civac(g_gmu_icache, sizeof(g_gmu_icache));
    dcache_civac(g_gmu_dcache, sizeof(g_gmu_dcache));

    static constexpr uint32_t kChipIdA680 = 0x06080001u;
    uint32_t gmu_chipid = (kChipIdA680 & 0xffff0000u) | ((kChipIdA680 << 4) & 0xf000u) | ((kChipIdA680 << 8) & 0x0f00u);
    wr32(gmu_va, kGmuCm3FwInitResult * 4u, 0u);
    wr32(gmu_va, kGmuCm3BootConfig * 4u, 0x02u);
    wr32(gmu_va, kGmuHfiQtblAddr * 4u, kIovaHfi);
    wr32(gmu_va, kGmuHfiQtblInfo * 4u, 1u);
    wr32(gmu_va, kGmuAhbFenceRange0 * 4u, (1u << 31) | (0xau << 18) | 0xa0u);
    wr32(gmu_va, kGmuCm3Cfg * 4u, 0x4052u);
    wr32(gmu_va, kGmuHfiSfrAddr * 4u, gmu_chipid);
    wr32(gmu_va, kGmuPwrColCpMsg * 4u, kIovaLog | (16384u / 4096u - 1u));
    wr32(gmu_va, kGmuSysBusConfig * 4u, 1u);
    wr32(gmu_va, kGmuIcacheConfig * 4u, 1u);
    wr32(gmu_va, kGmuDcacheConfig * 4u, 1u);
    wr32(gmu_va, kGmuPwrColInterFrameCtrl * 4u, 0x9c40400u);
    wr32(gmu_va, kGmuRpmhCtrl * 4u, rd32(gmu_va, kGmuRpmhCtrl * 4u) | 0x00000f11u);

    uint32_t fw_ver = rd32(gmu_va, kGmuCoreFwVersion * 4u);
    uint32_t ready_mask = (fw_ver <= 0x20010004u) ? 0xffffffffu : 0x1ffu;
    uint32_t ready_val  = (fw_ver <= 0x20010004u) ? 0xbabefaceu : 0x100u;
    wr32(gmu_va, kGmuCm3Sysreset * 4u, 1u);
    wr32(gmu_va, kGmuPwrColCpResp * 4u, 0u);
    wr32(gmu_va, kGmuCm3Sysreset * 4u, 0u);

    bool cm3_ok = false;
    for (int i = 0; i < 1000; ++i) {
        if ((rd32(gmu_va, kGmuCm3FwInitResult * 4u) & ready_mask) == ready_val) { cm3_ok = true; break; }
        delay(100);
    }
    uint32_t init_res = rd32(gmu_va, kGmuCm3FwInitResult * 4u);
    printf("GkX5xGpu: [M4] CM3 boot ok=%u blks=%u/%u fw_ver=0x%x init_res=0x%x cb4_fsr=0x%x\n",
           cm3_ok ? 1u : 0u, blks_loaded, blks_unmapped, fw_ver, init_res, rd32(smmu_va, gmu_cb_off + 0x58));
    flush_log();
    if (!cm3_ok) { wr32(gmu_va, kGmuCm3Sysreset * 4u, 1u); return; }
    if (mode < 5) return;

    // ---- Stage 5: Modern HFI Startup (PERF_TABLE, BW_TABLE, CORE_FW_START, START) ----
    if (!db.valid) return;
    wr32(gmu_va, kGmuHfiCtrlInit * 4u, 1u);
    bool hfi_up = false;
    for (int i = 0; i < 100; ++i) {
        if (rd32(gmu_va, kGmuHfiCtrlStatus * 4u) & 1u) { hfi_up = true; break; }
        delay(100);
    }
    if (!hfi_up) { printf("GkX5xGpu: [M5] FAIL HFI_CTRL_STATUS=0x%x\n", rd32(gmu_va, kGmuHfiCtrlStatus * 4u)); return; }

    static const uint32_t kGpuFreqKhz[8] = { 0u, 177000u, 256000u, 315000u, 405000u, 461000u, 500000u, 514000u };
    static const uint32_t kGpuLvl[8]     = { 0u, 64u, 128u, 192u, 256u, 320u, 384u, 416u };
    static const uint32_t kGmuFreqKhz[3] = { 0u, 200000u, 500000u };
    static const uint32_t kGmuLvl[3]     = { 0u, 48u, 192u };

    uint32_t perf[58];
    memset(perf, 0, sizeof(perf));
    perf[0] = 8u;
    perf[1] = 3u;
    for (uint32_t i = 0; i < 8; ++i) {
        perf[2 + 3 * i + 0] = build_arc_vote(db.gfx, db.mx, kGpuLvl[i]);
        perf[2 + 3 * i + 1] = 0xffffffffu;
        perf[2 + 3 * i + 2] = kGpuFreqKhz[i];
    }
    for (uint32_t i = 0; i < 3; ++i) {
        perf[50 + 2 * i + 0] = build_arc_vote(db.cx, db.mx, kGmuLvl[i]);
        perf[50 + 2 * i + 1] = kGmuFreqKhz[i];
    }

    uint32_t bw[159];
    memset(bw, 0, sizeof(bw));
    bw[0] = 1u;
    bw[1] = 3u;
    bw[2] = 3u;
    bw[3] = 0x01u;
    bw[4] = 0x01u;
    bw[5] = 0x50034u; bw[6] = 0x5007cu; bw[7] = 0x5004cu;
    bw[11] = 0x40000000u; bw[12] = 0x00000000u; bw[13] = 0x40000000u;
    bw[17] = 0x60000001u; bw[18] = 0x20000001u; bw[19] = 0x60000001u;
    bw[23] = 0x50000u; bw[24] = 0x5003cu; bw[25] = 0x5000cu;
    bw[31] = 0x40000000u; bw[32] = 0x40000000u; bw[33] = 0x40000000u;

    uint32_t core_start[1] = { 0u };
    uint32_t err = 0;
    bool ok_p = hfi_send_modern(gmu_va, 4u,  perf,       58u, &err);
    bool ok_b = ok_p && hfi_send_modern(gmu_va, 3u,  bw,        159u, &err);
    bool ok_c = ok_b && hfi_send_modern(gmu_va, 14u, core_start,  1u, &err);
    bool ok_s = ok_c && hfi_send_modern(gmu_va, 10u, nullptr,     0u, &err);
    printf("GkX5xGpu: [M5] Modern HFI perf=%u bw=%u core=%u start=%u err=0x%x\n",
           ok_p ? 1u : 0u, ok_b ? 1u : 0u, ok_c ? 1u : 0u, ok_s ? 1u : 0u, err);
    flush_log();
    if (!ok_s) return;
    if (mode < 6) return;

    // ---- Stage 6: Vote GX freq (514 MHz) + Modern OOB_GPU_SET + Read GPU RBBM_STATUS ----
    unsigned perf_idx = 7u;
    PE_parse_boot_argn("gkx5x-gpu-perf", &perf_idx, sizeof(perf_idx));
    if (perf_idx < 1u || perf_idx > 7u) perf_idx = 7u;
    uint32_t vote[3] = { 1u /* blocking */, perf_idx, 0u /* bw 0 */ };
    bool ok_v = hfi_send_modern(gmu_va, 30u, vote, 3u, &err);

    // Modern OOB_GPU_SET (set_new=30, ack_new=31) — kept asserted so GX remains ON
    wr32(gmu_va, kGmuHost2GmuIntrSet * 4u, 1u << 30);
    bool oob_ok = false;
    for (int i = 0; i < 200; ++i) {
        if (rd32(gmu_va, kGmuGmu2HostIntrInfo * 4u) & (1u << 31)) { oob_ok = true; break; }
        delay(100);
    }
    wr32(gmu_va, kGmuGmu2HostIntrClr * 4u, 1u << 31);

    uint32_t gx_gdscr = rd32(gpucc_va, kGpuccGxGdscr);
    uint32_t pll0_l   = rd32(gpucc_va, kGpuccPll0LVal) & 0xffu;
    uint32_t sptp_st  = rd32(gmu_va, kGmuSptpracPwrClkStatus * 4u);
    uint32_t rbbm_st  = 0xdeadbeefu;
    if (oob_ok && (gx_gdscr & (1u << 31))) {
        g_gpu_va = ml_io_map(kPhysGpu, kSizeGpu);
        if (g_gpu_va) rbbm_st = gpu_rd(0x0210u);
    }
    printf("GkX5xGpu: [M6] GX vote=%u(idx=%u err=0x%x) oob=%u gx_gdscr=0x%x sptp=0x%x pll0_l=%u RBBM_STATUS=0x%x!\n",
           ok_v ? 1u : 0u, perf_idx, err, oob_ok ? 1u : 0u, gx_gdscr, sptp_st, pll0_l, rbbm_st);
    flush_log();
    if (!oob_ok || !g_gpu_va) return;
    if (mode < 7) return;

    // ---- Stage 7: GPU SMMU Context (CB0, ASID 1, SMR[0], SID 0 / MASK 0x0c01) ----
    unsigned wc = 1;
    PE_parse_boot_argn("gkx5x-gpu-wc", &wc, sizeof(wc));
    native_adreno_wc_enabled = wc ? 1u : 0u;
    native_adreno_owned_coherent = 0u;

    uint32_t smr0  = rd32(smmu_va, 0x800);
    uint32_t s2cr0 = rd32(smmu_va, 0xc00);
    if ((smr0 & (1u << 31)) == 0 || (s2cr0 & (3u << 16)) == (2u << 16)) {
        wr32(smmu_va, 0x800, 0u);
        wr32(smmu_va, 0xc00, 0x00020000u);
    }

    const unsigned gpu_slots[1] = { 0u };
    const unsigned gpu_sids[1]  = { 0u };
    NativeAdrenoGmuContextReport gpu_ctx{};
    IOReturn ctx_rc = NativeAdrenoGpuContextBringupRoutes(
        reinterpret_cast<volatile uint8_t *>(smmu_va), kSizeSmmu,
        /*bank=*/0u, /*asid=*/1u, gpu_slots, gpu_sids, 1u, nullptr, &gpu_ctx);

    uint32_t id1 = rd32(smmu_va, 0x24);
    uint32_t cb0_off = (1u << (((id1 >> 28) & 7u) + 1u)) * (1u << ((id1 >> 31) ? 16u : 12u));
    uint32_t actlr = 0;
    if (ctx_rc == kIOReturnSuccess) {
        actlr = rd32(smmu_va, cb0_off + 0x04);
        wr32(smmu_va, cb0_off + 0x04, actlr & ~2u);
        wr32(smmu_va, cb0_off + 0x618, 0u);
        wr32(smmu_va, cb0_off + 0x7f0, 0u);
        for (int i = 0; i < 1000 && (rd32(smmu_va, cb0_off + 0x7f4) & 1u); ++i) delay(1);
    }
    printf("GkX5xGpu: [M7] GPUCTX rc=0x%x step=%u prog=%u route=%u routes=%u smr0=0x%x in=%u out=%u ttbr0=0x%llx actlr=0x%x\n",
           static_cast<unsigned>(ctx_rc), gpu_ctx.step, gpu_ctx.program_status, gpu_ctx.route_status,
           gpu_ctx.routes_verified, rd32(smmu_va, 0x800), NativeAdrenoGpuContextInputBits(), gpu_ctx.output_bits,
           static_cast<unsigned long long>(gpu_ctx.ttbr0), actlr);
    flush_log();
    if (ctx_rc != kIOReturnSuccess) return;
    if (mode < 8) return;

    // ---- Stage 8: A680 hw_init + a630_sqe.fw + Ring 0 + CP_ME_INIT + CP_MEM_WRITE ----
#if !GKX5X_HAVE_A630_SQE_FW
    printf("GkX5xGpu: [M8] SKIP a630_sqe.fw not embedded\n");
    return;
#else
    if (NativeAdrenoGpuContextBuffers(g_nb) != kIOReturnSuccess) {
        printf("GkX5xGpu: [M8] FAIL NativeAdrenoGpuContextBuffers\n");
        flush_log();
        return;
    }
    for (unsigned i = 0; i < 5; ++i) {
        IODeviceMemory *m = IODeviceMemory::withRange(g_nb[i].physical, g_nb[i].bytes);
        if (m) {
            g_nb_maps[i] = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | kIOMapWriteCombineCache), OSNoRetain);
            m->release();
        }
        if (!g_nb_maps[i]) { printf("GkX5xGpu: [M8] FAIL map kernel BO %u\n", i); flush_log(); return; }
        g_nb_cpu[i] = reinterpret_cast<volatile uint8_t *>(g_nb_maps[i]->getVirtualAddress());
    }

    const uint32_t sqe_bytes = sizeof(kGkX5xA630SqeFw) - 4u;
    if (sqe_bytes > g_nb[0].bytes) { printf("GkX5xGpu: [M8] FAIL sqe too large\n"); flush_log(); return; }
    for (uint32_t i = 0; i < sqe_bytes; ++i) g_nb_cpu[0][i] = kGkX5xA630SqeFw[4 + i];
    __asm__ volatile("dsb sy" ::: "memory");

    a680_hw_init(gmu_va);
    gpu_wr64(0x0830, g_nb[0].iova); // CP_SQE_INSTR_BASE

    g_ring   = new NativeAdrenoRing;
    g_cpinit = new NativeAdrenoCpInit;
    if (!g_ring || !g_cpinit || g_ring->setGeneration(6) != kIOReturnSuccess) {
        printf("GkX5xGpu: [M8] FAIL ring alloc/gen6\n");
        flush_log();
        return;
    }
    IOReturn r_rc = g_ring->attach(&g_rio, &g_rcache,
                                   const_cast<uint8_t *>(g_nb_cpu[1]), g_nb[1].bytes, g_nb[1].iova,
                                   const_cast<uint8_t *>(g_nb_cpu[2]), g_nb[2].bytes, g_nb[2].iova);
    if (r_rc != kIOReturnSuccess) { printf("GkX5xGpu: [M8] FAIL ring attach 0x%x\n", static_cast<unsigned>(r_rc)); flush_log(); return; }

    gpu_wr(0x0808, 1u); // CP_SQE_CNTL: start SQE microcode!

    NativeAdrenoCpInitConfig cp_cfg{ g_nb[0].iova, 0, 1 };
    cp_cfg.generation = 6;
    uint32_t fence = 0, seen = 0;
    IOReturn ci_rc = g_cpinit->run(&g_rio, g_ring, &cp_cfg, &fence);
    IOReturn cw_rc = (ci_rc == kIOReturnSuccess) ? g_ring->wait(fence, &g_rclock, 200000, &seen) : ci_rc;

    volatile uint32_t *scratch = reinterpret_cast<volatile uint32_t *>(g_nb_cpu[4]);
    scratch[0] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t mw_words[4] = {};
    IOReturn mw_rc = kIOReturnNotReady;
    if (cw_rc == kIOReturnSuccess && AdrenoPM4Type7(0x3d, 3, &mw_words[0]) == AdrenoPM4Success) {
        mw_words[1] = static_cast<uint32_t>(g_nb[4].iova);
        mw_words[2] = static_cast<uint32_t>(g_nb[4].iova >> 32);
        mw_words[3] = 0xA685C0DEu;
        if (g_ring->submit(mw_words, 4, &fence) == kIOReturnSuccess) {
            mw_rc = g_ring->wait(fence, &g_rclock, 200000, &seen);
        }
    }
    __asm__ volatile("dmb ld" ::: "memory");
    uint32_t marker = scratch[0];
    printf("GkX5xGpu: [M8] CP sqe=%uB init=0x%x wait=0x%x(f=%u) memwr=0x%x marker=0x%08x rbbm=0x%x rptr=%x/%x hwflt=0x%x cpint=0x%x cb0fsr=0x%x\n",
           sqe_bytes, static_cast<unsigned>(ci_rc), static_cast<unsigned>(cw_rc), seen,
           static_cast<unsigned>(mw_rc), marker, gpu_rd(0x210), gpu_rd(0x806), gpu_rd(0x807),
           gpu_rd(0x821), gpu_rd(0x823), rd32(smmu_va, cb0_off + 0x58));
    flush_log();
    if (mw_rc != kIOReturnSuccess || marker != 0xA685C0DEu) return;
    if (mode < 9) return;

    // ---- Stage 9: ZAP Shader + CP_SET_SECURE_MODE(0) ----
    unsigned zap_mode = 1; // 1=PAS13+secure0, 0=secure0 only, 2=skip both
    PE_parse_boot_argn("gkx5x-gpu-zap", &zap_mode, sizeof(zap_mode));
    printf("GkX5xGpu: [M9] zap_mode=%u trust_cntl_before=0x%x\n", zap_mode, gpu_rd(0xf400));
    flush_log();
    if (zap_mode == 1) {
        if (!zap_load()) {
            printf("GkX5xGpu: [M9] FAIL zap_load\n");
            flush_log();
            return;
        }
    }
    if (zap_mode == 0 || zap_mode == 1) {
        uint32_t sec_words[2] = {};
        if (AdrenoPM4Type7(0x66, 1, &sec_words[0]) != AdrenoPM4Success ||
            g_ring->submit(sec_words, 2, &fence) != kIOReturnSuccess) {
            printf("GkX5xGpu: [M9] FAIL CP_SET_SECURE_MODE submit\n");
            flush_log();
            return;
        }
        IOReturn sw_rc = g_ring->wait(fence, &g_rclock, 200000, &seen);
        printf("GkX5xGpu: [M9] CP_SET_SECURE_MODE(0) wait=0x%x trust_cntl_after=0x%x\n",
               static_cast<unsigned>(sw_rc), gpu_rd(0xf400));
        flush_log();
        if (sw_rc != kIOReturnSuccess) return;
    }
    if (mode < 10) return;

    // ---- Stage 10: GPU IRQ (GIC_SPI 300 / INTID 332) ----
    uint32_t irq_rb = 0;
    uint64_t irq_router = ~0ull;
    IOReturn irq_rc = armcpu_spi_attach(kGpuSpiIntid, false, gpu_irq, nullptr, &irq_rb, &irq_router);
    g_irq_attached = (irq_rc == kIOReturnSuccess);
    delay(20000);
    uint32_t cnt_before = g_irq_count;
    uint32_t nop = 0;
    bool nop_ok = (AdrenoPM4Type7(0x10, 0, &nop) == AdrenoPM4Success &&
                   g_ring->submit(&nop, 1, &fence) == kIOReturnSuccess &&
                   g_ring->wait(fence, &g_rclock, 200000, &seen) == kIOReturnSuccess);
    delay(20000);
    printf("GkX5xGpu: [M10] IRQ(intid=%u) rc=0x%x rb=0x%x router=0x%llx cnt=%u->%u nop=%u seen=0x%x\n",
           kGpuSpiIntid, static_cast<unsigned>(irq_rc), irq_rb,
           static_cast<unsigned long long>(irq_router), cnt_before, g_irq_count,
           nop_ok ? 1u : 0u, g_irq_seen);
    flush_log();
    if (!g_irq_attached || !nop_ok) return;
    if (mode < 11) return;

    // ---- Stage 11: IO-coherence probe + native_adreno_publish (A680/685 DeviceInfo) + UserClient IB Self-Test ----
    NativeAdrenoVm *vm = NativeAdrenoGpuContextVm();
    g_submit = new NativeAdrenoSubmit;
    g_timer  = new NativeAdrenoTimer;
    if (!vm || !g_submit || !g_timer) { printf("GkX5xGpu: [M11] alloc submit/timer failed\n"); flush_log(); return; }

    unsigned coh_arg = 1; // 1=auto via HW probe, 2=force on, 0=off
    PE_parse_boot_argn("gkx5x-gpu-coh", &coh_arg, sizeof(coh_arg));
    bool coh_hw = (coh_arg == 1) ? coherence_probe(vm, gpu_ctx.output_bits) : false;
    bool coh_on = (coh_arg == 2) || (coh_arg == 1 && coh_hw);
    native_adreno_io_coherent = coh_on ? 1u : 0u;
    unsigned owned_coh = 1;
    PE_parse_boot_argn("gpu-owned-coherent", &owned_coh, sizeof(owned_coh));
    native_adreno_owned_coherent = (coh_on && owned_coh) ? 1u : 0u;

    const uint32_t gpu_input_bits = NativeAdrenoGpuContextInputBits();
    const uint64_t client_va_size = (gpu_input_bits > 32u && gpu_input_bits <= 48u)
        ? ((UINT64_C(1) << gpu_input_bits) - GpuClientVaStart) : 0ull;

    static NativeAdrenoAbiDeviceInfo kA685DevInfo = {
        0x06080001u,            // chip_id: Adreno 680/685 (SC8180XP)
        0x00200000u,            // gmem_bytes: 2 MiB
        0x01000000ull,          // gmem_base: 16 MiB (matches UCHE_GMEM_RANGE_MIN)
        0x0001fffffffff000ull,  // uche_trap_base
        GpuClientVaStart,       // va_start
        0ull,                   // va_size (populated below)
        16u,                    // highest_bank_bit (SC8180X UBWC 3.1)
        6u,                     // ubwc_swizzle (lvl2+lvl3)
        1u,                     // macrotile_mode (8-channel on SC8180X)
        3u,                     // ubwc_version (UBWC 3.0/3.1)
        NativeAdrenoDeviceClientIova,
        0u
    };
    kA685DevInfo.va_size = client_va_size;
    kA685DevInfo.flags = NativeAdrenoDeviceClientIova | (coh_on ? NativeAdrenoDeviceCachedCoherent : 0u);
    printf("GkX5xGpu: [M11] coh_arg=%u hw=%u -> io_coherent=%u owned_coherent=%u dev_flags=0x%x va=[0x%llx,+0x%llx]\n",
           coh_arg, coh_hw ? 1u : 0u, native_adreno_io_coherent, native_adreno_owned_coherent, kA685DevInfo.flags,
           static_cast<unsigned long long>(kA685DevInfo.va_start),
           static_cast<unsigned long long>(kA685DevInfo.va_size));

    scm_set_gpu_smmu_aperture(0u);

    IOReturn sub_rc = g_submit->attach(vm, g_ring);
    IOReturn tim_rc = g_timer->attach(&g_tio, NativeAdrenoTimeCp);
    IOReturn pub_rc = native_adreno_publish(vm, g_submit, g_ring, &g_rclock,
                                            tim_rc == kIOReturnSuccess ? g_timer : nullptr,
                                            &kA685DevInfo,
                                            gpu_input_bits, gpu_ctx.output_bits);
    printf("GkX5xGpu: [M11] publish sub=0x%x tim=0x%x pub=0x%x\n",
           static_cast<unsigned>(sub_rc), static_cast<unsigned>(tim_rc), static_cast<unsigned>(pub_rc));
    flush_log();
    if (sub_rc != kIOReturnSuccess || pub_rc != kIOReturnSuccess) return;

    IOService *svc = native_adreno_published_service();
    if (svc) {
        bool uc_ok = uc_selftest(svc, kA685DevInfo);
        printf("GkX5xGpu: [M11] uc_selftest=%s\n", uc_ok ? "PASS" : "FAIL");
        flush_log();
    }
    if (mode < 12) return;

    // ---- Stage 12: Register AGXAccelerator (IOAcceleratorES / IOGPUFamily) ----
    if (register_metal_accelerator()) {
        printf("GkX5xGpu: === PHASE 3 KERNEL COMPLETE! Adreno 685 + IOGPUFamily READY ===\n");
    }
    flush_log();
#endif // GKX5X_HAVE_A630_SQE_FW
#endif // GKX5X_HAVE_A640_GMU_FW
}

} // namespace gkx5x_gpu

extern "C" void gkx5x_gpu_probe_boot(void) {
    uint32_t mode = 0;
    if (PE_parse_boot_argn("gkx5x-gpu", &mode, sizeof(mode)) && mode > 0) {
        gkx5x_gpu::run_probe(mode);
    }
}
