// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 685 (SC8180XP / A680-family, HUAWEI MateBook E Go / GK-X5X) staged GPU bring-up.
// Gated strictly by boot-arg `gkx5x-gpu=<level>` (default 0 = completely inactive).
//
// Stage 1 (verified on HW): Read-only GCC_GPU_CFG_AHB + AOP cmd-db @ 0x85f20000 + GPUCC @ 0x02c90000.
// Stage 2 (verified on HW): Enable GPU_CX_GDSC (0x106c) + dump GPU SMMU @ 0x02ca0000 (cb=5, smr=4).
// Stage 3 (verified on HW): Enable GMU 200 MHz clock + dump GMU @ 0x02c6a000 + RSCC.
// Stage 4: GMU SMMU (SID 5, SMR[3] -> CB4, icache/dcache/log/hfi) + PDC (0x0b290000/0x0b490000) +
//          RSCC init + a640_gmu.bin block load + CM3 boot.
// Stage 5: Modern HFI startup handshake (PERF_TABLE, BW_TABLE, CORE_FW_START, START).
// Stage 6: GX rail ON (HFI GX_BW_PERF_VOTE + modern OOB_GPU_SET) + GPU RBBM_STATUS live read!

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <pexpert/pexpert.h>
#include "GkX5xA685Fw.h"

extern "C" {
uintptr_t ml_io_map(uintptr_t phys_addr, size_t size);
uint64_t kvtophys(uintptr_t addr);
int printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void delay(int usec);
void gkx5x_bootlog_flush_sync(void) __attribute__((weak_import));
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

// GCC offsets (gcc-sc8180x.c)
static constexpr uint32_t kGccGpuCfgAhb      = 0x71004;
static constexpr uint32_t kGccGpuMemnocGfx   = 0x7100c;
static constexpr uint32_t kGccGpuSnocDvmGfx  = 0x71018;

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
static constexpr uint32_t kGmuPwrColInterFrameCtrl = 0x50c0;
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
static constexpr uint32_t kGmuAoHostIntrMask       = 0x9306;
static constexpr uint32_t kGmuRsccControlReq       = 0x9307;
static constexpr uint32_t kGmuRsccControlAck       = 0x9308;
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

static inline uint32_t hfi_rd32(uint32_t byte_off) {
    return rd32(g_hfi_io_page[byte_off >> 12], byte_off & 0xfffu);
}

static inline void hfi_wr32(uint32_t byte_off, uint32_t val) {
    wr32(g_hfi_io_page[byte_off >> 12], byte_off & 0xfffu, val);
}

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

    // Low VA [0x00000000..0x001fffff]: icache @ 0x04000 (60p, PRIV), dcache @ 0x44000 (60p, PRIV)
    g_smmu_l1[0]       = (l2_lo_pa & ~0xfffull) | 0x3ull;
    g_smmu_l2_lo[0]    = (l3_lo_pa & ~0xfffull) | 0x3ull;
    map_smmu_4k_range(g_smmu_l3_lo, kIovaIcache, g_gmu_icache, 60, true);
    map_smmu_4k_range(g_smmu_l3_lo, kIovaDcache, g_gmu_dcache, 60, true);

    // High VA [0x60000000..0x601fffff]: dummy @ 0x60000000 (1p, PRIV), log @ 0x60008000 (4p, USER), hfi @ 0x6000c000 (4p, USER)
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

    // Use top bank (CB4) & top SMR (SMR[3]) for GMU SID 5, leaving CB0 & SMR[0] free for GPU!
    uint32_t chosen_cb  = num_cb - 1u;
    uint32_t chosen_smr = num_smr - 1u;
    static constexpr uint32_t kGmuSid = 5u;
    uint32_t gr1    = stride;
    uint32_t cb_off = (num_pages + chosen_cb) * stride;
    uint32_t asid   = chosen_cb + 1u;

    wr32(smmu_va, cb_off + 0x00, 0);
    wr32(smmu_va, gr1 + 0x800 + chosen_cb * 4u, 1u); // CBAR: S1
    wr32(smmu_va, gr1 + chosen_cb * 4u, 0x1f300u);   // CBA2R: VA64
    wr32(smmu_va, cb_off + 0x10, (7u << 15) | (1u << 4) | pa_code); // TCR2
    wr32(smmu_va, cb_off + 0x30, (2u << 30) | 0x2000u | (64u - 32u) | (1u << 23)); // TCR (32b IOVA)
    wr64(smmu_va, cb_off + 0x20, (static_cast<uint64_t>(asid) << 48) | (l1_pa & ~0xfffull));
    wr64(smmu_va, cb_off + 0x28, (static_cast<uint64_t>(asid) << 48));
    wr32(smmu_va, cb_off + 0x38, 0xff44u); // MAIR0: attr0=nGnRnE / NC
    wr32(smmu_va, cb_off + 0x3c, 0u);
    wr32(smmu_va, cb_off + 0x58, ~0u);
    // ARM MMU-500 errata 841119/826419: clear ACTLR.CPRE (bit 1) before enabling CB4
    wr32(smmu_va, cb_off + 0x04, rd32(smmu_va, cb_off + 0x04) & ~2u);
    wr32(smmu_va, cb_off + 0x618, 0u);
    wr32(smmu_va, cb_off + 0x7f0, ~0u);
    for (int i = 0; i < 1000 && (rd32(smmu_va, cb_off + 0x7f4) & 1u); ++i) delay(1);
    wr32(smmu_va, cb_off + 0x00, 0x1027u); // SCTLR: M | CFCFG | CFRE | HUPCF | S1_ASIDPNE (CFIE=0 so faults log FSR instead of EL2 reset)

    // SC8180X DTSI: gmu iommus = <&adreno_smmu 5 0xc00> (MASK=0x0c00 matches SIDs 0x005/0x405/0x805/0xc05!)
    static constexpr uint32_t kGmuSidMask = 0x0c00u;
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
        hfi_wr32(h +  8, (10u << 8) | q); // modern IDs: 0=CMD, 1=RESP, 2=DBG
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
    uintptr_t rscc_va = gmu_va + 0x23000ul;
    if (mode < 4) return;

    // ---- Stage 4: GMU SMMU + PDC (0x0b290000/0x0b490000) + RSCC + a640_gmu.bin + CM3 boot ----
#if !GKX5X_HAVE_A640_GMU_FW
    printf("GkX5xGpu: [M4] SKIP a640_gmu.bin not embedded\n");
    return;
#else
    // Read-only inspect GCC GPU clock block 0x71000..0x71018 (do NOT blindly write unverified offsets!)
    printf("GkX5xGpu: [M4.1] GCC 0x71000=%x 0x71004=%x 0x71008=%x 0x7100c=%x 0x71018=%x\n",
           rd32(gcc_va, 0x71000), rd32(gcc_va, 0x71004), rd32(gcc_va, 0x71008),
           rd32(gcc_va, 0x7100c), rd32(gcc_va, 0x71018));
    flush_log();

    printf("GkX5xGpu: [M4.2] configuring GMU SMMU (SID 5 -> CB4/SMR[3])...\n");
    flush_log();
    uint32_t gmu_cb_off = 0;
    if (!setup_gmu_smmu(smmu_va, &gmu_cb_off)) {
        printf("GkX5xGpu: [M4.2] FAIL GMU SMMU\n");
        flush_log();
        return;
    }
    hfi_init_modern();
    printf("GkX5xGpu: [M4.3] GMU SMMU + HFI rings ready; mapping PDC 0x%lx / 0x%lx...\n",
           static_cast<unsigned long>(kPhysPdc), static_cast<unsigned long>(kPhysPdcSeq));
    flush_log();

    uintptr_t pdc_va    = ml_io_map(kPhysPdc,    kSizePdc);
    uintptr_t pdcseq_va = ml_io_map(kPhysPdcSeq, kSizePdcSeq);
    if (!pdc_va || !pdcseq_va) {
        printf("GkX5xGpu: [M4.3] FAIL map PDC\n");
        flush_log();
        return;
    }

    wr32(gmu_va, kGmuAoHostIntrClr * 4u, ~0u);
    wr32(gmu_va, kGmuAoHostIntrMask * 4u, ~0x29u);
    wr32(gmu_va, kGmuGmu2HostIntrClr * 4u, ~0u);

    printf("GkX5xGpu: [M4.4] programming RSCC...\n");
    flush_log();
    // RSCC init (exact Linux a6xx_gmu_rpmh_init for A640/A680)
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

    printf("GkX5xGpu: [M4.5a] programming PDC_SEQ (0x%lx)...\n",
           static_cast<unsigned long>(kPhysPdcSeq));
    flush_log();
    // PDC sequencer uCode + TCS1/TCS3 (pdc_address_offset = 0x30090 for A640/A680 family!)
    static const uint32_t kA6xxPdcSeq[5] = { 0xfebea1e1u, 0xa5a4a3a2u, 0x8382a6e0u, 0xbce3e284u, 0x002081fcu };
    for (uint32_t i = 0; i < 5; ++i) wr32(pdcseq_va, i * 4u, kA6xxPdcSeq[i]);

    printf("GkX5xGpu: [M4.5b] programming PDC (0x%lx)...\n",
           static_cast<unsigned long>(kPhysPdc));
    flush_log();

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

    printf("GkX5xGpu: [M4.6] PDC programmed, waking RSCC...\n");
    flush_log();

    // RSCC handshake + wakeup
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
        printf("GkX5xGpu: [M4.6] FAIL RSCC wakeup (ack=0x%x st0=0x%x)\n",
               rd32(gmu_va, kGmuRsccControlAck * 4u), rd32(rscc_va, kRsccRscStatus0Drv0 * 4u));
        flush_log();
        return;
    }
    printf("GkX5xGpu: [M4.7] RSCC awake, loading a640_gmu.bin...\n");
    flush_log();

    // Load a640_gmu.bin block_header format into ITCM, DTCM, icache, dcache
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
    printf("GkX5xGpu: [M4.8] a640_gmu loaded (blks=%u/%u fw_ver=0x%x), releasing CM3...\n",
           blks_loaded, blks_unmapped, fw_ver);
    flush_log();
    wr32(gmu_va, kGmuCm3Sysreset * 4u, 1u);
    wr32(gmu_va, kGmuPwrColCpResp * 4u, 0u);
    wr32(gmu_va, kGmuCm3Sysreset * 4u, 0u);

    bool cm3_ok = false;
    for (int i = 0; i < 1000; ++i) {
        if ((rd32(gmu_va, kGmuCm3FwInitResult * 4u) & ready_mask) == ready_val) { cm3_ok = true; break; }
        delay(100);
    }
    uint32_t init_res = rd32(gmu_va, kGmuCm3FwInitResult * 4u);
    uint32_t cb4_fsr  = rd32(smmu_va, gmu_cb_off + 0x58);
    uint64_t cb4_far  = static_cast<uint64_t>(rd32(smmu_va, gmu_cb_off + 0x60))
                      | (static_cast<uint64_t>(rd32(smmu_va, gmu_cb_off + 0x64)) << 32);
    uint32_t gfsr     = rd32(smmu_va, 0x048);
    uint32_t gfsynr1  = rd32(smmu_va, 0x054);
    printf("GkX5xGpu: [M4] CM3 boot ok=%u blks=%u/%u fw_ver=0x%x init_res=0x%x cb4_fsr=0x%x far=0x%llx gfsr=0x%x syn1=0x%x\n",
           cm3_ok ? 1u : 0u, blks_loaded, blks_unmapped, fw_ver, init_res, cb4_fsr,
           static_cast<unsigned long long>(cb4_far), gfsr, gfsynr1);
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

    // SC8180X GPU & GMU OPP tables (from sc8180x.dtsi)
    static const uint32_t kGpuFreqKhz[8] = { 0u, 177000u, 256000u, 315000u, 405000u, 461000u, 500000u, 514000u };
    static const uint32_t kGpuLvl[8]     = { 0u, 64u, 128u, 192u, 256u, 320u, 384u, 416u };
    static const uint32_t kGmuFreqKhz[3] = { 0u, 200000u, 500000u };
    static const uint32_t kGmuLvl[3]     = { 0u, 48u, 192u };

    // Modern PERF_TABLE payload: 58 dwords (2 + 16*3 + 4*2)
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

    // Modern BW_TABLE payload: 159 dwords (exact a640_build_bw_table)
    uint32_t bw[159];
    memset(bw, 0, sizeof(bw));
    bw[0] = 1u;   // bw_level_num
    bw[1] = 3u;   // cnoc_cmds_num
    bw[2] = 3u;   // ddr_cmds_num
    bw[3] = 0x01u;// cnoc_wait_bitmask
    bw[4] = 0x01u;// ddr_wait_bitmask
    bw[5] = 0x50034u; bw[6] = 0x5007cu; bw[7] = 0x5004cu; // cnoc addrs
    bw[11] = 0x40000000u; bw[12] = 0x00000000u; bw[13] = 0x40000000u; // cnoc data[0]
    bw[17] = 0x60000001u; bw[18] = 0x20000001u; bw[19] = 0x60000001u; // cnoc data[1]
    bw[23] = 0x50000u; bw[24] = 0x5003cu; bw[25] = 0x5000cu; // ddr addrs (MC0, SH0, ACV!)
    bw[31] = 0x40000000u; bw[32] = 0x40000000u; bw[33] = 0x40000000u; // ddr data[0]

    uint32_t core_start[1] = { 0u };
    uint32_t err = 0;
    bool ok_p = hfi_send_modern(gmu_va, 4u,  perf,       58u, &err);
    bool ok_b = ok_p && hfi_send_modern(gmu_va, 3u,  bw,        159u, &err);
    bool ok_c = ok_b && hfi_send_modern(gmu_va, 14u, core_start,  1u, &err);
    bool ok_s = ok_c && hfi_send_modern(gmu_va, 10u, nullptr,     0u, &err);
    printf("GkX5xGpu: [M5] Modern HFI perf=%u bw=%u core=%u start=%u err=0x%x\n",
           ok_p ? 1u : 0u, ok_b ? 1u : 0u, ok_c ? 1u : 0u, ok_s ? 1u : 0u, err);
    if (!ok_s) {
        uint32_t cb4_fsr2 = rd32(smmu_va, gmu_cb_off + 0x58);
        uint64_t cb4_far2 = static_cast<uint64_t>(rd32(smmu_va, gmu_cb_off + 0x60))
                          | (static_cast<uint64_t>(rd32(smmu_va, gmu_cb_off + 0x64)) << 32);
        printf("GkX5xGpu: [M5-DBG] cmd=%u/%u resp=%u/%u dbg=%u/%u intr=0x%x ao=0x%x hfi_st=0x%x cb4_fsr=0x%x far=0x%llx\n",
               hfi_rd32(24u + 40u), hfi_rd32(24u + 44u),
               hfi_rd32(72u + 40u), hfi_rd32(72u + 44u),
               hfi_rd32(120u + 40u), hfi_rd32(120u + 44u),
               rd32(gmu_va, kGmuGmu2HostIntrInfo * 4u),
               rd32(gmu_va, 0x9305u * 4u),
               rd32(gmu_va, kGmuHfiCtrlStatus * 4u),
               cb4_fsr2, static_cast<unsigned long long>(cb4_far2));
        printf("GkX5xGpu: [M5-DBG] resp0..3=%x %x %x %x dbg0..3=%x %x %x %x\n",
               hfi_rd32(8192u + 0u), hfi_rd32(8192u + 4u), hfi_rd32(8192u + 8u), hfi_rd32(8192u + 12u),
               hfi_rd32(12288u + 0u), hfi_rd32(12288u + 4u), hfi_rd32(12288u + 8u), hfi_rd32(12288u + 12u));
        flush_log();
        return;
    }
    flush_log();
    if (mode < 6) return;

    // ---- Stage 6: Vote GX freq (514 MHz) + Modern OOB_GPU_SET + Read GPU RBBM_STATUS! ----
    uint32_t vote[3] = { 1u /* blocking */, 7u /* 514 MHz */, 0u /* bw 0 */ };
    bool ok_v = hfi_send_modern(gmu_va, 30u, vote, 3u, &err);

    // Modern OOB_GPU_SET (set_new=30, ack_new=31)
    wr32(gmu_va, kGmuHost2GmuIntrSet * 4u, 1u << 30);
    bool oob_ok = false;
    for (int i = 0; i < 200; ++i) {
        if (rd32(gmu_va, kGmuGmu2HostIntrInfo * 4u) & (1u << 31)) { oob_ok = true; break; }
        delay(100);
    }
    wr32(gmu_va, kGmuGmu2HostIntrClr * 4u, 1u << 31);

    uint32_t gx_gdscr = rd32(gpucc_va, kGpuccGxGdscr);
    uint32_t pll0_l   = rd32(gpucc_va, kGpuccPll0LVal) & 0xffu;
    uint32_t sptp_st  = rd32(gmu_va, 0x50d0u * 4u);
    uint32_t rbbm_st  = 0xdeadbeefu;
    if (oob_ok && (gx_gdscr & (1u << 31))) {
        uintptr_t gpu_va = ml_io_map(kPhysGpu, kSizeGpu);
        if (gpu_va) rbbm_st = rd32(gpu_va, 0x0210u * 4u);
    }
    printf("GkX5xGpu: [M6] GX vote=%u(err=0x%x) oob=%u gx_gdscr=0x%x sptp=0x%x pll0_l=%u(~%uMHz) RBBM_STATUS=0x%x!\n",
           ok_v ? 1u : 0u, err, oob_ok ? 1u : 0u, gx_gdscr, sptp_st, pll0_l, (pll0_l * 192u) / 10u, rbbm_st);
    flush_log();
#endif
}

} // namespace gkx5x_gpu

extern "C" void gkx5x_gpu_probe_boot(void) {
    uint32_t mode = 0;
    if (PE_parse_boot_argn("gkx5x-gpu", &mode, sizeof(mode)) && mode > 0) {
        gkx5x_gpu::run_probe(mode);
    }
}
