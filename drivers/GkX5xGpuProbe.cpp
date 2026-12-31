// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 685 (SC8180XP, HUAWEI MateBook E Go / GK-X5X) staged hardware probe.
// Gated strictly by boot-arg `gkx5x-gpu=<level>` (default 0 = completely inactive).
//
// Stage 1 (gkx5x-gpu=1, 100% READ-ONLY, zero hardware writes):
//   - Map GCC (0x00100000) and read GPU clock branch registers.
//   - Map AOP cmd-db (0x85f20000, 0x20000) and parse gfx.lvl / mx.lvl / cx.lvl + VRM/BCM addresses.
//   - If GCC_GPU_CFG_AHB is already enabled, safely read GPUCC (0x02c90000) PLL/GDSC/GMU regs,
//     and if CX GDSC is already powered, safely read GPU SMMU (0x02ca0000) IDR0/IDR1/IDR2 & SMR/S2CR.
//   - Read PDC (0x0b280000) GPU enable register.
//
// Stage 2 (gkx5x-gpu=2, enables GCC_GPU_CFG_AHB + GPU_CX_GDSC):
//   - Enables GCC_GPU_CFG_AHB (0x71004) + GPU_CX_GDSC (0x106c) if not already on,
//     and dumps GPU SMMU (0x02ca0000) IDR0/IDR1/IDR2 + SMR[0..7] + S2CR[0..7].
//
// Stage 3 (gkx5x-gpu=3, read GMU + RBBM if clocks/rails active):
//   - Maps GMU (0x02c6a000) and GPU (0x02c00000) and dumps GMU/RSCC/RBBM status.

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <pexpert/pexpert.h>

extern "C" {
uintptr_t ml_io_map(uintptr_t phys_addr, size_t size);
int printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void delay(int usec);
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
static constexpr uintptr_t kPhysPdc     = 0x0b280000ul;
static constexpr size_t    kSizePdc     = 0x00010000ul;
static constexpr uintptr_t kPhysCmdDb   = 0x85f20000ul;
static constexpr size_t    kSizeCmdDb   = 0x00020000ul;

// GCC offsets (gcc-sc8180x.c)
static constexpr uint32_t kGccDdrssGpuAxi    = 0x44038;
static constexpr uint32_t kGccGpll0Vote      = 0x52004;
static constexpr uint32_t kGccGpuCfgAhb      = 0x71004;
static constexpr uint32_t kGccGpuMemnocGfx   = 0x7100c;
static constexpr uint32_t kGccGpuSnocDvmGfx  = 0x71018;

// GPUCC offsets (gpucc-sm8150 / sc8180x)
static constexpr uint32_t kGpuccPll0Mode     = 0x0000;
static constexpr uint32_t kGpuccPll0LVal     = 0x0004;
static constexpr uint32_t kGpuccPll1Mode     = 0x0100;
static constexpr uint32_t kGpuccGxGdscr      = 0x100c;
static constexpr uint32_t kGpuccCxGdscr      = 0x106c;
static constexpr uint32_t kGpuccCxGmuClk     = 0x1098;
static constexpr uint32_t kGpuccCxoClk       = 0x109c;
static constexpr uint32_t kGpuccGmuRcgr      = 0x1120;
static constexpr uint32_t kGpuccCxGdsHwCtrl  = 0x1540;

// PDC GPU enable offset (dword 0x1140)
static constexpr uint32_t kPdcGpuEnablePdc   = 0x1140;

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

static void run_probe(uint32_t mode) {
    printf("GkX5xGpu: === Adreno 685 (SC8180XP) probe start (mode=%u) ===\n", mode);

    uintptr_t gcc_va   = ml_io_map(kPhysGcc,   kSizeGcc);
    uintptr_t gpucc_va = ml_io_map(kPhysGpucc, kSizeGpucc);
    uintptr_t db_va    = ml_io_map(kPhysCmdDb, kSizeCmdDb);
    if (!gcc_va || !gpucc_va || !db_va) {
        printf("GkX5xGpu: map GCC/GPUCC/cmd-db failed (%lx/%lx/%lx)\n",
               (unsigned long)gcc_va, (unsigned long)gpucc_va, (unsigned long)db_va);
        return;
    }

    // ---- Stage 1: 100% Read-Only Survey (strictly safe registers only: no PDC/unclocked blocks) ----
    uint32_t cfg_ahb = rd32(gcc_va, kGccGpuCfgAhb);
    printf("GkX5xGpu: [M1] GCC cfg_ahb(0x71004)=0x%x\n", cfg_ahb);

    CmdDbInfo db = parse_cmd_db(db_va);
    printf("GkX5xGpu: [M1] cmd-db valid=%u\n", db.valid ? 1u : 0u);

    // If GCC_GPU_CFG_AHB is already enabled by UEFI, we can safely read GPUCC read-only!
    bool ahb_on = (cfg_ahb & 1u) != 0 && (cfg_ahb & (1u << 31)) == 0;
    if (ahb_on) {
        uint32_t pll0_m  = rd32(gpucc_va, kGpuccPll0Mode);
        uint32_t pll0_l  = rd32(gpucc_va, kGpuccPll0LVal);
        uint32_t gx_gdsc = rd32(gpucc_va, kGpuccGxGdscr);
        uint32_t cx_gdsc = rd32(gpucc_va, kGpuccCxGdscr);
        uint32_t cx_hwc  = rd32(gpucc_va, kGpuccCxGdsHwCtrl);
        uint32_t cx_gmu  = rd32(gpucc_va, kGpuccCxGmuClk);
        uint32_t cxo_clk = rd32(gpucc_va, kGpuccCxoClk);
        uint32_t gmu_rcg = rd32(gpucc_va, kGpuccGmuRcgr);
        printf("GkX5xGpu: [M1] GPUCC pll0=%x/%x gx_gdsc=0x%x cx_gdsc=0x%x cx_hwc=0x%x gmu_clk=0x%x cxo=0x%x rcg=0x%x\n",
               pll0_m, pll0_l, gx_gdsc, cx_gdsc, cx_hwc, cx_gmu, cxo_clk, gmu_rcg);
        bool cx_on = ((cx_gdsc & (1u << 31)) != 0) || ((cx_hwc & (1u << 31)) != 0);
        if (cx_on) {
            uintptr_t smmu_va = ml_io_map(kPhysSmmu, kSizeSmmu);
            if (smmu_va) dump_smmu_ro(smmu_va);
        }
    } else {
        printf("GkX5xGpu: [M1] GCC_GPU_CFG_AHB off (0x%x); set gkx5x-gpu=2 to enable & dump GPUCC/SMMU\n", cfg_ahb);
    }

    if (mode < 2) return;

    // ---- Stage 2: Enable GCC_GPU_CFG_AHB + GPU_CX_GDSC and dump GPUCC + SMMU ----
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
    printf("GkX5xGpu: [M2] ahb=0x%x cx_gdscr=0x%x cx_hwctrl=0x%x gx_gdscr=0x%x pll0=%x/%x\n",
           rd32(gcc_va, kGccGpuCfgAhb), cx_gdscr, cx_hwctrl,
           rd32(gpucc_va, kGpuccGxGdscr),
           rd32(gpucc_va, kGpuccPll0Mode), rd32(gpucc_va, kGpuccPll0LVal));

    if ((cx_gdscr & (1u << 31)) || (cx_hwctrl & (1u << 31))) {
        printf("GkX5xGpu: [M2] CX ON (gpu_cc_ahb=0x%x), reading SMMU @ 0x%lx...\n",
               rd32(gpucc_va, 0x1078), static_cast<unsigned long>(kPhysSmmu));
        uintptr_t smmu_va = ml_io_map(kPhysSmmu, kSizeSmmu);
        if (smmu_va) dump_smmu_ro(smmu_va);
    } else {
        printf("GkX5xGpu: [M2] FAIL gpu_cx_gdsc did not power on\n");
        return;
    }

    if (mode < 3) return;

    // ---- Stage 3: Enable GMU 200 MHz clock (GPUCC RCG2 + CX_GMU_CLK + CXO) and probe GMU + RSCC ----
    auto rcg2_set = [&](uint32_t rcgr, uint32_t sel, uint32_t hid) -> bool {
        uint32_t cmd = rd32(gpucc_va, rcgr);
        wr32(gpucc_va, rcgr, cmd | (1u << 1)); // ROOT_EN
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
        wr32(gpucc_va, rcgr, cmd | 1u); // UPDATE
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

    bool rcg_ok = rcg2_set(kGpuccGmuRcgr, 6u, 2u); // 200 MHz from GPLL0_OUT_MAIN_DIV
    if (!rcg_ok) {
        rcg_ok = rcg2_set(kGpuccGmuRcgr, 0u, 0u);  // fallback 19.2 MHz BI_TCXO
    }
    uint32_t cx_gmu = rd32(gpucc_va, kGpuccCxGmuClk);
    cx_gmu = (cx_gmu & ~0xff0u) | (0xfu << 8) | (0xfu << 4);
    wr32(gpucc_va, kGpuccCxGmuClk, cx_gmu | 1u);
    wr32(gpucc_va, kGpuccCxoClk, rd32(gpucc_va, kGpuccCxoClk) | 1u);
    bool gmu_clk_ok = false;
    for (int i = 0; i < 500; ++i) {
        if ((rd32(gpucc_va, kGpuccCxGmuClk) & (1u << 31)) == 0) { gmu_clk_ok = true; break; }
        delay(1);
    }
    printf("GkX5xGpu: [M3] rcg_ok=%u gmu_clk_ok=%u cx_gmu=0x%x cxo=0x%x rcg=0x%x\n",
           rcg_ok ? 1u : 0u, gmu_clk_ok ? 1u : 0u,
           rd32(gpucc_va, kGpuccCxGmuClk), rd32(gpucc_va, kGpuccCxoClk), rd32(gpucc_va, kGpuccGmuRcgr));
    if (!gmu_clk_ok) return;

    uintptr_t gmu_va = ml_io_map(kPhysGmu, kSizeGmu);
    if (gmu_va) {
        uint32_t fw_ver  = rd32(gmu_va, 0x2bf8u * 4u);
        uint32_t cm3_rst = rd32(gmu_va, 0x5000u * 4u);
        uint32_t hfi_st  = rd32(gmu_va, 0x5180u * 4u);
        uint32_t rsc_st  = rd32(gmu_va + 0x23000ul, 0x004u * 4u);
        printf("GkX5xGpu: [M3] GMU @ 0x%lx fw_ver=0x%x cm3_rst=0x%x hfi_st=0x%x rscc_st0=0x%x\n",
               static_cast<unsigned long>(kPhysGmu), fw_ver, cm3_rst, hfi_st, rsc_st);
    }
    uint32_t gx_gdscr = rd32(gpucc_va, kGpuccGxGdscr);
    printf("GkX5xGpu: [M3] gx_gdscr=0x%x (Stage 3 COMPLETE — ready for Stage 4 a640_gmu.bin CM3 boot!)\n", gx_gdscr);
}

} // namespace gkx5x_gpu

extern "C" void gkx5x_gpu_probe_boot(void) {
    uint32_t mode = 0;
    if (PE_parse_boot_argn("gkx5x-gpu", &mode, sizeof(mode)) && mode > 0) {
        gkx5x_gpu::run_probe(mode);
    }
}
