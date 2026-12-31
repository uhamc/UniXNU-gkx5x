#!/usr/bin/env python3
"""Build the gkx5x (SC8180XP) board shim (GkX5xXhciBlock IOBlockStorageDevice + live USB BOOTLOG)."""
from pathlib import Path
import json
import subprocess

ROOT = Path(__file__).resolve().parents[1]
recipe = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
record = json.loads(recipe.read_text().strip().rstrip(','))

output = ROOT / 'build/gkx5x-shim'
output.mkdir(parents=True, exist_ok=True)
source = output / 'GkX5xShim.cpp'
object_file = output / 'GkX5xShim.o'
archive = output / 'libGkX5xShim.a'

source.write_text(r'''
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <string.h>
#include <libkern/libkern.h>
#include <sys/types.h>
#include <sys/param.h>
#ifndef NODEV
#define NODEV ((dev_t)-1)
#endif
#include <kern/startup.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <libkern/c++/OSKext.h>
#include <libkern/crypto/sha2.h>

extern "C" {
void (*arm64_platform_sleep_hook)(unsigned int);
uintptr_t ml_io_map(uintptr_t phys_addr, size_t size);
uint64_t kvtophys(uintptr_t addr);
int printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void delay(int usec);
}

namespace {

static inline uint32_t mmio32(uintptr_t base, uint32_t off) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dmb ld" ::: "memory");
    return v;
}

static inline void mmio32_w(uintptr_t base, uint32_t off, uint32_t v) {
    __asm__ volatile("dmb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void mmio64_w(uintptr_t base, uint32_t off, uint64_t v) {
    mmio32_w(base, off, static_cast<uint32_t>(v));
    mmio32_w(base, off + 4, static_cast<uint32_t>(v >> 32));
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

struct Trb {
    uint64_t param;
    uint32_t status;
    uint32_t ctrl;
};
static_assert(sizeof(Trb) == 16, "TRB must be 16 bytes");

struct ErstEntry {
    uint64_t base;
    uint32_t size;
    uint32_t rsvd;
};

struct Ring {
    Trb *trbs;
    uint64_t phys;
    uint32_t size;
    uint32_t enq;
    uint32_t cycle;
};

static constexpr uint32_t kMaxSlots = 16;
static constexpr size_t kArenaSize = 512 * 1024;
static constexpr uint32_t kDataBufBytes = 65536;
static uint8_t g_xhci_arena[kArenaSize] __attribute__((aligned(4096)));

static constexpr uint32_t kOffDcbaa    = 0x00000;
static constexpr uint32_t kOffSpArr    = 0x01000;
static constexpr uint32_t kOffCmdRing  = 0x02000;
static constexpr uint32_t kOffEvtRing  = 0x03000;
static constexpr uint32_t kOffErst     = 0x04000;
static constexpr uint32_t kOffInCtx    = 0x05000;
static constexpr uint32_t kOffOutRing  = 0x06000;
static constexpr uint32_t kOffInRing   = 0x07000;
static constexpr uint32_t kOffHubRing  = 0x08000;
static constexpr uint32_t kOffCtrlBuf  = 0x09000;
static constexpr uint32_t kOffDataBuf  = 0x10000;
static constexpr uint32_t kOffDevCtx0  = 0x20000;
static constexpr uint32_t kOffEp0Ring0 = 0x30000;
static constexpr uint32_t kOffSpPages  = 0x40000;

struct XhciState {
    uintptr_t base;
    uintptr_t op;
    uintptr_t rt;
    uintptr_t db;
    uint32_t ctx_size;
    uint32_t max_ports;
    uint32_t max_slots;
    uint32_t max_scratch;

    uint8_t *arena_v;
    uint64_t arena_p;

    Ring cmd;
    Trb *evt_v;
    uint64_t evt_p;
    uint32_t evt_size;
    uint32_t evt_deq;
    uint32_t evt_cycle;

    Ring ep0[kMaxSlots + 1];
    Ring bulk_out;
    Ring bulk_in;
    uint32_t dci_out;
    uint32_t dci_in;
    uint32_t bot_slot;
    uint32_t bot_tag;

    uint64_t total_blocks;
    uint32_t block_size;
    uint32_t active_port;
    uint32_t active_speed;
    uint8_t burst_in;
    uint8_t burst_out;
    uint16_t mps_in;
    uint16_t mps_out;
    char vendor[16];
    char product[24];
    bool ready;
};

struct XhciBenchStats {
    uint64_t r_cnt, r_us, r_max_us;
    uint64_t w_cnt, w_us, w_max_us;
    uint64_t cbw_us, data_us, csw_us;
    uint64_t sync_cnt, sync_us, sync_max_us;
    uint64_t log_cnt, log_us, log_max_us;
};
static XhciBenchStats g_io_stat = {};
static uint64_t g_last_cbw_us = 0, g_last_data_us = 0, g_last_csw_us = 0;

static inline uint64_t abs_to_us(uint64_t dabs) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(dabs, &ns);
    return ns / 1000ull;
}

static XhciState g_xhci = {};
static uintptr_t g_xhci_active_phys = 0;
static IOService *g_gkx5x_block = nullptr;
static char g_xhci_diag[1024] = {};
static uint32_t g_xhci_diag_len = 0;

static void xhci_diag_append(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void xhci_diag_append(const char *fmt, ...) {
    if (g_xhci_diag_len + 2 >= sizeof(g_xhci_diag)) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(g_xhci_diag + g_xhci_diag_len, sizeof(g_xhci_diag) - g_xhci_diag_len, fmt, ap);
    va_end(ap);
    if (n > 0) {
        uint32_t add = static_cast<uint32_t>(n);
        if (g_xhci_diag_len + add >= sizeof(g_xhci_diag)) g_xhci_diag_len = sizeof(g_xhci_diag) - 1;
        else g_xhci_diag_len += add;
    }
}

static inline uint32_t slot_dev_ctx_off(uint32_t slot) {
    return kOffDevCtx0 + (slot - 1) * 4096u;
}
static inline uint32_t slot_ep0_ring_off(uint32_t slot) {
    return kOffEp0Ring0 + (slot - 1) * 4096u;
}

static void ring_init(Ring *r, uint8_t *arena_v, uint64_t arena_p, uint32_t off, uint32_t size) {
    r->trbs = reinterpret_cast<Trb *>(arena_v + off);
    r->phys = arena_p + off;
    r->size = size;
    r->enq = 0;
    r->cycle = 1;
    memset(r->trbs, 0, size * sizeof(Trb));
}

static void ring_push(Ring *r, uint64_t param, uint32_t status, uint32_t ctrl) {
    if (r->enq == r->size - 1) {
        Trb *link = &r->trbs[r->enq];
        link->param = r->phys;
        link->status = 0;
        link->ctrl = (6u << 10) | (1u << 1) | r->cycle;
        dcache_civac(link, sizeof(Trb));
        r->enq = 0;
        r->cycle ^= 1u;
    }
    Trb *t = &r->trbs[r->enq];
    t->param = param;
    t->status = status;
    t->ctrl = (ctrl & ~1u) | r->cycle;
    dcache_civac(t, sizeof(Trb));
    r->enq++;
}

static inline void spin_us(uint32_t usec) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(usec, kMicrosecondScale, &deadline);
    while (mach_absolute_time() < deadline) {
        __asm__ volatile("yield" ::: "memory");
    }
}

extern "C" volatile int gkx5x_screen_muted;
extern "C" volatile uint64_t native_legacy_gop_virtual;
extern "C" volatile uint32_t native_legacy_gop_width;
extern "C" volatile uint32_t native_legacy_gop_height;
extern "C" volatile uint64_t native_legacy_gop_bytes;
extern "C" volatile uint32_t gkx5x_xhci_io_count;
extern "C" volatile uint32_t gkx5x_xhci_io_inflight;
extern "C" volatile uint64_t gkx5x_hb_last_abs;
extern "C" volatile uint32_t gkx5x_hb_secs;
extern "C" volatile uint32_t gkx5x_hb_in_gate;
extern "C" volatile uint32_t gkx5x_gate_phase;
extern "C" void gkx5x_draw_dot_at(uint32_t x0, uint32_t argb);

static inline void gkx5x_draw_dot(uint32_t argb) { gkx5x_draw_dot_at(8, argb); }
static inline void gkx5x_draw_dot2(uint32_t argb) { gkx5x_draw_dot_at(28, argb); }

static uint8_t g_bounce_pool[4][kDataBufBytes] __attribute__((aligned(4096)));
static volatile uint32_t g_bounce_used = 0;

static uint8_t *alloc_bounce_buf(size_t cap, int *pool_idx) {
    *pool_idx = -1;
    if (cap <= kDataBufBytes) {
        for (int i = 0; i < 4; ++i) {
            uint32_t bit = 1u << i;
            if ((__atomic_fetch_or(&g_bounce_used, bit, __ATOMIC_ACQ_REL) & bit) == 0) {
                *pool_idx = i;
                return g_bounce_pool[i];
            }
        }
    }
    return static_cast<uint8_t *>(IOMallocData(cap));
}

static void free_bounce_buf(uint8_t *buf, size_t cap, int pool_idx) {
    if (pool_idx >= 0) {
        __atomic_fetch_and(&g_bounce_used, ~(1u << pool_idx), __ATOMIC_RELEASE);
    } else if (buf) {
        IOFreeData(buf, cap);
    }
}

static bool poll_event(XhciState *x, uint32_t want_type, Trb *out, uint32_t timeout_ms) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeout_ms, kMillisecondScale, &deadline);
    uint32_t skipped = 0, last_type = 0, polls = 0;
    for (;;) {
        Trb *e = &x->evt_v[x->evt_deq];
        dcache_civac(e, sizeof(Trb));
        uint32_t ctrl = e->ctrl;
        if ((ctrl & 1u) == x->evt_cycle) {
            Trb copy = *e;
            x->evt_deq++;
            if (x->evt_deq >= x->evt_size) {
                x->evt_deq = 0;
                x->evt_cycle ^= 1u;
            }
            uint64_t erdp = x->evt_p + static_cast<uint64_t>(x->evt_deq) * sizeof(Trb);
            mmio64_w(x->rt + 0x20, 0x18, erdp | (1ull << 3));
            uint32_t type = (copy.ctrl >> 10) & 0x3fu;
            if (type == want_type) {
                if (out) *out = copy;
                return true;
            }
            skipped++;
            last_type = type;
        }
        if ((++polls & 63u) == 0 && mach_absolute_time() >= deadline) {
            gkx5x_screen_muted = 0;
            gkx5x_draw_dot(0xffff0000u);
            printf("GkX5xXhciBlock: poll_event timeout want=%u skip=%u last=%u sts=0x%08x p1=0x%08x deq=%u cyc=%u ectrl=0x%08x\n",
                   want_type, skipped, last_type, mmio32(x->op, 0x04), mmio32(x->op, 0x400),
                   x->evt_deq, x->evt_cycle, ctrl);
            return false;
        }
        __asm__ volatile("yield" ::: "memory");
    }
}

static bool xhci_cmd(XhciState *x, uint64_t param, uint32_t ctrl, Trb *out) {
    ring_push(&x->cmd, param, 0, ctrl);
    mmio32_w(x->db, 0, 0);
    if (!poll_event(x, 33, out, 1000)) {
        printf("GkX5xXhciBlock: cmd timeout (ctrl=0x%08x sts=0x%08x)\n",
               ctrl, mmio32(x->op, 0x04));
        return false;
    }
    uint32_t cc = (out->status >> 24) & 0xffu;
    if (cc != 1) {
        printf("GkX5xXhciBlock: cmd failed cc=%u ctrl=0x%08x\n", cc, ctrl);
        return false;
    }
    return true;
}

static bool xhci_ctrl_xfer(XhciState *x, uint32_t slot, uint8_t bmReq, uint8_t bReq,
                           uint16_t wVal, uint16_t wIdx, uint16_t wLen, void *buf) {
    Ring *ep0 = &x->ep0[slot];
    uint64_t setup = static_cast<uint64_t>(bmReq)
                   | (static_cast<uint64_t>(bReq) << 8)
                   | (static_cast<uint64_t>(wVal) << 16)
                   | (static_cast<uint64_t>(wIdx) << 32)
                   | (static_cast<uint64_t>(wLen) << 48);
    bool dir_in = (bmReq & 0x80u) != 0;
    uint32_t trt = (wLen == 0) ? 0u : (dir_in ? 3u : 2u);
    ring_push(ep0, setup, 8u, (2u << 10) | (1u << 6) | (trt << 16));

    if (wLen > 0) {
        uint8_t *cbuf = x->arena_v + kOffCtrlBuf;
        uint64_t cphys = x->arena_p + kOffCtrlBuf;
        if (!dir_in && buf) memcpy(cbuf, buf, wLen);
        else memset(cbuf, 0, wLen);
        dcache_civac(cbuf, wLen);
        ring_push(ep0, cphys, wLen, (3u << 10) | (dir_in ? (1u << 16) : 0u));
    }

    uint32_t status_dir = (wLen > 0 && dir_in) ? 0u : (1u << 16);
    ring_push(ep0, 0, 0, (4u << 10) | (1u << 5) | status_dir);
    mmio32_w(x->db, slot * 4, 1);

    Trb ev = {};
    if (!poll_event(x, 32, &ev, 1000)) return false;
    uint32_t cc = (ev.status >> 24) & 0xffu;
    if (cc != 1 && cc != 13) return false;
    if (wLen > 0 && dir_in && buf) {
        uint8_t *cbuf = x->arena_v + kOffCtrlBuf;
        dcache_civac(cbuf, wLen);
        memcpy(buf, cbuf, wLen);
    }
    return true;
}

static bool xhci_bulk(XhciState *x, bool dir_in, uint64_t phys, uint8_t *virt, uint32_t len) {
    Ring *r = dir_in ? &x->bulk_in : &x->bulk_out;
    uint32_t dci = dir_in ? x->dci_in : x->dci_out;
    dcache_civac(virt, len);
    ring_push(r, phys, len, (1u << 10) | (1u << 5));
    mmio32_w(x->db, x->bot_slot * 4, dci);
    Trb ev = {};
    if (!poll_event(x, 32, &ev, 5000)) {
        printf("GkX5xXhciBlock: bulk %s timeout len=%u\n", dir_in ? "IN" : "OUT", len);
        return false;
    }
    uint32_t cc = (ev.status >> 24) & 0xffu;
    if (cc != 1 && cc != 13) {
        gkx5x_screen_muted = 0;
        gkx5x_draw_dot(0xffff0000u);
        printf("GkX5xXhciBlock: bulk %s failed cc=%u rem=%u\n",
               dir_in ? "IN" : "OUT", cc, ev.status & 0xffffffu);
        return false;
    }
    if (dir_in) dcache_civac(virt, len);
    return true;
}

static volatile bool g_xhci_busy = false;

static int bot_scsi_direct(XhciState *x, const uint8_t *cdb, uint8_t cdb_len,
                           uint32_t data_len, bool dir_in) {
    g_xhci_busy = true;
    uint8_t *cbw = x->arena_v + kOffCtrlBuf;
    uint64_t cbw_p = x->arena_p + kOffCtrlBuf;
    memset(cbw, 0, 64);
    uint32_t tag = ++x->bot_tag;
    cbw[0] = 'U'; cbw[1] = 'S'; cbw[2] = 'B'; cbw[3] = 'C';
    memcpy(cbw + 4, &tag, 4);
    memcpy(cbw + 8, &data_len, 4);
    cbw[12] = dir_in ? 0x80u : 0x00u;
    cbw[13] = 0;
    cbw[14] = cdb_len;
    memcpy(cbw + 15, cdb, cdb_len);

    uint64_t t0 = mach_absolute_time();
    if (!xhci_bulk(x, false, cbw_p, cbw, 31)) { g_xhci_busy = false; return -1; }
    uint64_t t1 = mach_absolute_time();

    if (data_len > 0) {
        uint8_t *dbuf = x->arena_v + kOffDataBuf;
        uint64_t dphys = x->arena_p + kOffDataBuf;
        if (!xhci_bulk(x, dir_in, dphys, dbuf, data_len)) { g_xhci_busy = false; return -2; }
    }
    uint64_t t2 = mach_absolute_time();

    uint8_t *csw = x->arena_v + kOffCtrlBuf + 64;
    uint64_t csw_p = x->arena_p + kOffCtrlBuf + 64;
    memset(csw, 0, 32);
    if (!xhci_bulk(x, true, csw_p, csw, 13)) { g_xhci_busy = false; return -3; }
    uint64_t t3 = mach_absolute_time();
    g_last_cbw_us = abs_to_us(t1 - t0);
    g_last_data_us = abs_to_us(t2 - t1);
    g_last_csw_us = abs_to_us(t3 - t2);
    g_io_stat.cbw_us += g_last_cbw_us;
    g_io_stat.data_us += g_last_data_us;
    g_io_stat.csw_us += g_last_csw_us;
    g_xhci_busy = false;
    if (csw[0] != 'U' || csw[1] != 'S' || csw[2] != 'B' || csw[3] != 'S') return -4;
    return csw[12];
}

static int bot_scsi_buf(XhciState *x, const uint8_t *cdb, uint8_t cdb_len,
                        void *buf, uint32_t len, bool dir_in) {
    uint8_t *dbuf = x->arena_v + kOffDataBuf;
    if (len > 0) {
        if (!dir_in && buf) memcpy(dbuf, buf, len);
        else memset(dbuf, 0, len);
    }
    int st = bot_scsi_direct(x, cdb, cdb_len, len, dir_in);
    if (st == 0 && len > 0 && dir_in && buf) {
        memcpy(buf, dbuf, len);
    }
    return st;
}

static uint32_t address_device(XhciState *x, uint32_t root_port, uint32_t route,
                               uint32_t speed, uint32_t parent_slot, uint32_t parent_port) {
    Trb ev = {};
    if (!xhci_cmd(x, 0, (9u << 10), &ev)) return 0;
    uint32_t slot = (ev.ctrl >> 24) & 0xffu;
    if (slot == 0 || slot > kMaxSlots) return 0;

    uint64_t *dcbaa = reinterpret_cast<uint64_t *>(x->arena_v + kOffDcbaa);
    uint32_t dctx_off = slot_dev_ctx_off(slot);
    memset(x->arena_v + dctx_off, 0, 4096);
    dcbaa[slot] = x->arena_p + dctx_off;
    dcache_civac(&dcbaa[slot], 8);
    dcache_civac(x->arena_v + dctx_off, 4096);

    ring_init(&x->ep0[slot], x->arena_v, x->arena_p, slot_ep0_ring_off(slot), 64);

    uint32_t ep0_mps = (speed == 4 || speed == 5) ? 512u : (speed == 3 ? 64u : 8u);
    uint8_t *ictx = x->arena_v + kOffInCtx;
    memset(ictx, 0, 4096);
    uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
    icc[1] = (1u << 0) | (1u << 1);
    uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + x->ctx_size);
    sctx[0] = (1u << 27) | (speed << 20) | (route & 0xfffffu);
    sctx[1] = (root_port << 16);
    if (parent_slot && speed < 3) {
        sctx[2] = (parent_slot & 0xffu) | ((parent_port & 0xffu) << 8);
    }
    uint32_t *ep0c = reinterpret_cast<uint32_t *>(ictx + 2 * x->ctx_size);
    ep0c[1] = (3u << 1) | (4u << 3) | (ep0_mps << 16);
    uint64_t ep0_deq = x->ep0[slot].phys | 1ull;
    memcpy(&ep0c[2], &ep0_deq, 8);
    ep0c[4] = 8u;
    dcache_civac(ictx, 4096);

    if (!xhci_cmd(x, x->arena_p + kOffInCtx, (11u << 10) | (slot << 24), &ev)) return 0;
    spin_us(10000);
    return slot;
}

static bool attach_bot_device(XhciState *x, uint32_t slot, const uint8_t *cfg, uint16_t cfg_len) {
    uint8_t cfg_val = cfg[5];
    int bot_intf = -1, bot_alt = 0;
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t mps_in = 512, mps_out = 512;
    uint8_t burst_in = 0, burst_out = 0;
    bool in_bot = false;
    uint8_t last_ep = 0;

    for (uint16_t off = 0; off + 2 <= cfg_len; ) {
        uint8_t blen = cfg[off], btype = cfg[off + 1];
        if (blen < 2 || off + blen > cfg_len) break;
        if (btype == 4 && blen >= 9) {
            if (cfg[off + 5] == 0x08 && cfg[off + 6] == 0x06 && cfg[off + 7] == 0x50 && bot_intf < 0) {
                in_bot = true;
                bot_intf = cfg[off + 2];
                bot_alt = cfg[off + 3];
            } else {
                in_bot = false;
            }
            last_ep = 0;
        } else if (btype == 5 && blen >= 7 && in_bot) {
            uint8_t addr = cfg[off + 2];
            uint8_t attr = cfg[off + 3] & 3u;
            uint16_t mps = (cfg[off + 4] | (cfg[off + 5] << 8)) & 0x7ffu;
            if (attr == 2) {
                if (addr & 0x80u) { ep_in = addr; mps_in = mps; }
                else { ep_out = addr; mps_out = mps; }
                last_ep = addr;
            }
        } else if (btype == 48 && blen >= 6 && in_bot && last_ep) {
            if (last_ep == ep_in) burst_in = cfg[off + 2];
            else if (last_ep == ep_out) burst_out = cfg[off + 2];
        }
        off += blen;
    }

    if (bot_intf < 0 || !ep_in || !ep_out) return false;
    if (!xhci_ctrl_xfer(x, slot, 0x00, 9, cfg_val, 0, 0, nullptr)) return false;
    if (bot_alt != 0) {
        if (!xhci_ctrl_xfer(x, slot, 0x01, 11, static_cast<uint16_t>(bot_alt),
                            static_cast<uint16_t>(bot_intf), 0, nullptr)) return false;
    }

    x->bot_slot = slot;
    x->burst_in = burst_in;
    x->burst_out = burst_out;
    x->mps_in = mps_in;
    x->mps_out = mps_out;
    x->dci_out = static_cast<uint32_t>(ep_out & 0xfu) * 2u;
    x->dci_in  = static_cast<uint32_t>(ep_in & 0xfu) * 2u + 1u;
    uint32_t max_dci = x->dci_in > x->dci_out ? x->dci_in : x->dci_out;

    ring_init(&x->bulk_out, x->arena_v, x->arena_p, kOffOutRing, 64);
    ring_init(&x->bulk_in,  x->arena_v, x->arena_p, kOffInRing,  64);

    uint8_t *ictx = x->arena_v + kOffInCtx;
    memset(ictx, 0, 4096);
    uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
    icc[1] = (1u << 0) | (1u << x->dci_out) | (1u << x->dci_in);
    uint32_t dctx_off = slot_dev_ctx_off(slot);
    dcache_civac(x->arena_v + dctx_off, x->ctx_size);
    uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + x->ctx_size);
    memcpy(sctx, x->arena_v + dctx_off, x->ctx_size);
    sctx[0] = (sctx[0] & ~(0x1fu << 27)) | (max_dci << 27);

    uint32_t *outc = reinterpret_cast<uint32_t *>(ictx + (1 + x->dci_out) * x->ctx_size);
    outc[1] = (3u << 1) | (2u << 3) | (static_cast<uint32_t>(burst_out) << 8)
            | (static_cast<uint32_t>(mps_out) << 16);
    uint64_t out_deq = x->bulk_out.phys | 1ull;
    memcpy(&outc[2], &out_deq, 8);
    outc[4] = 512u;

    uint32_t *inc = reinterpret_cast<uint32_t *>(ictx + (1 + x->dci_in) * x->ctx_size);
    inc[1] = (3u << 1) | (6u << 3) | (static_cast<uint32_t>(burst_in) << 8)
           | (static_cast<uint32_t>(mps_in) << 16);
    uint64_t in_deq = x->bulk_in.phys | 1ull;
    memcpy(&inc[2], &in_deq, 8);
    inc[4] = 512u;

    dcache_civac(ictx, 4096);
    Trb ev = {};
    if (!xhci_cmd(x, x->arena_p + kOffInCtx, (12u << 10) | (slot << 24), &ev)) return false;

    uint8_t cdb_inq[6] = {0x12, 0, 0, 0, 36, 0};
    uint8_t inq[36] = {};
    if (bot_scsi_buf(x, cdb_inq, 6, inq, 36, true) != 0) return false;
    memset(x->vendor, 0, sizeof(x->vendor));
    memset(x->product, 0, sizeof(x->product));
    memcpy(x->vendor, inq + 8, 8);
    memcpy(x->product, inq + 16, 16);

    for (int tries = 0; tries < 6; ++tries) {
        uint8_t cdb_tur[6] = {0x00, 0, 0, 0, 0, 0};
        if (bot_scsi_buf(x, cdb_tur, 6, nullptr, 0, false) == 0) break;
        uint8_t cdb_rs[6] = {0x03, 0, 0, 0, 18, 0};
        uint8_t sense[18] = {};
        bot_scsi_buf(x, cdb_rs, 6, sense, 18, true);
        spin_us(50000);
    }

    uint8_t cdb_cap[10] = {0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t cap[8] = {};
    if (bot_scsi_buf(x, cdb_cap, 10, cap, 8, true) != 0) return false;
    uint32_t last_lba = (static_cast<uint32_t>(cap[0]) << 24)
                      | (static_cast<uint32_t>(cap[1]) << 16)
                      | (static_cast<uint32_t>(cap[2]) << 8)
                      | cap[3];
    uint32_t blk_sz   = (static_cast<uint32_t>(cap[4]) << 24)
                      | (static_cast<uint32_t>(cap[5]) << 16)
                      | (static_cast<uint32_t>(cap[6]) << 8)
                      | cap[7];
    if (blk_sz == 0 || blk_sz > 4096) return false;
    x->total_blocks = static_cast<uint64_t>(last_lba) + 1ull;
    x->block_size = blk_sz;
    x->ready = true;
    printf("GkX5xXhciBlock: READY [%s %s] blocks=%llu blkSz=%u (~%llu MiB)\n",
           x->vendor, x->product,
           (unsigned long long)x->total_blocks, x->block_size,
           ((unsigned long long)x->total_blocks * x->block_size) >> 20);
    return true;
}

static bool enumerate_device(XhciState *x, uint32_t root_port, uint32_t route,
                             uint32_t speed, uint32_t parent_slot, uint32_t parent_port,
                             int depth) {
    uint32_t slot = address_device(x, root_port, route, speed, parent_slot, parent_port);
    if (!slot) {
        xhci_diag_append("p%u:addrFail ", root_port);
        return false;
    }

    uint8_t dev_desc[18] = {};
    if (!xhci_ctrl_xfer(x, slot, 0x80, 6, 0x0100, 0, 18, dev_desc)) {
        xhci_diag_append("p%u:s%u:ddFail ", root_port, slot);
        return false;
    }

    uint16_t vid = static_cast<uint16_t>(dev_desc[8] | (dev_desc[9] << 8));
    uint16_t pid = static_cast<uint16_t>(dev_desc[10] | (dev_desc[11] << 8));
    xhci_diag_append("p%u:s%u:%04x:%04x/c%02x ", root_port, slot, vid, pid, dev_desc[4]);

    uint8_t cfg_hdr[9] = {};
    if (!xhci_ctrl_xfer(x, slot, 0x80, 6, 0x0200, 0, 9, cfg_hdr)) {
        xhci_diag_append("cfgHdrFail ");
        return false;
    }
    uint16_t cfg_len = cfg_hdr[2] | (cfg_hdr[3] << 8);
    if (cfg_len > 1024) cfg_len = 1024;
    uint8_t cfg[1024] = {};
    if (!xhci_ctrl_xfer(x, slot, 0x80, 6, 0x0200, 0, cfg_len, cfg)) {
        xhci_diag_append("cfgFail ");
        return false;
    }

    if (attach_bot_device(x, slot, cfg, cfg_len)) {
        xhci_diag_append("BOT_OK ");
        return true;
    }
    xhci_diag_append("noBOT ");

    if (dev_desc[4] == 0x09 && depth < 3) {
        uint8_t cfg_val = cfg[5];
        if (!xhci_ctrl_xfer(x, slot, 0x00, 9, cfg_val, 0, 0, nullptr)) return false;

        uint8_t hub_desc[9] = {};
        uint16_t htype = (speed >= 4) ? 0x2a00u : 0x2900u;
        if (!xhci_ctrl_xfer(x, slot, 0xA0, 6, htype, 0, 9, hub_desc)) return false;
        uint8_t nports = hub_desc[2];
        uint32_t pwr_ms = static_cast<uint32_t>(hub_desc[5]) * 2u + 100u;
        uint8_t ttt = (hub_desc[3] >> 5) & 3u;

        uint8_t intr_ep = 0, intr_iv = 12;
        uint16_t intr_mps = 1;
        for (uint16_t off = 0; off + 2 <= cfg_len; ) {
            uint8_t blen = cfg[off], btype = cfg[off + 1];
            if (blen < 2 || off + blen > cfg_len) break;
            if (btype == 5 && blen >= 7 && (cfg[off + 3] & 3u) == 3u && (cfg[off + 2] & 0x80u)) {
                intr_ep = cfg[off + 2];
                intr_mps = (cfg[off + 4] | (cfg[off + 5] << 8)) & 0x7ffu;
                intr_iv = cfg[off + 6];
                break;
            }
            off += blen;
        }
        uint32_t intr_dci = intr_ep ? (static_cast<uint32_t>(intr_ep & 0xfu) * 2u + 1u) : 0u;
        uint8_t *ictx = x->arena_v + kOffInCtx;
        memset(ictx, 0, 4096);
        uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
        icc[1] = (1u << 0) | (intr_dci ? (1u << intr_dci) : 0u);
        uint32_t dctx_off = slot_dev_ctx_off(slot);
        dcache_civac(x->arena_v + dctx_off, x->ctx_size);
        uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + x->ctx_size);
        memcpy(sctx, x->arena_v + dctx_off, x->ctx_size);
        uint32_t max_dci = intr_dci > 1 ? intr_dci : 1u;
        sctx[0] = (sctx[0] & ~(0x1fu << 27)) | (max_dci << 27) | (1u << 26);
        sctx[1] = (sctx[1] & ~(0xffu << 24)) | (static_cast<uint32_t>(nports) << 24);
        if (speed == 3) sctx[2] = (sctx[2] & ~(3u << 16)) | (static_cast<uint32_t>(ttt) << 16);
        if (intr_dci) {
            Ring hr = {};
            ring_init(&hr, x->arena_v, x->arena_p, kOffHubRing, 32);
            uint32_t *epc = reinterpret_cast<uint32_t *>(ictx + (1 + intr_dci) * x->ctx_size);
            uint32_t iv = intr_iv > 0 ? (intr_iv < 16 ? intr_iv : 10u) : 10u;
            epc[0] = (iv << 16);
            epc[1] = (3u << 1) | (7u << 3) | (static_cast<uint32_t>(intr_mps) << 16);
            uint64_t deq = hr.phys | 1ull;
            memcpy(&epc[2], &deq, 8);
            epc[4] = (static_cast<uint32_t>(intr_mps) << 16) | intr_mps;
        }
        dcache_civac(ictx, 4096);
        Trb ev = {};
        if (!xhci_cmd(x, x->arena_p + kOffInCtx, (12u << 10) | (slot << 24), &ev)) return false;

        if (speed >= 4) {
            xhci_ctrl_xfer(x, slot, 0x20, 12, static_cast<uint16_t>(depth), 0, 0, nullptr);
        }
        for (uint8_t hp = 1; hp <= nports; ++hp) {
            xhci_ctrl_xfer(x, slot, 0x23, 3, 8, hp, 0, nullptr);
        }
        spin_us(pwr_ms * 1000u);

        for (uint8_t hp = 1; hp <= nports; ++hp) {
            uint8_t pst[4] = {};
            if (!xhci_ctrl_xfer(x, slot, 0xA3, 0, 0, hp, 4, pst)) continue;
            uint16_t st = pst[0] | (pst[1] << 8);
            if (!(st & 1u)) continue;

            if (!xhci_ctrl_xfer(x, slot, 0x23, 3, 4, hp, 0, nullptr)) continue;
            for (int t = 0; t < 200; ++t) {
                spin_us(1000);
                if (!xhci_ctrl_xfer(x, slot, 0xA3, 0, 0, hp, 4, pst)) break;
                st = pst[0] | (pst[1] << 8);
                if (!(st & (1u << 4)) && (st & (1u << 1))) break;
            }
            xhci_ctrl_xfer(x, slot, 0x23, 1, 20, hp, 0, nullptr);
            xhci_ctrl_xfer(x, slot, 0x23, 1, 16, hp, 0, nullptr);
            spin_us(20000);

            if (!xhci_ctrl_xfer(x, slot, 0xA3, 0, 0, hp, 4, pst)) continue;
            st = pst[0] | (pst[1] << 8);
            if (!(st & (1u << 1))) continue;

            uint32_t cspd = (speed >= 4) ? 4u
                          : ((st & (1u << 10)) ? 3u : ((st & (1u << 9)) ? 2u : 1u));
            uint32_t croute = route | (static_cast<uint32_t>(hp & 0xfu) << (depth * 4));
            if (enumerate_device(x, root_port, croute, cspd, slot, hp, depth + 1)) return true;
        }
    }
    return false;
}

static bool xhci_bringup_one(XhciState *x, uintptr_t phys_base) {
    memset(x, 0, sizeof(*x));
    x->base = ml_io_map(phys_base, 0xd000);
    if (!x->base) {
        xhci_diag_append("[0x%lx:mapFail] ", (unsigned long)phys_base);
        return false;
    }

    uint32_t cap0  = mmio32(x->base, 0x00);
    uint32_t caplen = cap0 & 0xffu;
    if (cap0 == 0u || cap0 == 0xffffffffu || caplen < 0x20u || caplen > 0x100u) {
        printf("GkX5xXhciBlock: skip 0x%lx (cap0=0x%08x)\n", (unsigned long)phys_base, cap0);
        xhci_diag_append("[0x%lx:cap=0x%x] ", (unsigned long)phys_base, cap0);
        return false;
    }
    uint32_t hcsp1 = mmio32(x->base, 0x04);
    uint32_t hcsp2 = mmio32(x->base, 0x08);
    uint32_t hccp1 = mmio32(x->base, 0x10);
    uint32_t dboff = mmio32(x->base, 0x14) & ~3u;
    uint32_t rtsoff = mmio32(x->base, 0x18) & ~0x1fu;
    if (dboff < caplen || dboff >= 0xc000u || rtsoff < caplen || rtsoff >= 0xc000u) {
        printf("GkX5xXhciBlock: skip 0x%lx (dboff=0x%x rtsoff=0x%x)\n", (unsigned long)phys_base, dboff, rtsoff);
        xhci_diag_append("[0x%lx:off=%x/%x] ", (unsigned long)phys_base, dboff, rtsoff);
        return false;
    }
    x->op = x->base + caplen;
    x->db = x->base + dboff;
    x->rt = x->base + rtsoff;
    x->ctx_size = (hccp1 & (1u << 2)) ? 64u : 32u;
    x->max_slots = hcsp1 & 0xffu;
    x->max_ports = (hcsp1 >> 24) & 0xffu;
    x->max_scratch = (((hcsp2 >> 21) & 0x1fu) << 5) | ((hcsp2 >> 27) & 0x1fu);

    uint32_t pre_cmd = mmio32(x->op, 0x00);
    uint32_t pre_sts = mmio32(x->op, 0x04);
    uint32_t pre_p1 = (x->max_ports >= 1) ? mmio32(x->op, 0x400) : 0;
    uint32_t pre_p2 = (x->max_ports >= 2) ? mmio32(x->op, 0x410) : 0;
    printf("GkX5xXhciBlock: probing xHCI @ 0x%lx (cap=0x%08x hccp1=0x%08x ports=%u pre=%x/%x p=%x/%x)\n",
           (unsigned long)phys_base, cap0, hccp1, x->max_ports, pre_cmd, pre_sts, pre_p1, pre_p2);
    xhci_diag_append("[0x%lx np=%u ac64=%u pre=%x/%x ",
                     (unsigned long)phys_base, x->max_ports, hccp1 & 1u, pre_p1, pre_p2);

    x->arena_v = g_xhci_arena;
    x->arena_p = kvtophys(reinterpret_cast<uintptr_t>(x->arena_v));
    if (!x->arena_p) {
        xhci_diag_append("noPA] ");
        return false;
    }
    for (size_t off = 4096; off < kArenaSize; off += 4096) {
        if (kvtophys(reinterpret_cast<uintptr_t>(x->arena_v + off)) != x->arena_p + off) {
            xhci_diag_append("nonContig@%zx] ", off);
            return false;
        }
    }
    memset(x->arena_v, 0, kArenaSize);

    uint32_t cmd = mmio32(x->op, 0x00);
    if (cmd & 1u) {
        mmio32_w(x->op, 0x00, cmd & ~1u);
        for (int i = 0; i < 100 && !(mmio32(x->op, 0x04) & 1u); ++i) spin_us(1000);
    }
    mmio32_w(x->op, 0x00, (1u << 1));
    for (int i = 0; i < 500; ++i) {
        if (!(mmio32(x->op, 0x00) & 2u) && !(mmio32(x->op, 0x04) & (1u << 11))) break;
        spin_us(1000);
    }
    mmio32_w(x->op, 0x38, kMaxSlots);

    uint64_t *dcbaa = reinterpret_cast<uint64_t *>(x->arena_v + kOffDcbaa);
    if (x->max_scratch > 0) {
        uint32_t sp_n = x->max_scratch > 32 ? 32 : x->max_scratch;
        uint64_t *sp_arr = reinterpret_cast<uint64_t *>(x->arena_v + kOffSpArr);
        for (uint32_t i = 0; i < sp_n; ++i) {
            sp_arr[i] = x->arena_p + kOffSpPages + static_cast<uint64_t>(i) * 4096ull;
        }
        dcbaa[0] = x->arena_p + kOffSpArr;
    }
    mmio64_w(x->op, 0x30, x->arena_p + kOffDcbaa);

    ring_init(&x->cmd, x->arena_v, x->arena_p, kOffCmdRing, 64);
    mmio64_w(x->op, 0x18, x->cmd.phys | 1ull);

    x->evt_v = reinterpret_cast<Trb *>(x->arena_v + kOffEvtRing);
    x->evt_p = x->arena_p + kOffEvtRing;
    x->evt_size = 128;
    x->evt_deq = 0;
    x->evt_cycle = 1;
    ErstEntry *erst = reinterpret_cast<ErstEntry *>(x->arena_v + kOffErst);
    erst[0].base = x->evt_p;
    erst[0].size = x->evt_size;
    erst[0].rsvd = 0;

    dcache_civac(x->arena_v, kArenaSize);

    uintptr_t ir0 = x->rt + 0x20;
    mmio32_w(ir0, 0x00, 0);
    mmio32_w(ir0, 0x04, 0); // Clear IMOD (interrupt moderation interval)
    mmio32_w(ir0, 0x08, 1);
    mmio64_w(ir0, 0x18, x->evt_p);
    mmio64_w(ir0, 0x10, x->arena_p + kOffErst);

    mmio32_w(x->op, 0x00, 1u);
    for (int i = 0; i < 100 && (mmio32(x->op, 0x04) & 1u); ++i) spin_us(1000);

    // Wait up to 800ms for SuperSpeed / HighSpeed link training and CCS assertion.
    bool any_ccs = false;
    for (int w = 0; w < 40; ++w) {
        spin_us(20000);
        for (uint32_t p = 1; p <= x->max_ports; ++p) {
            if (mmio32(x->op, 0x400 + (p - 1) * 0x10) & 1u) {
                any_ccs = true;
            }
        }
        if (any_ccs && w >= 9) break;
    }
    uint32_t post_p1 = (x->max_ports >= 1) ? mmio32(x->op, 0x400) : 0;
    uint32_t post_p2 = (x->max_ports >= 2) ? mmio32(x->op, 0x410) : 0;
    xhci_diag_append("post=%x/%x ", post_p1, post_p2);

    for (uint32_t p = 1; p <= x->max_ports; ++p) {
        uint32_t p_off = 0x400 + (p - 1) * 0x10;
        uint32_t ps = mmio32(x->op, p_off);
        if (!(ps & 1u)) continue;
        if (!(ps & 2u)) {
            mmio32_w(x->op, p_off, 0x00000210u);
            for (int i = 0; i < 500; ++i) {
                ps = mmio32(x->op, p_off);
                if (!(ps & (1u << 4)) && (ps & 2u)) break;
                spin_us(1000);
            }
            mmio32_w(x->op, p_off, 0x00fe0200u);
            spin_us(30000);
            ps = mmio32(x->op, p_off);
        }
        if (!(ps & 2u)) {
            // Try USB3 Warm Port Reset (WPR, bit 31) if standard reset left port disabled.
            mmio32_w(x->op, p_off, 0x80000200u);
            for (int i = 0; i < 500; ++i) {
                ps = mmio32(x->op, p_off);
                if (!(ps & (1u << 4)) && (ps & 2u)) break;
                spin_us(1000);
            }
            mmio32_w(x->op, p_off, 0x00fe0200u);
            spin_us(30000);
            ps = mmio32(x->op, p_off);
        }
        if (!(ps & 2u)) {
            xhci_diag_append("p%u:noPED(%x) ", p, ps);
            continue;
        }
        uint32_t speed = (ps >> 10) & 0xfu;
        x->active_port = p;
        x->active_speed = speed;
        if (speed >= 4) {
            // Clear U1/U2 timeouts (PORTPMSC) so SuperSpeed link stays in U0.
            mmio32_w(x->op, p_off + 0x04, 0);
        }
        if (enumerate_device(x, p, 0, speed, 0, 0, 0)) {
            uint32_t pmsc = mmio32(x->op, p_off + 0x04);
            uint32_t li = mmio32(x->op, p_off + 0x08);
            uint32_t psc = mmio32(x->op, p_off);
            g_xhci_active_phys = phys_base;
            xhci_diag_append("OK] ");
            printf("GkX5xXhciBlock: active @ 0x%lx p%u spd=%u PORTSC=0x%08x PMSC=0x%08x LI=0x%08x mps=%u/%u burst=%u/%u\n",
                   (unsigned long)phys_base, p, speed, psc, pmsc, li,
                   x->mps_in, x->mps_out, x->burst_in, x->burst_out);
            return true;
        }
    }
    xhci_diag_append("] ");
    return false;
}

static bool xhci_bringup(XhciState *x) {
    // SC8180XP verified DSDT xHCI controllers: URS0/USB0 (primary Type-C), URS1/USB1, USB2
    static const uintptr_t kBases[] = { 0x0a600000ul, 0x0a800000ul, 0x0a400000ul };
    for (unsigned i = 0; i < sizeof(kBases) / sizeof(kBases[0]); ++i) {
        if (xhci_bringup_one(x, kBases[i])) return true;
    }
    return false;
}

// =========================================================================
// Live USB-C BOOTLOG.TXT writer (writes directly to verified contiguous
// sectors of EFI/UniXNU/BOOTLOG.TXT on Part 1 FAT32 without modifying FAT)
// =========================================================================
static constexpr uint32_t kBootLogMaxBytes = 256 * 1024;
static char g_bootlog_buf[kBootLogMaxBytes] __attribute__((aligned(4096)));
static volatile uint32_t g_bootlog_len = 0;
static volatile uint32_t g_bootlog_flushed = 0;
static uint64_t g_bootlog_start_lba = 0;
static uint32_t g_bootlog_max_secs = 0;
static IOLock *g_bootlog_gate = nullptr;
static volatile bool g_bootlog_in_flush = false;
static uint64_t g_bootlog_last_flush_abs = 0;
static uint64_t g_bootlog_flush_interval_abs = 0;

static inline uint16_t rd_u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
static inline uint32_t rd_u32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
static inline uint64_t rd_u64(const uint8_t *p) {
    return static_cast<uint64_t>(rd_u32(p)) | (static_cast<uint64_t>(rd_u32(p + 4)) << 32);
}

static bool xhci_rw_raw(XhciState *x, uint64_t lba, uint32_t nblks, void *buf, bool is_read) {
    if (!x || !x->ready || x->block_size != 512 || lba > 0xffffffffull || nblks == 0 || nblks > 128) return false;
    uint32_t bytes = nblks * 512u;
    uint8_t *dbuf = x->arena_v + kOffDataBuf;
    if (!is_read) memcpy(dbuf, buf, bytes);
    uint8_t cdb[10] = {
        static_cast<uint8_t>(is_read ? 0x28u : 0x2Au), 0,
        static_cast<uint8_t>((lba >> 24) & 0xffu),
        static_cast<uint8_t>((lba >> 16) & 0xffu),
        static_cast<uint8_t>((lba >> 8) & 0xffu),
        static_cast<uint8_t>(lba & 0xffu),
        0,
        static_cast<uint8_t>((nblks >> 8) & 0xffu),
        static_cast<uint8_t>(nblks & 0xffu), 0
    };
    if (bot_scsi_direct(x, cdb, 10, bytes, is_read) != 0) return false;
    if (is_read) memcpy(buf, dbuf, bytes);
    return true;
}

static uint32_t fat32_next_clus(XhciState *x, uint64_t fat_lba, uint32_t clus) {
    uint8_t sec[512];
    uint64_t lba = fat_lba + (static_cast<uint64_t>(clus) * 4u) / 512u;
    uint32_t off = (clus * 4u) % 512u;
    if (!xhci_rw_raw(x, lba, 1, sec, true)) return 0x0fffffffu;
    return rd_u32(sec + off) & 0x0fffffffu;
}

static bool fat32_find_entry(XhciState *x, uint64_t fat_lba, uint64_t data_lba,
                             uint32_t spc, uint32_t dir_clus, const char name11[11],
                             uint32_t *out_clus, uint32_t *out_size) {
    uint8_t sec[512];
    uint32_t clus = dir_clus;
    for (int hop = 0; hop < 32 && clus >= 2 && clus < 0x0ffffff8u; ++hop) {
        uint64_t clba = data_lba + static_cast<uint64_t>(clus - 2) * spc;
        for (uint32_t s = 0; s < spc; ++s) {
            if (!xhci_rw_raw(x, clba + s, 1, sec, true)) return false;
            for (uint32_t e = 0; e < 512; e += 32) {
                if (sec[e] == 0x00) return false;
                if (sec[e] == 0xE5 || (sec[e + 11] & 0x0Fu) == 0x0Fu) continue;
                if (memcmp(sec + e, name11, 11) == 0) {
                    *out_clus = (static_cast<uint32_t>(rd_u16(sec + e + 20)) << 16)
                              | static_cast<uint32_t>(rd_u16(sec + e + 26));
                    if (out_size) *out_size = rd_u32(sec + e + 28);
                    return true;
                }
            }
        }
        clus = fat32_next_clus(x, fat_lba, clus);
    }
    return false;
}

static void bootlog_flush_locked(bool force_sync) {
    if (!g_bootlog_start_lba || !g_xhci.ready || g_bootlog_in_flush) return;
    g_bootlog_in_flush = true;
    uint64_t t0 = mach_absolute_time();
    uint32_t cur = __atomic_load_n(&g_bootlog_len, __ATOMIC_ACQUIRE);
    uint32_t max_bytes = g_bootlog_max_secs * 512u;
    if (cur > max_bytes - 32u) cur = max_bytes - 32u;
    uint32_t prev = g_bootlog_flushed;
    if (cur > prev || (force_sync && prev == 0)) {
        uint32_t s_begin = prev / 512u;
        uint32_t tail_end = cur + 24u;
        if (tail_end > max_bytes) tail_end = max_bytes;
        uint32_t s_end = (tail_end + 511u) / 512u;
        if (s_end > g_bootlog_max_secs) s_end = g_bootlog_max_secs;
        // Write a clean end marker right after cur so old previous-boot text is clearly separated
        static const char kEndMark[24] = "\n--- BOOTLOG END ---\n  ";
        uint8_t sec_buf[4096];
        uint32_t s = s_begin;
        while (s < s_end) {
            uint32_t chunk = (s_end - s > 8u) ? 8u : (s_end - s);
            uint32_t off = s * 512u;
            uint32_t bytes = chunk * 512u;
            memset(sec_buf, ' ', bytes);
            if (off < cur) {
                uint32_t copy_n = (cur - off < bytes) ? (cur - off) : bytes;
                memcpy(sec_buf, g_bootlog_buf + off, copy_n);
            }
            if (cur >= off && cur < off + bytes) {
                uint32_t m_off = cur - off;
                uint32_t m_len = (bytes - m_off < 23u) ? (bytes - m_off) : 23u;
                memcpy(sec_buf + m_off, kEndMark, m_len);
                if (m_off + m_len < bytes) sec_buf[m_off + m_len] = '\n';
            }
            if (!xhci_rw_raw(&g_xhci, g_bootlog_start_lba + s, chunk, sec_buf, false)) break;
            s += chunk;
        }
        g_bootlog_flushed = cur;
        g_bootlog_last_flush_abs = mach_absolute_time();
        uint64_t dt = abs_to_us(g_bootlog_last_flush_abs - t0);
        g_io_stat.log_cnt++;
        g_io_stat.log_us += dt;
        if (dt > g_io_stat.log_max_us) g_io_stat.log_max_us = dt;
    }
    g_bootlog_in_flush = false;
}

static void bootlog_locate_usb(XhciState *x) {
    if (!x || !x->ready || x->block_size != 512) return;
    uint8_t sec[512];
    if (!xhci_rw_raw(x, 1, 1, sec, true) || memcmp(sec, "EFI PART", 8) != 0) return;
    if (!xhci_rw_raw(x, 2, 1, sec, true)) return;
    uint64_t p1_lba = rd_u64(sec + 32);
    if (p1_lba == 0 || p1_lba > 1048576) return;

    if (!xhci_rw_raw(x, p1_lba, 1, sec, true)) return;
    uint16_t bps = rd_u16(sec + 11);
    uint32_t spc = sec[13];
    uint16_t rsvd = rd_u16(sec + 14);
    uint8_t nfats = sec[16];
    uint32_t fatsz = rd_u32(sec + 36);
    uint32_t root_clus = rd_u32(sec + 44);
    if (bps != 512 || spc == 0 || spc > 128 || nfats == 0 || fatsz == 0 || root_clus < 2) return;

    uint64_t fat_lba = p1_lba + rsvd;
    uint64_t data_lba = fat_lba + static_cast<uint64_t>(nfats) * fatsz;

    uint32_t efi_clus = 0, uni_clus = 0, log_clus = 0, log_size = 0;
    if (!fat32_find_entry(x, fat_lba, data_lba, spc, root_clus, "EFI        ", &efi_clus, nullptr)) return;
    if (!fat32_find_entry(x, fat_lba, data_lba, spc, efi_clus,  "UNIXNU     ", &uni_clus, nullptr)) return;
    if (!fat32_find_entry(x, fat_lba, data_lba, spc, uni_clus,  "BOOTLOG TXT", &log_clus, &log_size)) return;
    if (log_clus < 2 || log_size < 4096) return;

    uint64_t start_lba = data_lba + static_cast<uint64_t>(log_clus - 2) * spc;
    if (!xhci_rw_raw(x, start_lba, 1, sec, true)) return;
    if (memcmp(sec, "GKX5X_BOOTLOG_1", 15) != 0 && memcmp(sec, "=== GKX5X BOOT ", 15) != 0) {
        printf("GkX5xBootLog: BOOTLOG.TXT magic mismatch, disabled\n");
        return;
    }

    uint32_t contig_clus = 1;
    uint32_t cur_c = log_clus;
    uint32_t max_clus = (kBootLogMaxBytes / (spc * 512u)) + 1u;
    while (contig_clus < max_clus) {
        uint32_t nxt = fat32_next_clus(x, fat_lba, cur_c);
        if (nxt != cur_c + 1u) break;
        cur_c = nxt;
        contig_clus++;
    }
    uint32_t max_secs = contig_clus * spc;
    uint32_t size_secs = log_size / 512u;
    if (max_secs > size_secs) max_secs = size_secs;
    if (max_secs > kBootLogMaxBytes / 512u) max_secs = kBootLogMaxBytes / 512u;
    if (max_secs < 8) return;

    clock_interval_to_absolutetime_interval(500, kMillisecondScale, &g_bootlog_flush_interval_abs);
    g_bootlog_start_lba = start_lba;
    g_bootlog_max_secs = max_secs;
    printf("GkX5xBootLog: armed EFI/UniXNU/BOOTLOG.TXT @ LBA %llu (%u KiB)\n",
           (unsigned long long)start_lba, (max_secs * 512u) >> 10);
    bootlog_flush_locked(true);
}

extern "C" void gkx5x_diag_heartbeat(uint32_t secs) __attribute__((weak_import));
extern "C" void gkx5x_proc_dump(void) __attribute__((weak_import));
extern "C" void gkx5x_dump_thread(void *tptr) __attribute__((weak_import));

struct ActiveIoSlot {
    void *volatile tid;
    uint64_t lba;
    uint32_t cnt;
    volatile uint32_t done;
    uint32_t dir;
    volatile uint32_t stage;
    uint32_t cap;
    uint64_t enter_abs;
};
static ActiveIoSlot g_active_io[16] = {};
static uint64_t g_stuck_warn_abs = 0;
static uint64_t g_stuck_panic_abs = 0;

static void gkx5x_proc_dump_worker(void *, wait_result_t) {
    if (&gkx5x_proc_dump) gkx5x_proc_dump();
}

static void gkx5x_bootlog_flusher(void *, wait_result_t) {
    uint32_t secs = 0;
    clock_interval_to_absolutetime_interval(60, kSecondScale, &g_stuck_warn_abs);
    clock_interval_to_absolutetime_interval(120, kSecondScale, &g_stuck_panic_abs);
    gkx5x_hb_last_abs = mach_absolute_time();
    for (;;) {
        IOSleep(1000);
        ++secs;
        bool on_sec = true;
        gkx5x_hb_secs = secs;
        gkx5x_hb_last_abs = mach_absolute_time();
        uint32_t alive_col = (secs & 1u) ? 0xff00ff00u : 0xff00ffffu;
        gkx5x_draw_dot(alive_col);
        if (on_sec) {
            uint64_t now = mach_absolute_time();
            int panic_slot = -1;
            uint32_t panic_age = 0;
            for (int si = 0; si < 16; ++si) {
                void *t = __atomic_load_n(&g_active_io[si].tid, __ATOMIC_ACQUIRE);
                if (!t) continue;
                uint64_t ent = g_active_io[si].enter_abs;
                if (now > ent && (now - ent) >= g_stuck_warn_abs) {
                    if (g_active_io[si].stage != 4) continue;
                    uint64_t ns = 0;
                    absolutetime_to_nanoseconds(now - ent, &ns);
                    uint32_t age_s = static_cast<uint32_t>(ns / 1000000000ull);
                    printf("GkX5xIOStuck: slot=%d tid=%p lba=%llu cnt=%u done=%u dir=%u st=%u cap=%u age=%us\n",
                           si, t, (unsigned long long)g_active_io[si].lba, g_active_io[si].cnt,
                           g_active_io[si].done, g_active_io[si].dir, g_active_io[si].stage,
                           g_active_io[si].cap, age_s);
                    if (&gkx5x_dump_thread) gkx5x_dump_thread(t);
                    if ((now - ent) >= g_stuck_panic_abs && panic_slot < 0) {
                        panic_slot = si;
                        panic_age = age_s;
                    }
                }
            }
            if (panic_slot >= 0) {
                if (g_bootlog_gate && g_bootlog_start_lba && IOLockTryLock(g_bootlog_gate)) {
                    bootlog_flush_locked(true);
                    IOLockUnlock(g_bootlog_gate);
                }
                gkx5x_screen_muted = 0;
                panic("GkX5xIOStuck: inf=%u slot=%d lba=%llu cnt=%u done=%u dir=%u st=%u age=%us",
                      gkx5x_xhci_io_inflight, panic_slot,
                      (unsigned long long)g_active_io[panic_slot].lba,
                      g_active_io[panic_slot].cnt, g_active_io[panic_slot].done,
                      g_active_io[panic_slot].dir, g_active_io[panic_slot].stage, panic_age);
            }
            if ((secs == 120 || secs == 210 || secs == 300) && &gkx5x_proc_dump) {
                thread_t pt = nullptr;
                if (kernel_thread_start(gkx5x_proc_dump_worker, nullptr, &pt) == KERN_SUCCESS) {
                    thread_deallocate(pt);
                }
            }
            if ((secs == 15 || secs == 60 || secs == 120 || secs == 180 ||
                 secs == 210 || (secs >= 240 && (secs % 60) == 0)) &&
                &gkx5x_diag_heartbeat) {
                gkx5x_diag_heartbeat(secs);
                uint32_t p_off = 0x400 + (g_xhci.active_port ? (g_xhci.active_port - 1) : 0) * 0x10;
                uint32_t psc = g_xhci.op ? mmio32(g_xhci.op, p_off) : 0;
                uint32_t li  = g_xhci.op ? mmio32(g_xhci.op, p_off + 0x08) : 0;
                uint64_t r_avg = g_io_stat.r_cnt ? (g_io_stat.r_us / g_io_stat.r_cnt) : 0;
                uint64_t w_avg = g_io_stat.w_cnt ? (g_io_stat.w_us / g_io_stat.w_cnt) : 0;
                uint64_t tot = g_io_stat.r_cnt + g_io_stat.w_cnt;
                printf("GkX5xIoStat[t=%us]: R=%llu(%lluus max=%lluus) W=%llu(%lluus max=%lluus) phase=%llu/%llu/%lluus sync=%llu(%lluus) log=%llu(%lluus max=%lluus) psc=0x%x li=0x%x\n",
                       secs,
                       (unsigned long long)g_io_stat.r_cnt, (unsigned long long)r_avg, (unsigned long long)g_io_stat.r_max_us,
                       (unsigned long long)g_io_stat.w_cnt, (unsigned long long)w_avg, (unsigned long long)g_io_stat.w_max_us,
                       (unsigned long long)(tot ? g_io_stat.cbw_us / tot : 0),
                       (unsigned long long)(tot ? g_io_stat.data_us / tot : 0),
                       (unsigned long long)(tot ? g_io_stat.csw_us / tot : 0),
                       (unsigned long long)g_io_stat.sync_cnt,
                       (unsigned long long)(g_io_stat.sync_cnt ? g_io_stat.sync_us / g_io_stat.sync_cnt : 0),
                       (unsigned long long)g_io_stat.log_cnt,
                       (unsigned long long)(g_io_stat.log_cnt ? g_io_stat.log_us / g_io_stat.log_cnt : 0),
                       (unsigned long long)g_io_stat.log_max_us,
                       psc, li);
            }
        }
        if ((secs % 5u) == 0u && g_bootlog_gate && g_bootlog_start_lba &&
            __atomic_load_n(&g_bootlog_len, __ATOMIC_ACQUIRE) > g_bootlog_flushed) {
            gkx5x_hb_in_gate = 1;
            if (IOLockTryLock(g_bootlog_gate)) {
                gkx5x_draw_dot(0xffffff00u);
                gkx5x_gate_phase = 3;
                gkx5x_draw_dot2(0xff80c0ffu);
                bootlog_flush_locked(false);
                gkx5x_gate_phase = 0;
                gkx5x_draw_dot2(0xff000080u);
                IOLockUnlock(g_bootlog_gate);
                gkx5x_hb_last_abs = mach_absolute_time();
                gkx5x_draw_dot(alive_col);
            } else {
                // USB gate busy: show orange dot instead of blocking flusher/watchdog!
                gkx5x_draw_dot(0xffff8000u);
            }
            gkx5x_hb_in_gate = 0;
        }
    }
}

// =========================================================================
// Real USB HID Host Poller (Keyboard + Mouse + Huawei 12D1:10B8 Touchpad)
// Probes all non-storage SC8180XP xHCI controllers (0x0a400000 internal pogo
// + 0x0a800000 second USB-C port, or whichever two are not claimed by g_xhci).
// =========================================================================
extern "C" void gkx5x_hid_post_kbd(const uint8_t rep8[8]) __attribute__((weak_import));
extern "C" void gkx5x_hid_post_mouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel) __attribute__((weak_import));
extern "C" void gkx5x_hid_post_consumer(uint8_t bits) __attribute__((weak_import));

static constexpr uint32_t kHidMaxSlots = 12;
static constexpr uint32_t kHidMaxEps   = 16;
static constexpr size_t   kHidArenaSz  = 256 * 1024;
static uint8_t g_hid_arenas[2][kHidArenaSz] __attribute__((aligned(4096)));

static constexpr uint32_t kHOffDcbaa   = 0x00000;
static constexpr uint32_t kHOffSpArr   = 0x01000;
static constexpr uint32_t kHOffCmdRing = 0x02000;
static constexpr uint32_t kHOffEvtRing = 0x03000;
static constexpr uint32_t kHOffErst    = 0x04000;
static constexpr uint32_t kHOffInCtx   = 0x05000;
static constexpr uint32_t kHOffCtrlBuf = 0x06000;
static constexpr uint32_t kHOffHubRing = 0x07000;
static constexpr uint32_t kHOffEpRing0 = 0x08000; // 16 * 2048 B = 32 KiB
static constexpr uint32_t kHOffEpBuf0  = 0x10000; // 16 * 64 B = 1 KiB
static constexpr uint32_t kHOffDevCtx0 = 0x11000; // 12 * 4096 B = 48 KiB
static constexpr uint32_t kHOffEp0Rng0 = 0x20000; // 12 * 4096 B = 48 KiB
static constexpr uint32_t kHOffSpPages = 0x2C000; // 20 * 4096 B = 80 KiB

struct HidField {
    bool valid;
    uint16_t bit_off;
    uint8_t  bit_sz;
    uint8_t  count;
    int32_t  lmax;
};

struct HidEp {
    bool active;
    uint8_t slot;
    uint8_t dci;
    uint8_t intf;
    uint8_t mode; // 0=report-parsed, 1=boot-kbd, 2=boot-mouse
    uint16_t vid, pid;
    uint16_t mps;
    uint8_t *buf;
    uint64_t buf_phys;
    Ring ring;
    uint32_t pkt_count;

    bool uses_rid;
    bool has_kbd;
    uint8_t kbd_rid;
    uint16_t kbd_mod_bit;
    uint16_t kbd_keys_bit;
    uint8_t kbd_keys_cnt;

    bool has_mouse;
    uint8_t mouse_rid;
    HidField m_btn, m_x, m_y, m_w;

    bool has_ptp;
    uint8_t ptp_rid;
    HidField p_tip, p_x, p_y, p_cnt, p_btn;
    bool ptp_prev_down;
    int32_t ptp_prev_x, ptp_prev_y;
    uint8_t ptp_prev_cnt;
};

struct HidXhci {
    uintptr_t phys_base;
    uintptr_t base, op, rt, db;
    uint32_t ctx_size, max_ports, max_slots, max_scratch;
    uint8_t *arena_v;
    uint64_t arena_p;
    Ring cmd;
    Trb *evt_v;
    uint64_t evt_p;
    uint32_t evt_size, evt_deq, evt_cycle;
    Ring ep0[kHidMaxSlots + 1];
    HidEp eps[kHidMaxEps];
    uint32_t num_eps;
    uint32_t enum_port_mask;
    bool ready;
};

static HidXhci g_hid_xhci[2] = {};

static uint32_t hid_extract_u32(const uint8_t *data, uint32_t len, uint16_t bit_off, uint8_t bit_sz) {
    if (!bit_sz || bit_sz > 32) return 0;
    uint32_t val = 0;
    for (uint8_t b = 0; b < bit_sz; ++b) {
        uint32_t pos = bit_off + b;
        uint32_t byte_i = pos >> 3;
        if (byte_i >= len) break;
        if (data[byte_i] & (1u << (pos & 7u))) val |= (1u << b);
    }
    return val;
}

static int32_t hid_extract_s32(const uint8_t *data, uint32_t len, uint16_t bit_off, uint8_t bit_sz) {
    uint32_t u = hid_extract_u32(data, len, bit_off, bit_sz);
    if (bit_sz > 0 && bit_sz < 32 && (u & (1u << (bit_sz - 1u)))) {
        u |= ~((1u << bit_sz) - 1u);
    }
    return static_cast<int32_t>(u);
}

static int8_t clamp_i8(int32_t v) {
    if (v > 127) return 127;
    if (v < -127) return -127;
    return static_cast<int8_t>(v);
}

static void hid_parse_rdesc(HidEp *ep, const uint8_t *desc, uint16_t len) {
    uint16_t up = 0, app_up = 0, app_u = 0;
    int32_t lmin = 0, lmax = 0;
    uint32_t rsize = 0, rcnt = 0;
    uint8_t rid = 0;
    int coll_depth = 0;
    struct GState { uint16_t up; int32_t lmin, lmax; uint32_t rsize, rcnt; uint8_t rid; };
    GState stack[4] = {};
    int sp = 0;
    uint16_t usages[16] = {};
    uint32_t nusages = 0;
    uint16_t umin = 0, umax = 0;
    bool has_umin = false;
    uint16_t rid_bits[256];
    memset(rid_bits, 0, sizeof(rid_bits));

    for (uint16_t i = 0; i < len; ) {
        uint8_t b0 = desc[i++];
        if (b0 == 0xfe) {
            if (i + 2 > len) break;
            uint8_t dsz = desc[i];
            i = static_cast<uint16_t>(i + 2u + dsz);
            continue;
        }
        uint8_t sz = b0 & 3u;
        if (sz == 3u) sz = 4u;
        uint8_t type = (b0 >> 2) & 3u;
        uint8_t tag  = (b0 >> 4) & 0xfu;
        if (i + sz > len) break;
        uint32_t uval = 0;
        for (uint8_t k = 0; k < sz; ++k) uval |= static_cast<uint32_t>(desc[i + k]) << (k * 8u);
        int32_t sval = static_cast<int32_t>(uval);
        if (sz == 1 && (uval & 0x80u)) sval |= ~0xff;
        else if (sz == 2 && (uval & 0x8000u)) sval |= ~0xffff;
        i = static_cast<uint16_t>(i + sz);

        if (type == 1) { // Global
            switch (tag) {
                case 0x0: up = static_cast<uint16_t>(uval); break;
                case 0x1: lmin = sval; break;
                case 0x2: lmax = sval; break;
                case 0x7: rsize = uval; break;
                case 0x8: rid = static_cast<uint8_t>(uval & 0xffu); ep->uses_rid = true; break;
                case 0x9: rcnt = uval; break;
                case 0xa: if (sp < 4) stack[sp++] = { up, lmin, lmax, rsize, rcnt, rid }; break;
                case 0xb: if (sp > 0) { GState &g = stack[--sp]; up = g.up; lmin = g.lmin; lmax = g.lmax; rsize = g.rsize; rcnt = g.rcnt; rid = g.rid; } break;
                default: break;
            }
        } else if (type == 2) { // Local
            if (tag == 0x0) {
                if (nusages < 16) usages[nusages++] = static_cast<uint16_t>(uval & 0xffffu);
            } else if (tag == 0x1) { umin = static_cast<uint16_t>(uval & 0xffffu); has_umin = true; }
            else if (tag == 0x2) { umax = static_cast<uint16_t>(uval & 0xffffu); }
        } else if (type == 0) { // Main
            if (tag == 0xa) { // Collection
                if (coll_depth == 0 && uval == 1) {
                    app_up = up;
                    app_u = nusages ? usages[0] : (has_umin ? umin : 0u);
                }
                coll_depth++;
            } else if (tag == 0xc) { // End Collection
                if (coll_depth > 0) coll_depth--;
                if (coll_depth == 0) { app_up = 0; app_u = 0; }
            } else if (tag == 0x8) { // Input
                uint16_t bit_cur = rid_bits[rid];
                bool is_data = (uval & 1u) == 0;
                bool is_var  = (uval & 2u) != 0;
                if (is_data && rsize > 0 && rcnt > 0) {
                    if (app_up == 0x01 && app_u == 0x06) {
                        if (up == 0x07 && rsize == 1 && rcnt == 8 && ((has_umin && umin == 0xe0) || (nusages && usages[0] == 0xe0))) {
                            if (!ep->has_kbd) {
                                ep->has_kbd = true;
                                ep->kbd_rid = rid;
                                ep->kbd_mod_bit = bit_cur;
                            }
                        } else if (up == 0x07 && rsize == 8 && rcnt >= 6 && !is_var) {
                            if (!ep->has_kbd || ep->kbd_rid == rid) {
                                ep->has_kbd = true;
                                ep->kbd_rid = rid;
                                ep->kbd_keys_bit = bit_cur;
                                ep->kbd_keys_cnt = static_cast<uint8_t>(rcnt > 6 ? 6 : rcnt);
                            }
                        }
                    } else if (app_up == 0x01 && (app_u == 0x02 || app_u == 0x01)) {
                        if (!ep->has_mouse || ep->mouse_rid == rid) {
                            if (up == 0x09 && !ep->m_btn.valid) {
                                ep->has_mouse = true;
                                ep->mouse_rid = rid;
                                ep->m_btn = { true, bit_cur, static_cast<uint8_t>(rsize), static_cast<uint8_t>(rcnt > 8 ? 8 : rcnt), lmax };
                            } else if (up == 0x01 && is_var) {
                                for (uint32_t k = 0; k < rcnt; ++k) {
                                    uint16_t u = (k < nusages) ? usages[k] : (has_umin ? static_cast<uint16_t>(umin + k) : 0u);
                                    uint16_t bo = static_cast<uint16_t>(bit_cur + k * rsize);
                                    if (u == 0x30 && !ep->m_x.valid) { ep->has_mouse = true; ep->mouse_rid = rid; ep->m_x = { true, bo, static_cast<uint8_t>(rsize), 1, lmax }; }
                                    else if (u == 0x31 && !ep->m_y.valid) { ep->has_mouse = true; ep->mouse_rid = rid; ep->m_y = { true, bo, static_cast<uint8_t>(rsize), 1, lmax }; }
                                    else if (u == 0x38 && !ep->m_w.valid) { ep->has_mouse = true; ep->mouse_rid = rid; ep->m_w = { true, bo, static_cast<uint8_t>(rsize), 1, lmax }; }
                                }
                            }
                        }
                    } else if (app_up == 0x0d && (app_u == 0x05 || app_u == 0x04)) {
                        if (!ep->has_ptp || ep->ptp_rid == rid) {
                            if (up == 0x09 && !ep->p_btn.valid) {
                                ep->has_ptp = true; ep->ptp_rid = rid;
                                ep->p_btn = { true, bit_cur, static_cast<uint8_t>(rsize), static_cast<uint8_t>(rcnt > 3 ? 3 : rcnt), lmax };
                            } else if (is_var) {
                                for (uint32_t k = 0; k < rcnt; ++k) {
                                    uint16_t u = (k < nusages) ? usages[k] : (has_umin ? static_cast<uint16_t>(umin + k) : 0u);
                                    uint16_t bo = static_cast<uint16_t>(bit_cur + k * rsize);
                                    if (up == 0x0d && u == 0x42 && !ep->p_tip.valid) { ep->has_ptp = true; ep->ptp_rid = rid; ep->p_tip = { true, bo, static_cast<uint8_t>(rsize), 1, lmax }; }
                                    else if (up == 0x0d && u == 0x54 && !ep->p_cnt.valid) { ep->has_ptp = true; ep->ptp_rid = rid; ep->p_cnt = { true, bo, static_cast<uint8_t>(rsize), 1, lmax }; }
                                    else if (up == 0x01 && u == 0x30 && !ep->p_x.valid) { ep->has_ptp = true; ep->ptp_rid = rid; ep->p_x = { true, bo, static_cast<uint8_t>(rsize), 1, lmax > 0 ? lmax : 1000 }; }
                                    else if (up == 0x01 && u == 0x31 && !ep->p_y.valid) { ep->has_ptp = true; ep->ptp_rid = rid; ep->p_y = { true, bo, static_cast<uint8_t>(rsize), 1, lmax > 0 ? lmax : 1000 }; }
                                }
                            }
                        }
                    }
                }
                rid_bits[rid] = static_cast<uint16_t>(rid_bits[rid] + rsize * rcnt);
            }
            nusages = 0; umin = 0; umax = 0; has_umin = false;
        }
    }
    (void)lmin; (void)umax;
}

static void hid_dispatch_report(HidEp *ep, const uint8_t *data, uint32_t len) {
    if (!ep || !data || !len) return;
    ep->pkt_count++;
    if (ep->pkt_count <= 4) {
        printf("GkX5xUsbHid: pkt#%u %04x:%04x if=%u m=%u len=%u [",
               ep->pkt_count, ep->vid, ep->pid, ep->intf, ep->mode, len);
        uint32_t show = len < 12 ? len : 12;
        for (uint32_t i = 0; i < show; ++i) printf("%s%02x", i ? " " : "", data[i]);
        printf("]\n");
    }

    if (ep->mode == 1) { // Boot Keyboard
        if (len >= 8 && &gkx5x_hid_post_kbd) gkx5x_hid_post_kbd(data);
        return;
    }
    if (ep->mode == 2) { // Boot Mouse
        if (len >= 3 && &gkx5x_hid_post_mouse) {
            uint8_t btn = data[0] & 0x1fu;
            int8_t dx = static_cast<int8_t>(data[1]);
            int8_t dy = static_cast<int8_t>(data[2]);
            int8_t wh = (len >= 4) ? static_cast<int8_t>(data[3]) : 0;
            gkx5x_hid_post_mouse(btn, dx, dy, wh);
        }
        return;
    }

    uint8_t rid = ep->uses_rid ? data[0] : 0u;
    const uint8_t *pay = ep->uses_rid ? (data + 1) : data;
    uint32_t plen = ep->uses_rid ? (len > 1 ? len - 1 : 0) : len;
    if (!plen) return;

    if (ep->has_kbd && rid == ep->kbd_rid && &gkx5x_hid_post_kbd) {
        uint8_t rep8[8] = {};
        rep8[0] = static_cast<uint8_t>(hid_extract_u32(pay, plen, ep->kbd_mod_bit, 8));
        uint8_t cnt = ep->kbd_keys_cnt ? ep->kbd_keys_cnt : 6u;
        if (cnt > 6) cnt = 6;
        uint16_t kbit = ep->kbd_keys_bit ? ep->kbd_keys_bit : 16u;
        for (uint8_t k = 0; k < cnt; ++k) {
            rep8[2 + k] = static_cast<uint8_t>(hid_extract_u32(pay, plen, static_cast<uint16_t>(kbit + k * 8u), 8));
        }
        gkx5x_hid_post_kbd(rep8);
        return;
    }

    if (ep->has_mouse && rid == ep->mouse_rid && &gkx5x_hid_post_mouse) {
        // Compute single report byte size so concatenated multi-report packets
        // (e.g. Huawei 12d1:10b8 if=2 sending 12 bytes = 2x 6-byte Report ID 0x0c) are ALL processed!
        uint32_t max_bit = 0;
        if (ep->m_btn.valid) { uint32_t e = ep->m_btn.bit_off + ep->m_btn.bit_sz * ep->m_btn.count; if (e > max_bit) max_bit = e; }
        if (ep->m_x.valid)   { uint32_t e = ep->m_x.bit_off + ep->m_x.bit_sz; if (e > max_bit) max_bit = e; }
        if (ep->m_y.valid)   { uint32_t e = ep->m_y.bit_off + ep->m_y.bit_sz; if (e > max_bit) max_bit = e; }
        if (ep->m_w.valid)   { uint32_t e = ep->m_w.bit_off + ep->m_w.bit_sz; if (e > max_bit) max_bit = e; }
        uint32_t chunk_sz = (ep->uses_rid ? 1u : 0u) + ((max_bit + 7u) / 8u);
        if (chunk_sz < 3u || chunk_sz > len) chunk_sz = len;

        int32_t sum_dx = 0, sum_dy = 0, sum_wh = 0;
        uint8_t last_btn = 0;
        bool have_btn = false;
        for (uint32_t off = 0; off + chunk_sz <= len; off += chunk_sz) {
            if (ep->uses_rid && data[off] != ep->mouse_rid) break;
            const uint8_t *cpay = ep->uses_rid ? (data + off + 1) : (data + off);
            uint32_t cplen = ep->uses_rid ? (chunk_sz - 1u) : chunk_sz;
            uint8_t btn = ep->m_btn.valid
                ? static_cast<uint8_t>(hid_extract_u32(cpay, cplen, ep->m_btn.bit_off, static_cast<uint8_t>(ep->m_btn.bit_sz * ep->m_btn.count)))
                : 0u;
            int32_t dx = ep->m_x.valid ? hid_extract_s32(cpay, cplen, ep->m_x.bit_off, ep->m_x.bit_sz) : 0;
            int32_t dy = ep->m_y.valid ? hid_extract_s32(cpay, cplen, ep->m_y.bit_off, ep->m_y.bit_sz) : 0;
            int32_t wh = ep->m_w.valid ? hid_extract_s32(cpay, cplen, ep->m_w.bit_off, ep->m_w.bit_sz) : 0;
            if (have_btn && btn != last_btn) {
                gkx5x_hid_post_mouse(last_btn, clamp_i8(sum_dx), clamp_i8(sum_dy), clamp_i8(sum_wh));
                sum_dx = sum_dy = sum_wh = 0;
            }
            last_btn = btn;
            have_btn = true;
            sum_dx += dx;
            sum_dy += dy;
            sum_wh += wh;
        }
        if (have_btn) {
            gkx5x_hid_post_mouse(last_btn, clamp_i8(sum_dx), clamp_i8(sum_dy), clamp_i8(sum_wh));
        }
        return;
    }

    if (ep->has_ptp && rid == ep->ptp_rid && &gkx5x_hid_post_mouse) {
        bool tip = ep->p_tip.valid ? (hid_extract_u32(pay, plen, ep->p_tip.bit_off, ep->p_tip.bit_sz) != 0) : false;
        uint8_t btn = ep->p_btn.valid
            ? static_cast<uint8_t>(hid_extract_u32(pay, plen, ep->p_btn.bit_off, static_cast<uint8_t>(ep->p_btn.bit_sz * ep->p_btn.count)))
            : 0u;
        uint8_t cnt = ep->p_cnt.valid ? static_cast<uint8_t>(hid_extract_u32(pay, plen, ep->p_cnt.bit_off, ep->p_cnt.bit_sz)) : (tip ? 1u : 0u);
        int32_t x = ep->p_x.valid ? static_cast<int32_t>(hid_extract_u32(pay, plen, ep->p_x.bit_off, ep->p_x.bit_sz)) : 0;
        int32_t y = ep->p_y.valid ? static_cast<int32_t>(hid_extract_u32(pay, plen, ep->p_y.bit_off, ep->p_y.bit_sz)) : 0;
        int32_t dx = 0, dy = 0, wh = 0;
        if (tip && ep->ptp_prev_down && cnt == ep->ptp_prev_cnt) {
            int32_t sx = (ep->p_x.lmax > 100) ? ep->p_x.lmax : 1000;
            int32_t sy = (ep->p_y.lmax > 100) ? ep->p_y.lmax : 1000;
            int32_t rx = ((x - ep->ptp_prev_x) * 1400) / sx;
            int32_t ry = ((y - ep->ptp_prev_y) * 900) / sy;
            if (cnt >= 2) {
                wh = clamp_i8(-ry / 4);
            } else {
                dx = rx; dy = ry;
            }
        }
        ep->ptp_prev_down = tip;
        ep->ptp_prev_x = x;
        ep->ptp_prev_y = y;
        ep->ptp_prev_cnt = cnt;
        if (dx || dy || wh || btn) {
            gkx5x_hid_post_mouse(btn, clamp_i8(dx), clamp_i8(dy), clamp_i8(wh));
        } else if (!tip) {
            gkx5x_hid_post_mouse(0, 0, 0, 0);
        }
    }
}

static bool hid_poll_evt(HidXhci *c, uint32_t want_type, Trb *out, uint32_t timeout_ms) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeout_ms, kMillisecondScale, &deadline);
    for (;;) {
        Trb *e = &c->evt_v[c->evt_deq];
        dcache_civac(e, sizeof(Trb));
        if ((e->ctrl & 1u) == c->evt_cycle) {
            Trb copy = *e;
            c->evt_deq++;
            if (c->evt_deq >= c->evt_size) { c->evt_deq = 0; c->evt_cycle ^= 1u; }
            uint64_t erdp = c->evt_p + static_cast<uint64_t>(c->evt_deq) * sizeof(Trb);
            mmio64_w(c->rt + 0x20, 0x18, erdp | (1ull << 3));
            uint32_t type = (copy.ctrl >> 10) & 0x3fu;
            if (type == want_type) { if (out) *out = copy; return true; }
        }
        if (mach_absolute_time() >= deadline) return false;
        IOSleep(1);
    }
}

static bool hid_cmd(HidXhci *c, uint64_t param, uint32_t ctrl, Trb *out) {
    ring_push(&c->cmd, param, 0, ctrl);
    mmio32_w(c->db, 0, 0);
    if (!hid_poll_evt(c, 33, out, 500)) return false;
    return ((out->status >> 24) & 0xffu) == 1u;
}

static bool hid_ctrl_xfer(HidXhci *c, uint32_t slot, uint8_t bmReq, uint8_t bReq,
                          uint16_t wVal, uint16_t wIdx, uint16_t wLen, void *buf) {
    if (wLen > 4096) return false;
    Ring *ep0 = &c->ep0[slot];
    uint64_t setup = static_cast<uint64_t>(bmReq)
                   | (static_cast<uint64_t>(bReq) << 8)
                   | (static_cast<uint64_t>(wVal) << 16)
                   | (static_cast<uint64_t>(wIdx) << 32)
                   | (static_cast<uint64_t>(wLen) << 48);
    bool dir_in = (bmReq & 0x80u) != 0;
    uint32_t trt = (wLen == 0) ? 0u : (dir_in ? 3u : 2u);
    ring_push(ep0, setup, 8u, (2u << 10) | (1u << 6) | (trt << 16));
    if (wLen > 0) {
        uint8_t *cbuf = c->arena_v + kHOffCtrlBuf;
        uint64_t cphys = c->arena_p + kHOffCtrlBuf;
        if (!dir_in && buf) memcpy(cbuf, buf, wLen);
        else memset(cbuf, 0, wLen);
        dcache_civac(cbuf, wLen);
        ring_push(ep0, cphys, wLen, (3u << 10) | (dir_in ? (1u << 16) : 0u));
    }
    uint32_t status_dir = (wLen > 0 && dir_in) ? 0u : (1u << 16);
    ring_push(ep0, 0, 0, (4u << 10) | (1u << 5) | status_dir);
    mmio32_w(c->db, slot * 4, 1);

    Trb ev = {};
    if (!hid_poll_evt(c, 32, &ev, 500)) return false;
    uint32_t cc = (ev.status >> 24) & 0xffu;
    if (cc != 1 && cc != 13) return false;
    if (wLen > 0 && dir_in && buf) {
        uint8_t *cbuf = c->arena_v + kHOffCtrlBuf;
        dcache_civac(cbuf, wLen);
        memcpy(buf, cbuf, wLen);
    }
    return true;
}

static uint32_t hid_addr_dev(HidXhci *c, uint32_t root_port, uint32_t route,
                             uint32_t speed, uint32_t parent_slot, uint32_t parent_port) {
    Trb ev = {};
    if (!hid_cmd(c, 0, (9u << 10), &ev)) return 0;
    uint32_t slot = (ev.ctrl >> 24) & 0xffu;
    if (slot == 0 || slot > kHidMaxSlots) return 0;

    uint64_t *dcbaa = reinterpret_cast<uint64_t *>(c->arena_v + kHOffDcbaa);
    uint32_t dctx_off = kHOffDevCtx0 + (slot - 1) * 4096u;
    memset(c->arena_v + dctx_off, 0, 4096);
    dcbaa[slot] = c->arena_p + dctx_off;
    dcache_civac(&dcbaa[slot], 8);
    dcache_civac(c->arena_v + dctx_off, 4096);

    ring_init(&c->ep0[slot], c->arena_v, c->arena_p, kHOffEp0Rng0 + (slot - 1) * 4096u, 64);

    uint32_t ep0_mps = (speed == 4 || speed == 5) ? 512u : (speed == 3 ? 64u : 8u);
    uint8_t *ictx = c->arena_v + kHOffInCtx;
    memset(ictx, 0, 4096);
    uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
    icc[1] = (1u << 0) | (1u << 1);
    uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + c->ctx_size);
    sctx[0] = (1u << 27) | (speed << 20) | (route & 0xfffffu);
    sctx[1] = (root_port << 16);
    if (parent_slot && speed < 3) {
        sctx[2] = (parent_slot & 0xffu) | ((parent_port & 0xffu) << 8);
    }
    uint32_t *ep0c = reinterpret_cast<uint32_t *>(ictx + 2 * c->ctx_size);
    ep0c[1] = (3u << 1) | (4u << 3) | (ep0_mps << 16);
    uint64_t ep0_deq = c->ep0[slot].phys | 1ull;
    memcpy(&ep0c[2], &ep0_deq, 8);
    ep0c[4] = 8u;
    dcache_civac(ictx, 4096);

    if (!hid_cmd(c, c->arena_p + kHOffInCtx, (11u << 10) | (slot << 24), &ev)) return 0;
    IOSleep(10);
    return slot;
}

static uint32_t hid_calc_xhci_interval(uint32_t speed, uint8_t bInterval) {
    uint32_t iv = 6;
    if (speed >= 3) {
        iv = (bInterval >= 1 && bInterval <= 16) ? static_cast<uint32_t>(bInterval - 1u) : 6u;
    } else {
        uint32_t uframes = static_cast<uint32_t>(bInterval ? bInterval : 8u) * 8u;
        iv = 3;
        while ((1u << (iv + 1u)) <= uframes && iv < 10) iv++;
    }
    if (iv < 3) iv = 3;
    if (iv > 10) iv = 10;
    return iv;
}

static void hid_arm_ep(HidXhci *c, HidEp *ep) {
    if (!ep->active) return;
    memset(ep->buf, 0, ep->mps);
    dcache_civac(ep->buf, ep->mps);
    ring_push(&ep->ring, ep->buf_phys, ep->mps, (1u << 10) | (1u << 5) | (1u << 2));
    mmio32_w(c->db, ep->slot * 4, ep->dci);
}

static void hid_enum_device(HidXhci *c, uint32_t root_port, uint32_t route,
                            uint32_t speed, uint32_t parent_slot, uint32_t parent_port, int depth) {
    uint32_t slot = hid_addr_dev(c, root_port, route, speed, parent_slot, parent_port);
    if (!slot) return;

    uint8_t dev_desc[18] = {};
    if (!hid_ctrl_xfer(c, slot, 0x80, 6, 0x0100, 0, 18, dev_desc)) return;
    uint16_t vid = static_cast<uint16_t>(dev_desc[8] | (dev_desc[9] << 8));
    uint16_t pid = static_cast<uint16_t>(dev_desc[10] | (dev_desc[11] << 8));

    uint8_t cfg_hdr[9] = {};
    if (!hid_ctrl_xfer(c, slot, 0x80, 6, 0x0200, 0, 9, cfg_hdr)) return;
    uint16_t cfg_len = static_cast<uint16_t>(cfg_hdr[2] | (cfg_hdr[3] << 8));
    if (cfg_len > 1024) cfg_len = 1024;
    uint8_t cfg[1024] = {};
    if (!hid_ctrl_xfer(c, slot, 0x80, 6, 0x0200, 0, cfg_len, cfg)) return;

    printf("GkX5xUsbHid: found 0x%lx p%u d%d s%u %04x:%04x cls=%02x cfg=%uB\n",
           (unsigned long)c->phys_base, root_port, depth, slot, vid, pid, dev_desc[4], cfg_len);

    // 1. If USB Hub, configure and walk downstream ports recursively.
    if (dev_desc[4] == 0x09 && depth < 3) {
        if (!hid_ctrl_xfer(c, slot, 0x00, 9, cfg[5], 0, 0, nullptr)) return;
        uint8_t hub_desc[9] = {};
        uint16_t htype = (speed >= 4) ? 0x2a00u : 0x2900u;
        if (!hid_ctrl_xfer(c, slot, 0xA0, 6, htype, 0, 9, hub_desc)) return;
        uint8_t nports = hub_desc[2];
        uint32_t pwr_ms = static_cast<uint32_t>(hub_desc[5]) * 2u + 100u;
        uint8_t ttt = (hub_desc[3] >> 5) & 3u;

        uint8_t intr_ep = 0, intr_iv = 12;
        uint16_t intr_mps = 1;
        for (uint16_t off = 0; off + 2 <= cfg_len; ) {
            uint8_t blen = cfg[off], btype = cfg[off + 1];
            if (blen < 2 || off + blen > cfg_len) break;
            if (btype == 5 && blen >= 7 && (cfg[off + 3] & 3u) == 3u && (cfg[off + 2] & 0x80u)) {
                intr_ep = cfg[off + 2];
                intr_mps = (cfg[off + 4] | (cfg[off + 5] << 8)) & 0x7ffu;
                intr_iv = cfg[off + 6];
                break;
            }
            off += blen;
        }
        uint32_t intr_dci = intr_ep ? (static_cast<uint32_t>(intr_ep & 0xfu) * 2u + 1u) : 0u;
        uint8_t *ictx = c->arena_v + kHOffInCtx;
        memset(ictx, 0, 4096);
        uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
        icc[1] = (1u << 0) | (intr_dci ? (1u << intr_dci) : 0u);
        uint32_t dctx_off = kHOffDevCtx0 + (slot - 1) * 4096u;
        dcache_civac(c->arena_v + dctx_off, c->ctx_size);
        uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + c->ctx_size);
        memcpy(sctx, c->arena_v + dctx_off, c->ctx_size);
        uint32_t max_dci = intr_dci > 1 ? intr_dci : 1u;
        sctx[0] = (sctx[0] & ~(0x1fu << 27)) | (max_dci << 27) | (1u << 26);
        sctx[1] = (sctx[1] & ~(0xffu << 24)) | (static_cast<uint32_t>(nports) << 24);
        if (speed == 3) sctx[2] = (sctx[2] & ~(3u << 16)) | (static_cast<uint32_t>(ttt) << 16);
        if (intr_dci) {
            Ring hr = {};
            ring_init(&hr, c->arena_v, c->arena_p, kHOffHubRing, 32);
            uint32_t *epc = reinterpret_cast<uint32_t *>(ictx + (1 + intr_dci) * c->ctx_size);
            epc[0] = hid_calc_xhci_interval(speed, intr_iv) << 16;
            epc[1] = (3u << 1) | (7u << 3) | (static_cast<uint32_t>(intr_mps) << 16);
            uint64_t deq = hr.phys | 1ull;
            memcpy(&epc[2], &deq, 8);
            epc[4] = (static_cast<uint32_t>(intr_mps) << 16) | intr_mps;
        }
        dcache_civac(ictx, 4096);
        Trb ev = {};
        if (!hid_cmd(c, c->arena_p + kHOffInCtx, (12u << 10) | (slot << 24), &ev)) return;

        if (speed >= 4) hid_ctrl_xfer(c, slot, 0x20, 12, static_cast<uint16_t>(depth), 0, 0, nullptr);
        for (uint8_t hp = 1; hp <= nports; ++hp) hid_ctrl_xfer(c, slot, 0x23, 3, 8, hp, 0, nullptr);
        IOSleep(pwr_ms);

        for (uint8_t hp = 1; hp <= nports; ++hp) {
            uint8_t pst[4] = {};
            if (!hid_ctrl_xfer(c, slot, 0xA3, 0, 0, hp, 4, pst)) continue;
            uint16_t st = static_cast<uint16_t>(pst[0] | (pst[1] << 8));
            if (!(st & 1u)) continue;
            if (!hid_ctrl_xfer(c, slot, 0x23, 3, 4, hp, 0, nullptr)) continue;
            for (int t = 0; t < 100; ++t) {
                IOSleep(2);
                if (!hid_ctrl_xfer(c, slot, 0xA3, 0, 0, hp, 4, pst)) break;
                st = static_cast<uint16_t>(pst[0] | (pst[1] << 8));
                if (!(st & (1u << 4)) && (st & (1u << 1))) break;
            }
            hid_ctrl_xfer(c, slot, 0x23, 1, 20, hp, 0, nullptr);
            hid_ctrl_xfer(c, slot, 0x23, 1, 16, hp, 0, nullptr);
            IOSleep(20);
            if (!hid_ctrl_xfer(c, slot, 0xA3, 0, 0, hp, 4, pst)) continue;
            st = static_cast<uint16_t>(pst[0] | (pst[1] << 8));
            if (!(st & (1u << 1))) continue;
            uint32_t cspd = (speed >= 4) ? 4u : ((st & (1u << 10)) ? 3u : ((st & (1u << 9)) ? 2u : 1u));
            uint32_t croute = route | (static_cast<uint32_t>(hp & 0xfu) << (depth * 4));
            hid_enum_device(c, root_port, croute, cspd, slot, hp, depth + 1);
        }
        return;
    }

    // 2. Scan ALL HID interfaces on this device (handles composite devices like 12D1:10B8).
    struct FoundIf {
        uint8_t intf, alt, subcls, proto, ep_addr, interval;
        uint16_t mps, rdesc_len;
    };
    FoundIf ifs[8] = {};
    uint32_t nifs = 0;
    bool in_hid = false;
    int cur_if_idx = -1;

    for (uint16_t off = 0; off + 2 <= cfg_len; ) {
        uint8_t blen = cfg[off], btype = cfg[off + 1];
        if (blen < 2 || off + blen > cfg_len) break;
        if (btype == 4 && blen >= 9) {
            if (cfg[off + 5] == 0x03 && cfg[off + 3] == 0 && nifs < 8) {
                in_hid = true;
                cur_if_idx = static_cast<int>(nifs++);
                ifs[cur_if_idx].intf = cfg[off + 2];
                ifs[cur_if_idx].alt = cfg[off + 3];
                ifs[cur_if_idx].subcls = cfg[off + 6];
                ifs[cur_if_idx].proto = cfg[off + 7];
                ifs[cur_if_idx].rdesc_len = 256;
            } else {
                in_hid = false;
                cur_if_idx = -1;
            }
        } else if (btype == 0x21 && blen >= 9 && in_hid && cur_if_idx >= 0) {
            uint16_t rlen = static_cast<uint16_t>(cfg[off + 7] | (cfg[off + 8] << 8));
            if (rlen > 0) ifs[cur_if_idx].rdesc_len = rlen;
        } else if (btype == 5 && blen >= 7 && in_hid && cur_if_idx >= 0) {
            uint8_t addr = cfg[off + 2];
            uint8_t attr = cfg[off + 3] & 3u;
            if (attr == 3 && (addr & 0x80u) && !ifs[cur_if_idx].ep_addr) {
                ifs[cur_if_idx].ep_addr = addr;
                uint16_t mps = (cfg[off + 4] | (cfg[off + 5] << 8)) & 0x7ffu;
                if (mps == 0) mps = 8;
                if (mps > 64) mps = 64;
                ifs[cur_if_idx].mps = mps;
                ifs[cur_if_idx].interval = cfg[off + 6];
            }
        }
        off += blen;
    }

    uint32_t valid_ifs = 0;
    for (uint32_t i = 0; i < nifs; ++i) if (ifs[i].ep_addr) valid_ifs++;
    if (!valid_ifs) return;

    if (!hid_ctrl_xfer(c, slot, 0x00, 9, cfg[5], 0, 0, nullptr)) return;

    // Configure ALL HID Interrupt IN endpoints of this device in one CONFIGURE_ENDPOINT.
    uint8_t *ictx = c->arena_v + kHOffInCtx;
    memset(ictx, 0, 4096);
    uint32_t *icc = reinterpret_cast<uint32_t *>(ictx);
    icc[1] = (1u << 0);
    uint32_t dctx_off = kHOffDevCtx0 + (slot - 1) * 4096u;
    dcache_civac(c->arena_v + dctx_off, c->ctx_size);
    uint32_t *sctx = reinterpret_cast<uint32_t *>(ictx + c->ctx_size);
    memcpy(sctx, c->arena_v + dctx_off, c->ctx_size);
    uint32_t max_dci = 1;
    uint32_t first_ep_idx = c->num_eps;

    for (uint32_t i = 0; i < nifs && c->num_eps < kHidMaxEps; ++i) {
        if (!ifs[i].ep_addr) continue;
        uint32_t dci = static_cast<uint32_t>(ifs[i].ep_addr & 0xfu) * 2u + 1u;
        if (dci > 31) continue;
        uint32_t idx = c->num_eps++;
        HidEp *ep = &c->eps[idx];
        memset(ep, 0, sizeof(*ep));
        ep->slot = static_cast<uint8_t>(slot);
        ep->dci = static_cast<uint8_t>(dci);
        ep->intf = ifs[i].intf;
        ep->vid = vid;
        ep->pid = pid;
        ep->mps = ifs[i].mps;
        ep->buf = c->arena_v + kHOffEpBuf0 + idx * 64u;
        ep->buf_phys = c->arena_p + kHOffEpBuf0 + idx * 64u;
        ring_init(&ep->ring, c->arena_v, c->arena_p, kHOffEpRing0 + idx * 2048u, 32);

        icc[1] |= (1u << dci);
        if (dci > max_dci) max_dci = dci;
        uint32_t *epc = reinterpret_cast<uint32_t *>(ictx + (1 + dci) * c->ctx_size);
        epc[0] = hid_calc_xhci_interval(speed, ifs[i].interval) << 16;
        epc[1] = (3u << 1) | (7u << 3) | (static_cast<uint32_t>(ep->mps) << 16);
        uint64_t deq = ep->ring.phys | 1ull;
        memcpy(&epc[2], &deq, 8);
        epc[4] = (static_cast<uint32_t>(ep->mps) << 16) | ep->mps;
    }
    sctx[0] = (sctx[0] & ~(0x1fu << 27)) | (max_dci << 27);
    dcache_civac(ictx, 4096);
    Trb ev = {};
    if (!hid_cmd(c, c->arena_p + kHOffInCtx, (12u << 10) | (slot << 24), &ev)) {
        printf("GkX5xUsbHid: CONFIG_EP failed %04x:%04x\n", vid, pid);
        c->num_eps = first_ep_idx;
        return;
    }

    // Fetch HID Report Descriptors, configure Idle/Protocol, and arm each Interrupt IN EP.
    for (uint32_t idx = first_ep_idx, i = 0; idx < c->num_eps && i < nifs; ++i) {
        if (!ifs[i].ep_addr) continue;
        HidEp *ep = &c->eps[idx++];
        hid_ctrl_xfer(c, slot, 0x21, 0x0a, 0, ep->intf, 0, nullptr); // SET_IDLE(0)

        uint16_t rlen = ifs[i].rdesc_len;
        if (rlen > 1024) rlen = 1024;
        uint8_t rdesc[1024] = {};
        bool got_rdesc = hid_ctrl_xfer(c, slot, 0x81, 0x06, 0x2200, ep->intf, rlen, rdesc);
        if (got_rdesc) hid_parse_rdesc(ep, rdesc, rlen);

        // Use Boot Protocol ONLY for single-collection devices without Report IDs.
        if (!ep->uses_rid && ifs[i].subcls == 1 && ifs[i].proto == 1 && !ep->has_mouse && !ep->has_ptp) {
            if (hid_ctrl_xfer(c, slot, 0x21, 0x0b, 0, ep->intf, 0, nullptr)) ep->mode = 1;
        } else if (!ep->uses_rid && ifs[i].subcls == 1 && ifs[i].proto == 2 && !ep->has_kbd && !ep->has_ptp) {
            if (hid_ctrl_xfer(c, slot, 0x21, 0x0b, 0, ep->intf, 0, nullptr)) ep->mode = 2;
        }
        ep->active = true;
        printf("GkX5xUsbHid: ARMED %04x:%04x if=%u sc=%u pr=%u ep=0x%02x mps=%u mode=%u rd=%u/%u rid=%u kbd=%u(id=%u m=%u k=%u/%u) mou=%u(id=%u b=%u x=%u/%u y=%u/%u w=%u/%u) ptp=%u(id=%u t=%u x=%u/%u y=%u/%u)\n",
               vid, pid, ep->intf, ifs[i].subcls, ifs[i].proto, ifs[i].ep_addr, ep->mps, ep->mode,
               got_rdesc ? rlen : 0u, ifs[i].rdesc_len, ep->uses_rid ? 1u : 0u,
               ep->has_kbd ? 1u : 0u, ep->kbd_rid, ep->kbd_mod_bit, ep->kbd_keys_bit, ep->kbd_keys_cnt,
               ep->has_mouse ? 1u : 0u, ep->mouse_rid, ep->m_btn.bit_off, ep->m_x.bit_off, ep->m_x.bit_sz,
               ep->m_y.bit_off, ep->m_y.bit_sz, ep->m_w.bit_off, ep->m_w.bit_sz,
               ep->has_ptp ? 1u : 0u, ep->ptp_rid, ep->p_tip.bit_off, ep->p_x.bit_off, ep->p_x.bit_sz,
               ep->p_y.bit_off, ep->p_y.bit_sz);
        hid_arm_ep(c, ep);
    }
}

static void hid_scan_ports(HidXhci *c) {
    if (!c->ready) return;
    for (uint32_t p = 1; p <= c->max_ports && p < 31; ++p) {
        uint32_t p_off = 0x400 + (p - 1) * 0x10;
        uint32_t ps = mmio32(c->op, p_off);
        if (!(ps & 1u)) {
            c->enum_port_mask &= ~(1u << p);
            continue;
        }
        if (c->enum_port_mask & (1u << p)) continue;
        c->enum_port_mask |= (1u << p);
        if (!(ps & 2u)) {
            mmio32_w(c->op, p_off, 0x00000210u);
            for (int i = 0; i < 150; ++i) {
                ps = mmio32(c->op, p_off);
                if (!(ps & (1u << 4)) && (ps & 2u)) break;
                IOSleep(2);
            }
            mmio32_w(c->op, p_off, 0x00fe0200u);
            IOSleep(25);
            ps = mmio32(c->op, p_off);
        }
        if (!(ps & 2u)) {
            mmio32_w(c->op, p_off, 0x80000200u);
            for (int i = 0; i < 150; ++i) {
                ps = mmio32(c->op, p_off);
                if (!(ps & (1u << 4)) && (ps & 2u)) break;
                IOSleep(2);
            }
            mmio32_w(c->op, p_off, 0x00fe0200u);
            IOSleep(25);
            ps = mmio32(c->op, p_off);
        }
        if (!(ps & 2u)) continue;
        uint32_t speed = (ps >> 10) & 0xfu;
        if (speed >= 4) mmio32_w(c->op, p_off + 0x04, 0);
        hid_enum_device(c, p, 0, speed, 0, 0, 0);
    }
}

static bool hid_init_ctrl(HidXhci *c, uintptr_t phys_base, uint8_t *arena_v) {
    memset(c, 0, sizeof(*c));
    c->phys_base = phys_base;
    c->base = ml_io_map(phys_base, 0xd000);
    if (!c->base) return false;
    uint32_t cap0 = mmio32(c->base, 0x00);
    uint32_t caplen = cap0 & 0xffu;
    if (cap0 == 0 || cap0 == 0xffffffffu || caplen < 0x20 || caplen > 0x100) {
        printf("GkX5xUsbHid: skip 0x%lx (cap0=0x%08x)\n", (unsigned long)phys_base, cap0);
        return false;
    }
    uint32_t hcsp1 = mmio32(c->base, 0x04);
    uint32_t hcsp2 = mmio32(c->base, 0x08);
    uint32_t hccp1 = mmio32(c->base, 0x10);
    uint32_t dboff = mmio32(c->base, 0x14) & ~3u;
    uint32_t rtsoff = mmio32(c->base, 0x18) & ~0x1fu;
    if (dboff < caplen || dboff >= 0xc000u || rtsoff < caplen || rtsoff >= 0xc000u) return false;

    c->op = c->base + caplen;
    c->db = c->base + dboff;
    c->rt = c->base + rtsoff;
    c->ctx_size = (hccp1 & (1u << 2)) ? 64u : 32u;
    c->max_slots = hcsp1 & 0xffu;
    c->max_ports = (hcsp1 >> 24) & 0xffu;
    c->max_scratch = (((hcsp2 >> 21) & 0x1fu) << 5) | ((hcsp2 >> 27) & 0x1fu);

    c->arena_v = arena_v;
    c->arena_p = kvtophys(reinterpret_cast<uintptr_t>(arena_v));
    if (!c->arena_p) return false;
    for (size_t off = 4096; off < kHidArenaSz; off += 4096) {
        if (kvtophys(reinterpret_cast<uintptr_t>(arena_v + off)) != c->arena_p + off) return false;
    }
    memset(arena_v, 0, kHidArenaSz);

    uint32_t cmd = mmio32(c->op, 0x00);
    if (cmd & 1u) {
        mmio32_w(c->op, 0x00, cmd & ~1u);
        for (int i = 0; i < 50 && !(mmio32(c->op, 0x04) & 1u); ++i) IOSleep(2);
    }
    mmio32_w(c->op, 0x00, (1u << 1));
    for (int i = 0; i < 150; ++i) {
        if (!(mmio32(c->op, 0x00) & 2u) && !(mmio32(c->op, 0x04) & (1u << 11))) break;
        IOSleep(2);
    }
    mmio32_w(c->op, 0x38, kHidMaxSlots);

    uint64_t *dcbaa = reinterpret_cast<uint64_t *>(arena_v + kHOffDcbaa);
    if (c->max_scratch > 0) {
        uint32_t sp_n = c->max_scratch > 20 ? 20 : c->max_scratch;
        uint64_t *sp_arr = reinterpret_cast<uint64_t *>(arena_v + kHOffSpArr);
        for (uint32_t i = 0; i < sp_n; ++i) {
            sp_arr[i] = c->arena_p + kHOffSpPages + static_cast<uint64_t>(i) * 4096ull;
        }
        dcbaa[0] = c->arena_p + kHOffSpArr;
    }
    mmio64_w(c->op, 0x30, c->arena_p + kHOffDcbaa);

    ring_init(&c->cmd, arena_v, c->arena_p, kHOffCmdRing, 64);
    mmio64_w(c->op, 0x18, c->cmd.phys | 1ull);

    c->evt_v = reinterpret_cast<Trb *>(arena_v + kHOffEvtRing);
    c->evt_p = c->arena_p + kHOffEvtRing;
    c->evt_size = 128;
    c->evt_deq = 0;
    c->evt_cycle = 1;
    ErstEntry *erst = reinterpret_cast<ErstEntry *>(arena_v + kHOffErst);
    erst[0].base = c->evt_p;
    erst[0].size = c->evt_size;
    erst[0].rsvd = 0;
    dcache_civac(arena_v, kHidArenaSz);

    uintptr_t ir0 = c->rt + 0x20;
    mmio32_w(ir0, 0x00, 0);
    mmio32_w(ir0, 0x04, 0);
    mmio32_w(ir0, 0x08, 1);
    mmio64_w(ir0, 0x18, c->evt_p);
    mmio64_w(ir0, 0x10, c->arena_p + kHOffErst);

    mmio32_w(c->op, 0x00, 1u);
    for (int i = 0; i < 50 && (mmio32(c->op, 0x04) & 1u); ++i) IOSleep(2);
    IOSleep(200);
    c->ready = true;
    printf("GkX5xUsbHid: ctrl @ 0x%lx ready (ports=%u p1=0x%x p2=0x%x)\n",
           (unsigned long)phys_base, c->max_ports,
           c->max_ports >= 1 ? mmio32(c->op, 0x400) : 0u,
           c->max_ports >= 2 ? mmio32(c->op, 0x410) : 0u);
    hid_scan_ports(c);
    return true;
}

static void hid_drain_events(HidXhci *c) {
    if (!c->ready || !c->num_eps) return;
    for (int budget = 0; budget < 32; ++budget) {
        Trb *e = &c->evt_v[c->evt_deq];
        dcache_civac(e, sizeof(Trb));
        if ((e->ctrl & 1u) != c->evt_cycle) break;
        Trb copy = *e;
        c->evt_deq++;
        if (c->evt_deq >= c->evt_size) { c->evt_deq = 0; c->evt_cycle ^= 1u; }
        uint64_t erdp = c->evt_p + static_cast<uint64_t>(c->evt_deq) * sizeof(Trb);
        mmio64_w(c->rt + 0x20, 0x18, erdp | (1ull << 3));

        uint32_t type = (copy.ctrl >> 10) & 0x3fu;
        if (type != 32) continue;
        uint32_t slot = (copy.ctrl >> 24) & 0xffu;
        uint32_t dci  = (copy.ctrl >> 16) & 0x1fu;
        uint32_t cc   = (copy.status >> 24) & 0xffu;
        uint32_t rem  = copy.status & 0xffffffu;
        for (uint32_t i = 0; i < c->num_eps; ++i) {
            HidEp *ep = &c->eps[i];
            if (!ep->active || ep->slot != slot || ep->dci != dci) continue;
            if (cc == 1 || cc == 13) {
                uint32_t got = (rem <= ep->mps) ? (ep->mps - rem) : 0u;
                dcache_civac(ep->buf, ep->mps);
                if (got > 0) hid_dispatch_report(ep, ep->buf, got);
                hid_arm_ep(c, ep);
            } else {
                printf("GkX5xUsbHid: ep error cc=%u on %04x:%04x if=%u, stopping ep\n",
                       cc, ep->vid, ep->pid, ep->intf);
                ep->active = false;
            }
            break;
        }
    }
}

static void gkx5x_usb_hid_thread(void *, wait_result_t) {
    IOSleep(2000);
    static const uintptr_t kAllBases[3] = { 0x0a400000ul, 0x0a800000ul, 0x0a600000ul };
    uint32_t nctrl = 0;
    for (unsigned i = 0; i < 3 && nctrl < 2; ++i) {
        if (kAllBases[i] == g_xhci_active_phys) continue;
        if (hid_init_ctrl(&g_hid_xhci[nctrl], kAllBases[i], g_hid_arenas[nctrl])) {
            nctrl++;
        }
    }
    printf("GkX5xUsbHid: poller running (%u ctrls, eps=[%u,%u])\n",
           nctrl, g_hid_xhci[0].num_eps, g_hid_xhci[1].num_eps);
    uint32_t ticks = 0;
    for (;;) {
        IOSleep(8);
        ticks++;
        for (uint32_t ci = 0; ci < nctrl; ++ci) {
            hid_drain_events(&g_hid_xhci[ci]);
        }
        if ((ticks & 255u) == 0u) {
            for (uint32_t ci = 0; ci < nctrl; ++ci) {
                hid_scan_ports(&g_hid_xhci[ci]);
            }
        }
        if (ticks == 2000u || ticks == 6000u) {
            for (uint32_t ci = 0; ci < nctrl; ++ci) {
                HidXhci *c = &g_hid_xhci[ci];
                if (!c->ready) continue;
                uint32_t sts = mmio32(c->op, 0x04);
                uint32_t p2 = c->max_ports >= 2 ? mmio32(c->op, 0x410) : 0u;
                printf("GkX5xUsbHid: stat[%u] 0x%lx sts=0x%x p2=0x%x deq=%u eps=%u",
                       ci, (unsigned long)c->phys_base, sts, p2, c->evt_deq, c->num_eps);
                for (uint32_t ei = 0; ei < c->num_eps; ++ei) {
                    HidEp *ep = &c->eps[ei];
                    uint32_t dctx_off = kHOffDevCtx0 + (ep->slot - 1) * 4096u + ep->dci * c->ctx_size;
                    dcache_civac(c->arena_v + dctx_off, c->ctx_size);
                    uint32_t epst = *reinterpret_cast<uint32_t *>(c->arena_v + dctx_off) & 7u;
                    printf(" [if%u:act=%u,st=%u,pkts=%u]", ep->intf, ep->active ? 1u : 0u, epst, ep->pkt_count);
                }
                printf("\n");
            }
        }
    }
}

} // namespace

extern "C" volatile uint32_t gkx5x_xhci_io_count = 0;
extern "C" volatile uint32_t gkx5x_xhci_io_entered = 0;
extern "C" volatile uint32_t gkx5x_xhci_io_inflight = 0;
extern "C" volatile uint32_t gkx5x_xhci_io_stage = 0;
extern "C" volatile uint64_t gkx5x_hb_last_abs = 0;
extern "C" volatile uint32_t gkx5x_hb_secs = 0;
extern "C" volatile uint32_t gkx5x_hb_in_gate = 0;
extern "C" volatile uint32_t gkx5x_gate_phase = 0;

extern "C" void gkx5x_draw_dot_at(uint32_t x0, uint32_t argb) {
    if (gkx5x_screen_muted) return;
    uint64_t v = native_legacy_gop_virtual;
    uint32_t w = native_legacy_gop_width;
    uint32_t h = native_legacy_gop_height;
    uint64_t bytes = native_legacy_gop_bytes;
    if (!v || w < x0 + 24 || h < 64) return;
    uint32_t stride_px = static_cast<uint32_t>((bytes / h) / 4u);
    if (stride_px < w) stride_px = w;
    volatile uint32_t *fb = reinterpret_cast<volatile uint32_t *>(v);
    for (uint32_t y = 8; y < 24; ++y) {
        volatile uint32_t *row = fb + static_cast<uint64_t>(y) * stride_px;
        for (uint32_t x = x0; x < x0 + 16; ++x) {
            row[x] = argb;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

extern "C" void gkx5x_bootlog_flush_sync(void) {
    if (!g_bootlog_start_lba || !g_xhci.ready) return;
    if (g_bootlog_gate) {
        IOLockLock(g_bootlog_gate);
        bootlog_flush_locked(true);
        IOLockUnlock(g_bootlog_gate);
    } else if (!g_xhci_busy) {
        bootlog_flush_locked(true);
    }
}

extern "C" void gkx5x_bootlog_putc(char c, int in_debugger) {
    if (c == '\r' || c == '\0') return;
    if (__atomic_load_n(&g_bootlog_len, __ATOMIC_RELAXED) == 0) {
        static const char kHdr[] = "=== GKX5X BOOT LOG ===\n";
        uint32_t expected = 0;
        if (__atomic_compare_exchange_n(&g_bootlog_len, &expected, sizeof(kHdr) - 1, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            memcpy(g_bootlog_buf, kHdr, sizeof(kHdr) - 1);
        }
    }
    uint32_t pos = __atomic_fetch_add(&g_bootlog_len, 1u, __ATOMIC_ACQ_REL);
    if (pos < kBootLogMaxBytes - 64u) {
        g_bootlog_buf[pos] = c;
    } else {
        __atomic_store_n(&g_bootlog_len, kBootLogMaxBytes - 64u, __ATOMIC_RELEASE);
    }
    if (c == '\n' && g_bootlog_start_lba && !g_bootlog_in_flush && !g_xhci_busy) {
        if (in_debugger || g_bootlog_gate == nullptr) {
            bootlog_flush_locked(in_debugger != 0);
        }
    }
}

class GkX5xXhciBlock : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(GkX5xXhciBlock)
    IOLock *gate = nullptr;
    XhciState *xhci = nullptr;

    IOReturn transferBlocks(uint64_t lba, uint32_t nblks, bool is_read) {
        if (lba > 0xffffffffull || nblks == 0 || nblks > 0xffffu) return kIOReturnBadArgument;
        uint64_t t0 = mach_absolute_time();
        uint8_t cdb[10] = {
            static_cast<uint8_t>(is_read ? 0x28u : 0x2Au),
            0,
            static_cast<uint8_t>((lba >> 24) & 0xffu),
            static_cast<uint8_t>((lba >> 16) & 0xffu),
            static_cast<uint8_t>((lba >> 8) & 0xffu),
            static_cast<uint8_t>(lba & 0xffu),
            0,
            static_cast<uint8_t>((nblks >> 8) & 0xffu),
            static_cast<uint8_t>(nblks & 0xffu),
            0
        };
        uint32_t bytes = nblks * xhci->block_size;
        for (int attempt = 0; attempt < 2; ++attempt) {
            int st = bot_scsi_direct(xhci, cdb, 10, bytes, is_read);
            if (st == 0) {
                uint64_t dt = abs_to_us(mach_absolute_time() - t0);
                if (is_read) {
                    g_io_stat.r_cnt++; g_io_stat.r_us += dt;
                    if (dt > g_io_stat.r_max_us) g_io_stat.r_max_us = dt;
                } else {
                    g_io_stat.w_cnt++; g_io_stat.w_us += dt;
                    if (dt > g_io_stat.w_max_us) g_io_stat.w_max_us = dt;
                }
                return kIOReturnSuccess;
            }
            if (st == 1 && attempt == 0) {
                uint8_t rs[6] = {0x03, 0, 0, 0, 18, 0};
                uint8_t sense[18] = {};
                bot_scsi_buf(xhci, rs, 6, sense, 18, true);
                continue;
            }
            return kIOReturnIOError;
        }
        return kIOReturnIOError;
    }

    void runReadBench() {
        uint32_t p_off = 0x400 + (xhci->active_port ? (xhci->active_port - 1) : 0) * 0x10;
        uint32_t li0 = mmio32(xhci->op, p_off + 0x08);
        uint32_t psc0 = mmio32(xhci->op, p_off);
        uint64_t t0 = mach_absolute_time();
        uint64_t cbw0 = g_io_stat.cbw_us, dat0 = g_io_stat.data_us, csw0 = g_io_stat.csw_us;
        for (uint32_t i = 0; i < 16; ++i) {
            transferBlocks(4706520ull + i * 8ull, 8u, true);
        }
        uint64_t dt4k = abs_to_us(mach_absolute_time() - t0);
        uint64_t c4 = g_io_stat.cbw_us - cbw0, d4 = g_io_stat.data_us - dat0, s4 = g_io_stat.csw_us - csw0;

        t0 = mach_absolute_time();
        cbw0 = g_io_stat.cbw_us; dat0 = g_io_stat.data_us; csw0 = g_io_stat.csw_us;
        for (uint32_t i = 0; i < 16; ++i) {
            transferBlocks(4706520ull + i * 128ull, 128u, true);
        }
        uint64_t dt64k = abs_to_us(mach_absolute_time() - t0);
        uint64_t c64 = g_io_stat.cbw_us - cbw0, d64 = g_io_stat.data_us - dat0, s64 = g_io_stat.csw_us - csw0;
        uint32_t li1 = mmio32(xhci->op, p_off + 0x08);
        uint32_t psc1 = mmio32(xhci->op, p_off);
        printf("GkX5xBench: 16x4K=%lluus (%llu/%llu/%llu) 16x64K=%lluus (%llu/%llu/%llu) psc=%x->%x li=%x->%x\n",
               (unsigned long long)dt4k, (unsigned long long)(c4 / 16), (unsigned long long)(d4 / 16), (unsigned long long)(s4 / 16),
               (unsigned long long)dt64k, (unsigned long long)(c64 / 16), (unsigned long long)(d64 / 16), (unsigned long long)(s64 / 16),
               psc0, psc1, li0, li1);
    }

public:
    bool start(IOService *provider) override {
        if (!IOBlockStorageDevice::start(provider)) return false;
        if (!g_xhci.ready) {
            printf("GkX5xXhciBlock: start() skipped (no USB-C mass storage) diag=%s\n", g_xhci_diag);
            return false;
        }
        xhci = &g_xhci;
        g_gkx5x_block = this;
        gate = IOLockAlloc();
        if (!gate) return false;
        g_bootlog_gate = gate;
        if (g_bootlog_start_lba) {
            thread_t thr = nullptr;
            if (kernel_thread_start(gkx5x_bootlog_flusher, nullptr, &thr) == KERN_SUCCESS) {
                thread_deallocate(thr);
            }
        }
        {
            thread_t hthr = nullptr;
            if (kernel_thread_start(gkx5x_usb_hid_thread, nullptr, &hthr) == KERN_SUCCESS) {
                thread_deallocate(hthr);
            }
        }
        setProperty("device-type", "Generic");
        IOLockLock(gate);
        runReadBench();
        IOLockUnlock(gate);
        OSReturn r_sf = OSKext::loadKextWithIdentifier(
            "com.apple.iokit.IOStorageFamily", false, false,
            kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
        OSReturn r_apfs = OSKext::loadKextWithIdentifier(
            "com.apple.filesystems.apfs", false, false,
            kOSKextExcludeNone, kOSKextExcludeNone, nullptr);
        const OSSymbol *drvSym = OSSymbol::withCStringNoCopy("IOBlockStorageDriver");
        const OSMetaClass *drvMeta = drvSym ? OSMetaClass::getMetaClassWithName(drvSym) : nullptr;
        OSSafeReleaseNULL(drvSym);
        printf("GkX5xXhciBlock: start() OK sf=0x%x apfs=0x%x cast=%p drv=%p\n",
               (unsigned)r_sf, (unsigned)r_apfs,
               this->metaCast("IOBlockStorageDevice"),
               drvMeta);
        SInt32 gen = 0;
        OSOrderedSet *matches = gIOCatalogue ? gIOCatalogue->findDrivers(this, &gen) : nullptr;
        printf("GkX5xXhciBlock: findDrivers count=%u gen=%d\n",
               matches ? matches->getCount() : 0u, (int)gen);
        if (matches) {
            OSCollectionIterator *it = OSCollectionIterator::withCollection(matches);
            if (it) {
                while (OSDictionary *d = OSDynamicCast(OSDictionary, it->getNextObject())) {
                    OSString *cls = OSDynamicCast(OSString, d->getObject("IOClass"));
                    printf("GkX5xXhciBlock:   cand IOClass=%s\n",
                           cls ? cls->getCStringNoCopy() : "?");
                }
                it->release();
            }
            matches->release();
        }
        registerService();
        return true;
    }

    void free() override {
        if (gate) { IOLockFree(gate); gate = nullptr; }
        IOBlockStorageDevice::free();
    }

    IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
    char *getVendorString() override {
        static bool logged = false;
        if (!logged) {
            logged = true;
            printf("GkX5xXhciBlock: acceptNewMedia -> getVendorString=[%s]\n", xhci->vendor);
        }
        return xhci->vendor[0] ? xhci->vendor : const_cast<char *>("GkX5xUSB");
    }
    char *getProductString() override { return xhci->product[0] ? xhci->product : const_cast<char *>("USB-C Mass Storage"); }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override { return const_cast<char *>("DWC3 xHCI BOT"); }
    IOReturn reportBlockSize(UInt64 *value) override {
        *value = xhci->block_size;
        printf("GkX5xXhciBlock: reportBlockSize=%u\n", xhci->block_size);
        return kIOReturnSuccess;
    }
    IOReturn reportEjectability(bool *value) override {
        *value = false;
        printf("GkX5xXhciBlock: reportEjectability=false\n");
        return kIOReturnSuccess;
    }
    IOReturn reportMaxValidBlock(UInt64 *value) override {
        *value = xhci->total_blocks - 1;
        printf("GkX5xXhciBlock: reportMaxValidBlock=%llu\n", (unsigned long long)(xhci->total_blocks - 1));
        return kIOReturnSuccess;
    }
    IOReturn reportMediaState(bool *present, bool *changed) override {
        *present = xhci->ready;
        if (changed) *changed = false;
        printf("GkX5xXhciBlock: reportMediaState present=%u\n", xhci->ready ? 1u : 0u);
        return kIOReturnSuccess;
    }
    IOReturn reportRemovability(bool *value) override {
        *value = false;
        printf("GkX5xXhciBlock: reportRemovability=false\n");
        return kIOReturnSuccess;
    }
    IOReturn reportWriteProtection(bool *value) override {
        *value = false;
        printf("GkX5xXhciBlock: reportWriteProtection=false\n");
        return kIOReturnSuccess;
    }
    IOReturn doSynchronizeCache() override {
        if (!xhci || !xhci->ready) return kIOReturnNotReady;
        IOLockLock(gate);
        gkx5x_gate_phase = 2;
        gkx5x_draw_dot2(0xffff00ffu);
        uint64_t ts0 = mach_absolute_time();
        uint8_t cdb[10] = {0x35, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        bot_scsi_direct(xhci, cdb, 10, 0, false);
        uint64_t dts = abs_to_us(mach_absolute_time() - ts0);
        g_io_stat.sync_cnt++;
        g_io_stat.sync_us += dts;
        if (dts > g_io_stat.sync_max_us) g_io_stat.sync_max_us = dts;
        gkx5x_gate_phase = 0;
        gkx5x_draw_dot2(0xff000080u);
        IOLockUnlock(gate);
        return kIOReturnSuccess;
    }
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
    IOReturn getWriteCacheState(bool *value) override { *value = false; return kIOReturnSuccess; }
    IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }

    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                              IOStorageAttributes *, IOStorageCompletion *completion) override {
        static uint32_t io_enter_count = 0;
        static uint32_t io_log_count = 0;
        uint32_t eidx = __atomic_add_fetch(&io_enter_count, 1u, __ATOMIC_RELAXED);
        gkx5x_xhci_io_entered = eidx;
        __atomic_add_fetch(&gkx5x_xhci_io_inflight, 1u, __ATOMIC_RELAXED);
        gkx5x_xhci_io_stage = 1;
        if (eidx <= 6) {
            printf("GkX5xXhciBlock: ENTER IO#%u dir=%u lba=%llu cnt=%llu len=%llu\n",
                   eidx, buffer ? (unsigned)buffer->getDirection() : 99u,
                   (unsigned long long)block, (unsigned long long)count,
                   buffer ? (unsigned long long)buffer->getLength() : 0ull);
        }
        if (!buffer || !completion || !completion->action || !count ||
            block >= xhci->total_blocks || count > xhci->total_blocks - block) {
            printf("GkX5xXhciBlock: BADARG IO#%u buf=%p comp=%p act=%p\n",
                   eidx, buffer, completion, completion ? (void *)completion->action : nullptr);
            __atomic_sub_fetch(&gkx5x_xhci_io_inflight, 1u, __ATOMIC_RELAXED);
            return kIOReturnBadArgument;
        }
        bool is_read = (buffer->getDirection() == kIODirectionIn);
        uint32_t bsz = xhci->block_size;
        uint64_t total_bytes = count * bsz;
        if (buffer->getLength() < total_bytes) {
            __atomic_sub_fetch(&gkx5x_xhci_io_inflight, 1u, __ATOMIC_RELAXED);
            return kIOReturnBadArgument;
        }

        uint32_t max_blks = kDataBufBytes / bsz;
        uint8_t *dbuf = xhci->arena_v + kOffDataBuf;
        uint64_t done_blks = 0;
        IOReturn result = kIOReturnSuccess;
        size_t bounce_cap = (total_bytes < kDataBufBytes) ? static_cast<size_t>(total_bytes) : static_cast<size_t>(kDataBufBytes);
        ActiveIoSlot *aslot = nullptr;
        void *me = reinterpret_cast<void *>(current_thread());
        for (int si = 0; si < 16; ++si) {
            void *expect = nullptr;
            if (__atomic_compare_exchange_n(&g_active_io[si].tid, &expect, me, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
                aslot = &g_active_io[si];
                aslot->lba = block;
                aslot->cnt = static_cast<uint32_t>(count);
                aslot->done = 0;
                aslot->dir = is_read ? 1u : 0u;
                aslot->stage = 1;
                aslot->cap = static_cast<uint32_t>(bounce_cap);
                aslot->enter_abs = mach_absolute_time();
                break;
            }
        }
        int bounce_pool_idx = -1;
        uint8_t *bounce = alloc_bounce_buf(bounce_cap, &bounce_pool_idx);

        while (done_blks < count) {
            uint32_t chunk = static_cast<uint32_t>((count - done_blks > max_blks) ? max_blks : (count - done_blks));
            uint32_t bytes = chunk * bsz;
            uint64_t off = done_blks * bsz;
            if (bounce) {
                if (!is_read) {
                    gkx5x_xhci_io_stage = 2;
                    if (aslot) aslot->stage = 2;
                    if (buffer->readBytes(off, bounce, bytes) != bytes) {
                        result = kIOReturnIOError;
                        break;
                    }
                }
                gkx5x_xhci_io_stage = 3;
                if (aslot) aslot->stage = 3;
                IOLockLock(gate);
                if (aslot) aslot->enter_abs = mach_absolute_time();
                gkx5x_gate_phase = 1;
                gkx5x_xhci_io_stage = 4;
                if (aslot) aslot->stage = 4;
                gkx5x_draw_dot2(0xffc000ffu);
                if (!is_read) memcpy(dbuf, bounce, bytes);
                result = transferBlocks(block + done_blks, chunk, is_read);
                if (is_read && result == kIOReturnSuccess) memcpy(bounce, dbuf, bytes);
                gkx5x_gate_phase = 0;
                gkx5x_draw_dot2(0xff000080u);
                IOLockUnlock(gate);
                if (result != kIOReturnSuccess) break;
                if (is_read) {
                    gkx5x_xhci_io_stage = 5;
                    if (aslot) aslot->stage = 5;
                    if (buffer->writeBytes(off, bounce, bytes) != bytes) {
                        result = kIOReturnIOError;
                        break;
                    }
                }
            } else {
                gkx5x_xhci_io_stage = 3;
                if (aslot) aslot->stage = 3;
                IOLockLock(gate);
                if (aslot) aslot->enter_abs = mach_absolute_time();
                gkx5x_gate_phase = 1;
                gkx5x_xhci_io_stage = 4;
                if (aslot) aslot->stage = 4;
                gkx5x_draw_dot2(0xffc000ffu);
                if (!is_read && buffer->readBytes(off, dbuf, bytes) != bytes) {
                    result = kIOReturnIOError;
                } else {
                    result = transferBlocks(block + done_blks, chunk, is_read);
                    if (is_read && result == kIOReturnSuccess && buffer->writeBytes(off, dbuf, bytes) != bytes) {
                        result = kIOReturnIOError;
                    }
                }
                gkx5x_gate_phase = 0;
                gkx5x_draw_dot2(0xff000080u);
                IOLockUnlock(gate);
                if (result != kIOReturnSuccess) break;
            }
            done_blks += chunk;
            if (aslot) aslot->done = static_cast<uint32_t>(done_blks);
        }
        gkx5x_xhci_io_stage = 6;
        if (aslot) aslot->stage = 6;
        free_bounce_buf(bounce, bounce_cap, bounce_pool_idx);

        uint32_t idx = __atomic_add_fetch(&io_log_count, 1u, __ATOMIC_RELAXED);
        gkx5x_xhci_io_count = idx;
        if (idx <= 8 || result != kIOReturnSuccess) {
            printf("GkX5xXhciBlock: IO#%u %s lba=%llu cnt=%llu res=0x%x\n",
                   idx, is_read ? "R" : "W",
                   (unsigned long long)block, (unsigned long long)count,
                   (unsigned)result);
        }

        gkx5x_xhci_io_stage = 7;
        if (aslot) aslot->stage = 7;
        completion->action(completion->target, completion->parameter, result, done_blks * bsz);
        gkx5x_xhci_io_stage = 0;
        if (aslot) __atomic_store_n(&aslot->tid, nullptr, __ATOMIC_RELEASE);
        __atomic_sub_fetch(&gkx5x_xhci_io_inflight, 1u, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(GkX5xXhciBlock, IOBlockStorageDevice)

namespace {

static bool media_belongs_to_gkx5x(IOService *media) {
    if (!media || !g_gkx5x_block) return false;
    IOService *cur = media;
    for (int depth = 0; depth < 16 && cur; ++depth) {
        if (cur == g_gkx5x_block) return true;
        cur = cur->getProvider();
    }
    return false;
}

static bool extract_media_bsd(IOService *media, dev_t *out_dev, char *path, size_t path_len, uint64_t *out_size) {
    if (!media) return false;
    OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
    OSNumber *mjr  = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
    OSNumber *mnr  = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
    if (!name || !mjr || !mnr || !name->getLength()) return false;
    uint64_t major_v = mjr->unsigned64BitValue();
    uint64_t minor_v = mnr->unsigned64BitValue();
    if (major_v > 255 || minor_v > 0xffffff) return false;
    if (out_dev) *out_dev = makedev(static_cast<int>(major_v), static_cast<int>(minor_v));
    if (path && path_len >= 6) {
        if (name->getLength() + 6 > path_len) return false;
        snprintf(path, path_len, "/dev/%s", name->getCStringNoCopy());
    }
    if (out_size) {
        OSNumber *sz = OSDynamicCast(OSNumber, media->getProperty("Size"));
        *out_size = sz ? sz->unsigned64BitValue() : 0;
    }
    return true;
}

static IOService *find_media_by_dev(dev_t device) {
    if (device == NODEV) return nullptr;
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    if (!matching) return nullptr;
    OSIterator *it = IOService::getMatchingServices(matching);
    matching->release();
    if (!it) return nullptr;
    IOService *found = nullptr;
    while (OSObject *obj = it->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, obj);
        if (!media) continue;
        dev_t d = NODEV;
        if (extract_media_bsd(media, &d, nullptr, 0, nullptr) && d == device) {
            media->retain();
            found = media;
            break;
        }
    }
    it->release();
    return found;
}

static IOService *wait_media_by_uuid(const char *uuid) {
    if (!uuid || strlen(uuid) != 36) return nullptr;
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    OSDictionary *props = OSDictionary::withCapacity(1);
    OSString *wanted = OSString::withCString(uuid);
    if (!matching || !props || !wanted) {
        OSSafeReleaseNULL(wanted);
        OSSafeReleaseNULL(props);
        OSSafeReleaseNULL(matching);
        return nullptr;
    }
    bool ready = props->setObject("UUID", wanted) && matching->setObject("IOPropertyMatch", props);
    wanted->release();
    props->release();
    IOService *media = ready ? IOService::waitForMatchingService(matching, 15000000000ULL) : nullptr;
    matching->release();
    return media;
}

static void gkx5x_xhci_startup(void) {
    printf("GkX5xXhciBlock: early xHCI bringup starting...\n");
    if (!xhci_bringup(&g_xhci)) {
        printf("GkX5xXhciBlock: early xHCI bringup found no mass storage\n");
    } else {
        bootlog_locate_usb(&g_xhci);
    }
}

STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, gkx5x_xhci_startup);

} // namespace

extern "C" {

int native_verified_block_root_authorized(dev_t device) {
    IOService *media = find_media_by_dev(device);
    bool ok = media && media_belongs_to_gkx5x(media);
    OSSafeReleaseNULL(media);
    return ok ? 1 : 0;
}

int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size) {
    if (!uuid || !device || !path || size < 6) return 0;
    *device = NODEV;
    path[0] = 0;
    IOService *media = wait_media_by_uuid(uuid);
    if (!media) {
        printf("GkX5xXhciBlock: volume %s not found\n", uuid);
        return 0;
    }
    bool ok = media_belongs_to_gkx5x(media) && extract_media_bsd(media, device, path, size, nullptr);
    OSSafeReleaseNULL(media);
    printf("GkX5xXhciBlock: volume %s -> %s (ok=%u)\n", uuid, ok ? path : "?", ok ? 1u : 0u);
    return ok ? 1 : 0;
}

int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48]) {
    if (!digest) return 0;
    memset(digest, 0, 48);
    if (!uuid || strlen(uuid) != 36) return 0;
    IOService *media = find_media_by_dev(device);
    bool ok = false;
    if (media && media_belongs_to_gkx5x(media)) {
        OSString *id = OSDynamicCast(OSString, media->getProperty("UUID"));
        if (id && strcmp(id->getCStringNoCopy(), uuid) == 0) {
            SHA384_CTX ctx;
            SHA384_Init(&ctx);
            SHA384_Update(&ctx, uuid, 36);
            SHA384_Final(digest, &ctx);
            ok = true;
        }
    }
    OSSafeReleaseNULL(media);
    return ok ? 1 : 0;
}

static IOService *find_media_by_name_on_gkx5x(const char *wanted_name) {
    if (!wanted_name || !g_gkx5x_block) return nullptr;
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    if (!matching) return nullptr;
    OSIterator *it = IOService::getMatchingServices(matching);
    matching->release();
    if (!it) return nullptr;
    IOService *found = nullptr;
    while (OSObject *obj = it->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, obj);
        if (!media || !media_belongs_to_gkx5x(media)) continue;
        const char *nm = media->getName();
        if (nm && strcmp(nm, wanted_name) == 0) {
            media->retain();
            found = media;
            break;
        }
    }
    it->release();
    return found;
}

int native_ram_block_volume_seed(const char *uuid, dev_t *device, char *path, size_t size,
                                 uint64_t *base, uint64_t *bytes, uint8_t digest[32]) {
    if (!uuid || !device || !path || size < 6 || !base || !bytes || !digest) return 0;
    *device = NODEV;
    path[0] = 0;
    *base = 0;
    *bytes = 0;
    memset(digest, 0, 32);
    IOService *media = wait_media_by_uuid(uuid);
    if (!media) {
        media = find_media_by_name_on_gkx5x("Data");
        if (media) {
            printf("GkX5xXhciBlock: Data volume fallback matched by name 'Data'\n");
        }
    }
    if (!media) {
        printf("GkX5xXhciBlock: Data volume %s not found\n", uuid);
        return 0;
    }
    uint64_t sz = 0;
    bool ok = media_belongs_to_gkx5x(media) && extract_media_bsd(media, device, path, size, &sz) && sz >= 4096;
    if (ok) {
        *bytes = sz & ~4095ull;
        SHA256_CTX ctx;
        SHA256_Init(&ctx);
        SHA256_Update(&ctx, uuid, strlen(uuid));
        SHA256_Final(digest, &ctx);
    }
    OSSafeReleaseNULL(media);
    printf("GkX5xXhciBlock: Data volume %s -> %s size=%llu (ok=%u)\n",
           uuid, ok ? path : "?", (unsigned long long)*bytes, ok ? 1u : 0u);
    return ok ? 1 : 0;
}

} // extern "C"
''')

arguments = record['arguments']
command = []
index = 0
while index < len(arguments):
    value = arguments[index]
    if value == record['file']:
        command.append(str(source))
    elif value == '-o':
        command.extend(['-o', str(object_file)])
        index += 1
    elif value == '-Xclang' and index + 1 < len(arguments) and arguments[index + 1].startswith('-W'):
        index += 1
    elif not value.startswith('-W'):
        command.append(value)
    index += 1

command.extend([
    '-Wall', '-Wextra', '-Wno-unused-parameter',
    '-Wno-c99-designator', '-Wno-reorder-init-list',
    '-Wno-deprecated-enum-enum-conversion', '-Wno-unnecessary-virtual-specifier',
    '-mgeneral-regs-only',
    '-I', str(ROOT / '.cache/xnu-work/osfmk'),
    '-I', str(ROOT / 'build/storage-abi/include'),
])

subprocess.run(command, cwd=record['directory'], check=True)

# Bind undefined IOBlockStorageDevice symbols to the pinned 21H461 prelinked
# com.apple.iokit.IOStorageFamily addresses (slide = -0x1000000).
STORAGE_BINDINGS = {
    '__ZTV20IOBlockStorageDevice': 0xfffffff005cb44c0,
    '__ZN20IOBlockStorageDevice10gMetaClassE': 0xfffffff006add1d0,
    '__ZN20IOBlockStorageDeviceC2EPK11OSMetaClass': 0xfffffff00496ed98,
    '__ZN20IOBlockStorageDeviceD2Ev': 0xfffffff00496edb8,
    '__ZN20IOBlockStorageDevice4initEP12OSDictionary': 0xfffffff00496ee30,
    '__ZNK20IOBlockStorageDevice11getPropertyEPK8OSSymbol': 0xfffffff00496ee88,
    '__ZN20IOBlockStorageDevice13setPropertiesEP8OSObject': 0xfffffff00496ef38,
    '__ZN20IOBlockStorageDevice18getWriteCacheStateEPb': 0xfffffff00496f038,
    '__ZN20IOBlockStorageDevice18setWriteCacheStateEb': 0xfffffff00496f044,
    '__ZN20IOBlockStorageDevice11requestIdleEv': 0xfffffff00496f050,
    '__ZN20IOBlockStorageDevice7doUnmapEP26IOBlockStorageDeviceExtentjj': 0xfffffff00496f05c,
    '__ZN20IOBlockStorageDevice13doSetPriorityEP26IOBlockStorageDeviceExtentjh': 0xfffffff00496f068,
    '__ZN20IOBlockStorageDevice18doSynchronizeCacheEv': 0xfffffff00496f074,
    '__ZN20IOBlockStorageDevice13doSynchronizeEyyj': 0xfffffff00496f080,
    '__ZN20IOBlockStorageDevice20doGetProvisionStatusEyyPjP35IOBlockStorageProvisionDeviceExtenty': 0xfffffff00496f08c,
}

undef_out = subprocess.check_output(['xcrun', 'nm', '-u', str(object_file)], text=True)
needed = sorted({line.strip() for line in undef_out.splitlines() if 'IOBlockStorageDevice' in line})
missing = [sym for sym in needed if sym not in STORAGE_BINDINGS]
if missing:
    raise SystemExit(f'Missing IOBlockStorageDevice bindings: {missing}')

target = next(v for v in record['arguments'] if v.startswith('--target='))
asm_file = output / 'StorageBindings.S'
bind_obj = output / 'StorageBindings.o'
asm_file.write_text(''.join(
    f'.globl {sym}\n.set {sym}, {STORAGE_BINDINGS[sym]:#x}\n' for sym in needed
))
subprocess.run([
    record['arguments'][0], target, '-c', str(asm_file), '-o', str(bind_obj),
], check=True)

archive.unlink(missing_ok=True)
subprocess.run(['xcrun', 'ar', 'rcs', archive, object_file, bind_obj], check=True)
print(f'gkx5x shim: {archive} ({len(needed)} storage bindings)')
