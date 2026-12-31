#!/usr/bin/env python3
"""Build GopFramebuffer (NativeLegacyDisplay + NativeGOPPresenter) and AppleKeyStoreState for gkx5x (SC8180XP / 21H461)."""
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/native-legacy-display'
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from native_prelink import macho, backed_offset, exports
from kernel_target import ARCH, IOS_VERSION, TRIPLE

if ARCH != 'arm64' or IOS_VERSION.split('.')[0] != '17':
    raise SystemExit('gkx5x legacy display builder targets arm64 iPadOS 17 (21H461)')


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=120, **kw)


def require(v, why):
    if not v:
        raise SystemExit(why)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def find_llvm_objcopy():
    for cand in (
        '/opt/unixnu-linux/llvm/bin/llvm-objcopy',
        '/opt/homebrew/opt/llvm/bin/llvm-objcopy',
        '/usr/local/opt/llvm/bin/llvm-objcopy',
        shutil.which('llvm-objcopy'),
    ):
        if cand and Path(cand).is_file():
            return str(cand)
    raise SystemExit('llvm-objcopy not found')


# Locate a 21H461 kernel image to verify all IOMobileGraphicsFamily & IOSurface
# addresses. Prefer the prelinked output of a previous build; in a clean tree
# (CI) it does not exist yet when archives run, so fall back to the decompressed
# original kernelcache fetched from the IPSW (out/ipsw/<build>/), which carries
# the same kext symbols at the same addresses.
_candidates = [Path(os.environ['UNIXNU_KERNELCACHE'])] if os.environ.get('UNIXNU_KERNELCACHE') else []
_candidates.append(ROOT.parent / 'kernel/kernel.macho')
_candidates += sorted(ROOT.parents[1].glob('ipsw/*/kernelcache.decompressed'))
candidate = next((p for p in _candidates if p.is_file()), None)
require(candidate is not None,
        'Expected prelinked 21H461 kernel or fetched kernelcache; tried: '
        + ', '.join(str(p) for p in _candidates))
old = candidate.read_bytes()
old_image = macho(old)


def _try_read(va, n):
    try:
        at = backed_offset(old_image['segments'], va, n, len(old))
        return old[at:at + n]
    except Exception:
        return None


# Prelinked kernel.macho uses --slide=-0x1000000; raw IPSW kernelcache.decompressed is unslid (+0x1000000).
va_bias = 0
for _cand_bias in (0, 0x1000000):
    _raw = _try_read(0xfffffff00577b324 + _cand_bias, 12)
    if _raw and len(_raw) == 12:
        _a, _b, _c = struct.unpack('<3I', _raw)
        if _a & 0x9f00001f == 0x90000008 and _b & 0xffc003ff == 0x91000108 and _c == 0x91004108:
            va_bias = _cand_bias
            break
names = {n: v - va_bias for v, group in exports(old, old_image).items() for n in group}


def read(va, n):
    at = backed_offset(old_image['segments'], va + va_bias, n, len(old))
    return old[at:at + n]


def read_ptrs(va, count):
    return tuple((v - va_bias if v else 0) for v in struct.unpack(f'<{count}Q', read(va, count * 8)))


def vptr(pc):
    a, b, c = struct.unpack('<3I', read(pc, 12))
    require(a & 0x9f00001f == 0x90000008 and b & 0xffc003ff == 0x91000108 and c == 0x91004108,
            f'Unexpected constructor ADRP/ADD/vptr header at {pc:#x}')
    imm = ((a >> 5) & 0x7ffff) * 4 + ((a >> 29) & 3)
    if imm & (1 << 20):
        imm -= 1 << 21
    return (pc & ~4095) + (imm << 12) + ((b >> 10) & 4095) + 16


def branch(pc):
    w = struct.unpack('<I', read(pc, 4))[0]
    require(w & 0xfc000000 == 0x94000000, f'Expected BL at {pc:#x}')
    val = w & 0x3ffffff
    return pc + 4 * (val - (1 << 26) if val & (1 << 25) else val)


base_vptr = vptr(0xfffffff00577b324)
service_vptr = vptr(0xfffffff00577b51c)
legacy_vptr = vptr(0xfffffff0057865d8)
require(branch(0xfffffff0057865fc) == 0xfffffff00577b510 and
        branch(0xfffffff00577b540) == 0xfffffff00577b318 and
        branch(0xfffffff005786630) == 0xfffffff00577b55c,
        'Legacy -> Service -> Framebuffer constructor/destructor chain mismatch')

legacy = read_ptrs(legacy_vptr, 358)
require(all(legacy) and read(legacy_vptr + 358 * 8, 24) == bytes(24),
        'Expected 358-slot IOMobileFramebufferLegacy vtable')
pure = [i for i, va in enumerate(legacy) if va == names['___cxa_pure_virtual']]
require(pure == [211, 213, 245, 246, 306, 307, 337, 338, 345], f'Unexpected abstract slots: {pure}')

# Generate OriginalLegacyFramebufferABI.h
header = '''// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];};
static constexpr unsigned kLegacyVsyncClients=5592;
static constexpr unsigned kRequestRect0=17,kRequestRect1=81,kRequestMasks=792,kRequestOptions=804,kRequestDims=816,kRequestSurfaces=2624;
#define NATIVE_LEGACY_LEAVES(LEAF) LEAF(211) LEAF(245) LEAF(246) LEAF(306) LEAF(307) LEAF(338) LEAF(345)
class IOMobileFramebufferLegacy : public IOService {
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[0x18a0-sizeof(IOService)];
public:
 void installBootDimensions(uint32_t width,uint32_t height) {
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5808)=width;
  *reinterpret_cast<uint32_t *>(reinterpret_cast<unsigned char *>(this)+5812)=height;
 }
 const OriginalLegacySwapRequest *pendingSwapRequest() const {
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+5480,sizeof(request));return request;
 }
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {
  if(!request)return nullptr;
  const OriginalLegacySwapRequest *next=nullptr;
  memcpy(&next,reinterpret_cast<const unsigned char *>(request)+2960,sizeof(next));return next;
 }
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+5472,8);memcpy(&head,self+5480,8);memcpy(&tail,self+5488,8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+2960,8);memcpy(&previous,bytes+2968,8);
  if(previous!=self+5480)return false;
  if(next) {
   const void *link=self+5480;
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+2968,&link,8);
  } else if(tail!=bytes+2960)return false;
  memcpy(self+5472,&request,8);
  if(next) {memcpy(self+5480,&next,8);}
  else {const void *empty=nullptr,*emptyTail=self+5480;memcpy(self+5480,&empty,8);memcpy(self+5488,&emptyTail,8);}
  return true;
 }
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
for i in range(168, 358):
    if i == 184:
        header += ' virtual bool isMainDisplay();\n'
    elif i == 188:
        header += ' virtual IOReturn getDotPitch(uint32_t *);\n'
    elif i == 213:
        header += ' virtual IOReturn supportedFrameInfo(uint32_t,uint32_t *,char *,uint32_t *)=0;\n'
    elif i == 249:
        header += ' virtual void getDisplayDimensions(uint32_t *,uint32_t *);\n'
    elif i == 290:
        header += ' virtual void kickSwapQueue();\n'
    elif i == 296:
        header += ' virtual bool validateSwap(const OriginalLegacySwapRequest *);\n'
    elif i == 295:
        header += ' virtual void completeCurrentSwap();\n'
    elif i == 337:
        header += ' virtual IOReturn collectCompletionReports(uint32_t,void *,uint32_t *,uint32_t)=0;\n'
    elif i == 288:
        header += ' virtual bool startHardware();\n'
    elif i == 354:
        header += ' virtual int applyStateRequest(OriginalLegacyStateRequest *,bool);\n'
    elif i == 301:
        header += ' virtual bool getRefreshAttributes(uint64_t *,bool);\n'
    elif i in pure:
        header += f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n'
    else:
        header += f' virtual __attribute__((deprecated("Unclassified ABI: never call from source"))) void opaque{i}();\n'
header += '};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)==0x18a0,"Actual original instance extent");\n'
(OUT / 'OriginalLegacyFramebufferABI.h').write_text(header)

# Compile NativeLegacyDisplay.o
print(run(['python3', ROOT / 'scripts/build-arm-driver.py', 'NativeLegacyDisplay'], text=True), end='')
obj = OUT / 'NativeLegacyDisplay.o'
raw = obj.read_bytes()
image = macho(raw)
st = next(p for c, p, _ in image['commands'] if c == 2)
sy, count, strings, _ = struct.unpack_from('<4I', raw, st + 8)
symbols = []
for i in range(count):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', raw, sy + i * 16)
    symbols.append((raw[strings + ix:raw.index(b'\0', strings + ix)].decode(), va, kind))
vtable = next(va for name, va, _ in symbols if name == '__ZTV19NativeLegacyDisplay')
relocations = {}
for segment in image['segments']:
    for sec in segment['sections']:
        if sec['va'] <= vtable < sec['va'] + sec['size']:
            ro, rc = struct.unpack_from('<2I', raw, sec['command_offset'] + 56)
            for i in range(rc):
                offset, bits = struct.unpack_from('<2I', raw, ro + i * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    relocations[sec['va'] + offset] = symbols[bits & 0xffffff][0]
compiled = [relocations.get(vtable + 16 + i * 8) for i in range(358)]
require(all(compiled) and vtable + 16 + 358 * 8 not in relocations, 'Exact 358-entry NativeLegacyDisplay vtable')

bindings = {
    '__ZN25IOMobileFramebufferLegacyC2EPK11OSMetaClass': 0xfffffff0057865cc,
    '__ZN25IOMobileFramebufferLegacyD2Ev': 0xfffffff005786618,
    '__ZN25IOMobileFramebufferLegacy10gMetaClassE': 0xfffffff006b35940,
    '__ZTV25IOMobileFramebufferLegacy': legacy_vptr - 16,
}
owned, native = [], []
for i, name in enumerate(compiled):
    expected = legacy[i]
    if name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
        owned.append(i)
    elif '25IOMobileFramebufferLegacy' in name:
        require(i not in pure, f'Unresolved abstract slot {i}')
        bindings[name] = expected
    else:
        require(i < 168 and names.get(name) == expected, f'Inherited base mismatch at slot {i}: {name}')
        native.append(i)
undefined = {n for n, _, k in symbols if k == 1 and 'IOMobileFramebufferLegacy' in n}
require(undefined == set(bindings), f'Binding mismatch: undef={undefined - set(bindings)} extra={set(bindings) - undefined}')

# IOSurface getters + vsync/refresh symbols (verified byte-for-byte against 21H461)
for name, address, field, wide in [
    ('descriptor', 0xfffffff004b9ead0, 48, True),
    ('width',      0xfffffff004b9ebbc, 88, True),
    ('height',     0xfffffff004b9ebc4, 96, True),
    ('stride',     0xfffffff004b9ebd4, 104, True),
    ('allocation', 0xfffffff004b9ebfc, 144, True),
    ('format',     0xfffffff004b9ebac, 128, False),
    ('planes',     0xfffffff004b9ebf4, 152, False),
]:
    expected = (0xf9400000 if wide else 0xb9400000) | ((field // (8 if wide else 4)) << 10)
    require(read(address, 8) == struct.pack('<2I', expected, 0xd65f03c0), f'IOSurface getter mismatch: {name}')
    bindings['_native_legacy_surface_' + name] = address

require(read(0xfffffff005796720, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0831ff8'), 'vsync sender mismatch')
bindings['_native_legacy_vsync_notify'] = 0xfffffff005796720
require(read(0xfffffff00579ebb8, 16) == bytes.fromhex('ff0302d1fd7b07a9fdc30191a0031ff8'), 'setDisplayRefreshProperties mismatch')
bindings['_native_legacy_set_refresh_properties'] = 0xfffffff00579ebb8

# Generate OriginalPMGRABI.h, GuardedPMGRSlots.inc, and GkX5xPlatformPower.cpp (ApplePMGR + ApplePMGRNub stub for AMFI)
pmgr_hdr = '''// Generated exact ApplePMGR storage/slot ABI for 21H461.
#pragma once
#include <IOKit/IOPMGR.h>
class ApplePMGR : public IOPMGR {
 OSDeclareAbstractStructors(ApplePMGR)
 unsigned char originalPrivate[0x4b8a8-sizeof(IOPMGR)];
public:
'''
pmgr_guards = ''
for i in range(177, 340):
    if i == 320:
        pmgr_hdr += ' virtual uint32_t readAon();\n'
    elif i == 321:
        pmgr_hdr += ' virtual void writeAon(uint64_t);\n'
    else:
        pmgr_hdr += f' virtual void opaque{i}() = 0;\n'
        pmgr_guards += f' void opaque{i}() override {{ gkx5x_pmgr_unavailable({i}); }}\n'
pmgr_hdr += '};\nstatic_assert(sizeof(ApplePMGR)==0x4b8a8,"Original ApplePMGR storage");\n'
(OUT / 'OriginalPMGRABI.h').write_text(pmgr_hdr)
(OUT / 'GuardedPMGRSlots.inc').write_text(pmgr_guards)

pmgr_cpp = OUT / 'GkX5xPlatformPower.cpp'
pmgr_cpp.write_text(r'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal ApplePMGR + ApplePMGRNub publication for 21H461 AMFI (no clocks/sleep/reset).
#include "OriginalPMGRABI.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
kern_return_t OSKextLoadKextWithIdentifier(const char *);
void gkx5x_pmgr_static_init(void) __asm__("__GLOBAL__sub_I_GkX5xPlatformPower.cpp");
IOService *gkx5x_original_pmgr_nub_create(IORegistryEntry *, ApplePMGR *);
uint32_t gkx5x_original_pmgr_nub_read(IOService *);
void gkx5x_original_pmgr_nub_write(IOService *, uint64_t);
}

__attribute__((noreturn)) static void gkx5x_pmgr_unavailable(unsigned slot) {
    panic("GkX5xPlatformPower: unimplemented ApplePMGR slot %u", slot);
}

class GkX5xPlatformPower : public ApplePMGR {
    OSDeclareDefaultStructors(GkX5xPlatformPower)
public:
    void enableCPUCore(unsigned, uint64_t) override { gkx5x_pmgr_unavailable(168); }
    void enableCPUCore(unsigned) override { gkx5x_pmgr_unavailable(169); }
    void disableCPUCore(unsigned) override { gkx5x_pmgr_unavailable(170); }
    void enableCPUCluster(unsigned) override { gkx5x_pmgr_unavailable(171); }
    void disableCPUCluster(unsigned) override { gkx5x_pmgr_unavailable(172); }
    void initCPUIdle(ml_processor_info_t *) override { gkx5x_pmgr_unavailable(173); }
    void enterCPUIdle(UInt64 *) override { gkx5x_pmgr_unavailable(174); }
    void exitCPUIdle(UInt64 *) override { gkx5x_pmgr_unavailable(175); }
    void updateCPUIdle(UInt64 *) override { gkx5x_pmgr_unavailable(176); }
#include "GuardedPMGRSlots.inc"
};
OSDefineMetaClassWithInit(GkX5xPlatformPower, ApplePMGR, )
OSMetaClassConstructorInit(GkX5xPlatformPower, ApplePMGR, )
OSDefineBasicStructors(GkX5xPlatformPower, ApplePMGR)
void *GkX5xPlatformPower::operator new(size_t size) { return OSObject::operator new(size); }
void GkX5xPlatformPower::operator delete(void *memory, size_t size) { OSObject::operator delete(memory, size); }
static_assert(sizeof(GkX5xPlatformPower) == 0x4b8a8, "Exact ApplePMGR storage");

static const OSMetaClass *pmgr_lookup(const char *text) {
    const OSSymbol *name = OSSymbol::withCString(text);
    const OSMetaClass *meta = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    OSSafeReleaseNULL(name);
    return meta;
}

extern "C" void gkx5x_pmgr_probe(void) {
    static bool ran = false;
    if (ran) return;
    ran = true;
    kern_return_t rc = OSKextLoadKextWithIdentifier("com.apple.driver.ApplePMGR");
    if (rc) { printf("GkX5xPMGR: load ApplePMGR failed 0x%x\n", (unsigned)rc); return; }
    const OSMetaClass *parent = pmgr_lookup("ApplePMGR");
    const OSMetaClass *nubMeta = pmgr_lookup("ApplePMGRNub");
    if (!parent || parent != &ApplePMGR::gMetaClass || parent->getClassSize() != 0x4b8a8 ||
        !nubMeta || nubMeta->getClassSize() != 0x740) {
        printf("GkX5xPMGR: meta mismatch parent=%p nub=%p\n", parent, nubMeta);
        return;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { printf("GkX5xPMGR: preModLoad failed\n"); return; }
    gkx5x_pmgr_static_init();
    rc = OSMetaClass::postModLoad(handle);
    if (rc) { printf("GkX5xPMGR: postModLoad failed 0x%x\n", (unsigned)rc); return; }
    GkX5xPlatformPower *provider = new GkX5xPlatformPower;
    IORegistryEntry *desc = new IORegistryEntry;
    IOService *nub = nullptr;
    IOService *platform = IOService::getPlatform();
    if (provider && desc && platform && provider->init() && desc->init()) {
        desc->setName("gkx5x-platform-power");
        nub = gkx5x_original_pmgr_nub_create(desc, provider);
        if (nub && nub->getMetaClass() == nubMeta && provider->metaCast("ApplePMGR")) {
            if (provider->attach(platform) && provider->start(platform)) {
                if (nub->attach(provider) && nub->start(provider)) {
                    provider->registerService(kIOServiceSynchronous);
                    nub->registerService(kIOServiceSynchronous);
                    OSSafeReleaseNULL(desc);
                    printf("GkX5xPMGR: ApplePMGR + ApplePMGRNub published!\n");
                    return;
                }
                nub->detach(provider);
                provider->stop(platform);
            }
            provider->detach(platform);
        }
    }
    OSSafeReleaseNULL(nub);
    OSSafeReleaseNULL(desc);
    OSSafeReleaseNULL(provider);
    printf("GkX5xPMGR: failed to publish ApplePMGRNub\n");
}
''')

r_pmgr = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
pmgr_cmd, pmgr_args, pi = [], r_pmgr['arguments'], 0
pmgr_obj = OUT / 'GkX5xPlatformPower.o'
while pi < len(pmgr_args):
    v = pmgr_args[pi]
    if v == r_pmgr['file']:
        pmgr_cmd.append(str(pmgr_cpp))
    elif v == '-o':
        pmgr_cmd += ['-o', str(pmgr_obj)]
        pi += 1
    elif v == '-Xclang' and pi + 1 < len(pmgr_args) and pmgr_args[pi + 1].startswith('-W'):
        pi += 1
    elif not v.startswith('-W'):
        pmgr_cmd.append(v)
    pi += 1
pmgr_cmd += ['-Wall', '-Wextra', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier',
             '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
             '-mgeneral-regs-only', '-I', str(OUT), '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(pmgr_cmd, cwd=r_pmgr['directory'])

pmgr_raw = pmgr_obj.read_bytes()
pmgr_img = macho(pmgr_raw)
pmgr_st = next(p for c, p, _ in pmgr_img['commands'] if c == 2)
psy, pcount, pstrings, _ = struct.unpack_from('<4I', pmgr_raw, pmgr_st + 8)
psymbols = []
for idx in range(pcount):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', pmgr_raw, psy + idx * 16)
    psymbols.append((pmgr_raw[pstrings + ix:pmgr_raw.index(b'\0', pstrings + ix)].decode(), va, kind))
pvtable = next(va for name, va, _ in psymbols if name == '__ZTV18GkX5xPlatformPower')
prelocs = {}
for seg in pmgr_img['segments']:
    for sec in seg['sections']:
        if sec['va'] <= pvtable < sec['va'] + sec['size']:
            ro, rc_cnt = struct.unpack_from('<2I', pmgr_raw, sec['command_offset'] + 56)
            for idx in range(rc_cnt):
                off, bits = struct.unpack_from('<2I', pmgr_raw, ro + idx * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    prelocs[sec['va'] + off] = psymbols[bits & 0xffffff][0]
pentries = [prelocs.get(pvtable + 16 + idx * 8) for idx in range(340)]
require(all(pentries) and pvtable + 16 + 340 * 8 not in prelocs, 'Exact 340-entry GkX5xPlatformPower vtable')
bindings.update({
    '__ZN9ApplePMGRC2EPK11OSMetaClass': 0xfffffff0049f003c,
    '__ZN9ApplePMGRD2Ev': 0xfffffff0049f019c,
    '__ZN9ApplePMGR10gMetaClassE': 0xfffffff006adf490,
    '_gkx5x_original_pmgr_nub_create': 0xfffffff004a22568,
    '_gkx5x_original_pmgr_nub_read': 0xfffffff004a24adc,
    '_gkx5x_original_pmgr_nub_write': 0xfffffff004a230ec,
})
for slot in (320, 321):
    name = pentries[slot]
    require('9ApplePMGR' in name, f'Expected ApplePMGR AON method at slot {slot}: {name}')
    bindings[name] = read_ptrs(0xfffffff005ce26d8 + slot * 8, 1)[0]

# Generate OriginalHidDeviceABI.h and GkX5xHidInput.cpp (virtual IOHIDDevice under IOHIDResource for 21H461)
hid_vptr = 0xfffffff005d045c0
hid_methods = read_ptrs(hid_vptr, 207)
require(hid_methods[181] == 0xfffffff004add0c4 and
        read(0xfffffff004ad94f8, 16) == bytes.fromhex('fd7bbfa9fd0300912bd90094489100f0'),
        'Exact 21H461 IOHIDDevice ABI check')
hid_hdr = '''// Generated exact IOHIDDevice ABI for 21H461.
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
class IOHIDDevice : public IOService {
 OSDeclareAbstractStructors(IOHIDDevice)
 unsigned char originalPrivate[0xd0-sizeof(IOService)];
public:
 using IOService::setProperty;
 IOReturn Dispatch(IORPC) override;
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 bool setProperty(const OSSymbol *,OSObject *) override;
 bool willTerminate(IOService *,IOOptionBits) override;
 IOReturn configureReport(IOReportChannelList *,IOReportConfigureAction,void *,void *) override;
 IOReturn updateReport(IOReportChannelList *,IOReportUpdateAction,void *,void *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 IOReturn message(UInt32,IOService *,void *) override;
 IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **) override;
'''
for hi in range(168, 207):
    if hi == 171:
        hid_hdr += ' virtual OSString *newTransportString() const;\n'
    elif hi == 173:
        hid_hdr += ' virtual OSString *newProductString() const;\n'
    elif hi == 180:
        hid_hdr += ' virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const=0;\n'
    elif hi == 181:
        hid_hdr += ' virtual IOReturn handleReport(IOMemoryDescriptor *,unsigned,IOOptionBits);\n'
    else:
        hid_hdr += f' virtual __attribute__((deprecated("Unqualified HID slot"))) void opaque{hi}();\n'
hid_hdr += '};\nstatic_assert(sizeof(IOHIDDevice)==0xd0,"Original IOHIDDevice size");\n'
(OUT / 'OriginalHidDeviceABI.h').write_text(hid_hdr)

hid_cpp = OUT / 'GkX5xHidInput.cpp'
hid_cpp.write_text(r'''// Virtual IOHIDDevice (Keyboard + Consumer Control + 10-finger Touch Screen)
// published under IOHIDResource for backboardd, matching kernel IOHIDEventDriver.
#include "OriginalHidDeviceABI.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
void gkx5x_hid_static_init(void) __asm__("__GLOBAL__sub_I_GkX5xHidInput.cpp");
int printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
uintptr_t ml_io_map(uintptr_t phys_addr, size_t size);
extern volatile uint32_t native_legacy_retirement_calls;
extern volatile uint32_t native_legacy_swap_validation_calls;
}

// Report 1: Boot Keyboard + Report 2: Consumer (Menu/Home, Power, Vol+, Vol-) inside Keyboard collection
// so kernel IOHIDEventDriver matches cleanly with HIDDefaultBehavior=true.
// Report 3: 10-finger Touch Screen Digitizer (0..32767 normalized coordinates).
#define GKX5X_FINGER_DESC \
    0x09,0x22,0xa1,0x02, \
    0x09,0x42,0x15,0x00,0x25,0x01,0x75,0x01,0x95,0x01,0x81,0x02, \
    0x09,0x47,0x81,0x02, \
    0x75,0x06,0x95,0x01,0x81,0x03, \
    0x09,0x51,0x75,0x08,0x95,0x01,0x15,0x00,0x26,0xff,0x00,0x81,0x02, \
    0x05,0x01,0x09,0x30,0x15,0x00,0x26,0xff,0x7f,0x75,0x10,0x95,0x01,0x81,0x02, \
    0x09,0x31,0x81,0x02, \
    0x05,0x0d,0xc0,

static const uint8_t kGkX5xHidReportDescriptor[] = {
    // Keyboard Application Collection (Usage Page 0x01, Usage 0x06)
    0x05,0x01,0x09,0x06,0xa1,0x01,
      0x85,0x01,
      0x05,0x07,0x19,0xe0,0x29,0xe7,0x15,0x00,0x25,0x01,
      0x75,0x01,0x95,0x08,0x81,0x02,
      0x75,0x08,0x95,0x01,0x81,0x03,
      0x19,0x00,0x29,0x65,0x15,0x00,0x25,0x65,
      0x75,0x08,0x95,0x06,0x81,0x00,
    0xc0,
    // Consumer Control Application Collection (Usage Page 0x0C, Usage 0x01)
    // Report 2: bit0=Menu/Home(0x40), bit1=Power(0x30), bit2=Vol+(0xE9), bit3=Vol-(0xEA)
    0x05,0x0c,0x09,0x01,0xa1,0x01,
      0x85,0x02,0x05,0x0c,0x09,0x40,0x09,0x30,0x09,0xe9,0x09,0xea,
      0x15,0x00,0x25,0x01,
      0x75,0x01,0x95,0x04,0x81,0x02,
      0x75,0x04,0x95,0x01,0x81,0x03,
    0xc0,
    // Touch Screen Digitizer Application Collection (Usage Page 0x0D, Usage 0x04)
    0x05,0x0d,0x09,0x04,0xa1,0x01,
      0x85,0x03,
      GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC
      GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC GKX5X_FINGER_DESC
      0x09,0x54,0x75,0x08,0x95,0x01,0x15,0x00,0x26,0xff,0x00,0x81,0x02,
    0xc0
};
#define GKX5X_TOUCH_FINGERS 10

// Wrap IOHIDEventDriver::dispatchEvent (slot 198 on 21H461 IOHIDFamily-2031.120.4)
// to stamp kIOHIDDigitizerEventFromEdgeTip (0x800) on contacts starting near a screen edge,
// which SpringBoard's SBHomeGesturePanGestureRecognizer requires for bottom-edge swipe-up unlock.
namespace gkx5x_edge {
enum { kSlots = 256, kDispatch = 198, kGetType = 18, kGetInteger = 23, kSetInteger = 24, kGetFixed = 25, kContacts = 256 };
enum : uint32_t {
    kDigitizer = 11,
    kX = 0xB0000, kY = 0xB0001,
    kTransType = 0xB0004, kIndex = 0xB0005, kIdentity = 0xB0006,
    kMask = 0xB0007, kRange = 0xB0008, kTouch = 0xB0009,
    kDispInt = 0xB0015,
    kMaskTouch = 2, kFromEdgeTip = 0x800
};
// 48 panel pixels on gkx5x landscape 2560x1600 in normalized IOFixed (0..65536) coordinates.
static const int32_t kEdgeX = 48 * 65536 / 2560;
static const int32_t kEdgeY = 48 * 65536 / 1600;
static uintptr_t g_vtable_copy[kSlots];
static uintptr_t g_original_dispatch = 0;
static bool g_from_edge[kContacts];
static volatile uint32_t g_installed = 0;
static volatile uint32_t g_contacts_begun = 0;
static volatile uint32_t g_contacts_edge = 0;
static volatile uint32_t g_dispatch_total = 0;
static volatile uint32_t g_trace_real = 0;
static volatile uint32_t g_trace_boot_logs = 0;
static volatile uint32_t g_trace_real_logs = 0;

template <typename R, typename... A>
static R vcall(void *object, unsigned slot, A... args) {
    return reinterpret_cast<R (*)(void *, A...)>((*reinterpret_cast<uintptr_t **>(object))[slot])(object, args...);
}

static bool mark(void *child) {
    if (vcall<uint32_t, IOOptionBits>(child, kGetType, 0) != kDigitizer) return false;
    const uint32_t index = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kIndex, 0));
    if (index >= kContacts) return false;
    const uint32_t mask = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kMask, 0));
    const bool touch = vcall<int32_t, uint32_t, IOOptionBits>(child, kGetInteger, kTouch, 0) != 0;
    if ((mask & kMaskTouch) && touch) {
        const int32_t x = vcall<int32_t, uint32_t, IOOptionBits>(child, kGetFixed, kX, 0);
        const int32_t y = vcall<int32_t, uint32_t, IOOptionBits>(child, kGetFixed, kY, 0);
        g_from_edge[index] = (x < kEdgeX || x > 65536 - kEdgeX || y < kEdgeY || y > 65536 - kEdgeY);
        g_contacts_begun = g_contacts_begun + 1;
        if (g_from_edge[index]) g_contacts_edge = g_contacts_edge + 1;
    }
    const bool edged = g_from_edge[index];
    if (edged) {
        vcall<void, uint32_t, int32_t, IOOptionBits>(child, kSetInteger, kMask, static_cast<int32_t>(mask | kFromEdgeTip), 0);
    }
    if (!touch && (mask & kMaskTouch)) g_from_edge[index] = false;
    return edged;
}

static void dispatch(IOService *self, OSObject *event, IOOptionBits options) {
    if (event && vcall<uint32_t, IOOptionBits>(event, kGetType, 0) == kDigitizer) {
        g_dispatch_total = g_dispatch_total + 1;
        OSArray *children = *reinterpret_cast<OSArray **>(reinterpret_cast<uint8_t *>(event) + 24);
        unsigned nch = 0;
        if (children && OSDynamicCast(OSArray, children) && children->getCount()) {
            nch = children->getCount();
            bool any = false;
            for (unsigned i = 0; i < nch; ++i) {
                OSObject *child = children->getObject(i);
                if (child && child->metaCast("IOHIDEvent")) any |= mark(child);
            }
            if (any) {
                const uint32_t mask = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kMask, 0));
                vcall<void, uint32_t, int32_t, IOOptionBits>(event, kSetInteger, kMask, static_cast<int32_t>(mask | kFromEdgeTip), 0);
            }
        } else if (!children) {
            mark(event);
        }
        bool do_log = false;
        if (g_trace_real) {
            if (g_trace_real_logs < 16u) { g_trace_real_logs = g_trace_real_logs + 1; do_log = true; }
        } else if (g_trace_boot_logs < 4u) {
            g_trace_boot_logs = g_trace_boot_logs + 1;
            do_log = true;
        }
        if (do_log) {
            const uint32_t pm = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kMask, 0));
            const int32_t pr = vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kRange, 0);
            const int32_t pt = vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kTouch, 0);
            const int32_t ptt = vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kTransType, 0);
            const int32_t pdi = vcall<int32_t, uint32_t, IOOptionBits>(event, kGetInteger, kDispInt, 0);
            printf("GkX5xEdge: #%u nch=%u p(m=0x%x r=%d t=%d tt=%d di=%d)",
                   g_dispatch_total, nch, pm, pr, pt, ptt, pdi);
            if (children && OSDynamicCast(OSArray, children)) {
                unsigned show = nch < 3u ? nch : 3u;
                for (unsigned i = 0; i < show; ++i) {
                    OSObject *ch = children->getObject(i);
                    if (!ch || !ch->metaCast("IOHIDEvent")) continue;
                    const uint32_t ct = vcall<uint32_t, IOOptionBits>(ch, kGetType, 0);
                    if (ct != kDigitizer) {
                        printf(" c%u(type=%u)", i, ct);
                        continue;
                    }
                    const uint32_t ci = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetInteger, kIndex, 0));
                    const uint32_t cm = static_cast<uint32_t>(vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetInteger, kMask, 0));
                    const int32_t cr = vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetInteger, kRange, 0);
                    const int32_t cto = vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetInteger, kTouch, 0);
                    const int32_t ctt = vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetInteger, kTransType, 0);
                    const int32_t cx = vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetFixed, kX, 0);
                    const int32_t cy = vcall<int32_t, uint32_t, IOOptionBits>(ch, kGetFixed, kY, 0);
                    printf(" c%u(idx=%u m=0x%x r=%d t=%d tt=%d xy=%d,%d)", i, ci, cm, cr, cto, ctt, cx, cy);
                }
            }
            printf("\n");
        }
    }
    reinterpret_cast<void (*)(IOService *, OSObject *, IOOptionBits)>(g_original_dispatch)(self, event, options);
}

static void install(IORegistryEntry *driver) {
    if (g_original_dispatch || !driver) return;
    uintptr_t *table = *reinterpret_cast<uintptr_t **>(driver);
    memcpy(g_vtable_copy, table, kSlots * sizeof(uintptr_t));
    g_original_dispatch = g_vtable_copy[kDispatch];
    g_vtable_copy[kDispatch] = reinterpret_cast<uintptr_t>(&dispatch);
    __asm__ volatile("dmb ish" ::: "memory");
    *reinterpret_cast<uintptr_t **>(driver) = g_vtable_copy;
    g_installed = 1;
}
} // namespace gkx5x_edge

// NOTE: SDM850 I2C-HID touch (SE5) and SPMI button probes are omitted on SC8180XP (GK-X5X).

static IORegistryEntry *volatile g_usb_kbd_entry = nullptr;
static IORegistryEntry *volatile g_usb_mouse_entry = nullptr;

class GkX5xHidInput : public IOHIDDevice {
    OSDeclareDefaultStructors(GkX5xHidInput)
    IOWorkLoop *inputLoop = nullptr;
    IOTimerEventSource *timer = nullptr;
    IOTimerEventSource *touchTimer = nullptr;
    IORegistryEntry *cachedDriver = nullptr;
    bool touchInited = false;
    bool touchReady = false;
    bool btnInited = false;
    bool btnReady = false;
    uint8_t homeBit = 0;
    uint8_t hwBtnMask = 0;
    uint8_t btnRawPrev = 0;
    uint8_t btnStable = 0;
    uint32_t btnPollDiv = 0;
    uint32_t btnEvCount = 0;
    int prevIds[GKX5X_TOUCH_FINGERS] = { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 };
    uint16_t prevX[GKX5X_TOUCH_FINGERS] = {};
    uint16_t prevY[GKX5X_TOUCH_FINGERS] = {};
    bool unlockEnabled = true;
    bool unlockDone = false;
    uint32_t readySinceTicks = 0;
    uint32_t stableTicks = 0;
    uint32_t lastObservedRetire = 0;
    uint32_t cycleNum = 0;
    uint32_t cycleStartRetire = 0;
    // State machine: 0=wait lockscreen, 1=home down, 2=home up, 3=swipe samples 0..20, 4=tip up, 5=check result
    uint32_t phase = 0;
    uint32_t swipeStep = 0;
    IOReturn lastHomeDown = kIOReturnSuccess;
    IOReturn lastHomeUp = kIOReturnSuccess;
    IOReturn lastSwipeRc = kIOReturnSuccess;

    static IORegistryEntry *findEventDriver(IORegistryEntry *parent, unsigned depth) {
        if (!depth || !parent) return nullptr;
        OSIterator *it = parent->getChildIterator(gIOServicePlane);
        if (!it) return nullptr;
        IORegistryEntry *found = nullptr;
        while (OSObject *child = it->getNextObject()) {
            IORegistryEntry *entry = OSDynamicCast(IORegistryEntry, child);
            if (!entry) continue;
            if (entry->metaCast("IOHIDEventDriver")) { found = entry; break; }
            found = findEventDriver(entry, depth - 1);
            if (found) break;
        }
        it->release();
        return found;
    }

    static bool hasDigitizerPair(IORegistryEntry *driver) {
        OSObject *pObj = driver->copyProperty("PrimaryUsagePage");
        OSObject *uObj = driver->copyProperty("PrimaryUsage");
        OSNumber *page = OSDynamicCast(OSNumber, pObj);
        OSNumber *usage = OSDynamicCast(OSNumber, uObj);
        bool ok = page && usage && page->unsigned32BitValue() == 0x0d && usage->unsigned32BitValue() == 4;
        OSSafeReleaseNULL(uObj);
        OSSafeReleaseNULL(pObj);
        return ok;
    }

    static void publishDigitizer(IORegistryEntry *driver, IORegistryEntry *dev = nullptr) {
        driver->setProperty("Built-In", kOSBooleanTrue);
        driver->setProperty("DisplayIntegrated", kOSBooleanTrue);
        driver->setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
        driver->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x0d), 32);
        driver->setProperty("PrimaryUsage", static_cast<unsigned long long>(4), 32);
        if (IORegistryEntry *iface = driver->getParentEntry(gIOServicePlane)) {
            iface->setProperty("Built-In", kOSBooleanTrue);
            iface->setProperty("DisplayIntegrated", kOSBooleanTrue);
            iface->setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
            iface->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x0d), 32);
            iface->setProperty("PrimaryUsage", static_cast<unsigned long long>(4), 32);
        }
        if (dev) {
            dev->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x0d), 32);
            dev->setProperty("PrimaryUsage", static_cast<unsigned long long>(4), 32);
        }
    }

    static uint32_t readU32Prop(IORegistryEntry *e, const char *key) {
        OSObject *o = e ? e->copyProperty(key) : nullptr;
        OSNumber *n = OSDynamicCast(OSNumber, o);
        uint32_t v = n ? n->unsigned32BitValue() : 0xffffffffu;
        OSSafeReleaseNULL(o);
        return v;
    }

    static int readBoolProp(IORegistryEntry *e, const char *key) {
        OSObject *o = e ? e->copyProperty(key) : nullptr;
        OSBoolean *b = OSDynamicCast(OSBoolean, o);
        int v = b ? (b->isTrue() ? 1 : 0) : -1;
        OSSafeReleaseNULL(o);
        return v;
    }

    static void dumpDriverState(IORegistryEntry *driver) {
        if (!driver) return;
        IORegistryEntry *iface = driver->getParentEntry(gIOServicePlane);
        printf("GkX5xHID: live drv(pp=0x%x pu=%u bi=%d di=%d dcd=%d) iface(pp=0x%x pu=%u bi=%d di=%d) clients=[",
               readU32Prop(driver, "PrimaryUsagePage"), readU32Prop(driver, "PrimaryUsage"),
               readBoolProp(driver, "Built-In"), readBoolProp(driver, "DisplayIntegrated"),
               readBoolProp(driver, "DigitizerCollectionDispatch"),
               readU32Prop(iface, "PrimaryUsagePage"), readU32Prop(iface, "PrimaryUsage"),
               readBoolProp(iface, "Built-In"), readBoolProp(iface, "DisplayIntegrated"));
        OSIterator *it = driver->getChildIterator(gIOServicePlane);
        unsigned n = 0;
        if (it) {
            while (OSObject *child = it->getNextObject()) {
                const OSMetaClass *mc = child->getMetaClass();
                printf("%s%s", n ? "," : "", mc ? mc->getClassName() : "?");
                n++;
            }
            it->release();
        }
        printf("](%u)\n", n);
    }

    IOReturn sendBytes(const uint8_t *bytes, size_t len) {
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionNone);
        if (!buf) return kIOReturnNoMemory;
        IOReturn rc = handleReport(buf, 0, 0);
        buf->release();
        return rc;
    }

    IOReturn sendSingleTouch(bool tipDown, uint16_t x, uint16_t y) {
        uint8_t report[1 + GKX5X_TOUCH_FINGERS * 6 + 1];
        memset(report, 0, sizeof(report));
        report[0] = 3;
        report[1] = tipDown ? 3u : 2u; // bit0=TipSwitch, bit1=TouchValid
        report[2] = 1u;                // Contact Identifier = 1
        report[3] = static_cast<uint8_t>(x & 0xffu);
        report[4] = static_cast<uint8_t>((x >> 8) & 0xffu);
        report[5] = static_cast<uint8_t>(y & 0xffu);
        report[6] = static_cast<uint8_t>((y >> 8) & 0xffu);
        for (unsigned s = 1; s < GKX5X_TOUCH_FINGERS; ++s) {
            report[1 + s * 6 + 1] = static_cast<uint8_t>(200u + s);
        }
        report[1 + GKX5X_TOUCH_FINGERS * 6] = 1u; // Contact Count = 1
        return sendBytes(report, sizeof(report));
    }

    IOReturn sendMultiTouch(uint8_t count, const int *ids, const uint16_t *xs, const uint16_t *ys) {
        uint8_t report[1 + GKX5X_TOUCH_FINGERS * 6 + 1];
        memset(report, 0, sizeof(report));
        report[0] = 3;
        unsigned slot = 0;
        int nextIds[GKX5X_TOUCH_FINGERS];
        uint16_t nextX[GKX5X_TOUCH_FINGERS], nextY[GKX5X_TOUCH_FINGERS];

        // Emit explicit tip-up (f[0]=2) for any previously active contact that lifted.
        for (unsigned j = 0; j < GKX5X_TOUCH_FINGERS; ++j) {
            const int pid = prevIds[j];
            if (pid < 0) continue;
            bool kept = false;
            for (unsigned i = 0; i < count && !kept; ++i) kept = (ids[i] == pid);
            if (kept || slot >= GKX5X_TOUCH_FINGERS) continue;
            uint8_t *f = report + 1 + slot * 6;
            f[0] = 2u; // Tip=0, Valid=1
            f[1] = static_cast<uint8_t>(pid & 0xff);
            f[2] = static_cast<uint8_t>(prevX[j] & 0xffu);
            f[3] = static_cast<uint8_t>((prevX[j] >> 8) & 0xffu);
            f[4] = static_cast<uint8_t>(prevY[j] & 0xffu);
            f[5] = static_cast<uint8_t>((prevY[j] >> 8) & 0xffu);
            slot++;
        }

        unsigned downCount = 0;
        for (unsigned pass = 0; pass < 2; ++pass) {
            for (unsigned i = 0; i < count && slot < GKX5X_TOUCH_FINGERS; ++i) {
                if (ids[i] < 0) continue;
                bool dup = false;
                for (unsigned k = 0; k < downCount && !dup; ++k) dup = (nextIds[k] == ids[i]);
                if (dup) continue;
                bool wasDown = false;
                for (unsigned j = 0; j < GKX5X_TOUCH_FINGERS && !wasDown; ++j) wasDown = (prevIds[j] == ids[i]);
                if (wasDown != (pass == 0)) continue;
                uint8_t *f = report + 1 + slot * 6;
                f[0] = 3u; // Tip=1, Valid=1
                f[1] = static_cast<uint8_t>(ids[i] & 0xff);
                f[2] = static_cast<uint8_t>(xs[i] & 0xffu);
                f[3] = static_cast<uint8_t>((xs[i] >> 8) & 0xffu);
                f[4] = static_cast<uint8_t>(ys[i] & 0xffu);
                f[5] = static_cast<uint8_t>((ys[i] >> 8) & 0xffu);
                nextIds[downCount] = ids[i];
                nextX[downCount] = xs[i];
                nextY[downCount] = ys[i];
                slot++;
                downCount++;
            }
        }
        if (slot == 0) return kIOReturnSuccess;
        // Distinct Contact Identifiers on unused slots so IOHIDEventDriver never aliases them to ID 0.
        for (unsigned s = slot; s < GKX5X_TOUCH_FINGERS; ++s) {
            report[1 + s * 6 + 1] = static_cast<uint8_t>(200u + s);
        }
        report[1 + GKX5X_TOUCH_FINGERS * 6] = static_cast<uint8_t>(slot);
        IOReturn rc = sendBytes(report, sizeof(report));
        if (rc == kIOReturnSuccess) {
            for (unsigned j = 0; j < GKX5X_TOUCH_FINGERS; ++j) {
                prevIds[j] = (j < downCount) ? nextIds[j] : -1;
                if (j < downCount) { prevX[j] = nextX[j]; prevY[j] = nextY[j]; }
            }
        }
        return rc;
    }

    static void tick(OSObject *owner, IOTimerEventSource *source) {
        GkX5xHidInput *self = OSDynamicCast(GkX5xHidInput, owner);
        if (!self || !source) return;

        if (!self->cachedDriver) {
            IORegistryEntry *drv = findEventDriver(self, 4);
            if (!drv) {
                source->setTimeoutMS(250);
                return;
            }
            self->cachedDriver = drv;
            publishDigitizer(drv, self);
            gkx5x_edge::install(drv);
            printf("GkX5xHID: IOHIDEventDriver attached (%p), digitizer+edge ready!\n", drv);
        } else if (!hasDigitizerPair(self->cachedDriver)) {
            publishDigitizer(self->cachedDriver, self);
            printf("GkX5xHID: re-published digitizer usage pair on %p\n", self->cachedDriver);
        }
        {
            static uint32_t usbCheckTicks = 0;
            static bool usbDone = false;
            if (!usbDone && g_usb_kbd_entry && g_usb_mouse_entry) {
                IORegistryEntry *kd = findEventDriver(g_usb_kbd_entry, 4);
                IORegistryEntry *md = findEventDriver(g_usb_mouse_entry, 4);
                if (md) {
                    md->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x01u), 32);
                    md->setProperty("PrimaryUsage", static_cast<unsigned long long>(0x02u), 32);
                    if (IORegistryEntry *miface = md->getParentEntry(gIOServicePlane)) {
                        miface->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x01u), 32);
                        miface->setProperty("PrimaryUsage", static_cast<unsigned long long>(0x02u), 32);
                    }
                }
                if ((kd && md) || ++usbCheckTicks == 4u) {
                    printf("GkX5xHID: UsbHid EventDriver kbd=%p mouse=%p (ticks=%u)\n", kd, md, usbCheckTicks);
                    if (kd && md) usbDone = true;
                }
            }
        }

        if (!self->unlockEnabled || self->unlockDone) {
            source->setTimeoutMS(2000);
            return;
        }

        const uint32_t ret = native_legacy_retirement_calls;
        if (self->phase == 0) {
            // Wait until Lock Screen has started rendering (past Apple logo frames 0..3 + PosterBoard #4).
            if (ret < 5) {
                source->setTimeoutMS(500);
                return;
            }
            if (self->readySinceTicks == 0) {
                self->lastObservedRetire = ret;
                self->readySinceTicks = 1;
                self->stableTicks = 0;
                printf("GkX5xHID: Lock Screen detected (retire=%u), waiting to settle...\n", ret);
                source->setTimeoutMS(500);
                return;
            }
            self->readySinceTicks++;
            if (ret != self->lastObservedRetire) {
                self->lastObservedRetire = ret;
                self->stableTicks = 0;
            } else {
                self->stableTicks++;
            }
            // Start after 3s of no new frames (6 x 500ms) or 8s max (16 x 500ms) since retire >= 5.
            if (self->stableTicks < 6 && self->readySinceTicks < 16) {
                source->setTimeoutMS(500);
                return;
            }
            self->cycleNum++;
            self->cycleStartRetire = ret;
            self->phase = 1;
            source->setTimeoutMS(50);
            return;
        }

        if (self->phase == 1) {
            self->homeBit = 1u;
            const uint8_t down[2] = { 2, static_cast<uint8_t>(self->homeBit | self->hwBtnMask) };
            self->lastHomeDown = self->sendBytes(down, sizeof(down));
            self->phase = 2;
            source->setTimeoutMS(100);
            return;
        }

        if (self->phase == 2) {
            self->homeBit = 0u;
            const uint8_t up[2] = { 2, static_cast<uint8_t>(self->homeBit | self->hwBtnMask) };
            self->lastHomeUp = self->sendBytes(up, sizeof(up));
            self->swipeStep = 0;
            self->lastSwipeRc = kIOReturnSuccess;
            self->phase = 3;
            source->setTimeoutMS(400);
            return;
        }

        if (self->phase == 3) {
            // 21 samples x 20ms from bottom edge (y=32500) upward to y=6500 along center x=16384.
            const uint16_t y = static_cast<uint16_t>(32500u - self->swipeStep * 1300u);
            IOReturn rc = self->sendSingleTouch(true, 16384u, y);
            if (rc != kIOReturnSuccess) self->lastSwipeRc = rc;
            self->swipeStep++;
            if (self->swipeStep < 21) {
                source->setTimeoutMS(20);
            } else {
                self->phase = 4;
                source->setTimeoutMS(20);
            }
            return;
        }

        if (self->phase == 4) {
            IOReturn rc = self->sendSingleTouch(false, 16384u, 6500u);
            if (rc != kIOReturnSuccess) self->lastSwipeRc = rc;
            printf("GkX5xHID: unlock cycle #%u sent (home=0x%x/0x%x swipe=0x%x edge=%u/%u retire=%u)\n",
                   self->cycleNum, (unsigned)self->lastHomeDown, (unsigned)self->lastHomeUp,
                   (unsigned)self->lastSwipeRc, gkx5x_edge::g_contacts_edge, gkx5x_edge::g_contacts_begun, ret);
            self->phase = 5;
            source->setTimeoutMS(5000);
            return;
        }

        // Phase 5: verify frame delta 5s after gesture.
        const uint32_t delta = (ret >= self->cycleStartRetire) ? (ret - self->cycleStartRetire) : 0u;
        printf("GkX5xHID: cycle #%u result delta=%u frames (retire=%u->%u)\n",
               self->cycleNum, delta, self->cycleStartRetire, ret);
        if (delta >= 8 || self->cycleNum >= 6) {
            self->unlockDone = true;
            printf("GkX5xHID: auto-unlock finished (cycles=%u, retire=%u)\n", self->cycleNum, ret);
            source->setTimeoutMS(2000);
            return;
        }
        self->cycleNum++;
        self->cycleStartRetire = ret;
        self->phase = 1;
        source->setTimeoutMS(2000);
    }

public:
    bool init(OSDictionary *properties = nullptr) override {
        return IOHIDDevice::init(properties);
    }
    bool start(IOService *provider) override {
        unsigned en = 1;
        PE_parse_boot_argn("gkx5x-unlock", &en, sizeof(en));
        unlockEnabled = (en != 0);
        setProperty("HIDDefaultBehavior", kOSBooleanTrue);
        setProperty("Built-In", kOSBooleanTrue);
        setProperty("DisplayIntegrated", kOSBooleanTrue);
        setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
        setProperty("Transport", "Virtual");
        setProperty("Product", "GkX5x Virtual HID");
        if (!IOHIDDevice::start(provider)) return false;
        inputLoop = IOWorkLoop::workLoop();
        if (inputLoop) {
            timer = IOTimerEventSource::timerEventSource(this, &GkX5xHidInput::tick);
            if (timer && inputLoop->addEventSource(timer) == kIOReturnSuccess) {
                timer->setTimeoutMS(250);
            } else {
                OSSafeReleaseNULL(timer);
            }

        }
        return true;
    }
    OSString *newTransportString() const override {
        return OSString::withCString("Virtual");
    }
    OSString *newProductString() const override {
        return OSString::withCString("GkX5x Virtual HID");
    }
    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override {
        if (!descriptor) return kIOReturnBadArgument;
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
            kGkX5xHidReportDescriptor, sizeof(kGkX5xHidReportDescriptor), kIODirectionNone);
        if (!buf) return kIOReturnNoMemory;
        *descriptor = buf;
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(GkX5xHidInput, IOHIDDevice)

// Standard USB HID Keyboard + Consumer Report Descriptor (for real USB keyboards & Huawei 12D1:10B8).
static const uint8_t kGkX5xUsbKbdReportDesc[] = {
    // Report 1: 8-byte Boot/Standard USB Keyboard [mod, rsvd, k0..k5]
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
      0x85, 0x01,
      0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01,
      0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
      0x75, 0x08, 0x95, 0x01, 0x81, 0x03,
      0x19, 0x00, 0x29, 0x65, 0x15, 0x00, 0x25, 0x65,
      0x75, 0x08, 0x95, 0x06, 0x81, 0x00,
    0xc0,
    // Report 2: Consumer Control (bit0=Home, bit1=Power, bit2=Vol+, bit3=Vol-, bit4=Mute)
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01,
      0x85, 0x02,
      0x05, 0x0c, 0x09, 0x40, 0x09, 0x30, 0x09, 0xe9, 0x09, 0xea, 0x09, 0xe2,
      0x15, 0x00, 0x25, 0x01,
      0x75, 0x01, 0x95, 0x05, 0x81, 0x02,
      0x75, 0x03, 0x95, 0x01, 0x81, 0x03,
    0xc0
};

// Standard 5-button Relative Mouse + Wheel Report Descriptor (Report ID 1: 5 bytes [1, btn, dx, dy, wheel])
// plus a minimal Keyboard collection (Report ID 2) so iPadOS 17 IOHIDEventDriver matches immediately
// without hitting IOMatchDefer (which blocks pure mouse personalities when DriverKit isn't active).
static const uint8_t kGkX5xUsbMouseReportDesc[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,
      0x85, 0x01,
      0x09, 0x01, 0xa1, 0x00,
        0x05, 0x09, 0x19, 0x01, 0x29, 0x05,
        0x15, 0x00, 0x25, 0x01,
        0x95, 0x05, 0x75, 0x01, 0x81, 0x02,
        0x95, 0x01, 0x75, 0x03, 0x81, 0x03,
        0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
        0x15, 0x81, 0x25, 0x7f,
        0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
      0xc0,
    0xc0,
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01,
      0x85, 0x02,
      0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01,
      0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
      0x75, 0x08, 0x95, 0x01, 0x81, 0x03,
      0x19, 0x00, 0x29, 0x65, 0x15, 0x00, 0x25, 0x65,
      0x75, 0x08, 0x95, 0x06, 0x81, 0x00,
    0xc0
};

class GkX5xUsbHid : public IOHIDDevice {
    OSDeclareDefaultStructors(GkX5xUsbHid)
    bool isMouse = false;
    IOLock *lock = nullptr;
    volatile uint32_t reportCount = 0;

public:
    void setMouseMode(bool m) { isMouse = m; }

    bool init(OSDictionary *properties = nullptr) override {
        return IOHIDDevice::init(properties);
    }

    bool start(IOService *provider) override {
        lock = IOLockAlloc();
        if (!lock) return false;
        setProperty("HIDDefaultBehavior", kOSBooleanTrue);
        setProperty("Transport", "USB");
        setProperty("Product", isMouse ? "GkX5x USB Mouse" : "GkX5x USB Keyboard");
        setProperty("VendorID", static_cast<unsigned long long>(0x12d1u), 32);
        setProperty("ProductID", static_cast<unsigned long long>(isMouse ? 0x10b9u : 0x10b8u), 32);
        setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x01u), 32);
        setProperty("PrimaryUsage", static_cast<unsigned long long>(isMouse ? 0x02u : 0x06u), 32);
        if (!IOHIDDevice::start(provider)) return false;
        return true;
    }

    OSString *newTransportString() const override {
        return OSString::withCString("USB");
    }

    OSString *newProductString() const override {
        return OSString::withCString(isMouse ? "GkX5x USB Mouse" : "GkX5x USB Keyboard");
    }

    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override {
        if (!descriptor) return kIOReturnBadArgument;
        const uint8_t *desc = isMouse ? kGkX5xUsbMouseReportDesc : kGkX5xUsbKbdReportDesc;
        const size_t len = isMouse ? sizeof(kGkX5xUsbMouseReportDesc) : sizeof(kGkX5xUsbKbdReportDesc);
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(desc, len, kIODirectionNone);
        if (!buf) return kIOReturnNoMemory;
        *descriptor = buf;
        return kIOReturnSuccess;
    }

    IOReturn postBytes(const uint8_t *bytes, size_t len) {
        if (!lock || !bytes || !len) return kIOReturnNotReady;
        IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionNone);
        if (!buf) return kIOReturnNoMemory;
        IOLockLock(lock);
        IOReturn rc = handleReport(buf, 0, 0);
        uint32_t n = reportCount + 1;
        reportCount = n;
        IOLockUnlock(lock);
        buf->release();
        if (n <= 4 || rc != kIOReturnSuccess) {
            printf("GkX5xUsbHid(%s): report #%u len=%zu rc=0x%x\n",
                   isMouse ? "mouse" : "kbd", n, len, (unsigned)rc);
        }
        return rc;
    }
};

OSDefineMetaClassAndStructors(GkX5xUsbHid, IOHIDDevice)

static GkX5xUsbHid *volatile g_usb_kbd_dev = nullptr;
static GkX5xUsbHid *volatile g_usb_mouse_dev = nullptr;

extern "C" void gkx5x_hid_post_kbd(const uint8_t rep8[8]) {
    GkX5xUsbHid *dev = __atomic_load_n(&g_usb_kbd_dev, __ATOMIC_ACQUIRE);
    if (!dev || !rep8) return;
    uint8_t buf[9];
    buf[0] = 1u;
    memcpy(buf + 1, rep8, 8);
    dev->postBytes(buf, sizeof(buf));
}

extern "C" void gkx5x_hid_post_consumer(uint8_t bits) {
    GkX5xUsbHid *dev = __atomic_load_n(&g_usb_kbd_dev, __ATOMIC_ACQUIRE);
    if (!dev) return;
    uint8_t buf[2] = { 2u, static_cast<uint8_t>(bits & 0x1fu) };
    dev->postBytes(buf, sizeof(buf));
}

extern "C" void gkx5x_hid_post_mouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel) {
    GkX5xUsbHid *dev = __atomic_load_n(&g_usb_mouse_dev, __ATOMIC_ACQUIRE);
    if (!dev) return;
    uint8_t buf[5] = {
        1u,
        static_cast<uint8_t>(buttons & 0x1fu),
        static_cast<uint8_t>(dx),
        static_cast<uint8_t>(dy),
        static_cast<uint8_t>(wheel)
    };
    dev->postBytes(buf, sizeof(buf));
}

// Minimal fallback battery power source for SC8180XP (GK-X5X) Phase 1/2
// (avoids SDM850-specific I2C7 EC and OSM MMIO addresses).
class GkX5xBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(GkX5xBattery)
public:
    void publishFallback() {
        setBatteryInstalled(true);
        setExternalConnected(true);
        setExternalChargeCapable(true);
        setIsCharging(false);
        setCurrentCapacity(80u);
        setMaxCapacity(100u);
        setVoltage(7800u);
        setAmperage(0);
        setCycleCount(1u);
        setAtWarnLevel(false);
        setAtCriticalLevel(false);
        setTimeRemaining(320);
        setProperty("FullyCharged", kOSBooleanFalse);
        setProperty("AppleRawCurrentCapacity", static_cast<unsigned long long>(3600u), 32);
        setProperty("AppleRawMaxCapacity", static_cast<unsigned long long>(4500u), 32);
        setProperty("DesignCapacity", static_cast<unsigned long long>(4740u), 32);
        setProperty("InstantAmperage", static_cast<unsigned long long>(0u), 32);
        setProperty("Temperature", static_cast<unsigned long long>(2980u), 32);
        setProperty("NominalChargeCapacity", static_cast<unsigned long long>(4500u), 32);
        setProperty("BatteryInstalled", kOSBooleanTrue);
        updateStatus();
    }
};

OSDefineMetaClassAndStructors(GkX5xBattery, IOPMPowerSource)

extern "C" void gkx5x_hid_input_probe(void) {
    static bool done = false;
    if (done) return;
    done = true;
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    OSSafeReleaseNULL(match);
    if (!resource) {
        printf("GkX5xHID: IOHIDResource not found\n");
        return;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { OSSafeReleaseNULL(resource); return; }
    gkx5x_hid_static_init();
    int meta_rc = OSMetaClass::postModLoad(handle);
    if (meta_rc) {
        printf("GkX5xHID: postModLoad failed (%d)\n", meta_rc);
        OSSafeReleaseNULL(resource);
        return;
    }
    // Publish fallback GkX5xBattery (IOPMPowerSource) for SpringBoard status bar
    if (IOService *resRoot = IOService::getResourceService()) {
        GkX5xBattery *bat = new GkX5xBattery;
        if (bat && bat->init() && bat->attach(resRoot)) {
            bat->setName("GkX5xBattery");
            bat->publishFallback();
            bat->registerService();
        } else if (bat) {
            bat->release();
        }
    }
    IOService *dev = new GkX5xHidInput;
    bool ok = dev && dev->metaCast("IOHIDDevice") && dev->init() && dev->attach(resource) && dev->start(resource);
    if (ok) {
        printf("GkX5xHID: GkX5xHidInput (Kbd+Consumer+Digitizer) published under IOHIDResource!\n");
    } else {
        printf("GkX5xHID: GkX5xHidInput publish failed (dev=%p)\n", dev);
        if (dev) { dev->detach(resource); dev->release(); }
    }
    // Publish dedicated USB Keyboard and USB Mouse IOHIDDevices for real xHCI HID devices.
    GkX5xUsbHid *ukbd = new GkX5xUsbHid;
    if (ukbd) {
        ukbd->setMouseMode(false);
        if (ukbd->init() && ukbd->attach(resource) && ukbd->start(resource)) {
            __atomic_store_n(&g_usb_kbd_dev, ukbd, __ATOMIC_RELEASE);
            __atomic_store_n(&g_usb_kbd_entry, static_cast<IORegistryEntry *>(ukbd), __ATOMIC_RELEASE);
            printf("GkX5xHID: GkX5xUsbHid (Keyboard) published!\n");
        } else {
            ukbd->detach(resource);
            ukbd->release();
        }
    }
    GkX5xUsbHid *umouse = new GkX5xUsbHid;
    if (umouse) {
        umouse->setMouseMode(true);
        if (umouse->init() && umouse->attach(resource) && umouse->start(resource)) {
            __atomic_store_n(&g_usb_mouse_dev, umouse, __ATOMIC_RELEASE);
            __atomic_store_n(&g_usb_mouse_entry, static_cast<IORegistryEntry *>(umouse), __ATOMIC_RELEASE);
            printf("GkX5xHID: GkX5xUsbHid (Mouse/Pointer) published!\n");
        } else {
            umouse->detach(resource);
            umouse->release();
        }
    }
    OSSafeReleaseNULL(resource);
}
''')

hid_cmd, hid_args, hi_i = [], r_pmgr['arguments'], 0
hid_obj = OUT / 'GkX5xHidInput.o'
while hi_i < len(hid_args):
    v = hid_args[hi_i]
    if v == r_pmgr['file']:
        hid_cmd.append(str(hid_cpp))
    elif v == '-o':
        hid_cmd += ['-o', str(hid_obj)]
        hi_i += 1
    elif v == '-Xclang' and hi_i + 1 < len(hid_args) and hid_args[hi_i + 1].startswith('-W'):
        hi_i += 1
    elif not v.startswith('-W'):
        hid_cmd.append(v)
    hi_i += 1
hid_cmd += ['-Wall', '-Wextra', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier',
            '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
            '-mgeneral-regs-only', '-I', str(OUT), '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(hid_cmd, cwd=r_pmgr['directory'])

hid_raw = hid_obj.read_bytes()
hid_img = macho(hid_raw)
hid_st = next(p for c, p, _ in hid_img['commands'] if c == 2)
hsy, hcount, hstrings, _ = struct.unpack_from('<4I', hid_raw, hid_st + 8)
hsymbols = []
for idx in range(hcount):
    ix, kind, section, _, va = struct.unpack_from('<IBBHQ', hid_raw, hsy + idx * 16)
    hsymbols.append((hid_raw[hstrings + ix:hid_raw.index(b'\0', hstrings + ix)].decode(), va, kind))
hvtable = next(va for name, va, _ in hsymbols if name == '__ZTV13GkX5xHidInput')
hrelocs = {}
for seg in hid_img['segments']:
    for sec in seg['sections']:
        if sec['va'] <= hvtable < sec['va'] + sec['size']:
            ro, rc_cnt = struct.unpack_from('<2I', hid_raw, sec['command_offset'] + 56)
            for idx in range(rc_cnt):
                off, bits = struct.unpack_from('<2I', hid_raw, ro + idx * 8)
                if bits >> 27 & 1 and bits >> 28 == 0 and bits >> 25 & 3 == 3:
                    hrelocs[sec['va'] + off] = hsymbols[bits & 0xffffff][0]
hentries = [hrelocs.get(hvtable + 16 + idx * 8) for idx in range(207)]
require(all(hentries) and hvtable + 16 + 207 * 8 not in hrelocs, 'Exact 207-entry GkX5xHidInput vtable')
bindings.update({
    '__ZN11IOHIDDeviceC2EPK11OSMetaClass': 0xfffffff004ad94f8,
    '__ZN11IOHIDDeviceD2Ev': 0xfffffff004ad9518,
    '__ZN11IOHIDDevice10gMetaClassE': 0xfffffff006ae6fa0,
    '__ZTV11IOHIDDevice': hid_vptr - 16,
    '__ZN11IOHIDDevice4initEP12OSDictionary': hid_methods[14],
    '__ZN11IOHIDDevice5startEP9IOService': hid_methods[86],
})
for idx, name in enumerate(hentries):
    if '11IOHIDDevice' in name:
        bindings[name] = hid_methods[idx]
hid_late = OUT / 'GkX5xHidInput.late.o'

asm = OUT / 'original-bindings.S'
asm.write_text(''.join(f'.globl {name}\n.set {name}, {va:#x}\n' for name, va in sorted(bindings.items())))
sdk = run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c', asm, '-o', OUT / 'original-bindings.o'])

objcopy = find_llvm_objcopy()
late = OUT / 'NativeLegacyDisplay.late.o'
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp', obj, late])
pmgr_late = OUT / 'GkX5xPlatformPower.late.o'
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_GkX5xPlatformPower.cpp', pmgr_obj, pmgr_late])
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_GkX5xHidInput.cpp', hid_obj, hid_late])

# Build NativeGOPPresenter + NativeKeyStoreEvents (late-staged)
print(run(['python3', ROOT / 'scripts/build-arm-driver.py', 'NativeGOPPresenter'], text=True), end='')
gop = ROOT / 'build/native-gop-presenter'
gop_late = gop / 'NativeGOPPresenter.late.o'
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_NativeGOPPresenter.cpp', gop / 'NativeGOPPresenter.o', gop_late])

print(run(['python3', ROOT / 'scripts/build-arm-driver.py', 'NativeKeyStoreEvents'], text=True), end='')
keyevents = ROOT / 'build/apple-key-store-state'
keyevents_late = keyevents / 'NativeKeyStoreEvents.late.o'
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_NativeKeyStoreEvents.cpp',
     keyevents / 'NativeKeyStoreEvents.o', keyevents_late])

# Write clean board-specific GkX5xDisplayProbe.cpp (GopFramebuffer + AppleKeyStoreState lifecycle)
probe_cpp = OUT / 'GkX5xDisplayProbe.cpp'
probe_cpp.write_text(r'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// GK-X5X (MateBook E Go / SC8180XP) GOP display + AppleKeyStoreState lifecycle driver.
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSData.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <sys/proc.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void native_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" void native_gop_presenter_static_init(void) __asm__("__GLOBAL__sub_I_NativeGOPPresenter.cpp");
extern "C" IOService *native_gop_presenter_create(void);
extern "C" bool native_gop_gpu_offer(IOService *, void *, IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t, uint32_t);
extern "C" void native_gop_presenter_set_source(IOService *, IOService *);
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);

static IOService *pendingLegacyDisplay;
static IOService *activeLegacyDisplay;
static IOService *activeGOPNub;
static IOService *gpuHandoffPresenter;
static IORegistryEntry *unitScaleChosen;
static bool unitScaleAdded, unitRotationAdded;

static void finishUnitScalePolicy(bool keep) {
    if (unitScaleChosen && !keep) {
        if (unitScaleAdded) unitScaleChosen->removeProperty("display-scale");
        if (unitRotationAdded) unitScaleChosen->removeProperty("display-rotation");
    }
    OSSafeReleaseNULL(unitScaleChosen);
    unitScaleAdded = false;
    unitRotationAdded = false;
}

static bool publishOrMatchWord(IORegistryEntry *entry, const char *key, uint32_t value, bool &added) {
    OSObject *previous = entry->getProperty(key);
    if (previous) {
        OSData *data = OSDynamicCast(OSData, previous);
        uint32_t word = 0;
        if (!data || data->getLength() != sizeof(word)) return false;
        memcpy(&word, data->getBytesNoCopy(), sizeof(word));
        return word == value;
    }
    OSData *data = OSData::withBytes(&value, sizeof(value));
    bool result = data && entry->setProperty(key, data);
    OSSafeReleaseNULL(data);
    added = result;
    return result;
}

extern "C" {
volatile uint32_t native_legacy_stage;
volatile int native_legacy_meta_status = -1;
volatile uint32_t native_legacy_init_result, native_legacy_start_result, native_legacy_probe_match;
volatile uint32_t native_legacy_parent_match, native_legacy_object_size, native_legacy_released;
volatile uint64_t native_legacy_object, native_legacy_nub, native_legacy_workloop;
volatile uint32_t native_legacy_guard_slot;
volatile uint64_t native_legacy_guard_object, native_legacy_guard_caller;
volatile int native_legacy_surface_status = -1;
volatile uint32_t native_legacy_surface_found;
volatile uint64_t native_legacy_video_base, native_legacy_video_bytes;
volatile uint64_t native_legacy_gop_map, native_legacy_gop_virtual, native_legacy_gop_physical, native_legacy_gop_bytes;
volatile uint32_t native_legacy_gop_width, native_legacy_gop_height;
volatile uint32_t native_legacy_registration_calls, native_legacy_properties_length;
volatile uint32_t native_legacy_dt_attached;
volatile int native_legacy_unit_scale_status = -1;
volatile uint32_t native_legacy_unit_scale_calls, native_legacy_chosen_scale, native_legacy_chosen_rotation;
volatile uint32_t native_legacy_pm_stage, native_legacy_pm_calls, native_legacy_pm_callbacks, native_legacy_pm_ordinal;
volatile int native_legacy_pm_status = -1;
volatile uint32_t native_legacy_swap_validation_calls, native_legacy_swap_validation_result, native_legacy_swap_validation_reason;
volatile uint64_t native_legacy_swap_request, native_legacy_swap_surface;
volatile uint32_t native_legacy_transfer_calls;
volatile int native_legacy_transfer_status = -1;
volatile uint64_t native_legacy_transfer_bytes, native_legacy_transfer_request;
volatile uint32_t native_legacy_retirement_calls, native_legacy_retired_generation, native_legacy_presented_generation, native_legacy_retired_frames;
volatile uint64_t native_legacy_retired_current, native_legacy_retired_pending;
volatile uint32_t native_legacy_client_calls, native_legacy_client_type;
volatile int native_legacy_client_pid, native_legacy_client_status = -1;
volatile uint64_t native_legacy_client_task, native_legacy_client_object;
volatile uint32_t native_legacy_frame_count;
volatile uint32_t native_legacy_gpu_fallbacks, native_legacy_gpu_last_status;
volatile uint64_t native_legacy_copy_n;
uint64_t *native_legacy_vsync_ring;
volatile uint32_t native_legacy_vsync_count;

extern kern_return_t OSKextLoadKextWithIdentifier(const char *);

bool native_legacy_prepare_scanout(void) { return true; }
void native_legacy_display_checkpoint(void) {
    IOLog("GkX5xDisplay: stage=%u meta=%d init=%u surf=%d/%u probe=%u start=%u dt=%u scale=%d\n",
          native_legacy_stage, native_legacy_meta_status, native_legacy_init_result,
          native_legacy_surface_status, native_legacy_surface_found, native_legacy_probe_match,
          native_legacy_start_result, native_legacy_dt_attached, native_legacy_unit_scale_status);
}
void native_legacy_gop_mapping_checkpoint(void) {}
void native_legacy_client_checkpoint(void) {}
void native_legacy_pm_observed(unsigned stage, IOReturn status, unsigned long ordinal) {
    native_legacy_pm_stage = stage; native_legacy_pm_status = status;
    native_legacy_pm_ordinal = (uint32_t)ordinal;
    uint32_t n = native_legacy_pm_calls;
    native_legacy_pm_calls = n + 1;
    if (stage == 3) native_legacy_pm_callbacks = native_legacy_pm_callbacks + 1;
    if (n < 24) printf("GkX5xDisplay: pm #%u stage=%u status=0x%x ord=%lu\n", n, stage, (unsigned)status, ordinal);
}
void native_legacy_surface_rejected(uint64_t w, uint64_t h, uint32_t fmt, uint32_t planes, uint64_t stride, uint64_t alloc, uint64_t mem) {
    static uint32_t rej_n = 0;
    uint32_t n = rej_n++;
    if (n < 16) printf("GkX5xDisplay: surf REJ #%u %llux%llu fmt=0x%x planes=%u stride=%llu alloc=%llu mem=%llu\n",
                       n, w, h, fmt, planes, stride, alloc, mem);
}
void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx, uint64_t miny, uint64_t maxx, uint64_t maxy) {
    uint32_t n = native_legacy_frame_count;
    native_legacy_frame_count = n + 1;
    if (n < 8) printf("gkx5x-fb: frame %u kind %u: %llu lit (%llu,%llu)-(%llu,%llu)\n", n, kind, count, minx, miny, maxx, maxy);
}
void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
void native_legacy_swap_stage(unsigned) {}
void native_legacy_vsync_observed(unsigned kind, unsigned) {
    if (kind == 1 || kind == 2 || kind == 3) {
        native_legacy_vsync_count = native_legacy_vsync_count + 1;
    }
}
void vc_progress_set(boolean_t enable, uint32_t vc_delay);

volatile int gkx5x_screen_muted = 0;

void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *request, const void *surface) {
    uint32_t n = native_legacy_swap_validation_calls;
    native_legacy_swap_validation_calls = n + 1;
    native_legacy_swap_validation_result = accepted;
    native_legacy_swap_validation_reason = reason;
    native_legacy_swap_request = (uintptr_t)request;
    native_legacy_swap_surface = (uintptr_t)surface;
    if (accepted && !gkx5x_screen_muted) {
        printf("GkX5xDisplay: muting screen console for iPadOS (BOOTLOG stays active)!\n");
        vc_progress_set(FALSE, 0);
        gkx5x_screen_muted = 1;
    }
    static uint32_t rej_logged = 0;
    if (n < 6 || (!accepted && rej_logged < 16)) {
        if (!accepted) rej_logged++;
        printf("GkX5xDisplay: swap #%u acc=%u reason=%u surf=%llx\n",
               n, accepted ? 1u : 0u, reason, (uint64_t)(uintptr_t)surface);
    }
}
volatile uint64_t native_legacy_copy_ticks_total = 0;
volatile uint64_t native_legacy_copy_ticks_last = 0;
volatile uint64_t native_legacy_copy_ticks_max = 0;
void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t) {
    native_legacy_copy_n = native_legacy_copy_n + 1;
    native_legacy_copy_ticks_total = native_legacy_copy_ticks_total + ticks;
    native_legacy_copy_ticks_last = ticks;
    if (ticks > native_legacy_copy_ticks_max) native_legacy_copy_ticks_max = ticks;
}
void native_legacy_transfer_observed(IOReturn status, const void *request, uint64_t bytes) {
    uint32_t n = native_legacy_transfer_calls;
    native_legacy_transfer_calls = n + 1;
    native_legacy_transfer_status = status;
    native_legacy_transfer_request = (uintptr_t)request;
    native_legacy_transfer_bytes = bytes;
    if (n < 6 || status != kIOReturnSuccess) {
        printf("GkX5xDisplay: xfer #%u status=0x%x bytes=%llu\n", n, (unsigned)status, bytes);
    }
}
bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride, uint32_t width, uint32_t height, uint32_t format) {
    return gpuHandoffPresenter && native_gop_gpu_offer(gpuHandoffPresenter, display, memory, stride, width, height, format);
}
void native_legacy_gpu_fallback_observed(int status) {
    native_legacy_gpu_last_status = (uint32_t)status;
    native_legacy_gpu_fallbacks = native_legacy_gpu_fallbacks + 1;
}
void native_legacy_retirement_observed(IOService *display) {
    const unsigned char *bytes = reinterpret_cast<const unsigned char *>(display);
    uint64_t current = 0, pending = 0; uint32_t completed = 0, presented = 0, frames = 0;
    memcpy(&current, bytes + 5472, 8); memcpy(&pending, bytes + 5480, 8);
    memcpy(&completed, bytes + 5820, 4); memcpy(&presented, bytes + 5824, 4); memcpy(&frames, bytes + 252, 4);
    native_legacy_retired_current = current; native_legacy_retired_pending = pending;
    native_legacy_retired_generation = completed; native_legacy_presented_generation = presented;
    native_legacy_retired_frames = frames;
    uint32_t n = native_legacy_retirement_calls;
    native_legacy_retirement_calls = n + 1;
    if (n < 6) {
        printf("GkX5xDisplay: retire #%u comp=%u pres=%u frames=%u\n", n, completed, presented, frames);
    }
}
void native_legacy_registration_observed(IOService *) {
    native_legacy_registration_calls = native_legacy_registration_calls + 1;
}
void native_legacy_client_enter(task_t task, uint32_t type) {
    native_legacy_client_calls = native_legacy_client_calls + 1;
    native_legacy_client_task = (uintptr_t)task;
    native_legacy_client_type = type;
    native_legacy_client_pid = task ? proc_pid((proc_t)get_bsdtask_info(task)) : 0;
}
void native_legacy_client_observed(IOReturn status, IOUserClient *client) {
    native_legacy_client_status = status;
    native_legacy_client_object = (uintptr_t)client;
    if (native_legacy_client_calls <= 16) {
        const char *cls = client ? client->getMetaClass()->getClassName() : "null";
        printf("GkX5xDisplay: client #%u pid=%d type=%u status=0x%x cls=%s\n",
               native_legacy_client_calls, native_legacy_client_pid, native_legacy_client_type,
               (unsigned)status, cls);
    }
}
bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping, uint32_t width, uint32_t height) {
    if ((uintptr_t)object != native_legacy_object) panic("NativeLegacyDisplay: wrong mapping owner");
    native_legacy_gop_map = (uintptr_t)mapping;
    native_legacy_gop_virtual = mapping->getVirtualAddress();
    native_legacy_gop_physical = mapping->getPhysicalAddress();
    native_legacy_gop_bytes = mapping->getLength();
    native_legacy_gop_width = width;
    native_legacy_gop_height = height;
    unsigned enabled = 0; PE_parse_boot_argn("offline-legacy-unit-scale", &enabled, sizeof(enabled));
    if (!enabled) return true;
    native_legacy_unit_scale_calls = native_legacy_unit_scale_calls + 1;
    native_legacy_unit_scale_status = 1;
    unsigned phase = 0; PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    unsigned rot = 0; PE_parse_boot_argn("fb-rotate", &rot, sizeof(rot));
    const bool rotated = (rot == 1 || rot == 3);
    PE_Video video = {};
    if (enabled < 1 || enabled > 3 || phase != 4 || unitScaleChosen || PE_current_console(&video) ||
        video.v_rotate || mapping->getPhysicalAddress() != video.v_baseAddr) return false;
    const uint32_t expectW = rotated ? static_cast<uint32_t>(video.v_height) : static_cast<uint32_t>(video.v_width);
    const uint32_t expectH = rotated ? static_cast<uint32_t>(video.v_width) : static_cast<uint32_t>(video.v_height);
    if (expectW != width || expectH != height) return false;
    unitScaleChosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!unitScaleChosen || !publishOrMatchWord(unitScaleChosen, "display-scale", enabled, unitScaleAdded) ||
        !publishOrMatchWord(unitScaleChosen, "display-rotation", video.v_rotate, unitRotationAdded)) {
        finishUnitScalePolicy(false); return false;
    }
    native_legacy_chosen_scale = enabled;
    native_legacy_chosen_rotation = video.v_rotate;
    native_legacy_unit_scale_status = 0;
    return true;
}
__attribute__((noreturn, noinline)) void native_legacy_backend_guard(unsigned slot, void *object, void *caller) {
    native_legacy_guard_slot = slot;
    native_legacy_guard_object = (uintptr_t)object;
    native_legacy_guard_caller = (uintptr_t)caller;
    panic("NativeLegacyDisplay: leaf=%u caller=%llx stage=%u PM=%u swap=%u/%u copy=%08x",
          slot, (uint64_t)(uintptr_t)caller, native_legacy_stage, native_legacy_pm_stage,
          native_legacy_swap_validation_result, native_legacy_swap_validation_reason,
          (unsigned)native_legacy_transfer_status);
}

// Optional GPU/DPU weak hooks (overridden when Phase 3 Adreno 685 driver is linked)
volatile uint32_t native_ufs_dpu_state = 0;
uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }
__attribute__((weak)) bool native_adreno_surface_fence(uint64_t, uint64_t, uint64_t, void *) { return false; }
__attribute__((weak)) bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
__attribute__((weak)) bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
__attribute__((weak)) void native_adreno_register_display_wake(void (*)(void *), void *) {}
__attribute__((weak)) void native_adreno_arm_display_watch(uint32_t, uint32_t, uint32_t, bool) {}
__attribute__((weak)) void native_adreno_disarm_display_watch(void) {}
__attribute__((weak)) int native_gpu_trace_enabled(void) { return 0; }
__attribute__((weak)) void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}

extern unsigned long gPhysBase;
extern unsigned long gPhysSize;
extern vm_offset_t ml_static_ptovirt(vm_offset_t paddr);

// Hand off /chosen/memory-map/GpuAddon (loaded by DarwinBoot from kernel.macho.gpuaddon)
// to kern_exec.c native_gpu_addon_prepare() when boot-arg gpu-addon=1 is active.
int native_ram_block_gpu_addon(const uint8_t **data, uint64_t *bytes) {
    if (!data || !bytes) return 0;
    *data = nullptr;
    *bytes = 0;
    IORegistryEntry *map = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    if (!map) return 0;
    OSData *range = OSDynamicCast(OSData, map->getProperty("GpuAddon"));
    uint64_t physical = 0, size = 0;
    if (range && range->getLength() == 16) {
        memcpy(&physical, range->getBytesNoCopy(), 8);
        memcpy(&size, static_cast<const uint8_t *>(range->getBytesNoCopy()) + 8, 8);
    }
    map->release();
    if (!size || size > (UINT64_C(64) << 20) || (physical & 4095) ||
        physical < gPhysBase || size > gPhysSize || physical - gPhysBase > gPhysSize - size) {
        if (size) {
            printf("GkX5xGpuAddon: reject phys=0x%llx size=%llu (phys=[0x%lx,+0x%lx])\n",
                   (unsigned long long)physical, (unsigned long long)size, gPhysBase, gPhysSize);
        }
        return 0;
    }
    *data = reinterpret_cast<const uint8_t *>(ml_static_ptovirt(static_cast<vm_offset_t>(physical)));
    if (!*data) return 0;
    *bytes = size;
    printf("GkX5xGpuAddon: handoff phys=0x%llx size=%llu va=%p\n",
           (unsigned long long)physical, (unsigned long long)size, *data);
    return 1;
}

// AppleKeyStoreState callbacks
volatile uint32_t native_keyevents_stage, native_keyevents_refused_opens;
volatile int native_keyevents_status = -1;
volatile uint64_t native_keyevents_service;
volatile uint32_t native_aks_opens, native_aks_calls;

void native_keyevents_open_refused(void) { native_keyevents_refused_opens = native_keyevents_refused_opens + 1; }
bool native_aks_state_enabled(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned v = 0;
        cached = PE_parse_boot_argn("aks", &v, sizeof(v)) && v == 1;
    }
    return cached == 1;
}
uint32_t native_aks_lock_state(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned v = 0;
        if (!PE_parse_boot_argn("aks-sls", &v, sizeof(v)) || v > 7) v = 0;
        cached = (int)v;
    }
    return (uint32_t)cached;
}
size_t native_aks_device_id(uint8_t *out, size_t capacity) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    size_t n = 0;
    if (id && id->getLength() >= 8 && id->getLength() <= capacity) {
        const uint8_t *bytes = static_cast<const uint8_t *>(id->getBytesNoCopy());
        bool nonzero = false;
        for (unsigned i = 0; i < id->getLength(); ++i) { out[i] = bytes[i]; nonzero |= bytes[i] != 0; }
        if (nonzero) n = id->getLength();
    }
    if (chosen) chosen->release();
    return n;
}
void native_aks_opened(void) {
    uint32_t n = native_aks_opens;
    native_aks_opens = n + 1;
    if (n < 8) printf("GkX5xKeyStore: client open #%u\n", n);
}
void native_aks_call(uint32_t, int32_t) { native_aks_calls = native_aks_calls + 1; }

static void gkx5x_keystore_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("offline-key-events", &enabled, sizeof(enabled)) || enabled != 1 || native_keyevents_stage) return;
    native_keyevents_stage = 1;
    const OSSymbol *name = OSSymbol::withCString("AppleKeyStore");
    bool absent = name && !OSMetaClass::getMetaClassWithName(name);
    OSSafeReleaseNULL(name);
    if (!absent) return;
    IOService *provider = IOService::getResourceService();
    if (!provider) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return;
    native_keyevents_static_init();
    native_keyevents_status = OSMetaClass::postModLoad(handle);
    if (native_keyevents_status) return;
    native_keyevents_stage = 2;
    IOService *service = native_keyevents_allocate();
    bool ok = service && service->init() && service->attach(provider) && service->start(provider);
    if (!ok) {
        if (service) service->release();
        native_keyevents_status = kIOReturnError;
        return;
    }
    native_keyevents_service = (uintptr_t)service;
    native_keyevents_status = kIOReturnSuccess;
    native_keyevents_stage = 3;
    printf("GkX5xKeyStore: AppleKeyStore started (aks=%u sls=%u)\n",
           native_aks_state_enabled() ? 1u : 0u, native_aks_lock_state());
}

void gkx5x_bootlog_putc(char c, int in_debugger);

static int gkx5x_halt_restart(unsigned int type) {
    if (type != kPEHaltCPU && type != kPEUPSDelayHaltCPU &&
        type != kPERestartCPU && type != kPEPanicRestartCPU) {
        return 0;
    }
    const bool is_halt = (type == kPEHaltCPU || type == kPEUPSDelayHaltCPU);
    gkx5x_screen_muted = 0;
    printf("GkX5xPower: haltRestart type=%u (%s)\n", type, is_halt ? "POWER_OFF" : "RESET");
    gkx5x_bootlog_putc('\n', 1);
    // Let USB-C SSD commit the flushed BOOTLOG.TXT sectors before PSCI cuts power.
    uint64_t freq = 19200000ULL, t0 = 0, t1 = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    if (!freq) freq = 19200000ULL;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(t0));
    do {
        __asm__ volatile("yield");
        __asm__ volatile("mrs %0, cntpct_el0" : "=r"(t1));
    } while (t1 - t0 < freq / 50ULL);
    const uint64_t fid = is_halt ? 0x84000008ULL : 0x84000009ULL; // PSCI SYSTEM_OFF / SYSTEM_RESET
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = 0;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
    printf("GkX5xPower: PSCI 0x%llx returned 0x%llx\n",
           (unsigned long long)fid, (unsigned long long)x0);
    gkx5x_bootlog_putc('\n', 1);
    for (;;) { __asm__ volatile("wfe"); }
}

void native_legacy_display_probe(void) {
    PE_halt_restart = gkx5x_halt_restart;
    if (native_legacy_stage) return;
    native_legacy_stage = 1;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { native_legacy_display_checkpoint(); return; }
    native_legacy_display_static_init();
    native_gop_presenter_static_init();
    native_legacy_meta_status = OSMetaClass::postModLoad(handle);
    if (native_legacy_meta_status) { native_legacy_display_checkpoint(); return; }
    PE_Video video = {};
    native_legacy_stage = 2;
    if (PE_current_console(&video) || !video.v_baseAddr || !video.v_width || !video.v_height || video.v_depth != 32 ||
        video.v_rotate || video.v_width > 16384 || video.v_height > 16384 || video.v_rowBytes < video.v_width * 4 ||
        video.v_rowBytes > UINT64_MAX / video.v_height) {
        native_legacy_display_checkpoint();
        return;
    }
    IOService *display = native_legacy_display_allocate();
    native_legacy_object = (uintptr_t)display;
    if (!display) { native_legacy_display_checkpoint(); return; }
    native_legacy_object_size = display->getMetaClass()->getClassSize();
    native_legacy_parent_match = (display->metaCast("IOMobileFramebufferLegacy") &&
                                  display->metaCast("IOMobileFramebuffer") &&
                                  display->metaCast("IOService"));
    native_legacy_stage = 3;
    native_legacy_init_result = display->init();
    unsigned phase = 1; PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    if (native_legacy_init_result && (phase == 2 || phase == 3 || phase == 4)) {
        pendingLegacyDisplay = display;
        return;
    }
    native_legacy_stage = 7; display->release(); native_legacy_released = 1; native_legacy_stage = 8;
    native_legacy_display_checkpoint();
}

void gkx5x_pmgr_probe(void);
void gkx5x_hid_input_probe(void);
void gkx5x_gpu_probe_boot(void);

void native_legacy_display_late_probe(void) {
    PE_halt_restart = gkx5x_halt_restart;
    gkx5x_pmgr_probe();
    gkx5x_keystore_probe();
    {
        kern_return_t hid_rc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
        kern_return_t drv_rc = (hid_rc == KERN_SUCCESS)
            ? OSKext::loadKextWithIdentifier("com.apple.iokit.IOHIDEventDriver",
                  true, false, kOSKextExcludeNone, kOSKextExcludeNone, nullptr)
            : hid_rc;
        printf("GkX5xHID: IOHIDFamily=%d IOHIDEventDriver=%d\n", (int)hid_rc, (int)drv_rc);
        if (hid_rc == KERN_SUCCESS) {
            gkx5x_hid_input_probe();
        }
    }
    IOService *display = pendingLegacyDisplay;
    if (!display) { native_legacy_display_checkpoint(); return; }
    pendingLegacyDisplay = nullptr;
    native_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
    OSDictionary *matching = OSDictionary::withCapacity(1);
    {
        const OSObject *snames[] = { OSString::withCString("IOCoreSurfaceRoot"), OSString::withCString("IOSurfaceRoot") };
        OSArray *list = (snames[0] && snames[1]) ? OSArray::withObjects(snames, 2) : nullptr;
        if (!matching || !list || !matching->setObject(gIONameMatchKey, list)) OSSafeReleaseNULL(matching);
        OSSafeReleaseNULL(list);
        for (const OSObject *n : snames) if (n) n->release();
    }
    IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    native_legacy_surface_found = surface != nullptr;
    OSSafeReleaseNULL(surface);
    OSSafeReleaseNULL(matching);
    PE_Video video = {};
    if (!native_legacy_surface_status && native_legacy_surface_found && !PE_current_console(&video) &&
        video.v_baseAddr && video.v_width && video.v_height && video.v_depth == 32 && !video.v_rotate &&
        video.v_width <= 16384 && video.v_height <= 16384 && video.v_rowBytes >= video.v_width * 4 &&
        video.v_rowBytes <= UINT64_MAX / video.v_height) {
        native_legacy_video_base = video.v_baseAddr;
        native_legacy_video_bytes = video.v_rowBytes * video.v_height;
        native_legacy_stage = 4;
        IOService *nub = new IOService;
        native_legacy_nub = (uintptr_t)nub;
        bool nubAttached = false, nubStarted = false, attached = false, started = false, dtAttached = false;
        IORegistryEntry *displayTreeParent = nullptr;
        IOService *parent = IOService::getResourceService();
        IODeviceMemory *memory = IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
        OSArray *ranges = OSArray::withCapacity(1);
        if (nub && memory && ranges && parent && nub->init()) {
            ranges->setObject(memory);
            nub->setDeviceMemory(ranges);
            nub->setName("NativeGOPFramebuffer");
            nubAttached = nub->attach(parent);
            if (nubAttached) nubStarted = nub->start(parent);
            if (nubStarted) {
                unsigned phase = 0; PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
                if (phase == 4) {
                    displayTreeParent = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
                    const char type[] = "display-subsystem";
                    OSData *data = OSData::withBytes(type, sizeof(type));
                    if (displayTreeParent && data && nub->setProperty("device_type", data)) {
                        nub->setName("gop-display", gIODTPlane);
                        dtAttached = nub->attachToParent(displayTreeParent, gIODTPlane);
                    }
                    OSSafeReleaseNULL(data);
                    native_legacy_dt_attached = dtAttached;
                }
                SInt32 score = 0;
                native_legacy_probe_match = (phase != 4 || dtAttached) && display->probe(nub, &score) == display;
                if (native_legacy_probe_match) attached = display->attach(nub);
                if (attached) {
                    native_legacy_stage = 5;
                    started = display->start(nub);
                    native_legacy_start_result = started;
                }
                if (started && phase == 4) {
                    activeLegacyDisplay = display;
                    activeGOPNub = nub;
                    native_legacy_stage = 10;
                    {
                        unsigned gpu = 0;
                        PE_parse_boot_argn("fb-gpu", &gpu, sizeof(gpu));
                        if (gpu == 1) {
                            IOService *handoff = native_gop_presenter_create();
                            IOService *home = IOService::getResourceService();
                            bool handoffAttached = false;
                            if (handoff && home) native_gop_presenter_set_source(handoff, nub);
                            if (handoff && home && handoff->init() && (handoffAttached = handoff->attach(home)) && handoff->start(home)) {
                                gpuHandoffPresenter = handoff;
                            } else {
                                if (handoffAttached) handoff->detach(home);
                                OSSafeReleaseNULL(handoff);
                            }
                            printf("GkX5xDisplay: NativeGOPPresenter (fb-gpu=1) attached=%u\n", gpuHandoffPresenter ? 1u : 0u);
                        }
                    }
                    finishUnitScalePolicy(true);
                    OSSafeReleaseNULL(displayTreeParent);
                    printf("GkX5xDisplay: GOP %ux%u (phys %lux%lu) published via NativeLegacyDisplay!\n",
                           native_legacy_gop_width, native_legacy_gop_height,
                           video.v_width, video.v_height);
                    native_legacy_display_checkpoint();
                    gkx5x_gpu_probe_boot();
                    return;
                }
            }
        }
        native_legacy_stage = 6;
        finishUnitScalePolicy(false);
        if (started) display->stop(nub);
        if (attached) display->detach(nub);
        if (dtAttached) nub->detachFromParent(displayTreeParent, gIODTPlane);
        if (nubStarted) nub->stop(parent);
        if (nubAttached) nub->detach(parent);
        OSSafeReleaseNULL(ranges);
        OSSafeReleaseNULL(memory);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(displayTreeParent);
    }
    native_legacy_stage = 7; display->release(); native_legacy_released = 1; native_legacy_stage = 8;
    native_legacy_display_checkpoint();
}
}
''')

# Compile GkX5xDisplayProbe.cpp using XNU's IOPlatformExpert.cpo.json recipe
r = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
cmd, args, i = [], r['arguments'], 0
probe_obj = OUT / 'GkX5xDisplayProbe.o'
while i < len(args):
    v = args[i]
    if v == r['file']:
        cmd.append(str(probe_cpp))
    elif v == '-o':
        cmd += ['-o', str(probe_obj)]
        i += 1
    elif v == '-Xclang' and i + 1 < len(args) and args[i + 1].startswith('-W'):
        i += 1
    elif not v.startswith('-W'):
        cmd.append(v)
    i += 1
cmd += ['-Wall', '-Wextra', '-Wno-unused-parameter', '-Wno-unnecessary-virtual-specifier',
        '-Wno-c99-designator', '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion',
        '-mgeneral-regs-only', '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(cmd, cwd=r['directory'])

# Generate GkX5xA685Fw.h out-of-tree in OUT (embeds local a640_gmu.bin / a630_sqe.fw / qcdxkmsuc8180.mbn when present; stubs on CI)
def _find_local_fw(rels):
    for base in (ROOT, ROOT.parent / 'UniXNU-gkx5x', ROOT.parents[2] / 'UniXNU-gkx5x', ROOT.parents[3] / 'local-firmware-backup'):
        for rel in rels:
            p = base / rel
            if p.is_file():
                return p
    return None

def _emit_fw_array(macro, varname, path):
    if path is None:
        return [f'#define {macro} 0', f'static const uint8_t {varname}[4] = {{0, 0, 0, 0}};']
    data = path.read_bytes()
    lines = [f'#define {macro} 1', f'static const uint8_t {varname}[{len(data)}] = {{']
    for off in range(0, len(data), 16):
        lines.append('    ' + ', '.join(f'0x{b:02x}' for b in data[off:off + 16]) + ',')
    lines.append('};')
    return lines

fw_gmu = _find_local_fw(['firmware/a640_gmu.bin', 'qcom/a640_gmu.bin', 'a640_gmu.bin'])
fw_sqe = _find_local_fw(['firmware/a630_sqe.fw', 'qcom/a630_sqe.fw', 'a630_sqe.fw'])
fw_zap = _find_local_fw(['firmware/qcdxkmsuc8180.mbn', 'qcdxkmsuc8180.mbn'])
fw_lines = ['#pragma once', '#include <stdint.h>']
fw_lines += _emit_fw_array('GKX5X_HAVE_A640_GMU_FW', 'kGkX5xA640GmuFw', fw_gmu)
fw_lines += _emit_fw_array('GKX5X_HAVE_A630_SQE_FW', 'kGkX5xA630SqeFw', fw_sqe)
fw_lines += _emit_fw_array('GKX5X_HAVE_A685_ZAP_FW', 'kGkX5xA685ZapFw', fw_zap)
(OUT / 'GkX5xA685Fw.h').write_text('\n'.join(fw_lines) + '\n')
print(f'gkx5x gpu fw: gmu={int(fw_gmu is not None)} sqe={int(fw_sqe is not None)} zap={int(fw_zap is not None)}')

# Compile GkX5xGpuProbe.cpp (SC8180XP Adreno 685 Stage 1-6 bring-up)
gpu_probe_candidates = [
    ROOT / 'drivers/GkX5xGpuProbe.cpp',
    ROOT.parent / 'UniXNU-gkx5x/drivers/GkX5xGpuProbe.cpp',
    ROOT.parents[2] / 'UniXNU-gkx5x/drivers/GkX5xGpuProbe.cpp',
]
gpu_probe_cpp = next((p for p in gpu_probe_candidates if p.is_file()), None)
require(gpu_probe_cpp is not None, 'GkX5xGpuProbe.cpp found')
gcmd, gargs, gi = [], r['arguments'], 0
gpu_probe_obj = OUT / 'GkX5xGpuProbe.o'
while gi < len(gargs):
    v = gargs[gi]
    if v == r['file']:
        gcmd.append(str(gpu_probe_cpp))
    elif v == '-o':
        gcmd += ['-o', str(gpu_probe_obj)]
        gi += 1
    elif v == '-Xclang' and gi + 1 < len(gargs) and gargs[gi + 1].startswith('-W'):
        gi += 1
    elif not v.startswith('-W'):
        gcmd.append(v)
    gi += 1
gcmd += ['-Wall', '-Wextra', '-Wno-unused-parameter', '-mgeneral-regs-only',
         '-I', str(OUT), '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(gcmd, cwd=r['directory'])

# Compile GkX5xProcProbe.c using XNU's osfmk startup.o.json recipe
proc_c = OUT / 'GkX5xProcProbe.c'
proc_c.write_text(r'''
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/processor.h>
#include <kern/simple_lock.h>
#include <machine/machine_routines.h>
#include <arm/thread.h>
#include <vm/vm_map.h>
#include <vm/pmap.h>
#include <string.h>
#include <kern/misc_protos.h>

extern volatile uint32_t armcpu_core_timer[8];
extern volatile uint32_t armcpu_core_sgi[8];
__attribute__((weak)) volatile uint32_t armcpu_core_irq_phase[8] = {0};
__attribute__((weak)) volatile uint32_t armcpu_core_irq_id[8] = {0};
extern volatile uint32_t armcpu_smp_step[8];
extern volatile uint32_t armcpu_smp_fail[8];
extern volatile int32_t armcpu_smp_psci_rc[8];
__attribute__((weak)) volatile uint32_t native_legacy_swapstat[16] = {0};
__attribute__((weak)) volatile uint64_t native_legacy_swap_timeouts = 0;
__attribute__((weak)) volatile uint32_t native_legacy_copy_n = 0;
__attribute__((weak)) volatile uint64_t native_legacy_copy_ticks_total = 0;
__attribute__((weak)) volatile uint64_t native_legacy_copy_ticks_last = 0;
__attribute__((weak)) volatile uint64_t native_legacy_copy_ticks_max = 0;
__attribute__((weak)) volatile uint64_t native_gop_gpu_offers = 0;
__attribute__((weak)) volatile uint64_t native_gop_gpu_completions = 0;
__attribute__((weak)) volatile uint64_t native_gop_gpu_failures = 0;
__attribute__((weak)) volatile uint32_t native_legacy_gpu_fallbacks = 0;
__attribute__((weak)) volatile uint32_t native_legacy_gpu_last_status = 0;
__attribute__((weak)) volatile int native_gpu_addon_files = -1;
__attribute__((weak)) volatile int native_gpu_addon_written = 0;
__attribute__((weak)) volatile int native_gpu_addon_same = 0;
__attribute__((weak)) volatile int native_gpu_addon_failed = 0;
__attribute__((weak)) volatile int native_gpu_addon_error = 0;
__attribute__((weak)) volatile int native_gpu_addon_stage = 0;
__attribute__((weak)) volatile int native_gpu_addon_status = -1;
__attribute__((weak)) volatile int native_gpu_addon2_stage = 0;
__attribute__((weak)) volatile int native_gpu_addon2_status = -1;
extern bool native_adreno_fences(uint32_t *submitted, uint32_t *retired);

extern unsigned long gPhysBase;
extern unsigned long gPhysSize;
extern pmap_paddr_t avail_start;
extern pmap_paddr_t avail_end;
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
static vm_offset_t gkx5x_gicr_va = 0;
static uint32_t gkx5x_prev_tmr[8] = {0};
static int gkx5x_have_prev_tmr = 0;

static uint32_t gkx5x_rd32(vm_offset_t addr) {
    uint32_t v = *(const volatile uint32_t *)(uintptr_t)addr;
    __asm__ volatile("dmb ld" ::: "memory");
    return v;
}

static uint32_t gkx5x_read_user_u32(task_t tk, uint64_t va) {
    if (!tk || !va || (va & 3ULL)) return 0;
    vm_map_t map = get_task_map(tk);
    if (!map) return 0;
    pmap_t pm = vm_map_pmap(map);
    if (!pm) return 0;
    ppnum_t ppn = pmap_find_phys(pm, (addr64_t)va);
    if (!ppn) return 0;
    pmap_paddr_t pa = ptoa(ppn) | (pmap_paddr_t)(va & PAGE_MASK);
    return *(const volatile uint32_t *)(uintptr_t)phystokv(pa);
}

static int gkx5x_read_user_u64(task_t tk, uint64_t va, uint64_t *out) {
    if (!tk || !va || (va & 7ULL) || !out) return 0;
    vm_map_t map = get_task_map(tk);
    if (!map) return 0;
    pmap_t pm = vm_map_pmap(map);
    if (!pm) return 0;
    ppnum_t ppn = pmap_find_phys(pm, (addr64_t)va);
    if (!ppn) return 0;
    pmap_paddr_t pa = ptoa(ppn) | (pmap_paddr_t)(va & PAGE_MASK);
    *out = *(const volatile uint64_t *)(uintptr_t)phystokv(pa);
    return 1;
}

static void gkx5x_print_gpu_methods(const char *tag) {
    (void)tag;
}

struct proc; typedef struct proc *proc_t;
extern char *proc_best_name(proc_t);
extern int proc_pid(proc_t);
extern task_t proc_task(proc_t);
extern void *get_bsdtask_info(task_t);
extern void proc_iterate(unsigned, int (*)(proc_t, void *), void *, int (*)(proc_t, void *), void *);
#define PROC_RETURNED 0
#define PROC_ALLPROCLIST (1U << 0)
#define PROC_NOWAITTRANS (1U << 2)

static const char *const kTargets[] = {
    "launchd", "backboardd", "SpringBoard", "PreBoard", "runningboardd",
    "lsd", "keybagd", "cfprefsd", "containermanagerd", "com.apple.datami",
    "securityd", "datamigrator", "Spotlight", "InputUI", "kbd"
};

struct GkX5xThrSnap {
    unsigned idx;
    unsigned flags;
    int pri;
    int last_cpu;
    int chosen_cpu;
    unsigned active;
    uint64_t tid;
    uint64_t w;
    uint64_t c;
    uint64_t kpc;
    uint64_t klr;
    uint64_t kslr;
    uint64_t bt[4];
    uint64_t upc;
    uint64_t ulr;
    uint64_t ux0;
    uint64_t ux1;
};

static int gkx5x_proc_filter(proc_t p, void *arg) {
    (void)arg;
    const char *name = proc_best_name(p);
    if (!name) return 0;
    for (unsigned i = 0; i < sizeof(kTargets) / sizeof(kTargets[0]); ++i) {
        if (!strcmp(name, kTargets[i])) return 1;
    }
    return 0;
}

static int gkx5x_proc_inspect(proc_t p, void *arg) {
    (void)arg;
    const char *name = proc_best_name(p);
    int pid = proc_pid(p);
    task_t task = proc_task(p);
    if (!task || !task_lock_try(task)) {
        printf("GkX5xProc: %s[%d] task busy/null\n", name ? name : "?", pid);
        return PROC_RETURNED;
    }
    unsigned total = (unsigned)task->thread_count;
    unsigned slide = task->task_shared_region_slide;
    unsigned running = 0, waiting = 0, busy = 0, count = 0;
    unsigned st0 = 0; int pri0 = 0;
    uint64_t w0 = 0, c0 = 0, u0 = 0;
    uint64_t run_pc = 0, run_lr = 0;
    int dump_all = (name && (!strcmp(name, "containermanagerd") || !strcmp(name, "SpringBoard") || !strcmp(name, "backboardd")));
    struct GkX5xThrSnap snaps[24];
    unsigned nsnaps = 0;
    thread_t thread;
    queue_iterate(&task->threads, thread, thread_t, task_threads) {
        if (count++ >= 64) break;
        bool irq = ml_set_interrupts_enabled(false);
        if (!simple_lock_try(&thread->sched_lock, &thread_lck_grp)) {
            ++busy; ml_set_interrupts_enabled(irq); continue;
        }
        unsigned flags = (unsigned)thread->state;
        running += (flags & TH_RUN) != 0;
        waiting += (flags & TH_WAIT) != 0;
        if ((flags & TH_RUN) && !run_pc && thread->machine.upcb) {
            run_pc = (uint64_t)get_saved_state_pc(thread->machine.upcb);
            run_lr = (uint64_t)get_saved_state_lr(thread->machine.upcb);
        }
        if (count == 1) {
            st0 = flags; pri0 = thread->sched_pri;
            w0 = (uint64_t)thread->wait_event;
            c0 = (uint64_t)thread->continuation;
            if (thread->machine.upcb) u0 = (uint64_t)get_saved_state_pc(thread->machine.upcb);
        }
        if ((dump_all || (flags & TH_RUN)) && nsnaps < 24) {
            struct GkX5xThrSnap *s = &snaps[nsnaps++];
            memset(s, 0, sizeof(*s));
            s->idx = count - 1;
            s->flags = flags;
            s->pri = thread->sched_pri;
            processor_t lp = thread->last_processor;
            processor_t cp = thread->chosen_processor;
            s->last_cpu = lp ? lp->cpu_id : -1;
            s->chosen_cpu = cp ? cp->cpu_id : -1;
            s->active = (lp && lp->active_thread == thread) ? 1u : 0u;
            s->tid = thread->thread_id;
            s->w = (uint64_t)thread->wait_event;
            s->c = (uint64_t)thread->continuation;
            if (thread->machine.kpcb) {
                s->kpc = (uint64_t)get_saved_state_pc(thread->machine.kpcb);
                s->klr = (uint64_t)get_saved_state_lr(thread->machine.kpcb);
            }
            vm_offset_t kstk = thread->kernel_stack;
            if (kstk) {
                thread_kernel_state_t kst = thread_get_kernel_state(thread);
                s->kslr = kst->machine.ss.lr;
                uint64_t fp = kst->machine.ss.fp;
                vm_offset_t ktop = kstk + kernel_stack_size;
                for (unsigned bi = 0; bi < 4; ++bi) {
                    if (fp < kstk || fp + 16 > ktop || (fp & 7ULL) != 0) break;
                    const uint64_t *frame = (const uint64_t *)(uintptr_t)fp;
                    uint64_t next_fp = frame[0];
                    s->bt[bi] = frame[1];
                    if (next_fp <= fp) break;
                    fp = next_fp;
                }
            }
            if (thread->machine.upcb) {
                s->upc = (uint64_t)get_saved_state_pc(thread->machine.upcb);
                s->ulr = (uint64_t)get_saved_state_lr(thread->machine.upcb);
                s->ux0 = (uint64_t)get_saved_state_reg(thread->machine.upcb, 0);
                s->ux1 = (uint64_t)get_saved_state_reg(thread->machine.upcb, 1);
            }
        }
        thread_unlock(thread);
        ml_set_interrupts_enabled(irq);
    }
    task_unlock(task);
    printf("GkX5xProc: %s[%d] n=%u r=%u w=%u b=%u s=%x/%d W0=%llx C0=%llx U0=%llx R=%llx/%llx +0x%x\n",
           name ? name : "?", pid, total, running, waiting, busy, st0, pri0,
           (unsigned long long)w0, (unsigned long long)c0, (unsigned long long)u0,
           (unsigned long long)run_pc, (unsigned long long)run_lr, slide);
    for (unsigned si = 0; si < nsnaps; ++si) {
        const struct GkX5xThrSnap *s = &snaps[si];
        printf("  GkX5xThr: %s[%d] T%u tid=%llu st=%x pri=%d cpu=%d/%d act=%u W=%llx C=%llx kpc=%llx klr=%llx kslr=%llx bt=%llx,%llx,%llx,%llx upc=%llx ulr=%llx x0=%llx x1=%llx\n",
               name ? name : "?", pid, s->idx, (unsigned long long)s->tid,
               s->flags, s->pri, s->last_cpu, s->chosen_cpu, s->active,
               (unsigned long long)s->w, (unsigned long long)s->c,
               (unsigned long long)s->kpc, (unsigned long long)s->klr,
               (unsigned long long)s->kslr,
               (unsigned long long)s->bt[0], (unsigned long long)s->bt[1],
               (unsigned long long)s->bt[2], (unsigned long long)s->bt[3],
               (unsigned long long)s->upc, (unsigned long long)s->ulr,
               (unsigned long long)s->ux0, (unsigned long long)s->ux1);
    }
    return PROC_RETURNED;
}

void gkx5x_log_exit_detail(void *proc_ptr, int rv) {
    proc_t p = (proc_t)proc_ptr;
    const char *name = p ? proc_best_name(p) : "?";
    int pid = p ? proc_pid(p) : 0;
    task_t tk = p ? proc_task(p) : NULL;
    thread_t cur = current_thread();
    uint64_t upc = 0, ulr = 0, ufp = 0, x0 = 0, x1 = 0, x2 = 0, x3 = 0;
    unsigned slide = tk ? tk->task_shared_region_slide : 0;
    uint64_t ubt[8] = {0};
    unsigned nbt = 0;
    if (cur && cur->machine.upcb) {
        upc = (uint64_t)get_saved_state_pc(cur->machine.upcb);
        ulr = (uint64_t)get_saved_state_lr(cur->machine.upcb);
        ufp = (uint64_t)get_saved_state_reg(cur->machine.upcb, 29);
        x0 = (uint64_t)get_saved_state_reg(cur->machine.upcb, 0);
        x1 = (uint64_t)get_saved_state_reg(cur->machine.upcb, 1);
        x2 = (uint64_t)get_saved_state_reg(cur->machine.upcb, 2);
        x3 = (uint64_t)get_saved_state_reg(cur->machine.upcb, 3);
        uint64_t fp = ufp;
        for (unsigned bi = 0; bi < 8 && tk; ++bi) {
            if (fp < 0x100000000ULL || (fp & 7ULL)) break;
            uint64_t next_fp = 0, lr = 0;
            if (!gkx5x_read_user_u64(tk, fp, &next_fp) ||
                !gkx5x_read_user_u64(tk, fp + 8ULL, &lr)) break;
            ubt[nbt++] = lr;
            if (next_fp <= fp || (next_fp - fp) > 0x100000ULL) break;
            fp = next_fp;
        }
    }
    printf("GkX5xExitDetail: %s[%d] rv=0x%x slide=0x%x tid=%llu upc=%llx ulr=%llx ufp=%llx x0=%llx x1=%llx x2=%llx x3=%llx\n",
           name ? name : "?", pid, rv, slide,
           cur ? (unsigned long long)cur->thread_id : 0ULL,
           (unsigned long long)upc, (unsigned long long)ulr, (unsigned long long)ufp,
           (unsigned long long)x0, (unsigned long long)x1,
           (unsigned long long)x2, (unsigned long long)x3);
    if (nbt > 0) {
        printf("GkX5xExitBT:");
        for (unsigned bi = 0; bi < nbt; ++bi) {
            printf(" %llx", (unsigned long long)ubt[bi]);
        }
        printf("\n");
    }
    gkx5x_print_gpu_methods("GkX5xExitGpu");
}

void gkx5x_dump_thread(void *tptr) {
    thread_t t = (thread_t)tptr;
    if (!t) return;
    bool irq = ml_set_interrupts_enabled(false);
    if (!simple_lock_try(&t->sched_lock, &thread_lck_grp)) {
        ml_set_interrupts_enabled(irq);
        printf("GkX5xIOStuckThread: tid=%p sched_lock busy\n", tptr);
        return;
    }
    unsigned st = (unsigned)t->state;
    int pri = t->sched_pri;
    uint64_t wev = (uint64_t)t->wait_event;
    uint64_t cont = (uint64_t)t->continuation;
    uint64_t kpc = t->machine.kpcb ? (uint64_t)get_saved_state_pc(t->machine.kpcb) : 0;
    uint64_t klr = t->machine.kpcb ? (uint64_t)get_saved_state_lr(t->machine.kpcb) : 0;
    uint64_t upc = t->machine.upcb ? (uint64_t)get_saved_state_pc(t->machine.upcb) : 0;
    thread_unlock(t);
    ml_set_interrupts_enabled(irq);
    printf("GkX5xIOStuckThread: tid=%p state=0x%x pri=%d W=%llx C=%llx kpc=%llx klr=%llx upc=%llx\n",
           tptr, st, pri, (unsigned long long)wev, (unsigned long long)cont,
           (unsigned long long)kpc, (unsigned long long)klr, (unsigned long long)upc);
}

void gkx5x_proc_dump(void) {
    static volatile uint32_t dump_busy = 0;
    if (__atomic_exchange_n(&dump_busy, 1, __ATOMIC_ACQUIRE)) return;
    printf("GkX5xProc: === snapshot begin ===\n");
    printf("GkX5xMem: phys=0x%llx+0x%llx avail=[0x%llx..0x%llx]\n",
           (unsigned long long)gPhysBase, (unsigned long long)gPhysSize,
           (unsigned long long)avail_start, (unsigned long long)avail_end);
    printf("GkX5xCores: tmr=[%u,%u,%u,%u,%u,%u,%u,%u] sgi=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
           armcpu_core_timer[0], armcpu_core_timer[1], armcpu_core_timer[2], armcpu_core_timer[3],
           armcpu_core_timer[4], armcpu_core_timer[5], armcpu_core_timer[6], armcpu_core_timer[7],
           armcpu_core_sgi[0], armcpu_core_sgi[1], armcpu_core_sgi[2], armcpu_core_sgi[3],
           armcpu_core_sgi[4], armcpu_core_sgi[5], armcpu_core_sgi[6], armcpu_core_sgi[7]);
    printf("GkX5xIrq: ph=[%u,%u,%u,%u,%u,%u,%u,%u] id=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
           armcpu_core_irq_phase[0], armcpu_core_irq_phase[1], armcpu_core_irq_phase[2], armcpu_core_irq_phase[3],
           armcpu_core_irq_phase[4], armcpu_core_irq_phase[5], armcpu_core_irq_phase[6], armcpu_core_irq_phase[7],
           armcpu_core_irq_id[0], armcpu_core_irq_id[1], armcpu_core_irq_id[2], armcpu_core_irq_id[3],
           armcpu_core_irq_id[4], armcpu_core_irq_id[5], armcpu_core_irq_id[6], armcpu_core_irq_id[7]);
    if (!gkx5x_gicr_va) {
        gkx5x_gicr_va = ml_io_map(0x17a60000ul, 0x100000ul);
    }
    if (gkx5x_gicr_va) {
        printf("GkX5xGicr:");
        for (int c = 0; c < 8; ++c) {
            vm_offset_t rd = gkx5x_gicr_va + (vm_offset_t)c * 0x20000ul;
            vm_offset_t sgi = rd + 0x10000ul;
            uint32_t w = gkx5x_rd32(rd + 0x14ul);
            uint32_t en = gkx5x_rd32(sgi + 0x100ul);
            uint32_t p = gkx5x_rd32(sgi + 0x200ul);
            uint32_t a = gkx5x_rd32(sgi + 0x300ul);
            printf(" %d(%x/%x/%x/%x)", c, w, en, p, a);
        }
        printf("\n");
    }
    printf("GkX5xSmp: step=[%u,%u,%u,%u,%u,%u,%u,%u] fail=[%u,%u,%u,%u,%u,%u,%u,%u] psci=[%d,%d,%d,%d,%d,%d,%d,%d]\n",
           armcpu_smp_step[0], armcpu_smp_step[1], armcpu_smp_step[2], armcpu_smp_step[3],
           armcpu_smp_step[4], armcpu_smp_step[5], armcpu_smp_step[6], armcpu_smp_step[7],
           armcpu_smp_fail[0], armcpu_smp_fail[1], armcpu_smp_fail[2], armcpu_smp_fail[3],
           armcpu_smp_fail[4], armcpu_smp_fail[5], armcpu_smp_fail[6], armcpu_smp_fail[7],
           armcpu_smp_psci_rc[0], armcpu_smp_psci_rc[1], armcpu_smp_psci_rc[2], armcpu_smp_psci_rc[3],
           armcpu_smp_psci_rc[4], armcpu_smp_psci_rc[5], armcpu_smp_psci_rc[6], armcpu_smp_psci_rc[7]);
    printf("GkX5xCpu:");
    for (int c = 0; c < 8; ++c) {
        processor_t pr = processor_array[c];
        if (!pr) {
            printf(" %d:null", c);
        } else {
            thread_t at = pr->active_thread;
            printf(" %d:s%d/%llu", c, (int)pr->state, at ? (unsigned long long)at->thread_id : 0ULL);
        }
    }
    printf("\n");
    for (int c = 0; c < 8; ++c) {
        processor_t pr = processor_array[c];
        if (!pr || !pr->active_thread || pr->state == 0) continue;
        thread_t at = pr->active_thread;
        task_t tk = get_threadtask(at);
        proc_t bp = tk ? (proc_t)get_bsdtask_info(tk) : NULL;
        const char *bn = bp ? proc_best_name(bp) : "kernel";
        uint64_t kpc = at->machine.kpcb ? (uint64_t)get_saved_state_pc(at->machine.kpcb) : 0ULL;
        uint64_t upc = at->machine.upcb ? (uint64_t)get_saved_state_pc(at->machine.upcb) : 0ULL;
        uint64_t kslr = at->kernel_stack ? thread_get_kernel_state(at)->machine.ss.lr : 0ULL;
        int frozen = (gkx5x_have_prev_tmr && armcpu_core_timer[c] == gkx5x_prev_tmr[c] && armcpu_core_timer[c] > 0);
        printf("  GkX5xCpuAct[%d]%s: %s[%d] tid=%llu st=%x pri=%d kpc=%llx kslr=%llx upc=%llx",
               c, frozen ? "*FRZ*" : "", bn ? bn : "?", bp ? proc_pid(bp) : 0, (unsigned long long)at->thread_id,
               (unsigned)at->state, at->sched_pri, (unsigned long long)kpc,
               (unsigned long long)kslr, (unsigned long long)upc);
        if (frozen && upc && tk) {
            uint32_t i0 = gkx5x_read_user_u32(tk, upc - 4ULL);
            uint32_t i1 = gkx5x_read_user_u32(tk, upc);
            uint32_t i2 = gkx5x_read_user_u32(tk, upc + 4ULL);
            uint32_t i3 = gkx5x_read_user_u32(tk, upc + 8ULL);
            printf(" insn=[%08x >%08x< %08x %08x]", i0, i1, i2, i3);
        }
        printf("\n");
    }
    for (int c = 0; c < 8; ++c) gkx5x_prev_tmr[c] = armcpu_core_timer[c];
    gkx5x_have_prev_tmr = 1;
    {
        uint32_t cn = native_legacy_copy_n;
        uint64_t avg_ms = cn ? ((native_legacy_copy_ticks_total / cn) / 19200ULL) : 0ULL;
        uint64_t last_ms = native_legacy_copy_ticks_last / 19200ULL;
        uint64_t max_ms = native_legacy_copy_ticks_max / 19200ULL;
        printf("GkX5xDispStat: to=%llu st=[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u] maxq=%u copy(n=%u avg=%llums last=%llums max=%llums) gpufb(off=%llu comp=%llu fail=%llu fb=%u/0x%x)\n",
               (unsigned long long)native_legacy_swap_timeouts,
               native_legacy_swapstat[0], native_legacy_swapstat[1], native_legacy_swapstat[2], native_legacy_swapstat[3],
               native_legacy_swapstat[4], native_legacy_swapstat[5], native_legacy_swapstat[6], native_legacy_swapstat[7],
               native_legacy_swapstat[8], native_legacy_swapstat[9], native_legacy_swapstat[10], native_legacy_swapstat[11],
               native_legacy_swapstat[15], cn, (unsigned long long)avg_ms,
               (unsigned long long)last_ms, (unsigned long long)max_ms,
               (unsigned long long)native_gop_gpu_offers, (unsigned long long)native_gop_gpu_completions,
               (unsigned long long)native_gop_gpu_failures, native_legacy_gpu_fallbacks, native_legacy_gpu_last_status);
        if (native_gpu_addon_files >= 0 || native_gpu_addon_stage > 0) {
            uint32_t sub = 0, ret = 0;
            bool have_f = native_adreno_fences(&sub, &ret);
            printf("GkX5xGpuAddon: files=%d wr=%d same=%d fail=%d err=%d ext=%d/%d daem=%d/%d fences=%u/%u(%d)\n",
                   native_gpu_addon_files, native_gpu_addon_written, native_gpu_addon_same,
                   native_gpu_addon_failed, native_gpu_addon_error,
                   native_gpu_addon_stage, native_gpu_addon_status,
                   native_gpu_addon2_stage, native_gpu_addon2_status,
                   sub, ret, have_f ? 1 : 0);
        }
    }
    proc_iterate(PROC_ALLPROCLIST | PROC_NOWAITTRANS, gkx5x_proc_inspect, NULL, gkx5x_proc_filter, NULL);
    printf("GkX5xProc: === snapshot end ===\n");
    __atomic_store_n(&dump_busy, 0, __ATOMIC_RELEASE);
}
''')
pr = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json').read_text().strip().rstrip(','))
pcmd, pargs, pj = [], pr['arguments'], 0
proc_obj = OUT / 'GkX5xProcProbe.o'
while pj < len(pargs):
    v = pargs[pj]
    if v == pr['file']:
        pcmd.append(str(proc_c))
    elif v in ('-o', '-MF', '-MT', '-MJ'):
        if v == '-o':
            pcmd += ['-o', str(proc_obj)]
        pj += 1
    elif v == '-Xclang' and pj + 1 < len(pargs) and pargs[pj + 1].startswith('-W'):
        pj += 1
    elif not v.startswith('-W'):
        pcmd.append(v)
    pj += 1
pcmd += ['-Wall', '-Wextra', '-Wno-unused-parameter', '-mgeneral-regs-only', '-I', str(ROOT / '.cache/xnu-work/osfmk')]
run(pcmd, cwd=pr['directory'])

archive = OUT / 'libNativeLegacyDisplay.late.a'
archive.unlink(missing_ok=True)
ar_cmd = ['xcrun', 'ar'] if shutil.which('xcrun') else [shutil.which('llvm-ar') or shutil.which('ar') or 'ar']
run([*ar_cmd, 'rcs', archive, late, pmgr_late, hid_late, OUT / 'original-bindings.o', probe_obj, gpu_probe_obj, proc_obj, gop_late, keyevents_late])

sources = [
    ROOT / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp',
    ROOT / 'drivers/GopFramebuffer/NativeLegacyRequest.h',
    ROOT / 'drivers/GopFramebuffer/NativeGOPPresenter.cpp',
    ROOT / 'drivers/GopFramebuffer/NativeGOPWire.h',
    ROOT / 'drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp',
]
(OUT / 'build-report.json').write_text(json.dumps(dict(
    source_sha256={str(p.relative_to(ROOT)): sha(p) for p in sources},
    generated_abi_sha256=sha(OUT / 'OriginalLegacyFramebufferABI.h'),
    compiled_object_sha256=sha(obj),
    late_object_sha256=sha(late),
    archive_sha256=sha(archive),
    bindings={n: hex(v) for n, v in bindings.items()},
    virtual_entries=358,
    owned_entries=owned,
), indent=2) + '\n')
print(f'gkx5x display: {archive} ({len(bindings)} bindings)')
