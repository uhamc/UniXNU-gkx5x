# UniXNU-gkx5x

HUAWEI MateBook E Go (`gkx5x` / `GK-X5X`, Qualcomm Snapdragon 8cx Gen 2 / `SC8180XP`) UniXNU device repository.

> **Status**: **Phase 3 Adreno 685 Kernel GPU Driver Verified on Real Hardware (Stages 1–12 PASS)** — GMU CM3 (`0xbabeface`), Modern HFI, 514 MHz GX, GPU SMMU `SMR[0]=0x8c010000`, `a630_sqe.fw` CP `0xA685C0DE`, ZAP `qcdxkmsuc8180.mbn` PAS 13 non-secure mode, GPU IRQ `INTID 332`, 2-way HW IO-Coherence, `AGXDeviceUserClient` IB self-test PASS, and `AGXAccelerator` (`IOAcceleratorES`) registered! Userspace Mesa Turnip + Metal (`gpu-addon`) bring-up in progress.  
> **Target OS**: iPadOS 17.7.11 (`21H461`, `iPad7,1`, native non-PAC `arm64`).

## Bring-Up Milestones

| Phase | Milestone | Status | Notes |
| :--- | :--- | :--- | :--- |
| **Phase 1** | UEFI Memmap, Live MDP `VIG0` GOP (`0x80600000`), 8-Core PSCI SMP, GICv3, Timer `INTID 19`, USB-C xHCI Block Driver | ✅ Verified on HW | `owned=0x17b000000`, `panic=0x27b760000`, 8/8 cores online, `0.83 ms`/4K USB read (`25.6 MB/s`) |
| **Phase 2** | Full iPadOS 17.7.11 (`21H461`) `OS` + `SystemOS` + `Data` APFS Mount, `NativeLegacyDisplay`, `SpringBoard` Live Desktop | ✅ Verified on HW | Booted directly to iPadOS Home Screen from external USB-C drive (internal Windows NVMe untouched) |
| **Phase 2.5** | Landscape Rotation (`fb-rotate=1`, `2560×1600`) & Real USB HID Keyboard / Mouse / HUAWEI `12D1:10B8` Touchpad | ✅ Verified on HW | 64-bit tiled rotation + `GkX5xUsbHid` (`IOHIDDevice`, `IOMatchDefer` bypass) + `12D1:10B8` keyboard & touchpad pointer working |
| **Phase 3** | Qualcomm Adreno 685 (`0x02c00000`) GPU + GMU + SMMU + Metal / Turnip Hardware Acceleration | 🚧 Kernel ✅ / Userspace 🚧 | **Stages 1–12 100% verified on HW** (`v0.5-adreno685-kernel-ready`): GMU CM3 + Modern HFI + 514 MHz GX + SMMU `0x8c010000` + SQE `0xA685C0DE` + ZAP PAS 13 + IRQ 332 + HW IO-Coherent + IB selftest PASS + `AGXAccelerator` registered; building Turnip/Metal `gpu-addon` |
| **Phase 4** | Internal PCIe NVMe SSD (SM2262), Wi-Fi (`QCA639x`), Audio, Battery/EC & Himax SPI Touch | 📋 Planned | Keep USB-C boot until PCIe/NVMe & dual-boot are fully validated |

## Hardware Summary (Measured on Device)

- **Device**: HUAWEI MateBook E Go (`GK-X5X`, BaseBoard `GK-X5X-PCB`, SKU `C233`, BIOS `2.17`)
- **SoC**: Qualcomm Snapdragon 8cx Gen 2 (`SC8180XP`, 4× Cortex-A55 + 4× Cortex-A76, ARMv8.2-A, no hardware PAC)
- **UEFI**: Native Qualcomm EDK2 (`QCOMEDK2`)
- **GICv3**: `GICD 0x17a00000 (0x10000)`, `GICR 0x17a60000 (0x100000)`, stride `0x20000` (verified via MADT)
- **Timer**: `19.2 MHz` XO counter, Virtual Timer PPI 3 (`armcpu-timer-intid=19`, verified via GTDT: SecEL1=17, NonSecEL1=18, Virt=19, EL2=16)
- **PSCI**: `smc` (verified via FADT `ARM_BOOT_ARCH=0x0001`)
- **DRAM**: 8 GiB (`base=0x80000000`, `size=0x200000000`)
- **USB-C xHCI**: `URS0/USB0 = 0x0a600000`, `URS1/USB1 = 0x0a800000`, `USB2 = 0x0a400000` (verified via DSDT)
- **Internal Storage**: Silicon Motion SM2262 PCIe NVMe (`126F:1001`, MCFG seg0 `0x60000000`, seg2 `0x70000000`)
- **Display**: CSOT `CSO0312` panel (`1600×2560 @ 60Hz` native portrait, BGRT `rotation=270deg`)
- **Keyboard/Touchpad**: HUAWEI Magnetic Keyboard (`USB VID_12D1 PID_10B8`, standard USB HID)
- **SMMU (IOMMU)**: ARM MMU-500 SMMUv2 (`IORT model=3`): APPS `0x15000000`, GPU `0x02ca0000`
- **GPU**: Qualcomm Adreno 685 (`GPU=0x02c00000`, `GMU=0x02c6a000`, `GPUCC=0x02c90000`, `SMMU=0x02ca0000`, `SPI 300`, ZAP firmware `qcdxkmsuc8180.mbn`)
- **Debug UART (DBG2)**: Qualcomm GENI UART at `0x00a90000`

## Build (From a UniXNU Checkout)

```sh
./unixnu defconfig gkx5x_defconfig -D ../UniXNU-gkx5x
./unixnu fetch -D ../UniXNU-gkx5x
./unixnu ipsw fetch KernelCache -D ../UniXNU-gkx5x
./unixnu build kernel -D ../UniXNU-gkx5x
```

## Generate First-Boot ADT

Measured GK-X5X UEFI memory map values (`owned=0x17b000000`, `panic=0x27b760000`, live MDP `VIG0` framebuffer `0x80600000` `1600×2560` stride `6400`):

```sh
python3 scripts/make-gkx5x-adt.py \
  --dram-size 0x200000000 \
  --owned-memory-size 0x17b000000 \
  --panic-log-address 0x27b760000 \
  --cpu-regs 0,0x100,0x200,0x300,0x400,0x500,0x600,0x700 \
  --ipad-identity --psci-method smc \
  --output out/kernel.macho.adt
```

## Proprietary Files

Do **not** commit Apple IPSWs, kernelcaches, or Qualcomm vendor firmware (`qcdxkmsuc8180.mbn`, `a640_gmu.bin`, `a630_sqe.fw`). See `proprietary-files.txt`.

## License

BSD-2-Clause-Patent (aligned with [UniXNU](https://github.com/UniXNU/UniXNU)).
