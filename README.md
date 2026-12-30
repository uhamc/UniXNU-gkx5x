# UniXNU-gkx5x

HUAWEI MateBook E Go (`gkx5x` / `GK-X5X`, Qualcomm Snapdragon 8cx Gen 2 / `SC8180XP`) UniXNU device repository.

> **Status**: Phase 1 bring-up scaffold (derived from `hacksynth/UniXNU-planck` for HUAWEI MateBook E 2019 / `SDM850`).  
> **Target OS**: iPadOS 17.7.11 (`21H461`, `iPad7,1`, native non-PAC `arm64`).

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

Before enabling full memory ownership or panic log reservation, measure the actual UEFI memory map on hardware via `DarwinBoot` and adjust `--owned-memory-size` and `--panic-log-address`:

```sh
python3 scripts/make-gkx5x-adt.py \
  --dram-size 0x200000000 \
  --owned-memory-size 0x17c800000 \
  --cpu-regs 0,0x100,0x200,0x300,0x400,0x500,0x600,0x700 \
  --ipad-identity --psci-method smc \
  --output out/kernel.macho.adt
```

## Proprietary Files

Do **not** commit Apple IPSWs, kernelcaches, or Qualcomm vendor firmware (`qcdxkmsuc8180.mbn`, `a640_gmu.bin`, `a630_sqe.fw`). See `proprietary-files.txt`.

## License

BSD-2-Clause-Patent (aligned with [UniXNU](https://github.com/UniXNU/UniXNU)).
