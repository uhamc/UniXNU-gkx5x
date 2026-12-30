#!/usr/bin/env bash
# Assemble the Phase 1 UEFI boot tree (and optional FAT32 ESP image) for HUAWEI MateBook E Go (GK-X5X / SC8180XP).
#
# Creates:
#   EFI/BOOT/BOOTAA64.EFI
#   EFI/UniXNU/Drivers/DarwinBoot.efi
#   EFI/UniXNU/Payloads/kernel.macho
#   EFI/UniXNU/Payloads/kernel.macho.adt
#   EFI/UniXNU/BOOTLOG.TXT       (256 KiB pre-allocated magic file for live USB-C xHCI logging)
#   EFI/UniXNU/unixnu.toml
#
# Usage:
#   make-usb-phase1-esp.sh \
#     --bootaa64 PATH/TO/BOOTAA64.EFI \
#     --darwinboot PATH/TO/DarwinBoot.efi \
#     --kernel PATH/TO/kernel.macho \
#     --out-dir PATH/TO/esp-tree \
#     [--trustcache PATH/TO/kernel.macho.trustcache] \
#     [--root-uuid UUID] \
#     [--owned-memory-size 0x17c800000] \
#     [--panic-log-address 0x27C760000] \
#     [--esp-img PATH/TO/esp.fat32.img]
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

BOOTAA64=""
DARWINBOOT=""
KERNEL=""
TRUSTCACHE=""
ROOT_UUID=""
OWNED_MEM="0x17b000000"
PANIC_ADDR="0x27B760000"
OUT_DIR=""
ESP_IMG=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --bootaa64) BOOTAA64="$2"; shift 2 ;;
    --darwinboot) DARWINBOOT="$2"; shift 2 ;;
    --kernel) KERNEL="$2"; shift 2 ;;
    --trustcache) TRUSTCACHE="$2"; shift 2 ;;
    --root-uuid) ROOT_UUID="$2"; shift 2 ;;
    --owned-memory-size) OWNED_MEM="$2"; shift 2 ;;
    --panic-log-address) PANIC_ADDR="$2"; shift 2 ;;
    --out-dir) OUT_DIR="$2"; shift 2 ;;
    --esp-img) ESP_IMG="$2"; shift 2 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

for req in BOOTAA64 DARWINBOOT KERNEL OUT_DIR; do
  if [[ -z "${!req}" ]]; then
    echo "Missing required flag for $req" >&2
    exit 2
  fi
done

rm -rf "${OUT_DIR}"
mkdir -p "${OUT_DIR}/EFI/BOOT" "${OUT_DIR}/EFI/UniXNU/Drivers" "${OUT_DIR}/EFI/UniXNU/Payloads"

cp "${BOOTAA64}" "${OUT_DIR}/EFI/BOOT/BOOTAA64.EFI"
cp "${DARWINBOOT}" "${OUT_DIR}/EFI/UniXNU/Drivers/DarwinBoot.efi"
cp "${KERNEL}" "${OUT_DIR}/EFI/UniXNU/Payloads/kernel.macho"

ADT_ARGS=(
  --dram-size 0x200000000
  --owned-memory-size "${OWNED_MEM}"
  --panic-log-address "${PANIC_ADDR}"
  --cpu-regs 0,0x100,0x200,0x300,0x400,0x500,0x600,0x700
  --ipad-identity
  --psci-method smc
  --output "${OUT_DIR}/EFI/UniXNU/Payloads/kernel.macho.adt"
)

if [[ -n "${TRUSTCACHE}" ]]; then
  cp "${TRUSTCACHE}" "${OUT_DIR}/EFI/UniXNU/Payloads/kernel.macho.trustcache"
  ADT_ARGS+=(--trust-cache)
fi
if [[ -n "${ROOT_UUID}" ]]; then
  ADT_ARGS+=(--root-match-volume-uuid "${ROOT_UUID}")
fi

python3 "${SCRIPT_DIR}/make-gkx5x-adt.py" "${ADT_ARGS[@]}"

# Pre-allocate a 256 KiB BOOTLOG.TXT with the GkX5xBootLog magic header so
# GkX5xXhciBlock can flush live kernel console logs directly to the USB-C drive.
python3 - "${OUT_DIR}/EFI/UniXNU/BOOTLOG.TXT" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
hdr = b"GKX5X_BOOTLOG_1\n"
p.write_bytes(hdr + b" " * (256 * 1024 - len(hdr)))
PY

PHASE1_ARGS="debug=0x14e kt_fixed_zones=120 armcpu-timer-intid=19 sched_preemption_disable_debug_mode=0 interrupt-masked-debug-mode=0 validation_disables=0x11040 cpus=8 pcpu=0xf0 -v smp=1 armcpu-self-ipi=1"
PHASE2_ARGS="${PHASE1_ARGS} offline-apfs-load=1 -apfs_shared_datavolume offline-mobile-graphics-load=1 offline-mobile-graphics-client=1 offline-legacy-register=1 offline-legacy-gop=1 offline-legacy-unit-scale=2 offline-legacy-pm=1 offline-legacy-validate=1 offline-legacy-transfer=1 offline-legacy-cpu-present=1 offline-legacy-phase=4 vsync=60 offline-key-events=1 aks=1 aks-sls=3 no-lc=1 disable-watchdogd=1 staged-apps=1"

cat > "${OUT_DIR}/EFI/UniXNU/unixnu.toml" <<EOF
version = 1

[boot]
timeout = -1
default = "phase1"
connect_all = false

[ui]
title = "UniXNU GK-X5X (MateBook E Go / SC8180XP)"
logo = false
layout = "auto"
theme = "default"

[[driver]]
path = "Drivers/DarwinBoot.efi"
connect = true
enabled = true

[[entry]]
id = "phase1"
title = "GK-X5X Phase 1 First-Boot (Verbose GOP + Memmap + 8-core SMP)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "${PHASE1_ARGS}"

[[entry]]
id = "phase2"
title = "GK-X5X Phase 2 iPadOS 17.7.11 (USB-C APFS + GOP Display)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "${PHASE2_ARGS}"

[[entry]]
id = "reboot"
title = "Restart"
type = "action"
action = "reset"

[[entry]]
id = "shutdown"
title = "Power off"
type = "action"
action = "shutdown"
EOF

if [[ -n "${ESP_IMG}" ]]; then
  rm -f "${ESP_IMG}"
  python3 -c 'import sys; open(sys.argv[1], "wb").truncate(510 * 1024 * 1024)' "${ESP_IMG}"
  if command -v mformat >/dev/null 2>&1; then
    mformat -i "${ESP_IMG}" -F -v UNIXNU ::
  elif command -v mkfs.fat >/dev/null 2>&1; then
    mkfs.fat -F 32 -n UNIXNU "${ESP_IMG}" >/dev/null
  else
    echo "Neither mformat (mtools) nor mkfs.fat found" >&2
    exit 1
  fi
  mcopy -s -i "${ESP_IMG}" "${OUT_DIR}/EFI" ::/
  echo "Created FAT32 ESP image: ${ESP_IMG}"
  mdir -i "${ESP_IMG}" ::/EFI/BOOT ::/EFI/UniXNU ::/EFI/UniXNU/Drivers ::/EFI/UniXNU/Payloads
fi

echo "Phase 1 ESP tree ready at: ${OUT_DIR}"
