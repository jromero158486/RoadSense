#!/usr/bin/env bash
# Embedded checks: static checks of the C99 ECU, then for each drive
# `roadsense can` -> generated C logs -> Cortex-M3 firmware under QEMU (clean and faulty log)
# -> rsverify check of firmware.json. Reports go to REPORTS/embedded and REPORTS/rsverify-fw-*.
#
#   scripts/embedded_ci.sh REPORTS [KITTI_EXTRACT_DIR]
# rsverify exit code 1 (blocking check failed) is tolerated here: rs-triage turns it into a ticket.
set -euo pipefail
cd "$(dirname "$0")/.."
REPORTS=$(mkdir -p "$1" && realpath "$1")
ROOT=$PWD
RS="$ROOT/build/release/apps/roadsense"
embedded/check_static.sh "$REPORTS/embedded"

drives=("synthetic=$ROOT/tests/fixtures/synth_tiny/2030_01_01/2030_01_01_drive_0001_extract")
if [[ -n "${2:-}" ]]; then
  drives+=("kitti=$2")
fi
for entry in "${drives[@]}"; do
  name=${entry%%=*}
  dir=${entry#*=}
  out="$REPORTS/embedded/$name"
  mkdir -p "$out"
  "$RS" can "$dir" --json "$out/can.json" --candump "$out/bus.candump" \
    --faulty-candump "$out/bus_faulty.candump" --c-array "$out/log_clean.c" \
    --faulty-c-array "$out/log_faults.c"
  for kind in clean faults; do
    echo "== firmware: $name / $kind log"
    embedded/target/run_firmware.sh "$out/log_$kind.c" "$out/can.json" "$out/fw_$kind" "$kind" \
      | grep -E '^(SELFTEST_|REPLAY_|STACK_)'
    (cd tools/rsverify && uv run rsverify check --metrics "$out/fw_$kind/firmware.json" \
      --spec specs/firmware_cortex_m3.toml --out "$REPORTS/rsverify-fw-$name-$kind") \
      || test $? -eq 1
  done
done
