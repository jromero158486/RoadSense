#!/usr/bin/env bash
# Downloads one KITTI raw drive (sync + extract + calib) from the official S3 mirror into
# ${KITTI_RAW_DIR:-$HOME/data/kitti}, verifies SHA-256 for known files and unzips.
#
# KITTI raw is licensed CC BY-NC-SA 3.0 (non-commercial). Read
# https://www.cvlibs.net/datasets/kitti/ before running; the flag below records that you did.
#
# Usage: scripts/fetch_kitti.sh --accept-cc-by-nc-sa [DRIVE]   (default 2011_09_26_drive_0001)
set -euo pipefail
if [[ "${1:-}" != "--accept-cc-by-nc-sa" ]]; then
  echo "refusing: pass --accept-cc-by-nc-sa after reading the KITTI licence" >&2
  exit 2
fi
drive="${2:-2011_09_26_drive_0001}"
date="${drive%%_drive_*}"
root="${KITTI_RAW_DIR:-$HOME/data/kitti}"
base="https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"
mkdir -p "$root"
cd "$root"

declare -A sha=(
  [2011_09_26_calib.zip]=e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0
  [2011_09_26_drive_0001_sync.zip]=7827a821ddc0a973bdf66de3a005a8825bd37c304aa9750f3c018f80d5b18458
  [2011_09_26_drive_0001_extract.zip]=fe61e5a394d63b583a24e56b0f3382812797dde92a0df2de3c57ba51aefbb16b
)

fetch() {
  local url="$1" name
  name="$(basename "$url")"
  if [[ ! -f "$name" ]]; then
    curl -fL --retry 3 -o "$name.part" "$url"
    mv "$name.part" "$name"
  fi
  if [[ -n "${sha[$name]:-}" ]]; then
    echo "${sha[$name]}  $name" | sha256sum -c -
  else
    echo "note: no pinned SHA-256 for $name" >&2
  fi
  unzip -q -n "$name"
}

fetch "$base/${date}_calib.zip"
fetch "$base/${drive}/${drive}_sync.zip"
fetch "$base/${drive}/${drive}_extract.zip"
echo "KITTI drive ready under $root/$date (set KITTI_RAW_DIR=$root)"
