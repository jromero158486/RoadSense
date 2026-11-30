#!/usr/bin/env bash
# Tests committed HEAD in Docker; reports and persistent tickets go to build/ci-reports/.
# Usage: scripts/ci_local.sh [--kitti DIR]
set -euo pipefail
cd "$(dirname "$0")/.."
kitti=""
if [[ $# -gt 0 ]]; then
  if [[ $# -ne 2 || "$1" != --kitti ]]; then
    echo "usage: $0 [--kitti DIR]" >&2
    exit 2
  fi
  kitti=$(realpath "$2")
fi

docker build -q -t roadsense-ci:latest ci >/dev/null
mkdir -p build/ci-reports
mounts=(-v "$PWD:/repo:ro" -v "$PWD/build/ci-reports:/out")
if [[ -n "$kitti" ]]; then mounts+=(-v "$kitti:/data/kitti:ro"); fi

docker run --rm -u "$(id -u):$(id -g)" -e KITTI_RAW_DIR="${kitti:+/data/kitti}" "${mounts[@]}" \
  roadsense-ci:latest bash -euo pipefail -c '
    git clone -q /repo /tmp/src
    cd /tmp/src
    export REPORTS=$(mktemp -d /out/run.XXXXXX)
    export TICKETS=/out/tickets
    export RUN_LABEL="ci_local $(git rev-parse --short HEAD)"
    bash scripts/ci.sh all
  '
