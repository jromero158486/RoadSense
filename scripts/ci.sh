#!/usr/bin/env bash
# Shared stages for Jenkins, GitHub Actions and ci_local.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
stage=${1:-all}
PRESET=${PRESET:-release}
case "$PRESET" in release|asan) ;; *) echo "unknown preset: $PRESET" >&2; exit 2 ;; esac

if [[ "$stage" == all && -z "${REPORTS:-}" ]]; then
  mkdir -p build/reports
  REPORTS=$(mktemp -d "$ROOT/build/reports/run.XXXXXX")
fi
REPORTS=$(realpath -m "${REPORTS:-$ROOT/build/reports}")
TICKETS=$(realpath -m "${TICKETS:-$(dirname "$REPORTS")/tickets}")
export PRESET REPORTS TICKETS
mkdir -p "$REPORTS"

case "$stage" in
  build)
    cmake --preset "$PRESET"
    cmake --build --preset "$PRESET" --parallel "${BUILD_JOBS:-2}"
    ;;
  test)
    ctest --preset "$PRESET" --output-junit "$REPORTS/ctest.xml"
    ;;
  lint)
    scripts/lint.sh
    scripts/check_no_kitti_data.sh
    ;;
  tools)
    status=0
    (cd tools/rsverify && uv sync && uv run pytest --junitxml="$REPORTS/pytest.xml" \
      && uv run ruff check . && uv run ruff format --check . && uv run mypy) || status=1
    (cd tools/rs-triage && mvn -B -s .mvn/settings.xml clean verify) || status=1
    exit "$status"
    ;;
  verify)
    cd tools/rsverify
    status=0
    uv run rsverify run --roadsense "../../build/$PRESET/apps/roadsense" --stride 1 \
      --drive ../../tests/fixtures/synth_tiny/2030_01_01/2030_01_01_drive_0001_extract \
      --spec specs/synthetic_tiny.toml --out "$REPORTS/rsverify-synthetic" || status=1
    if [[ -n "${KITTI_RAW_DIR:-}" ]]; then
      uv run rsverify run --roadsense "../../build/$PRESET/apps/roadsense" \
        --drive "$KITTI_RAW_DIR/2011_09_26/2011_09_26_drive_0001_extract" \
        --spec specs/kitti_2011_09_26_drive_0001.toml --out "$REPORTS/rsverify-kitti" || status=1
    fi
    exit "$status"
    ;;
  embedded)
    args=("$REPORTS")
    if [[ -n "${KITTI_RAW_DIR:-}" ]]; then
      args+=("$KITTI_RAW_DIR/2011_09_26/2011_09_26_drive_0001_extract")
    fi
    scripts/embedded_ci.sh "${args[@]}"
    ;;
  triage)
    # Do not resolve tickets from a partial run.
    required=(ctest.xml rsverify-synthetic/rsverify.junit.xml
      rsverify-fw-synthetic-clean/rsverify.junit.xml rsverify-fw-synthetic-faults/rsverify.junit.xml)
    if [[ -n "${KITTI_RAW_DIR:-}" ]]; then
      required+=(rsverify-kitti/rsverify.junit.xml rsverify-fw-kitti-clean/rsverify.junit.xml
        rsverify-fw-kitti-faults/rsverify.junit.xml)
    fi
    for report in "${required[@]}"; do
      if [[ ! -f "$REPORTS/$report" ]]; then
        echo "missing report: $REPORTS/$report" >&2
        exit 2
      fi
    done
    shopt -s nullglob
    args=(--junit "$REPORTS/ctest.xml")
    for report in "$REPORTS"/rsverify-*/rsverify.junit.xml; do
      args+=(--junit "$report")
    done
    java -jar tools/rs-triage/target/rs-triage-0.1.0.jar "${args[@]}" \
      --tickets "$TICKETS" --run "${RUN_LABEL:-local run}" \
      --summary "$REPORTS/triage.md" --fail-on-open
    ;;
  all)
    # Run each stage in its own shell so its errexit rules stay active. Preserve failures
    # while continuing to generate the remaining reports and run triage.
    stages=(build test)
    if [[ "$PRESET" == release ]]; then
      stages+=(lint tools verify embedded triage)
    fi
    status=0
    for next in "${stages[@]}"; do
      echo "== $next"
      bash "$ROOT/scripts/ci.sh" "$next" || status=1
    done
    echo "Reports: $REPORTS"
    exit "$status"
    ;;
  *) echo "usage: $0 [all|build|test|lint|tools|verify|embedded|triage]" >&2; exit 2 ;;
esac
