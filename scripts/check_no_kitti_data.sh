#!/usr/bin/env bash
# Reject tracked KITTI recordings and oversized files. The README preview may be up to 2 MiB.
set -euo pipefail
cd "$(dirname "$0")/.."
status=0
if git ls-files | grep -E '(^|/)(2011_(09_26|09_28|09_29|09_30|10_03))' ; then
  echo "error: KITTI drive/date paths are tracked" >&2
  status=1
fi
while IFS= read -r f; do
  size=$(stat -c %s "$f")
  limit=1048576
  if [[ "$f" == docs/player.png ]]; then limit=2097152; fi
  if (( size > limit )); then
    echo "error: $f is ${size} bytes (limit: ${limit} bytes)" >&2
    status=1
  fi
done < <(git ls-files)
total=$(git ls-files -z tests/fixtures | xargs -0 -r stat -c %s | awk '{s+=$1} END {print s+0}')
if (( total > 2097152 )); then
  echo "error: tests/fixtures is ${total} bytes (> 2 MiB)" >&2
  status=1
fi
[[ $status -eq 0 ]] && echo "no KITTI data tracked (fixtures: ${total} bytes)"
exit $status
