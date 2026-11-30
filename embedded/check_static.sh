#!/usr/bin/env bash
# Static checks of the C99 ECU code: cppcheck (warning/style/portability, must be clean) and the
# cppcheck MISRA C:2012 addon. MISRA findings must be limited to the documented deviations in
# embedded/MISRA.md; this is a MISRA-oriented review, not a formal compliance claim.
#
#   embedded/check_static.sh [REPORT_DIR]
set -euo pipefail
EMB=$(cd "$(dirname "$0")" && pwd)
OUT=${1:-}
ALLOWED="2.5 8.7"
SRC=("$EMB/src" "$EMB/tests/selftest.c" "$EMB/target/startup.c" "$EMB/target/semihost.c"
     "$EMB/target/main.c")
INC=(-I "$EMB/include" -I "$EMB/src" -I "$EMB/tests")

echo "== cppcheck $(cppcheck --version | cut -d' ' -f2)"
cppcheck --std=c99 --enable=warning,style,performance,portability --inline-suppr \
  --error-exitcode=1 -q "${INC[@]}" "${SRC[@]}"
echo "cppcheck: clean"

echo "== cppcheck MISRA C:2012 addon (ECU library)"
log=$(cppcheck --std=c99 --addon=misra --inline-suppr -q "${INC[@]}" "$EMB/src" 2>&1 || true)
[[ -n "$OUT" ]] && mkdir -p "$OUT" && printf '%s\n' "$log" > "$OUT/misra.txt"
rules=$(grep -oE 'misra-c2012-[0-9]+\.[0-9]+' <<<"$log" | sed 's/misra-c2012-//' | sort -V | uniq -c || true)
printf '%s\n' "${rules:-  (no findings)}"
bad=0
while read -r count rule; do
  [[ -z "${rule:-}" ]] && continue
  if [[ " $ALLOWED " != *" $rule "* ]]; then
    echo "undocumented MISRA deviation: rule $rule ($count findings)" >&2
    bad=1
  fi
done <<<"$rules"
exit "$bad"
