# ECU code checks

`embedded/check_static.sh` runs cppcheck and its MISRA addon on the C99 ECU code.
These checks help find mistakes. They do not certify the code for MISRA or ISO 26262.

## Checks used

| Rule | Check |
| --- | --- |
| No dynamic memory (Dir 4.12, Rule 21.3) | `#pragma GCC poison malloc calloc realloc free` in `rs_ecu_config.h`; `run_firmware.sh` fails if the image links `malloc`/`free`/`_sbrk` |
| No floating point | `#pragma GCC poison float double`; firmware built with `-mfloat-abi=soft` must contain no soft-float helpers (`__aeabi_f*`, `__aeabi_d*`) |
| Bounded stack frames | `-fstack-usage` reports must mark each ECU function's stack frame as `static`. This check alone does not rule out recursion. |
| Fixed-width types (Dir 4.6) | only `<stdint.h>` / `<stdbool.h>` types in the API |
| Single exit point (Rule 15.5) | every function returns through one `return` |
| Explicit casts at essential-type changes (Rules 10.x) | composite expressions are assigned to a typed temporary before casting |
| No VLAs (Rule 18.8) | `-Wvla -Werror` |

## Allowed deviations

| Rule | Findings | Reason |
| --- | --- | --- |
| 2.5 (unused macro) | public header macros (message IDs, counter masks, limits) | The simulator and tests use these macros, but the addon only checks `embedded/src`. |
| 8.7 (external linkage used in one TU) | public API functions (`rs_can_*`, `rs_e2e_*`, ...) | The firmware, self-test and host code call these functions from outside the ECU library. |

`check_static.sh` fails if the addon reports a rule outside this list.
