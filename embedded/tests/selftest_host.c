/* Host runner of the portable self-test (the firmware runs the same tests on Cortex-M3). */
#include <stdio.h>

#include "selftest.h"

static void print_line(const char* line) { (void)puts(line); }

int main(void) {
  const uint32_t failed = rs_selftest_run(print_line);
  (void)printf("SELFTEST %u/%u passed\n", (unsigned)(rs_selftest_count() - failed),
               (unsigned)rs_selftest_count());
  return (failed == 0U) ? 0 : 1;
}
