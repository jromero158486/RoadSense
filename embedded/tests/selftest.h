/* Portable C99 self-test of the ECU library: runs on the host (ctest) and on the Cortex-M3
 * firmware under QEMU. Output goes through a caller-supplied line printer. */
#ifndef RS_ECU_SELFTEST_H
#define RS_ECU_SELFTEST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*rs_print_fn)(const char* line);

/* Prints "PASS <name>" / "FAIL <name> line <n>" per test; returns the number of failed tests. */
uint32_t rs_selftest_run(rs_print_fn print);
uint32_t rs_selftest_count(void);

/* Writes v in decimal / as 0x%08X into buf (>= 12 bytes); returns buf. */
char* rs_fmt_u32(char* buf, uint32_t v);
char* rs_fmt_hex32(char* buf, uint32_t v);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_SELFTEST_H */
