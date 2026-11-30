/* ARM semihosting (BKPT 0xAB): console output and exit code through the debugger / QEMU. */
#include <stdint.h>

void rs_semihost_write0(const char* s);
void rs_semihost_exit(uint32_t code);

#define RS_SYS_WRITE0 0x04U
#define RS_SYS_EXIT 0x18U
#define RS_ADP_STOPPED_APPLICATION_EXIT 0x20026U

static uint32_t semihost(uint32_t op, const void* arg) {
  register uint32_t r0 __asm__("r0") = op;
  register const void* r1 __asm__("r1") = arg;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}

void rs_semihost_write0(const char* s) { (void)semihost(RS_SYS_WRITE0, s); }

void rs_semihost_exit(uint32_t code) {
  /* 32-bit semihosting SYS_EXIT takes the reason only; QEMU maps ApplicationExit to status 0,
   * anything else to 1. */
  const uint32_t reason = (code == 0U) ? RS_ADP_STOPPED_APPLICATION_EXIT : 0x20023U;
  (void)semihost(RS_SYS_EXIT, (const void*)(uintptr_t)reason);
  for (;;) {
  }
}
