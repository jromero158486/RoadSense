/* Bare-metal start-up for Cortex-M3: vector table, .data/.bss init, stack painting. */
#include <stdint.h>

/* Linker-script symbols (lm3s6965.ld), declared as arrays so they can be indexed. */
extern uint32_t _sidata[];
extern uint32_t _sdata[];
extern uint32_t _edata[];
extern uint32_t _sbss[];
extern uint32_t _ebss[];
extern uint32_t _sstack[];
extern uint32_t _estack[];

#define RS_STACK_PAINT 0xC0FFEE00U
#define RS_STACK_MARGIN_BYTES 64U

int main(void);
void rs_reset_handler(void);
void rs_fault_handler(void);
uint32_t rs_stack_high_water(void);
uint32_t rs_stack_size(void);
void rs_semihost_exit(uint32_t code);

typedef void (*rs_vector_t)(void);

__attribute__((section(".vectors"), used)) static const rs_vector_t k_vectors[16] = {
    (rs_vector_t)(uintptr_t)_estack, /* initial stack pointer */
    rs_reset_handler,
    rs_fault_handler, /* NMI */
    rs_fault_handler, /* HardFault */
    rs_fault_handler, /* MemManage */
    rs_fault_handler, /* BusFault */
    rs_fault_handler, /* UsageFault */
    0,
    0,
    0,
    0,
    rs_fault_handler, /* SVCall */
    rs_fault_handler, /* DebugMon */
    0,
    rs_fault_handler, /* PendSV */
    rs_fault_handler, /* SysTick */
};

static uint32_t words_between(uintptr_t lo, uintptr_t hi) {
  return (uint32_t)((hi - lo) / sizeof(uint32_t));
}

void rs_reset_handler(void) {
  const uint32_t n_data = words_between((uintptr_t)_sdata, (uintptr_t)_edata);
  const uint32_t n_bss = words_between((uintptr_t)_sbss, (uintptr_t)_ebss);
  for (uint32_t i = 0U; i < n_data; ++i) {
    _sdata[i] = _sidata[i];
  }
  for (uint32_t i = 0U; i < n_bss; ++i) {
    _sbss[i] = 0U;
  }
  /* paint the unused stack below this frame for the high-water measurement */
  {
    uintptr_t sp;
    __asm__ volatile("mov %0, sp" : "=r"(sp));
    const uint32_t n_paint = words_between((uintptr_t)_sstack, sp - RS_STACK_MARGIN_BYTES);
    for (uint32_t i = 0U; i < n_paint; ++i) {
      _sstack[i] = RS_STACK_PAINT;
    }
  }
  rs_semihost_exit((uint32_t)main());
}

void rs_fault_handler(void) { rs_semihost_exit(3U); }

uint32_t rs_stack_size(void) {
  return words_between((uintptr_t)_sstack, (uintptr_t)_estack) * (uint32_t)sizeof(uint32_t);
}

uint32_t rs_stack_high_water(void) {
  const uint32_t n = words_between((uintptr_t)_sstack, (uintptr_t)_estack);
  uint32_t untouched = 0U;
  while ((untouched < n) && (_sstack[untouched] == RS_STACK_PAINT)) {
    ++untouched;
  }
  return (n - untouched) * (uint32_t)sizeof(uint32_t);
}
