// What both programs start with.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

// How far the secure alias of a peripheral is above it: RM0456 rev 7 table 6.
#define SECURE 0x10000000u

#define CPACR REG(0xE000ED88)
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)

// RM0456 rev 7 table 186.
#define GTZC_IRQn 8
#define TIM2_IRQn 45
#define USART1_IRQn 61

int main(void);

extern uint32_t _stack_top, _data_start, _data_end, _data_load, _bss_start, _bss_end;

__attribute__((noreturn)) void reset(void) {
    // The FPU, for the code of this state.
    CPACR |= 0xFu << 20;
    __asm__ volatile("dsb\nisb");
    const uint32_t *load = &_data_load;
    for (uint32_t *word = &_data_start; word < &_data_end; word++) *word = *load++;
    for (uint32_t *word = &_bss_start; word < &_bss_end; word++) *word = 0;
    main();
    for (;;) {
    }
}
