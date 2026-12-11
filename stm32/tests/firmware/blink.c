// Blink PA5 every 100 ms from SysTick at 1 kHz, sleeping in WFI.
// With -DREFERENCE, SysTick counts the HCLK / 8 reference clock.
#include "c031.h"

static volatile uint32_t ticks;

void SysTick_Handler(void) {
    if (++ticks % 100 == 0) GPIOA_ODR ^= 1u << 5;
}

int main(void) {
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | (1u << 10); // PA5 output

#ifdef REFERENCE
    SYST_RVR = HCLK / 8 / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT;
#else
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
#endif
    for (;;) __asm volatile("wfi");
}
