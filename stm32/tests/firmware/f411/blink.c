// Blink PA5, the LED of the NUCLEO-F411RE, every 100 ms from SysTick at 1 kHz,
// sleeping in WFI. With -DFAST, at 100 MHz.
#include "f411.h"

static volatile uint32_t ticks;

void SysTick_Handler(void) {
    if (++ticks % 100 == 0) GPIOA_ODR ^= 1u << 5;
}

int main(void) {
    clocks();
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | 1u << 10; // PA5 output
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
    for (;;) __asm__ volatile("wfi");
}
