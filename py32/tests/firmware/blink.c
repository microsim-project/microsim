// Blink PA5 every 100 ms from SysTick, sleeping in WFI.
//
// HCLK is 8 MHz, as after reset. With -DPLL it is 48 MHz: the HSI at 24 MHz,
// doubled by the PLL.
#include "py32f030.h"

#ifdef PLL
#define HCLK 48000000u
#else
#define HCLK 8000000u
#endif

void SysTick_Handler(void) {
    GPIOA_ODR ^= 1u << 5;
}

int main(void) {
#ifdef PLL
    RCC_ICSCR = (RCC_ICSCR & ~RCC_ICSCR_HSI) | (FACTORY_HSI_24MHZ & RCC_ICSCR_HSI);
    RCC_CR |= RCC_CR_PLLON;
    while (!(RCC_CR & RCC_CR_PLLRDY)) {}
    FLASH_ACR |= FLASH_ACR_LATENCY;
    RCC_CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC_CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
#endif
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | (1u << 10); // PA5 output

    SYST_RVR = HCLK / 10 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
    for (;;) __asm volatile("wfi");
}
