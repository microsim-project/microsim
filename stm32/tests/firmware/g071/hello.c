// Say hello on USART2's PA2 at 115 200 Bd, then blink PA5 every 100 ms
// from SysTick at 1 kHz, sleeping in WFI. Built for the STM32G071 at its
// reset clock.
#include "g071.h"

extern uint32_t _stack_top, _bss_start, _bss_end;

static volatile uint32_t ticks;

static void put(char c) {
    while (!(USART2_ISR & USART_ISR_TXE)) {}
    USART2_TDR = (uint8_t)c;
}

int main(void) {
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC_APBENR1 |= RCC_APBENR1_USART2EN;
    // PA2 in alternate function 1, USART2_TX (DS12232 table 13).
    GPIOA_AFRL = (GPIOA_AFRL & ~(15u << 8)) | (1u << 8);
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 4)) | (2u << 4);
    // RM0444 section 33.5.7: with oversampling by 16, baud = PCLK / BRR.
    USART2_BRR = (HCLK + 115200 / 2) / 115200;
    USART2_CR1 = USART_CR1_TE | USART_CR1_UE;
    for (const char *s = "Hello from the G071\r\n"; *s; s++) put(*s);
    while (!(USART2_ISR & USART_ISR_TC)) {}

    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | (1u << 10); // PA5 output
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
    for (;;) __asm volatile("wfi");
}

void SysTick_Handler(void) {
    if (++ticks % 100 == 0) GPIOA_ODR ^= 1u << 5;
}

void reset(void) {
    for (uint32_t *p = &_bss_start; p < &_bss_end; p++) *p = 0;
    main();
}

static void halt(void) {
    for (;;) {}
}

// The core's exceptions, DDI0419 E section B1.5.2. SysTick is the last
// used: the firmware enables no interrupt.
__attribute__((section(".vectors"), used)) static void (*const vectors[16])(void) = {
    (void (*)(void))&_stack_top, reset, halt, halt, 0, 0, 0, 0, 0, 0, 0, halt, 0, 0, halt,
    SysTick_Handler,
};
