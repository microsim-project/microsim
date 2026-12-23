// Echo what arrives on USART2 (PA3) back out (PA2) in upper case, at
// 115 200 Bd, from interrupts, and blink PA5 every 100 ms from SysTick at
// 1 kHz. The core sleeps in WFI in between. PA2 and PA3 are the NUCLEO-F303RE's
// virtual COM port, PA5 its LED. Built for the STM32F303RE at its reset
// clock, the 8 MHz HSI.
//
// Built with -DPLL, it first runs the core at 72 MHz from the PLL, x9 from
// the HSI through PREDIV, with PCLK1 at 36 MHz, its highest, and two flash
// wait states (RM0316 rev 10 sections 4.5.1, 9.2 and 9.4.2).
#include "f303.h"

#define BAUD 115200u

#ifdef PLL
#define HCLK 72000000u
#define PCLK1 36000000u
#else
#define HCLK 8000000u
#define PCLK1 HCLK
#endif

extern uint32_t _stack_top, _bss_start, _bss_end;

static volatile uint32_t ticks;

// Bytes waiting to be sent. Only the interrupt handler touches it.
static uint8_t queue[64];
static uint8_t head, tail;

static void usart2(void) {
    uint32_t isr = USART2_ISR;
    if (isr & USART_ISR_RXNE) {
        uint8_t byte = USART2_RDR;
        if (byte >= 'a' && byte <= 'z') {
            byte -= 'a' - 'A';
        }
        queue[head++ % sizeof queue] = byte;
        USART2_CR1 |= USART_CR1_TXEIE;
    }
    if ((isr & USART_ISR_TXE) && (USART2_CR1 & USART_CR1_TXEIE)) {
        if (tail != head) {
            USART2_TDR = queue[tail++ % sizeof queue];
        } else {
            USART2_CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

static void systick(void) {
    if (++ticks % 100 == 0) {
        GPIOA_ODR ^= 1u << 5;
    }
}

#ifdef PLL
static void clocks_72mhz(void) {
    FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY) | 2u;
    while ((FLASH_ACR & FLASH_ACR_LATENCY) != 2u) {
    }
    RCC_CFGR = RCC_CFGR_PLLMUL9 | RCC_CFGR_PLLSRC_HSI_PREDIV | RCC_CFGR_PPRE1_DIV2;
    RCC_CR |= RCC_CR_PLLON;
    while (!(RCC_CR & RCC_CR_PLLRDY)) {
    }
    RCC_CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC_CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}
#endif

int main(void) {
#ifdef PLL
    clocks_72mhz();
#endif
    RCC_AHBENR |= RCC_AHBENR_IOPAEN;
    RCC_APB1ENR |= RCC_APB1ENR_USART2EN;
    // PA2 and PA3: AF7, USART2_TX and USART2_RX (DocID026415 rev 5 table
    // 14). PA5 an output.
    GPIOA_AFRL = (GPIOA_AFRL & ~(0xFFu << 8)) | 0x77u << 8;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 4 | 3u << 10)) | 0xAu << 4 | 1u << 10;
    // RM0316 section 29.5.4: with oversampling by 16, baud = PCLK / BRR.
    USART2_BRR = (PCLK1 + BAUD / 2) / BAUD;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER(USART2_IRQn / 32) = 1u << (USART2_IRQn % 32);
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_ENABLE | SYST_CSR_TICKINT | SYST_CSR_CLKSOURCE;
    for (;;) {
        __asm__ volatile("wfi");
    }
}

void reset(void) {
    for (uint32_t *p = &_bss_start; p < &_bss_end; p++) {
        *p = 0;
    }
    main();
}

static void halt(void) {
    for (;;) {
    }
}

// The core's exceptions, DDI 0403E section B1.5.2, then the interrupts up
// to USART2's, RM0316 table 82.
__attribute__((section(".vectors"), used)) static void (*const vectors[16 + USART2_IRQn + 1])(
    void) = {
    [0] = (void (*)(void))&_stack_top,
    [1] = reset,
    [2 ... 14] = halt,
    [15] = systick,
    [16 ... 16 + USART2_IRQn - 1] = halt,
    [16 + USART2_IRQn] = usart2,
};
