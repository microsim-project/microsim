// Echo what arrives on USART2 (PA3) back out (PA2) in upper case, at
// 115200 Bd, driven by interrupts. The core sleeps in WFI in between.
//
// Built with -DFAST, it first switches HCLK to 48 MHz and PCLK to 24 MHz,
// following RM0490 rev 6 section 4.3.2: one flash wait state first. With
// -DNO_WAIT_STATE as well, it skips the wait state, which RM0490 rev 6 table 14
// does not allow.
#include "c031.h"

#define BAUD 115200u

#ifdef FAST
#define PCLK 24000000u
#else
#define PCLK HCLK
#endif

// Bytes waiting to be sent. Only the interrupt handler touches it.
static uint8_t queue[64];
static uint8_t head, tail;

void USART2_IRQHandler(void) {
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

#ifdef FAST
static void clocks_48mhz(void) {
#ifndef NO_WAIT_STATE
    FLASH_ACR = (FLASH_ACR & ~FLASH_ACR_LATENCY) | 1u;
    while ((FLASH_ACR & FLASH_ACR_LATENCY) != 1u) {
    }
#endif
    // HSIDIV = 1: SYSCLK = HCLK = 48 MHz. APB prescaler 2: PCLK = 24 MHz.
    RCC_CR &= ~RCC_CR_HSIDIV;
    RCC_CFGR = (RCC_CFGR & ~RCC_CFGR_PPRE) | RCC_CFGR_PPRE_DIV2;
}
#endif

int main(void) {
#ifdef FAST
    clocks_48mhz();
#endif
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC_APBENR1 |= RCC_APBENR1_USART2EN;
    // PA2 and PA3: AF1, USART2_TX and USART2_RX.
    GPIOA_AFRL = (GPIOA_AFRL & ~(0xFFu << 8)) | 0x11u << 8;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 4)) | 0xAu << 4;
    USART2_BRR = (PCLK + BAUD / 2) / BAUD;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER = 1u << USART2_IRQn;
    for (;;) {
        __asm__ volatile("wfi");
    }
}
