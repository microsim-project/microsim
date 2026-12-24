// Echo what arrives on USART1 (PA10) back out (PA9) in upper case, at
// 115200 Bd, driven by interrupts. The core sleeps in WFI in between. With
// -DFAST, at 160 MHz.
#include "u545.h"

#define BAUD 115200u

// Bytes waiting to be sent. Only the interrupt handler touches it.
static uint8_t queue[64];
static uint8_t head, tail;

void USART1_IRQHandler(void) {
    uint32_t isr = USART1_ISR;
    if (isr & USART_ISR_RXNE) {
        uint8_t byte = USART1_RDR;
        if (byte >= 'a' && byte <= 'z') byte -= 'a' - 'A';
        queue[head++ % sizeof queue] = byte;
        USART1_CR1 |= USART_CR1_TXEIE;
    }
    if ((isr & USART_ISR_TXE) && (USART1_CR1 & USART_CR1_TXEIE)) {
        if (tail != head) {
            USART1_TDR = queue[tail++ % sizeof queue];
        } else {
            USART1_CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

int main(void) {
    clocks();
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN;
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
    // PA9 and PA10: AF7, USART1_TX and USART1_RX.
    GPIOA_AFRH = (GPIOA_AFRH & ~(0xFFu << 4)) | 0x77u << 4;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 18)) | 0xAu << 18;
    USART1_BRR = (PCLK2 + BAUD / 2) / BAUD;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER1 = 1u << (USART1_IRQn - 32);
    for (;;) __asm__ volatile("wfi");
}
