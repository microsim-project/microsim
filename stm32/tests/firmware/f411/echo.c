// Echo what arrives on USART2 (PA3) back out (PA2) in upper case, at
// 115200 Bd, driven by interrupts. The core sleeps in WFI in between. PA2 and
// PA3 go to the ST-LINK on a NUCLEO-F411RE. With -DFAST, at 100 MHz.
#include "f411.h"

#define BAUD 115200u

// Bytes waiting to be sent. Only the interrupt handler touches it.
static uint8_t queue[64];
static uint8_t head, tail;

void USART2_IRQHandler(void) {
    uint32_t sr = USART2_SR;
    if (sr & USART_SR_RXNE) {
        uint8_t byte = USART2_DR;
        if (byte >= 'a' && byte <= 'z') byte -= 'a' - 'A';
        queue[head++ % sizeof queue] = byte;
        USART2_CR1 |= USART_CR1_TXEIE;
    }
    if ((sr & USART_SR_TXE) && (USART2_CR1 & USART_CR1_TXEIE)) {
        if (tail != head) {
            USART2_DR = queue[tail++ % sizeof queue];
        } else {
            USART2_CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

int main(void) {
    clocks();
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC_APB1ENR |= RCC_APB1ENR_USART2EN;
    // PA2 and PA3: AF7, USART2_TX and USART2_RX.
    GPIOA_AFRL = (GPIOA_AFRL & ~(0xFFu << 8)) | 0x77u << 8;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 4)) | 0xAu << 4;
    USART2_BRR = (PCLK1 + BAUD / 2) / BAUD;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER1 = 1u << (USART2_IRQn - 32);
    for (;;) __asm__ volatile("wfi");
}
