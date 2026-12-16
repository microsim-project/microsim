/* STM8S firmware echoing a UART in upper case, from its receive interrupt,
 * at 115 200 Bd and fMASTER = 16 MHz, with TX on PD5 and RX on PD6. By
 * default the UART is the STM8S103F3's UART1. UART and UART_RX_IRQ choose
 * another, such as UART2 on the STM8S105 or UART3 on the STM8S207, both at
 * 0x5240 with their receive interrupt IRQ 21. */

#include <stdint.h>

#define CLK_CKDIVR (*(volatile uint8_t *)0x50C6)
#define PD_CR1 (*(volatile uint8_t *)0x5012)

#ifndef UART
#define UART 0x5230
#define UART_RX_IRQ 18
#endif

#define UART_SR (*(volatile uint8_t *)(UART + 0))
#define UART_DR (*(volatile uint8_t *)(UART + 1))
#define UART_BRR1 (*(volatile uint8_t *)(UART + 2))
#define UART_BRR2 (*(volatile uint8_t *)(UART + 3))
#define UART_CR2 (*(volatile uint8_t *)(UART + 5))

#define TXE (1 << 7)
#define RIEN (1 << 5)
#define TEN (1 << 3)
#define REN (1 << 2)

/* The UART's receive interrupt. */
void uart_rx(void) __interrupt(UART_RX_IRQ)
{
    /* Reading SR, then DR, clears the error flags too. */
    (void)UART_SR;
    uint8_t byte = UART_DR;
    if (byte >= 'a' && byte <= 'z') {
        byte -= 'a' - 'A';
    }
    while (!(UART_SR & TXE)) {
    }
    UART_DR = byte;
}

void main(void)
{
    /* HSIDIV = 1, from HSI/8 after reset. */
    CLK_CKDIVR = 0x00;
    /* TX push-pull: without PD_CR1, it would be pseudo-open-drain. */
    PD_CR1 |= 1 << 5;
    /* UART_DIV = 0x008B, 139: 115 108 Bd. BRR2 goes first. */
    UART_BRR2 = 0x0B;
    UART_BRR1 = 0x08;
    UART_CR2 = RIEN | TEN | REN;
    __asm__("rim");
    for (;;) {
        __asm__("wfi");
    }
}
