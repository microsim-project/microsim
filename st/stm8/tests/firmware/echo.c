/* STM8S103F3 firmware echoing UART1 in upper case, from its receive
 * interrupt, at 115 200 Bd and fMASTER = 16 MHz, with TX on PD5 and RX on
 * PD6. */

#include <stdint.h>

#define CLK_CKDIVR (*(volatile uint8_t *)0x50C6)
#define PD_CR1 (*(volatile uint8_t *)0x5012)
#define UART1_SR (*(volatile uint8_t *)0x5230)
#define UART1_DR (*(volatile uint8_t *)0x5231)
#define UART1_BRR1 (*(volatile uint8_t *)0x5232)
#define UART1_BRR2 (*(volatile uint8_t *)0x5233)
#define UART1_CR2 (*(volatile uint8_t *)0x5235)

#define TXE (1 << 7)
#define RIEN (1 << 5)
#define TEN (1 << 3)
#define REN (1 << 2)

/* UART1's receive interrupt, IRQ 18. */
void uart1_rx(void) __interrupt(18)
{
    /* Reading SR, then DR, clears the error flags too. */
    (void)UART1_SR;
    uint8_t byte = UART1_DR;
    if (byte >= 'a' && byte <= 'z') {
        byte -= 'a' - 'A';
    }
    while (!(UART1_SR & TXE)) {
    }
    UART1_DR = byte;
}

void main(void)
{
    /* HSIDIV = 1, from HSI/8 after reset. */
    CLK_CKDIVR = 0x00;
    /* TX push-pull: without PD_CR1, it would be pseudo-open-drain. */
    PD_CR1 |= 1 << 5;
    /* UART_DIV = 0x008B, 139: 115 108 Bd. BRR2 goes first. */
    UART1_BRR2 = 0x0B;
    UART1_BRR1 = 0x08;
    UART1_CR2 = RIEN | TEN | REN;
    __asm__("rim");
    for (;;) {
        __asm__("wfi");
    }
}
