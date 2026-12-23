/* MSP430G2553 firmware that stops the watchdog, runs the DCO at its
 * calibrated 1 MHz, or 16 MHz with FAST, prints "Hello\r\n" on USCI_A0 at
 * 9600 Bd from SMCLK, and then toggles P1.0 every 50 ms. */

#include <stdint.h>

#define REG8(addr) (*(volatile uint8_t *)(addr))
#define REG16(addr) (*(volatile uint16_t *)(addr))

/* SLAS735J tables 14 and 15. */
#define IFG2 REG8(0x0003)
#define P1OUT REG8(0x0021)
#define P1DIR REG8(0x0022)
#define P1SEL REG8(0x0026)
#define P1SEL2 REG8(0x0041)
#define DCOCTL REG8(0x0056)
#define BCSCTL1 REG8(0x0057)
#define UCA0CTL1 REG8(0x0061)
#define UCA0BR0 REG8(0x0062)
#define UCA0BR1 REG8(0x0063)
#define UCA0MCTL REG8(0x0064)
#define UCA0TXBUF REG8(0x0067)
#define WDTCTL REG16(0x0120)

#define UCA0TXIFG 0x02
#define UCSWRST 0x01
#define UCSSEL_SMCLK 0x80

/* The calibration constants in segment A, SLAS735J table 10, and the
 * divider for 9600 Bd, SLAU144K table 15-4. */
#ifdef FAST
#define CALDCO REG8(0x10F8)
#define CALBC1 REG8(0x10F9)
#define UCBR 1666
#define UCBRS 6
#define HZ 16000000UL
#else
#define CALDCO REG8(0x10FE)
#define CALBC1 REG8(0x10FF)
#define UCBR 104
#define UCBRS 1
#define HZ 1000000UL
#endif

static void print(const char *text)
{
    for (; *text; text++) {
        while (!(IFG2 & UCA0TXIFG)) {
        }
        UCA0TXBUF = *text;
    }
}

int main(void)
{
    WDTCTL = 0x5A80;
    DCOCTL = 0;
    BCSCTL1 = CALBC1;
    DCOCTL = CALDCO;

    P1OUT = 0;
    P1DIR = 0x01;
    /* P1.1 is UCA0RXD and P1.2 UCA0TXD with both select bits set,
     * SLAS735J table 16. */
    P1SEL = 0x06;
    P1SEL2 = 0x06;

    UCA0CTL1 = UCSSEL_SMCLK | UCSWRST;
    UCA0BR0 = UCBR & 0xFF;
    UCA0BR1 = UCBR >> 8;
    UCA0MCTL = UCBRS << 1;
    UCA0CTL1 = UCSSEL_SMCLK;

    print("Hello\r\n");
    for (;;) {
        __delay_cycles(HZ / 20);
        P1OUT ^= 0x01;
    }
}
