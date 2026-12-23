/* MSP430FR2433 firmware that stops the watchdog, waits for the FLL to lock
 * at 1048576 Hz, or locks it at 16 MHz with one FRAM wait state with FAST,
 * clears LOCKLPM5, prints "Hello\r\n" on eUSCI_A0 from SMCLK, at 9600 Bd,
 * or 115200 Bd with FAST, and then toggles P1.0 from Timer0_A3's CCR0
 * interrupt every 50 ms, sleeping in LPM0 in between. */

#include <stdint.h>

#define REG8(addr) (*(volatile uint8_t *)(addr))
#define REG16(addr) (*(volatile uint16_t *)(addr))

/* SLASE59F tables 6-25 to 6-40. */
#define PM5CTL0 REG16(0x0130)
#define FRCTL0 REG16(0x01A0)
#define CSCTL0 REG16(0x0180)
#define CSCTL1 REG16(0x0182)
#define CSCTL2 REG16(0x0184)
#define CSCTL3 REG16(0x0186)
#define CSCTL7 REG16(0x018E)
#define WDTCTL REG16(0x01CC)
#define P1OUT REG8(0x0202)
#define P1DIR REG8(0x0204)
#define P1SEL0 REG8(0x020A)
#define TA0CTL REG16(0x0380)
#define TA0CCTL0 REG16(0x0382)
#define TA0CCR0 REG16(0x0392)
#define TA0EX0 REG16(0x03A0)
#define UCA0CTLW0 REG16(0x0500)
#define UCA0BRW REG16(0x0506)
#define UCA0MCTLW REG16(0x0508)
#define UCA0TXBUF REG16(0x050E)
#define UCA0IFG REG16(0x051C)

/* SLAU445I tables 2-7, 3-11, 4-1, 13-4, 13-6, 13-9, 22-8 and 22-18. */
#define SCG0 0x0040
#define GIE 0x0008
#define CPUOFF 0x0010
#define LOCKLPM5 0x0001
#define FLLUNLOCK 0x0300
#define UCSWRST 0x0001
#define UCSSEL_SMCLK 0x0080
#define UCTXIFG 0x0002
#define TASSEL_SMCLK 0x0200
#define ID_8 0x00C0
#define MC_UP 0x0010
#define TACLR 0x0004
#define CCIE 0x0010
#define TAIDEX_8 0x0007

/* UCOS16 = 1 with UCBRx, UCBRFx and UCBRSx from SLAU445I table 22-5, and
 * TA0CCR0 for 50 ms of SMCLK / 64, rounded down. */
#ifdef FAST
#define UCBR 8
#define UCMCTL 0xF7A1
#define CCR0 12492
#else
#define UCBR 6
#define UCMCTL 0x22D1
#define CCR0 819
#endif

/* Set or clear bits of SR, which GCC has builtins for only on an interrupt
 * handler's exit, with the NOP after it that SLAU445I sections 4.6.2.19
 * and 4.6.2.20 ask for after a change of GIE. */
#define BIS_SR(bits) __asm__ volatile("bis %0, r2\n nop" : : "i"(bits))
#define BIC_SR(bits) __asm__ volatile("bic %0, r2\n nop" : : "i"(bits))

static void print(const char *text)
{
    for (; *text; text++) {
        while (!(UCA0IFG & UCTXIFG)) {
        }
        UCA0TXBUF = *text;
    }
}

void __attribute__((interrupt)) timer0_a0(void)
{
    P1OUT ^= 0x01;
}

int main(void)
{
    WDTCTL = 0x5A80;
#ifdef FAST
    /* One wait state above 8 MHz, SLASE59F section 5.3, and the FLL on
     * REFO at 488 × 32768 Hz in DCORSEL 5, as SLAU445I section 3.2.11.1
     * and TI's examples do it. */
    FRCTL0 = 0xA510;
    BIS_SR(SCG0);
    CSCTL3 = 0x0010;
    CSCTL0 = 0;
    CSCTL1 = 0x003B;
    CSCTL2 = 487;
    __asm__ volatile("nop\n nop\n nop");
    BIC_SR(SCG0);
#endif
    while (CSCTL7 & FLLUNLOCK) {
    }

    P1OUT = 0;
    P1DIR = 0x01;
    /* P1.4 is UCA0TXD and P1.5 UCA0RXD, SLASE59F table 6-17. */
    P1SEL0 = 0x30;
    PM5CTL0 &= ~LOCKLPM5;

    UCA0CTLW0 = UCSSEL_SMCLK | UCSWRST;
    UCA0BRW = UCBR;
    UCA0MCTLW = UCMCTL;
    UCA0CTLW0 = UCSSEL_SMCLK;
    print("Hello\r\n");

    TA0CCR0 = CCR0;
    TA0EX0 = TAIDEX_8;
    TA0CCTL0 = CCIE;
    TA0CTL = TASSEL_SMCLK | ID_8 | MC_UP | TACLR;
    for (;;) {
        BIS_SR(CPUOFF | GIE);
    }
}
