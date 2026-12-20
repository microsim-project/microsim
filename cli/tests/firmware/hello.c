// Prints a greeting on the chip's first USART at 38400 Bd, then sleeps for
// good: with interrupts off, nothing can wake it. CHIP names the chip in
// the greeting.
//
// 38400 Bd from 16 MHz: UBRR = 25 gives 16 MHz / (16 * 26) = 38461.5 Bd,
// which is 0.16 % fast.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

// USART0 where the chip has one, or else USART1, as on the ATmega32U4 and
// ATmega16U2.
#ifdef UDR0
#define UBRR UBRR0
#define UCSRA UCSR0A
#define UCSRB UCSR0B
#define UDR UDR0
#define UDRE UDRE0
#define TXEN TXEN0
#define TXC TXC0
#else
#define UBRR UBRR1
#define UCSRA UCSR1A
#define UCSRB UCSR1B
#define UDR UDR1
#define UDRE UDRE1
#define TXEN TXEN1
#define TXC TXC1
#endif

static void put(char c) {
    while (!(UCSRA & (1 << UDRE))) {
    }
    UDR = c;
}

int main(void) {
    UBRR = 25;
    UCSRB = 1 << TXEN;
    for (const char *c = "Hello from the " CHIP "!\n"; *c; c++) {
        put(*c);
    }
    // Wait for the last frame to leave the shift register.
    UCSRA = 1 << TXC;
    while (!(UCSRA & (1 << TXC))) {
    }
    cli();
    set_sleep_mode(SLEEP_MODE_IDLE);
    sleep_mode();
    for (;;) {
    }
}
