// Prints a greeting on the USART at 38400 Bd, then sleeps for good: with
// interrupts off, nothing can wake it.
//
// 38400 Bd from 16 MHz: UBRR0 = 25 gives 16 MHz / (16 * 26) = 38461.5 Bd,
// which is 0.16 % fast.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

static void put(char c) {
    while (!(UCSR0A & (1 << UDRE0))) {
    }
    UDR0 = c;
}

int main(void) {
    UBRR0 = 25;
    UCSR0B = 1 << TXEN0;
    for (const char *c = "Hello from the ATmega328P!\n"; *c; c++) {
        put(*c);
    }
    // Wait for the last frame to leave the shift register.
    UCSR0A = 1 << TXC0;
    while (!(UCSR0A & (1 << TXC0))) {
    }
    cli();
    set_sleep_mode(SLEEP_MODE_IDLE);
    sleep_mode();
    for (;;) {
    }
}
