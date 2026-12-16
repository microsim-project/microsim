// Shifts bytes into a 74HC595 by bit-banging, most significant bit first,
// and latches each: PB0 is SER, PB1 is SRCLK, PB2 is RCLK. The board holds
// SRCLR high and OE low. Then it sleeps with interrupts off, for good,
// which ends the run.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

static const uint8_t bytes[] = {0xa5, 0x3c, 0x01, 0x80};

static void shift_out(uint8_t byte) {
    for (uint8_t bit = 0; bit < 8; bit++) {
        if (byte & 0x80) {
            PORTB |= _BV(PB0);
        } else {
            PORTB &= ~_BV(PB0);
        }
        PORTB |= _BV(PB1);
        PORTB &= ~_BV(PB1);
        byte <<= 1;
    }
    PORTB |= _BV(PB2);
    PORTB &= ~_BV(PB2);
}

int main(void) {
    DDRB = _BV(PB0) | _BV(PB1) | _BV(PB2);
    for (uint8_t i = 0; i < sizeof bytes; i++) {
        shift_out(bytes[i]);
    }
    cli();
    set_sleep_mode(SLEEP_MODE_IDLE);
    sleep_mode();
    for (;;) {
    }
}
