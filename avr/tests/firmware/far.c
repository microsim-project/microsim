// Runs code above 128 kB of flash on the ATmega2560, and reads a table
// above 64 kB, at 16 MHz.
//
// build.sh links the section .far at byte 0x30000, past what a 16-bit
// program counter reaches, and .fartable at 0x18000, past what Z alone
// reaches. A call through a pointer to far_wait goes through avr-gcc's
// trampolines with EICALL and EIND. pgm_read_byte_far reads the table with
// ELPM and RAMPZ.
//
// far_wait toggles PL0 and waits there for Timer/Counter0 to overflow, so
// that the interrupt is taken, and returns from, above 128 kB.
//
// On USART0 at 38461.5 Bd (UBRR0 = 25) it writes the table, then "far" and
// the number of overflows the handler saw while far_wait ran, as a digit.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdint.h>

static const char table[] __attribute__((section(".fartable"), used)) = "ELPM above 64K\n";

static volatile uint8_t in_far;
static volatile uint8_t seen;

ISR(TIMER0_OVF_vect) {
    if (in_far) {
        seen++;
    }
}

static void put(char c) {
    while (!(UCSR0A & (1 << UDRE0))) {
    }
    UDR0 = c;
}

__attribute__((section(".far"), noinline)) uint8_t far_wait(void) {
    in_far = 1;
    for (uint8_t i = 0; i < 4; i++) {
        PINL = 1 << PL0;
        while (seen <= i) {
        }
    }
    in_far = 0;
    return seen;
}

int main(void) {
    UBRR0 = 25;
    UCSR0B = 1 << TXEN0;
    DDRL = 1 << PL0;
    TCCR0B = 1 << CS00;
    TIMSK0 = 1 << TOIE0;
    sei();

    uint_farptr_t at = pgm_get_far_address(table);
    for (char c; (c = pgm_read_byte_far(at)) != 0; at++) {
        put(c);
    }

    uint8_t (*volatile wait)(void) = far_wait;
    uint8_t count = wait();
    put('f');
    put('a');
    put('r');
    put('0' + count);
    put('\n');
    cli();
    for (;;) {
    }
}
