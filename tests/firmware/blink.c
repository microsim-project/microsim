// Toggle PB5 (the Arduino Uno LED) from the Timer0 overflow interrupt.
//
// At 16 MHz with clk/1024 the timer overflows every 262144 cycles. The pin
// toggles every 61 overflows: 15990784 cycles, or 0.999424 s.
//
// Built twice: with a busy idle loop, and with -DUSE_SLEEP to idle in sleep
// mode. Both must toggle at the same intervals.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

static volatile uint8_t overflows;

ISR(TIMER0_OVF_vect) {
    if (++overflows == 61) {
        overflows = 0;
        PORTB ^= _BV(PB5);
    }
}

int main(void) {
    DDRB |= _BV(DDB5);
    TCCR0B = _BV(CS02) | _BV(CS00);
    TIMSK0 = _BV(TOIE0);
    sei();
#ifdef USE_SLEEP
    set_sleep_mode(SLEEP_MODE_IDLE);
    for (;;) sleep_mode();
#else
    for (;;) {}
#endif
}
