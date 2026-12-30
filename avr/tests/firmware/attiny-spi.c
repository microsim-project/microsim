// Samples a voltage every millisecond and sends each result over SPI, on an
// ATtiny84A with a clock of 8 MHz.
//
// Timer/Counter0 toggles PB2 at each compare match, which also starts a
// conversion of PA0. The ADC's interrupt sends the ten bits, high byte first,
// with the USI in three-wire mode: PA4 is the clock, PA5 the data and PA7 the
// select, active low.
//
// The CPU does not sleep in between: DS40002269A section 16.6 has the ADC not
// auto triggered in idle mode.
#include <avr/interrupt.h>
#include <avr/io.h>

#define SELECT (1 << PA7)

static void byte_send(uint8_t byte) {
    USIDR = byte;
    USISR = 1 << USIOIF;
    do {
        // Shift at the falling edges, and toggle the clock in software.
        USICR = (1 << USIWM0) | (1 << USICS1) | (1 << USICLK) | (1 << USITC);
    } while (!(USISR & (1 << USIOIF)));
}

ISR(ADC_vect) {
    uint16_t result = ADC;
    PORTA &= ~SELECT;
    byte_send(result >> 8);
    byte_send(result);
    PORTA |= SELECT;
}

// Clears the flag that triggers the ADC, for its next rising edge.
EMPTY_INTERRUPT(TIM0_COMPA_vect);

int main(void) {
    PORTA = SELECT;
    DDRA = SELECT | (1 << PA5) | (1 << PA4);
    DDRB = 1 << PB2;
    USICR = 1 << USIWM0;

    // VCC as the reference, PA0, a clock of 125 kHz, and Timer/Counter0's
    // compare match A as the trigger.
    DIDR0 = 1 << ADC0D;
    ADMUX = 0;
    ADCSRB = (1 << ADTS1) | (1 << ADTS0);
    ADCSRA = (1 << ADEN) | (1 << ADATE) | (1 << ADIE) | (1 << ADPS2) | (1 << ADPS1);

    // CTC with 125 counts of 8 us.
    OCR0A = 124;
    TIMSK0 = 1 << OCIE0A;
    TCCR0A = (1 << COM0A0) | (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00);

    sei();
    for (;;) {
    }
}
