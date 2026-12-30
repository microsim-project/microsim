// Samples a voltage every millisecond and sends each result over SPI, on an
// ATtiny84A or ATtiny85 with a clock of 8 MHz.
//
// Timer/Counter0 toggles OC0A at each compare match, which also starts a
// conversion of the voltage. The ADC's interrupt sends the ten bits, high byte
// first, with the USI in three-wire mode, with a select, active low. The pins
// are:
//
//            OC0A  voltage  USCK  DO   select
// ATtiny84A  PB2   PA0      PA4   PA5  PA7
// ATtiny85   PB0   PB4      PB2   PB1  PB3
//
// The CPU does not sleep in between: DS40002269A section 16.6 and doc2586Q
// section 17.7 have the ADC not auto triggered in idle mode.
#include <avr/interrupt.h>
#include <avr/io.h>

#if defined __AVR_ATtiny25__ || defined __AVR_ATtiny45__ || defined __AVR_ATtiny85__
#define PORT PORTB
#define DDR DDRB
#define SELECT (1 << PB3)
#define OUTPUTS (SELECT | (1 << PB2) | (1 << PB1))
#define TOGGLED PB0
#define CHANNEL 2
#define CHANNEL_OFF (1 << ADC2D)
#define TIMSK0 TIMSK
#else
#define PORT PORTA
#define DDR DDRA
#define SELECT (1 << PA7)
#define OUTPUTS (SELECT | (1 << PA5) | (1 << PA4))
#define TOGGLED PB2
#define CHANNEL 0
#define CHANNEL_OFF (1 << ADC0D)
#define TIMER0_COMPA_vect TIM0_COMPA_vect
#endif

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
    PORT &= ~SELECT;
    byte_send(result >> 8);
    byte_send(result);
    PORT |= SELECT;
}

// Clears the flag that triggers the ADC, for its next rising edge.
EMPTY_INTERRUPT(TIMER0_COMPA_vect);

int main(void) {
    PORT = SELECT;
    DDR = OUTPUTS;
    DDRB |= 1 << TOGGLED;
    USICR = 1 << USIWM0;

    // VCC as the reference, the voltage's channel, a clock of 125 kHz, and Timer/Counter0's
    // compare match A as the trigger.
    DIDR0 = CHANNEL_OFF;
    ADMUX = CHANNEL;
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
