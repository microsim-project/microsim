// Four registers behind a two-wire slave at address 0x2A, made with the USI of
// an ATtiny84A, ATtiny85, ATtiny4313 or ATtiny861A, with a clock of 8 MHz.
//
// The first byte written sets the register's number, and each byte after it,
// written or read, moves on to the next. PA0 to PA3 of the ATtiny84A, PB1, PB3
// and PB4 of the ATtiny85, PB0 to PB3 of the ATtiny4313, or PB3 to PB6 of the
// ATtiny861A, show the low bits of register 0. The CPU is in power-down mode
// between transfers, from which the start condition wakes it.
//
// Follows the steps of DS40002269A section 14.3.4, doc2586Q section 15.3.4,
// doc8246B section 16.3.4 and doc8197C section 13.3.4.
#include <avr/cpufunc.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

#define ADDRESS 0x2A

#if defined __AVR_ATtiny25__ || defined __AVR_ATtiny45__ || defined __AVR_ATtiny85__
#define PORT PORTB
#define DDR DDRB
#define PIN PINB
#define SDA (1 << PB0)
#define SCL (1 << PB2)
#define LEDS ((1 << PB4) | (1 << PB3) | (1 << PB1))
#define LEDS_OF(byte) (((byte) << 1 & (1 << PB1)) | ((byte) << 2 & ((1 << PB4) | (1 << PB3))))
#define USI_STR_vect USI_START_vect
#elif defined __AVR_ATtiny2313A__ || defined __AVR_ATtiny4313__
#define PORT PORTB
#define DDR DDRB
#define PIN PINB
#define SDA (1 << PB5)
#define SCL (1 << PB7)
#define LEDS 0x0F
#define LEDS_OF(byte) ((byte) & LEDS)
#define USI_STR_vect USI_START_vect
#define USI_OVF_vect USI_OVERFLOW_vect
#elif defined __AVR_ATtiny261A__ || defined __AVR_ATtiny461A__ || defined __AVR_ATtiny861A__
#define PORT PORTB
#define DDR DDRB
#define PIN PINB
#define SDA (1 << PB0)
#define SCL (1 << PB2)
#define LEDS 0x78
#define LEDS_OF(byte) ((byte) << 3 & LEDS)
#define USI_STR_vect USI_START_vect
#define ACSR ACSRA
#else
#define PORT PORTA
#define DDR DDRA
#define PIN PINA
#define SDA (1 << PA6)
#define SCL (1 << PA4)
#define LEDS 0x0F
#define LEDS_OF(byte) ((byte) & LEDS)
#endif

// USICR: two-wire mode clocked by SCL, which the USI holds low after a start
// condition, and with USIWM0 after an overflow of the counter too.
#define WAITING ((1 << USISIE) | (1 << USIWM1) | (1 << USICS1))
#define TRANSFER (WAITING | (1 << USIOIE) | (1 << USIWM0))

// USISR: let go of SCL, and count the 16 edges of a byte or the 2 of an
// acknowledgement. Neither clears USISIF, which would lose a new start.
#define BYTE ((1 << USIOIF) | (1 << USIPF) | (1 << USIDC))
#define ACKNOWLEDGEMENT (BYTE | 14)

enum state {
    ADDRESSED,
    RECEIVE,
    RECEIVED,
    SEND,
    SENT,
    ANSWERED,
};

static volatile uint8_t registers[4];
static volatile uint8_t state;
static volatile uint8_t selected;
static volatile uint8_t has_number;

static void wait_for_start(void) {
    DDR &= ~SDA;
    USICR = WAITING;
    USISR = BYTE;
}

ISR(USI_STR_vect) {
    DDR &= ~SDA;
    state = ADDRESSED;
    // The start condition ends when SCL falls, unless SDA rises first, which
    // is a stop condition.
    while ((PIN & (SCL | SDA)) == SCL) {
    }
    if (PIN & SCL) {
        USICR = WAITING;
    } else {
        USICR = TRANSFER;
    }
    USISR = (1 << USISIF) | BYTE;
}

ISR(USI_OVF_vect) {
    uint8_t byte = USIDR;
    switch (state) {
    case ADDRESSED:
        if (byte >> 1 != ADDRESS) {
            wait_for_start();
            return;
        }
        state = byte & 1 ? SEND : RECEIVE;
        has_number = 0;
        break;
    case RECEIVED:
        if (has_number) {
            registers[selected] = byte;
            if (selected == 0) {
                PORT = (PORT & ~LEDS) | LEDS_OF(byte);
            }
            selected = (selected + 1) % 4;
        } else {
            selected = byte % 4;
            has_number = 1;
        }
        state = RECEIVE;
        break;
    case RECEIVE:
        DDR &= ~SDA;
        state = RECEIVED;
        USISR = BYTE;
        return;
    case ANSWERED:
        if (byte & 1) {
            wait_for_start();
            return;
        }
        // Fall through.
    case SEND:
        USIDR = registers[selected];
        selected = (selected + 1) % 4;
        DDR |= SDA;
        state = SENT;
        USISR = BYTE;
        return;
    case SENT:
        DDR &= ~SDA;
        state = ANSWERED;
        USISR = ACKNOWLEDGEMENT;
        return;
    }
    // Acknowledge the address or the byte.
    USIDR = 0;
    DDR |= SDA;
    USISR = ACKNOWLEDGEMENT;
}

int main(void) {
    USIDR = 0xFF;
    PORT = SDA | SCL;
    DDR = SCL | LEDS;
    USICR = WAITING;
    USISR = (1 << USISIF) | BYTE;
    // The ADC and the comparator take current in power-down mode.
    ACSR = 1 << ACD;
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sei();
    for (;;) {
        // The USI wakes the CPU from power-down mode with a start condition
        // only, so stay awake until the transfer is over.
        cli();
        if (USISR & (1 << USIPF)) {
            wait_for_start();
        }
        if (USICR & (1 << USIOIE)) {
            sei();
            // An interrupt is taken only after the instruction that follows.
            _NOP();
        } else {
            sleep_enable();
            sei();
            sleep_cpu();
            sleep_disable();
        }
    }
}
