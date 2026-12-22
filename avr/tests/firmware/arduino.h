/*
 * What the tests to run on an Arduino Mega 2560 share: USART0, which is the
 * Arduino's USB serial port, at 4800 baud, and Timer/Counter1 as a count of
 * the CPU's cycles in 32 bits.
 */
#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>
#include <stdio.h>
#include <util/atomic.h>

/* Slow enough that a frame lasts longer than the crystal oscillator's
 * start-up time of 16K cycles: a bit is 3333 cycles. */
#define BAUD_RATE 4800

static int put(char c, FILE *stream)
{
    if (c == '\n')
        put('\r', stream);
    loop_until_bit_is_set(UCSR0A, UDRE0);
    UCSR0A = _BV(TXC0);
    UDR0 = c;
    return 0;
}

static FILE serial = FDEV_SETUP_STREAM(put, NULL, _FDEV_SETUP_WRITE);

/* Wait until the last character is out. */
static void flush(void)
{
    loop_until_bit_is_set(UCSR0A, TXC0);
}

static volatile uint16_t overflows;

ISR(TIMER1_OVF_vect)
{
    overflows++;
}

/* The cycles so far, with interrupts off. */
static inline uint32_t cycles_now(void)
{
    uint16_t low = TCNT1, high = overflows;
    /* An overflow whose handler has not run yet. */
    if (bit_is_set(TIFR1, TOV1) && low < 0x8000)
        high++;
    return (uint32_t)high << 16 | low;
}

static uint32_t cycles(void)
{
    uint32_t now;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        now = cycles_now();
    return now;
}

__attribute__((unused)) static void wait(uint32_t count)
{
    uint32_t start = cycles();
    while (cycles() - start < count)
        ;
}

#define MS(ms) ((ms) * (F_CPU / 1000))

/* Write `first` and then `second` to WDTCSR, two cycles apart, without a
 * WDR. */
static inline void wdtcsr(uint8_t first, uint8_t second)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        asm volatile("sts %[reg], %[first]\n\t"
                     "sts %[reg], %[second]"
                     :
                     : [reg] "n"(_SFR_MEM_ADDR(WDTCSR)), [first] "r"(first),
                       [second] "r"(second));
}

/* Set WDIE, WDE and the time-out by the timed sequence. */
static void watchdog(uint8_t value)
{
    wdtcsr(_BV(WDCE) | _BV(WDE), value);
}

/* Stop the watchdog, and drop an interrupt that has not been taken. */
__attribute__((unused)) static void stop(void)
{
    watchdog(_BV(WDIF));
}

/* Start Timer/Counter1 from zero, with no overflow pending. */
static inline void restart_timer(void)
{
    TCNT1 = 0;
    TIFR1 = _BV(TOV1);
}

/* The watchdog runs on after it has reset the chip, with the shortest
 * time-out, so stop it before anything else. */
__attribute__((naked, used, section(".init3"))) static void stop_watchdog(void)
{
    asm volatile("wdr");
    MCUSR = 0;
    WDTCSR = _BV(WDCE) | _BV(WDE);
    WDTCSR = 0;
}

static void set_up(void)
{
    UBRR0 = (F_CPU / 8 / BAUD_RATE - 1) / 2;
    UCSR0A = 0;
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(TXEN0);
    TCCR1A = 0;
    TCCR1B = _BV(CS10);
    TIMSK1 = _BV(TOIE1);
}
