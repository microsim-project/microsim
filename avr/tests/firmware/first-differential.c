/*
 * Measures how long the ADC of an ATmega2560 takes for its first conversion
 * since ADEN, single ended and differential, with ADSC written at phases of
 * two cycles of the ADC's clock after ADEN, with Timer/Counter1 counting the
 * CPU's cycles. The datasheet (DS40002211A) has the first conversion take 25
 * cycles of the ADC's clock (table 26-1), and differential conversions
 * "synchronized to the internal clock CKADC2 equal to half the ADC clock"
 * (section 26.4.1). In `adif.c`, a first differential conversion that ADEN
 * and ADSC start together ends 15 cycles or more after a single ended one.
 *
 * Each line has the cycles from the write of ADEN to that of ADSC, and from
 * that write to the read of Timer/Counter1 in the ADC's interrupt handler,
 * which includes the vector's JMP and the handler's prologue. The first line
 * of each kind writes both at once. The ADC's clock is clk / 128. The single
 * ended conversions are of GND, the differential ones of ADC1 against ADC1.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB. Run
 * it with:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:first-differential.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud.
 */
#include "arduino.h"

#define ADPS_128 (_BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0))

/* AVCC as the reference, and GND (table 26-4). */
#define SINGLE_ENDED (_BV(REFS0) | 0x1F)

/* AVCC as the reference, and ADC1 against ADC1, gain 1. */
#define DIFFERENTIAL (_BV(REFS0) | 0x11)

/* Timer/Counter1 as the ADC's handler read it. */
static volatile uint16_t stamp;
static volatile uint8_t stamped;

ISR(ADC_vect)
{
    uint16_t now = TCNT1;
    if (!stamped)
        stamp = now;
    stamped = 1;
}

/* Write ADEN, then after `loops` iterations of a delay loop ADEN, ADSC and
 * ADIE, or both at once if `loops` is 0, and wait with interrupts on until
 * the conversion has ended. Returns the cycles from the write of ADEN
 * to that of ADSC in `after`, and from there to the handler. */
__attribute__((noinline)) static uint16_t convert(uint16_t loops, uint16_t *after)
{
    uint8_t enable = _BV(ADEN) | ADPS_128;
    uint8_t start = _BV(ADEN) | _BV(ADSC) | _BV(ADIE) | ADPS_128;
    uint16_t enabled, started;
    ADCSRA = _BV(ADIF);
    stamped = 0;
    if (loops == 0)
        enable = start;
    asm volatile("lds %A[enabled], %[l]\n\t"
                 "lds %B[enabled], %[h]\n\t"
                 "sts %[adcsra], %[enable]\n\t"
                 "sbiw %[loops], 0\n\t"
                 "breq 2f\n"
                 "1:\n\t"
                 "sbiw %[loops], 1\n\t"
                 "brne 1b\n\t"
                 "lds %A[started], %[l]\n\t"
                 "lds %B[started], %[h]\n\t"
                 "sts %[adcsra], %[start]\n"
                 "2:\n\t"
                 "sei\n\t"
                 "ldi r26, lo8(1000)\n\t"
                 "ldi r27, hi8(1000)\n"
                 "3:\n\t"
                 "sbiw r26, 1\n\t"
                 "brne 3b\n\t"
                 "cli"
                 : [enabled] "=&r"(enabled), [started] "=&r"(started), [loops] "+w"(loops)
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H)),
                   [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)), [enable] "r"(enable),
                   [start] "r"(start)
                 : "r26", "r27", "memory");
    /* The reads of TCNT1L are 4 cycles before the writes. */
    if (enable == start)
        started = enabled;
    *after = started - enabled;
    ADCSRA = _BV(ADIF);
    return stamped ? stamp - (started + 4) : 0;
}

int main(void)
{
    set_up();
    cli();
    TIMSK1 = 0;
    fputs("ATmega2560 first conversion since ADEN, ADPS 7 (cycles)\n", &serial);
    flush();
    const uint8_t admux[2] = {SINGLE_ENDED, DIFFERENTIAL};
    const char *names[2] = {"single ended", "differential"};
    for (uint8_t kind = 0; kind < 2; kind++) {
        ADMUX = admux[kind];
        ADCSRB = 0;
        for (uint8_t i = 0; i < 21; i++) {
            uint16_t after;
            uint16_t took = convert(i == 0 ? 0 : 4 * i - 3, &after);
            sei();
            fprintf(&serial, "%s, ADSC %u cycles after ADEN: %u\n", names[kind], after, took);
            flush();
            cli();
        }
    }
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
