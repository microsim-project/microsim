/*
 * Measures what the datasheet (DS40002211A) leaves open about the ADC's auto
 * triggered conversions on an ATmega2560, and whether clearing ACD sets the
 * analog comparator's ACI. Timer/Counter1's compare match B triggers the
 * conversions (ADTS 5, table 26-6). Timer/Counter1 starts from 0 at a write
 * of TCCR1B, with OCR1B the cycles to the match, and so the trigger falls in a
 * known cycle. The ADC's clock is clk / 128.
 *
 * Section 26.4 has a trigger reset the prescaler, sample 2 cycles of the
 * ADC's clock after it and end after 13.5 (table 26-1), with "three
 * additional CPU clock cycles" for synchronisation. It does not say when
 * the CPU sees ADSC set, or the end. The firmware writes:
 *
 * - ADSC in each of 32 cycles from the write of TCCR1B, and of 32 around the
 *   first edge of the ADC's clock after the trigger, with OCR1B 8, and ADIF
 *   and ADSC in each of 32 cycles around the end, with OCR1B 8 and 72.
 *   As in `adif.c`, two runs a cycle apart give 16 reads each. `1` is set,
 *   `-` clear.
 * - TCNT1 as read in the ADC's interrupt handler, with OCR1B 8.
 * - When the conversion samples: A0 (PF0), which the chip drives low, is
 *   driven high in a fixed cycle after the write of TCCR1B, and the
 *   conversion of ADC0 triggered at OCR1B from 8 up. Each character is one
 *   OCR1B, `1` for a result above 511. The pin's and the multiplexer's
 *   resistance and the sample and hold capacitor delay the rise.
 * - ACSR around a clear of ACD, with the bandgap against AIN1 (pin 5, PE3),
 *   which the chip drives low, so that ACO rises, and high, so that ACO
 *   stays clear, with ACI cleared before and each ACIS.
 * - Last, as the model faults on it: how long the first differential
 *   conversion since ADEN takes when the trigger starts it, at phases of
 *   CKADC2 after ADEN, as TCNT1 in the handler. Section 26.4.1 has
 *   differential conversions "synchronized to the internal clock CKADC2
 *   equal to half the ADC clock". In `first-differential.c` one that ADSC
 *   starts waits for a rise of CKADC2 that counts from ADEN.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB. Run
 * it with:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:triggered.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud.
 */
#include "arduino.h"

#include <util/delay.h>

#define ADPS_128 (_BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0))

/* AVCC as the reference, and GND, ADC0, and ADC1 against ADC1 with gain 1
 * (table 26-4). */
#define GROUND (_BV(REFS0) | 0x1F)
#define CHANNEL_0 (_BV(REFS0) | 0x00)
#define DIFFERENTIAL (_BV(REFS0) | 0x11)

/* ADTS for Timer/Counter1's compare match B. */
#define BY_COMPARE_B (_BV(ADTS2) | _BV(ADTS0))

/* ADCSRA while the trigger is armed. */
#define ARMED (_BV(ADEN) | _BV(ADATE) | _BV(ADIF) | ADPS_128)

/* The iterations of the delay loops: before the later reads of the start and
 * those of the end, and before the rise of A0. They put what the model gives in the middle
 * of the reads. A0 rises early, as its rise reaches the sample and hold
 * capacitor late. */
#define START_DELAY 16
#define END_DELAY 431
#define RISE_DELAY 69

/* The trigger, in cycles of Timer/Counter1. */
#define TRIGGER 8

/* TCNT1 as the ADC's handler read it. */
static volatile uint16_t stamp;
static volatile uint8_t stamped;

ISR(ADC_vect)
{
    uint16_t now = TCNT1;
    if (!stamped)
        stamp = now;
    stamped = 1;
}

/* Stop Timer/Counter1 at 0, with OCR1B `match` and its flags clear. */
static void ready(uint16_t match)
{
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = 0xFFFF;
    OCR1B = match;
    TIFR1 = 0xFF;
}

/* Wait for the end of the conversion, and clear ADIF and the trigger's flag. */
static void finish(void)
{
    loop_until_bit_is_set(ADCSRA, ADIF);
    TCCR1B = 0;
    TIFR1 = 0xFF;
    ADCSRA = ARMED;
}

/* Arm the trigger at `match`, start Timer/Counter1 and, after `delay`
 * iterations and a cycle more if `late`, read ADCSRA into `reads` 16 times,
 * every 2 cycles. */
static void window(uint16_t match, uint16_t delay, uint8_t late, uint8_t reads[16])
{
    ready(match);
    ADCSRA = ARMED;
    uint8_t value = _BV(CS10);
    /* CPSE skips the RJMP in 2 cycles if `late` is 0, and takes 3 with the
     * RJMP otherwise. */
    asm volatile("sts %[tccr1b], %[value]\n\t"
                 "1:\n\t"
                 "sbiw %[delay], 1\n\t"
                 "brne 1b\n\t"
                 "cpse %[late], __zero_reg__\n\t"
                 "rjmp 2f\n"
                 "2:\n\t"
                 "lds r2, %[adcsra]\n\t"
                 "lds r3, %[adcsra]\n\t"
                 "lds r4, %[adcsra]\n\t"
                 "lds r5, %[adcsra]\n\t"
                 "lds r6, %[adcsra]\n\t"
                 "lds r7, %[adcsra]\n\t"
                 "lds r8, %[adcsra]\n\t"
                 "lds r9, %[adcsra]\n\t"
                 "lds r10, %[adcsra]\n\t"
                 "lds r11, %[adcsra]\n\t"
                 "lds r12, %[adcsra]\n\t"
                 "lds r13, %[adcsra]\n\t"
                 "lds r14, %[adcsra]\n\t"
                 "lds r15, %[adcsra]\n\t"
                 "lds r16, %[adcsra]\n\t"
                 "lds r17, %[adcsra]\n\t"
                 "st Z+, r2\n\tst Z+, r3\n\tst Z+, r4\n\tst Z+, r5\n\t"
                 "st Z+, r6\n\tst Z+, r7\n\tst Z+, r8\n\tst Z+, r9\n\t"
                 "st Z+, r10\n\tst Z+, r11\n\tst Z+, r12\n\tst Z+, r13\n\t"
                 "st Z+, r14\n\tst Z+, r15\n\tst Z+, r16\n\tst Z+, r17"
                 : [delay] "+w"(delay), "+z"(reads)
                 : [tccr1b] "n"(_SFR_MEM_ADDR(TCCR1B)), [value] "r"(value),
                   [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)), [late] "r"(late)
                 : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
                   "r13", "r14", "r15", "r16", "r17", "memory");
    finish();
}

/* Write `name`, then `bit` of each of the 32 cycles of `early` and `late`,
 * as `1` and `-`. */
static void print(const char *name, uint8_t bit, const uint8_t early[16], const uint8_t late[16])
{
    fputs(name, &serial);
    for (uint8_t i = 0; i < 16; i++) {
        fputc(early[i] & bit ? '1' : '-', &serial);
        fputc(late[i] & bit ? '1' : '-', &serial);
    }
    fputc('\n', &serial);
    flush();
}

/* Read ADCSRA in 32 cycles after `delay` iterations, with the trigger at
 * `match`, and write ADIF and ADSC if `end`, ADSC otherwise. */
static void windows(const char *name, uint16_t match, uint16_t delay, uint8_t end)
{
    uint8_t early[16], late[16];
    cli();
    window(match, delay, 0, early);
    window(match, delay, 1, late);
    sei();
    fprintf(&serial, "%s, OCR1B %u, ", name, match);
    if (end) {
        print("ADIF ", _BV(ADIF), early, late);
        fprintf(&serial, "%s, OCR1B %u, ", name, match);
    }
    print("ADSC ", _BV(ADSC), early, late);
}

/* TCNT1 in the ADC's handler for a conversion triggered at `match`. */
static uint16_t handled(uint16_t match)
{
    cli();
    ready(match);
    stamped = 0;
    ADCSRA = ARMED | _BV(ADIE);
    sei();
    TCCR1B = _BV(CS10);
    while (!stamped)
        ;
    cli();
    TCCR1B = 0;
    TIFR1 = 0xFF;
    ADCSRA = ARMED;
    return stamp;
}

/* Whether the conversion of ADC0 triggered at `match` sees A0 high, with A0
 * driven high a fixed time after Timer/Counter1 starts. */
static uint8_t sees_rise(uint16_t match)
{
    cli();
    ready(match);
    ADCSRA = ARMED;
    uint8_t value = _BV(CS10);
    uint16_t delay = RISE_DELAY;
    asm volatile("sts %[tccr1b], %[value]\n\t"
                 "1:\n\t"
                 "sbiw %[delay], 1\n\t"
                 "brne 1b\n\t"
                 "sbi %[portf], 0"
                 : [delay] "+w"(delay)
                 : [tccr1b] "n"(_SFR_MEM_ADDR(TCCR1B)), [value] "r"(value),
                   [portf] "I"(_SFR_IO_ADDR(PORTF)));
    finish();
    uint16_t result = ADC;
    PORTF &= ~_BV(0);
    sei();
    _delay_ms(1);
    return result > 511;
}

/* ACSR before and after a clear of ACD, with `acis`, AIN1 high if `high`. */
static void acd(uint8_t acis, uint8_t high)
{
    if (high)
        PORTE |= _BV(3);
    else
        PORTE &= ~_BV(3);
    ACSR = _BV(ACD) | _BV(ACBG) | acis;
    _delay_ms(1);
    ACSR = _BV(ACD) | _BV(ACBG) | _BV(ACI) | acis;
    uint8_t before = ACSR;
    ACSR = _BV(ACBG) | acis;
    uint8_t at_once = ACSR;
    _delay_ms(1);
    uint8_t later = ACSR;
    fprintf(&serial, "AIN1 %s, ACIS %u: ACSR with ACD %02X, as it clears %02X, 1 ms later %02X\n",
            high ? "high" : "low", acis, before, at_once, later);
    flush();
}

/* The first differential conversion since ADEN, triggered after `loops`
 * iterations of a delay loop. Returns the cycles from the write of ADEN to
 * the start of Timer/Counter1 in `after`, and TCNT1 in the handler. */
__attribute__((noinline)) static uint16_t differential(uint16_t loops, uint16_t *after)
{
    uint8_t enable = _BV(ADEN) | _BV(ADATE) | _BV(ADIE) | _BV(ADIF) | ADPS_128;
    uint8_t value = _BV(CS10);
    uint16_t enabled, started;
    ADCSRA = _BV(ADIF);
    ADMUX = DIFFERENTIAL;
    ready(TRIGGER);
    stamped = 0;
    asm volatile("lds %A[enabled], %[l]\n\t"
                 "lds %B[enabled], %[h]\n\t"
                 "sts %[adcsra], %[enable]\n"
                 "1:\n\t"
                 "sbiw %[loops], 1\n\t"
                 "brne 1b\n\t"
                 "lds %A[started], %[l]\n\t"
                 "lds %B[started], %[h]\n\t"
                 "sts %[tccr1b], %[value]\n\t"
                 "sei\n\t"
                 "ldi r26, lo8(2000)\n\t"
                 "ldi r27, hi8(2000)\n"
                 "2:\n\t"
                 "sbiw r26, 1\n\t"
                 "brne 2b\n\t"
                 "cli"
                 : [enabled] "=&r"(enabled), [started] "=&r"(started), [loops] "+w"(loops)
                 : [l] "n"(_SFR_MEM_ADDR(TCNT3L)), [h] "n"(_SFR_MEM_ADDR(TCNT3H)),
                   [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)), [enable] "r"(enable),
                   [tccr1b] "n"(_SFR_MEM_ADDR(TCCR1B)), [value] "r"(value)
                 : "r26", "r27", "memory");
    TCCR1B = 0;
    ADCSRA = _BV(ADIF);
    /* Both reads of TCNT3L are 4 cycles before their writes. */
    *after = started - enabled;
    return stamped ? stamp : 0;
}

int main(void)
{
    set_up();
    cli();
    TIMSK1 = 0;
    TCCR1A = 0;
    TCCR3A = 0;
    TCCR3B = _BV(CS30);
    /* A0 and AIN1 driven low. */
    DDRF |= _BV(0);
    DDRE |= _BV(3);
    sei();
    fputs("ATmega2560 ADC triggered by Timer/Counter1 compare match B, ADPS 7\n", &serial);
    flush();

    /* The first conversion since ADEN, which ADSC starts, out of the way. */
    ADMUX = GROUND;
    ADCSRB = 0;
    ADCSRA = _BV(ADEN) | _BV(ADSC) | _BV(ADIF) | ADPS_128;
    loop_until_bit_is_set(ADCSRA, ADIF);
    ADCSRA = _BV(ADEN) | _BV(ADIF) | ADPS_128;
    ADCSRB = BY_COMPARE_B;
    TIFR1 = 0xFF;
    ADCSRA = ARMED;

    windows("start", TRIGGER, 1, 0);
    windows("start", TRIGGER, START_DELAY, 0);
    windows("end", TRIGGER, END_DELAY, 1);
    windows("end", TRIGGER + 64, END_DELAY + 16, 1);
    uint16_t at = handled(TRIGGER);
    sei();
    fprintf(&serial, "handler, OCR1B %u: TCNT1 %u\n", TRIGGER, at);
    flush();

    ADMUX = CHANNEL_0;
    _delay_ms(1);
    fputs("A0 rises, OCR1B from 8: ", &serial);
    for (uint8_t i = 0; i < 32; i++)
        fputc(sees_rise(TRIGGER + i) ? '1' : '-', &serial);
    fputc('\n', &serial);
    flush();
    ADCSRA = _BV(ADIF);
    ADCSRB = 0;
    ADMUX = GROUND;

    const uint8_t acis[3] = {0, _BV(ACIS1), _BV(ACIS1) | _BV(ACIS0)};
    for (uint8_t i = 0; i < 3; i++)
        acd(acis[i], 0);
    acd(0, 1);
    ACSR = _BV(ACD) | _BV(ACI);
    PORTE &= ~_BV(3);

    ADCSRB = BY_COMPARE_B;
    for (uint8_t i = 0; i < 21; i++) {
        uint16_t after;
        cli();
        uint16_t took = differential(4 * i + 1, &after);
        sei();
        fprintf(&serial, "differential, trigger %u cycles after ADEN: TCNT1 %u\n", after, took);
        flush();
    }
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
