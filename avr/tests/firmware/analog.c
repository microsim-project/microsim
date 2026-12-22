/*
 * Measures what the ATmega2560's datasheet (DS40002211A) leaves open about
 * the ADC and the analog comparator, with Timer/Counter1 counting the CPU's
 * cycles:
 *
 * - how many cycles after the write of ADEN and ADSC the ADC's interrupt
 *   handler runs, for each ADPS (section 26.4: 25 ADC clock cycles for the
 *   first conversion)
 * - the same with ADSC written 8 to 23 cycles after ADEN, at ADC clock / 16,
 *   which shows where the prescaler's edges fall (section 26.4: "The
 *   prescaler starts counting from the moment the ADC is switched on")
 * - the period of free running conversions at clk / 16 and clk / 128 (figure
 *   26-7 has 13 ADC clock cycles, table 26-1 13.5 for auto triggered ones)
 * - how many cycles Timer/Counter1 counts from the SLEEP of the ADC Noise
 *   Reduction mode to the handler. It stops while the chip sleeps, so this is
 *   the time to wake
 * - whether Idle mode starts a conversion, as section 26.6 says
 * - in which cycle after a change of AIN1, and of ADC0 by ACME, ACO and ACI
 *   follow it (section 25.2.2: "a delay of 1 - 2 clock cycles")
 * - what ACSR reads with ACD set, and whether setting or clearing ACD sets
 *   ACI
 * - last, what the ADC Noise Reduction mode does with ADIE clear and with
 *   ADATE set, and what ADSC does with ADEN clear
 *
 * A test to run on an Arduino Mega 2560, with nothing connected to A0 (PF0)
 * and pin 5 (PE3) but USB. The chip drives both itself: they are AIN1 and
 * ADC0. AIN0 is PE2, which the board has no pin for, so the comparator
 * compares the bandgap reference with them. The ADC converts its GND
 * channel. Run it with:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:analog.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud. The ADC's times count from the write of
 * ADCSRA, or the SLEEP, to the handler's read of Timer/Counter1, so they
 * include the vector's JMP and the handler's prologue, which are the same on
 * the chip and in a model.
 */
#include "arduino.h"

#include <avr/sleep.h>
#include <util/delay.h>

#define ADPS_16 (_BV(ADPS2))
#define ADPS_128 (_BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0))

/* AVCC as the reference, and the GND channel. */
#define GND_CHANNEL (_BV(REFS0) | 0x1F)

/* Timer/Counter1 as the ADC's handler read it, for up to four conversions. */
static volatile uint16_t stamps[4];
static volatile uint8_t stamped;

ISR(ADC_vect)
{
    uint16_t now = TCNT1;
    if (stamped < 4)
        stamps[stamped++] = now;
}

/* Wakes the chip from Idle mode, if the ADC does not. */
ISR(TIMER1_COMPA_vect)
{
    TIMSK1 = 0;
}

/* Wakes the chip from the ADC Noise Reduction mode, if the ADC does not. */
ISR(WDT_vect) {}

/* Switch the ADC off, and clear ADIF, which would call the handler as soon
 * as ADIE is set again. */
static void stop_adc(void)
{
    ADCSRA = _BV(ADIF);
}

/* Forget the stamps. */
static void unstamp(void)
{
    stamped = 0;
    for (uint8_t i = 0; i < 4; i++)
        stamps[i] = 0;
}

/* Write `value` to ADCSRA, and run NOPs with interrupts on for `blocks`
 * times 256 cycles. Returns Timer/Counter1 as at the write. A handler that
 * comes in the loop's RJMP may come a cycle late, which it does on the
 * chip as in a model. */
__attribute__((noinline)) static uint16_t start(uint8_t value, uint8_t blocks)
{
    uint16_t a;
    asm volatile("lds %A[a], %[l]\n\t"
                 "lds %B[a], %[h]\n\t"
                 "sts %[adcsra], %[value]\n\t"
                 "sei\n"
                 "1:\n\t"
                 ".rept 252\n\tnop\n\t.endr\n\t"
                 "dec %[blocks]\n\t"
                 "breq 2f\n\t"
                 "rjmp 1b\n"
                 "2:\n\t"
                 "cli"
                 : [a] "=&r"(a), [blocks] "+r"(blocks)
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H)),
                   [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)), [value] "r"(value)
                 : "memory");
    /* The read of TCNT1L is 4 cycles before the write. */
    return a + 4;
}

/* Write ADEN, then `delay` cycles later ADEN, ADSC and ADIE, at clk / 16.
 * Returns the cycles from the second write to the handler. */
#define ADSC_AFTER(name, extra)                                                \
    __attribute__((noinline)) static uint16_t name(uint8_t loops)              \
    {                                                                          \
        uint16_t a;                                                            \
        unstamp();                                                             \
        stop_adc();                                                            \
        asm volatile("sts %[adcsra], %[enable]\n\t"                            \
                     "1:\n\t"                                                  \
                     "dec %[loops]\n\t"                                        \
                     "brne 1b\n\t" extra "\n\t"                                \
                     "lds %A[a], %[l]\n\t"                                     \
                     "lds %B[a], %[h]\n\t"                                     \
                     "sts %[adcsra], %[convert]\n\t"                           \
                     "sei\n\t"                                                 \
                     ".rept 700\n\tnop\n\t.endr\n\t"                           \
                     "cli"                                                     \
                     : [a] "=&r"(a), [loops] "+r"(loops)                       \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT1H)),                         \
                       [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)),                    \
                       [enable] "r"((uint8_t)(_BV(ADEN) | ADPS_16)),           \
                       [convert] "r"(                                          \
                           (uint8_t)(_BV(ADEN) | _BV(ADSC) | _BV(ADIE) | ADPS_16)) \
                     : "memory");                                              \
        return stamps[0] - (a + 4);                                            \
    }

/* From one STS to the next: 2 for the first, 3 per loop less 1, the extra
 * NOPs and 4 for the LDS. */
ADSC_AFTER(adsc_after_0, "")
ADSC_AFTER(adsc_after_1, "nop")
ADSC_AFTER(adsc_after_2, "nop\n\tnop")

static uint16_t adsc_after(uint8_t delay)
{
    /* delay = 2 + 3 * loops - 1 + extra + 4, from 8. */
    uint8_t loops = (delay - 5) / 3, extra = (delay - 5) % 3;
    switch (extra) {
    case 0:
        return adsc_after_0(loops);
    case 1:
        return adsc_after_1(loops);
    default:
        return adsc_after_2(loops);
    }
}

/* Sleep in `mode`, with interrupts on, and return Timer/Counter1 as at the
 * SLEEP. */
static uint16_t sleep_in(uint8_t mode)
{
    uint16_t a;
    SMCR = mode | _BV(SE);
    asm volatile("lds %A[a], %[l]\n\t"
                 "lds %B[a], %[h]\n\t"
                 "sei\n\t"
                 "sleep\n\t"
                 "cli"
                 : [a] "=&r"(a)
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H))
                 : "memory");
    SMCR = 0;
    /* The read of TCNT1L is 5 cycles before the SLEEP. */
    return a + 5;
}

/* ACSR in each of the 8 cycles after `edge` changes the input. */
#define AFTER(name, edge)                                                      \
    static void name(uint8_t acsr[8])                                          \
    {                                                                          \
        asm volatile(edge "\n\t"                                               \
                     "in r18, %[acsr]\n\t"                                     \
                     "in r19, %[acsr]\n\t"                                     \
                     "in r20, %[acsr]\n\t"                                     \
                     "in r21, %[acsr]\n\t"                                     \
                     "in r22, %[acsr]\n\t"                                     \
                     "in r23, %[acsr]\n\t"                                     \
                     "in r24, %[acsr]\n\t"                                     \
                     "in r25, %[acsr]\n\t"                                     \
                     "st Z+, r18\n\tst Z+, r19\n\tst Z+, r20\n\tst Z+, r21\n\t"   \
                     "st Z+, r22\n\tst Z+, r23\n\tst Z+, r24\n\tst Z+, r25"     \
                     : "+z"(acsr)                                              \
                     : [acsr] "I"(_SFR_IO_ADDR(ACSR)),                         \
                       [porte] "I"(_SFR_IO_ADDR(PORTE)),                       \
                       [portf] "I"(_SFR_IO_ADDR(PORTF))                        \
                     : "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", \
                       "memory");                                              \
    }

AFTER(after_ain1_rises, "sbi %[porte], 3")
AFTER(after_ain1_falls, "cbi %[porte], 3")
AFTER(after_adc0_rises, "sbi %[portf], 0")
AFTER(after_adc0_falls, "cbi %[portf], 0")

/* ACO and ACI in each read, as `1` and `-`. */
static void print_reads(const char *what, const uint8_t acsr[8])
{
    fprintf(&serial, "%s: ACO ", what);
    for (uint8_t i = 0; i < 8; i++)
        fputc(bit_is_set(acsr[i], ACO) ? '1' : '-', &serial);
    fputs(" ACI ", &serial);
    for (uint8_t i = 0; i < 8; i++)
        fputc(bit_is_set(acsr[i], ACI) ? '1' : '-', &serial);
    fputc('\n', &serial);
}

int main(void)
{
    set_up();
    cli();
    /* No overflow interrupt, which would come before the ones timed here. */
    TIMSK1 = 0;
    ADMUX = GND_CHANNEL;
    ADCSRB = 0;

    /* The first conversion after ADEN, and the one after it, for each ADPS. */
    uint16_t first[8], next[8], gap[8];
    for (uint8_t adps = 0; adps < 8; adps++) {
        uint8_t convert = _BV(ADEN) | _BV(ADSC) | _BV(ADIE) | adps;
        stop_adc();
        unstamp();
        uint16_t a = start(convert, 14);
        first[adps] = stamps[0] - a;
        unstamp();
        uint16_t b = start(convert, 14);
        next[adps] = stamps[0] - b;
        gap[adps] = b - a;
    }

    /* 16 delays, for each phase of clk / 16. */
    uint16_t after[16];
    for (uint8_t i = 0; i < 16; i++)
        after[i] = adsc_after(8 + i);

    /* Free running, ADTS 0. */
    uint16_t running[2][3];
    for (uint8_t i = 0; i < 2; i++) {
        uint8_t adps = i == 0 ? ADPS_16 : ADPS_128;
        stop_adc();
        unstamp();
        start(_BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADIE) | adps, 40);
        stop_adc();
        for (uint8_t n = 0; n < 3; n++)
            running[i][n] = stamps[n + 1] - stamps[n];
    }

    /* The ADC Noise Reduction mode, past the first conversion. */
    stop_adc();
    unstamp();
    start(_BV(ADEN) | _BV(ADSC) | _BV(ADIE) | ADPS_16, 3);
    unstamp();
    uint16_t slept = sleep_in(SLEEP_MODE_ADC);
    uint16_t noise_reduction = stamped ? stamps[0] - slept : 0;

    /* Idle mode, with Timer/Counter1's compare match to wake from it. */
    unstamp();
    OCR1A = TCNT1 + 2000;
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);
    slept = sleep_in(SLEEP_MODE_IDLE);
    TIMSK1 = 0;
    uint8_t idle_stamped = stamped;
    uint16_t idle = stamped ? stamps[0] - slept : 0;
    stop_adc();

    /* The comparator: the bandgap against AIN1, which the chip drives. With
     * the Arduino's fuses the brown-out detector keeps the bandgap on. */
    uint8_t ain1_rises[8], ain1_falls[8], adc0_rises[8], adc0_falls[8];
    PORTE &= ~_BV(3);
    DDRE |= _BV(3);
    ACSR = _BV(ACBG) | _BV(ACI);
    _delay_ms(1);
    ACSR = _BV(ACBG) | _BV(ACI);
    after_ain1_rises(ain1_rises);
    ACSR = _BV(ACBG) | _BV(ACI);
    after_ain1_falls(ain1_falls);

    /* ACME, with ADEN clear: ADC0 is the negative input. */
    PORTF &= ~_BV(0);
    DDRF |= _BV(0);
    ADMUX = _BV(REFS0);
    ADCSRB = _BV(ACME);
    _delay_ms(1);
    ACSR = _BV(ACBG) | _BV(ACI);
    after_adc0_rises(adc0_rises);
    ACSR = _BV(ACBG) | _BV(ACI);
    after_adc0_falls(adc0_falls);
    ADCSRB = 0;
    ADMUX = GND_CHANNEL;

    /* ACD, with AIN1 low and so ACO set. */
    ACSR = _BV(ACBG) | _BV(ACI);
    _delay_ms(1);
    uint8_t before_acd = ACSR;
    ACSR = _BV(ACD) | _BV(ACBG);
    uint8_t with_acd = ACSR;
    _delay_ms(1);
    uint8_t later_with_acd = ACSR;
    ACSR = _BV(ACBG);
    _delay_ms(1);
    uint8_t after_acd = ACSR;
    ACSR = _BV(ACD) | _BV(ACI);
    DDRE &= ~_BV(3);
    DDRF &= ~_BV(0);

    sei();
    fputs("ATmega2560 ADC and analog comparator (cycles)\n", &serial);
    for (uint8_t adps = 0; adps < 8; adps++)
        fprintf(&serial, "ADPS %u: first conversion %u, one started %u cycles after it %u\n",
                adps, first[adps], gap[adps], next[adps]);
    for (uint8_t i = 0; i < 16; i++)
        fprintf(&serial, "ADSC %u cycles after ADEN, ADPS 4: %u\n", 8 + i, after[i]);
    for (uint8_t i = 0; i < 2; i++)
        fprintf(&serial, "free running, ADPS %u: %u %u %u\n", i == 0 ? 4 : 7, running[i][0],
                running[i][1], running[i][2]);
    fprintf(&serial, "ADC Noise Reduction mode, ADPS 4: %u\n", noise_reduction);
    fprintf(&serial, "Idle mode starts a conversion: %s %u\n", idle_stamped ? "yes" : "no", idle);
    print_reads("AIN1 rises", ain1_rises);
    print_reads("AIN1 falls", ain1_falls);
    print_reads("ADC0 rises", adc0_rises);
    print_reads("ADC0 falls", adc0_falls);
    fprintf(&serial, "ACSR before ACD: %02X\n", before_acd);
    fprintf(&serial, "ACSR as ACD is set: %02X\n", with_acd);
    fprintf(&serial, "ACSR 1 ms later: %02X\n", later_with_acd);
    fprintf(&serial, "ACSR 1 ms after ACD is cleared: %02X\n", after_acd);
    flush();

    /* Last, as a model may not have them. The watchdog's interrupt, after
     * 16 ms, wakes the chip if the ADC does not. */
    cli();
    stop_adc();
    unstamp();
    start(_BV(ADEN) | _BV(ADSC) | ADPS_16, 3);
    ADCSRA = _BV(ADEN) | _BV(ADIF) | ADPS_16;
    watchdog(_BV(WDIE));
    sleep_in(SLEEP_MODE_ADC);
    stop();
    fprintf(&serial, "ADC Noise Reduction mode with ADIE clear: ADCSRA %02X\n", ADCSRA);
    flush();

    cli();
    stop_adc();
    unstamp();
    start(_BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADIE) | ADPS_16, 3);
    unstamp();
    slept = sleep_in(SLEEP_MODE_ADC);
    stop_adc();
    fprintf(&serial, "ADC Noise Reduction mode with ADATE set: %s %u\n", stamped ? "yes" : "no",
            stamped ? stamps[0] - slept : 0);
    flush();

    cli();
    stop_adc();
    ADCSRA = _BV(ADSC) | ADPS_16;
    uint8_t adsc_without_aden = ADCSRA;
    unstamp();
    start(_BV(ADEN) | _BV(ADIE) | ADPS_16, 3);
    stop_adc();
    sei();
    fprintf(&serial, "ADCSRA after ADSC with ADEN clear: %02X\n", adsc_without_aden);
    fprintf(&serial, "and then ADEN starts a conversion: %s\n", stamped ? "yes" : "no");
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
