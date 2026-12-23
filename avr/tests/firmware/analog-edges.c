/*
 * Measures more of what the ATmega2560's datasheet (DS40002211A) leaves open
 * about the analog comparator and the ADC, with Timer/Counter1 counting the
 * CPU's cycles:
 *
 * - when Timer/Counter1 captures an edge of ICP1, and with ACIC one of ACO,
 *   as TCNT1 at the edge's SBI against ICR1, with ACSR read in each cycle
 *   after the edge to show when ACO follows it (section 17.6.1: both are
 *   "sampled using the same technique as for the Tn pin")
 *   whether setting ACIC with ICP1 and ACO at different levels captures
 *   (section 17.6.1: "changing trigger source can trigger a capture"), and
 *   whether an edge of ICP1 captures with ACIC set
 * - last, as a model may fault on them, one at a time:
 *   - how long a differential conversion takes that is started at each of 16
 *     phases of two ADC clock cycles after ADEN, past the first conversion
 *     (section 26.4.1: 13 or 14 ADC clock cycles, as CKADC2 is low or high),
 *     and the period of free running differential conversions (section
 *     26.4.1 has 14 cycles, table 26-6 has free running mode "cannot be used
 *     for differential channels")
 *   - what PINK reads of PK0 with ADC8D set in DIDR2, with PCINT16 set in
 *     PCMSK2 and with PCIE2 too (section 26.8.7: "will always read as zero",
 *     DS40002061B tables 14-7 and 14-8: an enabled pin change interrupt keeps
 *     the digital input on), and whether a change of PK0 or of ADC8D then
 *     sets PCIF2
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB. The
 * chip drives PD4 (ICP1), PE3 (AIN1, pin 5) and PK0 (A8) itself as outputs:
 * section 17.6.1 has "An input capture can be triggered by software by
 * controlling the port of the ICPn pin". The comparator compares the bandgap
 * reference with AIN1. The differential conversions are of ADC1 against
 * itself, which is enough to time them. Run it with:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:analog-edges.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud.
 */
#include "arduino.h"

#include <util/delay.h>

#define ADPS_128 (_BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0))

/* AVCC as the reference, and ADC1 against ADC1, gain 1 (table 26-4). */
#define DIFFERENTIAL (_BV(REFS0) | 0x11)

/* Timer/Counter1 as the ADC's handler read it, for up to four conversions. */
static volatile uint16_t stamps[4];
static volatile uint8_t stamped;

ISR(ADC_vect)
{
    uint16_t now = TCNT1;
    if (stamped < 4)
        stamps[stamped++] = now;
}

static void stop_adc(void)
{
    ADCSRA = _BV(ADIF);
}

static void unstamp(void)
{
    stamped = 0;
    for (uint8_t i = 0; i < 4; i++)
        stamps[i] = 0;
}

/* Write `value` to ADCSRA, and run NOPs with interrupts on for `blocks`
 * times 256 cycles. Returns Timer/Counter1 as at the write. */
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

/* Timer/Counter1 as read just before `edge`, an SBI or CBI, then ACSR in
 * each of the 8 cycles after it. */
#define EDGE(name, edge)                                                       \
    __attribute__((noinline)) static uint16_t name(uint8_t acsr[8])            \
    {                                                                          \
        uint16_t a;                                                            \
        asm volatile("lds %A[a], %[l]\n\t"                                     \
                     "lds %B[a], %[h]\n\t" edge "\n\t"                         \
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
                     : [a] "=&r"(a), "+z"(acsr)                                \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT1H)),                         \
                       [acsr] "I"(_SFR_IO_ADDR(ACSR)),                         \
                       [portd] "I"(_SFR_IO_ADDR(PORTD)),                       \
                       [porte] "I"(_SFR_IO_ADDR(PORTE))                        \
                     : "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", \
                       "memory");                                              \
        return a;                                                              \
    }

EDGE(icp1_rises, "sbi %[portd], 4")
EDGE(ain1_rises, "sbi %[porte], 3")

/* ACO in each read, as `1` and `-`. */
static void print_aco(const uint8_t acsr[8])
{
    for (uint8_t i = 0; i < 8; i++)
        fputc(bit_is_set(acsr[i], ACO) ? '1' : '-', &serial);
}

/* ICF1 as `yes` or `no`, a few cycles after whatever might have set it. */
static const char *icf1(void)
{
    _delay_us(1);
    return bit_is_set(TIFR1, ICF1) ? "yes" : "no";
}

/* After a first differential conversion since ADEN, the cycles from ADEN to
 * the start of another, about `delay`, and how long that one takes. */
static void differential_after(uint16_t delay, uint16_t *after, uint16_t *took)
{
    stop_adc();
    unstamp();
    uint16_t enabled = start(_BV(ADEN) | _BV(ADSC) | ADPS_128, 1);
    loop_until_bit_is_set(ADCSRA, ADIF);
    ADCSRA = _BV(ADEN) | _BV(ADIF) | ADPS_128;
    while ((uint16_t)(TCNT1 - enabled) < delay)
        ;
    uint16_t started = start(_BV(ADEN) | _BV(ADSC) | _BV(ADIE) | ADPS_128, 8);
    *after = started - enabled;
    *took = stamped ? stamps[0] - started : 0;
}

int main(void)
{
    set_up();
    cli();
    /* No overflow interrupt, which would come before the ones timed here. */
    TIMSK1 = 0;

    /* ICP1, which the port drives, rising. */
    uint8_t reads[8];
    PORTD &= ~_BV(4);
    DDRD |= _BV(4);
    TCCR1B = _BV(ICES1) | _BV(CS10);
    _delay_us(1);
    TIFR1 = _BV(ICF1);
    uint16_t edge = icp1_rises(reads);
    uint16_t icp1 = ICR1 - edge;
    const char *icp1_captured = icf1();

    /* ACO, falling as AIN1 rises past the bandgap, with ACIC. With the
     * Arduino's fuses the brown-out detector keeps the bandgap on. */
    uint8_t aco[8];
    PORTE &= ~_BV(3);
    DDRE |= _BV(3);
    TCCR1B = _BV(CS10);
    ACSR = _BV(ACBG) | _BV(ACI) | _BV(ACIC);
    _delay_ms(1);
    TIFR1 = _BV(ICF1);
    edge = ain1_rises(aco);
    uint16_t acic = ICR1 - edge;
    const char *acic_captured = icf1();

    /* With ACIC, an edge of ICP1: PD4 falls, which ICES1 clear would take. */
    TIFR1 = _BV(ICF1);
    PORTD &= ~_BV(4);
    const char *icp1_with_acic = icf1();

    /* Setting ACIC with ICP1 high and ACO low, a falling edge, for ICES1
     * clear and set. */
    const char *switched[2];
    PORTD |= _BV(4);
    for (uint8_t ices = 0; ices < 2; ices++) {
        ACSR = _BV(ACBG) | _BV(ACI);
        TCCR1B = (ices ? _BV(ICES1) : 0) | _BV(CS10);
        _delay_us(10);
        TIFR1 = _BV(ICF1);
        ACSR = _BV(ACBG) | _BV(ACI) | _BV(ACIC);
        switched[ices] = icf1();
    }
    ACSR = _BV(ACD) | _BV(ACI);
    TCCR1B = _BV(CS10);
    DDRD &= ~_BV(4);
    DDRE &= ~_BV(3);
    PORTD &= ~_BV(4);
    PORTE &= ~_BV(3);

    sei();
    fputs("ATmega2560 input capture, CKADC2 and DIDR (cycles)\n", &serial);
    fprintf(&serial, "ICP1 rises: ICR1 %u after, ICF1 %s\n", icp1, icp1_captured);
    fputs("AIN1 rises with ACIC: ACO ", &serial);
    print_aco(aco);
    fprintf(&serial, ", ICR1 %u after, ICF1 %s\n", acic, acic_captured);
    fprintf(&serial, "ICP1 falls with ACIC: ICF1 %s\n", icp1_with_acic);
    fprintf(&serial, "ACIC set, ICP1 high, ACO low, ICES1 0: ICF1 %s\n", switched[0]);
    fprintf(&serial, "ACIC set, ICP1 high, ACO low, ICES1 1: ICF1 %s\n", switched[1]);
    flush();

    /* Last, one at a time, as a model may fault on them. */
    cli();
    ADMUX = DIFFERENTIAL;
    ADCSRB = 0;
    for (uint8_t phase = 0; phase < 16; phase++) {
        uint16_t after, took;
        differential_after(3600 + 16 * phase, &after, &took);
        sei();
        fprintf(&serial, "differential, ADPS 7, ADSC %u cycles after ADEN: %u\n", after, took);
        flush();
        cli();
    }

    stop_adc();
    unstamp();
    start(_BV(ADEN) | _BV(ADSC) | _BV(ADATE) | _BV(ADIE) | ADPS_128, 40);
    stop_adc();
    sei();
    fprintf(&serial, "free running differential, ADPS 7: %u %u %u\n", stamps[1] - stamps[0],
            stamps[2] - stamps[1], stamps[3] - stamps[2]);
    flush();

    /* PK0 driven high by its port, ADC8D, then PCINT16, then PCIE2, with
     * interrupts off so that PCIF2 stays to be read. */
    cli();
    PORTK |= _BV(0);
    DDRK |= _BV(0);
    PCICR = 0;
    PCMSK2 = 0;
    PCIFR = _BV(PCIF2);
    DIDR2 = _BV(ADC8D);
    _delay_us(1);
    uint8_t didr = PINK & 1, flag_didr = PCIFR & _BV(PCIF2);
    PCMSK2 = _BV(PCINT16);
    _delay_us(1);
    uint8_t masked = PINK & 1;
    PCICR = _BV(PCIE2);
    _delay_us(1);
    uint8_t enabled = PINK & 1;
    PCIFR = _BV(PCIF2);
    PORTK &= ~_BV(0);
    _delay_us(1);
    uint8_t falls = PCIFR & _BV(PCIF2);
    PORTK |= _BV(0);
    _delay_us(1);
    PCIFR = _BV(PCIF2);
    DIDR2 = 0;
    _delay_us(1);
    uint8_t cleared = PCIFR & _BV(PCIF2);
    PCIFR = _BV(PCIF2);
    DIDR2 = _BV(ADC8D);
    _delay_us(1);
    uint8_t set_again = PCIFR & _BV(PCIF2);
    PCICR = 0;
    PCIFR = _BV(PCIF2);
    DIDR2 = 0;
    _delay_us(1);
    uint8_t cleared_masked = PCIFR & _BV(PCIF2);
    PCIFR = _BV(PCIF2);
    DIDR2 = _BV(ADC8D);
    _delay_us(1);
    uint8_t set_masked = PCIFR & _BV(PCIF2);
    PCMSK2 = 0;
    DIDR2 = 0;
    DDRK &= ~_BV(0);
    PORTK &= ~_BV(0);
    PCIFR = _BV(PCIF2);
    sei();
    fprintf(&serial, "PK0 high, ADC8D: PINK0 %u, PCIF2 %u\n", didr, !!flag_didr);
    fprintf(&serial, "and PCINT16: PINK0 %u\n", masked);
    fprintf(&serial, "and PCIE2: PINK0 %u\n", enabled);
    fprintf(&serial, "PK0 falls: PCIF2 %u\n", !!falls);
    fprintf(&serial, "ADC8D cleared, PK0 high, PCIE2: PCIF2 %u\n", !!cleared);
    fprintf(&serial, "ADC8D set, PK0 high, PCIE2: PCIF2 %u\n", !!set_again);
    fprintf(&serial, "ADC8D cleared, PK0 high, PCIE2 clear: PCIF2 %u\n", !!cleared_masked);
    fprintf(&serial, "ADC8D set, PK0 high, PCIE2 clear: PCIF2 %u\n", !!set_masked);
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
