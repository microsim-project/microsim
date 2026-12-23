/*
 * Measures when the CPU of an ATmega2560 reads the end of the ADC's first
 * conversion since ADEN in ADCSRA: in which cycle ADIF reads as set, and
 * ADSC as clear. The datasheet (DS40002211A) has the first conversion take
 * 25 cycles of the ADC's clock (table 26-1), but not when the CPU sees it
 * end. The handler of the ADC's interrupt has already been timed
 * (`analog.c`).
 *
 * The write of ADCSRA that sets ADEN and ADSC is followed by a delay of a
 * fixed number of cycles, then by 16 reads of ADCSRA with LDS, one every 2
 * cycles. A second run, a cycle later, takes the cycles in between. So each
 * conversion gives 32 cycles of ADCSRA in a row, from about 3250 cycles
 * after the write, at ADPS 7. That is done for a single ended
 * conversion of GND and for a differential one of ADC1 against ADC1.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB. Run
 * it with:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:adif.elf:e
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

/* The iterations of the delay loop between the write and the reads. */
#define DELAY 812

/* Start the first conversion since ADEN with `admux`, and read ADCSRA into
 * `reads` 16 times, every 2 cycles, a cycle later if `late`. */
static void run(uint8_t admux, uint8_t late, uint8_t reads[16])
{
    ADCSRA = _BV(ADIF);
    ADMUX = admux;
    ADCSRB = 0;
    uint8_t value = _BV(ADEN) | _BV(ADSC) | ADPS_128;
    uint16_t delay = DELAY;
    /* CPSE skips the RJMP in 2 cycles if `late` is 0, and takes 3 with the
     * RJMP otherwise. */
    asm volatile("sts %[adcsra], %[value]\n\t"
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
                 : [adcsra] "n"(_SFR_MEM_ADDR(ADCSRA)), [value] "r"(value),
                   [late] "r"(late)
                 : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
                   "r13", "r14", "r15", "r16", "r17", "memory");
}

/* ADIF and ADSC in each of the 32 cycles of `early` and `late`, as `1` and
 * `-`. */
static void print(const char *name, const uint8_t early[16], const uint8_t late[16])
{
    const uint8_t bits[2] = {_BV(ADIF), _BV(ADSC)};
    const char *names[2] = {"ADIF", "ADSC"};
    for (uint8_t b = 0; b < 2; b++) {
        fprintf(&serial, "%s %s ", name, names[b]);
        for (uint8_t i = 0; i < 16; i++) {
            fputc(early[i] & bits[b] ? '1' : '-', &serial);
            fputc(late[i] & bits[b] ? '1' : '-', &serial);
        }
        fputc('\n', &serial);
    }
}

int main(void)
{
    set_up();
    fputs("ATmega2560 ADCSRA in 32 cycles at the end of the first conversion, ADPS 7\n",
          &serial);
    flush();
    const uint8_t admux[2] = {SINGLE_ENDED, DIFFERENTIAL};
    const char *names[2] = {"single ended", "differential"};
    for (uint8_t kind = 0; kind < 2; kind++) {
        uint8_t early[16], late[16];
        cli();
        run(admux[kind], 0, early);
        run(admux[kind], 1, late);
        ADCSRA = _BV(ADIF);
        sei();
        print(names[kind], early, late);
        flush();
    }
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
