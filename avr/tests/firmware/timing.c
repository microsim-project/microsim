/*
 * Measures timings that the ATmega2560's datasheet (DS40002211A) leaves open,
 * with Timer/Counter1 counting the CPU's cycles:
 *
 * - how many cycles SPM takes from the application section, where it does
 *   nothing (section 29.2.1, DS40002198B section 6.112)
 * - how many NOPs after the write of SPMCSR an LPM still reads the fuses
 *   (section 29.6.9: "within three CPU cycles"), the fuses, lock bits and
 *   signature it reads, and whether SPMCSR clears after the read
 * - how long an EEPROM read halts the CPU (section 8.6.3: four cycles)
 * - how many cycles after a compare match of Timer/Counter1 its handler
 *   runs, after INT4 sees a rising edge, and after PCINT0 sees a change,
 *   the edges driven by the chip itself on PE4 and PB0
 * - how many NOPs between the writes of CLKPR the timed sequence allows
 *   (section 10.12.2: "within four cycles")
 * - whether Timer/Counter2's prescaler runs from reset, or starts as the
 *   clock is selected (section 20.10)
 * - the RC oscillator's calibration byte in the signature row, and OSCCAL
 *
 * A test to run on an Arduino Mega 2560, with nothing connected to pins 2
 * (PE4) and 53 (PB0) but USB:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:timing.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud. The interrupt latencies count to the
 * handler's read of Timer/Counter1, so they include the vector's JMP and the
 * handler's PUSH, which are the same on the chip and in a model.
 *
 * Not measured here: how long SPM takes when it acts, which needs a program
 * in the boot loader section and so an ISP programmer, and the TWI's
 * timings, which need a logic analyser.
 */
#include "arduino.h"

/* The cycles that `op` takes, with Timer/Counter1 read before and after. */
#define TIMED(name, setup, op)                                                 \
    static uint16_t name(void)                                                 \
    {                                                                          \
        uint16_t a, b;                                                         \
        asm volatile(setup "\n\t"                                              \
                           "lds %A[a], %[l]\n\t"                               \
                           "lds %B[a], %[h]\n\t" op "\n\t"                     \
                           "lds %A[b], %[l]\n\t"                               \
                           "lds %B[b], %[h]"                                   \
                     : [a] "=&r"(a), [b] "=&r"(b)                              \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT1H)),                         \
                       [eecr] "I"(_SFR_IO_ADDR(EECR)), [eere] "I"(EERE)        \
                     : "r16", "r30", "r31", "memory");                         \
        return b - a;                                                          \
    }

TIMED(nothing, "", "")
TIMED(spm_from_application, "ldi r30, 0\n\tldi r31, 0x02", "spm")
TIMED(eeprom_read, "ldi r16, 0\n\tout %[eecr] + 2, r16\n\tout %[eecr] + 3, r16",
      "sbi %[eecr], %[eere]")

/* LPM at Z = `z` after the write of SPMCSR with `command`, and `nops` NOPs
 * between them. */
#define LPM_AFTER(name, nops)                                                  \
    static uint8_t name(uint8_t command, uint16_t z)                           \
    {                                                                          \
        uint8_t value;                                                         \
        asm volatile("out %[spmcsr], %[command]\n\t" nops "\n\t"               \
                     "lpm %[value], Z"                                         \
                     : [value] "=r"(value)                                     \
                     : [spmcsr] "I"(_SFR_IO_ADDR(SPMCSR)),                     \
                       [command] "r"(command), "z"(z));                        \
        return value;                                                          \
    }

LPM_AFTER(lpm_after_0, "")
LPM_AFTER(lpm_after_1, "nop")
LPM_AFTER(lpm_after_2, "nop\n\tnop")
LPM_AFTER(lpm_after_3, "nop\n\tnop\n\tnop")
LPM_AFTER(lpm_after_4, "nop\n\tnop\n\tnop\n\tnop")

#define READ_FUSES (_BV(BLBSET) | _BV(SPMEN))
#define READ_SIGNATURE (_BV(SIGRD) | _BV(SPMEN))

/* CLKPR after the timed sequence to divide the clock by two, with `nops`
 * NOPs between its writes. The clock is undivided again after. */
#define CLKPR_AFTER(name, nops)                                                \
    static uint8_t name(void)                                                  \
    {                                                                          \
        uint8_t value;                                                         \
        asm volatile("ldi r16, 0x80\n\t"                                       \
                     "ldi r17, 0x01\n\t"                                       \
                     "sts %[clkpr], r16\n\t" nops "\n\t"                       \
                     "sts %[clkpr], r17\n\t"                                   \
                     "lds %[value], %[clkpr]\n\t"                              \
                     "sts %[clkpr], r16\n\t"                                   \
                     "sts %[clkpr], __zero_reg__"                              \
                     : [value] "=r"(value)                                     \
                     : [clkpr] "n"(_SFR_MEM_ADDR(CLKPR))                       \
                     : "r16", "r17");                                          \
        return value;                                                          \
    }

CLKPR_AFTER(clkpr_after_0, "")
CLKPR_AFTER(clkpr_after_1, "nop")
CLKPR_AFTER(clkpr_after_2, "nop\n\tnop")
CLKPR_AFTER(clkpr_after_3, "nop\n\tnop\n\tnop")
CLKPR_AFTER(clkpr_after_4, "nop\n\tnop\n\tnop\n\tnop")

/* Timer/Counter1 as the handlers below first read it. */
static volatile uint16_t stamp;

#define STAMP                                                                  \
    asm volatile("push r24\n\t"                                                \
                 "lds r24, %[l]\n\t"                                           \
                 "sts stamp, r24\n\t"                                          \
                 "lds r24, %[h]\n\t"                                           \
                 "sts stamp + 1, r24\n\t"                                      \
                 "pop r24\n\t"                                                 \
                 "reti"                                                        \
                 :                                                             \
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                             \
                   [h] "n"(_SFR_MEM_ADDR(TCNT1H)))

ISR(TIMER1_COMPA_vect, ISR_NAKED) { STAMP; }
ISR(INT4_vect, ISR_NAKED) { STAMP; }
ISR(PCINT0_vect, ISR_NAKED) { STAMP; }

/* Read Timer/Counter1, do `edge`, and wait with NOPs for the handler: the
 * cycles from the end of `edge` to the handler's read. */
#define LATENCY(name, edge)                                                    \
    static uint16_t name(void)                                                 \
    {                                                                          \
        uint16_t a;                                                            \
        asm volatile("lds %A[a], %[l]\n\t"                                     \
                     "lds %B[a], %[h]\n\t" edge "\n\t"                         \
                     "sei\n\t"                                                 \
                     ".rept 40\n\tnop\n\t.endr\n\t"                            \
                     "cli"                                                     \
                     : [a] "=&r"(a)                                            \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT1H)),                         \
                       [porte] "I"(_SFR_IO_ADDR(PORTE)),                       \
                       [pinb] "I"(_SFR_IO_ADDR(PINB))                          \
                     : "memory");                                              \
        /* Counted from the first read's cycle, plus its 4 cycles. */         \
        return stamp - (a + 4);                                                \
    }

LATENCY(int4_latency, "sbi %[porte], 4\n\tnop")
LATENCY(pcint0_latency, "sbi %[pinb], 0\n\tnop")

/* The compare match comes 40 cycles after the first read, past the SEI: the
 * handler's read counts from that. */
static uint16_t compare_latency(void)
{
    uint16_t a;
    asm volatile("lds %A[a], %[l]\n\t"
                 "lds %B[a], %[h]\n\t"
                 : [a] "=&r"(a)
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H)));
    OCR1A = a + 40;
    TIFR1 = _BV(OCF1A);
    TIMSK1 |= _BV(OCIE1A);
    asm volatile("sei\n\t"
                 ".rept 80\n\tnop\n\t.endr\n\t"
                 "cli" ::: "memory");
    TIMSK1 &= ~_BV(OCIE1A);
    return stamp - (a + 40);
}

/* The cycles from selecting clk/1024 for Timer/Counter2 to its first count,
 * after `delay` cycles stopped. A prescaler that runs from reset gives
 * counts that differ with the delay. */
static uint16_t timer2_first_count(uint16_t delay)
{
    TCCR2A = 0;
    TCCR2B = 0;
    TCNT2 = 0;
    uint16_t start = TCNT1;
    while ((uint16_t)(TCNT1 - start) < delay)
        ;
    uint16_t selected = TCNT1;
    TCCR2B = _BV(CS22) | _BV(CS21) | _BV(CS20);
    while (TCNT2 == 0)
        ;
    uint16_t counted = TCNT1;
    TCCR2B = 0;
    return counted - selected;
}

int main(void)
{
    set_up();
    cli();
    /* No overflow interrupt, which would come before the ones timed here. */
    TIMSK1 = 0;
    uint16_t base = nothing();
    uint16_t spm = spm_from_application() - base;
    uint16_t eeprom = eeprom_read() - base;

    uint8_t window[5] = {
        lpm_after_0(READ_FUSES, 3), lpm_after_1(READ_FUSES, 3), lpm_after_2(READ_FUSES, 3),
        lpm_after_3(READ_FUSES, 3), lpm_after_4(READ_FUSES, 3),
    };
    uint8_t flash_3 = lpm_after_4(0, 3);
    uint8_t fuses[4];
    for (uint8_t z = 0; z < 4; z++)
        fuses[z] = lpm_after_0(READ_FUSES, z);
    uint8_t after_read = SPMCSR;
    uint8_t signature[3];
    for (uint8_t i = 0; i < 3; i++)
        signature[i] = lpm_after_0(READ_SIGNATURE, 2 * i);

    uint8_t clkpr[5] = {clkpr_after_0(), clkpr_after_1(), clkpr_after_2(), clkpr_after_3(),
                        clkpr_after_4()};

    DDRE |= _BV(4);
    PORTE &= ~_BV(4);
    EICRB = _BV(ISC41) | _BV(ISC40);
    EIFR = _BV(INTF4);
    EIMSK = _BV(INT4);
    uint16_t int4 = int4_latency();
    EIMSK = 0;
    PORTE &= ~_BV(4);

    DDRB |= _BV(0);
    PCMSK0 = _BV(PCINT0);
    PCIFR = _BV(PCIF0);
    PCICR = _BV(PCIE0);
    uint16_t pcint0 = pcint0_latency();
    PCICR = 0;

    uint16_t compare = compare_latency();

    uint16_t timer2[4];
    for (uint8_t i = 0; i < 4; i++)
        timer2[i] = timer2_first_count(256 * i);

    sei();
    fputs("ATmega2560 timings (cycles)\n", &serial);
    fprintf(&serial, "SPM from the application section: %u\n", spm);
    fprintf(&serial, "EEPROM read (SBI EECR, EERE): %u\n", eeprom);
    for (uint8_t n = 0; n < 5; n++)
        fprintf(&serial, "LPM at Z = 3 after BLBSET and %u NOPs: %02X\n", n, window[n]);
    fprintf(&serial, "flash at 3: %02X\n", flash_3);
    fprintf(&serial, "fuses and lock bits at Z = 0 to 3: %02X %02X %02X %02X\n", fuses[0],
            fuses[1], fuses[2], fuses[3]);
    fprintf(&serial, "SPMCSR after the read: %02X\n", after_read);
    fprintf(&serial, "signature: %02X %02X %02X\n", signature[0], signature[1], signature[2]);
    for (uint8_t n = 0; n < 5; n++)
        fprintf(&serial, "CLKPR after the timed sequence with %u NOPs: %02X\n", n, clkpr[n]);
    fprintf(&serial, "INT4 rising edge to handler: %u\n", int4);
    fprintf(&serial, "PCINT0 change to handler: %u\n", pcint0);
    fprintf(&serial, "compare match to handler: %u\n", compare);
    for (uint8_t i = 0; i < 4; i++)
        fprintf(&serial, "Timer/Counter2's first count after %u cycles stopped: %u\n", 256 * i,
                timer2[i]);
    flush();

    /* Last, as a model may not have them. */
    fprintf(&serial, "calibration byte: %02X\n", lpm_after_0(READ_SIGNATURE, 1));
    fprintf(&serial, "OSCCAL: %02X\n", OSCCAL);
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
