/*
 * Measures what the datasheet leaves open about the ATmega2560's watchdog
 * (DS40002211A section 12.4): its oscillator's frequency, when its count
 * starts from zero, and what the timed sequence allows.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:watchdog.elf:e
 *   python3 arduino.py /dev/ttyACM0 --reset
 *
 * It writes on USART0 at 4800 baud, and starts over at any character but `r`.
 *
 * `r`, which arduino.py sends with --reset, has the watchdog reset the chip
 * eight times. The boot loader of an old Arduino Mega does not stop the
 * watchdog, so that the chip resets for ever, with the LED flashing: pull the
 * USB cable to end that. The first part never resets the chip.
 *
 * Times are in cycles of the CPU, whose 16 MHz come from a resonator that may
 * be 0.5% off.
 */
#include "arduino.h"

#define OSC_CYCLES 2048UL
/* The handlers' stamps are all late by the same time, which drops out of the
 * differences. */
static volatile uint32_t stamp;
static volatile uint8_t count, in_handler;

ISR(WDT_vect)
{
    in_handler = WDTCSR;
    stamp = cycles_now();
    count++;
}

/* Wait for the next watchdog interrupt, and return when it was. */
static uint32_t next_interrupt(void)
{
    uint8_t before = count;
    while (count == before)
        ;
    uint32_t at;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        at = stamp;
    return at;
}

/* The cycles of the shortest time-out: the mean of 32 in a row. */
static uint32_t period(uint32_t *least, uint32_t *most)
{
    watchdog(_BV(WDIE));
    uint32_t first = next_interrupt(), last = first;
    *least = UINT32_MAX;
    *most = 0;
    for (uint8_t i = 0; i < 32; i++) {
        uint32_t now = next_interrupt(), took = now - last;
        last = now;
        if (took < *least)
            *least = took;
        if (took > *most)
            *most = took;
    }
    stop();
    return (last - first) / 32;
}

/* The time to the first interrupt after the watchdog is enabled, or restarted
 * with WDR, less a whole time-out: 32 times, at different phases of the
 * oscillator. */
static void first_time_out(const char *name, uint8_t restart, uint32_t whole)
{
    int32_t sum = 0, least = INT32_MAX, most = INT32_MIN;
    for (uint8_t i = 0; i < 32; i++) {
        uint32_t start;
        if (restart)
            watchdog(_BV(WDIE));
        wait(MS(5) + i * 211UL);
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            start = cycles_now();
            if (restart)
                asm volatile("wdr");
            else
                watchdog(_BV(WDIE));
        }
        int32_t off = next_interrupt() - start - whole;
        stop();
        sum += off;
        if (off < least)
            least = off;
        if (off > most)
            most = off;
    }
    fprintf(&serial, "  %-7s mean %ld, from %ld to %ld\n", name, sum / 32, least, most);
}

/* Two writes to WDTCSR with cycles between them, from a watchdog that is
 * stopped with a time-out of 0. */
#define SEQUENCE(nops)                                                         \
    asm volatile("sts %[reg], %[first]\n\t"                                    \
                 ".rept " #nops "\n\tnop\n\t.endr\n\t"                         \
                 "sts %[reg], %[second]\n\t"                                   \
                 "nop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\t"      \
                 "lds %[after], %[reg]"                                        \
                 : [after] "=r"(after)                                         \
                 : [reg] "n"(_SFR_MEM_ADDR(WDTCSR)),                           \
                   [first] "r"((uint8_t)(_BV(WDCE) | _BV(WDE))),               \
                   [second] "r"((uint8_t)(_BV(WDIE) | _BV(WDP0))))

static void window(void)
{
    fputs("WDTCSR after 18, then 41 so many cycles later\n", &serial);
    for (uint8_t nops = 0; nops < 6; nops++) {
        uint8_t after = 0;
        cli();
        asm volatile("wdr");
        switch (nops) {
        case 0: SEQUENCE(0); break;
        case 1: SEQUENCE(1); break;
        case 2: SEQUENCE(2); break;
        case 3: SEQUENCE(3); break;
        case 4: SEQUENCE(4); break;
        case 5: SEQUENCE(5); break;
        }
        stop();
        sei();
        fprintf(&serial, "  %u: %02X\n", nops + 2, after);
    }
}

/* Three writes in a row, two cycles apart, and WDTCSR right after them and
 * later. */
static void writes(uint8_t first, uint8_t second, uint8_t third)
{
    uint8_t now, later;
    cli();
    asm volatile("wdr\n\t"
                 "sts %[reg], %[first]\n\t"
                 "sts %[reg], %[second]\n\t"
                 "sts %[reg], %[third]\n\t"
                 "lds %[now], %[reg]\n\t"
                 "nop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\tnop\n\t"
                 "lds %[later], %[reg]"
                 : [now] "=&r"(now), [later] "=&r"(later)
                 : [reg] "n"(_SFR_MEM_ADDR(WDTCSR)), [first] "r"(first), [second] "r"(second),
                   [third] "r"(third));
    stop();
    sei();
    fprintf(&serial, "  %02X %02X %02X: %02X, then %02X\n", first, second, third, now, later);
    flush();
}

/* What a reset leaves alone, in SRAM that neither the boot loader nor this
 * program uses otherwise. */
struct kept {
    uint16_t magic;
    uint8_t trial;
    uint32_t period;
    /* When the interrupt came, and the last time read before the reset, in
     * the low 16 bits. */
    uint16_t interrupt[8], last[8];
};
#define KEPT ((volatile struct kept *)0x1800)
#define MAGIC 0x5AA5

/* Let the watchdog interrupt, and then reset the chip a time-out later, while
 * the time goes to KEPT every 10 cycles. */
static void reset_trial(void)
{
    volatile uint16_t *last = &KEPT->last[KEPT->trial];
    KEPT->magic = MAGIC;
    watchdog(_BV(WDIE) | _BV(WDE));
    uint16_t at = next_interrupt();
    cli();
    KEPT->interrupt[KEPT->trial] = at;
    asm volatile("1:\n\t"
                 "lds r24, %[l]\n\t"
                 "lds r25, %[h]\n\t"
                 "st %a[last], r24\n\t"
                 "std %a[last]+1, r25\n\t"
                 "rjmp 1b"
                 :
                 : [last] "b"(last), [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H))
                 : "r24", "r25");
    __builtin_unreachable();
}

/* Go on with the resets, if one is why the chip has started. */
static void after_reset(void)
{
    if (KEPT->magic != MAGIC)
        return;
    KEPT->magic = 0;
    if (++KEPT->trial < 8)
        reset_trial();
    fputs("reset after the interrupt, less a time-out\n ", &serial);
    for (uint8_t i = 0; i < 8; i++) {
        int16_t off = KEPT->last[i] - KEPT->interrupt[i] - (uint16_t)KEPT->period;
        fprintf(&serial, " %d", off);
    }
    fputs("\nend\n", &serial);
}

static void measure(void)
{
    uint32_t least, most, whole = period(&least, &most);
    fputs("ATmega2560 watchdog (cycles at 16 MHz)\n", &serial);
    fprintf(&serial, "time-out of 2048: mean %lu, from %lu to %lu\n", whole, least, most);
    fprintf(&serial, "oscillator: %lu Hz\n", (uint32_t)(OSC_CYCLES * (uint64_t)F_CPU / whole));

    fputs("first time-out, less a whole one\n", &serial);
    first_time_out("enabled", 0, whole);
    first_time_out("WDR", 1, whole);

    /* 10 ms counted, 4 ms stopped, and no WDR. */
    watchdog(_BV(WDIE));
    wait(MS(10));
    stop();
    wait(MS(4));
    uint32_t start = cycles();
    watchdog(_BV(WDIE));
    uint32_t took = next_interrupt() - start;
    stop();
    fprintf(&serial, "enabled again after 10 ms: %lu\n", took);

    /* 40 ms of 64 ms counted, and then a time-out of 16 ms. */
    asm volatile("wdr");
    watchdog(_BV(WDIE) | _BV(WDP1));
    wait(MS(40));
    start = cycles();
    watchdog(_BV(WDIE));
    uint32_t first = next_interrupt(), second = next_interrupt();
    stop();
    fprintf(&serial, "shortened after 40 ms: %lu, then %lu\n", first - start, second - first);

    watchdog(_BV(WDIE));
    next_interrupt();
    uint8_t inside = in_handler, after = WDTCSR;
    stop();
    fprintf(&serial, "40 in the handler: %02X, after it: %02X\n", inside, after);
    watchdog(_BV(WDIE) | _BV(WDE));
    next_interrupt();
    inside = in_handler, after = WDTCSR;
    asm volatile("wdr");
    stop();
    fprintf(&serial, "48 in the handler: %02X, after it: %02X\n", inside, after);

    window();

    fputs("WDTCSR after three writes, 2 cycles apart\n", &serial);
    writes(0x18, 0x00, 0x00);
    /* The simulator does not model a change with WDCE set, as from here on. */
    writes(0x19, 0x19, 0x19);
    writes(0x18, 0x18, 0x41);
    writes(0x18, 0x11, 0x11);
    writes(0x18, 0x19, 0x08);
    writes(0x18, 0x10, 0x10);
    writes(0x18, 0x11, 0x42);
    KEPT->period = whole;
    KEPT->trial = 0;
}

int main(void)
{
    set_up();
    sei();
    after_reset();
    for (;;) {
        KEPT->magic = 0;
        measure();
        /* The answer may come before the end of the line is out. */
        UCSR0B |= _BV(RXEN0);
        fputs("done\n", &serial);
        loop_until_bit_is_set(UCSR0A, RXC0);
        uint8_t key = UDR0;
        UCSR0B &= ~_BV(RXEN0);
        if (key == 'r')
            reset_trial();
    }
}
