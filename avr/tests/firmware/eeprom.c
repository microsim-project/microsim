/*
 * Measures what the ATmega2560's datasheet (DS40002211A) leaves open about
 * EEPROM writes and the moving of the interrupt vectors, with Timer/Counter1
 * counting the CPU's cycles:
 *
 * - in which cycle after its write EEMPE reads as clear, and up to how many
 *   NOPs after it a write of EEPE still starts a write (section 9.2.1.3:
 *   "after four clock cycles")
 * - how long each programming mode takes (table 9-1: 3.4 ms, 1.8 ms and
 *   1.8 ms, table 8-1: 3.3 ms for a write) and what the byte holds after
 * - what EECR reads after a write of EEPM during a write (section 9.2.1.3:
 *   "While EEPE is set, any write to EEPMn will be ignored")
 * - how many instructions of one cycle run after a write of IVCE before a
 *   pending interrupt (section 14.4.1: "interrupts remain disabled for four
 *   cycles"), and after the write of IVSEL that follows it ("until after the
 *   instruction following the write to IVSEL")
 * - last, one at a time, as a model may fault on them: what a read gives
 *   during a write, what a write of EEDR during a write does to the byte, how
 *   long a write takes that is started again during itself, what a write
 *   without an erase gives that would set a clear bit, and whether a second
 *   write of IVCE while it is set starts its four cycles again
 *
 * The EEPROM Ready interrupt is the pending interrupt: it is requested while
 * EERIE is set and no write is under way.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:eeprom.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud. It writes the EEPROM's bytes from 0x100
 * to 0x107 some 20 times each.
 */
#include "arduino.h"

#define ERASE_AND_WRITE 0
#define ERASE_ONLY _BV(EEPM0)
#define WRITE_ONLY _BV(EEPM1)

#define BASE 0x100

/* Start a write: EEMPE and then EEPE. */
static inline void start(void)
{
    asm volatile("sbi %[eecr], %[eempe]\n\t"
                 "sbi %[eecr], %[eepe]"
                 :
                 : [eecr] "I"(_SFR_IO_ADDR(EECR)), [eempe] "I"(EEMPE), [eepe] "I"(EEPE)
                 : "memory");
}

static void wait_for_write(void)
{
    while (bit_is_set(EECR, EEPE))
        ;
}

static uint8_t read_byte(uint16_t address)
{
    EEAR = address;
    EECR = _BV(EERE);
    return EEDR;
}

/* Start to write `byte` to `address` in `mode`, with interrupts off from
 * EEMPE to EEPE. */
static void start_write(uint8_t mode, uint16_t address, uint8_t byte)
{
    EEAR = address;
    EEDR = byte;
    EECR = mode;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        start();
}

/* The cycles from the start of a write of `byte` to `address` in `mode` to
 * EEPE reading as clear. */
static uint32_t timed_write(uint8_t mode, uint16_t address, uint8_t byte)
{
    uint32_t begun = cycles();
    start_write(mode, address, byte);
    wait_for_write();
    return cycles() - begun;
}

/* EECR `nops` NOPs after the write of EEMPE. */
#define EECR_AFTER(name, nops)                                                 \
    static uint8_t name(void)                                                  \
    {                                                                          \
        uint8_t value;                                                         \
        asm volatile("sbi %[eecr], %[eempe]\n\t" nops "\n\t"                   \
                     "in %[value], %[eecr]"                                    \
                     : [value] "=r"(value)                                     \
                     : [eecr] "I"(_SFR_IO_ADDR(EECR)), [eempe] "I"(EEMPE));    \
        return value;                                                          \
    }

EECR_AFTER(eecr_after_0, "")
EECR_AFTER(eecr_after_1, "nop")
EECR_AFTER(eecr_after_2, "nop\n\tnop")
EECR_AFTER(eecr_after_3, "nop\n\tnop\n\tnop")
EECR_AFTER(eecr_after_4, "nop\n\tnop\n\tnop\n\tnop")

/* EECR just after a write of EEPE `nops` NOPs after the write of EEMPE: EEPE
 * is set if the write started. */
#define EEPE_AFTER(name, nops)                                                 \
    static uint8_t name(void)                                                  \
    {                                                                          \
        uint8_t value;                                                         \
        asm volatile("sbi %[eecr], %[eempe]\n\t" nops "\n\t"                   \
                     "sbi %[eecr], %[eepe]\n\t"                                \
                     "in %[value], %[eecr]"                                    \
                     : [value] "=r"(value)                                     \
                     : [eecr] "I"(_SFR_IO_ADDR(EECR)), [eempe] "I"(EEMPE),     \
                       [eepe] "I"(EEPE)                                        \
                     : "memory");                                              \
        return value;                                                          \
    }

EEPE_AFTER(eepe_after_0, "")
EEPE_AFTER(eepe_after_1, "nop")
EEPE_AFTER(eepe_after_2, "nop\n\tnop")
EEPE_AFTER(eepe_after_3, "nop\n\tnop\n\tnop")
EEPE_AFTER(eepe_after_4, "nop\n\tnop\n\tnop\n\tnop")

/* r20 as the EEPROM Ready handler found it: the count of INCs that ran. */
static volatile uint8_t counted;

ISR(EE_READY_vect, ISR_NAKED)
{
    asm volatile("sts counted, r20\n\t"
                 "cbi %[eecr], %[eerie]\n\t"
                 "reti"
                 :
                 : [eecr] "I"(_SFR_IO_ADDR(EECR)), [eerie] "I"(EERIE));
}

/* With the EEPROM Ready interrupt pending, SEI and `writes`, which write
 * MCUCR from r16 and r17, then INCs of r20 from zero: how many of them run
 * before the handler. 255 if it does not run. */
#define INCS_AFTER(name, writes)                                               \
    static uint8_t name(void)                                                  \
    {                                                                          \
        counted = 255;                                                         \
        asm volatile("cli\n\t"                                                 \
                     "ldi r16, %[ivce]\n\t"                                    \
                     "ldi r17, 0\n\t"                                          \
                     "ldi r20, 0\n\t"                                          \
                     "sbi %[eecr], %[eerie]\n\t"                               \
                     "sei\n\t" writes "\n\t"                                   \
                     ".rept 12\n\tinc r20\n\t.endr\n\t"                        \
                     "cli"                                                     \
                     :                                                         \
                     : [eecr] "I"(_SFR_IO_ADDR(EECR)), [eerie] "I"(EERIE),     \
                       [mcucr] "I"(_SFR_IO_ADDR(MCUCR)), [ivce] "M"(_BV(IVCE)) \
                     : "r16", "r17", "r20", "memory");                         \
        EECR = 0;                                                              \
        sei();                                                                 \
        return counted;                                                        \
    }

INCS_AFTER(incs_after_ivce, "out %[mcucr], r16")
INCS_AFTER(incs_after_ivsel, "out %[mcucr], r16\n\tout %[mcucr], r17")
INCS_AFTER(incs_after_ivce_twice, "out %[mcucr], r16\n\tnop\n\tout %[mcucr], r16")

int main(void)
{
    set_up();
    sei();
    fputs("ATmega2560 EEPROM writes and IVCE (cycles)\n", &serial);

    for (uint8_t n = 0; n < 5; n++) {
        uint8_t (*const after[5])(void) = {eecr_after_0, eecr_after_1, eecr_after_2,
                                           eecr_after_3, eecr_after_4};
        uint8_t value;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            value = after[n]();
        fprintf(&serial, "EECR after EEMPE and %u NOPs: %02X\n", n, value);
    }

    for (uint8_t n = 0; n < 5; n++) {
        uint8_t (*const after[5])(void) = {eepe_after_0, eepe_after_1, eepe_after_2,
                                           eepe_after_3, eepe_after_4};
        EEAR = BASE;
        EECR = ERASE_ONLY;
        uint8_t value;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            value = after[n]();
        wait_for_write();
        fprintf(&serial, "EECR after EEPE %u NOPs after EEMPE: %02X\n", n, value);
    }

    uint32_t both = timed_write(ERASE_AND_WRITE, BASE + 1, 0x5A);
    uint8_t written = read_byte(BASE + 1);
    uint32_t erase = timed_write(ERASE_ONLY, BASE + 1, 0x00);
    uint8_t erased = read_byte(BASE + 1);
    uint32_t write = timed_write(WRITE_ONLY, BASE + 1, 0xA5);
    uint8_t only = read_byte(BASE + 1);
    fprintf(&serial, "erase and write: %lu, then %02X\n", both, written);
    fprintf(&serial, "erase only: %lu, then %02X\n", erase, erased);
    fprintf(&serial, "write only: %lu, then %02X\n", write, only);

    start_write(ERASE_AND_WRITE, BASE + 2, 0x11);
    EECR = ERASE_ONLY | WRITE_ONLY;
    uint8_t eecr = EECR;
    wait_for_write();
    fprintf(&serial, "EECR after a write of EEPM during a write: %02X, then %02X\n", eecr,
            read_byte(BASE + 2));

    fprintf(&serial, "after IVCE: %u\n", incs_after_ivce());
    fprintf(&serial, "after IVCE and IVSEL: %u\n", incs_after_ivsel());
    flush();

    /* Last, one at a time, as a model may fault on them. */
    timed_write(ERASE_AND_WRITE, BASE + 3, 0x44);
    start_write(ERASE_AND_WRITE, BASE + 3, 0x33);
    EECR |= _BV(EERE);
    uint8_t during = EEDR;
    wait_for_write();
    fprintf(&serial, "a read during a write: EEDR %02X, then %02X\n", during, read_byte(BASE + 3));
    flush();

    start_write(ERASE_AND_WRITE, BASE + 4, 0x33);
    EEDR = 0xCC;
    wait_for_write();
    fprintf(&serial, "a write of EEDR during a write: then %02X\n", read_byte(BASE + 4));
    flush();

    uint32_t begun = cycles();
    start_write(ERASE_AND_WRITE, BASE + 5, 0x33);
    wait(1000);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        start();
    wait_for_write();
    fprintf(&serial, "a write started again 1000 cycles in: %lu, then %02X\n", cycles() - begun,
            read_byte(BASE + 5));
    flush();

    timed_write(ERASE_AND_WRITE, BASE + 6, 0x0F);
    timed_write(WRITE_ONLY, BASE + 6, 0xF0);
    fprintf(&serial, "0xF0 written only over 0x0F: %02X\n", read_byte(BASE + 6));
    flush();

    fprintf(&serial, "after IVCE written again: %u\n", incs_after_ivce_twice());
    fputs("done\n", &serial);
    flush();
    for (;;)
        ;
}
