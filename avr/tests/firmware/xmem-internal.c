/*
 * Shows what the ATmega2560's external memory interface does on its pins
 * during internal accesses while SRE is set: how many ALE pulses each kind
 * of access gives, and what AD7:0 hold after it.
 *
 * Wire ALE (PG2, Arduino Mega pin D39) to T5 (PL2, pin D47), so that
 * Timer/Counter5 counts the falling edges of ALE. Nothing else may be on
 * PA0-PA7, PC0-PC7 and PG0-PG2 (pins D22-D41), which SRE drives.
 *
 * Each operation runs eight times, three NOPs apart so that the counter's
 * synchroniser catches every pulse, between two reads of the counter. The
 * same with no operation is subtracted. A count that is not a multiple of
 * eight means some pulses were too close together to count.
 *
 * AD7:0 are read from PINA right after an access, with the bus keeper on
 * (XMBK) and the pull-ups off, so they hold the last level anything drove.
 *
 * Output on USART0 (the Arduino's USB serial) at 9600 baud, every two
 * seconds. The results also stay in `pulses` and `bus`, for a simulator to
 * read.
 *
 * On an Arduino Mega 2560 (ATmega2560, 16 MHz), December 2026, it wrote:
 *
 *   ALE pulses of 8: LDS SRAM 8, STS SRAM 8, LD SRAM 8, LDS r16 8,
 *   LDS GPIOR0 8, IN GPIOR0 0, OUT GPIOR0 0, LDS UBRR0L 8, PUSH 8, POP 8,
 *   RCALL 8, RCALL+RET 16, LDS ext 8, and 2 with no operation
 *
 *   STS 0x1055 <- A5, then IN PINA       55
 *   STS 0x1055 <- A5, 3 NOPs, IN PINA    A5
 *   LDS 0x1034 (= 96), then IN PINA      34
 *   LDS 0x1034 (= 96), 3 NOPs, IN PINA   34
 *   STS 0x9055 <- A5, then IN PINA       A5
 *   LDS 0x9034, then IN PINA             34
 *
 * So each instruction that accesses the data space gives one ALE pulse,
 * whatever it reaches and however many bytes it moves, and IN and OUT
 * none. An internal write puts its address and then its data on AD7:0,
 * and an internal read its address only.
 */
#include <avr/io.h>
#include <stdint.h>
#include <stdio.h>
#include <util/delay.h>

#define REPEAT8(op)                                                            \
    ".rept 8\n\t" op "\n\tnop\n\tnop\n\tnop\n\t.endr\n\t"

/* The stack at 0x1100 and X at 0x1000 during the operation, inside internal
 * SRAM and clear of the program's data. */
#define COUNTED(name, op)                                                      \
    static uint16_t name(void)                                                 \
    {                                                                          \
        uint16_t a, b;                                                         \
        asm volatile("in r20, __SP_L__\n\t"                                    \
                     "in r21, __SP_H__\n\t"                                    \
                     "ldi r18, 0x00\n\t"                                       \
                     "out __SP_L__, r18\n\t"                                   \
                     "ldi r18, 0x11\n\t"                                       \
                     "out __SP_H__, r18\n\t"                                   \
                     "ldi r26, 0x00\n\t"                                       \
                     "ldi r27, 0x10\n\t"                                       \
                     "lds r24, %[l]\n\t"                                       \
                     "lds r25, %[h]\n\t" REPEAT8(op)                           \
                     ".rept 8\n\tnop\n\t.endr\n\t"                             \
                     "lds r22, %[l]\n\t"                                       \
                     "lds r23, %[h]\n\t"                                       \
                     "out __SP_L__, r20\n\t"                                   \
                     "out __SP_H__, r21\n\t"                                   \
                     "movw %[a], r24\n\t"                                      \
                     "movw %[b], r22\n\t"                                      \
                     : [a] "=r"(a), [b] "=r"(b)                                \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT5L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT5H)),                         \
                       [gpior] "I"(_SFR_IO_ADDR(GPIOR0))                       \
                     : "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", \
                       "r26", "r27", "memory");                                \
        return b - a;                                                          \
    }

COUNTED(nothing, "nop")
COUNTED(lds_sram, "lds r18, 0x1000")
COUNTED(sts_sram, "sts 0x1000, r1")
COUNTED(ld_sram, "ld r18, X")
COUNTED(lds_reg, "lds r18, 0x0010")
COUNTED(lds_io, "lds r18, 0x003E")
COUNTED(in_io, "in r18, %[gpior]")
COUNTED(out_io, "out %[gpior], r1")
COUNTED(lds_ext_io, "lds r18, 0x00C4")
COUNTED(push, "push r1")
COUNTED(pop, "pop r18")
COUNTED(rcall, "rcall 2f\n2:")
COUNTED(rcall_ret, "rcall 3f\n\trjmp 4f\n3:\n\tret\n4:")
COUNTED(lds_ext, "lds r18, 0x9000")

#define OPS 14
static const char *const names[OPS] = {
    "LDS SRAM", "STS SRAM",    "LD SRAM", "LDS r16",  "LDS GPIOR0",
    "IN GPIOR0", "OUT GPIOR0", "LDS UBRR0L", "PUSH",   "POP",
    "RCALL",    "RCALL+RET",   "LDS ext", "(nothing)"};

/* ALE pulses of eight of each operation, the last with none. pulses[OPS]
 * is 0x5A5A once all are in. */
volatile uint16_t pulses[OPS + 1];

/* PINA right after each access, or three NOPs after it. */
#define BUS(name, setup, op, gap)                                              \
    static uint8_t name(void)                                                  \
    {                                                                          \
        uint8_t pins;                                                          \
        asm volatile(setup "\n\t" op "\n\t" gap "\n\t"                         \
                     "in %[pins], %[pina]\n\t"                                 \
                     : [pins] "=r"(pins)                                       \
                     : [pina] "I"(_SFR_IO_ADDR(PINA))                          \
                     : "r16", "memory");                                       \
        return pins;                                                           \
    }

#define NOW ""
#define LATER "nop\n\tnop\n\tnop"
#define STORE_A5 "ldi r16, 0xA5"
#define SRAM_96 "ldi r16, 0x96\n\tsts 0x1034, r16"

BUS(sts_now, STORE_A5, "sts 0x1055, r16", NOW)
BUS(sts_later, STORE_A5, "sts 0x1055, r16", LATER)
BUS(lds_now, SRAM_96, "lds r16, 0x1034", NOW)
BUS(lds_later, SRAM_96, "lds r16, 0x1034", LATER)
BUS(sts_ext_now, STORE_A5, "sts 0x9055, r16", NOW)
BUS(lds_ext_now, STORE_A5, "lds r16, 0x9034", NOW)

#define READS 6
static const char *const reads[READS] = {
    "STS 0x1055 <- A5, then IN PINA", "STS 0x1055 <- A5, 3 NOPs, IN PINA",
    "LDS 0x1034 (= 96), then IN PINA", "LDS 0x1034 (= 96), 3 NOPs, IN PINA",
    "STS 0x9055 <- A5, then IN PINA", "LDS 0x9034, then IN PINA"};

volatile uint8_t bus[READS];

static int put(char c, FILE *stream)
{
    if (c == '\n')
        put('\r', stream);
    loop_until_bit_is_set(UCSR0A, UDRE0);
    UDR0 = c;
    return 0;
}

static FILE serial = FDEV_SETUP_STREAM(put, NULL, _FDEV_SETUP_WRITE);

int main(void)
{
    TCCR5A = 0;
    TCCR5B = _BV(CS52) | _BV(CS51);
    UBRR0 = F_CPU / 16 / 9600 - 1;
    UCSR0B = _BV(TXEN0);
    PORTA = 0;
    XMCRB = _BV(XMBK);
    XMCRA = _BV(SRE);
    uint16_t base = nothing();
    uint16_t counts[OPS] = {lds_sram(), sts_sram(),  ld_sram(),    lds_reg(), lds_io(),
                            in_io(),    out_io(),    lds_ext_io(), push(),    pop(),
                            rcall(),    rcall_ret(), lds_ext(),    base};
    uint8_t pins[READS] = {sts_now(),   sts_later(),   lds_now(),
                           lds_later(), sts_ext_now(), lds_ext_now()};
    XMCRA = 0;
    for (uint8_t op = 0; op < OPS; op++)
        pulses[op] = counts[op] - (op < OPS - 1 ? base : 0);
    for (uint8_t read = 0; read < READS; read++)
        bus[read] = pins[read];
    pulses[OPS] = 0x5A5A;
    for (;;) {
        fputs("ATmega2560 XMEM internal accesses (ALE pulses of 8)\n", &serial);
        for (uint8_t op = 0; op < OPS; op++)
            fprintf(&serial, "  %-11s %3u\n", names[op], pulses[op]);
        fputs("AD7:0 with XMBK\n", &serial);
        for (uint8_t read = 0; read < READS; read++)
            fprintf(&serial, "  %-36s %02X\n", reads[read], bus[read]);
        _delay_ms(2000);
    }
}
