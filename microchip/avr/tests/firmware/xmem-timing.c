/*
 * Times the ATmega2560's external memory interface: the cycles that LDS,
 * STS, PUSH, POP, RCALL and an interrupt entry take with an internal
 * address or stack and with an external one, at each number of wait states.
 *
 * Nothing needs to be on the bus. SRE drives PA0-PA7, PC0-PC7 and PG0-PG2
 * (Arduino Mega pins D22-D41), so nothing else may be connected to them.
 * Calls and interrupts read the timer at their target and never return, as
 * a return would pop whatever floats on the bus.
 *
 * Output on USART0 (the Arduino's USB serial) at 9600 baud, every two
 * seconds. The results also stay in `results`, for a simulator to read.
 *
 * On an Arduino Mega 2560 (ATmega2560, 16 MHz), December 2026, the extra
 * cycles were the same at every run:
 *
 *   wait states    LDS  STS  PUSH  POP  RCALL  interrupt
 *   0              +1   +1   +1    +1   +5     +5
 *   1              +2   +2   +2    +2   +8     +8
 *   2              +3   +3   +3    +3   +11    +11
 *   3              +4   +4   +4    +4   +14    +14
 *
 * with LDS, STS, PUSH and POP taking 2 cycles internally, RCALL 4, and the
 * interrupt sequence 11. Microchip's simulator core gives the same.
 */
#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>
#include <stdio.h>
#include <util/delay.h>

/* Above internal SRAM (0x2200) in every sector split. */
#define EXT_TOP_H "0x8F"

#define TIMED(name, sp, op)                                                    \
    static uint16_t name(void)                                                 \
    {                                                                          \
        uint16_t a, b;                                                         \
        asm volatile("in r20, __SP_L__\n\t"                                    \
                     "in r21, __SP_H__\n\t"                                    \
                     "ldi r30, lo8(pm(1f))\n\t"                                \
                     "ldi r31, hi8(pm(1f))\n\t" sp                             \
                     "lds r24, %[l]\n\t"                                       \
                     "lds r25, %[h]\n\t" op "\n\t"                             \
                     "lds r22, %[l]\n\t"                                       \
                     "lds r23, %[h]\n"                                         \
                     "1:\n\t"                                                  \
                     "out __SP_L__, r20\n\t"                                   \
                     "out __SP_H__, r21\n\t"                                   \
                     "movw %[a], r24\n\t"                                      \
                     "movw %[b], r22\n\t"                                      \
                     : [a] "=r"(a), [b] "=r"(b)                                \
                     : [l] "n"(_SFR_MEM_ADDR(TCNT1L)),                         \
                       [h] "n"(_SFR_MEM_ADDR(TCNT1H)),                         \
                       [eecr] "I"(_SFR_IO_ADDR(EECR)), [eerie] "I"(EERIE)      \
                     : "r18", "r20", "r21", "r22", "r23", "r24", "r25", "r30", \
                       "r31", "memory");                                       \
        return b - a;                                                          \
    }

/* The stack where it is, or at the top of the external space's 0x8F page. */
#define SP_HERE ""
#define SP_EXT                                                                 \
    "ldi r18, 0xFF\n\t"                                                        \
    "out __SP_L__, r18\n\t"                                                    \
    "ldi r18, " EXT_TOP_H "\n\t"                                               \
    "out __SP_H__, r18\n\t"

/* EE_READY is pending as soon as EERIE is set, as no write is under way.
 * One instruction after SEI runs before the interrupt is taken. */
#define INTERRUPT                                                              \
    "sbi %[eecr], %[eerie]\n\t"                                                \
    "sei\n\t"                                                                  \
    "nop\n\t"                                                                  \
    "nop\n\t"                                                                  \
    "nop"

TIMED(nothing, SP_HERE, "")
TIMED(lds_int, SP_HERE, "lds r18, 0x0300")
TIMED(lds_ext, SP_HERE, "lds r18, 0x9000")
TIMED(sts_int, SP_HERE, "sts 0x0300, r1")
TIMED(sts_ext, SP_HERE, "sts 0x9000, r1")
TIMED(push_int, SP_HERE, "push r1")
TIMED(push_ext, SP_EXT, "push r1")
TIMED(pop_int, SP_HERE, "pop r18")
TIMED(pop_ext, SP_EXT, "pop r18")
TIMED(rcall_int, SP_HERE, "rcall 2f\n2:")
TIMED(rcall_ext, SP_EXT, "rcall 2f\n2:")
TIMED(irq_int, SP_HERE, INTERRUPT)
TIMED(irq_ext, SP_EXT, INTERRUPT)

/* Reads the timer as the measured sequence would have, puts the stack back
 * and carries on after it, at Z. Interrupts stay off, as no RETI comes. */
ISR(EE_READY_vect, ISR_NAKED)
{
    asm volatile("lds r22, %[l]\n\t"
                 "lds r23, %[h]\n\t"
                 "cbi %[eecr], %[eerie]\n\t"
                 "out __SP_L__, r20\n\t"
                 "out __SP_H__, r21\n\t"
                 "ijmp\n\t"
                 :
                 : [l] "n"(_SFR_MEM_ADDR(TCNT1L)), [h] "n"(_SFR_MEM_ADDR(TCNT1H)),
                   [eecr] "I"(_SFR_IO_ADDR(EECR)), [eerie] "I"(EERIE));
}

#define OPS 6
static const char *const names[OPS] = {"LDS", "STS", "PUSH", "POP", "RCALL", "interrupt"};

/* Cycles of each operation, internal and external, at each wait state.
 * results[4][0][0] is 0x5A5A once all are in. */
volatile uint16_t results[5][OPS][2];

static int put(char c, FILE *stream)
{
    if (c == '\n')
        put('\r', stream);
    loop_until_bit_is_set(UCSR0A, UDRE0);
    UDR0 = c;
    return 0;
}

static FILE serial = FDEV_SETUP_STREAM(put, NULL, _FDEV_SETUP_WRITE);

static void measure(uint8_t ws)
{
    XMCRB = 0;
    XMCRA = _BV(SRE) | (ws << SRW10);
    uint16_t base = nothing();
    uint16_t cycles[OPS][2] = {
        {lds_int() - base, lds_ext() - base},
        {sts_int() - base, sts_ext() - base},
        {push_int() - base, push_ext() - base},
        {pop_int() - base, pop_ext() - base},
        {rcall_int() - base, rcall_ext() - base},
        {irq_int() - base, irq_ext() - base},
    };
    XMCRA = 0;
    for (uint8_t op = 0; op < OPS; op++) {
        results[ws][op][0] = cycles[op][0];
        results[ws][op][1] = cycles[op][1];
    }
}

int main(void)
{
    cli();
    TCCR1A = 0;
    TCCR1B = _BV(CS10);
    UBRR0 = F_CPU / 16 / 9600 - 1;
    UCSR0B = _BV(TXEN0);
    for (uint8_t ws = 0; ws < 4; ws++)
        measure(ws);
    results[4][0][0] = 0x5A5A;
    for (;;) {
        fputs("ATmega2560 XMEM timing (cycles: internal, external, extra)\n", &serial);
        for (uint8_t ws = 0; ws < 4; ws++) {
            fprintf(&serial, "wait states %u:\n", ws);
            for (uint8_t op = 0; op < OPS; op++) {
                uint16_t in = results[ws][op][0], ex = results[ws][op][1];
                fprintf(&serial, "  %-9s %2u %2u %+d\n", names[op], in, ex, (int)(ex - in));
            }
        }
        _delay_ms(2000);
    }
}
