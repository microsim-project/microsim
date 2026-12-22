/*
 * Measures what the datasheet leaves open about the ATmega2560's sleep modes
 * (DS40002211A chapter 11): how long the chip takes to wake, what an interrupt
 * does that is pending and cannot wake it, and which flags the clamping of the
 * pins' inputs sets.
 *
 * A test to run on an Arduino Mega 2560, with nothing connected but USB:
 *
 *   avrdude -c wiring -p m2560 -P /dev/ttyACM0 -b 115200 -D \
 *       -U flash:w:sleep.elf:e
 *   python3 arduino.py /dev/ttyACM0
 *
 * It writes on USART0 at 4800 baud. To time the wake-up it writes `?` and goes
 * to sleep, and arduino.py answers with `@`, 40h. The start bit wakes the chip
 * by PCINT8 on RXD0. The line rises 7 bits later, and Timer/Counter1, which
 * counts clkI/O, has counted the less of those the longer the chip took. The
 * same while awake says how long they are.
 *
 * Not measured here: whether a reset in power-down mode adds the oscillator's
 * start-up time, for which nothing in the chip keeps time, and what the TWI
 * does as another interrupt wakes the chip, which needs a second TWI device.
 */
#include "arduino.h"

#define MODES 6
static const struct {
    const char *name;
    uint8_t smcr;
} modes[MODES] = {
    {"idle", 0},
    {"ADC", _BV(SM0)},
    {"standby", _BV(SM2) | _BV(SM1)},
    {"extended", _BV(SM2) | _BV(SM1) | _BV(SM0)},
    {"save", _BV(SM1) | _BV(SM0)},
    {"down", _BV(SM1)},
};

static volatile uint16_t entered;
static volatile uint8_t woken;
/* The interrupts of a sleep in their order, and when each came. */
static volatile char order[4];
static volatile uint32_t came[4];
static volatile uint8_t arrived;

ISR(PCINT1_vect)
{
    entered = TCNT1;
    PCICR = 0;
    woken = 1;
}

ISR(TIMER1_COMPA_vect)
{
    entered = TCNT1;
    TIMSK1 = 0;
    woken = 1;
}

static inline void arrive(char which)
{
    if (arrived < 4) {
        came[arrived] = cycles_now();
        order[arrived++] = which;
    }
}

ISR(WDT_vect)
{
    arrive('W');
}

ISR(TIMER0_OVF_vect)
{
    TIMSK0 = 0;
    arrive('T');
}

/* The instruction after SEI runs before any interrupt, so none comes between
 * them. */
static inline void go_to_sleep(void)
{
    asm volatile("sei\n\tsleep");
}

/* Interrupts from an instruction of one cycle, awake, or from idle mode. */
static uint16_t response(uint8_t asleep)
{
    cli();
    woken = 0;
    SMCR = asleep ? _BV(SE) : 0;
    TCNT1 = 0;
    OCR1A = 100;
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);
    if (asleep)
        go_to_sleep();
    else
        asm volatile("sei\n\t.rept 200\n\tnop\n\t.endr");
    while (!woken)
        ;
    SMCR = 0;
    return entered;
}

struct frame {
    uint16_t entry, handler, rise;
};

/* Sleep, or wait awake, until a start bit on RXD0, and time the frame. */
static struct frame receive(int8_t mode)
{
    struct frame frame;
    fputs("?", &serial);
    flush();
    cli();
    TIMSK1 = 0;
    woken = 0;
    PCMSK1 = _BV(PCINT8);
    PCIFR = _BV(PCIF1);
    PCICR = _BV(PCIE1);
    if (mode >= 0) {
        SMCR = modes[mode].smcr | _BV(SE);
        TCNT1 = 0;
        frame.entry = TCNT1;
        go_to_sleep();
    } else {
        /* Awake the count starts with the start bit. */
        PCICR = 0;
        loop_until_bit_is_clear(PINE, PINE0);
        TCNT1 = 0;
        frame.entry = 0;
        PCICR = _BV(PCIE1);
        sei();
    }
    while (!woken)
        ;
    SMCR = 0;
    loop_until_bit_is_set(PINE, PINE0);
    frame.rise = TCNT1;
    frame.handler = entered;
    restart_timer();
    TIMSK1 = _BV(TOIE1);
    /* The rest of the frame, and an idle line. */
    wait(MS(2));
    return frame;
}

/* The mean, least and most of eight. */
struct spread {
    int32_t sum;
    int16_t least, most;
};

static void add(struct spread *spread, int16_t value)
{
    spread->sum += value;
    if (value < spread->least)
        spread->least = value;
    if (value > spread->most)
        spread->most = value;
}

static void show(const struct spread *spread)
{
    fprintf(&serial, " %6ld (%d to %d)", spread->sum / 8, spread->least, spread->most);
}

static const struct spread none = {0, INT16_MAX, INT16_MIN};

static void wake_up(void)
{
    struct spread bits = none, handler[MODES], stopped[MODES];
    /* How long 7 bits last, from the start bit as it was seen. */
    for (uint8_t i = 0; i < 8; i++)
        add(&bits, receive(-1).rise);
    for (uint8_t mode = 0; mode < MODES; mode++) {
        handler[mode] = none;
        stopped[mode] = none;
        for (uint8_t i = 0; i < 8; i++) {
            struct frame frame = receive(mode);
            add(&handler[mode], frame.handler - frame.entry);
            add(&stopped[mode], bits.sum / 8 - (frame.rise - frame.handler));
        }
    }
    fputs("\n7 bits awake:", &serial);
    show(&bits);
    /* In idle mode the first column includes the wait for the frame. */
    fputs("\nfrom SLEEP to the handler with clkI/O running, and from the start bit to the "
          "handler\n",
          &serial);
    for (uint8_t mode = 0; mode < MODES; mode++) {
        fprintf(&serial, "  %-8s", modes[mode].name);
        if (mode == 0)
            fputs("      -", &serial);
        else
            show(&handler[mode]);
        show(&stopped[mode]);
        fputs("\n", &serial);
    }
}

static volatile uint8_t pin_changed;

ISR(PCINT0_vect)
{
    pin_changed = 1;
}

/* Sleep in each mode until the watchdog wakes the chip, with a high pin that
 * is the source of an interrupt that is not enabled, and with one that is. */
static void clamping(void)
{
    fputs("flags after a sleep with a high pin: PCIF0 with PCIE0 clear, set; INTF2, INTF6 with "
          "EIMSK clear\n",
          &serial);
    /* PB0 is PCINT0, PD2 INT2 and PE6 INT6. The pull-ups hold them. */
    PORTB |= _BV(PB0);
    PORTD |= _BV(PD2);
    PORTE |= _BV(PE6);
    PCMSK0 = _BV(PCINT0);
    EICRA = _BV(ISC20);
    EICRB = _BV(ISC60);
    wait(MS(1));
    for (uint8_t mode = 0; mode < MODES; mode++) {
        uint8_t flagged[2], eifr = 0;
        flush();
        for (uint8_t enabled = 0; enabled < 2; enabled++) {
            cli();
            pin_changed = 0;
            PCICR = enabled ? _BV(PCIE0) : 0;
            PCIFR = _BV(PCIF0);
            EIFR = _BV(INTF2) | _BV(INTF6);
            asm volatile("wdr");
            watchdog(_BV(WDIE));
            SMCR = modes[mode].smcr | _BV(SE);
            restart_timer();
            go_to_sleep();
            cli();
            /* The handler of an enabled one has cleared its flag. */
            flagged[enabled] = bit_is_set(PCIFR, PCIF0) || pin_changed;
            eifr = EIFR;
            stop();
            SMCR = 0;
            PCICR = 0;
            sei();
        }
        fprintf(&serial, "  %-8s %u %u  %u %u\n", modes[mode].name, flagged[0], flagged[1],
                (eifr & _BV(INTF2)) != 0, (eifr & _BV(INTF6)) != 0);
    }
    PCMSK0 = 0;
}

/* SLEEP with the overflow of Timer/Counter0 pending and enabled, and the
 * watchdog to wake the chip if that does not. */
static void pending(void)
{
    fputs("SLEEP with a timer's interrupt pending: which interrupts came, and the cycles of "
          "clkI/O before each\n",
          &serial);
    for (uint8_t mode = 0; mode < MODES; mode++) {
        fprintf(&serial, "  %-8s", modes[mode].name);
        flush();
        cli();
        arrived = 0;
        TIFR0 = _BV(TOV0);
        TCNT0 = 0xFF;
        TCCR0B = _BV(CS00);
        loop_until_bit_is_set(TIFR0, TOV0);
        TCCR0B = 0;
        TIMSK0 = _BV(TOIE0);
        SMCR = modes[mode].smcr | _BV(SE);
        asm volatile("wdr");
        watchdog(_BV(WDIE));
        restart_timer();
        uint32_t start = cycles_now();
        go_to_sleep();
        SMCR = 0;
        while (arrived < 2)
            ;
        stop();
        for (uint8_t i = 0; i < 2; i++)
            fprintf(&serial, " %c %lu", order[i], came[i] - start);
        fputs("\n", &serial);
    }
}

int main(void)
{
    set_up();
    sei();
    for (;;) {
        /* The first character, for flush() to have one to wait for. */
        fputs("ATmega2560 sleep modes (cycles at 16 MHz)\n", &serial);
        flush();
        uint16_t awake = response(0), idle = response(1);
        TIMSK1 = _BV(TOIE1);
        fprintf(&serial, "handler after a compare match: %u awake, %u from idle\n", awake, idle);
        clamping();
        wake_up();
        /* The simulator does not model these. */
        pending();
        fputs("done\n", &serial);
        wait(MS(2000));
    }
}
