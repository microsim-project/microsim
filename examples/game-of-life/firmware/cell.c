// One cell of Conway's Game of Life, on an ATmega328P. A grid of these,
// all running this firmware, plays the game: each cell's LIVE output goes
// to one neighbour input of each of the eight cells around it.
//
// Pins:
//   PC0 to PC5, PB0, PB1  the neighbours N, NE, E, SE, S, SW, W and NW
//   PD2 (INT0)            STEP: neighbours sampled on the rising edge, the
//                         new state driven on the falling edge
//   PD3 (INT1)            INIT: on the rising edge, the next seed
//   PD4 (PCINT20)         RESET, active low, with its pull-up on: back to
//                         seed 0, dead
//   PD5                   LIVE, high while the cell is alive
//   PD6                   BUSY, open drain: pulled low until the cell is
//                         done
//
// After power-on and after every edge on STEP, INIT or RESET, the cell
// pulls BUSY low until it has dealt with it. With a pull-up on the shared
// net, BUSY goes high again once every cell is done.
//
// The interrupt handlers pull BUSY low first thing, and only the main loop
// releases it, with interrupts off, straight before it sleeps. A cell that
// has released BUSY is asleep, so it answers the next edge as soon as
// every other cell does. Were BUSY released in a handler, a cell still
// returning from it when the next edge came would pull BUSY low late,
// after quicker cells had released it, and BUSY would rise for a moment
// before every cell had dealt with the edge.
//
// The cell's position comes from EEPROM: x at address 0, y at address 1.
// The n-th INIT pulse makes the cell's state seeded(n, x, y), as in the
// Rust reference (src/lib.rs).

#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>
#include <stdbool.h>
#include <stdint.h>

#define STEP (1 << PD2)
#define INIT (1 << PD3)
#define RESET (1 << PD4)
#define LIVE (1 << PD5)
#define BUSY (1 << PD6)

static uint8_t x, y;
static uint32_t seed;
static bool alive, next;

static void busy(void) { DDRD |= BUSY; }
static void done(void) { DDRD &= ~BUSY; }

static void show(bool state) {
    alive = state;
    if (alive) {
        PORTD |= LIVE;
    } else {
        PORTD &= ~LIVE;
    }
}

// splitmix32's output function: one step of its state, then a mix.
static uint32_t splitmix32(uint32_t z) {
    z += 0x9E3779B9u;
    z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
    z = (z ^ (z >> 13)) * 0xC2B2AE35u;
    return z ^ (z >> 16);
}

static bool seeded(uint32_t n, uint8_t at_x, uint8_t at_y) {
    return splitmix32(splitmix32(splitmix32(n) ^ at_x) ^ at_y) & 1;
}

static uint8_t neighbours(void) {
    uint8_t live = (PINC & 0x3F) | (uint8_t)((PINB & 0x03) << 6);
    uint8_t count = 0;
    for (; live; live >>= 1) {
        count += live & 1;
    }
    return count;
}

ISR(INT0_vect) {
    busy();
    if (PIND & STEP) {
        uint8_t count = neighbours();
        next = count == 3 || (alive && count == 2);
    } else {
        show(next);
    }
}

ISR(INT1_vect) {
    busy();
    if (PIND & INIT) {
        seed++;
        show(seeded(seed, x, y));
    }
}

ISR(PCINT2_vect) {
    busy();
    if (!(PIND & RESET)) {
        seed = 0;
        next = false;
        show(false);
    }
}

int main(void) {
    busy();
    DDRD |= LIVE;
    PORTD |= RESET;
    x = eeprom_read_byte((const uint8_t *)0);
    y = eeprom_read_byte((const uint8_t *)1);

    // STEP and INIT on any change, RESET on a pin change.
    EICRA = (1 << ISC00) | (1 << ISC10);
    EIFR = (1 << INTF0) | (1 << INTF1);
    EIMSK = (1 << INT0) | (1 << INT1);
    PCMSK2 = 1 << PCINT20;
    PCIFR = 1 << PCIF2;
    PCICR = 1 << PCIE2;

    set_sleep_mode(SLEEP_MODE_IDLE);
    for (;;) {
        // The instruction after SEI runs before any interrupt, so no edge
        // is taken between releasing BUSY and sleeping.
        cli();
        sleep_enable();
        done();
        sei();
        sleep_cpu();
        sleep_disable();
    }
}
