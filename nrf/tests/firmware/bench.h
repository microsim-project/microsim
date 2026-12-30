/* What the programs have in common. */
#ifndef BENCH_H
#define BENCH_H

#include <nrfx.h>
#include <hal/nrf_gpio.h>

/* The pins of the XIAO nRF52840: its red LED, which is on while the pin is low,
 * and TX and RX of its header. */
#define LED NRF_GPIO_PIN_MAP(0, 26)
#define TX NRF_GPIO_PIN_MAP(1, 11)
#define RX NRF_GPIO_PIN_MAP(1, 12)

/* Stop with a breakpoint if a call of nrfx's failed. */
#define CHECK(call) \
    do { if ((call) != 0) { __BKPT(1); } } while (0)

/* Write `value` in decimal digits to `text`, and return the end. */
static inline char *decimal(char *text, uint32_t value) {
    if (value >= 10) {
        text = decimal(text, value / 10);
    }
    *text = '0' + value % 10;
    return text + 1;
}

#endif
