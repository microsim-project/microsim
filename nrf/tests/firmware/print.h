/* Print on TX at 1 Mbaud, and wait until it is sent. */
#ifndef PRINT_H
#define PRINT_H

#include <nrfx_uarte.h>

#include "bench.h"

static nrfx_uarte_t uarte = NRFX_UARTE_INSTANCE(NRF_UARTE0);

static void print_init(void) {
    nrfx_uarte_config_t config =
        NRFX_UARTE_DEFAULT_CONFIG(TX, NRF_UARTE_PSEL_DISCONNECTED);
    config.baudrate = NRF_UARTE_BAUDRATE_1000000;
    CHECK(nrfx_uarte_init(&uarte, &config, NULL));
}

/* `text` has to be in the RAM, as EasyDMA does not reach the flash. */
static void print(char const *text, char const *end) {
    CHECK(nrfx_uarte_tx(&uarte, (uint8_t const *)text, end - text, 0));
}

/* Write `length` bytes in hexadecimal digits to `text`, and return the end. */
__attribute__((unused)) static char *hex(char *text, uint8_t const *bytes, unsigned length) {
    for (unsigned n = 0; n < 2 * length; n++) {
        *text++ = "0123456789abcdef"[bytes[n / 2] >> (n % 2 ? 0 : 4) & 0xF];
    }
    return text;
}

#endif
