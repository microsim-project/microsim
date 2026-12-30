/* Prints why the chip was reset, with four bytes of the RNG. The WDT then
 * resets it 5 ms after D10 of the header has gone low. */

#include <hal/nrf_power.h>
#include <nrfx_rng.h>
#include <nrfx_wdt.h>

#include "print.h"

#define ALIVE NRF_GPIO_PIN_MAP(1, 15)

static nrfx_wdt_t wdt = NRFX_WDT_INSTANCE(NRF_WDT);

void WDT_IRQHandler(void) { nrfx_wdt_irq_handler(&wdt); }

static uint8_t bytes[4];
static volatile unsigned count;

static void rng_event(uint8_t byte) {
    bytes[count++] = byte;
    if (count == sizeof(bytes)) {
        nrfx_rng_stop();
    }
}

static void wdt_event(nrf_wdt_event_t event, uint32_t requests, void *context) {
    (void)event;
    (void)requests;
    (void)context;
    /* The reset comes two cycles of the 32.768 kHz clock later. */
    nrf_gpio_pin_clear(LED);
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);
    nrf_gpio_cfg_input(ALIVE, NRF_GPIO_PIN_NOPULL);
    print_init();

    nrfx_rng_config_t rng_config = NRFX_RNG_DEFAULT_CONFIG;
    CHECK(nrfx_rng_init(&rng_config, rng_event));
    nrfx_rng_start();
    while (count < sizeof(bytes)) {
        __WFE();
    }

    static char line[16];
    uint32_t reason = nrf_power_resetreas_get(NRF_POWER);
    nrf_power_resetreas_clear(NRF_POWER, reason);
    line[0] = reason & NRF_POWER_RESETREAS_DOG_MASK ? 'W' : reason ? '?' : 'P';
    line[1] = ' ';
    char *end = hex(line + 2, bytes, sizeof(bytes));
    *end++ = '\r';
    *end++ = '\n';
    print(line, end);

    nrfx_wdt_config_t wdt_config = NRFX_WDT_DEFAULT_CONFIG;
    wdt_config.reload_value = 5;
    CHECK(nrfx_wdt_init(&wdt, &wdt_config, wdt_event, NULL));
    nrfx_wdt_channel_id channel;
    CHECK(nrfx_wdt_channel_alloc(&wdt, &channel));
    nrfx_wdt_enable(&wdt);
    while (true) {
        if (nrf_gpio_pin_read(ALIVE)) {
            nrfx_wdt_channel_feed(&wdt, channel);
        }
    }
}
