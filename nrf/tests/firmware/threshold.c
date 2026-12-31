/* Has the red LED on from when D1 of the header rises above 0.9 V until it falls
 * below 0.6 V. After two such falls it does the same with D2, once, and then
 * turns the comparator off and prints how often either happened. */

#include <nrfx_comp.h>

#include "print.h"

static volatile unsigned rises, falls;

static void comp_event(nrf_comp_event_t event) {
    switch (event) {
    case NRF_COMP_EVENT_UP:
        nrf_gpio_pin_clear(LED);
        rises++;
        break;
    case NRF_COMP_EVENT_DOWN:
        nrf_gpio_pin_set(LED);
        falls++;
        break;
    default:
        __BKPT(2);
    }
}

static void falls_wait(unsigned count) {
    while (falls < count) {
        __WFE();
    }
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);
    print_init();

    nrfx_comp_config_t config = NRFX_COMP_DEFAULT_CONFIG(NRFX_ANALOG_EXTERNAL_AIN1);
    config.threshold.th_down = NRFX_COMP_VOLTAGE_THRESHOLD_TO_INT(0.6, 1.2);
    config.threshold.th_up = NRFX_COMP_VOLTAGE_THRESHOLD_TO_INT(0.9, 1.2);
    CHECK(nrfx_comp_init(&config, comp_event));
    uint32_t events = NRF_COMP_INT_UP_MASK | NRF_COMP_INT_DOWN_MASK;
    nrfx_comp_start(events, 0);
    falls_wait(2);

    CHECK(nrfx_comp_pin_select(NRFX_ANALOG_EXTERNAL_AIN4));
    nrfx_comp_start(events, 0);
    falls_wait(3);
    nrfx_comp_stop();
    nrfx_comp_uninit();

    static char line[24];
    char *end = decimal(line, rises);
    *end++ = ' ';
    end = decimal(end, falls);
    *end++ = '\r';
    *end++ = '\n';
    print(line, end);
    while (true) {
        __WFE();
    }
}
