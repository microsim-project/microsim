/* Prints a greeting at 1 Mbaud once both crystal oscillators run, and sleeps. */

#include <nrfx_clock.h>

#include "print.h"

static volatile bool hfclk_runs, lfclk_runs;

static void clock_event(nrfx_clock_evt_type_t event) {
    hfclk_runs |= event == NRFX_CLOCK_EVT_HFCLK_STARTED;
    lfclk_runs |= event == NRFX_CLOCK_EVT_LFCLK_STARTED;
}

int main(void) {
    print_init();
    CHECK(nrfx_clock_init(clock_event));
    nrfx_clock_enable();
    nrfx_clock_start(NRF_CLOCK_DOMAIN_HFCLK);
    nrfx_clock_start(NRF_CLOCK_DOMAIN_LFCLK);
    while (!hfclk_runs || !lfclk_runs) {
        __WFE();
    }

    static char greeting[] = "Hello from the nRF52840!\n";
    print(greeting, greeting + sizeof(greeting) - 1);
    while (true) {
        __WFE();
    }
}
