/* nrfx's functions for the CLOCK, with one that TinyUSB uses and that nrfx 4
 * does not have any more. */
#pragma once
#include <hal/nrf_clock.h>

static inline bool nrf_clock_hf_is_running(NRF_CLOCK_Type const *clock, nrf_clock_hfclk_t source) {
    nrf_clock_hfclk_t running;
    return nrf_clock_is_running(clock, NRF_CLOCK_DOMAIN_HFCLK, &running) && running == source;
}
