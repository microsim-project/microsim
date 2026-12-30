/* The LED blinks from RTC2, four times in a second, with the 32.768 kHz
 * crystal. Every time that it goes on, UARTE0 prints the temperature of the die
 * at 115200 baud. */

#include <nrfx_clock.h>
#include <nrfx_rtc.h>
#include <nrfx_temp.h>
#include <nrfx_uarte.h>

#include "bench.h"

static nrfx_rtc_t rtc = NRFX_RTC_INSTANCE(NRF_RTC2);
static nrfx_uarte_t uarte = NRFX_UARTE_INSTANCE(NRF_UARTE0);
static volatile bool lfclk_runs;

void RTC2_IRQHandler(void) { nrfx_rtc_irq_handler(&rtc); }
void UART0_UARTE0_IRQHandler(void) { nrfx_uarte_irq_handler(&uarte); }

static void clock_event(nrfx_clock_evt_type_t event) {
    lfclk_runs |= event == NRFX_CLOCK_EVT_LFCLK_STARTED;
}

static void uarte_event(nrfx_uarte_event_t const *event, void *context) {
    (void)event;
    (void)context;
}

static void measured(int32_t raw) {
    static char line[16];
    char *end = line;
    int32_t hundredths = nrfx_temp_calculate(raw);
    if (hundredths < 0) {
        *end++ = '-';
        hundredths = -hundredths;
    }
    end = decimal(end, hundredths / 100);
    *end++ = '.';
    end = decimal(end, hundredths / 10 % 10);
    end = decimal(end, hundredths % 10);
    *end++ = '\r';
    *end++ = '\n';
    CHECK(nrfx_uarte_tx(&uarte, (uint8_t *)line, end - line, 0));
}

static void tick(nrf_rtc_event_t event, void *context) {
    (void)event;
    (void)context;
    nrf_gpio_pin_toggle(LED);
    if (nrf_gpio_pin_out_read(LED) == 0) {
        CHECK(nrfx_temp_measure());
    }
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);

    nrfx_uarte_config_t uarte_config =
        NRFX_UARTE_DEFAULT_CONFIG(TX, NRF_UARTE_PSEL_DISCONNECTED);
    CHECK(nrfx_uarte_init(&uarte, &uarte_config, uarte_event));
    nrfx_temp_config_t temp_config = NRFX_TEMP_DEFAULT_CONFIG;
    CHECK(nrfx_temp_init(&temp_config, measured));

    CHECK(nrfx_clock_init(clock_event));
    nrfx_clock_enable();
    nrfx_clock_start(NRF_CLOCK_DOMAIN_LFCLK);
    while (!lfclk_runs) {
        __WFE();
    }

    nrfx_rtc_config_t rtc_config = NRFX_RTC_DEFAULT_CONFIG;
    rtc_config.prescaler = 4095;
    CHECK(nrfx_rtc_init(&rtc, &rtc_config, tick));
    nrfx_rtc_tick_enable(&rtc, true);
    nrfx_rtc_enable(&rtc);
    while (true) {
        __WFE();
    }
}
