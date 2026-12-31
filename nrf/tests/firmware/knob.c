/* Prints the place of a rotary encoder on D8 and D9 of the header, whenever it
 * has moved. At -4 it turns the chip off, until D1 rises above half of the
 * supply. The first line tells whether that has reset it. */

#include <hal/nrf_power.h>
#include <nrfx_lpcomp.h>
#include <nrfx_qdec.h>

#include "print.h"

#define PHASE_A NRF_GPIO_PIN_MAP(1, 13)
#define PHASE_B NRF_GPIO_PIN_MAP(1, 14)

static nrfx_qdec_t qdec = NRFX_QDEC_INSTANCE(NRF_QDEC);

void QDEC_IRQHandler(void) { nrfx_qdec_irq_handler(&qdec); }

static volatile int32_t place;
static volatile bool ready;

static void qdec_event(nrfx_qdec_event_t event, void *context) {
    (void)context;
    if (event.type != NRF_QDEC_EVENT_REPORTRDY || event.data.report.accdbl != 0) {
        __BKPT(2);
    }
    place += event.data.report.acc;
}

static void lpcomp_event(nrf_lpcomp_event_t event) {
    if (event != NRF_LPCOMP_EVENT_READY) {
        __BKPT(3);
    }
    ready = true;
}

static void place_print(int32_t value) {
    static char line[14];
    char *end = line;
    if (value < 0) {
        *end++ = '-';
    }
    end = decimal(end, value < 0 ? -value : value);
    *end++ = '\r';
    *end++ = '\n';
    print(line, end);
}

int main(void) {
    print_init();
    uint32_t reason = nrf_power_resetreas_get(NRF_POWER);
    nrf_power_resetreas_clear(NRF_POWER, reason);
    static char line[] = "?\r\n";
    line[0] = reason == NRF_POWER_RESETREAS_LPCOMP_MASK ? 'A' : reason ? '?' : 'P';
    print(line, line + 3);

    nrfx_qdec_config_t config =
        NRFX_QDEC_DEFAULT_CONFIG(PHASE_A, PHASE_B, NRF_QDEC_PIN_NOT_CONNECTED);
    config.sampleper = NRF_QDEC_SAMPLEPER_128US;
    config.reportper = NRF_QDEC_REPORTPER_10;
    config.reportper_inten = true;
    CHECK(nrfx_qdec_init(&qdec, &config, qdec_event, NULL));
    nrfx_qdec_enable(&qdec);
    int32_t printed = 0;
    while (printed != -4) {
        __WFE();
        int32_t now = place;
        if (now != printed) {
            printed = now;
            place_print(now);
        }
    }
    nrfx_qdec_disable(&qdec);
    nrfx_qdec_uninit(&qdec);

    nrfx_lpcomp_config_t wake = NRFX_LPCOMP_DEFAULT_CONFIG(NRFX_ANALOG_EXTERNAL_AIN1);
    wake.detection = NRF_LPCOMP_DETECT_UP;
    CHECK(nrfx_lpcomp_init(&wake, lpcomp_event));
    nrfx_lpcomp_start(NRF_LPCOMP_INT_READY_MASK, 0);
    while (!ready) {
        __WFE();
    }
    nrf_power_system_off(NRF_POWER);
}
