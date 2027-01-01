/* Each SPIM sends five bytes from MOSI to MISO, which a wire joins, and each
 * TIMER counts to 100 µs. UARTE0 prints what they got. */

#include <nrfx_spim.h>
#include <nrfx_timer.h>

#include "print.h"

#define SPIMS 4
#define TIMERS 5

static NRF_SPIM_Type *const spims[SPIMS] = {NRF_SPIM0, NRF_SPIM1, NRF_SPIM2, NRF_SPIM3};
static NRF_TIMER_Type *const timers[TIMERS] = {NRF_TIMER0, NRF_TIMER1, NRF_TIMER2, NRF_TIMER3,
                                               NRF_TIMER4};
static nrfx_spim_t spim;
static nrfx_timer_t timer;
static volatile bool done;

void SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0_IRQHandler(void) { nrfx_spim_irq_handler(&spim); }
void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) { nrfx_spim_irq_handler(&spim); }
void SPIM2_SPIS2_SPI2_IRQHandler(void) { nrfx_spim_irq_handler(&spim); }
void SPIM3_IRQHandler(void) { nrfx_spim_irq_handler(&spim); }
void TIMER0_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }
void TIMER1_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }
void TIMER2_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }
void TIMER3_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }
void TIMER4_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }

static void spim_event(nrfx_spim_event_t const *event, void *context) {
    (void)event;
    (void)context;
    done = true;
}

static void timer_event(nrf_timer_event_t event, void *context) {
    (void)event;
    (void)context;
    done = true;
}

static void wait(void) {
    while (!done) {
        __WFE();
    }
    done = false;
}

int main(void) {
    print_init();

    for (unsigned n = 0; n < SPIMS; n++) {
        static uint8_t sent[] = "hello";
        static char line[] = "SPIM? .....\r\n";
        spim = (nrfx_spim_t)NRFX_SPIM_INSTANCE(spims[n]);
        nrfx_spim_config_t config =
            NRFX_SPIM_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(1, 13), NRF_GPIO_PIN_MAP(1, 15),
                                     NRF_GPIO_PIN_MAP(1, 14), NRF_GPIO_PIN_MAP(0, 2));
        CHECK(nrfx_spim_init(&spim, &config, spim_event, NULL));
        nrfx_spim_xfer_desc_t transfer = NRFX_SPIM_XFER_TRX(sent, 5, (uint8_t *)line + 6, 5);
        CHECK(nrfx_spim_xfer(&spim, &transfer, 0));
        wait();
        nrfx_spim_uninit(&spim);
        line[4] = '0' + n;
        print(line, line + 13);
    }

    for (unsigned n = 0; n < TIMERS; n++) {
        static char line[16] = "TIMER? ";
        timer = (nrfx_timer_t)NRFX_TIMER_INSTANCE(timers[n]);
        nrfx_timer_config_t config = NRFX_TIMER_DEFAULT_CONFIG(1000000);
        CHECK(nrfx_timer_init(&timer, &config, timer_event));
        nrfx_timer_extended_compare(&timer, NRF_TIMER_CC_CHANNEL0, 100,
                                    NRF_TIMER_SHORT_COMPARE0_STOP_MASK, true);
        nrfx_timer_enable(&timer);
        wait();
        line[5] = '0' + n;
        char *end = decimal(line + 7, nrfx_timer_capture(&timer, NRF_TIMER_CC_CHANNEL1));
        nrfx_timer_uninit(&timer);
        *end++ = '\r';
        *end++ = '\n';
        print(line, end);
    }
    while (true) {
        __WFE();
    }
}
