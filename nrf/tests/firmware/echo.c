/* UARTE0 echoes what it receives in upper case, at 250 kbaud. TIMER3 has the LED
 * on for 100 µs after each byte. It has all six channels that nrfx's driver
 * writes to, also on TIMER0 to TIMER2, which have four. */

#include <nrfx_timer.h>
#include <nrfx_uarte.h>

#include "bench.h"

static nrfx_uarte_t uarte = NRFX_UARTE_INSTANCE(NRF_UARTE0);
static nrfx_timer_t timer = NRFX_TIMER_INSTANCE(NRF_TIMER3);

/* Two buffers of one byte, which the UARTE fills in turn. */
static uint8_t received[2];
static unsigned next;

/* What is still to be sent, a ring. */
static uint8_t ring[64];
static unsigned head, tail;

void UART0_UARTE0_IRQHandler(void) { nrfx_uarte_irq_handler(&uarte); }
void TIMER3_IRQHandler(void) { nrfx_timer_irq_handler(&timer); }

static void send(void) {
    if (tail != head) {
        CHECK(nrfx_uarte_tx(&uarte, &ring[tail], 1, 0));
    }
}

static void uarte_event(nrfx_uarte_event_t const *event, void *context) {
    (void)context;
    switch (event->type) {
    case NRFX_UARTE_EVT_RX_BUF_REQUEST:
        CHECK(nrfx_uarte_rx_buffer_set(&uarte, &received[next], 1));
        next ^= 1;
        break;
    case NRFX_UARTE_EVT_RX_DONE: {
        uint8_t byte = event->data.rx.p_buffer[0];
        bool idle = head == tail;
        ring[head] = byte >= 'a' && byte <= 'z' ? byte - 'a' + 'A' : byte;
        head = (head + 1) % sizeof(ring);
        if (idle) {
            send();
        }
        nrf_gpio_pin_clear(LED);
        nrfx_timer_clear(&timer);
        nrfx_timer_resume(&timer);
        break;
    }
    case NRFX_UARTE_EVT_TX_DONE:
        tail = (tail + 1) % sizeof(ring);
        send();
        break;
    default:
        __BKPT(2);
    }
}

static void timer_event(nrf_timer_event_t event, void *context) {
    (void)event;
    (void)context;
    nrf_gpio_pin_set(LED);
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);

    nrfx_timer_config_t timer_config = NRFX_TIMER_DEFAULT_CONFIG(1000000);
    CHECK(nrfx_timer_init(&timer, &timer_config, timer_event));
    nrfx_timer_extended_compare(&timer, NRF_TIMER_CC_CHANNEL0, 100,
                                NRF_TIMER_SHORT_COMPARE0_STOP_MASK, true);
    nrfx_timer_enable(&timer);

    nrfx_uarte_config_t uarte_config = NRFX_UARTE_DEFAULT_CONFIG(TX, RX);
    uarte_config.baudrate = NRF_UARTE_BAUDRATE_250000;
    CHECK(nrfx_uarte_init(&uarte, &uarte_config, uarte_event));
    CHECK(nrfx_uarte_rx_enable(&uarte, NRFX_UARTE_RX_ENABLE_CONT));
    while (true) {
        __WFE();
    }
}
