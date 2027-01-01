/* Two boards with the same program play ping-pong over the RADIO, at 1 Mbit/s
 * of Bluetooth Low Energy. The one whose A0 is low sends a number every
 * millisecond, as often as 20 times, and prints what came back and its RSSI. The
 * other answers each number with the next, 150 µs after it. */

#include <hal/nrf_radio.h>
#include <nrfx_clock.h>

#include "print.h"

#define ROLE NRF_GPIO_PIN_MAP(0, 2)

static volatile bool hfclk_runs, disabled;

/* S0, LENGTH and the number. */
static uint8_t packet[3] = {2, 1};

static void clock_event(nrfx_clock_evt_type_t event) {
    hfclk_runs |= event == NRFX_CLOCK_EVT_HFCLK_STARTED;
}

static void radio_init(void) {
    nrf_radio_packet_conf_t conf = {
        .lflen = 8,
        .s0len = 1,
        .plen = NRF_RADIO_PREAMBLE_LENGTH_8BIT,
        .maxlen = 37,
        .balen = 3,
        .whiteen = true,
    };
    nrf_radio_mode_set(NRF_RADIO, NRF_RADIO_MODE_BLE_1MBIT);
    nrf_radio_modecnf0_set(NRF_RADIO, false, RADIO_MODECNF0_DTX_Center);
    nrf_radio_packet_configure(NRF_RADIO, &conf);
    nrf_radio_frequency_set(NRF_RADIO, 2440);
    nrf_radio_datawhiteiv_set(NRF_RADIO, 17);
    nrf_radio_txpower_set(NRF_RADIO, NRF_RADIO_TXPOWER_NEG8DBM);
    nrf_radio_base0_set(NRF_RADIO, 0x71764100);
    nrf_radio_prefix0_set(NRF_RADIO, 0x12);
    nrf_radio_rxaddresses_set(NRF_RADIO, 1);
    nrf_radio_crc_configure(NRF_RADIO, 3, NRF_RADIO_CRC_ADDR_SKIP, 0x65B);
    nrf_radio_crcinit_set(NRF_RADIO, 0x555555);
    nrf_radio_packetptr_set(NRF_RADIO, packet);
    nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
    NVIC_EnableIRQ(RADIO_IRQn);
}

/* Go through the next packet by itself, and then on to `next`, `spacing` µs
 * after its end. */
static void sequence_set(uint32_t next, uint32_t spacing) {
    nrf_radio_ifs_set(NRF_RADIO, spacing);
    nrf_radio_shorts_set(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK |
                                        NRF_RADIO_SHORT_END_DISABLE_MASK | next);
}

void RADIO_IRQHandler(void) {
    nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
    disabled = true;
}

/* Wait for the end of a packet. */
static void packet_wait(void) {
    while (!disabled) {
        __WFE();
    }
    disabled = false;
}

static void crc_check(void) {
    if (!nrf_radio_crc_status_check(NRF_RADIO)) {
        __BKPT(3);
    }
}

static void ping(void) {
    static char line[16];

    for (unsigned n = 0; n < 20; n++) {
        NRFX_DELAY_US(1000);
        packet[2] = 2 * n;
        /* Listen a little before the answer is due. */
        sequence_set(NRF_RADIO_SHORT_DISABLED_RXEN_MASK, 148);
        nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_TXEN);
        packet_wait();
        sequence_set(NRF_RADIO_SHORT_ADDRESS_RSSISTART_MASK, 0);
        packet_wait();
        crc_check();

        char *end = decimal(line, packet[2]);
        *end++ = ' ';
        end = decimal(end, nrf_radio_rssi_sample_get(NRF_RADIO));
        *end++ = '\n';
        print(line, end);
    }
}

static void pong(void) {
    sequence_set(NRF_RADIO_SHORT_DISABLED_TXEN_MASK, 150);
    nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
    while (true) {
        packet_wait();
        crc_check();
        packet[2]++;
        sequence_set(NRF_RADIO_SHORT_DISABLED_RXEN_MASK, 150);
        packet_wait();
        sequence_set(NRF_RADIO_SHORT_DISABLED_TXEN_MASK, 150);
    }
}

int main(void) {
    nrf_gpio_cfg_input(ROLE, NRF_GPIO_PIN_PULLUP);
    print_init();
    CHECK(nrfx_clock_init(clock_event));
    nrfx_clock_enable();
    nrfx_clock_start(NRF_CLOCK_DOMAIN_HFCLK);
    while (!hfclk_runs) {
        __WFE();
    }
    radio_init();
    if (nrf_gpio_pin_read(ROLE)) {
        pong();
    }
    ping();
    while (true) {
        __WFE();
    }
}
