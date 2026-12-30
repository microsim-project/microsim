/* SPI2 talks at 4 Mbps to SPIS1 on the same chip, with wires between them.
 * SPIS1 answers with what it got the time before, in upper case. UARTE0 prints
 * what SPI2 gets. */

#include <nrfx_spi.h>
#include <nrfx_spis.h>

#include "print.h"

static nrfx_spi_t spi = NRFX_SPI_INSTANCE(NRF_SPI2);
static nrfx_spis_t spis = NRFX_SPIS_INSTANCE(NRF_SPIS1);

void SPIM2_SPIS2_SPI2_IRQHandler(void) { nrfx_spi_irq_handler(&spi); }
void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) { nrfx_spis_irq_handler(&spis); }

static uint8_t answer[8] = "ready", heard[8];
static volatile bool slave_ready, master_done;

static void spi_event(nrfx_spi_event_t const *event, void *context) {
    (void)event;
    (void)context;
    master_done = true;
}

static void spis_event(nrfx_spis_event_t const *event, void *context) {
    (void)context;
    if (event->evt_type == NRFX_SPIS_BUFFERS_SET_DONE) {
        slave_ready = true;
        return;
    }
    for (unsigned n = 0; n < event->rx_amount; n++) {
        uint8_t byte = heard[n];
        answer[n] = byte >= 'a' && byte <= 'z' ? byte - 'a' + 'A' : byte;
    }
    CHECK(nrfx_spis_buffers_set(&spis, answer, event->rx_amount, heard, sizeof(heard)));
}

int main(void) {
    print_init();

    nrfx_spis_config_t spis_config =
        NRFX_SPIS_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(0, 28), NRF_GPIO_PIN_MAP(0, 29),
                                 NRF_GPIO_PIN_MAP(0, 4), NRF_GPIO_PIN_MAP(0, 3));
    spis_config.csn_pullup = NRF_GPIO_PIN_PULLUP;
    spis_config.orc = '.';
    CHECK(nrfx_spis_init(&spis, &spis_config, spis_event, NULL));
    CHECK(nrfx_spis_buffers_set(&spis, answer, 5, heard, sizeof(heard)));

    nrfx_spi_config_t spi_config =
        NRFX_SPI_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(1, 13), NRF_GPIO_PIN_MAP(1, 15),
                                 NRF_GPIO_PIN_MAP(1, 14), NRF_GPIO_PIN_MAP(0, 2));
    spi_config.orc = '-';
    CHECK(nrfx_spi_init(&spi, &spi_config, spi_event, NULL));

    static char words[][6] = {"hello", "again", "adieu"};
    for (unsigned n = 0; n < 3; n++) {
        while (!slave_ready) {
            __WFE();
        }
        slave_ready = false;
        static char line[] = "........\r\n";
        /* Three bytes more to receive than to send. */
        nrfx_spi_xfer_desc_t transfer =
            NRFX_SPI_SINGLE_XFER(words[n], 5, (uint8_t *)line, 8);
        master_done = false;
        CHECK(nrfx_spi_xfer(&spi, &transfer, 0));
        while (!master_done) {
            __WFE();
        }
        print(line, line + 10);
    }
    while (true) {
        __WFE();
    }
}
