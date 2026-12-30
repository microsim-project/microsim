/* TWIM0 talks at 400 kbps to a 24LC256 and to TWIS1 on the same chip. UARTE0
 * prints what they answer:
 *
 * - four bytes of the EEPROM, before and after it writes others there,
 * - what it sent to TWIS1, in upper case,
 * - whether an address answers that nothing has. */

#include <nrfx_twim.h>
#include <nrfx_twis.h>

#include "print.h"

#define EEPROM 0x50
#define SLAVE 0x42

static nrfx_twim_t twim = NRFX_TWIM_INSTANCE(NRF_TWIM0);
static nrfx_twis_t twis = NRFX_TWIS_INSTANCE(NRF_TWIS1);

void SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0_IRQHandler(void) { nrfx_twim_irq_handler(&twim); }
void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) { nrfx_twis_irq_handler(&twis); }

static volatile bool done;
static volatile nrfx_twim_event_type_t result;

static void twim_event(nrfx_twim_event_t const *event, void *context) {
    (void)context;
    result = event->type;
    done = true;
}

static uint8_t heard[8];
static size_t length;

static void twis_event(nrfx_twis_event_t const *event) {
    switch (event->type) {
    case NRFX_TWIS_EVT_WRITE_REQ:
        CHECK(!event->data.buf_req);
        CHECK(nrfx_twis_rx_prepare(&twis, heard, sizeof(heard)));
        break;
    case NRFX_TWIS_EVT_WRITE_DONE:
        length = event->data.rx_amount;
        for (unsigned n = 0; n < length; n++) {
            heard[n] -= 'a' - 'A';
        }
        break;
    case NRFX_TWIS_EVT_READ_REQ:
        CHECK(!event->data.buf_req);
        CHECK(nrfx_twis_tx_prepare(&twis, heard, length));
        break;
    case NRFX_TWIS_EVT_READ_DONE:
        CHECK(event->data.tx_amount != length);
        break;
    default:
        __BKPT(2);
    }
}

/* Do a transfer, and return whether the slave took all of it. */
static bool transfer(nrfx_twim_xfer_desc_t descriptor) {
    done = false;
    CHECK(nrfx_twim_xfer(&twim, &descriptor, 0));
    while (!done) {
        __WFE();
    }
    return result == NRFX_TWIM_EVT_DONE;
}

static void eeprom_print(void) {
    static uint8_t address[] = {0x01, 0x20}, bytes[4];
    static char line[10];
    CHECK(!transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_TXRX(
        EEPROM, address, sizeof(address), bytes, sizeof(bytes))));
    char *end = hex(line, bytes, sizeof(bytes));
    *end++ = '\r';
    *end++ = '\n';
    print(line, end);
}

int main(void) {
    print_init();

    nrfx_twis_config_t twis_config =
        NRFX_TWIS_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(0, 29), NRF_GPIO_PIN_MAP(0, 28), SLAVE);
    CHECK(nrfx_twis_init(&twis, &twis_config, twis_event));
    nrfx_twis_enable(&twis);

    nrfx_twim_config_t twim_config =
        NRFX_TWIM_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(0, 5), NRF_GPIO_PIN_MAP(0, 4));
    twim_config.frequency = NRF_TWIM_FREQ_400K;
    CHECK(nrfx_twim_init(&twim, &twim_config, twim_event, NULL));
    nrfx_twim_enable(&twim);

    eeprom_print();
    static uint8_t page[] = {0x01, 0x20, 0xCA, 0xFE, 0xF0, 0x0D};
    CHECK(!transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_TX(EEPROM, page, sizeof(page))));
    /* It answers no address until it has written the bytes. */
    while (!transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_TX(EEPROM, page, 2))) {
        CHECK(result != NRFX_TWIM_EVT_ADDRESS_NACK);
    }
    eeprom_print();

    static uint8_t hello[] = {'h', 'e', 'l', 'l', 'o'};
    static char line[] = ".....\r\n";
    CHECK(!transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_TX(SLAVE, hello, 5)));
    CHECK(!transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_RX(SLAVE, (uint8_t *)line, 5)));
    print(line, line + 7);

    CHECK(transfer((nrfx_twim_xfer_desc_t)NRFX_TWIM_XFER_DESC_TX(0x23, hello, 5)));
    CHECK(result != NRFX_TWIM_EVT_ADDRESS_NACK);
    static char none[] = "nobody at 23\r\n";
    print(none, none + 14);
    while (true) {
        __WFE();
    }
}
