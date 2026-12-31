/* A USB device that sends back what it gets on its bulk endpoint 1.
 *
 * Nordic's vendor ID is only for these tests. */
#include <nrfx_clock.h>
#include <nrfx_usbd.h>
#include <hal/nrf_power.h>

#include "bench.h"

static uint8_t const device[] = {
    18, 1, 0x00, 0x02, 0xFF, 0, 0, 64, 0x15, 0x19, 0xEF, 0xBE, 0x00, 0x01, 1, 2, 0, 1,
};
static uint8_t const configuration[] = {
    9, 2, 32, 0, 1, 1, 0, 0x80, 50, /* The configuration, which takes 100 mA. */
    9, 4, 0, 0, 2, 0xFF, 0, 0, 0,   /* An interface of the vendor's. */
    7, 5, 0x01, 2, 64, 0, 0,        /* Endpoint 1 OUT and IN, bulk. */
    7, 5, 0x81, 2, 64, 0, 0,
};
static uint8_t const languages[] = {4, 3, 0x09, 0x04};
static uint8_t const maker[] = {8, 3, 'n', 0, 'r', 0, 'f', 0};
static uint8_t const product[] = {10, 3, 'E', 0, 'c', 0, 'h', 0, 'o', 0};

static volatile bool hfclk_runs;
static uint8_t packet[64];

static void clock_event(nrfx_clock_evt_type_t event) {
    hfclk_runs |= event == NRFX_CLOCK_EVT_HFCLK_STARTED;
}

static void control_send(uint8_t const *data, size_t size, size_t asked) {
    NRFX_USBD_TRANSFER_IN(transfer, data, size < asked ? size : asked, 0);
    CHECK(nrfx_usbd_ep_transfer(NRFX_USBD_EPIN0, &transfer));
}

static void descriptor_get(nrfx_usbd_setup_t const *setup) {
    switch (setup->wValue) {
    case 0x0100: return control_send(device, sizeof(device), setup->wLength);
    case 0x0200: return control_send(configuration, sizeof(configuration), setup->wLength);
    case 0x0300: return control_send(languages, sizeof(languages), setup->wLength);
    case 0x0301: return control_send(maker, sizeof(maker), setup->wLength);
    case 0x0302: return control_send(product, sizeof(product), setup->wLength);
    default: nrfx_usbd_setup_stall();
    }
}

static void configure(void) {
    nrfx_usbd_ep_dtoggle_clear(NRFX_USBD_EPIN1);
    nrfx_usbd_ep_dtoggle_clear(NRFX_USBD_EPOUT1);
    nrfx_usbd_ep_enable(NRFX_USBD_EPIN1);
    nrfx_usbd_ep_enable(NRFX_USBD_EPOUT1);
    nrfx_usbd_setup_clear();
    nrf_gpio_pin_clear(LED);
}

static void request(void) {
    nrfx_usbd_setup_t setup;
    nrfx_usbd_setup_get(&setup);
    switch (setup.bmRequestType << 8 | setup.bRequest) {
    case 0x8006: return descriptor_get(&setup);
    case 0x0005: return; /* The USBD handles SET_ADDRESS itself. */
    case 0x0009: return configure();
    default: nrfx_usbd_setup_stall();
    }
}

static void transferred(nrfx_usbd_ep_t endpoint, nrfx_usbd_ep_status_t status) {
    if (endpoint == NRFX_USBD_EPIN0 && status == NRFX_USBD_EP_OK) {
        nrfx_usbd_setup_clear();
    } else if (endpoint == NRFX_USBD_EPOUT1 && status == NRFX_USBD_EP_WAITING) {
        NRFX_USBD_TRANSFER_OUT(transfer, packet, nrfx_usbd_epout_size_get(endpoint));
        CHECK(nrfx_usbd_ep_transfer(endpoint, &transfer));
    } else if (endpoint == NRFX_USBD_EPOUT1 && status == NRFX_USBD_EP_OK) {
        size_t size;
        nrfx_usbd_ep_status_get(endpoint, &size);
        /* The buffer is sent from before the next packet can overwrite it, as
         * the host waits for the answer to each. */
        NRFX_USBD_TRANSFER_IN(transfer, packet, size, 0);
        CHECK(nrfx_usbd_ep_transfer(NRFX_USBD_EPIN1, &transfer));
    }
}

static void usb_event(nrfx_usbd_evt_t const *event) {
    if (event->type == NRFX_USBD_EVT_RESET) {
        nrfx_usbd_ep_default_config();
    } else if (event->type == NRFX_USBD_EVT_SETUP) {
        request();
    } else if (event->type == NRFX_USBD_EVT_EPTRANSFER) {
        transferred(event->data.eptransfer.ep, event->data.eptransfer.status);
    }
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);
    CHECK(nrfx_clock_init(clock_event));
    nrfx_clock_enable();
    nrfx_clock_start(NRF_CLOCK_DOMAIN_HFCLK);
    while (!hfclk_runs) {
        __WFE();
    }
    CHECK(nrfx_usbd_init(usb_event));
    nrfx_usbd_enable();
    while (!nrf_power_usbregstatus_outrdy_get(NRF_POWER)) {}
    nrfx_usbd_start(false);
    while (true) {
        __WFE();
    }
}
