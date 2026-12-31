/* A serial port over the USB, with TinyUSB, that echoes in upper case. The LED
 * is on while the bus is not suspended, and a low level on TX's pin, as by a
 * button, wakes a suspended host. */
#include <string.h>

#include <hal/nrf_power.h>

#include "../bench.h"
#include "tusb.h"

enum { NOTIFICATION = 0x81, OUT = 0x02, IN = 0x82 };

/* TinyUSB's names for the events of its supply. */
enum { DETECTED, REMOVED, SUPPLY_READY };

void tusb_hal_nrf_power_event(uint32_t event);

static const tusb_desc_device_t device = {
    .bLength = sizeof device,
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    /* The interface association of CDC. */
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0xCAFE,
    .idProduct = 0x5284,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

#define LENGTH (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
static const uint8_t configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, LENGTH, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_CDC_DESCRIPTOR(0, 0, NOTIFICATION, 8, OUT, IN, 64),
};

static const char *const strings[] = {"", "microsim", "nRF52840 serial port", "840"};

const uint8_t *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&device;
}

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return configuration;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t language) {
    static uint16_t descriptor[32];
    (void)language;
    if (index >= sizeof strings / sizeof *strings) return NULL;
    size_t length = strlen(strings[index]);
    for (size_t i = 0; i < length; i++) descriptor[1 + i] = strings[index][i];
    if (index == 0) {
        /* English, of the United States. */
        descriptor[1] = 0x0409;
        length = 1;
    }
    descriptor[0] = TUSB_DESC_STRING << 8 | (2 * length + 2);
    return descriptor;
}

void tud_suspend_cb(bool may_wake) {
    (void)may_wake;
    nrf_gpio_pin_set(LED);
}

void tud_resume_cb(void) {
    nrf_gpio_pin_clear(LED);
}

void USBD_IRQHandler(void) {
    tud_int_handler(0);
}

void POWER_CLOCK_IRQHandler(void) {
    static const struct { nrf_power_event_t event; uint32_t name; } events[] = {
        {NRF_POWER_EVENT_USBDETECTED, DETECTED},
        {NRF_POWER_EVENT_USBREMOVED, REMOVED},
        {NRF_POWER_EVENT_USBPWRRDY, SUPPLY_READY},
    };
    for (size_t i = 0; i < sizeof events / sizeof *events; i++) {
        if (nrf_power_event_get_and_clear(NRF_POWER, events[i].event)) {
            tusb_hal_nrf_power_event(events[i].name);
        }
    }
}

static void echo(void) {
    while (tud_cdc_available() && tud_cdc_write_available()) {
        char byte = tud_cdc_read_char();
        if (byte >= 'a' && byte <= 'z') byte -= 'a' - 'A';
        tud_cdc_write_char(byte);
    }
    tud_cdc_write_flush();
}

int main(void) {
    nrf_gpio_pin_clear(LED);
    nrf_gpio_cfg_output(LED);
    nrf_gpio_cfg_input(TX, NRF_GPIO_PIN_PULLUP);

    tusb_init();
    nrf_power_int_enable(NRF_POWER, NRF_POWER_INT_USBDETECTED_MASK |
                                        NRF_POWER_INT_USBREMOVED_MASK |
                                        NRF_POWER_INT_USBPWRRDY_MASK);
    NVIC_EnableIRQ(POWER_CLOCK_IRQn);
    /* The supply may have been there before. */
    if (nrf_power_usbregstatus_vbusdet_get(NRF_POWER)) {
        tusb_hal_nrf_power_event(DETECTED);
    }
    for (;;) {
        tud_task();
        echo();
        if (tud_suspended() && !nrf_gpio_pin_read(TX)) {
            tud_remote_wakeup();
        }
    }
}
