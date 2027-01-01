// A serial port over the USB, with TinyUSB, that echoes in upper case. At 160
// MHz, with the USB on the HSI48, which the CRS trims by the starts of the
// frames, or on the crystal of the STM32U5A5.
#include <string.h>

#include "../u545.h"
#include "tusb.h"

#if defined(STM32U5A5xx)
#define CHIP "5A5"
#define PRODUCT 0x05A5
#elif defined(STM32U575xx)
#define CHIP "575"
#define PRODUCT 0x0575
#define USB_CLOCK_ENABLE() (RCC_AHB2ENR1 |= RCC_AHB2ENR1_OTGEN)
#else
#define CHIP "545"
#define PRODUCT 0x0545
#define USB_CLOCK_ENABLE() (RCC_APB2ENR |= RCC_APB2ENR_USBEN)
#endif

enum { NOTIFICATION = 0x81, OUT = 0x02, IN = 0x82 };

static const tusb_desc_device_t device = {
    .bLength = sizeof device,
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    // The interface association of CDC.
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0xCAFE,
    .idProduct = PRODUCT,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

#define LENGTH (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
static const uint8_t configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, LENGTH, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 0, NOTIFICATION, 8, OUT, IN, 64),
};

static const char *const strings[] = {"", "microsim", "STM32U" CHIP " serial port", CHIP};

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
        // English, of the United States.
        descriptor[1] = 0x0409;
        length = 1;
    }
    descriptor[0] = TUSB_DESC_STRING << 8 | (2 * length + 2);
    return descriptor;
}

void USB_IRQHandler(void) {
    tud_int_handler(0);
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
    clocks();
#ifdef STM32U5A5xx
    usb_start();
#else
    RCC_CR |= RCC_CR_HSI48ON;
    while (!(RCC_CR & RCC_CR_HSI48RDY)) {
    }
    RCC_APB1ENR1 |= RCC_APB1ENR1_CRSEN;
    CRS_CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;

    // PA11 and PA12: AF10, USB_DM and USB_DP, or OTG_FS_DM and OTG_FS_DP.
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN;
    GPIOA_AFRH = (GPIOA_AFRH & ~(0xFFu << 12)) | 0xAAu << 12;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 22)) | 0xAu << 22;

    PWR_SVMCR |= PWR_SVMCR_USV;
    USB_CLOCK_ENABLE();
#endif
    tusb_init();
    for (;;) {
        tud_task();
        echo();
        __asm__ volatile("cpsid i");
        if (!tud_task_event_ready()) __asm__ volatile("wfi");
        __asm__ volatile("cpsie i");
    }
}
