/* A serial port over USB0, with TinyUSB, that echoes in upper case. The
 * controller has the FRO as its clock, which it adjusts to the host's. */

#include <string.h>

#include <fsl_reset.h>

#include "../board.h"
#include "tusb.h"

enum { NOTIFICATION = 0x81, OUT = 0x02, IN = 0x82 };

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
    .idProduct = 0x5569,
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

static const char *const strings[] = {"", "microsim", "LPC55S69 serial port", "5569"};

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

void USB0_IRQHandler(void) {
    tud_int_handler(0);
}

/* As the board support of TinyUSB does it. */
static void usb_init(void) {
    CLOCK_EnableClock(kCLOCK_Iocon);
    /* PIO0_22 is USB0_VBUS. */
    IOCON_PinMuxSet(IOCON, 0, 22, IOCON_FUNC7 | IOCON_DIGITAL_EN);

    POWER_DisablePD(kPDRUNCFG_PD_USB0_PHY);
    RESET_PeripheralReset(kUSB0D_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kUSB0HSL_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kUSB0HMR_RST_SHIFT_RSTn);

    CLOCK_EnableClock(kCLOCK_Usbhsl0);
    USBFSH->PORTMODE |= USBFSH_PORTMODE_DEV_ENABLE_MASK;
    CLOCK_DisableClock(kCLOCK_Usbhsl0);

    CLOCK_EnableUsbfs0DeviceClock(kCLOCK_UsbfsSrcFro, CLOCK_GetFreq(kCLOCK_FroHf));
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
    clock_init();
    usb_init();
    tusb_init();
    while (true) {
        tud_task();
        echo();
        __disable_irq();
        if (!tud_task_event_ready()) __WFI();
        __enable_irq();
    }
}
