/* A serial port over USB, with TinyUSB, that echoes in upper case. USB_PORT says
 * over which: USB0 has the FRO as its clock, which it adjusts to the host's, and
 * USB1 a crystal of 16 MHz. */

#include <string.h>

#include <fsl_reset.h>

#include "../board.h"
#include "tusb.h"

#define CRYSTAL_HZ 16000000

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
#if TUD_OPT_HIGH_SPEED
static const uint8_t configuration_high[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, LENGTH, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 0, NOTIFICATION, 8, OUT, IN, 512),
};
#endif

static const char *const strings[] = {"", "microsim", "LPC55S69 serial port", "5569"};

const uint8_t *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&device;
}

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
#if TUD_OPT_HIGH_SPEED
    if (tud_speed_get() == TUSB_SPEED_HIGH) return configuration_high;
#endif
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

/* As the board support of TinyUSB does it. */
#if USB_PORT == 1
void USB1_IRQHandler(void) {
    tud_int_handler(1);
}

static void usb_init(void) {
    POWER_DisablePD(kPDRUNCFG_PD_XTAL32M);
    POWER_DisablePD(kPDRUNCFG_PD_LDOXO32M);
    CLOCK_SetupExtClocking(CRYSTAL_HZ);

    POWER_DisablePD(kPDRUNCFG_PD_USB1_PHY);
    RESET_PeripheralReset(kUSB1H_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kUSB1D_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kUSB1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kUSB1RAM_RST_SHIFT_RSTn);

    CLOCK_EnableClock(kCLOCK_Usbh1);
    USBHSH->PORTMODE = USBHSH_PORTMODE_SW_PDCOM_MASK;
    USBHSH->PORTMODE |= USBHSH_PORTMODE_DEV_ENABLE_MASK;
    CLOCK_DisableClock(kCLOCK_Usbh1);

    CLOCK_EnableUsbhs0PhyPllClock(kCLOCK_UsbPhySrcExt, CRYSTAL_HZ);
    CLOCK_EnableUsbhs0DeviceClock(kCLOCK_UsbSrcUnused, 0);
    CLOCK_EnableClock(kCLOCK_UsbRam1);

    USBPHY->CTRL |= USBPHY_CTRL_SET_ENUTMILEVEL2_MASK | USBPHY_CTRL_SET_ENUTMILEVEL3_MASK;
    USBPHY->PWD = 0;
    USBPHY->CTRL_SET = USBPHY_CTRL_SET_ENAUTOCLR_CLKGATE_MASK;
    USBPHY->CTRL_SET = USBPHY_CTRL_SET_ENAUTOCLR_PHY_PWD_MASK;

    /* The USB RAM as normal memory, without a cache, so that the core may make
     * accesses there that are not aligned. */
    ARM_MPU_SetMemAttr(0, 0x44);
    ARM_MPU_SetRegion(0, ARM_MPU_RBAR(0x40100000, ARM_MPU_SH_NON, 0, 1, 1),
                      ARM_MPU_RLAR(0x40104000, 0));
    ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_HFNMIENA_Msk);
}
#else
void USB0_IRQHandler(void) {
    tud_int_handler(0);
}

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
#endif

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
