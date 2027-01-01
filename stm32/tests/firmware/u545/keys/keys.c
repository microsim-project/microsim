// The host of a USB keyboard on the STM32U575's OTG_FS or the STM32U5A5's
// OTG_HS, with TinyUSB. It prints what is typed on USART1 (PA9) at 115200 Bd,
// and switches the keyboard's LED as its Caps Lock key is pressed. At 160 MHz,
// with the OTG_FS on the HSI48.
#include "../u545.h"
#include "tusb.h"

#define BAUD 115200u

static const uint8_t ascii[128][2] = {HID_KEYCODE_TO_ASCII};
static uint8_t leds;
static volatile uint32_t milliseconds;

void SysTick_Handler(void) {
    milliseconds++;
}

uint32_t tusb_time_millis_api(void) {
    return milliseconds;
}

// TinyUSB's, asleep.
void tusb_time_delay_ms_api(uint32_t ms) {
    for (uint32_t since = milliseconds; milliseconds - since <= ms;) __asm__ volatile("wfi");
}

void USB_IRQHandler(void) {
    tuh_int_handler(0);
}

static void print(char byte) {
    while (!(USART1_ISR & USART_ISR_TXE)) {
    }
    USART1_TDR = byte;
}

static void print_text(const char *text) {
    while (*text) print(*text++);
}

static void print_hex(uint16_t value) {
    for (int shift = 12; shift >= 0; shift -= 4) print("0123456789abcdef"[value >> shift & 0xF]);
}

void tuh_hid_mount_cb(uint8_t device, uint8_t instance, const uint8_t *report, uint16_t length) {
    (void)report, (void)length;
    uint16_t vendor, product;
    tuh_vid_pid_get(device, &vendor, &product);
    print_hex(vendor);
    print(':');
    print_hex(product);
    print_text(tuh_speed_get(device) == TUSB_SPEED_LOW ? " low\n" : " full\n");
    tuh_hid_receive_report(device, instance);
}

void tuh_hid_umount_cb(uint8_t device, uint8_t instance) {
    (void)device, (void)instance;
    print_text("gone\n");
}

void tuh_hid_report_received_cb(uint8_t device, uint8_t instance, const uint8_t *report,
                                uint16_t length) {
    (void)length;
    const hid_keyboard_report_t *keys = (const hid_keyboard_report_t *)report;
    uint8_t key = keys->keycode[0];
    if (key == HID_KEY_CAPS_LOCK) {
        leds ^= KEYBOARD_LED_CAPSLOCK;
        tuh_hid_set_report(device, instance, 0, HID_REPORT_TYPE_OUTPUT, &leds, 1);
    } else if (key) {
        bool shift = keys->modifier & (KEYBOARD_MODIFIER_LEFTSHIFT | KEYBOARD_MODIFIER_RIGHTSHIFT);
        print(ascii[key][shift]);
    }
    tuh_hid_receive_report(device, instance);
}

int main(void) {
    clocks();
#ifndef STM32U5A5xx
    RCC_CR |= RCC_CR_HSI48ON;
    while (!(RCC_CR & RCC_CR_HSI48RDY)) {
    }
#endif
    SYST_RVR = HCLK / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = SYST_CSR_CLKSOURCE | SYST_CSR_TICKINT | SYST_CSR_ENABLE;

    // PA9: AF7, USART1_TX. PA11 and PA12: AF10, OTG_FS_DM and OTG_FS_DP.
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN;
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
#ifdef STM32U5A5xx
    GPIOA_AFRH = (GPIOA_AFRH & ~(0xF0u)) | 0x70u;
    GPIOA_MODER = (GPIOA_MODER & ~(0x3u << 18)) | 0x2u << 18;
#else
    GPIOA_AFRH = (GPIOA_AFRH & ~(0xFF0F0u)) | 0xAA070u;
    GPIOA_MODER = (GPIOA_MODER & ~(0xF3u << 18)) | 0xA2u << 18;
#endif
    USART1_BRR = (PCLK2 + BAUD / 2) / BAUD;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE;

#ifdef STM32U5A5xx
    usb_start();
#else
    PWR_SVMCR |= PWR_SVMCR_USV;
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_OTGEN;
#endif
    tusb_init();
    for (;;) {
        tuh_task();
        __asm__ volatile("cpsid i");
        if (!tuh_task_event_ready()) __asm__ volatile("wfi");
        __asm__ volatile("cpsie i");
    }
}
