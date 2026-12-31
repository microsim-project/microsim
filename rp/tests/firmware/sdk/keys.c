// The host of a USB keyboard, with TinyUSB. It prints on UART0 what is typed,
// and switches the keyboard's LED as its Caps Lock key is pressed.
#include <stdio.h>
#include "pico/stdlib.h"
#include "tusb.h"

static const uint8_t ascii[128][2] = {HID_KEYCODE_TO_ASCII};
static uint8_t leds;

int main(void) {
    stdio_init_all();
    tuh_init(0);
    while (true) tuh_task();
}

void tuh_hid_mount_cb(uint8_t device, uint8_t instance, const uint8_t *report, uint16_t length) {
    uint16_t vendor, product;
    tuh_vid_pid_get(device, &vendor, &product);
    printf("%04x:%04x, %u bytes\n", vendor, product, length);
    tuh_hid_receive_report(device, instance);
}

void tuh_hid_umount_cb(uint8_t device, uint8_t instance) {
    printf("gone\n");
}

void tuh_hid_report_received_cb(uint8_t device, uint8_t instance, const uint8_t *report,
                                uint16_t length) {
    const hid_keyboard_report_t *keys = (const hid_keyboard_report_t *)report;
    uint8_t key = keys->keycode[0];
    if (key == HID_KEY_CAPS_LOCK) {
        leds ^= KEYBOARD_LED_CAPSLOCK;
        tuh_hid_set_report(device, instance, 0, HID_REPORT_TYPE_OUTPUT, &leds, 1);
    } else if (key) {
        bool shift = keys->modifier & (KEYBOARD_MODIFIER_LEFTSHIFT | KEYBOARD_MODIFIER_RIGHTSHIFT);
        putchar(ascii[key][shift]);
    }
    tuh_hid_receive_report(device, instance);
}
