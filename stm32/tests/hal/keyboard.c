// The host of a USB keyboard, with the HAL's driver for hosts alone: on the USB
// of the U545, on the OTG_FS of the U575 and on the OTG_HS of the U5A5. It
// reports the keys that are pressed, and switches the keyboard's LED as its
// Caps Lock key is pressed.
#include "host.h"

// Of HID 1.11 section 7.2, and a request to the interface.
enum { SET_REPORT = 9, SET_IDLE, SET_PROTOCOL };
enum { CLASS_OUT = 0x21 };

// The HAL's channel for the reports.
enum { REPORTS = 2 };

#define CAPS_LOCK 0x39

// Make the device that is connected a keyboard that reports keys, and return
// the interval of its reports in milliseconds.
static uint8_t enumerate(void) {
    attach();

    control(IN, GET_DESCRIPTOR, CONFIGURATION << 8, 9);
    uint16_t length = data[2] | data[3] << 8;
    EXPECT(length <= sizeof data);
    control(IN, GET_DESCRIPTOR, CONFIGURATION << 8, length);
    uint8_t configuration = data[5], interval = 0;
    for (uint32_t at = 0; at < length; at += data[at]) {
        const uint8_t *descriptor = data + at;
        // The HID class, the boot subclass and the keyboard protocol.
        if (descriptor[1] == INTERFACE)
            EXPECT(descriptor[5] == 3 && descriptor[6] == 1 && descriptor[7] == 1);
        if (descriptor[1] == ENDPOINT) {
            TRY(HAL_HCD_HC_Init(&usb, REPORTS, descriptor[2], ADDRESS, speed, EP_TYPE_INTR,
                                descriptor[4]));
            interval = descriptor[6];
        }
    }
    EXPECT(interval);
    usb.hc[REPORTS].toggle_in = 0;
    control(OUT, SET_CONFIGURATION, configuration, 0);
    // The boot protocol, and a report only as the keys change.
    control(CLASS_OUT, SET_PROTOCOL, 0, 0);
    control(CLASS_OUT, SET_IDLE, 0, 0);
    return interval;
}

// Report the keys until the device is gone.
static void keys(uint8_t interval) {
    static uint8_t pressed[8];
    uint8_t leds = 0;
    say("keyboard\n");
    while (is_connected) {
        // An error is that of a device which has just gone.
        (void)HAL_HCD_HC_SubmitRequest(&usb, REPORTS, 1, EP_TYPE_INTR, 1, pressed, sizeof pressed, 0);
        HAL_Delay(interval - 1);
        if (HAL_HCD_HC_GetURBState(&usb, REPORTS) != URB_DONE)
            continue;
        EXPECT(HAL_HCD_HC_GetXferCount(&usb, REPORTS) == sizeof pressed);
        if (pressed[2] == CAPS_LOCK) {
            // The LED of Caps Lock: HID 1.11 appendix B.1.
            data[0] = leds ^= 2;
            control(CLASS_OUT, SET_REPORT, 2 << 8, 1);
        } else if (pressed[2]) {
            report("key", pressed[2]);
        }
    }
}

int main(void) {
    start();
    start_usb();
    start_host(HCD_SPEED_FULL);
    for (;;) {
        TRY(HAL_HCD_Start(&usb));
        say("ready\n");
        while (!is_connected)
            __WFI();
        keys(enumerate());
        say("gone\n");
        TRY(HAL_HCD_Stop(&usb));
    }
}
