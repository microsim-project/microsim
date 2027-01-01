// The host of a USB keyboard, with the HAL's driver for hosts alone: on the USB
// of the U545, and on the OTG_FS of the U575. The bus is on PA11 and PA12, and
// both run from the HSI48. It reports the keys that are pressed, and switches
// the keyboard's LED as its Caps Lock key is pressed.
#include "bench.h"

// The requests, and the types of descriptors: USB 2.0 tables 9-4 and 9-5, and
// HID 1.11 section 7.2.
enum { SET_ADDRESS = 5, GET_DESCRIPTOR, SET_CONFIGURATION = 9 };
enum { SET_REPORT = 9, SET_IDLE, SET_PROTOCOL };
enum { DEVICE = 1, CONFIGURATION, INTERFACE = 4, ENDPOINT };
// The first byte of a request: to the device or its interface.
enum { OUT = 0x00, IN = 0x80, CLASS_OUT = 0x21 };

#define ADDRESS 1
#define CAPS_LOCK 0x39

// The HAL's channels: two for endpoint 0, and one for the reports.
enum { CONTROL_OUT, CONTROL_IN, REPORTS };

static HCD_HandleTypeDef usb;
static volatile uint8_t is_connected, is_enabled;
static uint8_t speed;
static uint8_t data[64];

#ifdef USB_DRD_FS
#define USB_IRQ USB_IRQn
void USB_IRQHandler(void) {
#else
#define USB_IRQ OTG_FS_IRQn
void OTG_FS_IRQHandler(void) {
#endif
    HAL_HCD_IRQHandler(&usb);
}

void HAL_HCD_Connect_Callback(HCD_HandleTypeDef *of) {
    (void)of;
    is_connected = 1;
}

void HAL_HCD_Disconnect_Callback(HCD_HandleTypeDef *of) {
    (void)of;
    is_connected = is_enabled = 0;
}

void HAL_HCD_PortEnabled_Callback(HCD_HandleTypeDef *of) {
    (void)of;
    is_enabled = 1;
}

// The HAL's, asleep.
void HAL_Delay(uint32_t ms) {
    for (uint32_t since = HAL_GetTick(); HAL_GetTick() - since <= ms;)
        __WFI();
}

// Do one stage of a control transfer. After a NAK the HAL asks again for what it
// receives, and leaves it to its user to send again what it sends.
static void stage(uint8_t channel, uint8_t token, uint8_t *bytes, uint16_t length) {
    HCD_URBStateTypeDef state = URB_IDLE;
    int submits = 1;
    for (uint32_t since = HAL_GetTick(); state != URB_DONE;) {
        if (submits)
            TRY(HAL_HCD_HC_SubmitRequest(&usb, channel, channel == CONTROL_IN, EP_TYPE_CTRL, token,
                                         bytes, length, 0));
        state = HAL_HCD_HC_GetURBState(&usb, channel);
        submits = state == URB_NOTREADY && channel == CONTROL_OUT;
        EXPECT(HAL_GetTick() - since < 50);
    }
}

// Do a control transfer, whose data is in `data`.
static void control(uint8_t type, uint8_t request, uint16_t value, uint16_t length) {
    static uint8_t setup[8];
    setup[0] = type;
    setup[1] = request;
    setup[2] = value;
    setup[3] = value >> 8;
    setup[6] = length;
    stage(CONTROL_OUT, 0, setup, sizeof setup);
    // The data and the status stage begin with DATA1.
    usb.hc[CONTROL_OUT].toggle_out = usb.hc[CONTROL_IN].toggle_in = 1;
    if (length)
        stage(type & IN ? CONTROL_IN : CONTROL_OUT, 1, data, length);
    if (type & IN)
        EXPECT(HAL_HCD_HC_GetXferCount(&usb, CONTROL_IN) == length);
    stage(type & IN ? CONTROL_OUT : CONTROL_IN, 1, NULL, 0);
}

// The IN comes first, as in ST's host library. If channel 0 did, the HAL would
// take what the U545 sends for what it receives.
static void open_control(uint8_t address, uint16_t packet) {
    TRY(HAL_HCD_HC_Init(&usb, CONTROL_IN, 0x80, address, speed, EP_TYPE_CTRL, packet));
    TRY(HAL_HCD_HC_Init(&usb, CONTROL_OUT, 0x00, address, speed, EP_TYPE_CTRL, packet));
}

// Make the device that is connected a keyboard that reports keys, and return
// the interval of its reports in milliseconds.
static uint8_t enumerate(void) {
    // "a minimum duration of 100 ms" for the power to settle: USB 2.0 section
    // 7.1.7.3.
    HAL_Delay(100);
    TRY(HAL_HCD_ResetPort(&usb));
    AWAIT(is_enabled);
    speed = HAL_HCD_GetCurrentSpeed(&usb);
    say(speed == HCD_DEVICE_SPEED_LOW ? "low speed\n" : "full speed\n");
    // The reset's recovery: USB 2.0 section 7.1.7.5.
    HAL_Delay(10);

    // The first 8 bytes have the size of a packet, which is at least that.
    open_control(0, 8);
    control(IN, GET_DESCRIPTOR, DEVICE << 8, 8);
    uint8_t packet = data[7];
    control(OUT, SET_ADDRESS, ADDRESS, 0);
    // "a recovery interval of 2 ms": USB 2.0 section 9.2.6.3.
    HAL_Delay(2);
    open_control(ADDRESS, packet);
    control(IN, GET_DESCRIPTOR, DEVICE << 8, 18);
    report("vendor", data[8] | data[9] << 8);
    report("product", data[10] | data[11] << 8);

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
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI48,
        .HSI48State = RCC_HSI48_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&oscillator));
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_ICLK,
        .IclkClockSelection = RCC_ICLK_CLKSOURCE_HSI48,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    HAL_PWREx_EnableVddUSB();
    setup(GPIOA, GPIO_PIN_11 | GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF10_USB);
#ifdef USB_DRD_FS
    __HAL_RCC_USB_FS_CLK_ENABLE();
    usb.Instance = USB_DRD_FS;
    usb.Init.Host_channels = 8;
#else
    __HAL_RCC_USB_CLK_ENABLE();
    usb.Instance = USB_OTG_FS;
    usb.Init.Host_channels = 12;
#endif
    usb.Init.speed = HCD_SPEED_FULL;
    usb.Init.phy_itface = HCD_PHY_EMBEDDED;
    TRY(HAL_HCD_Init(&usb));
    HAL_NVIC_EnableIRQ(USB_IRQ);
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
