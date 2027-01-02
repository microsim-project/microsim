// What the programs with the HAL's driver for USB hosts share: control transfers,
// and a device that gets an address. Each program includes it once.
#pragma once
#include "bench.h"

// The requests, and the types of descriptors: USB 2.0 tables 9-4 and 9-5.
enum { SET_ADDRESS = 5, GET_DESCRIPTOR, SET_CONFIGURATION = 9 };
enum { DEVICE = 1, CONFIGURATION, INTERFACE = 4, ENDPOINT };
// The first byte of a request to the device.
enum { OUT = 0x00, IN = 0x80 };

#define ADDRESS 1

// The HAL's channels for endpoint 0.
enum { CONTROL_OUT, CONTROL_IN };

static HCD_HandleTypeDef usb;
static volatile uint8_t is_connected, is_enabled;
static uint8_t speed;
static uint8_t data[64];

void USB_PORT_IRQHandler(void) {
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

// Reset the device that is connected, which reports its speed, give it an
// address and report what it is.
static void attach(void) {
    // "a minimum duration of 100 ms" for the power to settle: USB 2.0 section
    // 7.1.7.3.
    HAL_Delay(100);
    TRY(HAL_HCD_ResetPort(&usb));
    AWAIT(is_enabled);
    speed = HAL_HCD_GetCurrentSpeed(&usb);
    say(speed == HCD_DEVICE_SPEED_LOW    ? "low speed\n"
        : speed == HCD_DEVICE_SPEED_HIGH ? "high speed\n"
                                         : "full speed\n");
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
}

// Set up the port for devices of up to `most`, one of HCD_SPEED_*.
static void start_host(uint32_t most) {
    usb.Instance = USB_PORT;
#if defined(USB_DRD_FS)
    usb.Init.Host_channels = 8;
#elif defined(USB_OTG_HS)
    usb.Init.Host_channels = 16;
#else
    usb.Init.Host_channels = 12;
#endif
    usb.Init.speed = most;
    usb.Init.phy_itface = USB_PORT_PHY;
    TRY(HAL_HCD_Init(&usb));
    HAL_NVIC_EnableIRQ(USB_PORT_IRQn);
}
