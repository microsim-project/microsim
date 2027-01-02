// The host of a USB serial port at high speed, on the OTG_HS, with the HAL's
// driver for hosts alone. It sends packets of 512 bytes, and asks for what comes
// back at the same time, which is their upper case.
#include "host.h"

// The endpoints of the serial port, and the HAL's channels for them.
enum { PORT_OUT = 0x02, PORT_IN = 0x82 };
enum { SENDS = 2, RECEIVES };

#define PACKET 512
#define PACKETS 4

static __ALIGNED(4) uint8_t sent[PACKET], received[PACKET];

static uint8_t letter(uint32_t i) {
    return 'a' + i % 23;
}

static void submit(uint8_t channel, uint8_t *bytes) {
    TRY(HAL_HCD_HC_SubmitRequest(&usb, channel, channel == RECEIVES, EP_TYPE_BULK, 1, bytes, PACKET,
                                 0));
}

// Send packet `n` and take its answer. After a NAK the HAL leaves it to its user
// to send the packet again.
static void exchange(uint32_t n) {
    for (uint32_t i = 0; i < PACKET; i++)
        sent[i] = letter(n * PACKET + i);
    submit(RECEIVES, received);
    submit(SENDS, sent);
    HCD_URBStateTypeDef out = URB_IDLE, in = URB_IDLE;
    for (uint32_t since = HAL_GetTick(); out != URB_DONE || in != URB_DONE;) {
        if (out != URB_DONE)
            out = HAL_HCD_HC_GetURBState(&usb, SENDS);
        if (out == URB_NOTREADY)
            submit(SENDS, sent);
        in = HAL_HCD_HC_GetURBState(&usb, RECEIVES);
        EXPECT(HAL_GetTick() - since < 50);
    }
    EXPECT(HAL_HCD_HC_GetXferCount(&usb, RECEIVES) == PACKET);
    for (uint32_t i = 0; i < PACKET; i++)
        EXPECT(received[i] == sent[i] - 'a' + 'A');
}

int main(void) {
    start();
    start_usb();
    start_host(HCD_SPEED_HIGH);
    TRY(HAL_HCD_Start(&usb));
    say("ready\n");
    while (!is_connected)
        __WFI();
    attach();
    control(OUT, SET_CONFIGURATION, 1, 0);
    TRY(HAL_HCD_HC_Init(&usb, SENDS, PORT_OUT, ADDRESS, speed, EP_TYPE_BULK, PACKET));
    TRY(HAL_HCD_HC_Init(&usb, RECEIVES, PORT_IN, ADDRESS, speed, EP_TYPE_BULK, PACKET));
    usb.hc[SENDS].toggle_out = usb.hc[RECEIVES].toggle_in = 0;
    for (uint32_t n = 0; n < PACKETS; n++)
        exchange(n);
    say("echoed\n");
    for (;;)
        __WFI();
}
