// A serial port over the OTG_FS, which echoes in upper case, with the HAL's
// driver for devices alone. The USB is on PA11 and PA12 and runs from the HSI48.
// It senses no VBUS.
#include "bench.h"

// The endpoints, and the types of descriptors and requests: USB 2.0 tables 9-4
// and 9-5, and CDC 1.2 and its PSTN 1.2.
enum { CONTROL = 0x80, NOTIFICATION = 0x81, IN = 0x82, OUT = 0x02 };
enum { DEVICE = 1, CONFIGURATION, STRING, INTERFACE, ENDPOINT, ASSOCIATION = 11, CLASS = 0x24 };
enum { GET_STATUS = 0, SET_ADDRESS = 5, GET_DESCRIPTOR, SET_CONFIGURATION = 9 };
enum { SET_LINE_CODING = 0x20, GET_LINE_CODING, SET_CONTROL_LINE_STATE };

#define PACKET 64
#define WORD(value) (uint8_t)(value), (uint8_t)((value) >> 8)

static const uint8_t device[] = {
    18, DEVICE, WORD(0x0200), 0xEF, 2, 1, PACKET, WORD(0xCAFE), WORD(0x0576), WORD(0x0100), 1, 2, 0, 1,
};

#define LENGTH 75
static const uint8_t configuration[] = {
    9, CONFIGURATION, WORD(LENGTH), 2, 1, 0, 0x80, 50,
    8, ASSOCIATION, 0, 2, 2, 2, 0, 0,
    // The interface of the calls, with CDC's header, call management, abstract
    // control model and union.
    9, INTERFACE, 0, 0, 1, 2, 2, 0, 0,
    5, CLASS, 0, WORD(0x0120),
    5, CLASS, 1, 0, 1,
    4, CLASS, 2, 2,
    5, CLASS, 6, 0, 1,
    7, ENDPOINT, NOTIFICATION, EP_TYPE_INTR, WORD(8), 16,
    // The interface of the data.
    9, INTERFACE, 1, 0, 2, 0x0A, 0, 0, 0,
    7, ENDPOINT, OUT, EP_TYPE_BULK, WORD(PACKET), 0,
    7, ENDPOINT, IN, EP_TYPE_BULK, WORD(PACKET), 0,
};
_Static_assert(sizeof configuration == LENGTH, "the length of the configuration");

// The string descriptors: English, of the United States, and the names.
static const uint16_t language[] = {STRING << 8 | 4, 0x0409};
static const uint16_t maker[] = {STRING << 8 | 18, 'm', 'i', 'c', 'r', 'o', 's', 'i', 'm'};
static const uint16_t product[] = {STRING << 8 | 16, 'H', 'A', 'L', ' ', 'P', 'C', 'D'};

static PCD_HandleTypeDef usb = {.Instance = USB_OTG_FS};
static uint8_t line_coding[7];
static uint8_t packet[PACKET];
// What is left to send of the data stage of a control transfer.
static const uint8_t *rest;
static uint32_t left;

void OTG_FS_IRQHandler(void) {
    HAL_PCD_IRQHandler(&usb);
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *of) {
    TRY(HAL_PCD_EP_Open(of, 0x00, PACKET, EP_TYPE_CTRL));
    TRY(HAL_PCD_EP_Open(of, CONTROL, PACKET, EP_TYPE_CTRL));
}

// The next packet of the data stage. The HAL sends one at a time on endpoint 0.
static void send_rest(void) {
    uint32_t length = left < PACKET ? left : PACKET;
    TRY(HAL_PCD_EP_Transmit(&usb, CONTROL, (uint8_t *)rest, length));
    rest += length;
    left -= length;
}

static void send(const void *data, uint32_t length, uint32_t asked) {
    rest = data;
    left = length < asked ? length : asked;
    send_rest();
}

static void send_status(void) {
    TRY(HAL_PCD_EP_Transmit(&usb, CONTROL, NULL, 0));
}

static void send_descriptor(uint32_t which, uint32_t asked) {
    switch (which) {
    case DEVICE << 8:
        return send(device, sizeof device, asked);
    case CONFIGURATION << 8:
        return send(configuration, sizeof configuration, asked);
    case STRING << 8:
        return send(language, sizeof language, asked);
    case STRING << 8 | 1:
        return send(maker, sizeof maker, asked);
    case STRING << 8 | 2:
        return send(product, sizeof product, asked);
    default:
        // The others, such as the device qualifier, it does not have.
        TRY(HAL_PCD_EP_SetStall(&usb, CONTROL));
        TRY(HAL_PCD_EP_SetStall(&usb, 0x00));
    }
}

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *of) {
    static const uint8_t status[2];
    const uint8_t *setup = (const uint8_t *)of->Setup;
    uint32_t value = setup[2] | setup[3] << 8, length = setup[6] | setup[7] << 8;
    switch (setup[1]) {
    case GET_STATUS:
        return send(status, sizeof status, length);
    case SET_ADDRESS:
        TRY(HAL_PCD_SetAddress(of, value));
        return send_status();
    case GET_DESCRIPTOR:
        return send_descriptor(value, length);
    case SET_CONFIGURATION:
        TRY(HAL_PCD_EP_Open(of, NOTIFICATION, 8, EP_TYPE_INTR));
        TRY(HAL_PCD_EP_Open(of, IN, PACKET, EP_TYPE_BULK));
        TRY(HAL_PCD_EP_Open(of, OUT, PACKET, EP_TYPE_BULK));
        TRY(HAL_PCD_EP_Receive(of, OUT, packet, PACKET));
        return send_status();
    case SET_LINE_CODING:
        EXPECT(length == sizeof line_coding);
        TRY(HAL_PCD_EP_Receive(of, 0x00, line_coding, length));
        return;
    case GET_LINE_CODING:
        return send(line_coding, sizeof line_coding, length);
    case SET_CONTROL_LINE_STATE:
        return send_status();
    default:
        fail(__LINE__);
    }
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *of, uint8_t endpoint) {
    if (endpoint == (IN & 0xF)) {
        TRY(HAL_PCD_EP_Receive(of, OUT, packet, PACKET));
    } else if (left) {
        send_rest();
    } else if (rest) {
        // The status stage of a transfer that has sent its data.
        rest = NULL;
        TRY(HAL_PCD_EP_Receive(of, 0x00, NULL, 0));
    }
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *of, uint8_t endpoint) {
    uint32_t count = HAL_PCD_EP_GetRxCount(of, endpoint);
    if (endpoint == 0) {
        // The line coding, or the status stage of a transfer that sent data.
        if (count)
            send_status();
        return;
    }
    for (uint32_t i = 0; i < count; i++)
        if (packet[i] >= 'a' && packet[i] <= 'z')
            packet[i] -= 'a' - 'A';
    TRY(HAL_PCD_EP_Transmit(of, IN, packet, count));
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
    __HAL_RCC_USB_CLK_ENABLE();
    usb.Init.dev_endpoints = 6;
    usb.Init.speed = PCD_SPEED_FULL;
    usb.Init.ep0_mps = PACKET;
    usb.Init.phy_itface = PCD_PHY_EMBEDDED;
    TRY(HAL_PCD_Init(&usb));
    // In words, of the 320 that the FIFOs share.
    TRY(HAL_PCDEx_SetRxFiFo(&usb, 128));
    TRY(HAL_PCDEx_SetTxFiFo(&usb, 0, 64));
    TRY(HAL_PCDEx_SetTxFiFo(&usb, NOTIFICATION & 0xF, 16));
    TRY(HAL_PCDEx_SetTxFiFo(&usb, IN & 0xF, 64));
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
    TRY(HAL_PCD_Start(&usb));
    for (;;)
        ;
}
