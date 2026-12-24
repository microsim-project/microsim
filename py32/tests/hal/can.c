// The CAN controller at 500 kbit/s from the PLL, on PB8 and PB9. It sends from
// both buffers, sends back what its filters let through, recovers from bus off,
// and hears itself in the internal loopback.
#include "bench.h"

#include <string.h>

static CAN_HandleTypeDef can;
static volatile uint32_t is_received, is_primary_sent, is_secondary_sent, is_changed;

void CAN_IRQHandler(void) {
    HAL_CAN_IRQHandler(&can);
}

void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_received = 1;
}

void HAL_CAN_PtbTxCpltCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_primary_sent = 1;
}

void HAL_CAN_StbTxCpltCallback(CAN_HandleTypeDef *handle, uint32_t request) {
    (void)handle;
    is_secondary_sent = request == CAN_TXFIFO_STB_SEND_ALL;
}

void HAL_CAN_ErrorChangeCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_changed = 1;
}

static void init(uint32_t mode) {
    can = (CAN_HandleTypeDef){
        .Instance = CAN1,
        .Init = {
            .FrameFormat = CAN_FRAME_CLASSIC,
            .Mode = mode,
            .Prescaler = 6,
            .NominalSyncJumpWidth = 4,
            .NominalTimeSeg1 = 12,
            .NominalTimeSeg2 = 4,
        },
    };
    TRY(HAL_CAN_Init(&can));
}

// Let through the identifiers that are `id` where `ignored` is 0.
static void filter(uint32_t channel, uint32_t type, uint32_t id, uint32_t ignored) {
    CAN_FilterTypeDef filter = {
        .IdType = type,
        .FilterChannel = channel,
        .Rank = CAN_FILTER_RANK_CHANNEL_NUMBER,
        .FilterID = id,
        .FilterFormat = type,
        .MaskID = ignored,
        .MaskFormat = 0x1F1707FF & ~CAN_LLC_FORMAT_IDE,
    };
    TRY(HAL_CAN_ConfigFilter(&can, &filter));
}

static void add(uint32_t type, uint32_t id, const void *data, uint32_t length, uint32_t buffer) {
    static uint8_t handle;
    CAN_TxHeaderTypeDef header = {
        .Identifier = id,
        .IdType = type,
        .TxFrameType = CAN_DATA_FRAME,
        .FrameFormat = CAN_FRAME_CLASSIC,
        .Handle = ++handle,
        .DataLength = length,
    };
    TRY(HAL_CAN_AddMessageToTxFifo(&can, &header, (uint8_t *)data, buffer));
}

static void begin(void) {
    TRY(HAL_CAN_Start(&can));
    TRY(HAL_CAN_ActivateNotification(&can, CAN_IT_RX_COMPLETE | CAN_IT_TX_PTB_COMPLETE |
                                               CAN_IT_TX_STB_COMPLETE | CAN_IT_ERROR_TOGGLE));
}

// Send back each message that has arrived, with the next identifier.
static uint32_t answer(void) {
    uint32_t count = 0;
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    while (__HAL_CAN_GET_RX_FIFO_FILL_LEVEL(&can) != CAN_RX_FIFO_EMPTY) {
        TRY(HAL_CAN_GetRxMessage(&can, &header, data));
        EXPECT(!header.LoopBackIndicator);
        add(header.IdType, header.Identifier + 1, data, header.DataLength, CAN_TX_FIFO_PTB);
        TRY(HAL_CAN_ActivateTxRequest(&can, CAN_TXFIFO_PTB_SEND));
        AWAIT(is_primary_sent);
        count++;
    }
    return count;
}

int main(void) {
    start();
    setup(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF4_CAN);
    __HAL_RCC_CAN1_CLK_ENABLE();
    HAL_NVIC_EnableIRQ(CAN_IRQn);

    init(CAN_MODE_NORMAL);
    filter(CAN_FILTER_CHANNEL_0, CAN_STANDARD_ID, 0x120, 0xF);
    filter(CAN_FILTER_CHANNEL_3, CAN_EXTENDED_ID, 0x12345678, 0);
    begin();

    // The STB's messages go by their priority.
    TRY(HAL_CAN_ConfigTxFifoPriority(&can, CAN_STB_PRIORITY_ID));
    add(CAN_STANDARD_ID, 0x300, "third", 5, CAN_TX_FIFO_STB);
    add(CAN_STANDARD_ID, 0x200, "second", 6, CAN_TX_FIFO_STB);
    add(CAN_EXTENDED_ID, 0x100 << 18, "first", 5, CAN_TX_FIFO_STB);
    EXPECT(__HAL_CAN_GET_STB_FIFO_FREE_LEVEL(&can) == CAN_STB_FIFO_FULL);
    TRY(HAL_CAN_ActivateTxRequest(&can, CAN_TXFIFO_STB_SEND_ALL));
    AWAIT(is_secondary_sent);
    say("sent\n");

    for (uint32_t count = 0; count < 3;) {
        AWAIT(is_received);
        count += answer();
    }
    say("answered\n");

    // The bench holds the bus dominant while this sends.
    static const uint8_t ones[8] = {255, 255, 255, 255, 255, 255, 255, 255};
    add(CAN_STANDARD_ID, 0, ones, 8, CAN_TX_FIFO_PTB);
    TRY(HAL_CAN_ActivateTxRequest(&can, CAN_TXFIFO_PTB_SEND));
    CAN_ProtocolStatusTypeDef status;
    do {
        AWAIT(is_changed);
        TRY(HAL_CAN_GetProtocolStatus(&can, &status));
    } while (!status.BusOff);
    say("bus off\n");
    TRY(HAL_CAN_Stop(&can));
    begin();
    do {
        AWAIT(is_changed);
        TRY(HAL_CAN_GetProtocolStatus(&can, &status));
    } while (status.BusOff);
    EXPECT(status.TxErrorCnt == 0 && !status.ErrorPassive);
    say("recovered\n");
    AWAIT(is_received);
    EXPECT(answer() == 1);

    TRY(HAL_CAN_Stop(&can));
    init(CAN_MODE_LOOPBACK_INT);
    begin();
    add(CAN_STANDARD_ID, 0x12F, "myself", 6, CAN_TX_FIFO_PTB);
    TRY(HAL_CAN_ActivateTxRequest(&can, CAN_TXFIFO_PTB_SEND));
    AWAIT(is_received);
    CAN_RxHeaderTypeDef header;
    uint8_t data[8] = {0};
    TRY(HAL_CAN_GetRxMessage(&can, &header, data));
    EXPECT(header.LoopBackIndicator && header.Identifier == 0x12F && header.DataLength == 6);
    EXPECT(memcmp(data, "myself", 6) == 0);
    say("heard itself\n");
    for (;;)
        ;
}
