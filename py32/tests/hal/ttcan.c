// Time-triggered CAN at 500 kbit/s, on PB8 and PB9. After each reference message
// it sends one slot at a time that all may use, and another in a window of its
// own, until no more reference messages come.
#include "bench.h"

static CAN_HandleTypeDef can;
static volatile uint32_t is_received, is_started, is_sent_once, is_missed;

void CAN_IRQHandler(void) {
    HAL_CAN_IRQHandler(&can);
}

void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_received = 1;
}

void HAL_CAN_TT_TxStartTrigCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_started = 1;
}

void HAL_CAN_TT_TxSingleTrigCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_sent_once = 1;
}

void HAL_CAN_TT_TimestampWraparoundCallback(CAN_HandleTypeDef *handle) {
    (void)handle;
    is_missed = 1;
}

static void add(uint32_t slot, uint32_t id, const char *data) {
    CAN_TxHeaderTypeDef header = {
        .Identifier = id,
        .IdType = CAN_STANDARD_ID,
        .TxFrameType = CAN_DATA_FRAME,
        .FrameFormat = CAN_FRAME_CLASSIC,
        .Handle = slot,
        .DataLength = 4,
    };
    TRY(HAL_CAN_TT_AddMessageToFifo(&can, &header, (uint8_t *)data, slot));
}

int main(void) {
    start();
    setup(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF4_CAN);
    __HAL_RCC_CAN1_CLK_ENABLE();
    HAL_NVIC_EnableIRQ(CAN_IRQn);

    can = (CAN_HandleTypeDef){
        .Instance = CAN1,
        .Init = {
            .FrameFormat = CAN_FRAME_CLASSIC,
            .Mode = CAN_MODE_NORMAL,
            .Prescaler = 6,
            .NominalSyncJumpWidth = 4,
            .NominalTimeSeg1 = 12,
            .NominalTimeSeg2 = 4,
        },
    };
    TRY(HAL_CAN_Init(&can));
    CAN_FilterTypeDef filter = {
        .IdType = CAN_STANDARD_ID,
        .FilterChannel = CAN_FILTER_CHANNEL_0,
        .Rank = CAN_FILTER_RANK_CHANNEL_NUMBER,
        .FilterFormat = CAN_STANDARD_ID,
        .MaskID = 0x7FF,
        .MaskFormat = 0x1F1707FF,
    };
    TRY(HAL_CAN_ConfigFilter(&can, &filter));
    TRY(HAL_CAN_Start(&can));
    CAN_TimeTriggerTypeDef timing = {
        .FifoMode = CAN_TT_FIFO_MERGE,
        .Prescaler = CAN_TT_PRESC_1,
        .RefMessageIdType = CAN_STANDARD_ID,
        .RefMessageId = 0x120,
        .TxEnableWindow = 3,
        .WatchTrigTime = 1500,
    };
    TRY(HAL_CAN_TT_Config(&can, &timing));
    TRY(HAL_CAN_ActivateNotification(&can, CAN_IT_RX_COMPLETE | CAN_IT_TRIGGER_COMPLETE |
                                               CAN_IT_TIMESTAMP_WRAPAROUND));
    say("ready\n");

    for (uint32_t cycle = 0; cycle < 2; cycle++) {
        add(CAN_TT_FIFO_SLOT0, 0x210, "ours");
        add(CAN_TT_FIFO_SLOT3, 0x220, "mine");
        AWAIT(is_received);
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        TRY(HAL_CAN_GetRxMessage(&can, &header, data));
        EXPECT((header.Identifier & ~7U) == 0x120);
        TRY(HAL_CAN_TT_ActivateTrigRequest(&can, CAN_TT_TX_START_TRIG, 200, CAN_TT_FIFO_SLOT0));
        AWAIT(is_started);
        TRY(HAL_CAN_TT_ActivateTrigRequest(&can, CAN_TT_TX_SINGLE_TRIG, 300, CAN_TT_FIFO_SLOT3));
        AWAIT(is_sent_once);
        // Until both are sent.
        while (__HAL_CAN_GET_STB_FIFO_FREE_LEVEL(&can) != CAN_STB_FIFO_EMPTY)
            ;
        EXPECT(!is_missed);
    }
    say("sent\n");
    AWAIT(is_missed);
    say("missed the master\n");
    for (;;)
        ;
}
