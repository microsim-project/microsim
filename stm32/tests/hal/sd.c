// Works an SD card with SDMMC1, CK on PC12, CMD on PD2 and D0 to D3 on PC8 to
// PC11, at 24 MHz: polled, by DMA, with a linked list and by interrupt, and
// aborts a read.
#include "bench.h"

#define BLOCKS 3

static SD_HandleTypeDef sd;
static uint8_t sent[BLOCKS * BLOCKSIZE], received[BLOCKS * BLOCKSIZE];
static volatile uint32_t is_sent, is_received;

void SDMMC1_IRQHandler(void) {
    HAL_SD_IRQHandler(&sd);
}

void HAL_SD_TxCpltCallback(SD_HandleTypeDef *of) {
    (void)of;
    is_sent = 1;
}

void HAL_SD_RxCpltCallback(SD_HandleTypeDef *of) {
    (void)of;
    is_received = 1;
}

// Wait for the card to be done with the last command.
static void await_transfer(void) {
    for (uint32_t since = HAL_GetTick(); HAL_SD_GetCardState(&sd) != HAL_SD_CARD_TRANSFER;)
        EXPECT(HAL_GetTick() - since < 100);
}

// Have `sent` hold something new, and `received` nothing of it.
static void renew(uint32_t seed) {
    for (uint32_t i = 0; i < sizeof sent; i++) {
        sent[i] = (uint8_t)(i * 7 ^ i >> 8 ^ seed);
        received[i] = 0;
    }
}

static void expect_same(void) {
    for (uint32_t i = 0; i < sizeof sent; i++)
        EXPECT(received[i] == sent[i]);
    await_transfer();
}

// A list of two buffers of `bytes`, of a block and of the rest.
static SD_DMALinkedListTypeDef *list_of(uint8_t *bytes) {
    static SD_DMALinkNodeTypeDef nodes[2];
    static SD_DMALinkedListTypeDef list;
    SD_DMALinkNodeConfTypeDef first = {(uint32_t)bytes, BLOCKSIZE};
    SD_DMALinkNodeConfTypeDef rest = {(uint32_t)bytes + BLOCKSIZE, (BLOCKS - 1) * BLOCKSIZE};
    list = (SD_DMALinkedListTypeDef){0};
    TRY(HAL_SDEx_DMALinkedList_BuildNode(&nodes[0], &first));
    TRY(HAL_SDEx_DMALinkedList_BuildNode(&nodes[1], &rest));
    TRY(HAL_SDEx_DMALinkedList_InsertNode(&list, NULL, &nodes[0]));
    TRY(HAL_SDEx_DMALinkedList_InsertNode(&list, &nodes[0], &nodes[1]));
    return &list;
}

int main(void) {
    start();
    // The 48 MHz of the MSIK.
    __HAL_RCC_MSIK_ENABLE();
    while (!__HAL_RCC_GET_FLAG(RCC_FLAG_MSIKRDY))
        ;
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_ICLK | RCC_PERIPHCLK_SDMMC,
        .IclkClockSelection = RCC_ICLK_CLKSOURCE_MSIK,
        .SdmmcClockSelection = RCC_SDMMCCLKSOURCE_CLK48,
    };
    __HAL_RCC_MSIK_RANGE_CONFIG(RCC_MSIKRANGE_0);
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));
    __HAL_RCC_SDMMC1_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    setup(GPIOC, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12,
          GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_SDMMC1);
    setup(GPIOD, GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_SDMMC1);
    HAL_NVIC_EnableIRQ(SDMMC1_IRQn);

    sd.Instance = SDMMC1;
    sd.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    sd.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_ENABLE;
    sd.Init.BusWide = SDMMC_BUS_WIDE_4B;
    sd.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    sd.Init.ClockDiv = 1;
    TRY(HAL_SD_Init(&sd));
    HAL_SD_CardInfoTypeDef card;
    TRY(HAL_SD_GetCardInfo(&sd, &card));
    report("type", card.CardType);
    report("blocks", card.BlockNbr);
    HAL_SD_CardStatusTypeDef status;
    TRY(HAL_SD_GetCardStatus(&sd, &status));
    report("width", status.DataBusWidth);
    report("class", status.SpeedClass);

    renew(1);
    TRY(HAL_SD_ReadBlocks(&sd, received, 0, 1, 100));
    await_transfer();
    report("first", received[0]);
    TRY(HAL_SD_WriteBlocks(&sd, sent, 10, BLOCKS, 100));
    await_transfer();
    TRY(HAL_SD_ReadBlocks(&sd, received, 10, BLOCKS, 100));
    expect_same();
    say("polled\n");

    renew(2);
    TRY(HAL_SD_WriteBlocks_DMA(&sd, sent, 20, BLOCKS));
    AWAIT(is_sent);
    await_transfer();
    TRY(HAL_SD_ReadBlocks_DMA(&sd, received, 20, BLOCKS));
    AWAIT(is_received);
    expect_same();
    say("dma\n");

    renew(4);
    TRY(HAL_SDEx_DMALinkedList_WriteBlocks(&sd, list_of(sent), 40, BLOCKS));
    AWAIT(is_sent);
    await_transfer();
    TRY(HAL_SDEx_DMALinkedList_ReadBlocks(&sd, list_of(received), 40, BLOCKS));
    AWAIT(is_received);
    expect_same();
    say("linked\n");

    renew(3);
    TRY(HAL_SD_WriteBlocks_IT(&sd, sent, 30, BLOCKS));
    AWAIT(is_sent);
    await_transfer();
    TRY(HAL_SD_ReadBlocks_IT(&sd, received, 30, BLOCKS));
    AWAIT(is_received);
    expect_same();
    say("interrupt\n");

    TRY(HAL_SD_ReadBlocks_DMA(&sd, received, 20, BLOCKS));
    TRY(HAL_SD_Abort(&sd));
    await_transfer();
    say("aborted\n");

    TRY(HAL_SD_Erase(&sd, 10, 11));
    for (uint32_t since = HAL_GetTick(); HAL_SD_GetCardState(&sd) != HAL_SD_CARD_TRANSFER;)
        EXPECT(HAL_GetTick() - since < 500);
    TRY(HAL_SD_ConfigSpeedBusOperation(&sd, SDMMC_SPEED_MODE_HIGH));
    await_transfer();
    TRY(HAL_SD_ReadBlocks(&sd, received, 30, BLOCKS, 100));
    expect_same();
    say("done\n");
    for (;;)
        ;
}
