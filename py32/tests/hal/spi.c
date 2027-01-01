// Reads a W25Q16JV on SPI1 (PA5 to PA7 with /CS on PA4, or PD1 to PD3 with PD0 on the
// PY32L090): polled, by interrupt and by DMA.
#include "bench.h"

#include <string.h>

static SPI_HandleTypeDef spi;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t finished;

void SPI1_IRQHandler(void) {
    HAL_SPI_IRQHandler(&spi);
}

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

static void select(int selected) {
    HAL_GPIO_WritePin(SPI1_PORT, SPI1_NSS, selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

int main(void) {
    // Read Data at address 0, and room for eight bytes.
    static uint8_t command[12] = {0x03}, answer[12];
    static const char expected[] = "Microsim";
    uint8_t instruction = 0x9F, id[3];
    start();
    setup(SPI1_PORT, SPI1_NSS, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    select(0);
    // The clock keeps its idle level while the HAL has the SPI off.
    setup(SPI1_PORT, SPI1_SCK, GPIO_MODE_AF_PP, GPIO_PULLDOWN, SPI1_AF);
    setup(SPI1_PORT, SPI1_MISO | SPI1_MOSI, GPIO_MODE_AF_PP, GPIO_PULLUP, SPI1_AF);
    spi.Instance = SPI1;
    spi.Init.Mode = SPI_MODE_MASTER;
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_SOFT;
    spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    // The clock is still off, as in Puya's examples.
    TRY(HAL_SPI_DeInit(&spi));
    __HAL_RCC_SPI1_CLK_ENABLE();
    TRY(HAL_SPI_Init(&spi));

    select(1);
    TRY(HAL_SPI_Transmit(&spi, &instruction, 1, 10));
    TRY(HAL_SPI_Receive(&spi, id, sizeof id, 10));
    select(0);
    report("maker", id[0]);
    report("capacity", id[2]);

    select(1);
    TRY(HAL_SPI_TransmitReceive(&spi, command, answer, sizeof answer, 10));
    select(0);
    EXPECT(memcmp(answer + 4, expected, 8) == 0);
    say("polled\n");

    HAL_NVIC_EnableIRQ(SPI1_IRQn);
    memset(answer, 0, sizeof answer);
    select(1);
    TRY(HAL_SPI_TransmitReceive_IT(&spi, command, answer, sizeof answer));
    AWAIT(finished);
    select(0);
    EXPECT(memcmp(answer + 4, expected, 8) == 0);
    say("interrupt\n");

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_SPI1_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_SPI1_RX);
    __HAL_LINKDMA(&spi, hdmatx, sending);
    __HAL_LINKDMA(&spi, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    memset(answer, 0, sizeof answer);
    select(1);
    TRY(HAL_SPI_TransmitReceive_DMA(&spi, command, answer, sizeof answer));
    AWAIT(finished);
    select(0);
    EXPECT(memcmp(answer + 4, expected, 8) == 0);
    say("dma\n");
    for (;;)
        ;
}
