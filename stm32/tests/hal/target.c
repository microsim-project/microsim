// A target on SPI1 (PA4 to PA7), by interrupt: it takes four bytes and then
// gives them back plus one.
#include "bench.h"

static SPI_HandleTypeDef spi;
static volatile uint32_t finished;
static uint8_t bytes[4];

void SPI1_IRQHandler(void) {
    HAL_SPI_IRQHandler(&spi);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

static void increment(void) {
    for (unsigned i = 0; i < sizeof bytes; i++)
        bytes[i]++;
}

int main(void) {
    static uint8_t zeros[4], ignored[4];
    start();
    setup(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF0_SPI1);
    __HAL_RCC_SPI1_CLK_ENABLE();
    spi.Instance = SPI1;
    spi.Init.Mode = SPI_MODE_SLAVE;
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_HARD_INPUT;
    spi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    TRY(HAL_SPI_Init(&spi));
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
    TRY(HAL_SPI_TransmitReceive_IT(&spi, zeros, bytes, sizeof bytes));
    say("spi\n");
    AWAIT(finished);
    increment();
    TRY(HAL_SPI_TransmitReceive_IT(&spi, bytes, ignored, sizeof bytes));
    say("next\n");
    AWAIT(finished);
    say("done\n");
    for (;;)
        ;
}
