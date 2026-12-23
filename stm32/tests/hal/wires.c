// SPI1's modes on other wires. In half-duplex mode it reads a W25Q16JV that has
// DI and DO on one wire (SCK on PB3, the wire on PB5, /CS on PB0). Then it sends
// to itself on PA4 to PA7, whose MISO and MOSI the test connects: with a pulse
// on NSS after each byte, and in TI mode.
#include "bench.h"

#include <string.h>

static SPI_HandleTypeDef spi;

static void exchange(void) {
    uint8_t bytes[4];
    TRY(HAL_SPI_TransmitReceive(&spi, (uint8_t *)"wire", bytes, sizeof bytes, 10));
    EXPECT(memcmp(bytes, "wire", sizeof bytes) == 0);
}

int main(void) {
    static uint8_t command[4] = {0x03}, answer[8];
    start();
    setup(GPIOB, GPIO_PIN_0, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    setup(GPIOB, GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF0_SPI1);
    setup(GPIOB, GPIO_PIN_5, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF0_SPI1);
    __HAL_RCC_SPI1_CLK_ENABLE();
    spi.Instance = SPI1;
    spi.Init.Mode = SPI_MODE_MASTER;
    spi.Init.Direction = SPI_DIRECTION_1LINE;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_SOFT;
    spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    TRY(HAL_SPI_Init(&spi));
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    TRY(HAL_SPI_Transmit(&spi, command, sizeof command, 10));
    TRY(HAL_SPI_Receive(&spi, answer, sizeof answer, 10));
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    EXPECT(memcmp(answer, "Microsim", 8) == 0);
    say("one wire\n");
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3 | GPIO_PIN_5);

    TRY(HAL_SPI_DeInit(&spi));
    setup(GPIOA, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_PULLUP,
          GPIO_AF0_SPI1);
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.NSS = SPI_NSS_HARD_OUTPUT;
    spi.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
    TRY(HAL_SPI_Init(&spi));
    exchange();
    say("pulses\n");

    TRY(HAL_SPI_DeInit(&spi));
    spi.Init.TIMode = SPI_TIMODE_ENABLE;
    TRY(HAL_SPI_Init(&spi));
    exchange();
    say("ti\n");
    for (;;)
        ;
}
