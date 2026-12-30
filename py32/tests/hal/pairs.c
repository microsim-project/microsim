// One peripheral of the PY32F031 to another on wires between the pins. SPI1 (PA4
// to PA7) exchanges 16 bytes at 9 MHz with SPI2 (PB12 to PB15), whose side is by
// DMA. I2C1 (PB6 and PB7) writes to I2C2 (PB10 and PB11) at 0x42 at 1 MHz and
// reads from it, the former by DMA and the latter by interrupt.
#include "bench.h"

#include <string.h>

static SPI_HandleTypeDef from, to;
static I2C_HandleTypeDef controller, target;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t exchanged, controlled, answered;

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&controller);
    HAL_I2C_ER_IRQHandler(&controller);
}

void I2C2_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&target);
    HAL_I2C_ER_IRQHandler(&target);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *of) {
    if (of == &to)
        exchanged = 1;
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    controlled = 1;
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    controlled = 1;
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    answered = 1;
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    answered = 1;
}

static void end(SPI_HandleTypeDef *spi, SPI_TypeDef *instance, uint32_t mode, uint32_t nss) {
    spi->Instance = instance;
    spi->Init.Mode = mode;
    spi->Init.Direction = SPI_DIRECTION_2LINES;
    spi->Init.DataSize = SPI_DATASIZE_8BIT;
    spi->Init.CLKPolarity = SPI_POLARITY_HIGH;
    spi->Init.CLKPhase = SPI_PHASE_2EDGE;
    spi->Init.NSS = nss;
    spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    spi->Init.FirstBit = SPI_FIRSTBIT_MSB;
    TRY(HAL_SPI_Init(spi));
}

static void spi(void) {
    static uint8_t question[16], answer[16], asked[16], answered_with[16];
    for (unsigned i = 0; i < 16; i++) {
        question[i] = 0x35 * i + 1;
        answer[i] = ~question[i];
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    setup(GPIOA, GPIO_PIN_4, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    setup(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_PULLUP,
          GPIO_AF0_SPI1);
    setup(GPIOB, GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_SPI2);
    setup(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF0_SPI2);
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_SPI2_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_SPI2_RX);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    end(&from, SPI1, SPI_MODE_MASTER, SPI_NSS_SOFT);
    end(&to, SPI2, SPI_MODE_SLAVE, SPI_NSS_HARD_INPUT);
    __HAL_LINKDMA(&to, hdmatx, sending);
    __HAL_LINKDMA(&to, hdmarx, receiving);
    TRY(HAL_SPI_TransmitReceive_DMA(&to, answer, asked, sizeof asked));
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    TRY(HAL_SPI_TransmitReceive(&from, question, answered_with, sizeof question, 10));
    AWAIT(exchanged);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    EXPECT(memcmp(question, asked, sizeof asked) == 0);
    EXPECT(memcmp(answer, answered_with, sizeof answered_with) == 0);
    TRY(HAL_DMA_DeInit(&sending));
    TRY(HAL_DMA_DeInit(&receiving));
    say("spi\n");
}

static void bus(I2C_HandleTypeDef *i2c, I2C_TypeDef *instance, uint32_t address) {
    i2c->Instance = instance;
    i2c->Init.ClockSpeed = 1000000;
    i2c->Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c->Init.DataHoldTimeSel = I2C_DATA_HOLD_TIME_HARDWARE;
    i2c->Init.OwnAddress1 = address;
    i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    TRY(HAL_I2C_Init(i2c));
}

static void i2c(void) {
    static uint8_t question[8] = "1000kHz", heard[8];
    setup(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF6_I2C1);
    setup(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF11_I2C2);
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_I2C1_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_I2C1_RX);
    __HAL_LINKDMA(&controller, hdmatx, sending);
    __HAL_LINKDMA(&controller, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(I2C1_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_IRQn);
    bus(&controller, I2C1, 0);
    bus(&target, I2C2, 0x84);
    TRY(HAL_I2C_Slave_Receive_IT(&target, heard, sizeof heard));
    TRY(HAL_I2C_Master_Transmit_DMA(&controller, 0x84, question, sizeof question));
    AWAIT(controlled);
    AWAIT(answered);
    EXPECT(memcmp(question, heard, sizeof heard) == 0);
    say("written\n");
    for (unsigned i = 0; i < sizeof heard; i++)
        question[i] = ~heard[i];
    TRY(HAL_I2C_Slave_Transmit_IT(&target, question, sizeof question));
    TRY(HAL_I2C_Master_Receive_DMA(&controller, 0x84, heard, sizeof heard));
    AWAIT(controlled);
    AWAIT(answered);
    EXPECT(memcmp(question, heard, sizeof heard) == 0);
    say("read\n");
}

int main(void) {
    start();
    spi();
    i2c();
    say("done\n");
    for (;;)
        ;
}
