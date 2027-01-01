// A target on both buses, by interrupt: it takes four bytes and then gives them
// back plus one. First on SPI1 (PA4 to PA7), and then on the I2C at 0x42 (PB6
// and PB7). The PY32L090 has other pins: see its names.
#include "bench.h"

static SPI_HandleTypeDef spi;
static I2C_HandleTypeDef i2c;
static volatile uint32_t finished;
static uint8_t bytes[4];

void SPI1_IRQHandler(void) {
    HAL_SPI_IRQHandler(&spi);
}

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&i2c);
    HAL_I2C_ER_IRQHandler(&i2c);
}

#ifdef PY32F032x8
void I2C1_ER_IRQHandler(void) {
    HAL_I2C_ER_IRQHandler(&i2c);
}
#endif

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *of) {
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
    setup(SPI1_PORT, SPI1_NSS | SPI1_SCK | SPI1_MISO | SPI1_MOSI, GPIO_MODE_AF_PP, GPIO_NOPULL,
          SPI1_AF);
    __HAL_RCC_SPI1_CLK_ENABLE();
    spi.Instance = SPI1;
    spi.Init.Mode = SPI_MODE_SLAVE;
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_HARD_INPUT;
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

    setup(GPIOB, I2C_BUS_PINS, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF6_I2C);
    __HAL_RCC_I2C_CLK_ENABLE();
    i2c.Instance = I2C;
    i2c.Init.ClockSpeed = 100000;
    i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c.Init.OwnAddress1 = 0x84;
    i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
#ifdef I2C_ADDRESSINGMODE_7BIT
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
#endif
    TRY(HAL_I2C_Init(&i2c));
    HAL_NVIC_EnableIRQ(I2C1_IRQn);
#ifdef PY32F032x8
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
#endif
    TRY(HAL_I2C_Slave_Receive_IT(&i2c, bytes, sizeof bytes));
    say("i2c\n");
    AWAIT(finished);
    increment();
    TRY(HAL_I2C_Slave_Transmit_IT(&i2c, bytes, sizeof bytes));
    say("next\n");
    AWAIT(finished);
    say("done\n");
    for (;;)
        ;
}
