// The G071's second SPI and I2C. SPI2 reads a W25Q16JV on PB13 to PB15, with /CS
// on PB12, polled and by interrupt. I2C2 writes and reads a 24LC256 on PB10 and
// PB11, polled and by interrupt.
#include "bench.h"

#include <string.h>

#define EEPROM 0xA0

static SPI_HandleTypeDef spi;
static I2C_HandleTypeDef i2c;
static volatile uint32_t finished, written, read;

void SPI2_IRQHandler(void) {
    HAL_SPI_IRQHandler(&spi);
}

void I2C2_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&i2c);
    HAL_I2C_ER_IRQHandler(&i2c);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    written = 1;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    read = 1;
}

static void select(int selected) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

// Read Data at address 0, and room for eight bytes.
static void flash(void) {
    static uint8_t command[12] = {0x03}, answer[12];
    setup(GPIOB, GPIO_PIN_12, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    select(0);
    setup(GPIOB, GPIO_PIN_13, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF0_SPI2);
    setup(GPIOB, GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF0_SPI2);
    spi.Instance = SPI2;
    spi.Init.Mode = SPI_MODE_MASTER;
    spi.Init.Direction = SPI_DIRECTION_2LINES;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW;
    spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_SOFT;
    spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    __HAL_RCC_SPI2_CLK_ENABLE();
    TRY(HAL_SPI_Init(&spi));

    select(1);
    TRY(HAL_SPI_TransmitReceive(&spi, command, answer, sizeof answer, 10));
    select(0);
    EXPECT(memcmp(answer + 4, "Microsim", 8) == 0);
    say("spi polled\n");

    HAL_NVIC_EnableIRQ(SPI2_IRQn);
    memset(answer, 0, sizeof answer);
    select(1);
    TRY(HAL_SPI_TransmitReceive_IT(&spi, command, answer, sizeof answer));
    AWAIT(finished);
    select(0);
    EXPECT(memcmp(answer + 4, "Microsim", 8) == 0);
    say("spi interrupt\n");
}

// The EEPROM does not acknowledge while it writes, for up to 5 ms.
static void until_written(void) {
    TRY(HAL_I2C_IsDeviceReady(&i2c, EEPROM, 1000, 10));
}

static void eeprom(void) {
    uint8_t bytes[8];
    setup(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF6_I2C2);
    __HAL_RCC_I2C2_CLK_ENABLE();
    i2c.Instance = I2C2;
    // 400 kHz, as in i2c.c.
    i2c.Init.Timing = (MHZ / 8 - 1) << 28 | 0x0033050D;
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    TRY(HAL_I2C_Init(&i2c));

    TRY(HAL_I2C_Mem_Write(&i2c, EEPROM, 0x100, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by hand", 8, 10));
    until_written();
    TRY(HAL_I2C_Mem_Read(&i2c, EEPROM, 0x100, I2C_MEMADD_SIZE_16BIT, bytes, 8, 10));
    EXPECT(memcmp(bytes, "by hand", 8) == 0);
    say("i2c polled\n");

    HAL_NVIC_EnableIRQ(I2C2_IRQn);
    TRY(HAL_I2C_Mem_Write_IT(&i2c, EEPROM, 0x200, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by call", 8));
    AWAIT(written);
    until_written();
    TRY(HAL_I2C_Mem_Read_IT(&i2c, EEPROM, 0x200, I2C_MEMADD_SIZE_16BIT, bytes, 8));
    AWAIT(read);
    EXPECT(memcmp(bytes, "by call", 8) == 0);
    say("i2c interrupt\n");
}

int main(void) {
    start();
    flash();
    eeprom();
    for (;;)
        ;
}
