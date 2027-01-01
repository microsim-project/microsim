// Writes and reads a 24LC256 on the I2C (PB6 and PB7, PB4 and PB5 on the PY32L090) at
// 400 kHz: polled, by interrupt and by DMA.
#include "bench.h"

#include <string.h>

#define EEPROM 0xA0

static I2C_HandleTypeDef i2c;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t written, read;

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&i2c);
    HAL_I2C_ER_IRQHandler(&i2c);
}

#ifdef PY32F032x8
void I2C1_ER_IRQHandler(void) {
    HAL_I2C_ER_IRQHandler(&i2c);
}
#endif

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    written = 1;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    read = 1;
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *of) {
    HAL_I2C_MemRxCpltCallback(of);
}

// The EEPROM does not acknowledge while it writes, for up to 5 ms. A trial takes
// about 30 us.
static void until_written(void) {
    TRY(HAL_I2C_IsDeviceReady(&i2c, EEPROM, 1000, 10));
}

int main(void) {
    uint8_t bytes[8];
    start();
    setup(GPIOB, I2C_BUS_PINS, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF6_I2C);
    __HAL_RCC_I2C_CLK_ENABLE();
    i2c.Instance = I2C;
    i2c.Init.ClockSpeed = 400000;
    i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c.Init.OwnAddress1 = 0;
    i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
#ifdef I2C_ADDRESSINGMODE_7BIT
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
#endif
    TRY(HAL_I2C_Init(&i2c));

    // Nothing answers at 0x31.
    EXPECT(HAL_I2C_IsDeviceReady(&i2c, 0x62, 2, 10) != HAL_OK);
    TRY(HAL_I2C_Mem_Write(&i2c, EEPROM, 0x100, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by hand", 8, 10));
    until_written();
    TRY(HAL_I2C_Mem_Read(&i2c, EEPROM, 0x100, I2C_MEMADD_SIZE_16BIT, bytes, 8, 10));
    EXPECT(memcmp(bytes, "by hand", 8) == 0);
    say("polled\n");

    HAL_NVIC_EnableIRQ(I2C1_IRQn);
#ifdef PY32F032x8
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
#endif
    TRY(HAL_I2C_Mem_Write_IT(&i2c, EEPROM, 0x200, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by call", 8));
    AWAIT(written);
    until_written();
    // HAL_I2C_Mem_Read_IT sets START again at each TxE interrupt, also just after
    // the repeated START has begun, and then the I2C sends another.
    TRY(HAL_I2C_Master_Transmit(&i2c, EEPROM, (uint8_t[]){0x02, 0x00}, 2, 10));
    TRY(HAL_I2C_Master_Receive_IT(&i2c, EEPROM, bytes, 8));
    AWAIT(read);
    EXPECT(memcmp(bytes, "by call", 8) == 0);
    say("interrupt\n");

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_I2C_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_I2C_RX);
    __HAL_LINKDMA(&i2c, hdmatx, sending);
    __HAL_LINKDMA(&i2c, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    TRY(HAL_I2C_Mem_Write_DMA(&i2c, EEPROM, 0x300, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by wire", 8));
    AWAIT(written);
    until_written();
    TRY(HAL_I2C_Mem_Read_DMA(&i2c, EEPROM, 0x300, I2C_MEMADD_SIZE_16BIT, bytes, 8));
    AWAIT(read);
    EXPECT(memcmp(bytes, "by wire", 8) == 0);
    say("dma\n");
    for (;;)
        ;
}
