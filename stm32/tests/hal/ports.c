// The U5A5's USART6 and I2C5, which the smaller ones lack. USART6 echoes 8 bytes
// on PC3 and PC2, by interrupt and by DMA. I2C5 writes and reads a 24LC256 on
// PD1 and PD0 at 400 kHz, by interrupt and by DMA.
#include "bench.h"

#include <string.h>

#define EEPROM 0xA0

static UART_HandleTypeDef uart;
static I2C_HandleTypeDef i2c;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t sent, received, written, read;

void USART6_IRQHandler(void) {
    HAL_UART_IRQHandler(&uart);
}

void I2C5_EV_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&i2c);
}

void I2C5_ER_IRQHandler(void) {
    HAL_I2C_ER_IRQHandler(&i2c);
}

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *of) {
    (void)of;
    sent = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *of) {
    (void)of;
    received = 1;
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    written = 1;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *of) {
    (void)of;
    read = 1;
}

static void echo(void) {
    uint8_t bytes[8];
    setup(GPIOC, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF7_USART6);
    __HAL_RCC_USART6_CLK_ENABLE();
    uart.Instance = USART6;
    uart.Init = console.Init;
    uart.Init.BaudRate = 1000000;
    TRY(HAL_UART_Init(&uart));
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    TRY(HAL_UART_Receive_IT(&uart, bytes, sizeof bytes));
    say("interrupt\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_IT(&uart, bytes, sizeof bytes));
    AWAIT(sent);

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, GPDMA1_REQUEST_USART6_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, GPDMA1_REQUEST_USART6_RX);
    __HAL_LINKDMA(&uart, hdmatx, sending);
    __HAL_LINKDMA(&uart, hdmarx, receiving);
    TRY(HAL_UART_Receive_DMA(&uart, bytes, sizeof bytes));
    say("dma\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_DMA(&uart, bytes, sizeof bytes));
    AWAIT(sent);
}

// The EEPROM does not acknowledge while it writes, for up to 5 ms.
static void until_written(void) {
    TRY(HAL_I2C_IsDeviceReady(&i2c, EEPROM, 1000, 10));
}

static void remember(void) {
    uint8_t bytes[8];
    __HAL_RCC_GPIOD_CLK_ENABLE();
    setup(GPIOD, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF4_I2C5);
    __HAL_RCC_I2C5_CLK_ENABLE();
    i2c.Instance = I2C5;
    // 1800 ns low and 800 ns high, in steps of 16 cycles of 160 MHz.
    i2c.Init.Timing = 0xF0330711;
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    TRY(HAL_I2C_Init(&i2c));
    HAL_NVIC_EnableIRQ(I2C5_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C5_ER_IRQn);
    TRY(HAL_I2C_Mem_Write_IT(&i2c, EEPROM, 0x200, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by call", 8));
    AWAIT(written);
    until_written();
    TRY(HAL_I2C_Mem_Read_IT(&i2c, EEPROM, 0x200, I2C_MEMADD_SIZE_16BIT, bytes, 8));
    AWAIT(read);
    EXPECT(memcmp(bytes, "by call", 8) == 0);

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, GPDMA1_REQUEST_I2C5_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, GPDMA1_REQUEST_I2C5_RX);
    __HAL_LINKDMA(&i2c, hdmatx, sending);
    __HAL_LINKDMA(&i2c, hdmarx, receiving);
    TRY(HAL_I2C_Mem_Write_DMA(&i2c, EEPROM, 0x300, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"by wire", 8));
    AWAIT(written);
    until_written();
    TRY(HAL_I2C_Mem_Read_DMA(&i2c, EEPROM, 0x300, I2C_MEMADD_SIZE_16BIT, bytes, 8));
    AWAIT(read);
    EXPECT(memcmp(bytes, "by wire", 8) == 0);
}

int main(void) {
    start();
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    echo();
    remember();
    say("done\n");
    for (;;)
        ;
}
