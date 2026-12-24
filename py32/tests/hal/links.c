// One peripheral to another on wires between the pins. I2S1 (PA15, PB3 and PB5)
// sends 16 samples to I2S2 (PB12, PB13 and PB15), both by DMA. I2C1 (PB6 and
// PB7) writes to I2C2 (PB10 and PB11) at the 10-bit address 0x2A5 and reads from
// it, the former by DMA and the latter by interrupt.
#include "bench.h"

#include <string.h>

static I2S_HandleTypeDef from, to;
static I2C_HandleTypeDef controller, target;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t received, controlled, answered;

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void SPI1_IRQHandler(void) {
    HAL_I2S_IRQHandler(&from);
}

void SPI2_IRQHandler(void) {
    HAL_I2S_IRQHandler(&to);
}

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&controller);
    HAL_I2C_ER_IRQHandler(&controller);
}

void I2C2_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&target);
    HAL_I2C_ER_IRQHandler(&target);
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *of) {
    (void)of;
    received = 1;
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

static void sound(I2S_HandleTypeDef *i2s, SPI_TypeDef *instance, uint32_t mode) {
    i2s->Instance = instance;
    i2s->Init.Mode = mode;
    i2s->Init.Standard = I2S_STANDARD_PHILIPS;
    i2s->Init.DataFormat = I2S_DATAFORMAT_16B;
    i2s->Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
    i2s->Init.AudioFreq = I2S_AUDIOFREQ_48K;
    i2s->Init.CPOL = I2S_CPOL_LOW;
    TRY(HAL_I2S_Init(i2s));
}

static void halfwords(DMA_HandleTypeDef *dma) {
    dma->Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    dma->Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    TRY(HAL_DMA_Init(dma));
}

static void i2s(void) {
    static uint16_t samples[16], heard[16];
    for (unsigned i = 0; i < 16; i++)
        samples[i] = 0x1234 * i + 0x8001;
    setup(GPIOA, GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF0_I2S1);
    setup(GPIOB, GPIO_PIN_3 | GPIO_PIN_5, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF0_I2S1);
    setup(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF0_I2S2);
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_SPI1_WR);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_SPI2_RD);
    halfwords(&sending);
    halfwords(&receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
    sound(&from, SPI1, I2S_MODE_MASTER_TX);
    sound(&to, SPI2, I2S_MODE_SLAVE_RX);
    __HAL_LINKDMA(&from, hdmatx, sending);
    __HAL_LINKDMA(&to, hdmarx, receiving);
    TRY(HAL_I2S_Receive_DMA(&to, heard, 16));
    TRY(HAL_I2S_Transmit_DMA(&from, samples, 16));
    AWAIT(received);
    for (unsigned i = 0; i < 16; i++)
        EXPECT(heard[i] == samples[i]);
    TRY(HAL_DMA_DeInit(&sending));
    TRY(HAL_DMA_DeInit(&receiving));
    say("i2s\n");
}

static void bus(I2C_HandleTypeDef *i2c, I2C_TypeDef *instance, uint32_t address) {
    i2c->Instance = instance;
    i2c->Init.ClockSpeed = 400000;
    i2c->Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c->Init.OwnAddress1 = address;
    i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_10BIT;
    i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    TRY(HAL_I2C_Init(i2c));
}

static void i2c(void) {
    static uint8_t question[8] = "10 bits", heard[8];
    setup(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF1_I2C1);
    setup(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF1_I2C2);
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    // The controller works by DMA, as the HAL's interrupt for the target comes
    // again and again from its last byte until the end.
    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_I2C1_WR);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_I2C1_RD);
    __HAL_LINKDMA(&controller, hdmatx, sending);
    __HAL_LINKDMA(&controller, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(I2C1_IRQn);
    HAL_NVIC_EnableIRQ(I2C2_IRQn);
    bus(&controller, I2C1, 0x111);
    bus(&target, I2C2, 0x2A5);
    TRY(HAL_I2C_Slave_Receive_IT(&target, heard, sizeof heard));
    TRY(HAL_I2C_Master_Transmit_DMA(&controller, 0x2A5, question, sizeof question));
    AWAIT(controlled);
    AWAIT(answered);
    EXPECT(memcmp(question, heard, sizeof heard) == 0);
    say("written\n");
    for (unsigned i = 0; i < sizeof heard; i++)
        question[i] = ~heard[i];
    TRY(HAL_I2C_Slave_Transmit_IT(&target, question, sizeof question));
    TRY(HAL_I2C_Master_Receive_DMA(&controller, 0x2A5, heard, sizeof heard));
    AWAIT(controlled);
    AWAIT(answered);
    EXPECT(memcmp(question, heard, sizeof heard) == 0);
    say("read\n");
}

int main(void) {
    start();
    i2s();
    i2c();
    say("done\n");
    for (;;)
        ;
}
