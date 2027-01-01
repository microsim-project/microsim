// USART1 (PB6 and PB7 on the PY32F032, PB11 and PB12 on the PY32L090) and LPUART1
// (PA4 and PA15, or PB8 and PB9) with each other on wires at 2400 Bd, the LPUART on the LSI. The USART sends by
// DMA and receives by interrupt, and the LPUART the other way round.
#include "bench.h"

#include <string.h>

static SCI_HandleTypeDef usart;
static LPUART_HandleTypeDef lpuart;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t sent, received;

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void USART1_IRQHandler(void) {
    HAL_SCI_IRQHandler(&usart);
}

void LPUART1_IRQHandler(void) {
    HAL_LPUART_IRQHandler(&lpuart);
}

void HAL_SCI_TxCpltCallback(SCI_HandleTypeDef *of) {
    (void)of;
    sent = 1;
}

void HAL_SCI_RxCpltCallback(SCI_HandleTypeDef *of) {
    (void)of;
    received = 1;
}

void HAL_LPUART_TxCpltCallback(LPUART_HandleTypeDef *of) {
    (void)of;
    sent = 1;
}

void HAL_LPUART_RxCpltCallback(LPUART_HandleTypeDef *of) {
    (void)of;
    received = 1;
}

int main(void) {
    static uint8_t heard[8];
    start();
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_LPUART1,
        .Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));

    setup(GPIOB, USART1_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, USART1_AF);
    setup(LPUART1_PORT, LPUART1_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, LPUART1_AF);
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_LPUART1_CLK_ENABLE();
    usart.Instance = USART1;
    usart.Init.BaudRate = 2400;
    usart.Init.WordLength = SCI_WORDLENGTH_8B;
    usart.Init.StopBits = SCI_STOPBITS_1;
    usart.Init.Parity = SCI_PARITY_NONE;
    usart.Init.Mode = SCI_MODE_TX_RX;
    usart.Init.HwFlowCtl = SCI_HWCONTROL_NONE;
    usart.Init.OverSampling = SCI_OVERSAMPLING_16;
    TRY(HAL_SCI_Init(&usart));
    lpuart.Instance = LPUART1;
    lpuart.Init.BaudRate = 2400;
    lpuart.Init.WordLength = LPUART_WORDLENGTH_8B;
    lpuart.Init.StopBits = LPUART_STOPBITS_1;
    lpuart.Init.Parity = LPUART_PARITY_NONE;
    lpuart.Init.Mode = LPUART_MODE_TX_RX;
    lpuart.Init.HwFlowCtl = LPUART_HWCONTROL_NONE;
    lpuart.Init.ClockPrescaler = LPUART_PRESCALER_DIV1;
    TRY(HAL_LPUART_Init(&lpuart));

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_USART1_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_LPUART1_RX);
    __HAL_LINKDMA(&usart, hdmatx, sending);
    __HAL_LINKDMA(&lpuart, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    TRY(HAL_LPUART_Receive_DMA(&lpuart, heard, sizeof heard));
    TRY(HAL_SCI_Transmit_DMA(&usart, (uint8_t *)"by wire", sizeof heard));
    AWAIT(received);
    AWAIT(sent);
    EXPECT(memcmp(heard, "by wire", sizeof heard) == 0);
    say("dma\n");

    TRY(HAL_SCI_Receive_IT(&usart, heard, sizeof heard));
    TRY(HAL_LPUART_Transmit_IT(&lpuart, (uint8_t *)"by call", sizeof heard));
    AWAIT(received);
    AWAIT(sent);
    EXPECT(memcmp(heard, "by call", sizeof heard) == 0);
    say("interrupt\n");
    for (;;)
        ;
}
