// Echoes 8 bytes from USART1 three times: polled, by interrupt and by DMA.
#include "bench.h"

static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t sent, received;

void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&console);
}

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sending);
}

void DMA1_Channel2_3_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart) {
    (void)uart;
    sent = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) {
    (void)uart;
    received = 1;
}

int main(void) {
    uint8_t bytes[8];
    start();
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    say("polled\n");
    TRY(HAL_UART_Receive(&console, bytes, sizeof bytes, 100));
    TRY(HAL_UART_Transmit(&console, bytes, sizeof bytes, 100));

    TRY(HAL_UART_Receive_IT(&console, bytes, sizeof bytes));
    say("interrupt\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_IT(&console, bytes, sizeof bytes));
    AWAIT(sent);

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_CHANNEL_MAP_USART1_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_USART1_RX);
    __HAL_LINKDMA(&console, hdmatx, sending);
    __HAL_LINKDMA(&console, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    TRY(HAL_UART_Receive_DMA(&console, bytes, sizeof bytes));
    say("dma\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_DMA(&console, bytes, sizeof bytes));
    AWAIT(sent);
    TRY(HAL_UART_DeInit(&console));
    for (;;)
        ;
}
