// Echoes 8 bytes from USART1 (PA9 and PA10) four times: polled, by interrupt,
// by DMA and by interrupt with the FIFOs.
#include "bench.h"

static UART_HandleTypeDef uart;
static DMA_HandleTypeDef sending, receiving;
static volatile uint32_t sent, received;

void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&uart);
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

int main(void) {
    uint8_t bytes[8];
    start();
    setup(GPIOA, GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_USART1);
    __HAL_RCC_USART1_CLK_ENABLE();
    uart.Instance = USART1;
    uart.Init = console.Init;
    uart.Init.BaudRate = 1000000;
    uart.Init.StopBits = UART_STOPBITS_2;
    TRY(HAL_UART_Init(&uart));
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    say("polled\n");
    TRY(HAL_UART_Receive(&uart, bytes, sizeof bytes, 100));
    TRY(HAL_UART_Transmit(&uart, bytes, sizeof bytes, 100));

    TRY(HAL_UART_Receive_IT(&uart, bytes, sizeof bytes));
    say("interrupt\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_IT(&uart, bytes, sizeof bytes));
    AWAIT(sent);

    setup_dma(&sending, DMA1_Channel1, DMA_MEMORY_TO_PERIPH, DMA_REQUEST_USART1_TX);
    setup_dma(&receiving, DMA1_Channel2, DMA_PERIPH_TO_MEMORY, DMA_REQUEST_USART1_RX);
    __HAL_LINKDMA(&uart, hdmatx, sending);
    __HAL_LINKDMA(&uart, hdmarx, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    TRY(HAL_UART_Receive_DMA(&uart, bytes, sizeof bytes));
    say("dma\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_DMA(&uart, bytes, sizeof bytes));
    AWAIT(sent);

    TRY(HAL_UARTEx_SetTxFifoThreshold(&uart, UART_TXFIFO_THRESHOLD_1_2));
    TRY(HAL_UARTEx_SetRxFifoThreshold(&uart, UART_RXFIFO_THRESHOLD_1_2));
    TRY(HAL_UARTEx_EnableFifoMode(&uart));
    TRY(HAL_UART_Receive_IT(&uart, bytes, sizeof bytes));
    say("fifo\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_IT(&uart, bytes, sizeof bytes));
    AWAIT(sent);
    TRY(HAL_UART_DeInit(&uart));
    say("done\n");
    for (;;)
        ;
}
