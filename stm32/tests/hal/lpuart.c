// Echoes 8 bytes from LPUART1 (PC1 and PC0) twice, at 115200 Bd from PCLK:
// polled and by interrupt.
#include "bench.h"

static UART_HandleTypeDef uart;
static volatile uint32_t sent, received;

void USART3_4_LPUART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&uart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *of) {
    if (of == &uart)
        sent = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *of) {
    if (of == &uart)
        received = 1;
}

int main(void) {
    uint8_t bytes[8];
    start();
    setup(GPIOC, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_LPUART1);
    __HAL_RCC_LPUART1_CLK_ENABLE();
    uart.Instance = LPUART1;
    uart.Init = console.Init;
    TRY(HAL_UART_Init(&uart));
    HAL_NVIC_EnableIRQ(USART3_4_LPUART1_IRQn);

    say("polled\n");
    TRY(HAL_UART_Receive(&uart, bytes, sizeof bytes, 100));
    TRY(HAL_UART_Transmit(&uart, bytes, sizeof bytes, 100));

    TRY(HAL_UART_Receive_IT(&uart, bytes, sizeof bytes));
    say("interrupt\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit_IT(&uart, bytes, sizeof bytes));
    AWAIT(sent);
    TRY(HAL_UART_DeInit(&uart));
    say("done\n");
    for (;;)
        ;
}
