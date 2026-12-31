/* The program greets over USART0, at 115200 baud on PIO0_30, and answers what
 * comes in on PIO0_29 with the next letter, by its interrupt. */

#include <fsl_usart.h>

#include "board.h"

#define BAUD 115200

void FLEXCOMM0_IRQHandler(void) {
    while (USART_GetStatusFlags(USART0) & kUSART_RxFifoNotEmptyFlag) {
        USART_WriteByte(USART0, USART_ReadByte(USART0) + 1);
    }
}

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 29, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);

    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.baudRate_Bps = BAUD;
    config.enableTx = true;
    config.enableRx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));

    static const uint8_t greeting[] = "Hello from the LPC55S69\r\n";
    USART_WriteBlocking(USART0, greeting, sizeof greeting - 1);

    USART_EnableInterrupts(USART0, kUSART_RxLevelInterruptEnable);
    EnableIRQ(FLEXCOMM0_IRQn);
    while (true) {
        __WFI();
    }
}
