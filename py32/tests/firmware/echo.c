// Say hello on USART1 at 115 200 Bd, with TX on PA2 and RX on PA3, and then
// echo what comes in, in upper case.
#include "py32f030.h"

#define PCLK 8000000u

static void put(char c) {
    while (!(USART1_SR & USART_SR_TXE)) {}
    USART1_DR = (uint8_t)c;
}

void SysTick_Handler(void) {}

int main(void) {
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC_APBENR2 |= RCC_APBENR2_USART1EN;
    // PA2 and PA3 in alternate function 1.
    GPIOA_AFRL = (GPIOA_AFRL & ~(0xFFu << 8)) | (0x11u << 8);
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 4)) | (0xAu << 4);
    USART1_BRR = (PCLK + 115200 / 2) / 115200;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    for (const char *s = "Hello from the PY32F030\r\n"; *s; s++) put(*s);
    for (;;) {
        while (!(USART1_SR & USART_SR_RXNE)) {}
        char c = (char)USART1_DR;
        put(c >= 'a' && c <= 'z' ? (char)(c - 'a' + 'A') : c);
    }
}
