// Toggle PA5 as fast as the core can: a read and a write of a peripheral
// register every few instructions, for benchmarking the path from the
// core to the peripherals.
#include "c031.h"

int main(void) {
    RCC_IOPENR |= RCC_IOPENR_GPIOAEN;
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | (1u << 10); // PA5 output
    for (;;) GPIOA_ODR ^= 1u << 5;
}
