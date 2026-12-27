// What CMSIS has a chip's vendor write: the clock that the core runs at, and
// the first code after reset. This does what ST's does.

#if defined(STM32C031xx)
#include "stm32c0xx.h"
// HSI48 divided by 4.
#define RESET_CLOCK 12000000
#elif defined(STM32G071xx)
#include "stm32g0xx.h"
// HSI16.
#define RESET_CLOCK 16000000
#endif

// The HAL reads all three. The tables give the shift for HPRE and PPRE.
uint32_t SystemCoreClock = RESET_CLOCK;
const uint32_t AHBPrescTable[16] = {[8] = 1, 2, 3, 4, 6, 7, 8, 9};
const uint32_t APBPrescTable[8] = {[4] = 1, 2, 3, 4};

void SystemInit(void) {
    SCB->VTOR = FLASH_BASE;
}
