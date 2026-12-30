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
#elif defined(STM32U545xx)
#include "stm32u5xx.h"
// The MSIS.
#define RESET_CLOCK 4000000
#endif

// The HAL reads these. The tables give the shift for HPRE and PPRE, and on the
// U5 the frequencies of the MSI's ranges.
uint32_t SystemCoreClock = RESET_CLOCK;
#if defined(STM32U545xx)
const uint8_t AHBPrescTable[16] = {[8] = 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8] = {[4] = 1, 2, 3, 4};
const uint32_t MSIRangeTable[16] = {
    48000000, 24000000, 16000000, 12000000, 4000000, 2000000, 1330000, 1000000,
    3072000,  1536000,  1024000,  768000,   400000,  200000,  133000,  100000,
};
#else
const uint32_t AHBPrescTable[16] = {[8] = 1, 2, 3, 4, 6, 7, 8, 9};
const uint32_t APBPrescTable[8] = {[4] = 1, 2, 3, 4};
#endif

void SystemInit(void) {
    SCB->VTOR = FLASH_BASE;
}
