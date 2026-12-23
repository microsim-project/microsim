// What CMSIS has a chip's vendor write: the clock that the core runs at, and
// the first code after reset. This does what ST's does.

#include "stm32c0xx.h"

// The HAL reads all three. The tables give the shift for HPRE and PPRE.
uint32_t SystemCoreClock = 12000000;
const uint32_t AHBPrescTable[16] = {[8] = 1, 2, 3, 4, 6, 7, 8, 9};
const uint32_t APBPrescTable[8] = {[4] = 1, 2, 3, 4};

void SystemInit(void) {
    SCB->VTOR = FLASH_BASE;
}
