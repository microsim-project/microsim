// What CMSIS has a chip's vendor write: the clock that the core runs at, and
// the first code after reset. This does what Puya's does: it copies the
// factory's trims of the HSI and the LSI to RCC_ICSCR and sets VTOR.

#ifdef PY32L020x5
#include "py32l0xx.h"
#else
#include "py32f0xx.h"
#endif

#if defined(PY32F002Bx5) || defined(PY32L020x5)
#define HSI_WORD 0x1FFF0100
#define HSI_BITS 0xFFFF
#define HSI_FS 0
#define LSI_WORD 0x1FFF0144
#elif defined(PY32F040xB) || defined(PY32F040ExB) || defined(PY32F072xB) \
    || defined(PY32F072ExB)
#define HSI_WORD 0x1FFF3208
#define HSI_BITS 0x1FFF
#define HSI_FS (1 << RCC_ICSCR_HSI_FS_Pos)
#define LSI_WORD 0x1FFF3348
#elif defined(PY32F031x8)
#define HSI_WORD 0x1FFF0F04
#define HSI_BITS 0x1FFF
#define HSI_FS (1 << RCC_ICSCR_HSI_FS_Pos)
#define LSI_WORD 0x1FFF0FB0
#elif defined(PY32F032x8)
#define HSI_WORD 0x1FFF1100
#define HSI_BITS 0xFFFF
#define HSI_FS 0
#define LSI_WORD 0x1FFF109C
#else
#define HSI_WORD 0x1FFF0F04
#define HSI_BITS 0x1FFF
#define HSI_FS (1 << RCC_ICSCR_HSI_FS_Pos)
#define LSI_WORD 0x1FFF0FA4
#endif

// The HAL reads all four. The tables give the shift for HPRE and PPRE, and the
// HSI's frequency for HSI_FS.
const uint32_t AHBPrescTable[16] = {[8] = 1, 2, 3, 4, 6, 7, 8, 9};
const uint32_t APBPrescTable[8] = {[4] = 1, 2, 3, 4};
#if defined(PY32F002Bx5) || defined(PY32L020x5)
uint32_t SystemCoreClock = 24000000;
const uint32_t HSIFreqTable[8] = {4000000, 8000000, 0, 0, 24000000, 48000000};
#elif defined(PY32F032x8)
uint32_t SystemCoreClock = 8000000;
const uint32_t HSIFreqTable[8] = {8000000, 0, 24000000, 32000000, 48000000, 0, 64000000, 72000000};
#else
uint32_t SystemCoreClock = 8000000;
const uint32_t HSIFreqTable[8] = {4000000, 8000000, 16000000, 22120000, 24000000};
#endif

static uint32_t word(uint32_t address) {
    return *(volatile uint32_t *)address;
}

void SystemInit(void) {
    RCC->ICSCR = (RCC->ICSCR & 0xFFFF0000) | HSI_FS | (word(HSI_WORD) & HSI_BITS);
    RCC->ICSCR = (RCC->ICSCR & ~RCC_ICSCR_LSI_TRIM_Msk) | (word(LSI_WORD) & 0x1FF) << RCC_ICSCR_LSI_TRIM_Pos;
    SCB->VTOR = FLASH_BASE;
}
