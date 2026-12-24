// The registers the test firmware uses, by hand from RM0383 rev 4, and the
// startup code.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR REG(0x40023800)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_PLLCFGR REG(0x40023804)
#define RCC_CFGR REG(0x40023808)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS (3u << 2)
#define RCC_CFGR_SWS_PLL (2u << 2)
#define RCC_CFGR_PPRE1_DIV2 (4u << 10)
#define RCC_AHB1ENR REG(0x40023830)
#define RCC_AHB1ENR_GPIOAEN (1u << 0)
#define RCC_APB1ENR REG(0x40023840)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define RCC_APB1ENR_PWREN (1u << 28)

#define FLASH_ACR REG(0x40023C00)
#define FLASH_ACR_LATENCY (15u << 0)
#define FLASH_ACR_PRFTEN (1u << 8)
#define FLASH_ACR_ICEN (1u << 9)
#define FLASH_ACR_DCEN (1u << 10)

#define PWR_CR REG(0x40007000)
#define PWR_CR_VOS (3u << 14)
#define PWR_CSR REG(0x40007004)
#define PWR_CSR_VOSRDY (1u << 14)

#define GPIOA_MODER REG(0x40020000)
#define GPIOA_ODR REG(0x40020014)
#define GPIOA_AFRL REG(0x40020020)

#define USART2_SR REG(0x40004400)
#define USART2_DR REG(0x40004404)
#define USART2_BRR REG(0x40004408)
#define USART2_CR1 REG(0x4000440C)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TXE (1u << 7)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_TXEIE (1u << 7)
#define USART_CR1_UE (1u << 13)
#define USART2_IRQn 38

#define NVIC_ISER1 REG(0xE000E104)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)

#ifdef FAST
#define HCLK 100000000u
#define PCLK1 50000000u
#else
// The HSI, after reset.
#define HCLK 16000000u
#define PCLK1 HCLK
#endif

int main(void);
void SysTick_Handler(void) __attribute__((weak));
void USART2_IRQHandler(void) __attribute__((weak));

extern uint32_t _stack_top, _bss_start, _bss_end;

__attribute__((noreturn)) void reset(void) {
    for (uint32_t *word = &_bss_start; word < &_bss_end; word++) *word = 0;
    main();
    for (;;) {
    }
}

// The vectors up to USART2's: RM0383 rev 4 table 37.
__attribute__((section(".vectors"), used)) static const void *const vectors[16 + USART2_IRQn + 1] = {
    [0] = &_stack_top,
    [1] = reset,
    [15] = SysTick_Handler,
    [16 + USART2_IRQn] = USART2_IRQHandler,
};

#ifdef FAST
// HCLK at 100 MHz and PCLK1 at 50 MHz, from the HSI over PLLM 8, PLLN 100 and
// PLLP 2, with 3 wait states at 3.3 V (RM0383 rev 4 table 5) and the regulator
// in scale 1 (section 5.4.1).
static void clocks(void) {
    RCC_APB1ENR |= RCC_APB1ENR_PWREN;
    PWR_CR |= PWR_CR_VOS;
    RCC_PLLCFGR = (RCC_PLLCFGR & ~0x0F437FFFu) | 4u << 24 | 100u << 6 | 8u;
    RCC_CR |= RCC_CR_PLLON;
    while (!(RCC_CR & RCC_CR_PLLRDY)) {
    }
    while (!(PWR_CSR & PWR_CSR_VOSRDY)) {
    }
    FLASH_ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | 3u;
    while ((FLASH_ACR & FLASH_ACR_LATENCY) != 3u) {
    }
    RCC_CFGR = RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_SW_PLL;
    while ((RCC_CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}
#else
static void clocks(void) {}
#endif
