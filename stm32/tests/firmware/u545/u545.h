// The registers the test firmware uses, by hand from RM0456 rev 7, and the
// startup code.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR REG(0x46020C00)
#define RCC_CR_HSEON (1u << 16)
#define RCC_CR_HSERDY (1u << 17)
#define RCC_CR_HSI48ON (1u << 12)
#define RCC_CR_HSI48RDY (1u << 13)
#define RCC_CR_PLL1ON (1u << 24)
#define RCC_CR_PLL1RDY (1u << 25)
#define RCC_CFGR1 REG(0x46020C1C)
#define RCC_CFGR1_SW_PLL1 (3u << 0)
#define RCC_CFGR1_SWS (3u << 2)
#define RCC_CFGR1_SWS_PLL1 (3u << 2)
#define RCC_CFGR2 REG(0x46020C20)
#define RCC_CFGR2_HPRE (15u << 0)
#define RCC_CFGR2_HPRE_2 (8u << 0)
#define RCC_PLL1CFGR REG(0x46020C28)
#define RCC_PLL1CFGR_PLL1SRC_MSIS (1u << 0)
#define RCC_PLL1CFGR_PLL1SRC_HSE (3u << 0)
#define RCC_PLL1CFGR_PLL1M_4 (3u << 8)
#define RCC_PLL1CFGR_PLL1REN (1u << 18)
#define RCC_PLL1DIVR REG(0x46020C34)
#define RCC_AHB2ENR1 REG(0x46020C8C)
#define RCC_AHB2ENR1_GPIOAEN (1u << 0)
#define RCC_AHB2ENR1_OTGEN (1u << 14)
#define RCC_AHB2ENR1_OTGHSPHYEN (1u << 15)
#define RCC_AHB3ENR REG(0x46020C94)
#define RCC_AHB3ENR_PWREN (1u << 2)
#define RCC_APB1ENR1 REG(0x46020C9C)
#define RCC_APB1ENR1_CRSEN (1u << 24)
#define RCC_APB2ENR REG(0x46020CA4)
#define RCC_APB2ENR_USART1EN (1u << 14)
#define RCC_APB2ENR_USBEN (1u << 24)

#define RCC_APB3ENR REG(0x46020CA8)
#define RCC_APB3ENR_SYSCFGEN (1u << 1)

#define SYSCFG_OTGHSPHYCR REG(0x46000474)
#define SYSCFG_OTGHSPHYCR_EN (1u << 0)
#define SYSCFG_OTGHSPHYCR_CLKSEL_16MHZ (3u << 2)

#define FLASH_ACR REG(0x40022000)
#define FLASH_ACR_LATENCY (15u << 0)
#define FLASH_ACR_PRFTEN (1u << 8)

#define ICACHE_CR REG(0x40030400)
#define ICACHE_CR_EN (1u << 0)
#define ICACHE_SR REG(0x40030404)
#define ICACHE_SR_BUSYF (1u << 0)

#define PWR_VOSR REG(0x4602080C)
#define PWR_VOSR_USBBOOSTRDY (1u << 13)
#define PWR_VOSR_BOOSTRDY (1u << 14)
#define PWR_VOSR_VOSRDY (1u << 15)
#define PWR_VOSR_VOS_RANGE1 (3u << 16)
#define PWR_VOSR_BOOSTEN (1u << 18)
#define PWR_VOSR_USBPWREN (1u << 19)
#define PWR_VOSR_USBBOOSTEN (1u << 20)
#define PWR_SVMCR REG(0x46020810)
#define PWR_SVMCR_USV (1u << 28)

#define CRS_CR REG(0x40006000)
#define CRS_CR_CEN (1u << 5)
#define CRS_CR_AUTOTRIMEN (1u << 6)

#define GPIOA_MODER REG(0x42020000)
#define GPIOA_ODR REG(0x42020014)
#define GPIOA_AFRH REG(0x42020024)

#define USART1_CR1 REG(0x40013800)
#define USART1_BRR REG(0x4001380C)
#define USART1_ISR REG(0x4001381C)
#define USART1_RDR REG(0x40013824)
#define USART1_TDR REG(0x40013828)
#define USART_ISR_RXNE (1u << 5)
#define USART_ISR_TXE (1u << 7)
#define USART_CR1_UE (1u << 0)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_TXEIE (1u << 7)
#define USART1_IRQn 61
#define LAST_IRQn 73

#define NVIC_ISER1 REG(0xE000E104)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)

#ifdef FAST
#define HCLK 160000000u
#else
// The MSIS, after reset.
#define HCLK 4000000u
#endif
#define PCLK2 HCLK

int main(void);
void SysTick_Handler(void) __attribute__((weak));
void USART1_IRQHandler(void) __attribute__((weak));
void USB_IRQHandler(void) __attribute__((weak));

extern uint32_t _stack_top, _data_start, _data_end, _data_load, _bss_start, _bss_end;

__attribute__((noreturn)) void reset(void) {
    const uint32_t *load = &_data_load;
    for (uint32_t *word = &_data_start; word < &_data_end; word++) *word = *load++;
    for (uint32_t *word = &_bss_start; word < &_bss_end; word++) *word = 0;
    main();
    for (;;) {
    }
}

// The vectors up to the USB's: RM0456 rev 7 table 186.
__attribute__((section(".vectors"), used)) static const void *const vectors[16 + LAST_IRQn + 1] = {
    [0] = &_stack_top,
    [1] = reset,
    [15] = SysTick_Handler,
    [16 + USART1_IRQn] = USART1_IRQHandler,
    [16 + LAST_IRQn] = USB_IRQHandler,
};

#ifdef FAST
// HCLK at 160 MHz, from the MSIS over PLL1M 1, PLL1N 80 and PLL1R 2, in the
// order of RM0456 rev 7 section 10.5.4: the booster's clock, voltage range 1
// with the booster, and 4 wait states (table 54). With the ICACHE and the
// prefetch. On the STM32U5A5 it is from a crystal of 16 MHz, over PLL1M 4, and
// by way of 80 MHz, as HCLK may not change by more at once.
static void clocks(void) {
    RCC_AHB3ENR |= RCC_AHB3ENR_PWREN;
#ifdef STM32U5A5xx
    RCC_CR |= RCC_CR_HSEON;
    while (!(RCC_CR & RCC_CR_HSERDY)) {
    }
    RCC_PLL1CFGR = RCC_PLL1CFGR_PLL1SRC_HSE | RCC_PLL1CFGR_PLL1M_4 | RCC_PLL1CFGR_PLL1REN;
    RCC_CFGR2 = (RCC_CFGR2 & ~RCC_CFGR2_HPRE) | RCC_CFGR2_HPRE_2;
#else
    RCC_PLL1CFGR = RCC_PLL1CFGR_PLL1SRC_MSIS | RCC_PLL1CFGR_PLL1REN;
#endif
    RCC_PLL1DIVR = (2u - 1) << 24 | (2u - 1) << 16 | (2u - 1) << 9 | (80u - 1);
    PWR_VOSR = PWR_VOSR_VOS_RANGE1 | PWR_VOSR_BOOSTEN;
    while (!(PWR_VOSR & PWR_VOSR_VOSRDY)) {
    }
    while (!(PWR_VOSR & PWR_VOSR_BOOSTRDY)) {
    }
    FLASH_ACR = FLASH_ACR_PRFTEN | 4u;
    while ((FLASH_ACR & FLASH_ACR_LATENCY) != 4u) {
    }
    while (ICACHE_SR & ICACHE_SR_BUSYF) {
    }
    ICACHE_CR |= ICACHE_CR_EN;
    RCC_CR |= RCC_CR_PLL1ON;
    while (!(RCC_CR & RCC_CR_PLL1RDY)) {
    }
    RCC_CFGR1 = RCC_CFGR1_SW_PLL1;
    while ((RCC_CFGR1 & RCC_CFGR1_SWS) != RCC_CFGR1_SWS_PLL1) {
    }
#ifdef STM32U5A5xx
    // At least 5 us at 80 MHz.
    for (volatile int i = 0; i < 200; i++) {
    }
    RCC_CFGR2 &= ~RCC_CFGR2_HPRE;
#endif
}

#ifdef STM32U5A5xx
// The supply and the clocks of the OTG_HS and its PHY, which runs from the
// crystal: RM0456 rev 7 section 10.7.12. PA11 and PA12 stay in analog mode.
static inline void usb_start(void) {
    PWR_SVMCR |= PWR_SVMCR_USV;
    PWR_VOSR |= PWR_VOSR_USBPWREN | PWR_VOSR_USBBOOSTEN;
    while (!(PWR_VOSR & PWR_VOSR_USBBOOSTRDY)) {
    }
    RCC_APB3ENR |= RCC_APB3ENR_SYSCFGEN;
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_OTGEN | RCC_AHB2ENR1_OTGHSPHYEN;
    SYSCFG_OTGHSPHYCR |= SYSCFG_OTGHSPHYCR_CLKSEL_16MHZ;
    SYSCFG_OTGHSPHYCR |= SYSCFG_OTGHSPHYCR_EN;
}
#endif
#else
static void clocks(void) {}
#endif
