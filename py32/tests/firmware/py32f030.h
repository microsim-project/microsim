// The registers the test firmware uses, by hand from the PY32F030 Reference
// Manual V1.6 and the ARMv6-M Architecture Reference Manual.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR REG(0x40021000)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_ICSCR REG(0x40021004)
#define RCC_ICSCR_HSI (0xFFFFu << 0) // HSI_FS and HSI_TRIM
#define RCC_CFGR REG(0x40021008)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS (7u << 3)
#define RCC_CFGR_SWS_PLL (2u << 3)
#define RCC_IOPENR REG(0x40021034)
#define RCC_IOPENR_GPIOAEN (1u << 0)
#define RCC_APBENR2 REG(0x40021040)
#define RCC_APBENR2_USART1EN (1u << 14)

// The factory's HSI_FS and HSI_TRIM for 24 MHz.
#define FACTORY_HSI_24MHZ REG(0x1FFF0F10)

#define FLASH_ACR REG(0x40022000)
#define FLASH_ACR_LATENCY (1u << 0)

#define GPIOA_MODER REG(0x50000000)
#define GPIOA_ODR REG(0x50000014)
#define GPIOA_AFRL REG(0x50000020)

#define USART1_SR REG(0x40013800)
#define USART1_DR REG(0x40013804)
#define USART1_BRR REG(0x40013808)
#define USART1_CR1 REG(0x4001380C)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TXE (1u << 7)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_UE (1u << 13)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)
