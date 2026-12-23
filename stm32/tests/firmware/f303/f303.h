// The registers the STM32F303 test firmware uses, by hand from RM0316 rev 10
// and the ARMv7-M Architecture Reference Manual.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

// RM0316 section 4.5.1.
#define FLASH_ACR REG(0x40022000)
#define FLASH_ACR_LATENCY (7u << 0)

// RM0316 sections 9.4.1, 9.4.2, 9.4.6 and 9.4.8.
#define RCC_CR REG(0x40021000)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_CFGR REG(0x40021004)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS (3u << 2)
#define RCC_CFGR_SWS_PLL (2u << 2)
#define RCC_CFGR_PPRE1_DIV2 (4u << 8)
#define RCC_CFGR_PLLSRC_HSI_PREDIV (1u << 15)
#define RCC_CFGR_PLLMUL9 (7u << 18)
#define RCC_AHBENR REG(0x40021014)
#define RCC_AHBENR_IOPAEN (1u << 17)
#define RCC_APB1ENR REG(0x4002101C)
#define RCC_APB1ENR_USART2EN (1u << 17)

// RM0316 section 11.4, and table 3 for port A's base.
#define GPIOA_MODER REG(0x48000000)
#define GPIOA_ODR REG(0x48000014)
#define GPIOA_AFRL REG(0x48000020)

// RM0316 section 29.8, and table 3 for USART2's base.
#define USART2_CR1 REG(0x40004400)
#define USART2_BRR REG(0x4000440C)
#define USART2_ISR REG(0x4000441C)
#define USART2_RDR REG(0x40004424)
#define USART2_TDR REG(0x40004428)
#define USART_CR1_UE (1u << 0)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_TXEIE (1u << 7)
#define USART_ISR_RXNE (1u << 5)
#define USART_ISR_TXE (1u << 7)
// RM0316 table 82.
#define USART2_IRQn 38

// DDI 0403E sections B3.3.2 and B3.4.3.
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)
#define NVIC_ISER(n) REG(0xE000E100 + 4 * (n))
