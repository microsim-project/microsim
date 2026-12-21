// The registers the test firmware uses, by hand from RM0490 and the
// ARMv6-M Architecture Reference Manual.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR REG(0x40021000)
#define RCC_CR_HSIDIV (7u << 11)
#define RCC_CFGR REG(0x40021008)
#define RCC_CFGR_PPRE (7u << 12)
#define RCC_CFGR_PPRE_DIV2 (4u << 12)
#define RCC_IOPENR REG(0x40021034)
#define RCC_IOPENR_GPIOAEN (1u << 0)
#define RCC_APBENR1 REG(0x4002103C)
#define RCC_APBENR1_USART2EN (1u << 17)

#define FLASH_ACR REG(0x40022000)
#define FLASH_ACR_LATENCY (7u << 0)

#define GPIOA_MODER REG(0x50000000)
#define GPIOA_ODR REG(0x50000014)
#define GPIOA_BSRR REG(0x50000018)
#define GPIOA_AFRL REG(0x50000020)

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
#define USART2_IRQn 28

#define NVIC_ISER REG(0xE000E100)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)

// The core clock after reset: HSI48 divided by 4.
#define HCLK 12000000u
