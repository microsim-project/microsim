// The registers the STM32G071 test firmware uses, by hand from RM0444 rev 6
// and the ARMv6-M Architecture Reference Manual.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

// RM0444 sections 5.4.13 and 5.4.15.
#define RCC_IOPENR REG(0x40021034)
#define RCC_IOPENR_GPIOAEN (1u << 0)
#define RCC_APBENR1 REG(0x4002103C)
#define RCC_APBENR1_USART2EN (1u << 17)

// RM0444 section 7.5.
#define GPIOA_MODER REG(0x50000000)
#define GPIOA_ODR REG(0x50000014)
#define GPIOA_AFRL REG(0x50000020)

// RM0444 section 33.8, and table 6 for USART2's base.
#define USART2_CR1 REG(0x40004400)
#define USART2_BRR REG(0x4000440C)
#define USART2_ISR REG(0x4000441C)
#define USART2_TDR REG(0x40004428)
#define USART_CR1_UE (1u << 0)
#define USART_CR1_TE (1u << 3)
#define USART_ISR_TC (1u << 6)
#define USART_ISR_TXE (1u << 7)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)

// The core clock after reset: HSI16 undivided (RM0444 section 5.4.1).
#define HCLK 16000000u
