// The registers the test firmware uses, by hand from RM0490 and the
// ARMv6-M Architecture Reference Manual.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_IOPENR REG(0x40021034)
#define RCC_IOPENR_GPIOAEN (1u << 0)

#define GPIOA_MODER REG(0x50000000)
#define GPIOA_ODR REG(0x50000014)
#define GPIOA_BSRR REG(0x50000018)

#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)

// The core clock after reset: HSI48 divided by 4.
#define HCLK 12000000u
