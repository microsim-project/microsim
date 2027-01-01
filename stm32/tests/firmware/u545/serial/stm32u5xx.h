// What TinyUSB takes from ST's headers for the STM32U545, the STM32U575 and the
// STM32U5A5, by hand from RM0456 rev 7: the USB's registers in section 71.6, the
// address of the OTG in table 5, and their interrupt in table 186.
#pragma once
#include <stdint.h>

#if defined(STM32U575xx) || defined(STM32U5A5xx)
#ifdef STM32U5A5xx
typedef enum { OTG_HS_IRQn = 73 } IRQn_Type;

#define USB_OTG_HS_BASE 0x42040000u
#define USB_OTG_HS ((void *)USB_OTG_HS_BASE)
#else
typedef enum { OTG_FS_IRQn = 73 } IRQn_Type;

#define USB_OTG_FS_BASE 0x42040000u
#define USB_OTG_FS ((void *)USB_OTG_FS_BASE)
#endif

// HCLK, as `clocks` sets it.
#define SystemCoreClock 160000000u

#define __NOP() __asm__ volatile("nop")
#else
typedef enum { USB_IRQn = 73 } IRQn_Type;

typedef struct {
    volatile uint32_t CHEPR[16];
    volatile uint32_t CNTR, ISTR, FNR, DADDR;
    uint32_t reserved;
    volatile uint32_t LPMCSR, BCDR;
} USB_DRD_TypeDef;

#define USB_DRD_BASE 0x40016000u
#define USB_DRD_PMAADDR 0x40016400u
#define USB_DRD_FS ((USB_DRD_TypeDef *)USB_DRD_BASE)

#define USB_CNTR_USBRST (1u << 0)
#define USB_CNTR_PDWN (1u << 1)
#define USB_CNTR_SUSPRDY (1u << 2)
#define USB_CNTR_SUSPEN (1u << 3)
#define USB_CNTR_L2RES (1u << 4)
#define USB_CNTR_ESOFM (1u << 8)
#define USB_CNTR_SOFM (1u << 9)
#define USB_CNTR_RESETM (1u << 10)
#define USB_CNTR_SUSPM (1u << 11)
#define USB_CNTR_WKUPM (1u << 12)
#define USB_CNTR_PMAOVRM (1u << 14)
#define USB_CNTR_CTRM (1u << 15)

#define USB_ISTR_IDN 0xFu
#define USB_ISTR_ESOF (1u << 8)
#define USB_ISTR_SOF (1u << 9)
#define USB_ISTR_RESET (1u << 10)
#define USB_ISTR_SUSP (1u << 11)
#define USB_ISTR_WKUP (1u << 12)
#define USB_ISTR_PMAOVR (1u << 14)
#define USB_ISTR_CTR (1u << 15)

#define USB_FNR_FN 0x7FFu
#define USB_DADDR_EF (1u << 7)
#define USB_BCDR_DPPU (1u << 15)

#define USB_CHEP_ADDR 0xFu
#define USB_EPTX_STAT (3u << 4)
#define USB_CHEP_TX_DTOG1 (1u << 4)
#define USB_CHEP_TX_DTOG2 (2u << 4)
#define USB_EP_DTOG_TX (1u << 6)
#define USB_EP_VTTX (1u << 7)
#define USB_EP_KIND_MASK (1u << 8)
#define USB_CHEP_UTYPE (3u << 9)
#define USB_EP_TYPE_MASK USB_CHEP_UTYPE
#define USB_EP_SETUP (1u << 11)
#define USB_CH_RX_VALID (3u << 12)
#define USB_CHEP_RX_DTOG1 (1u << 12)
#define USB_CHEP_RX_DTOG2 (2u << 12)
#define USB_EP_DTOG_RX (1u << 14)
#define USB_EP_VTRX (1u << 15)

#define USB_EP_BULK (0u << 9)
#define USB_EP_CONTROL (1u << 9)
#define USB_EP_ISOCHRONOUS (2u << 9)
#define USB_EP_INTERRUPT (3u << 9)

// The bits that a write does not toggle.
#define USB_CHEP_REG_MASK                                                                          \
    (USB_EP_VTRX | USB_EP_SETUP | USB_CHEP_UTYPE | USB_EP_KIND_MASK | USB_EP_VTTX | USB_CHEP_ADDR)
#define USB_CHEP_TX_DTOGMASK (USB_EPTX_STAT | USB_CHEP_REG_MASK)
#define USB_CHEP_RX_DTOGMASK (USB_CH_RX_VALID | USB_CHEP_REG_MASK)
#endif

static inline void __DSB(void) {
    __asm__ volatile("dsb" ::: "memory");
}

static inline void __ISB(void) {
    __asm__ volatile("isb" ::: "memory");
}

static inline void NVIC_EnableIRQ(IRQn_Type irq) {
    ((volatile uint32_t *)0xE000E100)[irq / 32] = 1u << irq % 32;
}

static inline void NVIC_DisableIRQ(IRQn_Type irq) {
    ((volatile uint32_t *)0xE000E180)[irq / 32] = 1u << irq % 32;
    __DSB();
    __ISB();
}
