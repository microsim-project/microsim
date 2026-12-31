// The Secure program. It sets up what is secure, keeps USART1 for itself, and
// starts the Non-secure program, for which it has the functions of gateway.h.
// By hand from RM0456 rev 7 and the Armv8-M Architecture Reference Manual.
#include <arm_cmse.h>

#include "gateway.h"
#include "start.h"

#define NONSECURE_VECTORS 0x08040000u

#define SCB_NSACR REG(0xE000ED8C)
#define SCB_SHCSR REG(0xE000ED24)
#define SCB_SHCSR_SECUREFAULTENA (1u << 19)
#define SCB_VTOR_NS REG(0xE002ED08)
#define SAU_CTRL REG(0xE000EDD0)
#define SAU_RNR REG(0xE000EDD8)
#define SAU_RBAR REG(0xE000EDDC)
#define SAU_RLAR REG(0xE000EDE0)
#define SFSR REG(0xE000EDE4)
#define NVIC_ISER(irq) REG(0xE000E100 + 4 * ((irq) / 32))
#define NVIC_ITNS(irq) REG(0xE000E380 + 4 * ((irq) / 32))

#define RCC (0x46020C00 + SECURE)
#define RCC_AHB1ENR REG(RCC + 0x88)
#define RCC_AHB1ENR_GTZC1EN (1u << 24)
#define RCC_AHB2ENR1 REG(RCC + 0x8C)
#define RCC_APB2ENR REG(RCC + 0xA4)
#define RCC_APB2ENR_USART1EN (1u << 14)

#define GPIOA (0x42020000 + SECURE)
#define GPIOA_MODER REG(GPIOA + 0x00)
#define GPIOA_AFRH REG(GPIOA + 0x24)
#define GPIOA_SECCFGR REG(GPIOA + 0x30)

#define TZSC1_SECCFGR2 REG(0x40032414 + SECURE)
#define TZSC1_SECCFGR2_USART1SEC (1u << 3)
#define TZIC1 (0x40032800 + SECURE)
#define TZIC1_IER2 REG(TZIC1 + 0x04)
#define TZIC1_SR2 REG(TZIC1 + 0x14)
#define TZIC1_FCR2 REG(TZIC1 + 0x24)
#define MPCBB1_SECCFGR(x) REG(0x40032D00 + SECURE + 4 * (x))

#define USART1 (0x40013800 + SECURE)
#define USART1_CR1 REG(USART1 + 0x00)
#define USART1_BRR REG(USART1 + 0x0C)
#define USART1_ISR REG(USART1 + 0x1C)
#define USART1_RDR REG(USART1 + 0x24)
#define USART1_TDR REG(USART1 + 0x28)
#define USART_ISR_RXNE (1u << 5)
#define USART_ISR_TXE (1u << 7)
#define USART_CR1_ENABLE (1u << 0 | 1u << 2 | 1u << 3 | 1u << 5)
#define USART_CR1_TXEIE (1u << 7)

typedef void __attribute__((cmse_nonsecure_call)) nonsecure_reset(void);

// Bytes waiting to be sent.
static volatile uint8_t queue[256];
static volatile uint8_t head, tail;
static uint32_t __attribute__((cmse_nonsecure_call)) (*volatile on_received)(uint32_t);
static float sum;
static uint32_t samples;

static void put(uint8_t byte) {
    __asm__ volatile("cpsid i");
    queue[head++] = byte;
    USART1_CR1 |= USART_CR1_TXEIE;
    __asm__ volatile("cpsie i");
}

__attribute__((cmse_nonsecure_entry)) int secure_print(const char *text, uint32_t length) {
    text = cmse_check_address_range((void *)text, length, CMSE_NONSECURE | CMSE_MPU_READ);
    if (!text) return -1;
    while (length--) put(*text++);
    return 0;
}

__attribute__((cmse_nonsecure_entry)) int secure_on_received(received *callback) {
    if (!cmse_check_address_range((void *)callback, 2, CMSE_NONSECURE)) return -1;
    on_received = (void *)cmse_nsfptr_create(callback);
    return 0;
}

__attribute__((cmse_nonsecure_entry)) float secure_mean(float sample) {
    sum += sample;
    return sum / ++samples;
}

static void USART1_IRQHandler(void) {
    uint32_t isr = USART1_ISR;
    if (isr & USART_ISR_RXNE) {
        uint32_t byte = USART1_RDR;
        if (on_received) put(on_received(byte));
    }
    if ((isr & USART_ISR_TXE) && (USART1_CR1 & USART_CR1_TXEIE)) {
        if (tail != head) {
            USART1_TDR = queue[tail++];
        } else {
            USART1_CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

// The Non-secure program has reached for USART1.
static void GTZC_IRQHandler(void) {
    TZIC1_FCR2 = TZIC1_SR2;
    for (const char *text = "[denied]"; *text; text++) put(*text);
}

// The Non-secure program has reached for Secure memory: go on after the
// instruction, a load of 16 bits, with nothing read.
static void secure_fault(void) {
    SFSR = SFSR;
    uint32_t *frame;
    __asm__ volatile("mrs %0, msp_ns" : "=r"(frame));
    frame[6] += 2;
    for (const char *text = "[fault]"; *text; text++) put(*text);
}

__attribute__((section(".vectors"), used)) static const void *const vectors[16 + USART1_IRQn + 1] = {
    [0] = &_stack_top,
    [1] = reset,
    [7] = secure_fault,
    [16 + GTZC_IRQn] = GTZC_IRQHandler,
    [16 + USART1_IRQn] = USART1_IRQHandler,
};

static void region(uint32_t number, uint32_t first, uint32_t last, uint32_t is_callable) {
    SAU_RNR = number;
    SAU_RBAR = first;
    SAU_RLAR = (last & ~0x1Fu) | is_callable << 1 | 1;
}

int main(void) {
    region(0, 0x0C03E000, 0x0C03FFFF, 1);
    region(1, 0x08040000, 0x0807FFFF, 0);
    region(2, 0x20000000, 0x2002FFFF, 0);
    region(3, 0x40000000, 0x4FFFFFFF, 0);
    SAU_CTRL = 1;
    SCB_SHCSR |= SCB_SHCSR_SECUREFAULTENA;
    __asm__ volatile("dsb\nisb");

    RCC_AHB1ENR |= RCC_AHB1ENR_GTZC1EN;
    RCC_AHB2ENR1 |= 1;
    RCC_APB2ENR |= RCC_APB2ENR_USART1EN;
    for (uint32_t x = 0; x < 12; x++) MPCBB1_SECCFGR(x) = 0;
    TZSC1_SECCFGR2 = TZSC1_SECCFGR2_USART1SEC;
    TZIC1_IER2 = TZSC1_SECCFGR2_USART1SEC;

    // PA9 and PA10: AF7, USART1_TX and USART1_RX. The other pins are not
    // secure.
    GPIOA_AFRH = (GPIOA_AFRH & ~(0xFFu << 4)) | 0x77u << 4;
    GPIOA_MODER = (GPIOA_MODER & ~(0xFu << 18)) | 0xAu << 18;
    GPIOA_SECCFGR = 1u << 9 | 1u << 10;
    USART1_BRR = 35;
    USART1_CR1 = USART_CR1_ENABLE;

    NVIC_ITNS(TIM2_IRQn) |= 1u << (TIM2_IRQn % 32);
    NVIC_ISER(GTZC_IRQn) = 1u << GTZC_IRQn;
    NVIC_ISER(USART1_IRQn) = 1u << (USART1_IRQn % 32);
    SCB_NSACR |= 3u << 10;

    const uint32_t *nonsecure = (const uint32_t *)NONSECURE_VECTORS;
    SCB_VTOR_NS = NONSECURE_VECTORS;
    __asm__ volatile("msr msp_ns, %0" : : "r"(nonsecure[0]));
    ((nonsecure_reset *)cmse_nsfptr_create(nonsecure[1]))();
}
