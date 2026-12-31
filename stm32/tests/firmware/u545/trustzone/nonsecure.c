// The Non-secure program. It blinks PA5 from TIM2, counts from SysTick, and
// has the Secure program send its text on USART1.
#include "gateway.h"
#include "start.h"

#define RCC_AHB2ENR1 REG(0x46020C8C)
#define RCC_AHB2ENR1_GPIOAEN (1u << 0)
#define RCC_APB1ENR1 REG(0x46020C9C)
#define RCC_APB1ENR1_TIM2EN (1u << 0)
#define GPIOA_MODER REG(0x42020000)
#define GPIOA_ODR REG(0x42020014)
#define TIM2_CR1 REG(0x40000000)
#define TIM2_DIER REG(0x4000000C)
#define TIM2_SR REG(0x40000010)
#define TIM2_PSC REG(0x40000028)
#define TIM2_ARR REG(0x4000002C)
#define USART1_CR1 REG(0x40013800)
#define NVIC_ISER1 REG(0xE000E104)
#define SECURE_RAM 0x30030000u

static volatile uint32_t ticks;

static void SysTick_Handler(void) {
    ticks++;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0;
    GPIOA_ODR ^= 1u << 5;
}

__attribute__((section(".vectors"), used)) static const void *const vectors[16 + TIM2_IRQn + 1] = {
    [0] = &_stack_top,
    [1] = reset,
    [15] = SysTick_Handler,
    [16 + TIM2_IRQn] = TIM2_IRQHandler,
};

#define PRINT(text) secure_print(text, sizeof text - 1)

// Answer in upper case, called by the Secure program in its interrupt.
static uint32_t shout(uint32_t byte) {
    return byte >= 'a' && byte <= 'z' ? byte - ('a' - 'A') : byte;
}

// Read a word of `addr` with an instruction of 16 bits.
static uint32_t peek(uint32_t addr) {
    register uint32_t r0 __asm__("r0") = addr;
    __asm__ volatile("ldr.n r0, [r0]" : "+r"(r0));
    return r0;
}

int main(void) {
    RCC_AHB2ENR1 |= RCC_AHB2ENR1_GPIOAEN;
    RCC_APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    GPIOA_MODER = (GPIOA_MODER & ~(3u << 10)) | 1u << 10;
    // At 4 MHz: PA5 changes every 5 ms, and there is a tick every 100 us.
    TIM2_PSC = 40 - 1;
    TIM2_ARR = 500 - 1;
    TIM2_DIER = 1;
    TIM2_CR1 = 1;
    NVIC_ISER1 = 1u << (TIM2_IRQn - 32);
    SYST_RVR = 400 - 1;
    SYST_CVR = 0;
    SYST_CSR = 7;

    PRINT("hello ");
    // USART1 is secure: this reads as 0, and the Secure program hears of it.
    if (USART1_CR1 == 0) PRINT("0 ");
    // Secure memory: the core takes a SecureFault.
    peek(SECURE_RAM);
    // Nor does the Secure program read it on behalf of this one.
    if (secure_print((const char *)SECURE_RAM, 4) == -1) PRINT(" refused ");

    // The registers of the FPU, over calls and interrupts of either state.
    float mean = 0, kept = 0.5f;
    for (uint32_t sample = 1; sample <= 99; sample++) {
        mean = secure_mean(sample);
        kept *= sample & 1 ? 2.0f : 0.5f;
    }
    if (mean == 50.0f && kept == 1.0f) PRINT("mean 50\n");
    secure_on_received(shout);
    for (;;) __asm__ volatile("wfi");
}
