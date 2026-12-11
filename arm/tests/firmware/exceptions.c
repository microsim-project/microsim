// Exceptions on the bare machine: SVC with an argument, SysTick waking WFI,
// and PendSV pended inside the SysTick handler at a lower priority, so it
// runs only after SysTick returns.
//
// Register addresses from the ARMv6-M Architecture Reference Manual, B3.
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(addr))
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define ICSR REG(0xE000ED04)
#define SHPR3 REG(0xE000ED20)
#define RESULTS ((volatile uint32_t *)0x20000000)

static volatile uint32_t ticks, svc_argument, pendsv_runs, order_length;
static volatile char order[8];

static void record(char c) {
    if (order_length < sizeof order) order[order_length++] = c;
}

void SysTick_Handler(void) {
    ticks++;
    record('T');
    if (ticks == 3) ICSR = 1u << 28; // PENDSVSET
}

void PendSV_Handler(void) {
    pendsv_runs++;
    record('P');
}

// The SVC handler finds its argument in r0 of the stacked frame.
__attribute__((naked)) void SVC_Handler(void) {
    __asm volatile(
        "mrs r0, msp\n"
        "ldr r0, [r0]\n"
        "ldr r1, =svc_argument\n"
        "str r0, [r1]\n"
        "bx lr\n");
}

int main(void) {
    // SysTick more urgent than PendSV.
    SHPR3 = 0x40u << 24 | 0xC0u << 16;

    register uint32_t r0 __asm("r0") = 42;
    __asm volatile("svc #0" : : "r"(r0) : "r1", "memory");

    SYST_RVR = 999;
    SYST_CVR = 0;
    SYST_CSR = 7; // enable, interrupt, core clock
    while (ticks < 10) __asm volatile("wfi");
    SYST_CSR = 0;

    RESULTS[0] = ticks;
    RESULTS[1] = svc_argument;
    RESULTS[2] = pendsv_runs;
    for (uint32_t i = 0; i < 4; i++) ((volatile char *)&RESULTS[3])[i] = order[i];
    return 0;
}
