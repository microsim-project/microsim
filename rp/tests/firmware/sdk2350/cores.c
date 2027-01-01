// Runs both cores with the Pico SDK, and prints on UART0. Core 1 squares the
// words that it gets through a FIFO. Then both count in the same variables, with
// atomic instructions and under a spin lock, core 0 rings a doorbell of core 1,
// and each core waits for a time of the RISC-V platform timer. At the end core 0
// resets core 1 and launches it again, to print itself.
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/irq.h"
#include "hardware/riscv_platform_timer.h"
#include "hardware/sync.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#define TURNS 1000

static atomic_uint counted;
static uint locked;
static spin_lock_t *lock;
static int doorbell;
static volatile uint rings;

static void on_doorbell(void) {
    if (multicore_doorbell_is_set_current_core(doorbell)) {
        multicore_doorbell_clear_current_core(doorbell);
        rings = rings + 1;
        multicore_fifo_push_blocking(get_core_num());
    }
}

static void on_timer(void) {
    // No later time ends the request.
    riscv_timer_set_mtimecmp(UINT64_MAX);
    irq_set_enabled(SIO_IRQ_MTIMECMP, false);
}

static void count(void) {
    for (uint turn = 0; turn < TURNS; turn++) {
        atomic_fetch_add(&counted, 1);
        uint32_t state = spin_lock_blocking(lock);
        locked++;
        spin_unlock(lock, state);
    }
}

// Wait for `us` microseconds, and give how many they were.
static uint wait(uint us) {
    uint64_t start = riscv_timer_get_mtime();
    irq_set_exclusive_handler(SIO_IRQ_MTIMECMP, on_timer);
    riscv_timer_set_mtimecmp(start + us);
    irq_set_enabled(SIO_IRQ_MTIMECMP, true);
    while (irq_is_enabled(SIO_IRQ_MTIMECMP)) __wfi();
    irq_remove_handler(SIO_IRQ_MTIMECMP, on_timer);
    return (uint)(riscv_timer_get_mtime() - start);
}

static void work(void) {
    for (uint i = 0; i < 3; i++) {
        uint32_t word = multicore_fifo_pop_blocking();
        multicore_fifo_push_blocking(word * word);
    }
    count();
    uint irq = multicore_doorbell_irq_num(doorbell);
    irq_set_exclusive_handler(irq, on_doorbell);
    irq_set_enabled(irq, true);
    multicore_fifo_push_blocking(0);
    while (rings < 2) __wfi();
    multicore_fifo_push_blocking(wait(300));
}

static void print(void) {
    printf("core %u has %lu\n", get_core_num(), (unsigned long)multicore_fifo_pop_blocking());
    multicore_fifo_push_blocking(0);
}

int main(void) {
    stdio_init_all();
    lock = spin_lock_init(spin_lock_claim_unused(true));
    doorbell = multicore_doorbell_claim_unused(0b11, true);

    multicore_launch_core1(work);
    for (uint32_t word = 1000; word < 1003; word++) {
        multicore_fifo_push_blocking(word);
        printf("%lu\n", (unsigned long)multicore_fifo_pop_blocking());
    }
    count();
    multicore_fifo_pop_blocking();
    printf("counted %u %u\n", atomic_load(&counted), locked);
    for (uint ring = 0; ring < 2; ring++) {
        multicore_doorbell_set_other_core(doorbell);
        printf("doorbell of core %lu\n", (unsigned long)multicore_fifo_pop_blocking());
    }
    uint waited = wait(200);
    uint other = multicore_fifo_pop_blocking();
    printf("waited %d %d\n", waited >= 200 && waited < 220, other >= 300 && other < 320);

    multicore_reset_core1();
    multicore_launch_core1(print);
    multicore_fifo_push_blocking(42);
    multicore_fifo_pop_blocking();
    printf("core %u is done\n", get_core_num());
    while (true) sleep_ms(1000);
}
