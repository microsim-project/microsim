// Launches core 1 with the Pico SDK, sends it words that it sends back squared,
// and prints them on UART0. Then it resets core 1, and does so once more with
// other code there, which prints itself.
#include <stdint.h>
#include <stdio.h>
#include "pico/multicore.h"
#include "pico/stdlib.h"

static void square(void) {
    while (true) {
        uint32_t word = multicore_fifo_pop_blocking();
        multicore_fifo_push_blocking(word * word);
    }
}

static void print(void) {
    uint32_t word = multicore_fifo_pop_blocking();
    printf("core %u has %lu\n", get_core_num(), (unsigned long)word);
    multicore_fifo_push_blocking(word + 1);
}

int main(void) {
    stdio_init_all();
    multicore_launch_core1(square);
    for (uint32_t word = 1000; word < 1003; word++) {
        multicore_fifo_push_blocking(word);
        printf("%lu\n", (unsigned long)multicore_fifo_pop_blocking());
    }
    multicore_reset_core1();
    multicore_launch_core1(print);
    multicore_fifo_push_blocking(42);
    printf("core %u has %lu\n", get_core_num(), (unsigned long)multicore_fifo_pop_blocking());
    while (true) sleep_ms(1000);
}
