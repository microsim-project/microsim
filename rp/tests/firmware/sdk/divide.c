// Divides at run time and prints the results on UART0, which the Pico SDK sets
// up for 115200 baud on GPIO0. The SDK has / and % use the RP2040's hardware
// divider.
#include <stdint.h>
#include <stdio.h>
#include "pico/stdlib.h"

// Volatile, so that the compiler does not work the results out.
static volatile int32_t dividend = -1000000007, divisor = 12345;
static volatile uint32_t udividend = 4000000007u, udivisor = 12345;
static volatile uint64_t dividend64 = 1000000000000000003u, divisor64 = 1000003;

int main(void) {
    stdio_init_all();
    printf("%ld %ld\n", (long)(dividend / divisor), (long)(dividend % divisor));
    printf("%lu %lu\n", (unsigned long)(udividend / udivisor), (unsigned long)(udividend % udivisor));
    printf("%llu %llu\n", dividend64 / divisor64, dividend64 % divisor64);
    while (true) sleep_ms(1000);
}
