// Prints the bits of double-precision results on UART0, which pico_double has
// the RP2350's double-precision coprocessor work out on the Cortex-M33.
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

// Volatile, so that the compiler does not work out the results.
static volatile double x = 1234.5678, y = -0.00987654321;

static void print(const char *name, double value) {
    uint64_t bits;
    memcpy(&bits, &value, sizeof bits);
    printf("%s %016" PRIx64 "\n", name, bits);
}

int main(void) {
    stdio_init_all();
    print("add", x + y);
    print("subtract", x - y);
    print("multiply", x * y);
    print("divide", x / y);
    print("root", sqrt(x));
    print("integer", (double)(int32_t)(x * 1000));
    print("float", (double)(float)x);
    printf("less %d\n", x < y);
    printf("done %.3f\n", x);
    while (true) tight_loop_contents();
}
