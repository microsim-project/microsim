// Prints a line on UART0 with printf, waits, and prints how many characters came
// in with each that does.
#include <stdio.h>

#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    printf("Hello, RP2350!\n");
    sleep_ms(1);
    for (int count = 1;; count++) {
        int c = getchar();
        printf("%d: %c\n", count, c);
    }
}
