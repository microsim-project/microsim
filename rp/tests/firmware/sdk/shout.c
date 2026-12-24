// A serial port over USB, with the Pico SDK's stdio_usb and so with TinyUSB. It
// sends back what it receives, in upper case.
#include <ctype.h>
#include <stdio.h>
#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    while (true) putchar_raw(toupper(getchar()));
}
