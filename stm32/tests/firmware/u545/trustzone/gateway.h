// What the Secure program does for the Non-secure one.
#include <stdint.h>

// Takes a byte that has come in, and returns what to answer.
typedef uint32_t received(uint32_t byte);

// Send `length` bytes at `text` on USART1. Returns 0, or -1 if they are not all
// the caller's to read.
int secure_print(const char *text, uint32_t length);

// Have `callback` called for each byte that USART1 receives. Returns 0, or -1
// if it is not the caller's.
int secure_on_received(received *callback);

// The mean of what this was called with so far.
float secure_mean(float sample);
