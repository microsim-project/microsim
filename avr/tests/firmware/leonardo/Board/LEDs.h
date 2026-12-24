// The LEDs of the test bench, which PF4 to PF7 drive high.
#ifndef BOARD_LEDS_H
#define BOARD_LEDS_H

#include <avr/io.h>

#define LEDS_LED1 (1 << 4)
#define LEDS_LED2 (1 << 5)
#define LEDS_LED3 (1 << 6)
#define LEDS_LED4 (1 << 7)
#define LEDS_ALL_LEDS 0xF0
#define LEDS_NO_LEDS 0

static inline void LEDs_Init(void)
{
	DDRF |= LEDS_ALL_LEDS;
}

static inline void LEDs_SetAllLEDs(const uint8_t mask)
{
	PORTF = (PORTF & ~LEDS_ALL_LEDS) | mask;
}

#endif
