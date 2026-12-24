// The button of the test bench, which pulls PB5 low.
#ifndef BOARD_BUTTONS_H
#define BOARD_BUTTONS_H

#include <avr/io.h>

#define BUTTONS_BUTTON1 (1 << 5)

static inline void Buttons_Init(void)
{
	DDRB &= ~BUTTONS_BUTTON1;
	PORTB |= BUTTONS_BUTTON1;
}

static inline uint8_t Buttons_GetStatus(void)
{
	return ~PINB & BUTTONS_BUTTON1;
}

#endif
