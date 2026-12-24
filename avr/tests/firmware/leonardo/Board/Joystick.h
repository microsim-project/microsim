// The joystick of the test bench: its five switches pull PB0 to PB4 low.
#ifndef BOARD_JOYSTICK_H
#define BOARD_JOYSTICK_H

#include <avr/io.h>

#define JOY_LEFT (1 << 0)
#define JOY_UP (1 << 1)
#define JOY_RIGHT (1 << 2)
#define JOY_DOWN (1 << 3)
#define JOY_PRESS (1 << 4)
#define JOY_MASK 0x1F

static inline void Joystick_Init(void)
{
	DDRB &= ~JOY_MASK;
	PORTB |= JOY_MASK;
}

static inline uint8_t Joystick_GetStatus(void)
{
	return ~PINB & JOY_MASK;
}

#endif
