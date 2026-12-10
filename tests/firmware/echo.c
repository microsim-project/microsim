// Replies to every byte received on the USART with the same byte, letters
// turned to upper case. Reception is interrupt driven and the CPU sleeps in
// between.
//
// 38400 Bd from 16 MHz: UBRR0 = 25 gives 16 MHz / (16 * 26) = 38461.5 Bd,
// which is 0.16 % fast.
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

ISR(USART_RX_vect) {
    uint8_t byte = UDR0;
    if (byte >= 'a' && byte <= 'z') {
        byte -= 'a' - 'A';
    }
    while (!(UCSR0A & (1 << UDRE0))) {
    }
    UDR0 = byte;
}

int main(void) {
    UBRR0 = 25;
    UCSR0B = (1 << RXCIE0) | (1 << RXEN0) | (1 << TXEN0);
    set_sleep_mode(SLEEP_MODE_IDLE);
    sei();
    for (;;) {
        sleep_mode();
    }
}
