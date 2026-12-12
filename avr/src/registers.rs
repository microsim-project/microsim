//! The names of the ATmega328P's I/O registers, for faults that say which
//! register firmware touched.
//!
//! From DS40002061B section 36, "Register Summary", by data-space address.

/// The registers at data-space addresses 0x20 to 0xFF. Reserved addresses
/// are empty.
const NAMES: [&str; 0xE0] = [
    "", "", "", "PINB", "DDRB", "PORTB", "PINC", "DDRC", "PORTC", "PIND", "DDRD", "PORTD", "", "",
    "", "", "", "", "", "", "", "TIFR0", "TIFR1", "TIFR2", "", "", "", "PCIFR", "EIFR", "EIMSK",
    "GPIOR0", "EECR", "EEDR", "EEARL", "EEARH", "GTCCR", "TCCR0A", "TCCR0B", "TCNT0", "OCR0A",
    "OCR0B", "", "GPIOR1", "GPIOR2", "SPCR", "SPSR", "SPDR", "", "ACSR", "", "", "SMCR", "MCUSR",
    "MCUCR", "", "SPMCSR", "", "", "", "", "", "SPL", "SPH", "SREG", "WDTCSR", "CLKPR", "", "",
    "PRR", "", "OSCCAL", "", "PCICR", "EICRA", "", "PCMSK0", "PCMSK1", "PCMSK2", "TIMSK0",
    "TIMSK1", "TIMSK2", "", "", "", "", "", "", "", "ADCL", "ADCH", "ADCSRA", "ADCSRB", "ADMUX",
    "", "DIDR0", "DIDR1", "TCCR1A", "TCCR1B", "TCCR1C", "", "TCNT1L", "TCNT1H", "ICR1L", "ICR1H",
    "OCR1AL", "OCR1AH", "OCR1BL", "OCR1BH", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
    "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
    "TCCR2A", "TCCR2B", "TCNT2", "OCR2A", "OCR2B", "", "ASSR", "", "TWBR", "TWSR", "TWAR", "TWDR",
    "TWCR", "TWAMR", "", "", "UCSR0A", "UCSR0B", "UCSR0C", "", "UBRR0L", "UBRR0H", "UDR0", "", "",
    "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
    "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "",
    "", "", "", "", "", "", "",
];

/// The name of the I/O register at a data-space address, or `None` if the
/// address is reserved or not an I/O register.
pub fn name(addr: u16) -> Option<&'static str> {
    let index = usize::from(addr.checked_sub(0x20)?);
    NAMES.get(index).copied().filter(|name| !name.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_follow_the_register_summary() {
        assert_eq!(name(0x23), Some("PINB"));
        assert_eq!(name(0x3E), Some("GPIOR0"));
        assert_eq!(name(0x5F), Some("SREG"));
        assert_eq!(name(0x7A), Some("ADCSRA"));
        assert_eq!(name(0xC6), Some("UDR0"));
        assert_eq!(name(0x20), None, "reserved");
        assert_eq!(name(0xFF), None, "reserved");
        assert_eq!(name(0x1F), None, "a CPU register, not I/O");
        assert_eq!(name(0x100), None, "SRAM");
    }
}
