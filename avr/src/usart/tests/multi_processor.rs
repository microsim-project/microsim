//! Multi-processor communication mode, DS40002061B section 20.9.

use super::frames::{Bench, bits};
use super::*;
use crate::usart::{MPCM, RXB8, UCSR0A, UCSZ02, UDR0};

/// Section 20.9.1: a slave with MPCMn set receives the address frames, whose
/// ninth bit is one, and ignores the data frames. It clears MPCMn once it is
/// addressed and receives all frames from then on.
#[test]
fn a_slave_receives_data_frames_only_once_it_has_been_addressed() {
    const FRAME: u64 = 12 * BIT_CYCLES;
    let nine = (9, 0, 1);
    let mut bench = Bench::new(nine);
    bench.write(UCSR0A, MPCM);
    assert_eq!(bench.read(UCSR0A), UDRE | MPCM);
    let frame = |n: u64| 42 + n * FRAME;
    for (n, value) in [(0, 0x011), (1, 0x122), (2, 0x033), (3, 0x044), (4, 0x155)] {
        bench.send(frame(n), &bits(nine, value));
    }
    bench.run_to(frame(1));
    assert_eq!(bench.read(UCSR0A), UDRE | MPCM);
    bench.run_to(frame(2));
    assert_eq!(bench.read(UCSR0A), RXC | UDRE | MPCM);
    assert_eq!(bench.read(UCSR0B), TXEN | RXEN | UCSZ02 | RXB8);
    assert_eq!(bench.read(UDR0), 0x22);
    bench.write(UCSR0A, 0);
    bench.run_to(frame(3));
    assert_eq!(bench.read(UDR0), 0x33);
    bench.write(UCSR0A, MPCM);
    bench.run_to(frame(5));
    assert_eq!(bench.read(UDR0), 0x55);
    assert_eq!(bench.read(UCSR0A), UDRE | MPCM);
}

/// Section 20.9: with 5 to 8 data bits "the first stop bit indicates if the
/// frame contains data or address information", and is one for an address. The
/// sender has two stop bits then.
#[test]
fn the_first_stop_bit_tells_addresses_with_fewer_than_nine_data_bits() {
    for data in 5..=8 {
        let format = (data, 0, 2);
        let mut bench = Bench::new(format);
        bench.write(UCSR0A, MPCM);
        let mut frames = bits(format, 0x0A);
        // The stop bit after the start bit and the data bits.
        frames[1 + usize::from(data)] = false;
        frames.extend(bits(format, 0x15));
        bench.send(42, &frames);
        bench.run_to(42 + 24 * BIT_CYCLES);
        assert_eq!(bench.read(UCSR0A), RXC | UDRE | MPCM, "{data} data bits");
        assert_eq!(bench.read(UDR0), 0x15, "{data} data bits");
        assert_eq!(bench.read(UCSR0A), UDRE | MPCM, "{data} data bits");
    }
}

/// Section 20.9: "The Transmitter is unaffected by the MPCMn setting".
#[test]
fn the_transmitter_sends_data_frames_in_multi_processor_mode() {
    let mut bench = Bench::new((8, 0, 1));
    bench.write(UCSR0A, MPCM);
    bench.write(UDR0, 0x35);
    bench.run_to(42 + 10 * BIT_CYCLES + 1);
    let txd = bench.mcu.pad("PD1").unwrap();
    assert_eq!(decode(&bench.mcu, txd, BIT), [(cycle(42), 0x35)]);
}
