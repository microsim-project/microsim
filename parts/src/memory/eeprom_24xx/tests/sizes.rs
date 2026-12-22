//! Tests of what differs between the sizes: the memory, the page and the
//! address bits that are ignored.
//!
//! Each test cites the data sheet of its size: DS20001713P for the
//! 24XX32A, DS20001189V for the 24XX64, DS20001191V for the 24XX128 and
//! DS20001754R for the 24XX512.

use microsim_core::sim::{Sim, Time};
use microsim_proto::i2c;

use super::{Bench, bench_of, finish, image_byte, read, write};
use crate::memory::eeprom_24xx::{Size, Timing};

/// What a sequential read from `last`, the memory's last address, sends
/// for two bytes.
fn read_over_the_end(size: Size, last: u16) -> Vec<u8> {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench_of(&mut sim, size, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, last, 2));
    finish(&mut sim, &task)
}

/// What a random read of one byte from `address` sends.
fn read_byte(size: Size, address: u16) -> u8 {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, .. } = bench_of(&mut sim, size, rails);
    let task = sim.build(bench).spawn(move |_| read(controller, address, 1));
    finish(&mut sim, &task)[0]
}

/// Check that a write of four bytes from the second last address of a page
/// wraps to the start of that page, for a chip whose pages are `page`
/// bytes.
fn check_page_write_wraps(size: Size, page: usize) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let Bench { bench, controller, eeprom, .. } = bench_of(&mut sim, size, rails);
    let start = 3 * page;
    let address = u16::try_from(start + page - 2).unwrap();
    sim.build(bench).spawn(move |_| async move {
        write(controller, address, &[1, 2, 3, 4]).await;
    });
    sim.run_until(Time::from_ms(10)).unwrap();
    let memory = eeprom.memory(&mut sim);
    assert_eq!(memory[start + page - 2..start + page], [1, 2], "{size:?}");
    assert_eq!(memory[start..start + 2], [3, 4], "{size:?}");
    assert_eq!(memory[start + 2], image_byte(start + 2), "{size:?}");
    assert_eq!(memory[start + page], image_byte(start + page), "{size:?}");
}

/// A sequential read of a 24XX32A rolls over from FFF to 000.
///
/// DS20001713P section 8.3: "The internal Address Pointer will automatically
/// roll over from address FFF to address 000".
#[test]
fn a_24xx32a_reads_on_from_fff_to_000() {
    assert_eq!(read_over_the_end(Size::Kbit32, 0x0FFF), [image_byte(0xFFF), image_byte(0)]);
    assert_eq!(Size::Kbit32.bytes(), 4 * 1024);
}

/// A sequential read of a 24XX64 rolls over from 1FFF to 0000.
///
/// DS20001189V section 8.3: the Address Pointer will "automatically roll over
/// from address 1FFF to address 0000".
#[test]
fn a_24xx64_reads_on_from_1fff_to_0000() {
    assert_eq!(read_over_the_end(Size::Kbit64, 0x1FFF), [image_byte(0x1FFF), image_byte(0)]);
    assert_eq!(Size::Kbit64.bytes(), 8 * 1024);
}

/// A sequential read of a 24XX128 rolls over from 3FFF to 0000.
///
/// DS20001191V section 8.3: the Address Pointer "will automatically roll over
/// from address 3FFF to address 0000".
#[test]
fn a_24xx128_reads_on_from_3fff_to_0000() {
    assert_eq!(read_over_the_end(Size::Kbit128, 0x3FFF), [image_byte(0x3FFF), image_byte(0)]);
    assert_eq!(Size::Kbit128.bytes(), 16 * 1024);
}

/// A sequential read of a 24XX512 rolls over from FFFF to 0000.
///
/// DS20001754R section 8.3: the Address Pointer "will automatically roll over
/// from address FFFF to address 0000".
#[test]
fn a_24xx512_reads_on_from_ffff_to_0000() {
    assert_eq!(read_over_the_end(Size::Kbit512, 0xFFFF), [image_byte(0xFFFF), image_byte(0)]);
    assert_eq!(Size::Kbit512.bytes(), 64 * 1024);
}

/// A 24XX32A ignores the top four bits of the address.
///
/// DS20001713P section 5.0: "Because only A11 to A0 are used, the upper four
/// address bits are “don’t care” bits."
#[test]
fn a_24xx32a_ignores_the_top_four_address_bits() {
    assert_eq!(read_byte(Size::Kbit32, 0xF123), image_byte(0x123));
}

/// A 24XX64 ignores the top three bits of the address.
///
/// DS20001189V section 5.0: "Because only A12...A0 are used, the upper three
/// address bits are “don’t care” bits."
#[test]
fn a_24xx64_ignores_the_top_three_address_bits() {
    assert_eq!(read_byte(Size::Kbit64, 0xE123), image_byte(0x123));
}

/// A 24XX128 ignores the top two bits of the address.
///
/// DS20001191V section 5.0: "Because only A13…A0 are used, the upper two
/// address bits are “don’t care” bits."
#[test]
fn a_24xx128_ignores_the_top_two_address_bits() {
    assert_eq!(read_byte(Size::Kbit128, 0xC123), image_byte(0x123));
}

/// A 24XX512 uses all sixteen bits of the address.
///
/// DS20001754R section 5.0: "Because all A15...A0 are used, there are no upper
/// address bits that are “don’t care”".
#[test]
fn a_24xx512_uses_all_sixteen_address_bits() {
    assert_eq!(read_byte(Size::Kbit512, 0xC123), image_byte(0xC123));
}

/// A page write to a 24XX32A wraps within its page of 32 bytes.
///
/// DS20001713P section 6.2: "the five lower Address Pointer bits, which form
/// the byte counter, are internally incremented", and a page write across a
/// page boundary wraps "to the beginning of the current page".
#[test]
fn a_24xx32a_page_write_wraps_within_32_bytes() {
    check_page_write_wraps(Size::Kbit32, 32);
}

/// A page write to a 24XX64 wraps within its page of 32 bytes.
///
/// DS20001189V section 6.2: "the five lower Address Pointer bits, which form
/// the byte counter, are internally incremented", and a page write across a
/// page boundary wraps "to the beginning of the current page".
#[test]
fn a_24xx64_page_write_wraps_within_32_bytes() {
    check_page_write_wraps(Size::Kbit64, 32);
}

/// A page write to a 24XX128 wraps within its page of 64 bytes.
///
/// DS20001191V section 6.2: "the six lower Address Pointer bits, which form the
/// byte counter, are internally incremented", and a page write across a page
/// boundary wraps "to the beginning of the current page".
#[test]
fn a_24xx128_page_write_wraps_within_64_bytes() {
    check_page_write_wraps(Size::Kbit128, 64);
}

/// A page write to a 24XX512 wraps within its page of 128 bytes.
///
/// DS20001754R section 6.2: "the seven lower Address Pointer bits, which form
/// the byte counter, are internally incremented", and a page write across a
/// page boundary wraps "to the beginning of the current page".
#[test]
fn a_24xx512_page_write_wraps_within_128_bytes() {
    check_page_write_wraps(Size::Kbit512, 128);
}

/// The timing at VCC = 2.5 V to 5.5 V is the same for every size.
///
/// Table 1-2 of DS20001713P, DS20001189V, DS20001191V, DS20001754R and
/// DS20001941M: FCLK 400 kHz, THIGH 600 ns, TLOW 1300 ns, THD:STA, TSU:STA
/// and TSU:STO 600 ns, TSU:DAT 100 ns, TSU:WP 600 ns, TAA 900 ns, TBUF
/// 1300 ns and TWC 5 ms.
#[test]
fn every_size_has_the_same_timing_at_2_5_v_and_above() {
    let ns = Time::from_ns;
    let expected = Timing {
        bus: i2c::Timing {
            output_valid: ns(900),
            requirements: i2c::Requirements {
                clock_period: ns(2500),
                clock_high: ns(600),
                clock_low: ns(1300),
                start_hold: ns(600),
                start_setup: ns(600),
                data_setup: ns(100),
                stop_setup: ns(600),
                bus_free: ns(1300),
            },
        },
        wp_setup: Some(ns(600)),
        write_cycle: Time::from_ms(5),
    };
    assert_eq!(Timing::VCC_2V5, expected);
}
