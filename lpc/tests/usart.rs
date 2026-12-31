//! The Flexcomm interfaces of the LPC55S69 with the USART function, against the
//! user manual, UM11126 rev 2.8, and the data sheet, LPC55S6x rev 2.5.

#![expect(
    clippy::unusual_byte_groupings,
    reason = "the groups are the stop bits, the parity, the data and the start bit"
)]

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{ANACTRL, Bench, PMC, SYSCON};
use crate::dma::{BYTES, DMA0, DSTINC, FROM, HALVES, INTA, SRCINC, TO};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const FCCLKSEL0: u32 = SYSCON + 0x2B0;
const FLEXFRG0CTRL: u32 = SYSCON + 0x320;
const FROHFDIV: u32 = SYSCON + 0x388;
const IOCON_BIT: u32 = 1 << 13;
const FC0_BIT: u32 = 1 << 11;

/// FCCLKSEL (table 79).
const FRO_12M: u32 = 2;
const FRO_HF_DIV: u32 = 3;
const NO_CLOCK: u32 = 7;

const FC0: u32 = 0x4008_6000;
const CFG: u32 = FC0;
const CTL: u32 = FC0 + 0x04;
const STAT: u32 = FC0 + 0x08;
const INTENSET: u32 = FC0 + 0x0C;
const INTENCLR: u32 = FC0 + 0x10;
const BRG: u32 = FC0 + 0x20;
const INTSTAT: u32 = FC0 + 0x24;
const OSR: u32 = FC0 + 0x28;
const FIFOCFG: u32 = FC0 + 0xE00;
const FIFOSTAT: u32 = FC0 + 0xE04;
const FIFOTRIG: u32 = FC0 + 0xE08;
const FIFOINTENSET: u32 = FC0 + 0xE10;
const FIFOINTENCLR: u32 = FC0 + 0xE14;
const FIFOINTSTAT: u32 = FC0 + 0xE18;
const FIFOWR: u32 = FC0 + 0xE20;
const FIFORD: u32 = FC0 + 0xE30;
const FIFORDNOPOP: u32 = FC0 + 0xE40;
const FIFOSIZE: u32 = FC0 + 0xE48;
const PSELID: u32 = FC0 + 0xFF8;
const PID: u32 = FC0 + 0xFFC;

/// CFG (table 632).
const ENABLE: u32 = 1;
const EIGHT: u32 = 1 << 2;
const NINE: u32 = 2 << 2;
const EVEN: u32 = 2 << 4;
const ODD: u32 = 3 << 4;
const TWO_STOPS: u32 = 1 << 6;
const CTSEN: u32 = 1 << 9;
const LOOP: u32 = 1 << 15;
const RXPOL: u32 = 1 << 22;
const TXPOL: u32 = 1 << 23;

/// CTL (table 633).
const TXBRKEN: u32 = 1 << 1;
const ADDRDET: u32 = 1 << 2;
const TXDIS: u32 = 1 << 6;

/// STAT (table 634).
const RXIDLE: u32 = 1 << 1;
const TXIDLE: u32 = 1 << 3;
const CTS: u32 = 1 << 4;
const DELTACTS: u32 = 1 << 5;
const TXDISSTAT: u32 = 1 << 6;
const RXBRK: u32 = 1 << 10;
const DELTARXBRK: u32 = 1 << 11;
const START: u32 = 1 << 12;
const FRAMERR: u32 = 1 << 13;
const PARITYERR: u32 = 1 << 14;
const RXNOISE: u32 = 1 << 15;

const RXD: &str = "PIO0_29";
const TXD: &str = "PIO0_30";
const CTS_PIN: &str = "PIO0_31";
const DIGIMODE: u32 = 1 << 8;

/// The register of a pin of port 0 in IOCON.
const fn iocon(pin: u32) -> u32 {
    0x4000_1000 + 4 * pin
}

/// A BRG of 13 function clocks, of which 16 are a bit.
const BRGVAL: u32 = 12;

/// `count` clocks of 12 MHz.
fn clocks(count: u64) -> Time {
    Time::from_ps(count * 1_000_000_000_000 / 12_000_000)
}

/// `count` tenths of a bit.
fn tenths(count: u64) -> Time {
    clocks(count * 208 / 10)
}

/// A chip whose Flexcomm 0 has its clocks, from the 12 MHz FRO, and pins, and
/// no function.
fn flexcomm() -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, IOCON_BIT);
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    b.write(FCCLKSEL0, FRO_12M);
    for pin in [29, 30, 31] {
        b.write(iocon(pin), DIGIMODE | 1);
    }
    b
}

/// A chip whose USART 0 is on, with both FIFOs and `cfg` in CFG, and the driver
/// of its RXD, which rests high.
fn usart(cfg: u32) -> (Bench, DriverId) {
    let mut b = flexcomm();
    let rxd = b.driver_add(RXD);
    b.drive(rxd, Drive::High);
    b.write(PSELID, 1);
    b.write(FIFOCFG, 3);
    b.write(BRG, BRGVAL);
    b.write(CFG, cfg | ENABLE);
    (b, rxd)
}

/// Wait for TXD to be at `level`, within a hundred bits.
fn txd_await(b: &mut Bench, level: Level) {
    for _ in 0..100 * 208 {
        if b.level(TXD) == level {
            return;
        }
        b.wait(clocks(1)).unwrap();
    }
    panic!("TXD is not {level:?}");
}

/// The next `count` bits on TXD from the start bit on, the first in bit 0. Each
/// is there from its first to its last tenth.
fn bits_get(b: &mut Bench, count: u32) -> u32 {
    txd_await(b, Level::Low);
    let mut bits = 0;
    b.wait(tenths(1)).unwrap();
    for n in 0..count {
        let early = b.level(TXD);
        b.wait(tenths(8)).unwrap();
        assert_eq!(b.level(TXD), early, "bit {n}");
        bits |= u32::from(early == Level::High) << n;
        b.wait(tenths(2)).unwrap();
    }
    bits
}

/// Send the `count` lowest of `bits` to RXD, and leave it high.
fn bits_put(b: &mut Bench, rxd: DriverId, bits: u32, count: u32) {
    for n in 0..count {
        b.drive(rxd, if bits >> n & 1 != 0 { Drive::High } else { Drive::Low });
        b.wait(tenths(10)).unwrap();
    }
    b.drive(rxd, Drive::High);
}

/// Send the byte `data` with a start and a stop bit.
fn byte_put(b: &mut Bench, rxd: DriverId, data: u8) {
    bits_put(b, rxd, u32::from(data) << 1 | 1 << 9, 10);
}

/// Table 599: PERSEL selects the function, which PID then names, and the ID is
/// 0x00102. Tables 598 and 631.
#[test]
fn a_flexcomm_interface_gets_its_function_from_pselid() {
    let mut b = flexcomm();
    assert_eq!((b.read(PSELID), b.read(PID)), (0x0010_20F0, 0));
    b.write(PSELID, 1);
    assert_eq!((b.read(PSELID), b.read(PID)), (0x0010_20F1, 0xE010_2100));
    b.write(PSELID, 1 << 3 | 1);
    assert_eq!(b.read(PSELID), 0x0010_20F9);
    // "Peripheral select is locked and cannot be changed until this Flexcomm
    // Interface or the entire device is reset."
    b.write(PSELID, 0);
    assert_eq!(b.read(PSELID), 0x0010_20F9);
    b.write(PRESETCTRLSET1, FC0_BIT);
    b.write(PRESETCTRLCLR1, FC0_BIT);
    assert_eq!((b.read(PSELID), b.read(PID)), (0x0010_20F0, 0));
    // The high-speed SPI is only an SPI.
    b.write(AHBCLKCTRLSET2, 1 << 28);
    assert_eq!(b.read(0x4009_FFF8), 0x0010_2020);
}

/// Table 599, and the functions without a model.
#[test]
fn a_function_that_an_interface_does_not_have_is_a_fault() {
    let refusal = flexcomm().refusal(CFG, 0);
    assert!(refusal.contains("FLEXCOMM0/I2C0/I2S0/SPI0/USART0"), "{refusal}");
    assert!(refusal.contains("without a function selected"), "{refusal}");
    for (function, why) in [(4, "the I2S"), (5, "the I2S"), (6, "a reserved")] {
        let refusal = flexcomm().refusal(PSELID, function);
        assert!(refusal.contains(why), "{refusal}");
    }
    let mut b = flexcomm();
    b.write(PSELID, 1);
    assert!(b.refusal(PSELID, 0).contains("without a reset"));
    let mut b = flexcomm();
    b.write(AHBCLKCTRLSET2, 1 << 28);
    assert!(b.refusal(0x4009_FFF8, 1).contains("lacks"));
}

/// Table 631.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = flexcomm();
    b.write(PSELID, 1);
    for (register, value) in [
        (CFG, 0),
        (CTL, 0),
        // CTS is high, as nothing drives the net of its pin low.
        (STAT, RXIDLE | TXIDLE | CTS),
        (INTENSET, 0),
        (BRG, 0),
        (INTSTAT, 0),
        (OSR, 0xF),
        (FIFOCFG, 0),
        (FIFOSTAT, 0x30),
        (FIFOTRIG, 0),
        (FIFOINTENSET, 0),
        (FIFOINTENCLR, 0),
        (FIFOINTSTAT, 0),
        (FIFOSIZE, 0x10),
    ] {
        assert_eq!(b.read(register), value, "{register:#x}");
    }
}

/// Table 632, DATALEN, PARITYSEL and STOPLEN, and section 33.5.
#[test]
fn a_character_goes_out_between_a_start_and_the_stop_bits() {
    for (cfg, data, bits, length) in [
        (EIGHT, 0xA5, 0b1_1010_0101_0, 10),
        (0, 0x25, 0b1_010_0101_0, 9),
        (NINE, 0x1A5, 0b1_1_1010_0101_0, 11),
        // "Adds a bit to each character such that the number of 1s in a
        // transmitted character is even", or odd.
        (EIGHT | EVEN, 0xA5, 0b1_0_1010_0101_0, 11),
        (EIGHT | EVEN, 0xA4, 0b1_1_1010_0100_0, 11),
        (EIGHT | ODD, 0xA5, 0b1_1_1010_0101_0, 11),
        (EIGHT | TWO_STOPS, 0xA5, 0b11_1010_0101_0, 11),
    ] {
        let (mut b, _) = usart(cfg);
        assert_eq!(b.level(TXD), Level::High);
        // The one behind it follows without a gap.
        b.write(FIFOWR, data);
        b.write(FIFOWR, data);
        for _ in 0..2 {
            assert_eq!(bits_get(&mut b, length), bits, "CFG of {cfg:#x}, {data:#x}");
        }
        assert_eq!(b.findings(), []);
    }
}

/// Tables 634 and 642.
#[test]
fn the_status_shows_the_transmitter_at_work() {
    let (mut b, _) = usart(EIGHT);
    assert_eq!(b.read(STAT) & TXIDLE, TXIDLE);
    b.write(FIFOWR, 0x55);
    assert_eq!(b.read(STAT) & TXIDLE, 0);
    b.write(FIFOWR, 0x55);
    b.wait(clocks(2)).unwrap();
    // The first is in the shift register.
    assert_eq!(b.read(FIFOSTAT), 1 << 8 | 1 << 5);
    b.wait(tenths(100)).unwrap();
    assert_eq!(b.read(FIFOSTAT), 0x30);
    assert_eq!(b.read(STAT) & TXIDLE, 0);
    b.wait(tenths(98)).unwrap();
    assert_eq!(b.read(STAT) & TXIDLE, 0);
    b.wait(tenths(3)).unwrap();
    assert_eq!(b.read(STAT) & TXIDLE, TXIDLE);
}

/// The length of each bit of a U on TXD, in nanoseconds. All its bits differ.
fn bit_ns(b: &mut Bench) -> u64 {
    let net = b.0.pad(TXD).unwrap();
    b.wait(tenths(10)).unwrap();
    let start = b.0.now();
    b.write(FIFOWR, 0x55);
    b.wait(tenths(200)).unwrap();
    let edges: Vec<_> = b.0.sim.nets().changes_in(net, start..).collect();
    assert_eq!(edges.len(), 10);
    let bits: Vec<_> =
        edges.windows(2).map(|two| (two[1].time - two[0].time).as_ps() / 1000).collect();
    assert!(bits.iter().all(|&bit| bit.abs_diff(bits[0]) <= 1), "{bits:?}");
    bits[0]
}

/// Tables 637 and 639, and section 33.7.8: a bit lasts OSRVAL + 1 periods of
/// the function clock divided by BRGVAL + 1.
#[test]
fn a_bit_lasts_what_brg_and_osr_say() {
    for (brg, osr) in [(0, 15), (12, 15), (3, 4), (7, 12)] {
        let (mut b, _) = usart(EIGHT);
        b.write(BRG, brg);
        b.write(OSR, osr);
        let expected = u64::from((brg + 1) * (osr + 1)) * 1000 / 12;
        let bit = bit_ns(&mut b);
        assert!(bit.abs_diff(expected) <= 1, "{bit} for {expected}");
    }
}

/// Section 4.5.49: "function clock = (clock selected via FCCLKSEL) / (1+ MULT
/// /DIV)", with a denominator of 256. Table 104: FROHFDIV, which is halted
/// after reset.
#[test]
fn the_function_clock_comes_through_its_dividers() {
    let (mut b, _) = usart(EIGHT);
    // 1 + 128 / 256.
    b.write(FLEXFRG0CTRL, 128 << 8 | 0xFF);
    assert_eq!(bit_ns(&mut b), 208_000 * 3 / 2 / 12);
    b.write(FLEXFRG0CTRL, 0xFF);
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
    // 96 MHz by 4.
    b.write(FROHFDIV, 3);
    b.write(FCCLKSEL0, FRO_HF_DIV);
    assert_eq!(bit_ns(&mut b), 208_000 / 24);
    assert!(b.refusal(FLEXFRG0CTRL, 0xFE).contains("other than 0xFF"));
    let mut b = flexcomm();
    assert!(b.refusal(FCCLKSEL0, 5).contains("MCLK"));
}

/// Section 4.5.49: "The FRG maximum allowed output frequency is 100 MHz." Data
/// sheet section 7.26.3.4: "Maximum bit rates of 10 Mbit/s in asynchronous
/// mode".
#[test]
fn a_baud_rate_above_10_mbit_is_a_finding() {
    let (mut b, _) = usart(EIGHT);
    b.write(AHBCLKCTRLSET2, 1 << 27);
    b.write(ANACTRL + 0x10, 0x0080_D01A | 1 << 30);
    b.write(FROHFDIV, 0);
    b.write(FCCLKSEL0, FRO_HF_DIV);
    b.write(BRG, 0);
    b.write(OSR, 9);
    // The edges are not at those of the 12 MHz system clock.
    assert_eq!(bit_ns(&mut b), 104);
    assert_eq!(b.findings(), []);
    b.write(OSR, 8);
    b.write(FIFOWR, 0x55);
    let _ = b.wait(Time::from_us(3));
    assert_eq!(b.findings(), [(FindingKind::SpeedGrade, "a baud rate of a USART above 10 Mbit/s")]);
}

/// Tables 642, 648 and 649.
#[test]
fn received_characters_go_through_the_fifo() {
    let (mut b, rxd) = usart(EIGHT);
    byte_put(&mut b, rxd, 0xA5);
    byte_put(&mut b, rxd, 0x00);
    assert_eq!(b.read(FIFOSTAT), 2 << 16 | 1 << 6 | 0x30);
    assert_eq!(b.read(FIFORDNOPOP), 0xA5);
    assert_eq!((b.read(FIFORD), b.read(FIFORD)), (0xA5, 0));
    assert_eq!(b.read(FIFOSTAT), 0x30);
    assert_eq!(b.read(STAT) & (START | FRAMERR | RXNOISE), START);
    assert!(b.0.read(FIFORD, Size::Word).is_err());
}

/// Table 632, PARITYSEL, and tables 634 and 648. Table 632, STOPLEN: "Only a
/// single stop bit is required for received data."
#[test]
fn a_wrong_parity_or_stop_bit_is_flagged_with_its_character() {
    let (mut b, rxd) = usart(EIGHT | EVEN | TWO_STOPS);
    bits_put(&mut b, rxd, 0b1_0_1010_0101_0, 11);
    assert_eq!(b.read(FIFORD), 0xA5);
    assert_eq!(b.read(STAT) & (FRAMERR | PARITYERR), 0);
    bits_put(&mut b, rxd, 0b1_1_1010_0101_0, 11);
    assert_eq!(b.read(FIFORD), PARITYERR | 0xA5);
    assert_eq!(b.read(STAT) & (FRAMERR | PARITYERR), PARITYERR);
    b.write(STAT, PARITYERR);
    bits_put(&mut b, rxd, 0b0_0_1010_0101_0, 11);
    b.wait(tenths(10)).unwrap();
    assert_eq!(b.read(FIFORD), FRAMERR | 0xA5);
    assert_eq!(b.read(STAT) & (FRAMERR | PARITYERR), FRAMERR);
    // It stays "until cleared by software action in STAT".
    b.write(STAT, FRAMERR);
    assert_eq!(b.read(STAT) & (FRAMERR | PARITYERR), 0);
}

/// Table 634, RXNOISEINT: "Three samples of received data are taken in order to
/// determine the value of each received data bit". With 16 clocks to a bit, a
/// clock is 0.6 tenths, and they are at 4.4, 5 and 5.6 tenths.
#[test]
fn a_sample_that_disagrees_is_outvoted_and_flagged() {
    let (mut b, rxd) = usart(EIGHT);
    // The start bit, and a data bit of 1 with a dip at its middle.
    b.drive(rxd, Drive::Low);
    b.wait(tenths(10)).unwrap();
    b.drive(rxd, Drive::High);
    b.wait(clocks(100)).unwrap();
    b.drive(rxd, Drive::Low);
    b.wait(clocks(8)).unwrap();
    b.drive(rxd, Drive::High);
    b.wait(tenths(90)).unwrap();
    assert_eq!(b.read(FIFORD), RXNOISE | 0xFF);
    assert_eq!(b.read(STAT) & RXNOISE, RXNOISE);
    // And a data bit of 0 with a peak.
    b.drive(rxd, Drive::Low);
    b.wait(clocks(208 + 100)).unwrap();
    b.drive(rxd, Drive::High);
    b.wait(clocks(8)).unwrap();
    b.drive(rxd, Drive::Low);
    b.wait(clocks(100)).unwrap();
    b.drive(rxd, Drive::High);
    b.wait(tenths(90)).unwrap();
    assert_eq!(b.read(FIFORD), RXNOISE | 0xFE);
}

/// Section 33.7.8: the samples are around the middle of the bit, so a rate that
/// is off by 3% is read, and a low of less than half a bit is no start bit.
#[test]
fn the_receiver_samples_around_the_middle_of_a_bit() {
    for bit in [202, 214] {
        let (mut b, rxd) = usart(EIGHT);
        for n in 0..10 {
            let high = (0x5A << 1 | 1 << 9) >> n & 1 != 0;
            b.drive(rxd, if high { Drive::High } else { Drive::Low });
            b.wait(clocks(bit)).unwrap();
        }
        b.wait(tenths(5)).unwrap();
        assert_eq!(b.read(FIFORD), 0x5A);
    }
    let (mut b, rxd) = usart(EIGHT);
    b.drive(rxd, Drive::Low);
    b.wait(tenths(3)).unwrap();
    assert_eq!(b.read(STAT) & RXIDLE, 0);
    b.drive(rxd, Drive::High);
    b.wait(tenths(100)).unwrap();
    assert_eq!(b.read(STAT) & RXIDLE, RXIDLE);
    assert_eq!(b.read(FIFOSTAT), 0x30);
}

/// Table 642: TXERR for "an overflow caused by pushing data into a full FIFO",
/// and RXERR as "a receive FIFO overflow occurs".
#[test]
fn a_full_fifo_loses_characters() {
    let (mut b, rxd) = usart(EIGHT);
    // It holds 16 besides the one on the line.
    b.write(FIFOWR, 0);
    b.wait(clocks(2)).unwrap();
    for _ in 0..16 {
        b.write(FIFOWR, 0);
    }
    assert_eq!(b.read(FIFOSTAT), 16 << 8);
    b.write(FIFOWR, 0);
    assert_eq!(b.read(FIFOSTAT), 16 << 8 | 1);
    b.write(FIFOSTAT, 1);
    // EMPTYTX and EMPTYRX (table 641).
    b.write(FIFOCFG, 1 << 16 | 3);
    assert_eq!((b.read(FIFOCFG), b.read(FIFOSTAT)), (3, 0x30));
    for n in 0..17 {
        byte_put(&mut b, rxd, n);
    }
    assert_eq!(b.read(FIFOSTAT), 16 << 16 | 0xF0 | 1 << 1);
    for n in 0..16 {
        assert_eq!(b.read(FIFORD), n);
    }
    byte_put(&mut b, rxd, 1);
    b.write(FIFOCFG, 1 << 17 | 3);
    b.write(FIFOSTAT, 1 << 1);
    assert_eq!(b.read(FIFOSTAT), 0x30);
}

/// Tables 643, 644, 645 and 646.
#[test]
fn the_fifo_levels_raise_their_interrupts() {
    let (mut b, rxd) = usart(EIGHT);
    // TXLVL of 1 and RXLVL of 1, which is two entries.
    b.write(FIFOTRIG, 1 << 16 | 1 << 8 | 3);
    assert_eq!(b.read(FIFOINTSTAT), 0);
    b.write(FIFOINTENSET, 1 << 2);
    b.write(FIFOINTENSET, 1 << 3);
    assert_eq!((b.read(FIFOINTENSET), b.read(FIFOINTENCLR)), (0xC, 0xC));
    assert_eq!(b.read(FIFOINTSTAT), 1 << 2);
    for _ in 0..3 {
        b.write(FIFOWR, 0);
    }
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.read(FIFOINTSTAT), 0);
    b.wait(tenths(100)).unwrap();
    assert_eq!(b.read(FIFOINTSTAT), 1 << 2);
    b.write(FIFOINTENCLR, 1 << 2);
    assert_eq!(b.read(FIFOINTSTAT), 0);
    byte_put(&mut b, rxd, 1);
    assert_eq!(b.read(FIFOINTSTAT), 0);
    byte_put(&mut b, rxd, 2);
    assert_eq!(b.read(FIFOINTSTAT), 1 << 3);
    b.read(FIFORD);
    assert_eq!(b.read(FIFOINTSTAT), 0);
}

/// Tables 635, 636, 638 and 646: PERINT is an enabled flag of STAT.
#[test]
fn the_status_flags_raise_the_peripheral_interrupt() {
    let (mut b, rxd) = usart(EIGHT);
    b.write(INTENSET, START);
    assert_eq!((b.read(INTSTAT), b.read(FIFOINTSTAT)), (0, 0));
    byte_put(&mut b, rxd, 1);
    assert_eq!((b.read(INTSTAT), b.read(FIFOINTSTAT)), (START, 1 << 4));
    assert_eq!(b.read(FIFOSTAT) & 1 << 3, 1 << 3);
    b.write(STAT, START);
    assert_eq!((b.read(INTSTAT), b.read(FIFOINTSTAT)), (0, 0));
    b.write(INTENSET, TXIDLE);
    assert_eq!((b.read(INTENSET), b.read(INTSTAT)), (START | TXIDLE, TXIDLE));
    b.write(INTENCLR, TXIDLE);
    assert_eq!((b.read(INTENSET), b.read(INTSTAT)), (START, 0));
}

/// Table 633, TXBRKEN: "Continuous break is sent immediately when this bit is
/// set, and remains until this bit is cleared."
#[test]
fn a_break_holds_txd_low() {
    let (mut b, _) = usart(EIGHT);
    b.write(CTL, TXBRKEN);
    b.wait(clocks(1)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    b.wait(tenths(300)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    b.write(CTL, 0);
    b.wait(clocks(1)).unwrap();
    assert_eq!(b.level(TXD), Level::High);
}

/// Table 634, RXBRK, and section 33.7.9: "Received break is signaled when the
/// RX input remains low for 16 bit times."
#[test]
fn a_received_break_is_flagged_after_16_bits() {
    let (mut b, rxd) = usart(EIGHT);
    b.drive(rxd, Drive::Low);
    b.wait(tenths(155)).unwrap();
    // "FRAMERRINT will also be set".
    assert_eq!(b.read(STAT) & (RXBRK | DELTARXBRK | FRAMERR), FRAMERR);
    b.wait(tenths(10)).unwrap();
    assert_eq!(b.read(STAT) & (RXBRK | DELTARXBRK), RXBRK | DELTARXBRK);
    b.write(STAT, DELTARXBRK);
    b.drive(rxd, Drive::High);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.read(STAT) & (RXBRK | DELTARXBRK), DELTARXBRK);
    // It came as one character.
    assert_eq!(b.read(FIFORD), FRAMERR);
    byte_put(&mut b, rxd, 0x42);
    assert_eq!(b.read(FIFORD), 0x42);
}

/// Table 633, TXDIS: the transmitter "is disabled after any character currently
/// being transmitted is complete". Table 634, TXDISSTAT.
#[test]
fn a_disabled_transmitter_ends_its_character() {
    let (mut b, _) = usart(EIGHT);
    b.write(FIFOWR, 0x0F);
    b.write(FIFOWR, 0xF0);
    txd_await(&mut b, Level::Low);
    b.write(CTL, TXDIS);
    assert_eq!(b.read(STAT) & TXDISSTAT, 0);
    assert_eq!(bits_get(&mut b, 10), 0b1_0000_1111_0);
    b.wait(tenths(100)).unwrap();
    assert_eq!((b.level(TXD), b.read(STAT) & TXDISSTAT), (Level::High, TXDISSTAT));
    b.write(CTL, 0);
    assert_eq!(bits_get(&mut b, 10), 0b1_1111_0000_0);
}

/// Tables 632 and 634, and section 33.7.5.1: "the CTS input can allow an
/// external device to throttle the USART transmitter."
#[test]
fn cts_holds_the_transmitter() {
    let (mut b, _) = usart(EIGHT);
    let cts = b.driver_add(CTS_PIN);
    b.drive(cts, Drive::High);
    b.write(CFG, EIGHT | CTSEN | ENABLE);
    b.wait(clocks(2)).unwrap();
    b.write(STAT, DELTACTS);
    b.write(FIFOWR, 0x33);
    b.wait(tenths(100)).unwrap();
    assert_eq!((b.level(TXD), b.read(STAT) & (CTS | DELTACTS)), (Level::High, CTS));
    b.drive(cts, Drive::Low);
    assert_eq!(bits_get(&mut b, 10), 0b1_0011_0011_0);
    assert_eq!(b.read(STAT) & (CTS | DELTACTS), DELTACTS);
}

/// Table 632, RXPOL and TXPOL.
#[test]
fn the_lines_can_be_inverted() {
    let (mut b, rxd) = usart(0);
    b.write(CFG, 0);
    b.drive(rxd, Drive::Low);
    b.write(CFG, EIGHT | RXPOL | TXPOL | ENABLE);
    b.wait(tenths(10)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    b.write(FIFOWR, 0xA5);
    txd_await(&mut b, Level::High);
    b.wait(tenths(15)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    bits_put(&mut b, rxd, !(0x5A << 1 | 1 << 9), 10);
    b.drive(rxd, Drive::Low);
    assert_eq!(b.read(FIFORD), 0x5A);
}

/// Table 632, LOOP: "Serial data from the transmitter (Un_TXD) is connected
/// internally to serial input of the receive (Un_RXD)."
#[test]
fn loopback_receives_what_is_sent() {
    let (mut b, rxd) = usart(EIGHT | LOOP);
    b.drive(rxd, Drive::Low);
    b.write(FIFOWR, 0xC3);
    assert_eq!(bits_get(&mut b, 10), 0b1_1100_0011_0);
    assert_eq!(b.read(FIFORD), 0xC3);
    assert_eq!(b.read(STAT) & (RXBRK | FRAMERR), 0);
}

/// Table 633, ADDRDET: the receiver "ignores incoming data that does not have
/// the most significant bit of the data (typically the 9th bit) = 1".
#[test]
fn address_detection_ignores_data() {
    let (mut b, rxd) = usart(NINE);
    b.write(CTL, ADDRDET);
    bits_put(&mut b, rxd, 0b1_0_0001_0001_0, 11);
    assert_eq!(b.read(FIFOSTAT), 0x30);
    bits_put(&mut b, rxd, 0b1_1_0010_0010_0, 11);
    assert_eq!(b.read(FIFORD), 0x122);
    b.write(CTL, 0);
    bits_put(&mut b, rxd, 0b1_0_0011_0011_0, 11);
    assert_eq!(b.read(FIFORD), 0x33);
}

/// Table 632, ENABLE: "The USART is disabled and the internal state machine and
/// counters are reset."
#[test]
fn disabling_the_usart_drops_the_character_on_the_line() {
    let (mut b, _) = usart(EIGHT);
    b.write(FIFOWR, 0);
    b.wait(tenths(20)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    b.write(CFG, EIGHT);
    b.wait(clocks(1)).unwrap();
    assert_eq!((b.level(TXD), b.read(STAT) & TXIDLE), (Level::High, TXIDLE));
    b.write(CFG, EIGHT | ENABLE);
    b.write(FIFOWR, 0x81);
    assert_eq!(bits_get(&mut b, 10), 0b1_1000_0001_0);
}

/// Table 598 and section 31.7.1: a reset of the interface has no function
/// selected, and its pins are nobody's.
#[test]
fn a_reset_of_the_interface_lets_its_pins_go() {
    let (mut b, _) = usart(EIGHT);
    b.write(FIFOWR, 0);
    b.wait(tenths(20)).unwrap();
    b.write(PRESETCTRLSET1, FC0_BIT);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.level(TXD), Level::Floating);
    b.write(PRESETCTRLCLR1, FC0_BIT);
    b.write(PSELID, 1);
    assert_eq!(b.read(CFG), 0);
    b.write(FIFOCFG, 1);
    b.write(BRG, BRGVAL);
    b.write(CFG, EIGHT | ENABLE);
    b.write(FIFOWR, 0x81);
    assert_eq!(bits_get(&mut b, 10), 0b1_1000_0001_0);
}

/// Table 333: IOCON gives a pin its function, and takes it away. A line is on
/// one pin.
#[test]
fn iocon_connects_the_lines_to_pins() {
    let (mut b, _) = usart(EIGHT);
    assert!(b.refusal(iocon(25), DIGIMODE | 1).contains("on two pins"));
    let (mut b, _) = usart(EIGHT);
    b.write(iocon(30), DIGIMODE);
    b.wait(clocks(1)).unwrap();
    assert_eq!(b.level(TXD), Level::Floating);
    b.write(iocon(25), DIGIMODE | 1);
    b.wait(clocks(1)).unwrap();
    assert_eq!(b.level("PIO0_25"), Level::High);
}

/// Table 634, CTS: "the value of the CTS input pin". A line that loses its pin,
/// also by a reset, is as after reset.
#[test]
fn a_line_without_a_pin_is_as_after_reset() {
    let (mut b, _) = usart(EIGHT);
    let cts = b.driver_add(CTS_PIN);
    b.drive(cts, Drive::Low);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.read(STAT) & CTS, 0);
    b.write(iocon(31), DIGIMODE);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.read(STAT) & CTS, CTS);
    b.write(iocon(31), DIGIMODE | 1);
    b.wait(clocks(2)).unwrap();
    assert_eq!(b.read(STAT) & CTS, 0);
    b.0.reset(Reset::Software).unwrap();
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.level(TXD), Level::Floating);
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    assert_eq!(b.read(FCCLKSEL0), NO_CLOCK);
    b.write(PSELID, 1);
    assert_eq!(b.read(STAT) & CTS, CTS);
}

/// Table 79: "Oscillator 32 kHz clock", of which the crystal takes a while to
/// start. The function clock runs from then on.
#[test]
fn the_function_clock_waits_for_its_source() {
    let mut b = flexcomm();
    b.0.sim.allow(FindingKind::ClockStopped);
    b.crystal_add("XTAL32K", 32_768, Some(Time::from_us(300)));
    b.wait(Time::from_us(1)).unwrap();
    b.write(PMC + 0xC8, 1 << 7);
    b.write(PMC + 0x98, 0x03FF_0009);
    b.write(FCCLKSEL0, 6);
    b.write(PSELID, 1);
    b.write(FIFOCFG, 1);
    b.write(CFG, EIGHT | ENABLE);
    b.write(FIFOWR, 0);
    b.wait(Time::from_us(290)).unwrap();
    assert_eq!(b.level(TXD), Level::High);
    b.wait(Time::from_us(60)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    // The start bit and eight more, at 2048 baud.
    b.wait(Time::from_us(4300)).unwrap();
    assert_eq!(b.level(TXD), Level::Low);
    b.wait(Time::from_us(200)).unwrap();
    assert_eq!(b.level(TXD), Level::High);
}

/// Table 632, ENABLE: "While Enable = 0, all USART interrupts and DMA transfers
/// are disabled." Table 8: the interrupt of Flexcomm 0 is 14.
#[test]
fn a_disabled_usart_requests_no_interrupt() {
    // The program counts the interrupts at 0x20000000, and each clears the
    // enables of the FIFO's interrupts.
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 14, 4, 0
            .rept 48
            .word handler
            .endr
            .thumb_func
        main:
            ldr r0, =0xE000E100
            ldr r1, =0x00004000
            str r1, [r0]
            b .
            .thumb_func
        handler:
            ldr r1, =0x20000000
            ldr r2, [r1]
            add r2, #1
            str r2, [r1]
            ldr r0, =0x40086E14
            mov r1, #0xF
            str r1, [r0]
            ldr r1, [r0]
            bx lr
        "
    ));
    b.wait(Time::from_us(10)).unwrap();
    b.write(AHBCLKCTRLSET1, FC0_BIT);
    b.write(FCCLKSEL0, FRO_12M);
    b.write(PSELID, 1);
    b.write(FIFOCFG, 1);
    b.write(FIFOTRIG, 1);
    b.write(FIFOINTENSET, 1 << 2);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(0x2000_0000), 0);
    b.write(CFG, EIGHT | ENABLE);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(0x2000_0000), b.read(FIFOINTENSET)), (1, 0));
}

/// Table 335, DIGIMODE, and a pin that nothing drives.
#[test]
fn an_unclear_rxd_is_a_finding() {
    let (mut b, rxd) = usart(EIGHT);
    b.wait(clocks(4)).unwrap();
    assert_eq!(b.findings(), []);
    b.drive(rxd, Drive::HighZ);
    let _ = b.wait(clocks(4));
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "USART0")]);
    let (mut b, _) = usart(EIGHT);
    b.wait(clocks(4)).unwrap();
    let found = b.refusal(iocon(29), 1);
    assert_eq!(b.findings(), [(FindingKind::InputDisabled, "USART0")], "{found}");
}

/// FIFOCFG with both FIFOs on (table 641).
const FIFOS: u32 = 3;
const DMATX: u32 = 1 << 12;
const DMARX: u32 = 1 << 13;
/// The channels of the requests of Flexcomm 0 (table 415).
const RX_CHANNEL: u32 = 4;
const TX_CHANNEL: u32 = 5;

/// Table 641: DMATX, "Generate a DMA request for the transmit function if the
/// FIFO is not full", and DMARX, "if the FIFO is not empty".
#[test]
fn the_dma_fills_and_empties_the_fifos() {
    let (mut b, _) = usart(EIGHT | LOOP);
    b.dma_on();
    for n in 0..5 {
        b.write(FROM + 4 * n, 0x0403_0201 + 0x0404_0404 * n);
    }
    b.requests_serve(TX_CHANNEL, [FROM + 19, FIFOWR], BYTES | SRCINC, 20);
    b.requests_serve(RX_CHANNEL, [FIFORD, TO + 19], BYTES | DSTINC, 20);
    b.wait(clocks(100)).unwrap();
    assert_eq!((b.transfers_left(TX_CHANNEL), b.transfers_left(RX_CHANNEL)), (20, 20));
    b.write(FIFOCFG, FIFOS | DMATX | DMARX);
    assert_eq!(b.read(FIFOCFG), FIFOS | DMATX | DMARX);
    // One goes on to the transmitter, and 16 fill the FIFO.
    b.wait(clocks(100)).unwrap();
    assert_eq!((b.transfers_left(TX_CHANNEL), b.transfers_left(RX_CHANNEL)), (3, 20));
    b.wait(tenths(150)).unwrap();
    assert_eq!((b.transfers_left(TX_CHANNEL), b.transfers_left(RX_CHANNEL)), (2, 19));
    b.wait(tenths(2000)).unwrap();
    assert_eq!(b.read(DMA0 + INTA), 1 << TX_CHANNEL | 1 << RX_CHANNEL);
    for n in 0..5 {
        assert_eq!(b.read(TO + 4 * n), 0x0403_0201 + 0x0404_0404 * n);
    }
}

/// Table 632: "While Enable = 0, all USART interrupts and DMA transfers are
/// disabled."
#[test]
fn a_disabled_usart_requests_nothing_of_the_dma() {
    let (mut b, _) = usart(EIGHT);
    b.dma_on();
    b.write(CFG, EIGHT);
    b.write(FIFOCFG, FIFOS | DMATX);
    b.requests_serve(TX_CHANNEL, [FROM, FIFOWR], BYTES, 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.transfers_left(TX_CHANNEL), 1);
    b.write(CFG, EIGHT | ENABLE);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.transfers_left(TX_CHANNEL), 0);
}

/// Table 598: a reset of the interface takes its requests back.
#[test]
fn a_reset_takes_the_requests_to_the_dma_back() {
    let (mut b, _) = usart(EIGHT);
    b.dma_on();
    b.write(FIFOCFG, FIFOS | DMATX);
    b.write(PRESETCTRLSET1, FC0_BIT);
    b.write(PRESETCTRLCLR1, FC0_BIT);
    b.requests_serve(TX_CHANNEL, [FROM, FIFOWR], BYTES, 1);
    b.wait(clocks(100)).unwrap();
    assert_eq!(b.transfers_left(TX_CHANNEL), 1);
}

/// Section 33.7.1: "Byte and halfword writes are not supported", but NXP's
/// driver of the DMA, `fsl_usart_dma.c`, writes FIFOWR in bytes. They are for
/// the DMA alone here.
#[test]
fn only_the_dma_writes_less_than_a_word() {
    let (mut b, _) = usart(NINE | LOOP);
    b.dma_on();
    b.write(FROM, 0x01FE_0155);
    b.write(FIFOCFG, FIFOS | DMATX | DMARX);
    b.requests_serve(TX_CHANNEL, [FROM + 2, FIFOWR], HALVES | SRCINC, 2);
    b.requests_serve(RX_CHANNEL, [FIFORD, TO + 2], HALVES | DSTINC, 2);
    b.wait(tenths(300)).unwrap();
    assert_eq!(b.read(TO), 0x01FE_0155);
    // Without DMARX nothing takes the character away.
    b.write(FIFOCFG, FIFOS);
    b.requests_serve(RX_CHANNEL, [FIFORD, TO], HALVES, 1);
    b.write(FIFOWR, 0x81);
    b.wait(tenths(150)).unwrap();
    assert_eq!(b.transfers_left(RX_CHANNEL), 1);
    assert_eq!(b.0.read(FIFORD, Size::Byte).unwrap(), 0x81);
    for register in [CFG, FIFORDNOPOP] {
        let refusal = b.0.read(register, Size::Byte).unwrap_err().to_string();
        assert!(refusal.contains("less than a word"), "{refusal}");
    }
    for register in [CFG, FIFOWR] {
        let refusal = b.0.write(register, Size::Byte, 0).unwrap_err().to_string();
        assert!(refusal.contains("less than a word"), "{refusal}");
    }
}

/// Table 79: no clock is selected after reset.
#[test]
fn a_usart_without_a_function_clock_is_a_finding() {
    let (mut b, _) = usart(EIGHT);
    b.write(FIFOWR, 0);
    b.wait(tenths(20)).unwrap();
    let found = b.refusal(FCCLKSEL0, NO_CLOCK);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "USART0")], "{found}");
    let mut b = flexcomm();
    b.write(FCCLKSEL0, NO_CLOCK);
    b.write(PSELID, 1);
    let found = b.refusal(CFG, EIGHT | ENABLE);
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "USART0")], "{found}");
}

/// What the manual has a program avoid, and the modes without a model.
#[test]
fn what_the_usart_cannot_do_is_a_fault() {
    for (register, value, why) in [
        (CFG, 1 << 7, "MODE32K"),
        (CFG, 1 << 8, "LINMODE"),
        (CFG, 1 << 11, "SYNCEN"),
        (CFG, 1 << 19, "AUTOADDR"),
        (CFG, 1 << 20, "OESEL"),
        (CFG, 3 << 2, "a reserved DATALEN"),
        (CFG, 1 << 4, "a reserved DATALEN or PARITYSEL"),
        (CFG, LOOP | CTSEN, "loopback"),
        (CFG, 1 << 24, "a reserved bit"),
        (CTL, 1 << 16, "AUTOBAUD"),
        (CTL, 1 << 8, "CLRCCONRX"),
        (OSR, 3, "below 5"),
        (FIFOCFG, 1 << 14 | 3, "WAKETX"),
        (FIFOCFG, 1 << 15 | 3, "WAKERX"),
        (INTSTAT, 0, "only read"),
    ] {
        let refusal = usart(EIGHT).0.refusal(register, value);
        assert!(refusal.contains(why), "{refusal}");
    }
    let (mut b, _) = usart(EIGHT);
    b.write(FIFOWR, 0);
    b.wait(tenths(20)).unwrap();
    assert!(b.refusal(BRG, 0).contains("another baud rate"));
    let mut b = flexcomm();
    b.write(PSELID, 1);
    assert!(b.refusal(FIFOWR, 0).contains("ENABLETX"));
}
