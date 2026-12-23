//! Tests of what a USART does without its clock, once RCC_APBENR1 has stopped
//! it, on USART2 of the STM32C031. RM0490 rev 6 section 5.3.1: "The HCLK and
//! PCLK to individual peripherals and memories can be stopped (clock gating) at
//! any time to reduce the power consumption".
//!
//! The bench is that of `tests.rs`: 16 cycles per bit.

use microsim_core::sim::net::Level;
use microsim_core::{Fault, FindingKind};

use super::tests::{Bench, bench, frame, refused};
use super::*;

const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBRSTR1: u32 = 0x4002_102C;
const RCC_APBENR1: u32 = 0x4002_103C;
const USART2_BIT: u32 = 1 << 17;

/// Stop or start USART2's clock after the edge of `cycle`.
fn clock(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    b.at(cycle).mcu.write(RCC_APBENR1, Size::Word, if on { USART2_BIT } else { 0 })
}

/// The findings so far, with who they are about.
fn findings(b: &Bench) -> Vec<(FindingKind, &'static str)> {
    b.mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
}

/// TX holds its level without the clock, and the frame goes on where it was.
#[test]
fn a_frame_stands_still_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, TE);
    b.at(300).set(reg::TDR, u32::from(b'A'));
    clock(&mut b, false, 330).unwrap();
    clock(&mut b, true, 1000).unwrap();
    let late = |cycle| if cycle > 330 { cycle + 670 } else { cycle };
    b.at(late(460) - 1);
    assert_eq!(b.isr() & TC, 0);
    b.at(late(460));
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, b'A', 16).into_iter().map(|(cycle, level)| (late(cycle), level)));
    assert_eq!(b.tx_history(), expected);
    assert_eq!(findings(&b), [(FindingKind::ClockStopped, "a USART")]);
}

/// The receiver takes no samples without the clock, so that it misses the bits
/// that come meanwhile.
///
/// The frame's samples of bit n are at 1008 + 16n to 1010 + 16n. The clock
/// misses 32 cycles after those of the second data bit, so that the two after
/// it are lost, and the stop bit and the idle line come in as the last two.
#[test]
fn a_receiver_misses_the_bits_that_come_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, RE);
    b.send(1000, 0b0011_0110, true, 16);
    clock(&mut b, false, 1045).unwrap();
    clock(&mut b, true, 1077).unwrap();
    b.at(1185);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1186);
    assert_eq!(b.isr() & (RXNE | FE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0b1100_1110);
}

/// A receiver that listens misses a frame that comes and goes without the
/// clock. That is a finding as the clock stops.
#[test]
fn a_receiver_misses_a_frame_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, RE);
    clock(&mut b, false, 900).unwrap();
    assert_eq!(findings(&b), [(FindingKind::ClockStopped, "a USART")]);
    b.send(1000, 0x5A, true, 16);
    clock(&mut b, true, 1300).unwrap();
    b.send(1400, 0xA3, true, 16);
    b.at(1500);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1600);
    assert_eq!(b.isr() & (RXNE | ORE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xA3);
}

/// RX that fell without the clock and is still low as it is back is the start
/// bit of a frame, whose first sample is the clock's first edge.
#[test]
fn a_receiver_finds_a_start_bit_as_its_clock_is_back() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, RE);
    clock(&mut b, false, 900).unwrap();
    b.send(1000, 0xA3, true, 16);
    clock(&mut b, true, 1005).unwrap();
    b.at(1006 + 9 * 16 + 8);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1006 + 9 * 16 + 9);
    assert_eq!(b.isr() & (RXNE | FE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xA3);
}

/// RX that the clock's edges see low before and after the stop did not fall for
/// the receiver, though it was high in between.
#[test]
fn a_receiver_misses_a_high_level_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, RE);
    // A frame with a framing error, after which RX is low until 1160.
    b.send(1000, 0, false, 16);
    clock(&mut b, false, 1156).unwrap();
    b.glitch(1170, 200, true);
    clock(&mut b, true, 1200).unwrap();
    b.at(1250);
    assert_eq!(b.isr() & (FE | BUSY), FE);
}

/// A USART with only its transmitter on that has nothing to send may lose its
/// clock, and sends once it is back.
#[test]
fn an_idle_transmitter_may_lose_its_clock() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::TDR, 1);
    clock(&mut b, false, 460).unwrap();
    clock(&mut b, true, 1000).unwrap();
    b.at(1100).set(reg::TDR, u32::from(b'B'));
    b.at(1100 + 160);
    assert_eq!(b.isr() & TC, TC);
    assert!(b.tx_history().ends_with(&frame(1100, b'B', 16)));
    assert_eq!(findings(&b), []);
}

/// The gate is after the APB prescaler (RM0490 rev 6 figure 9), whose phase a
/// USART at work would have to keep.
#[test]
fn a_usart_at_work_on_a_divided_clock_keeps_it() {
    let refusal = refused("RCC", USART_ON_DIVIDED_PCLK);
    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.enable(100, TE);
    assert_eq!(clock(&mut b, false, 110), refusal, "it sends the idle frame");
    assert_eq!(clock(&mut b, false, 500), Ok(()));
    clock(&mut b, true, 510).unwrap();
    b.set(reg::CR1, UE | RE);
    assert_eq!(clock(&mut b, false, 520), refusal);
}

/// A reset of the USART alone lets go of the clock tree, whether the USART was
/// at work or not.
#[test]
fn a_reset_usart_lets_go_of_its_clocks() {
    for cr1 in [TE, RE] {
        let mut b = bench();
        b.enable(100, cr1).at(500);
        for value in [USART2_BIT, 0] {
            b.mcu.write(RCC_APBRSTR1, Size::Word, value).unwrap();
        }
        assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12), Ok(()));
        assert_eq!(clock(&mut b, false, 510), Ok(()));
        assert_eq!(findings(&b), []);
    }
}
