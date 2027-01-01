//! Tests of SDMMC2 on a whole STM32U585: that it has what it needs of its own.

use super::*;
use crate::dlyb::LNGF;
use crate::octospi::tests::line_measure;
use crate::rcc::u5::tests::of;
use crate::stm32u545::{Config, Param};
use crate::stm32u585;

/// Tables 6 and 186, section 11.8.31, and DS13086 rev 10 tables 28 and 29.
const SECOND: Place = Place {
    base: 0x420C_8C00,
    enable: 1 << 28,
    irq: 79,
    pads: [
        ("PC1", 12),
        ("PA0", 12),
        ("PB14", 12),
        ("PB15", 12),
        ("PB3", 12),
        ("PB4", 12),
        ("PB8", 11),
        ("PB9", 11),
        ("PC6", 11),
        ("PC7", 11),
    ],
};
const DLYBSD2: u32 = 0x420C_8800;

const READ: u32 = 17 | SHORT | CMDTRANS;
const WRITE: u32 = 24 | SHORT | CMDTRANS;

fn larger() -> Config {
    Config::new(stm32u585::device()).params(Param::Typical).skip_start_up()
}

/// A block goes either way on all eight lines, by the IDMA, and its end
/// requests the interrupt.
#[test]
fn sdmmc2_moves_blocks_with_its_idma() {
    let mut b = bare_at(of(larger()), SECOND).started(WIDE_8);
    let bytes = counted(512);
    let blocks = block_of(&bytes, 8, 6);
    b.set(reg::MASKR, DATAEND);
    b.idma(SRAM).transfer(512, 9 << 4 | DTDIR).command(READ, short(17, 0).with(blocks));
    assert!(!b.interrupt());
    b.until(DATAEND);
    assert!(b.interrupt());
    assert_eq!(b.memory(SRAM, 512), bytes);
    b.set(reg::ICR, STATIC);
    b.card().block = 512;
    b.idma(SRAM).transfer(512, 9 << 4).command(WRITE, short(24, 0)).until(DATAEND);
    assert_eq!(b.card().received, [bytes]);
    b.clean();
    // SDMMC1 has seen nothing of it.
    b.or(RCC + AHB2ENR1, SDMMC1EN);
    assert_eq!(b.peek(SDMMC1 + reg::POWER), 0);
}

/// Section 3.5.4: the IDMA has the privilege of its own SDMMC, which bit 18 of
/// GTZC1_TZSC_PRIVCFGR3 gives (section 5.6.7), and not that of SDMMC1.
#[test]
fn the_idma_of_sdmmc2_has_the_rights_of_sdmmc2() {
    for (privileged, reaches) in [(1 << 17, false), (1 << 18, true)] {
        let mut b = bare_at(of(larger()), SECOND).started(WIDE_4);
        // GTZC1EN, PRIVCFGR3, and PRIVCFGR8 of SRAM1's blocks.
        b.or(0x4602_0C88, 1 << 24).poke(0x4003_2428, privileged).poke(0x4003_2E08, u32::MAX);
        let address = 0x2000_8000;
        let bytes = counted(32);
        let blocks = block_of(&bytes, 4, 6);
        b.idma(address).transfer(32, 5 << 4 | DTDIR).command(READ, short(17, 0).with(blocks));
        b.until(DATAEND);
        assert_eq!(b.memory(address, 32), if reaches { bytes } else { vec![0; 32] });
    }
}

/// DS13086 rev 10 table 146: SDMMC2's outputs are valid 2 ns later than those
/// of SDMMC1 below 2.7 V.
#[test]
fn the_outputs_of_sdmmc2_are_slower_at_a_low_voltage() {
    let mut b = bare_at(of(larger()), SECOND);
    b.mcu.volts_set(2.6);
    let mut b = b.started(1 | NEGEDGE);
    let from = b.now();
    b.command(0, Reply::default()).until(CMDSENT);
    let rises = b.rises(from);
    let edges = b.mcu.nets().history(b.cmd).iter().filter(|edge| edge.0 > from);
    let edges: Vec<_> = edges.collect();
    assert!(edges.len() > 6);
    for &(at, level) in edges {
        let rise = rises.iter().rev().find(|&&rise| rise < at).unwrap();
        let expected = if level == Level::Unknown { 251 } else { 259 };
        assert_eq!(at - *rise, Time::from_ns(expected));
    }
}

/// DLYBSD2 measures the clock of SDMMC2, and DLYBSD1 has none.
#[test]
fn sdmmc2_has_a_delay_block_of_its_own() {
    let mut b = bare_at(of(larger()), SECOND);
    b.pll1_start(50).set(reg::CLKCR, 1).set(reg::POWER, POWER_ON).pass(Time::from_us(10));
    let (_, units) = line_measure(&mut b.mcu, DLYBSD2);
    assert_eq!(units, 10);
    assert_eq!(b.peek(DLYBSD2 + 4) & LNGF, LNGF);
    b.or(RCC + AHB2ENR1, SDMMC1EN).poke(DLYBSD1, 0b11).poke(DLYBSD1 + 4, 1 << 8 | 12);
    b.pass(Time::from_us(1));
    assert_eq!(b.peek(DLYBSD1 + 4) & LNGF, 0);
}
