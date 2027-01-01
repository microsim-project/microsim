//! Tests of the PY32L090's LCD controller against its Reference Manual
//! (Chinese) V0.2 ("RM") and its Datasheet V1.4 ("DS"). The waves are in the
//! PY32T090 Reference Manual V0.3 ("T090") alone.
//!
//! PCLK runs at 8 MHz, and the LSC is the LSI at 32.768 kHz. The chip is on
//! 3 V.

use microsim_core::FindingKind;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use super::*;
use crate::pwr::l090::testing::{PWR, RCC_BDCR, bench as asleep};
use crate::py32l090::{Config, device};
use crate::testing::{Bench, RCC_APBENR1, lsi_edge};

const LCD: u32 = 0x4000_2400;
/// RM section 10.1.3.
const IRQ: u32 = 8;
const RCC_APBRSTR2: u32 = 0x4002_1030;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;
/// RM section 6.4.16.
const LCDEN: u32 = 1 << 24;
const LSION: u32 = 1 << 26;
const LSCSEL: u32 = 1 << 14;
const DBP: u32 = 1 << 8;
const GPIOA_MODER: u32 = 0x5000_0000;
const GPIOB_MODER: u32 = 0x5000_0400;

const STATIC: u32 = 0;
const HALF: u32 = 0b001 << 6;
const THIRD: u32 = 0b010 << 6;
const QUARTER: u32 = 0b011 << 6;
const SIXTH: u32 = 0b101 << 6;
const EIGHTH: u32 = 0b111 << 6;
/// 512 Hz: half a slot is 32 periods of the LSC.
const FAST: u32 = 0b11 << 1;
/// No fast charge.
const SLOW: u32 = FCCTL;
/// COM0 to COM3 enabled in LCD_POEN1.
const COM0_3: u32 = 0x0FF;
/// The LSI's edge at which the first slot starts.
const FIRST: u64 = 10;

/// The bench with the LSI running and every port in analog mode, just before
/// the LSI's edge [`FIRST`].
fn bench() -> Bench {
    let mut b = Bench::with(Config::new(device()), LCD)
        .enable(RCC_APBENR2, LCDEN)
        .enable(RCC_APBENR1, 1 << 28)
        .enable(RCC_IOPENR, 0xF)
        .enable(PWR, DBP);
    b.mcu.volts_set(3.0);
    b.or(GPIOA_MODER, u32::MAX).or(GPIOB_MODER, u32::MAX);
    b.at(100).or(RCC_BDCR, LSION).at(lsi_edge(100, FIRST) - 20);
    b
}

/// The cycle at which half a slot has begun, at 512 Hz.
fn half_at(half: u64) -> u64 {
    lsi_edge(100, FIRST + half * 32)
}

fn volts(b: &Bench, pin: &str) -> Option<f64> {
    b.mcu.nets().voltage(b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd)
}

/// The pin's voltage in each half of a slot at 512 Hz.
#[track_caller]
fn waves<const PINS: usize, const HALVES: usize>(
    b: &mut Bench,
    pins: [&str; PINS],
) -> [[f64; HALVES]; PINS] {
    let mut waves = [[0.0; HALVES]; PINS];
    for half in 0..HALVES {
        b.at(half_at(half as u64) + 2);
        for (wave, pin) in waves.iter_mut().zip(pins) {
            let volts = volts(b, pin).expect("the pin has a voltage");
            wave[half] = (volts * 1000.0).round() / 1000.0;
        }
    }
    waves
}

/// Have the dots in `ram` shown from the first frame, with only SEG0, and the
/// pins that `poen1` enables.
fn shown(ram: &[(u32, u32)], poen1: u32, csr: u32, cr: u32) -> Bench {
    let mut b = bench();
    for &(index, value) in ram {
        b.set(reg::RAM0 + 4 * index, value);
    }
    b.set(reg::POEN0, !1).set(reg::POEN1, poen1).set(reg::CSR, csr | UDR).set(reg::CR, cr | EN);
    b
}

/// T090 figure 17-2: each half of a slot and then its inverse.
#[test]
fn type_a_inverts_every_half_slot() {
    // SEG0 is lit with COM0 and COM2.
    let mut b = shown(&[(0, 0b0101)], COM0_3, 0, QUARTER | BIAS_THIRD | FAST);
    let [com0, com1, com2, com3, seg] = waves(&mut b, ["PA13", "PA14", "PA15", "PB0", "PB5"]);
    assert_eq!(com0, [3.0, 0.0, 1.0, 2.0, 1.0, 2.0, 1.0, 2.0, 3.0, 0.0]);
    assert_eq!(com1, [1.0, 2.0, 3.0, 0.0, 1.0, 2.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com2, [1.0, 2.0, 1.0, 2.0, 3.0, 0.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com3, [1.0, 2.0, 1.0, 2.0, 1.0, 2.0, 3.0, 0.0, 1.0, 2.0]);
    assert_eq!(seg, [0.0, 3.0, 2.0, 1.0, 0.0, 3.0, 2.0, 1.0, 0.0, 3.0]);
}

/// T090 figure 17-3: the whole frame's halves and then their inverses.
#[test]
fn type_b_inverts_every_half_frame() {
    let cr = COMSEG_DRV_TYPE | QUARTER | BIAS_THIRD | FAST;
    let mut b = shown(&[(0, 0b0101)], COM0_3, 0, cr);
    let [com0, com1, com3, seg] = waves(&mut b, ["PA13", "PA14", "PB0", "PB5"]);
    assert_eq!(com0, [3.0, 1.0, 1.0, 1.0, 0.0, 2.0, 2.0, 2.0, 3.0, 1.0]);
    assert_eq!(com1, [1.0, 3.0, 1.0, 1.0, 2.0, 0.0, 2.0, 2.0, 1.0, 3.0]);
    assert_eq!(com3, [1.0, 1.0, 1.0, 3.0, 2.0, 2.0, 2.0, 0.0, 1.0, 1.0]);
    assert_eq!(seg, [0.0, 2.0, 0.0, 2.0, 3.0, 1.0, 3.0, 1.0, 0.0, 2.0]);
}

/// RM figure 16-3 has the COM at a quarter and three quarters. DS table 5-44
/// has the level of two quarters, which is left for a dark SEG.
#[test]
fn quarter_bias_has_quarters_of_the_voltage() {
    let cr = COMSEG_DRV_TYPE | HALF | BIAS_QUARTER | FAST;
    let mut b = shown(&[(0, 0b01)], 0xCFF, 0, cr);
    let [com0, seg] = waves(&mut b, ["PA13", "PB5"]);
    assert_eq!(com0, [3.0, 0.75, 0.0, 2.25]);
    assert_eq!(seg, [0.0, 1.5, 3.0, 1.5]);
}

/// RM section 16.6.1, BIAS at 01.
#[test]
fn half_bias_has_half_the_voltage() {
    let mut b = shown(&[(0, 0b01)], 0xCFF, 0, HALF | BIAS_HALF | FAST);
    let [com0, com1, seg] = waves(&mut b, ["PA13", "PA14", "PB5"]);
    assert_eq!(com0, [3.0, 0.0, 1.5, 1.5]);
    assert_eq!(com1, [1.5, 1.5, 3.0, 0.0]);
    assert_eq!(seg, [0.0, 3.0, 3.0, 0.0]);
}

/// RM section 16.6.1, DUTY at 000. The bias does not count.
#[test]
fn a_static_display_has_a_square_wave_in_either_type() {
    for cr in [0, COMSEG_DRV_TYPE, BIAS_THIRD, BIAS_HALF] {
        let mut b = shown(&[(0, 1)], 0xEFF, MODE, cr | STATIC | FAST);
        b.set(reg::POEN0, !0b11);
        let [com, lit, dark] = waves(&mut b, ["PA13", "PB5", "PB6"]);
        assert_eq!((com, lit, dark), ([3.0, 0.0], [0.0, 3.0], [3.0, 0.0]), "{cr:#x}");
    }
}

/// DS table 3-2, and RM section 16.6.1's DUTY: COM4 to COM7 are on the pins of
/// SEG36 to SEG39, in this order.
#[test]
fn duty_gives_the_number_of_coms() {
    let pins = ["PA13", "PA14", "PA15", "PB0", "PB1", "PB2", "PB3", "PB4"];
    for (duty, count) in [(STATIC, 1), (HALF, 2), (THIRD, 3), (QUARTER, 4), (SIXTH, 6), (EIGHTH, 8)]
    {
        let enabled =
            if count > 4 { ((1 << (count - 4)) - 1) << 4 | 0xF00 } else { ((1 << count) - 1) << 8 };
        let mut b = shown(&[], 0xFFF & !enabled, 0, duty | BIAS_THIRD | FAST);
        for half in (0..4 * count).step_by(2) {
            b.at(half_at(half as u64) + 2);
            let high = |pin: &&str| volts(&b, pin) == Some(3.0);
            let highs: Vec<usize> = (0..count).filter(|&com| high(&pins[com])).collect();
            assert_eq!(highs, [half / 2 % count], "{count} COMs, half {half}");
        }
    }
}

/// RM section 16.3.5: at 1/6 duty there are 38 SEGs. With four COMs there are
/// 40. The figures of the modes have the places of their dots.
#[test]
fn the_pins_of_unused_coms_are_segs() {
    for (duty, mode, index, bit, pin) in [
        (SIXTH, MODE, 8, 1 << 6, "PB3"),
        (SIXTH, MODE, 8, 1 << 7, "PB4"),
        (SIXTH, 0, 14, 1, "PB3"),
        (SIXTH, 0, 15, 1, "PB4"),
        (QUARTER, MODE, 8, 1 << 4, "PB1"),
        (QUARTER, 0, 13, 1, "PB2"),
    ] {
        let mut b = shown(&[(index, bit)], 0xF0F, mode, duty | BIAS_THIRD | FAST);
        let [lit] = waves(&mut b, [pin]);
        assert_eq!(lit, [0.0, 3.0, 2.0, 1.0], "{duty:#x} {mode:#x} {pin}");
    }
}

/// DS table 3-2, and the figures of RM section 16.3.5 for 1/4 duty.
#[test]
fn every_seg_has_its_pin_and_its_dot() {
    let pins = (5..16).map(|pin| format!("PB{pin}"));
    let pins = pins.chain((0..16).map(|pin| format!("PC{pin}")));
    let pins = pins.chain((0..8).map(|pin| format!("PD{pin}"))).chain(["PD9".into()]);
    let pins: Vec<String> = pins.chain((1..5).map(|pin| format!("PB{pin}"))).collect();
    assert_eq!(pins.len(), 40);
    for mode in [0, MODE] {
        for seg in 0..40_u32 {
            // The dot with COM1.
            let (index, bit) = match (mode, seg) {
                (MODE, 0..32) => (1, seg),
                (MODE, _) => (9, seg - 32),
                (_, 0..32) => (seg / 4, seg % 4 * 8 + 1),
                _ => (seg - 24, 1),
            };
            let mut b = shown(&[(index, 1 << bit)], 0xF00, mode, QUARTER | BIAS_THIRD | FAST);
            b.set(reg::POEN0, 0).at(half_at(2) + 2);
            let lit: Vec<usize> = (0..40).filter(|&at| volts(&b, &pins[at]) == Some(0.0)).collect();
            assert_eq!(lit, [seg as usize], "{mode:#x}");
        }
    }
}

/// RM section 16.6.1: LCDCLK gives the frequency of the slots, from 64 Hz to
/// 512 Hz.
#[test]
fn lcdclk_gives_the_length_of_a_slot() {
    for (lcdclk, half) in [(0b00, 256), (0b01, 128), (0b10, 64), (0b11, 32)] {
        let mut b = shown(&[], 0xEFF, 0, STATIC | lcdclk << 1);
        let end = lsi_edge(100, FIRST + half);
        b.at(end - 2);
        assert_eq!(volts(&b, "PA13"), Some(3.0), "{lcdclk}");
        b.at(end + 2);
        assert_eq!(volts(&b, "PA13"), Some(0.0), "{lcdclk}");
    }
}

/// RM section 16.3.6.1.
#[test]
fn contrast_lowers_the_voltage() {
    for (bias, contrast, expected) in [
        (BIAS_THIRD, 0, 3.0),
        (BIAS_THIRD, 1, 2.82),
        (BIAS_THIRD, 15, 1.65),
        (BIAS_HALF, 1, 2.76),
        (BIAS_HALF, 15, 1.35),
    ] {
        let mut b = shown(&[], 0xCFF, 0, HALF | bias | contrast << 12 | FAST);
        b.at(half_at(0) + 2);
        let highest = volts(&b, "PA13").unwrap();
        assert!((highest - expected).abs() < 1e-4, "{highest} V, not {expected} V");
    }
    // It may change while the display is on.
    let mut b = shown(&[], 0xCFF, 0, HALF | BIAS_THIRD | FAST);
    b.at(half_at(0) + 2).or(LCD, 1 << 12);
    assert!((volts(&b, "PA13").unwrap() - 2.82).abs() < 1e-4);
}

/// RM section 16.6.1: FCCTL gives the part of half a period of LCDCLK that the
/// fast charge takes, and 111 switches it off. DS table 5-44 has RH at 30 kΩ
/// and RL at 6.2 MΩ.
#[test]
fn the_fast_charge_takes_the_part_that_fcctl_gives() {
    // Half a period of 512 Hz is 7812.5 cycles.
    for (fcctl, charged) in [(0b000, 3906), (0b100, 244), (0b110, 61), (0b111, 0)] {
        let mut b = bench();
        // A load of a quarter of RL: the pin has half its voltage without the
        // fast charge, and nearly all of it with it.
        let ends = [b.mcu.pad("PA13").unwrap(), b.mcu.rails.gnd];
        let mut load = b.mcu.sim.component_build("R1", None);
        load.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(1_550_000) });
        drop(load);
        b.set(reg::POEN0, u32::MAX).set(reg::POEN1, 0xEFF);
        b.set(reg::CR, fcctl << 21 | STATIC | FAST | EN);
        let start = half_at(0);
        if charged > 0 {
            b.at(start + charged - 2);
            assert!(volts(&b, "PA13").unwrap() > 2.95, "FCCTL {fcctl:#b}");
        }
        b.at(start + charged + 3);
        let charged = volts(&b, "PA13").unwrap();
        assert!((charged - 1.5).abs() < 0.01, "{charged} V with FCCTL {fcctl:#b}");
    }
}

/// RM section 16.3.7: UDR has the display RAM shown from the next frame on,
/// then UDR clears and UDD sets.
#[test]
fn a_new_picture_shows_from_the_next_frame_on() {
    let mut b = shown(&[], 0xCFF, 0, HALF | BIAS_THIRD | FAST);
    b.at(half_at(0) + 2).set(reg::INTCLR, UDD | SOF).set(reg::RAM0, 1);
    // The write alone shows nothing.
    b.at(half_at(4) + 2);
    assert_eq!((volts(&b, "PB5"), b.read(reg::CSR) & (UDR | UDD)), (Some(2.0), 0));
    b.or(LCD + reg::CSR, UDR).at(half_at(8) - 2);
    assert_eq!((volts(&b, "PB5"), b.read(reg::CSR) & (UDR | UDD)), (Some(1.0), UDR));
    b.at(half_at(8) + 2);
    assert_eq!((volts(&b, "PB5"), b.read(reg::CSR) & (UDR | UDD)), (Some(0.0), UDD));
}

/// RM section 16.3.7: LCD_RAMx is write-protected while UDR is set. Section
/// 16.6.2: writing UDR while it is set does nothing, and it clears only with
/// EN.
#[test]
fn the_display_ram_is_protected_while_udr_is_set() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Busy);
    b.set(reg::RAM0, 1).set(reg::CSR, UDR).set(reg::RAM0, 2).set(reg::CSR, 0);
    b.at(half_at(20));
    assert_eq!((b.read(reg::RAM0), b.read(reg::CSR)), (1, UDR));
    assert_eq!(b.mcu.sim.findings().len(), 1);
    b.set(reg::CR, FAST | EN).at(half_at(21) + 2);
    b.set(reg::RAM0, 2);
    assert_eq!((b.read(reg::RAM0), b.read(reg::CSR) & UDR), (2, 0));
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

/// RM sections 16.4 and 16.6.2: SOF at the start of each frame, UDD when the
/// picture was taken over, each with its enable. LCD_INTCLR clears them.
#[test]
fn the_flags_of_a_frame_request_the_interrupt() {
    for (flag, enable) in [(SOF, SOFIE), (UDD, UDDIE), (BKF, BKFIE)] {
        let mut b = shown(&[], 0xCFF, enable, HALF | BIAS_THIRD | FAST);
        // BKF comes at the end of a frame, the others at the start of it.
        let first = if flag == BKF { 4 } else { 0 };
        b.at(half_at(first) - 2);
        assert_eq!((b.read(reg::CSR) & flag, b.requests(IRQ)), (0, false));
        b.at(half_at(first) + 2);
        assert_eq!((b.read(reg::CSR) & flag, b.requests(IRQ)), (flag, true));
        b.set(reg::INTCLR, (SOF | UDD | BKF) & !flag);
        assert!(b.requests(IRQ), "the other bits of LCD_INTCLR clear only their flags");
        b.set(reg::INTCLR, flag);
        assert_eq!((b.read(reg::CSR) & flag, b.requests(IRQ)), (0, false));
        b.at(half_at(first + 4) + 2);
        // UDD needs another UDR.
        assert_eq!(b.requests(IRQ), flag != UDD);
    }
}

/// RM section 16.6.2, BLINKCNT: BKF every BLINKCNT + 1 frames.
#[test]
fn bkf_rises_every_blinkcnt_and_one_frames() {
    let mut b = shown(&[], 0xCFF, 2, HALF | BIAS_THIRD | FAST);
    for frames in [3, 6, 9] {
        b.at(half_at(4 * frames) - 2);
        assert_eq!(b.read(reg::CSR) & BKF, 0, "{frames} frames");
        b.at(half_at(4 * frames) + 2);
        assert_eq!(b.read(reg::CSR) & BKF, BKF, "{frames} frames");
        b.set(reg::INTCLR, BKF);
    }
}

/// RM section 16.6.2, BLINKCNT: a new value counts from the next frame, and
/// from 0.
#[test]
fn another_blinkcnt_counts_from_the_next_frame() {
    let mut b = shown(&[], 0xCFF, 2, HALF | BIAS_THIRD | FAST);
    // In the second frame. The count starts with the third and ends two later.
    b.at(half_at(5)).set(reg::CSR, 1).at(half_at(16) - 2);
    assert_eq!(b.read(reg::CSR) & BKF, 0);
    b.at(half_at(16) + 2);
    assert_eq!(b.read(reg::CSR) & BKF, BKF);
}

/// RM section 16.6.2, notes 1 and 2 of BLINKCNT.
#[test]
fn a_second_change_of_blinkcnt_too_soon_does_nothing() {
    // Without EN, 5 LSC are 1220.7 cycles.
    for (after, masked) in [(1215, true), (1225, false)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Busy);
        let now = b.mcu.cycles();
        b.set(reg::CSR, 1).at(now + after).set(reg::CSR, 2);
        assert_eq!(b.read(reg::CSR), if masked { 1 } else { 2 }, "after {after}");
        assert_eq!(b.mcu.sim.findings().len(), usize::from(masked));
    }
    for (half, masked) in [(7, true), (9, false)] {
        let mut b = shown(&[], 0xCFF, 0, HALF | BIAS_THIRD | FAST);
        b.mcu.sim.allow(FindingKind::Busy);
        b.at(half_at(5)).set(reg::CSR, 1).at(half_at(half)).set(reg::CSR, 2);
        assert_eq!(b.read(reg::CSR) & BLINKCNT, if masked { 1 } else { 2 }, "half {half}");
        assert_eq!(b.mcu.sim.findings().len(), usize::from(masked));
    }
}

/// RM section 16.6.2: ENS sets with EN, and clears at the end of the last
/// frame.
#[test]
fn the_last_frame_goes_to_its_end() {
    let mut b = bench();
    b.set(reg::POEN0, u32::MAX).set(reg::POEN1, 0xCFF);
    let on = HALF | BIAS_THIRD | FAST | EN;
    b.set(reg::CR, on);
    assert_eq!(b.read(reg::CSR) & ENS, ENS);
    b.at(half_at(5)).set(reg::CR, on & !EN).at(half_at(7) + 2);
    assert_eq!((b.read(reg::CSR) & ENS, volts(&b, "PA14")), (ENS, Some(0.0)));
    let fault = b.refused(reg::CR, on);
    assert!(fault.contains("before ENS is clear"), "{fault}");

    b.at(half_at(8) + 2);
    assert_eq!((b.read(reg::CSR) & ENS, volts(&b, "PA14")), (0, None));
    b.set(reg::INTCLR, FLAGS).at(half_at(20));
    assert_eq!(b.read(reg::CSR) & FLAGS, 0);
    b.set(reg::CR, on).at(half_at(21) + 2);
    assert_eq!(b.read(reg::CSR) & (ENS | SOF), ENS | SOF);
}

/// RM section 16.3.1: the pins need analog mode. LCD_POEN0 and LCD_POEN1 enable
/// SEG14 to SEG35 after reset, whose pins do not count until firmware enables
/// them.
#[test]
fn an_enabled_pin_needs_analog_mode() {
    let output = 1 << 10;
    let mut b = bench();
    // PB5 is SEG0, PC4 SEG15.
    b.mcu.write(GPIOB_MODER, Size::Word, !(0b11 << 10) | output).unwrap();
    b.mcu.write(0x5000_0800, Size::Word, !(0b11 << 8) | 1 << 8).unwrap();
    b.set(reg::CR, FAST | EN).at(half_at(0) + 2);
    assert_eq!((volts(&b, "PC3"), volts(&b, "PC4")), (Some(3.0), Some(0.0)));
    let fault = b.refused(reg::POEN0, !1);
    assert!(fault.contains("not in analog mode"), "{fault}");
}

/// RM section 16.6: the reset values, and that the registers keep what is
/// written. Puya's example LCD_Display sets the reserved bits of LCD_POEN1.
#[test]
fn the_registers_keep_what_is_written() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, read) in [
        (reg::CR, 0x07F0_F7F6, 0xA7F6_F7F6),
        (reg::CR, CR_RESET, CR_RESET),
        (reg::CSR, 0x000F_77BF, 0x77BF),
        (reg::POEN0, 0x1234_5678, 0x1234_5678),
        (reg::POEN1, 0xFFFF_F0FF, 0x00FF),
        (reg::RAM0 + 28, u32::MAX, u32::MAX),
        (reg::RAM0 + 32, 0xFF, 0xFF),
        (reg::RAM0 + 60, 0xA5, 0xA5),
    ] {
        b.set(offset, value);
        assert_eq!(b.read(offset), read, "{offset:#x}");
    }
}

/// As the module's documentation lists.
#[test]
fn what_is_not_modelled_is_refused() {
    let on = QUARTER | BIAS_THIRD | FAST | EN;
    for (offset, value, what) in [
        (reg::CR, 1 << 3, "a reserved bit of LCD_CR"),
        (reg::CR, on | 0b01 << 9, "external resistors"),
        (reg::CR, on | 0b10 << 9, "external capacitors"),
        (reg::CR, on | 0b11 << 9, "a reserved BSEL"),
        (reg::CR, 0b100 << 6 | EN, "a reserved DUTY"),
        (reg::CR, QUARTER | 0b11 << 4 | EN, "a reserved BIAS"),
        (reg::CR, SIXTH | BIAS_HALF | EN, "with 1/2 bias"),
        (reg::CR, on | 1 << 24, "dead time"),
        (reg::CR, QUARTER | 1 << 12 | EN, "CONTRAST with 1/4 bias"),
        (reg::CR, STATIC | BIAS_THIRD | 1 << 12 | EN, "a static display"),
        (reg::CSR, 1 << 11, "a reserved bit of LCD_CSR"),
        (reg::CSR, BLINKEN, "blinking"),
        (reg::INTCLR, 1, "a reserved bit of LCD_INTCLR"),
        (reg::RAM0 + 32, 0x100, "a reserved bit of an LCD_RAMx"),
        (0x54, 0, "0x54"),
    ] {
        let fault = bench().refused(offset, value);
        assert!(fault.contains(what), "{fault}");
    }
    for changed in [COMSEG_DRV_TYPE, 1 << 4, 1 << 9, 1 << 6, 1 << 1, 1 << 21] {
        let fault = bench().set(reg::CR, on).refused(reg::CR, on ^ changed);
        assert!(fault.contains("while ENS is set"), "{fault}");
    }
    for changed in [MODE, 1 << 7] {
        let fault = bench().set(reg::CR, on).refused(reg::CSR, CSR_RESET ^ changed);
        assert!(fault.contains("while ENS is set"), "{fault}");
    }
    for (duty, poen1) in [(STATIC, 0xDFF), (HALF, 0xBFF), (THIRD, 0x7FF)] {
        let fault = bench().set(reg::POEN1, poen1).refused(reg::CR, duty | BIAS_THIRD | EN);
        assert!(fault.contains("DUTY does not have"), "{fault}");
    }
    let halfword = bench().mcu.read(LCD, Size::Half).unwrap_err().to_string();
    assert!(halfword.contains("narrower than a word"), "{halfword}");
}

/// RM section 16.3.2: the clock is the LSC, which LSCSEL selects.
#[test]
fn the_lsc_must_run_while_ens_is_set() {
    let mut b = bench();
    let bdcr = b.mcu.read(RCC_BDCR, Size::Word).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, bdcr & !LSION).unwrap();
    assert!(b.refused(reg::CR, FAST | EN).contains("oscillator"));

    let mut b = bench();
    b.set(reg::CR, FAST | EN);
    for (address, value, what) in [
        (RCC_BDCR, bdcr & !LSION, "stopping the LSI"),
        (RCC_BDCR, bdcr | LSCSEL, "LSCSEL"),
        (RCC_APBENR2, 0, "stopping the clock of the LCD controller"),
    ] {
        let fault = b.mcu.write(address, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
    b.set(reg::CR, FAST).at(half_at(2) + 2);
    b.mcu.write(RCC_BDCR, Size::Word, bdcr & !LSION).unwrap();
    b.mcu.write(RCC_APBENR2, Size::Word, 0).unwrap();
    assert!(b.unreadable(reg::CR).contains("clock disabled"));
}

/// RM section 6.4.12: LCDRST.
#[test]
fn a_reset_by_rcc_lets_the_pins_go() {
    let mut b = shown(&[], 0xEFF, 0, STATIC | FAST);
    b.at(half_at(0) + 2);
    assert_eq!(volts(&b, "PA13"), Some(3.0));
    b.mcu.write(RCC_APBRSTR2, Size::Word, LCDEN).unwrap();
    b.mcu.write(RCC_APBRSTR2, Size::Word, 0).unwrap();
    b.at(half_at(1) + 2);
    assert_eq!((volts(&b, "PA13"), b.read(reg::CR)), (None, CR_RESET));
}

/// RM table 5-3: the LCD controller works in Stop 0 to Stop 3, and not in
/// Standby mode.
#[test]
fn the_display_goes_on_in_every_stop_mode() {
    // PWR_CR1's LPMS.
    for (lpms, goes_on) in [(1, true), (2, true), (3, true), (4, true), (5, false)] {
        let mut b = asleep();
        b.cr1(0, DBP).modify(RCC_BDCR, 0, LSION).after(Time::from_ms(1));
        b.modify(RCC_APBENR2, 0, LCDEN).set(LCD + reg::POEN0, u32::MAX);
        b.modify(GPIOA_MODER, 0, 0b11 << 26).set(LCD + reg::POEN1, 0xEFF);
        b.set(LCD, SLOW | STATIC | FAST | EN).cr1(0, lpms).sleep();
        let mut seen = Vec::new();
        for _ in 0..20 {
            let (pad, gnd) = (b.mcu.pad("PA13").unwrap(), b.mcu.rails.gnd);
            seen.push(b.mcu.nets().voltage(pad, gnd).map(|volts| volts > 1.0));
            b.after(Time::from_us(977));
        }
        let square = seen.windows(2).all(|pair| pair[0].is_some() && pair[0] != pair[1]);
        assert_eq!(square, goes_on, "LPMS {lpms}: {seen:?}");
        assert!(goes_on || seen.iter().all(Option::is_none), "{seen:?}");
    }
}

#[test]
fn stop_mode_with_an_interrupt_on_is_refused() {
    let mut b = asleep();
    b.cr1(0, DBP).modify(RCC_BDCR, 0, LSION).after(Time::from_ms(1));
    b.modify(RCC_APBENR2, 0, LCDEN).set(LCD + reg::POEN0, u32::MAX);
    b.set(LCD + reg::POEN1, u32::MAX).set(LCD + reg::CSR, SOFIE).set(LCD, FAST | EN);
    let fault = b.cr1(0, 1).refused();
    assert!(fault.contains("Stop mode with an interrupt of the LCD controller"), "{fault}");
}
