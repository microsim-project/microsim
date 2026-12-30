//! Tests of the LCD controller against the PY32F040 Reference Manual V0.2
//! ("RM") and the PY32F040 Datasheet V1.1 ("DS"), on [`crate::testing`]'s
//! bench.
//!
//! PCLK runs at 8 MHz, and the LSC is the LSI at 32.768 kHz unless a test says
//! otherwise. The chip is on 3 V.

use microsim_core::FindingKind;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_loader::Segment;

use super::*;
use crate::py32f040::{Config, device};
use crate::testing::{Bench, RCC_APBENR1, RCC_CFGR, RCC_CSR, lsi_edge};

mod f031;

const LCD: u32 = 0x4000_2400;
/// RM table 12-1.
const IRQ: u32 = 8;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_APBRSTR2: u32 = 0x4002_1030;
const RCC_BDCR: u32 = 0x4002_105C;
const PWR_CR1: u32 = 0x4000_7000;
const LCDEN: u32 = 1 << 23;
const LSCOEN: u32 = 1 << 24;

/// The internal divider of high power.
const HIGH: u32 = 0b110 << 9;
const STATIC: u32 = 0;
const HALF: u32 = 0b001 << 6;
const QUARTER: u32 = 0b011 << 6;
const SIXTH: u32 = 0b101 << 6;
const EIGHTH: u32 = 0b111 << 6;
/// 512 Hz: half a slot is 32 periods of the LSC.
const FAST: u32 = 0b11 << 1;
/// COM0 to COM3 enabled in LCD_POEN1, for the internal divider.
const COM0_3: u32 = 0x0FF;
/// The LSI's edge at which the first slot starts.
const FIRST: u64 = 10;

/// The bench with the LSC running, just before the LSI's edge [`FIRST`].
fn bench() -> Bench {
    bench_of(device())
}

/// The same with `chip`.
fn bench_of(chip: &'static Description) -> Bench {
    let mut b = Bench::with(Config::new(chip), LCD)
        .enable(RCC_APBENR2, LCDEN)
        .enable(RCC_APBENR1, 1 << 28)
        .enable(PWR_CR1, 1 << 8);
    b.mcu.volts_set(3.0);
    b.at(100).or(RCC_CSR, 1).or(RCC_BDCR, LSCOEN).at(lsi_edge(100, FIRST) - 20);
    b
}

/// The cycle at which half a slot has begun, `half` counted from the first and
/// `edges` of the LSC long each.
fn half_at(half: u64, edges: u64) -> u64 {
    lsi_edge(100, FIRST + half * edges)
}

fn volts(b: &Bench, pin: &str) -> Option<f64> {
    b.mcu.nets().voltage(b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd)
}

/// The pin's voltage at the start of each half of a slot at 512 Hz.
#[track_caller]
fn waves<const PINS: usize, const HALVES: usize>(
    b: &mut Bench,
    pins: [&str; PINS],
) -> [[f64; HALVES]; PINS] {
    let mut waves = [[0.0; HALVES]; PINS];
    for half in 0..HALVES {
        b.at(half_at(half as u64, 32) + 2);
        for (wave, pin) in waves.iter_mut().zip(pins) {
            let volts = volts(b, pin).expect("the pin has a voltage");
            wave[half] = (volts * 1000.0).round() / 1000.0;
        }
    }
    waves
}

/// RM figure 15-2: the COM and a dark SEG are alike, and a lit one is their
/// inverse.
#[test]
fn a_static_display_has_a_square_wave_on_every_pin() {
    let mut b = bench();
    b.set(reg::CR1, MODE).set(reg::RAM0, 0b01).set(reg::POEN0, !0b11).set(reg::POEN1, 0xEFF);
    b.set(reg::CR0, HIGH | STATIC | FAST | EN);
    let [com, lit, dark] = waves(&mut b, ["PA9", "PA8", "PC9"]);
    assert_eq!(com, [3.0, 0.0, 3.0, 0.0]);
    assert_eq!(lit, [0.0, 3.0, 0.0, 3.0]);
    assert_eq!(dark, com);
}

/// RM figure 15-3. SEG0 is lit with COM0, SEG1 with COM1.
#[test]
fn with_half_bias_the_other_com_is_at_half_the_voltage() {
    let mut b = bench();
    b.set(reg::CR1, MODE).set(reg::RAM0, 0b01).set(reg::RAM0 + 4, 0b10);
    b.set(reg::POEN0, !0b11).set(reg::POEN1, 0xCFF).set(reg::CR0, HIGH | HALF | BIAS | FAST | EN);
    let [com0, com1, seg0, seg1] = waves(&mut b, ["PA9", "PA10", "PA8", "PC9"]);
    assert_eq!(com0, [3.0, 0.0, 1.5, 1.5, 3.0, 0.0]);
    assert_eq!(com1, [1.5, 1.5, 3.0, 0.0, 1.5, 1.5]);
    assert_eq!(seg0, [0.0, 3.0, 3.0, 0.0, 0.0, 3.0]);
    assert_eq!(seg1, [3.0, 0.0, 0.0, 3.0, 3.0, 0.0]);
}

/// RM figure 15-8. SEG0 is lit with COM0 and COM2.
#[test]
fn with_third_bias_there_are_two_voltages_between() {
    let mut b = bench();
    b.set(reg::RAM0, 0b0101).set(reg::POEN0, !1).set(reg::POEN1, COM0_3);
    b.set(reg::CR0, HIGH | QUARTER | FAST | EN);
    let [com0, com1, com2, com3, seg] = waves(&mut b, ["PA9", "PA10", "PA11", "PA12", "PA8"]);
    assert_eq!(com0, [3.0, 0.0, 1.0, 2.0, 1.0, 2.0, 1.0, 2.0, 3.0, 0.0]);
    assert_eq!(com1, [1.0, 2.0, 3.0, 0.0, 1.0, 2.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com2, [1.0, 2.0, 1.0, 2.0, 3.0, 0.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com3, [1.0, 2.0, 1.0, 2.0, 1.0, 2.0, 3.0, 0.0, 1.0, 2.0]);
    assert_eq!(seg, [0.0, 3.0, 2.0, 1.0, 0.0, 3.0, 2.0, 1.0, 0.0, 3.0]);
}

/// RM section 15.10.1, DUTY: how many COMs take turns. With more than four,
/// SEG39 to SEG36 are COM4 to COM7 (DS table 3-1, RM section 15.10.5).
#[test]
fn duty_gives_the_number_of_coms() {
    const COMS: [&str; 8] = ["PA9", "PA10", "PA11", "PA12", "PC10", "PC11", "PC12", "PF7"];
    for (duty, coms, poen1) in [
        (STATIC, 1, 0xEFF),
        (HALF, 2, 0xCFF),
        (0b010 << 6, 3, 0x8FF),
        (QUARTER, 4, 0x0FF),
        (SIXTH, 6, 0x03F),
        (EIGHTH, 8, 0x00F),
    ] {
        let mut b = bench();
        b.set(reg::POEN1, poen1).set(reg::CR0, HIGH | duty | FAST | EN);
        for half in 0..4 * coms {
            b.at(half_at(half, 32) + 2);
            let top = COMS.iter().take(coms as usize).position(|pin| volts(&b, pin) == Some(3.0));
            let expected = half.is_multiple_of(2).then_some((half / 2 % coms) as usize);
            assert_eq!(top, expected, "{coms} COMs in half {half}");
        }
    }
}

/// RM section 15.10.1, LCDCLK: 64 Hz to 512 Hz. The first slot starts at an
/// edge of the LSC.
#[test]
fn lcdclk_gives_the_length_of_a_slot() {
    for (lcdclk, edges) in [(0b00, 256), (0b01, 128), (0b10, 64), (0b11, 32)] {
        let mut b = bench();
        b.set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | lcdclk << 1 | EN);
        assert_eq!(volts(&b, "PA9"), None);
        for half in 0..4 {
            let start = half_at(half, edges);
            let before = if half == 0 { None } else { Some(if half % 2 == 0 { 0.0 } else { 3.0 }) };
            b.at(start - 1);
            assert_eq!(volts(&b, "PA9"), before, "{edges} edges, before half {half}");
            b.at(start + 1);
            let after = if half % 2 == 0 { 3.0 } else { 0.0 };
            assert_eq!(volts(&b, "PA9"), Some(after), "{edges} edges, half {half}");
        }
    }
}

/// RM table 15-2.
#[test]
fn contrast_lowers_the_voltage() {
    for (bias, contrast, expected) in
        [(0, 0, 3.0), (0, 1, 2.82), (0, 15, 1.65), (BIAS, 1, 2.76), (BIAS, 15, 1.35)]
    {
        let mut b = bench();
        b.set(reg::POEN1, 0xCFF).set(reg::CR0, HIGH | HALF | bias | contrast << 12 | FAST | EN);
        b.at(half_at(0, 32) + 2);
        let highest = volts(&b, "PA9").unwrap();
        assert!((highest - expected).abs() < 1e-4, "{highest} V, not {expected} V");
        // It may change while the display is on.
        b.set(reg::CR0, HIGH | HALF | bias | FAST | EN).at(half_at(0, 32) + 4);
        assert_eq!(volts(&b, "PA9"), Some(3.0));
    }
}

/// VCC as it is at the start of a half gives the voltages.
#[test]
fn the_voltages_follow_vcc() {
    let mut b = bench();
    b.set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | FAST | EN).at(half_at(1, 32) + 2);
    b.mcu.volts_set(2.4);
    b.at(half_at(2, 32) + 2);
    assert_eq!(volts(&b, "PA9"), Some(2.4));
}

/// DS table 5-31: 1080 kΩ, 540 kΩ and 360 kΩ. A quarter of that is the model's
/// choice.
#[test]
fn bsel_selects_the_resistance_behind_the_voltages() {
    for (bsel, ohms) in [(0b100, 270_000), (0b010, 135_000), (0b110, 90_000)] {
        let mut b = bench();
        let ends = [b.mcu.pad("PA9").unwrap(), b.mcu.rails.gnd];
        let mut load = b.mcu.sim.component_build("R1", None);
        load.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(ohms) });
        drop(load);
        b.set(reg::POEN1, 0xEFF).set(reg::CR0, bsel << 9 | STATIC | FAST | EN);
        b.at(half_at(0, 32) + 2);
        let half = volts(&b, "PA9").unwrap();
        assert!((half - 1.5).abs() < 1e-4, "{half} V");
    }
}

/// DS table 3-1.
const SEG_PINS: [&str; 40] = [
    "PA8", "PC9", "PC8", "PC7", "PC6", "PB15", "PB14", "PB13", "PB12", "PB11", "PB10", "PB2",
    "PB1", "PB0", "PC5", "PC4", "PA7", "PA6", "PA5", "PA4", "PA3", "PA2", "PA1", "PA0", "PC3",
    "PC2", "PC1", "PC0", "PB9", "PB8", "PF8", "PB7", "PB6", "PB5", "PB4", "PB3", "PF7", "PC12",
    "PC11", "PC10",
];

/// The SEGs that are lit in the slot of the COM whose turn it is, for one bit
/// of the display RAM at a time. Every SEG is enabled.
#[track_caller]
fn lit(mode: u32, offset: u32, bit: u32) -> Vec<(u64, usize)> {
    let mut b = bench();
    // PF8 is pulled down after reset (RM section 9.3.1).
    b.or(RCC_IOPENR, 1 << 5).mcu.write(0x5000_140C, Size::Word, 0).unwrap();
    b.set(reg::CR1, mode).set(offset, 1 << bit).set(reg::POEN0, 0).set(reg::POEN1, 0);
    b.set(reg::CR0, HIGH | QUARTER | FAST | EN);
    let mut lit = Vec::new();
    for com in 0..4 {
        b.at(half_at(2 * com, 32) + 2);
        let at_0 = SEG_PINS.iter().enumerate().filter(|(_, pin)| volts(&b, pin) == Some(0.0));
        lit.extend(at_0.map(|(seg, _)| (com, seg)));
    }
    lit
}

/// RM figure 15-14: a register for each COM, with a bit for each SEG. SEG32 on
/// are in LCD_RAM8 on.
#[test]
fn in_mode_1_a_register_has_the_segs_of_one_com() {
    for (com, seg) in [(0, 0), (1, 5), (2, 30), (3, 31)] {
        assert_eq!(lit(MODE, reg::RAM0 + 4 * com, seg), [(u64::from(com), seg as usize)]);
    }
    for (com, seg) in [(0, 32), (1, 35), (2, 36), (3, 39)] {
        assert_eq!(lit(MODE, reg::RAM8 + 4 * com, seg - 32), [(u64::from(com), seg as usize)]);
    }
}

/// RM figure 15-18: a byte for each SEG, with a bit for each COM. SEG32 on have
/// a register each from LCD_RAM8 on.
#[test]
fn in_mode_0_a_byte_has_the_coms_of_one_seg() {
    for seg in 0..32 {
        let com = seg % 4;
        let offset = reg::RAM0 + seg / 4 * 4;
        assert_eq!(lit(0, offset, seg % 4 * 8 + com), [(u64::from(com), seg as usize)]);
    }
    for seg in 32..40 {
        let com = seg % 4;
        let offset = reg::RAM8 + 4 * (seg - 32);
        assert_eq!(lit(0, offset, com), [(u64::from(com), seg as usize)]);
    }
}

/// RM figure 15-16. COM7 is on the pin of SEG36.
#[test]
fn at_eighth_duty_a_byte_has_eight_coms() {
    let mut b = bench();
    b.set(reg::RAM0, 0x80).set(reg::POEN0, !1).set(reg::POEN1, 0x00F);
    b.set(reg::CR0, HIGH | EIGHTH | FAST | EN);
    let [com7, seg] = waves::<2, 16>(&mut b, ["PF7", "PA8"]);
    assert_eq!(
        (com7[12..].to_vec(), seg[12..].to_vec()),
        (vec![1.0, 2.0, 3.0, 0.0], vec![2.0, 1.0, 0.0, 3.0])
    );
}

/// RM sections 15.10.4 and 15.10.5: a pin whose bit is 1 is free for other
/// functions, and so is every pin without EN.
#[test]
fn pins_that_are_not_enabled_are_let_go() {
    let mut b = bench();
    b.set(reg::POEN0, !1).set(reg::POEN1, 0xEFF).at(half_at(0, 32) - 10);
    assert_eq!(volts(&b, "PA8"), None);
    b.set(reg::CR0, HIGH | STATIC | FAST | EN).at(half_at(1, 32) + 2);
    assert_eq!(
        (volts(&b, "PA8"), volts(&b, "PA9"), volts(&b, "PC9")),
        (Some(0.0), Some(0.0), None)
    );
    b.set(reg::POEN0, !2).at(half_at(1, 32) + 4);
    assert_eq!((volts(&b, "PA8"), volts(&b, "PC9")), (None, Some(0.0)));
    b.set(reg::CR0, HIGH | STATIC | FAST).at(half_at(1, 32) + 6);
    assert_eq!((volts(&b, "PA9"), volts(&b, "PC9")), (None, None));
}

/// A write of the display RAM shows from the next half of a slot on.
#[test]
fn a_dot_changes_at_the_next_half_of_a_slot() {
    let mut b = bench();
    b.set(reg::POEN0, !1).set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | FAST | EN);
    b.at(half_at(0, 32) + 2).set(reg::RAM0, 1).at(half_at(1, 32) - 1);
    assert_eq!(volts(&b, "PA8"), Some(3.0));
    b.at(half_at(1, 32) + 1);
    assert_eq!(volts(&b, "PA8"), Some(3.0));
    b.at(half_at(2, 32) + 1);
    assert_eq!(volts(&b, "PA8"), Some(0.0));
}

/// RM section 15.10.2: "LCD interrupt interval = (BlinkCnt+1)*(1/LCD frame
/// frequency)". Section 15.10.3: writing 0 to INTF_CLR clears INTF.
#[test]
fn intf_rises_after_as_many_frames_as_blinkcnt_has() {
    let mut b = bench();
    b.set(reg::CR1, IE | 2).set(reg::CR0, HIGH | HALF | FAST | EN);
    // Three frames of two slots of two halves.
    for halves in [12, 24] {
        let end = half_at(halves, 32);
        b.at(end - 1);
        assert_eq!((b.read(reg::CR1), b.requests(IRQ)), (IE | 2, false));
        b.at(end + 1);
        assert_eq!((b.read(reg::CR1), b.requests(IRQ)), (INTF | IE | 2, true));
        b.set(reg::INTCLR, INTF_CLR);
        assert_eq!(b.read(reg::CR1), INTF | IE | 2);
        b.set(reg::INTCLR, 0);
        assert_eq!((b.read(reg::CR1), b.requests(IRQ)), (IE | 2, false));
    }
    b.set(reg::CR1, 2).at(half_at(36, 32) + 1);
    assert_eq!((b.read(reg::CR1), b.requests(IRQ)), (INTF | 2, false));
}

/// The LSC keeps its pace when HCLK changes: RM section 8.5.3, HPRE 1000 halves
/// it.
#[test]
fn the_slots_keep_their_length_when_hclk_changes() {
    let mut b = bench();
    b.set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | FAST | EN);
    let half = |b: &Bench, n| b.mcu.time_of_cycle(half_at(n, 32));
    let (before, after) = (half(&b, 1), half(&b, 2));
    b.at(half_at(0, 32) + 100).or(RCC_CFGR, 0b1000 << 8);
    for (time, volts_before, volts_after) in [(before, 3.0, 0.0), (after, 0.0, 3.0)] {
        b.mcu.advance_to(time - Time::from_us(1)).unwrap();
        assert_eq!(volts(&b, "PA9"), Some(volts_before));
        b.mcu.advance_to(time + Time::from_us(1)).unwrap();
        assert_eq!(volts(&b, "PA9"), Some(volts_after));
    }
}

/// AN1034E V1.7 section 9: "wait for 2 pclk + 1 lcd clk cycles before
/// continuing to write the data" to the same register. A period of the LSC is
/// 244.14 cycles.
#[test]
fn writing_a_ram_register_again_too_soon_is_a_finding() {
    for (offset, cycles, expected) in
        [(reg::RAM0, 240, 1), (reg::RAM0, 250, 0), (reg::RAM0 + 4, 10, 0)]
    {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(reg::CR0, HIGH | STATIC | FAST | EN);
        let now = b.mcu.cycles();
        b.set(reg::RAM0, 1).at(now + cycles).set(offset, 2);
        assert_eq!(b.mcu.sim.findings().len(), expected, "{offset:#x} after {cycles}");
        assert_eq!(b.read(offset), 2);
    }
}

/// RM section 15.10: the reset values, and that the registers keep what is
/// written. Puya's example LCD_Display sets the reserved bits of LCD_POEN1.
#[test]
fn the_registers_keep_what_is_written() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, read) in [
        (reg::CR0, 0xFFE6 & !(1 << 9), 0xFDE6),
        (reg::CR1, INTF | MODE | IE | 0x3F, MODE | IE | 0x3F),
        (reg::POEN0, 0x1234_5678, 0x1234_5678),
        (reg::POEN1, 0xFFFF_E0FF, 0x00FF),
        (reg::RAM0 + 28, u32::MAX, u32::MAX),
        (reg::RAM8, 0xFF, 0xFF),
        (reg::RAM15, 0xA5, 0xA5),
    ] {
        b.set(offset, value);
        assert_eq!(b.read(offset), read, "{offset:#x}");
    }
}

/// RM sections 15.4, 15.6 and 15.10, as the module's documentation lists.
#[test]
fn what_is_not_modelled_is_refused() {
    let on = HIGH | QUARTER | FAST | EN;
    for (offset, value, what) in [
        (reg::CR0, 1 << 3, "a reserved bit of LCD_CR0"),
        (reg::CR0, QUARTER | EN, "an external divider"),
        (reg::CR0, 0b111 << 9 | EN, "a reserved BSEL"),
        (reg::CR0, HIGH | 0b100 << 6 | EN, "a reserved DUTY"),
        (reg::CR0, HIGH | SIXTH | BIAS | EN, "with 1/2 bias"),
        (reg::CR1, 1 << 7, "a reserved bit of LCD_CR1"),
        (reg::CR1, BLINKEN, "blinking"),
        (reg::CR1, DMAEN, "DMA request"),
        (reg::INTCLR, 1, "a reserved bit of LCD_INTCLR"),
        (reg::RAM8, 0x100, "a reserved bit of an LCD_RAMx"),
        (0x54, 0, "0x54"),
    ] {
        let fault = bench().refused(offset, value);
        assert!(fault.contains(what), "{fault}");
    }
    for (offset, value, what) in [
        (reg::CR0, on ^ BIAS, "a change of LCD_CR0's DUTY, BIAS or LCDCLK"),
        (reg::CR0, on & !BSEL, "an external divider"),
        (reg::CR1, MODE, "a change of LCD_CR1's MODE"),
        (reg::POEN1, 0x1000, "MUX set"),
    ] {
        let mut b = bench();
        let fault = b.set(reg::CR0, on).refused(offset, value);
        assert!(fault.contains(what), "{fault}");
    }
    for (duty, poen1) in [(STATIC, 0xDFF), (HALF, 0xBFF), (0b010 << 6, 0x7FF)] {
        let fault = bench().set(reg::POEN1, poen1).refused(reg::CR0, HIGH | duty | EN);
        assert!(fault.contains("DUTY does not have"), "{fault}");
    }
    let halfword = bench().mcu.read(LCD, Size::Half).unwrap_err().to_string();
    assert!(halfword.contains("narrower than a word"), "{halfword}");
}

/// RM section 15.4: "the input clock can be determined by LSCOSEL and LSCOEN".
#[test]
fn the_lsc_must_run_while_en_is_set() {
    let on = HIGH | QUARTER | FAST | EN;
    let fault = |rcc: &[(u32, u32)]| {
        let mut b = bench();
        for &(address, value) in rcc {
            b.mcu.write(address, Size::Word, value).unwrap();
        }
        b.refused(reg::CR0, on)
    };
    assert!(fault(&[(RCC_BDCR, 0)]).contains("LSCOEN"));
    assert!(fault(&[(RCC_CSR, 0)]).contains("oscillator"));
    assert!(fault(&[(RCC_BDCR, LSCOEN | 1 << 25)]).contains("oscillator"));

    let mut b = bench();
    b.set(reg::CR0, on);
    for (address, value, what) in [
        (RCC_CSR, 0, "clearing LSION"),
        (RCC_BDCR, 0, "clearing RCC_BDCR's LSCOEN"),
        (RCC_BDCR, LSCOEN | 1 << 25, "a change of RCC_BDCR's LSCOSEL"),
        (RCC_APBENR2, 0, "stopping the clock of the LCD controller"),
    ] {
        let fault = b.mcu.write(address, Size::Word, value).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
    b.set(reg::CR0, on & !EN);
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    b.mcu.write(RCC_APBENR2, Size::Word, 0).unwrap();
    assert!(b.unreadable(reg::CR0).contains("clock disabled"));
}

/// RM section 8.5.12: LCDRST.
#[test]
fn a_reset_by_rcc_lets_the_pins_go() {
    let mut b = bench();
    b.set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | FAST | EN).at(half_at(0, 32) + 2);
    assert_eq!(volts(&b, "PA9"), Some(3.0));
    b.mcu.write(RCC_APBRSTR2, Size::Word, LCDEN).unwrap();
    b.mcu.write(RCC_APBRSTR2, Size::Word, 0).unwrap();
    b.at(half_at(1, 32) + 2);
    assert_eq!((volts(&b, "PA9"), b.read(reg::CR0)), (None, CR0_RESET));
    b.system_reset();
    assert_eq!(volts(&b, "PA9"), None);
}

/// The bench about to go into Stop mode, with a static display on and `cr1` in
/// LCD_CR1. The LSI has its first edge 1200 cycles later.
fn stopping(cr1: u32) -> Bench {
    stopping_of(device(), cr1)
}

/// The same with `chip`.
fn stopping_of(chip: &'static Description, cr1: u32) -> Bench {
    let mut b = bench_of(chip);
    stop_load(&mut b);
    b.or(RCC_APBENR2, LCDEN).or(RCC_APBENR1, 1 << 28).or(PWR_CR1, 1 << 8);
    b.or(RCC_CSR, 1).or(RCC_BDCR, LSCOEN);
    b.set(reg::POEN1, 0xEFF).set(reg::CR1, cr1).set(reg::CR0, HIGH | STATIC | FAST | EN);
    b
}

/// Load a program that goes into Stop mode, which resets the chip.
fn stop_load(b: &mut Bench) {
    // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
    // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
    let words = [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    b.mcu.sim.allow(FindingKind::Erratum);
}

/// RM table 6-2: the LCD controller works in Stop mode.
#[test]
fn the_display_goes_on_in_stop_mode() {
    let mut b = stopping(0);
    let start = b.mcu.cycles();
    for half in 0..8 {
        b.mcu.advance_to(b.mcu.time_of_cycle(lsi_edge(start, half * 32) + 100)).unwrap();
        let expected = if half % 2 == 0 { 3.0 } else { 0.0 };
        assert_eq!(volts(&b, "PA9"), Some(expected), "half {half}");
    }
    assert!(b.mcu.sim.findings().is_empty());
}

/// AN1034E V1.7 section 9: "After writing to RAM, you must wait for 2 LCD clock
/// cycles before entering STOP mode".
#[test]
fn stop_mode_too_soon_after_a_write_of_the_ram_is_a_finding() {
    let mut b = stopping(0);
    b.set(reg::RAM0, 1);
    b.mcu.advance_to(b.mcu.now() + Time::from_us(50)).unwrap();
    assert_eq!(b.mcu.sim.findings().len(), 1);
}

#[test]
fn stop_mode_with_the_interrupt_on_is_refused() {
    let mut b = stopping(IE);
    let fault = b.mcu.advance_to(b.mcu.now() + Time::from_us(50)).unwrap_err().to_string();
    assert!(fault.contains("Stop mode with the LCD controller's interrupt"), "{fault}");
}

/// RM figures 15-13 and 15-17: at 1/6 duty there are SEG36 and SEG37, in
/// LCD_RAM8 to LCD_RAM13 in mode 1 and LCD_RAM12 and LCD_RAM13 in mode 0.
#[test]
fn at_sixth_duty_the_pins_of_com7_and_com6_are_segs() {
    for (mode, offset, bit) in [(MODE, reg::RAM8, 1 << 4), (0, reg::RAM8 + 16, 1)] {
        let mut b = bench();
        b.set(reg::CR1, mode).set(offset, bit);
        // SEG36 and SEG37, on PF7 and PC12.
        b.set(reg::POEN1, 0xFCF).set(reg::CR0, HIGH | SIXTH | FAST | EN);
        let [lit, dark] = waves(&mut b, ["PF7", "PC12"]);
        assert_eq!(lit, [0.0, 3.0, 2.0, 1.0], "{mode:#x}");
        assert_eq!(dark, [2.0, 1.0, 2.0, 1.0], "{mode:#x}");
    }
}

// ---- the PY32F040-E ----

fn e() -> &'static Description {
    crate::py32f040_e::device()
}

/// PY32F040-E Datasheet V1.2 table 3-2: SEG0 is on PA11, COM0 to COM2 on PA8 to
/// PA10 and COM3 on PF5.
#[test]
fn the_py32f040_e_has_seg0_and_the_coms_on_other_pins() {
    let mut b = bench_of(e());
    b.set(reg::RAM0, 0b0101).set(reg::POEN0, !1).set(reg::POEN1, COM0_3);
    b.set(reg::CR0, HIGH | QUARTER | FAST | EN);
    let [com0, com1, com2, com3, seg] = waves(&mut b, ["PA8", "PA9", "PA10", "PF5", "PA11"]);
    assert_eq!(com0, [3.0, 0.0, 1.0, 2.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com1, [1.0, 2.0, 3.0, 0.0, 1.0, 2.0, 1.0, 2.0]);
    assert_eq!(com2, [1.0, 2.0, 1.0, 2.0, 3.0, 0.0, 1.0, 2.0]);
    assert_eq!(com3, [1.0, 2.0, 1.0, 2.0, 1.0, 2.0, 3.0, 0.0]);
    assert_eq!(seg, [0.0, 3.0, 2.0, 1.0, 0.0, 3.0, 2.0, 1.0]);
}

/// PY32F040-E Reference Manual V0.2 table 16-2.
#[test]
fn contrast_lowers_the_voltage_of_the_py32f040_e() {
    for (bias, contrast, expected) in
        [(0, 0, 3.0), (0, 1, 2.85), (0, 15, 1.65), (BIAS, 1, 2.76), (BIAS, 15, 1.32)]
    {
        let mut b = bench_of(e());
        b.set(reg::POEN1, 0xCFF).set(reg::CR0, HIGH | HALF | bias | contrast << 12 | FAST | EN);
        b.at(half_at(0, 32) + 2);
        let highest = volts(&b, "PA8").unwrap();
        assert!((highest - expected).abs() < 1e-4, "{highest} V, not {expected} V");
    }
}

/// PY32F040-E Reference Manual V0.2 section 16.10.6: two periods of the LSC
/// between two writes of a register. That is 488.3 cycles.
#[test]
fn the_py32f040_e_needs_two_lsc_between_two_writes_of_a_ram_register() {
    for (cycles, expected) in [(480, 1), (495, 0)] {
        let mut b = bench_of(e());
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(reg::CR0, HIGH | STATIC | FAST | EN);
        let now = b.mcu.cycles();
        b.set(reg::RAM0, 1).at(now + cycles).set(reg::RAM0, 2);
        assert_eq!(b.mcu.sim.findings().len(), expected, "after {cycles}");
    }
}

/// AN1034E is about the PY32F040 alone, and PY32F040-E Reference Manual V0.2
/// has no limit from a write to Stop mode.
#[test]
fn the_py32f040_e_can_stop_right_after_a_write_of_the_ram() {
    let mut b = stopping_of(e(), 0);
    b.set(reg::RAM0, 1);
    b.mcu.advance_to(b.mcu.now() + Time::from_us(50)).unwrap();
    assert_eq!(b.mcu.sim.findings().len(), 0);
}
