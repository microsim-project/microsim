//! Tests of the PY32F031's LCD controller against the PY32F031 Reference Manual
//! V0.6 ("RM") and the PY32F031 Datasheet V1.1 ("DS"). What it shares with the
//! PY32F040's is tested there.

use super::*;

/// PA_ANA2EN, PB_ANA2EN and PF_ANA2EN of SYSCFG: RM section 10.1.
const ANA2EN: u32 = 0x4001_0020;
/// RM section 8.6.16.
const F031_LCDEN: u32 = 1 << 24;

/// The pins of SEG0 to SEG17: DS table 3-2.
const SEG_PINS: [&str; 18] = [
    "PA8", "PB2", "PA5", "PA4", "PA3", "PA2", "PA1", "PA0", "PF3", "PF1", "PF0", "PF9", "PB7",
    "PB6", "PB5", "PB4", "PB3", "PA15",
];

/// Turn the clocks and the LSI on, and connect every pad.
fn set_up(b: &mut Bench) {
    b.or(RCC_APBENR2, F031_LCDEN | 1).or(RCC_APBENR1, 1 << 28).or(RCC_IOPENR, 0b10_0011);
    for port in 0..3 {
        b.or(ANA2EN + 4 * port, if port == 2 { 0xFFF } else { 0xFFFF });
    }
    b.or(RCC_CSR, 1);
}

/// The bench of the PY32F040's tests, on a PY32F031.
fn bench() -> Bench {
    let mut b = Bench::with(Config::new(crate::py32f031::device()), LCD);
    b.mcu.volts_set(3.0);
    b.at(100);
    set_up(&mut b);
    b.at(lsi_edge(100, FIRST) - 20);
    b
}

/// RM section 17.4: the reset values, and that only the bits it has change.
/// Puya's example LCD_Display sets the reserved ones of LCD_POEN0 and
/// LCD_POEN1.
#[test]
fn the_registers_keep_what_is_written() {
    let mut b = bench();
    for register in F031_REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, read) in [
        (reg::POEN0, 0xFFFF_FF00, 0x0FFF_FF00),
        (reg::POEN0, 0, 0x0FFF_C000),
        (reg::POEN1, 0xFFFF_F0FF, 0x10FF),
        (reg::POEN1, 0, 0x100F),
        (reg::RAM0 + 12, u32::MAX, u32::MAX),
        (reg::RAM0 + 16, 0xFFFF, 0xFFFF),
    ] {
        b.set(offset, value);
        assert_eq!(b.read(offset), read, "{offset:#x}");
    }
    assert!(b.refused(reg::RAM0 + 16, 1 << 16).contains("a reserved bit of an LCD_RAMx"));
    assert!(b.refused(reg::RAM0 + 20, 0).contains("0x28"));
}

/// The COM and the SEG of each dot that is lit with the bits of `ram` set, as
/// the SEG's pin has 0 V in the first half of the COM's slot. Every pin that
/// `duty` has is enabled.
#[track_caller]
fn lit(mode: u32, duty: u32, ram: &[(u32, u32)]) -> Vec<(usize, usize)> {
    let coms = coms(duty).unwrap();
    let mut b = bench();
    b.set(reg::CR1, mode).set(reg::POEN0, 0).set(reg::POEN1, 0xF00 & 0xF00 << coms.min(4));
    for &(word, bits) in ram {
        b.set(reg::RAM0 + 4 * word, bits);
    }
    b.set(reg::CR0, HIGH | duty | FAST | EN);
    let segs = SEG_PINS.len() - coms.saturating_sub(4);
    let mut lit = Vec::new();
    for com in 0..coms {
        b.at(half_at(2 * com as u64, 32) + 2);
        let at_0 = (0..segs).filter(|&seg| volts(&b, SEG_PINS[seg]) == Some(0.0));
        lit.extend(at_0.map(|seg| (com, seg)));
    }
    lit
}

/// RM section 17.3.4, mode 1: "when COM0 is active, ram0 bit0 to 17 of the
/// LCDRAM are read together and assigned to SEG0 to SEG17 respectively; When
/// COM1 is active, the LCDRAM ram0 bit 18-31 and ram1 bit 0-3".
#[test]
fn in_mode_1_the_segs_of_a_com_follow_those_of_the_com_before() {
    for seg in 0..18 {
        assert_eq!(lit(MODE, HALF, &[(0, 1 << seg)]), [(0, seg)]);
        let bit = 18 + seg as u32;
        assert_eq!(lit(MODE, HALF, &[(bit / 32, 1 << (bit % 32))]), [(1, seg)]);
    }
    // The 144 bits of eight COMs fill "all bits of LCDRAM00 to LCDRAM03 and
    // bits 0 to 15 of LCDRAM04".
    assert_eq!(lit(MODE, EIGHTH, &[(4, 1 << 11)]), [(7, 13)]);
}

/// RM section 17.3.4, mode 0: "when COM0 is active, ram0-3 bit0, 8, 16, 24 and
/// ram4 bit0, 8 of the LCDRAM are read together and assigned to SEG0 to
/// SEG17".
#[test]
fn in_mode_0_a_byte_has_the_coms_of_one_seg() {
    for seg in 0..18 {
        for com in [0, 3] {
            let bit = seg % 4 * 8 + com;
            assert_eq!(lit(0, QUARTER, &[(seg / 4, 1 << bit)]), [(com as usize, seg as usize)]);
        }
    }
    assert_eq!(lit(0, EIGHTH, &[(3, 1 << 15)]), [(7, 13)]);
}

/// RM section 17.4.5: "SEG14 ~ 17/COM7 ~ 4", by DUTY. Section 17.3.4 has 16
/// SEGs at 1/6 duty and 14 at 1/8. DS table 3-2 has COM0 to COM3 on PA9 to
/// PA12.
#[test]
fn duty_makes_coms_of_the_last_segs() {
    const COMS: [&str; 8] = ["PA9", "PA10", "PA11", "PA12", "PA15", "PB3", "PB4", "PB5"];
    for (duty, coms) in [(QUARTER, 4), (SIXTH, 6), (EIGHTH, 8)] {
        let mut b = bench();
        b.set(reg::POEN1, 0).set(reg::CR0, HIGH | duty | FAST | EN);
        for com in 0..coms {
            b.at(half_at(2 * com as u64, 32) + 2);
            // Dark SEGs have 2 V in the first half of a slot.
            for (index, pin) in COMS.iter().enumerate() {
                let expected = match index {
                    index if index == com => 3.0,
                    index if index < coms => 1.0,
                    _ => 2.0,
                };
                let volts = volts(&b, pin).unwrap();
                assert!((volts - expected).abs() < 1e-6, "{pin} in slot {com}: {volts} V");
            }
        }
    }
}

/// RM sections 17.4.4 and 17.4.5: which bit is for which pin.
#[test]
fn each_pin_has_its_bit_in_poen0_or_poen1() {
    let segs = SEG_PINS.iter().enumerate().map(|(seg, &pin)| {
        (pin, if seg < 14 { (reg::POEN0, seg) } else { (reg::POEN1, 21 - seg) })
    });
    let coms = ["PA9", "PA10", "PA11", "PA12"].into_iter().zip((8..).map(|bit| (reg::POEN1, bit)));
    let pins: Vec<_> = segs.chain(coms).collect();
    for &(enabled, (offset, bit)) in &pins {
        let mut b = bench();
        b.set(offset, !(1 << bit)).set(reg::CR0, HIGH | QUARTER | FAST | EN);
        b.at(half_at(0, 32) + 2);
        for &(pin, _) in &pins {
            assert_eq!(volts(&b, pin).is_some(), pin == enabled, "{pin} with {enabled} enabled");
        }
    }
}

/// RM section 17.3.1: "it must be configured in analog mode in the GPIO
/// register, and it is necessary to enable the PAD mapped by the LCD in the
/// SYSCFG.P*_ANA2EN register."
#[test]
fn a_pin_that_is_not_connected_is_a_fault() {
    let fault = |address: u32, value: u32| {
        let mut b = bench();
        b.set(reg::POEN1, 0xEFF);
        b.mcu.write(address, Size::Word, value).unwrap();
        b.set(reg::CR0, HIGH | STATIC | FAST | EN);
        let time = b.mcu.time_of_cycle(half_at(0, 32) + 2);
        b.mcu.advance_to(time).map_err(|fault| fault.to_string())
    };
    let text = fault(ANA2EN, 0xFFFF & !(1 << 9)).unwrap_err();
    assert!(text.contains("Px_ANA2EN is clear"), "{text}");
    // GPIOA_MODER, with PA9 as an input.
    let text = fault(0x5000_0000, 0xEBFF_FFFF & !(0b11 << 18)).unwrap_err();
    assert!(text.contains("not in analog mode"), "{text}");
    assert!(fault(ANA2EN, 1 << 9).is_ok(), "the others are not enabled");
}

/// RM table 17-1.
#[test]
fn contrast_lowers_the_voltage() {
    for (bias, contrast, expected) in
        [(0, 0, 3.0), (0, 1, 2.82), (0, 15, 1.65), (BIAS, 1, 2.76), (BIAS, 15, 1.35)]
    {
        let mut b = bench();
        b.set(reg::POEN1, 0xEFF);
        b.set(reg::CR0, HIGH | HALF | bias | contrast << 12 | FAST | EN).at(half_at(0, 32) + 2);
        let highest = volts(&b, "PA9").unwrap();
        assert!((highest - expected).abs() < 1e-4, "{highest} V, not {expected} V");
    }
}

/// AN1038 V1.6 section 4: "2 pclk + 1 lcd clk" between two writes of a
/// register, as for the PY32F040. RM section 17.4.7 has two LCD clocks.
#[test]
fn writing_a_ram_register_again_too_soon_is_a_finding() {
    for (cycles, expected) in [(240, 1), (250, 0)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(reg::CR0, HIGH | STATIC | FAST | EN);
        let now = b.mcu.cycles();
        b.set(reg::RAM0, 1).at(now + cycles).set(reg::RAM0, 2);
        assert_eq!(b.mcu.sim.findings().len(), expected, "after {cycles}");
    }
}

/// RM section 17.2: "LCD controller can display in run, Sleep, Stop modes."
/// Table 6-2 has it as not available in Stop mode. AN1038 V1.6 section 4 has a
/// wait of two LCD clocks from a write of the display RAM to Stop mode.
#[test]
fn the_display_goes_on_in_stop_mode() {
    for (write, findings) in [(false, 0), (true, 1)] {
        let mut b = bench();
        stop_load(&mut b);
        set_up(&mut b);
        b.set(reg::POEN1, 0xEFF).set(reg::CR0, HIGH | STATIC | FAST | EN);
        if write {
            b.set(reg::RAM0, 1);
        }
        let start = b.mcu.cycles();
        for half in 0..8 {
            b.mcu.advance_to(b.mcu.time_of_cycle(lsi_edge(start, half * 32) + 100)).unwrap();
            let expected = if half % 2 == 0 { 3.0 } else { 0.0 };
            assert_eq!(volts(&b, "PA9"), Some(expected), "half {half}");
        }
        assert_eq!(b.mcu.sim.findings().len(), findings);
    }
}
