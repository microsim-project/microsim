//! OSCCAL and what the RC oscillator times.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::{Rate, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::device::Device;
use crate::testing::{Board, build_for, in_peripheral, in_u1};
use crate::{
    atmega16u2, atmega32u4, atmega168p, atmega328p, atmega2560, attiny13a, attiny24a, attiny25,
    attiny43u, attiny44a, attiny45, attiny48, attiny84a, attiny85, attiny88, attiny261a, attiny441,
    attiny461a, attiny828, attiny841, attiny861a, attiny1634, attiny2313a, attiny4313,
};

/// OSCCAL in data memory on the ATmegas and on the ATtinys.
const MEGA: u16 = 0x66;
const TINY: u16 = 0x51;

/// Run a program on `board`, until it halts.
fn run(board: Board, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut mcu = build_for(board, |a| {
        program(a);
        a.halt();
    });
    mcu.sim.allow(FindingKind::ClockStep);
    mcu.sim.allow(FindingKind::SpeedGrade);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    mcu
}

/// A `device` at the nominal frequency of its RC oscillator, with the
/// calibration byte `calibration`.
fn undivided(device: &'static Device, calibration: u8) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up().calibration(calibration)
}

/// Write `value` to the register at `addr`, with r16.
fn store(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn hz(mcu: &Standalone) -> u64 {
    mcu.chip.clock().hz()
}

fn found(mcu: &Standalone, kind: FindingKind) -> usize {
    mcu.sim.findings().iter().filter(|finding| finding.kind == kind).count()
}

/// How `device`'s typical frequency changes from the first value of OSCCAL to
/// the second.
fn factor(device: &'static Device, from: u8, to: u8) -> f64 {
    let typical = |value| typical_hz(device.clocks.rc_by_osccal, value).unwrap() as f64;
    typical(to) / typical(from)
}

#[test]
fn between_two_points_the_curve_is_a_line() {
    let curve = [(0, 1_000), (10, 2_000), (11, 500)];
    let at = |osccal| typical_hz(&curve, osccal);
    assert_eq!([0, 5, 10, 11].map(at), [1_000, 1_500, 2_000, 500].map(Some));
    assert_eq!(at(12), None);
    assert_eq!(typical_hz(&[], 0), None);
}

/// DS40002061B section 9.12.1: "a setting of OSCCAL = 0x7F gives a higher
/// frequency than OSCCAL = 0x80", and in each range 0x00 "gives the lowest
/// frequency in that range, and a setting of 0x7F gives the highest". The other
/// datasheets have the same, but for those of the next tests.
#[test]
fn in_each_of_the_two_ranges_a_higher_value_gives_a_higher_frequency() {
    for device in [
        atmega328p::device(),
        atmega168p::device(),
        atmega2560::device(),
        atmega16u2::device(),
        attiny24a::device(),
        attiny44a::device(),
        attiny25::device(),
        attiny45::device(),
        attiny85::device(),
    ] {
        for value in (0..0xFF).filter(|&value| value != 0x7F) {
            assert!(factor(device, value, value + 1) > 1.0, "{} at {value:#x}", device.name);
        }
        assert!(factor(device, 0x7F, 0x80) < 1.0, "{}", device.name);
    }
}

/// Figure 21-164 of DS40002269A shows the ATtiny84A's frequency rise all the
/// way. Its section 6.5.1, for all three chips, has 0x7F give "a higher
/// frequency than OSCCAL = 0x80".
#[test]
fn the_attiny84as_frequency_rises_over_both_ranges() {
    assert!(factor(attiny84a::device(), 0x7F, 0x80) > 1.0);
}

/// Figure 21-52 of doc8048C shows the ATtiny43U's frequency rise all the way.
/// Its section 6.5.1 has 0x7F give "a higher frequency than OSCCAL = 0x80".
#[test]
fn the_attiny43us_frequency_rises_over_both_ranges() {
    for value in 0..0xFF {
        assert!(factor(attiny43u::device(), value, value + 1) > 1.0, "{value:#x}");
    }
}

/// Doc8008H section 6.6.1: "A setting of 0x00 gives the lowest frequency and a
/// setting of 0xFF gives the highest frequency", as in figures 23-57 and
/// 23-114.
#[test]
fn the_attiny48s_and_attiny88s_frequencies_rise_all_the_way() {
    for device in [attiny48::device(), attiny88::device()] {
        for value in 0..0xFF {
            assert!(factor(device, value, value + 1) > 1.0, "{} at {value:#x}", device.name);
        }
    }
}

/// Doc8197C section 6.5.1: "A setting of 0x00 gives the lowest frequency, and a
/// setting of 0xFF gives the highest", as in figures 20-51, 20-102 and 20-153.
#[test]
fn the_frequencies_of_the_attiny261a_family_rise_all_the_way() {
    for device in [attiny261a::device(), attiny461a::device(), attiny861a::device()] {
        for value in 0..0xFF {
            assert!(factor(device, value, value + 1) > 1.0, "{} at {value:#x}", device.name);
        }
    }
}

/// Doc8495H section 6.6.3: "The lowest oscillator frequency is reached by
/// programming these bits to zero. Increasing the register value increases the
/// oscillator frequency", as in figures 26-77 and 26-169.
#[test]
fn the_attiny441s_and_attiny841s_frequencies_rise_all_the_way() {
    for device in [attiny441::device(), attiny841::device()] {
        for value in 0..0xFF {
            assert!(factor(device, value, value + 1) > 1.0, "{} at {value:#x}", device.name);
        }
    }
}

/// Doc8303H section 6.5.3: "The lowest oscillator frequency is reached by
/// programming these bits to zero. Increasing the register value increases the
/// oscillator frequency", as in figure 26-63.
#[test]
fn the_attiny1634s_frequency_rises_all_the_way() {
    for value in 0..0xFF {
        assert!(factor(attiny1634::device(), value, value + 1) > 1.0, "{value:#x}");
    }
}

/// Doc8371A section 6.6.2: "The lowest oscillator frequency is reached by
/// programming these bits to zero. Increasing the register value increases the
/// oscillator frequency", as in figure 182.
#[test]
fn the_attiny828s_frequency_rises_all_the_way() {
    for value in 0..0xFF {
        assert!(factor(attiny828::device(), value, value + 1) > 1.0, "{value:#x}");
    }
}

/// Atmel-7766J section 6.5.1: "The calibration range is ±40% and linear
/// (calibration step ~0.4%)."
#[test]
fn the_atmega32u4s_frequency_is_linear_in_osccal() {
    for value in 0x40..=0xF0 {
        let step = factor(atmega32u4::device(), 0x7F, value + 1)
            - factor(atmega32u4::device(), 0x7F, value);
        assert!((0.0..0.006).contains(&step), "{value:#x}: {step}");
    }
    assert!((factor(atmega32u4::device(), 0x7F, 0) - 0.6).abs() < 0.2);
}

/// Doc2586Q table 6-14, DS40002307A table 6-7: with respect to the nominal
/// frequency, 50 % to 100 % at 0x00, 75 % to 150 % at 0x3F and 100 % to 200 %
/// at 0x7F.
#[test]
fn the_typical_curves_are_within_the_ranges_of_the_tables() {
    for (device, nominal) in [(attiny85::device(), 8e6), (attiny13a::device(), 9.6e6)] {
        // The ATtiny13A's figure 19-61 has 4.4 MHz at 0x00, where its table has
        // 4.8 MHz as the lowest typical one.
        let lowest = if nominal == 8e6 { 0.5 } else { 0.45 };
        for (osccal, range) in [(0x00, lowest..1.0), (0x3F, 0.55..1.5), (0x7F, 1.0..2.0)] {
            let part = typical_hz(device.clocks.rc_by_osccal, osccal).unwrap() as f64 / nominal;
            assert!(range.contains(&part), "{} at {osccal:#x}: {part}", device.name);
        }
    }
}

/// DS40002061B section 9.12.1: "The application software can write this
/// register to change the oscillator frequency." The frequency at the
/// calibration byte is the chip's own, and changes as the curve does.
#[test]
fn a_write_of_osccal_changes_the_clock_as_the_typical_curve_does() {
    let device = atmega328p::device();
    for (calibration, value) in [(0x60, 0x62), (0x60, 0x40), (0xA0, 0xB0), (0xA0, 0x60)] {
        let mcu = run(undivided(device, calibration), |a| store(a, MEGA, value));
        let expected = 8e6 * factor(device, calibration, value);
        assert!((hz(&mcu) as f64 - expected).abs() < 2.0, "{} for {expected}", hz(&mcu));
    }
}

/// The parameter fRC is the frequency at the calibration byte.
#[test]
fn a_slow_chip_can_be_trimmed_to_its_nominal_frequency() {
    let device = attiny85::device();
    let slow =
        undivided(device, 0x60).param("fRC", microsim_core::units::Frequency::from_hz(7_600_000));
    let mcu = run(slow.unwrap(), |a| store(a, TINY, 0x68));
    let expected = 7.6e6 * factor(device, 0x60, 0x68);
    assert!((hz(&mcu) as f64 - expected).abs() < 2.0);
    assert!((7.9e6..8.2e6).contains(&expected), "{expected}");
}

/// The cycle of the write is the last at the old frequency, as with CLKPR. The
/// datasheets do not say.
#[test]
fn the_frequency_changes_from_the_edge_after_the_write() {
    let device = atmega328p::device();
    let mcu = run(undivided(device, 0x60), |a| store(a, MEGA, 0x40));
    let clock = mcu.chip.clock();
    let period = |edge| clock.time_of_edge(edge + 1) - clock.time_of_edge(edge);
    // LDI takes a cycle and STS two, so the write is at edge 3 or before.
    let changes: Vec<u64> = (0..6).filter(|&edge| period(edge) == Time::from_ns(125)).collect();
    assert_eq!(changes, (0..changes.len() as u64).collect::<Vec<_>>());
    assert!((2..=4).contains(&changes.len()), "{changes:?}");
}

#[test]
fn the_prescaler_divides_the_trimmed_frequency() {
    let device = atmega328p::device();
    let board = Board::new(device).skip_start_up().calibration(0x60);
    let mcu = run(board, |a| store(a, MEGA, 0x70));
    let expected = 1e6 * factor(device, 0x60, 0x70);
    assert!((hz(&mcu) as f64 - expected).abs() < 2.0);
}

#[test]
fn a_reset_loads_the_calibration_byte_again() {
    let mut mcu = run(undivided(atmega328p::device(), 0x60), |a| store(a, MEGA, 0x40));
    assert_ne!(hz(&mcu), 8_000_000);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.read(u32::from(MEGA), Size::Byte), Ok(0x60));
    assert_eq!(hz(&mcu), 8_000_000);
}

/// Writing the calibration byte back gives the calibrated frequency again.
#[test]
fn osccal_reads_back_and_can_go_back() {
    let mcu = run(undivided(atmega328p::device(), 0x60), |a| {
        store(a, MEGA, 0x62);
        a.lds(20, MEGA);
        store(a, MEGA, 0x60);
        a.lds(21, MEGA);
    });
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x62, 0x60));
    assert_eq!(hz(&mcu), 8_000_000);
}

/// DS40002307A section 6.4.1, doc8246B section 6.5.1: "This bit is reserved bit
/// ... and it will always read zero."
#[test]
fn a_seven_bit_osccal_has_no_cal7() {
    for device in [attiny13a::device(), attiny2313a::device(), attiny4313::device()] {
        let mcu = run(undivided(device, 0x40), |a| {
            store(a, TINY, 0xC1);
            a.lds(20, TINY);
        });
        assert_eq!(mcu.cpu.r[20], 0x41, "{}", device.name);
    }
}

/// DS40002307A section 6.2.2: "the only difference between 4.8 MHz and 9.6 MHz
/// mode is an internal clock divider."
#[test]
fn the_divided_oscillator_follows_osccal_too() {
    for (device, cksel, nominal) in
        [(attiny13a::device(), 0b01, 4.8e6), (attiny4313::device(), 0b0010, 4e6)]
    {
        let board = undivided(device, 0x40).fuse("CKSEL", cksel);
        let mcu = run(board, |a| store(a, TINY, 0x44));
        let expected = nominal * factor(device, 0x40, 0x44);
        assert!((hz(&mcu) as f64 - expected).abs() < 2.0, "{}: {}", device.name, hz(&mcu));
    }
}

/// The CPU on a crystal keeps its clock, while OSCCAL trims the oscillator.
#[test]
fn osccal_leaves_the_clock_of_a_crystal_alone() {
    let board = crate::testing::crystal(16_000_000).calibration(0x60);
    let mcu = run(board, |a| store(a, MEGA, 0x20));
    assert_eq!(hz(&mcu), 16_000_000);
    assert_eq!(found(&mcu, FindingKind::ClockStep), 0);
}

/// Doc2586Q section 6.5.1: "A variation in frequency of more than 2% from one
/// cycle to the next can lead to unpredicatble behavior."
#[test]
fn a_step_of_more_than_2_percent_is_a_finding() {
    let steps = |values: &[u8]| {
        let mcu = run(undivided(attiny85::device(), 0x60), |a| {
            for &value in values {
                store(a, TINY, value);
            }
        });
        found(&mcu, FindingKind::ClockStep)
    };
    assert!(factor(attiny85::device(), 0x60, 0x62) < 1.02);
    assert!(factor(attiny85::device(), 0x60, 0x63) > 1.02);
    assert_eq!(steps(&[0x61, 0x62, 0x63, 0x64, 0x63]), 0);
    assert_eq!(steps(&[0x63]), 1);
    assert_eq!(steps(&[0x20, 0x60]), 2);
}

/// Doc2586Q table 21-3 and figure 21-1: 10 MHz at 2.7 V. What counts is the
/// frequency that firmware trims the oscillator to.
#[test]
fn a_trimmed_clock_is_too_fast_for_a_low_supply() {
    let findings = |value| {
        let board = undivided(attiny85::device(), 0xA0);
        let mut mcu = build_for(board, |a| {
            store(a, TINY, value);
            a.halt();
        });
        mcu.volts_set(2.7);
        mcu.sim.allow(FindingKind::ClockStep);
        mcu.sim.allow(FindingKind::SpeedGrade);
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        found(&mcu, FindingKind::SpeedGrade)
    };
    assert_eq!(findings(0xA8), 0);
    assert_eq!(findings(0xF0), 1);
}

/// Start an atomic write of the EEPROM on an ATmega328P, with OSCCAL at
/// `before`, write `during` to it `delay` loops into the write, and wait for
/// its end: how long that took.
fn eeprom_write(before: u8, during: Option<u8>) -> (Time, Standalone) {
    const EECR: u16 = 0x1F;
    let mut mcu = build_for(undivided(atmega328p::device(), 0x60), |a| {
        store(a, MEGA, before);
        store(a, 0x41, 0);
        store(a, 0x42, 0);
        store(a, 0x40, 0x5A);
        a.sbi(EECR, 2).sbi(EECR, 1);
        if let Some(value) = during {
            store(a, MEGA, value);
        }
        let wait = a.here();
        // SBIC, which skips the jump back once EEPE is clear.
        a.word(0x9900 | EECR << 3 | 1).rjmp(wait).halt();
    });
    mcu.sim.allow(FindingKind::ClockStep);
    mcu.sim.allow(FindingKind::ClockFrequency);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    (mcu.sim.now(), mcu)
}

/// DS40002061B section 9.12.1: "this oscillator is used to time EEPROM and
/// Flash write accesses, and these write times will be affected accordingly."
#[test]
fn an_eeprom_write_takes_as_long_as_the_trimmed_oscillator_has_it() {
    let us = |time: Time| time.as_ps() as f64 / 1e6;
    let calibrated = us(eeprom_write(0x60, None).0);
    let slower = factor(atmega328p::device(), 0x60, 0x20);
    assert!(slower < 0.7);
    for (before, during) in [(0x20, None), (0x60, Some(0x20))] {
        let slow = us(eeprom_write(before, during).0);
        assert!((slow * slower - calibrated).abs() < 10.0, "{slow} against {calibrated}");
    }
}

/// DS40002061B section 9.12.1: "If the EEPROM or Flash are written, do not
/// calibrate to more than 8.8MHz. Otherwise, the EEPROM or Flash write may
/// fail."
#[test]
fn an_eeprom_write_above_8_8_mhz_is_a_finding() {
    let device = atmega328p::device();
    let fastest = (0x60..0x80).rfind(|&value| 8.0 * factor(device, 0x60, value) <= 8.8).unwrap();
    let findings = |value| found(&eeprom_write(value, None).1, FindingKind::ClockFrequency);
    assert_eq!(findings(fastest), 0);
    assert_eq!(findings(fastest + 1), 1);
}

/// A page erase on an ATtiny85 with OSCCAL at `value`, which halts the CPU
/// until it is over (doc2586Q section 19.2): how long that took.
fn page_erase(value: u8) -> (Time, Standalone) {
    const SPMCSR: u16 = 0x37;
    let board = undivided(attiny85::device(), 0x60).param("tSPM", Time::from_ms(4));
    let board = board.unwrap().program("SELFPRGEN");
    let mut mcu = build_for(board, |a| {
        store(a, TINY, value);
        a.ldi(30, 0).ldi(31, 4).ldi(16, 0b11).out(SPMCSR, 16);
        // SPM.
        a.word(0x95E8).halt();
    });
    mcu.sim.allow(FindingKind::ClockStep);
    mcu.sim.allow(FindingKind::ClockFrequency);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    (mcu.sim.now(), mcu)
}

/// Doc2586Q section 6.5.1 has the flash and the EEPROM alike: "this oscillator
/// is used to time EEPROM and Flash write accesses", and not above 8.8 MHz.
#[test]
fn a_page_erase_takes_as_long_as_the_trimmed_oscillator_has_it() {
    let device = attiny85::device();
    let us = |time: Time| time.as_ps() as f64 / 1e6;
    for value in [0x60, 0x20] {
        let (time, mcu) = page_erase(value);
        let expected = 4_000.0 / factor(device, 0x60, value);
        assert!((us(time) - expected).abs() < 10.0, "{time:?} for {expected}");
        assert_eq!(found(&mcu, FindingKind::ClockFrequency), 0);
    }
    assert_eq!(found(&page_erase(0x7F).1, FindingKind::ClockFrequency), 1);
}

/// The model times a write by the system clock's edges, which on a crystal do
/// not follow OSCCAL.
#[test]
fn a_change_of_osccal_during_a_write_beside_a_crystal_is_unmodelled() {
    let mut mcu = build_for(crate::testing::crystal(16_000_000).calibration(0x60), |a| {
        for addr in [0x40, 0x41, 0x42] {
            store(a, addr, 0);
        }
        a.sbi(0x1F, 2).sbi(0x1F, 1);
        store(a, MEGA, 0x61);
    });
    let what = "a change of OSCCAL during a write of the EEPROM or the flash, with another \
                system clock than the RC oscillator";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.run(100), Err(in_u1(atmega328p::PART, fault)));
}

#[test]
fn programming_counts_what_each_frequency_adds() {
    let ms = |ms: u64| Time::from_ps(ms * 1_000_000_000);
    let trim = |hz| Trim { calibrated_hz: 8, hz, nominal_hz: 8 };
    let mut write = Programming::new(ms(1), ms(4), trim(8));
    assert_eq!(write.end(), ms(5));
    // After 2 ms half is done, and the rest takes twice as long.
    write.follow(ms(3), trim(4));
    assert_eq!(write.end(), ms(7));
    write.follow(ms(5), trim(8));
    assert_eq!(write.end(), ms(6));
}

/// Which leaves its frequency at any other value unknown.
#[test]
fn a_write_of_osccal_without_a_calibration_byte_faults() {
    let board = Board::new(atmega328p::device()).unprogram("CKDIV8").skip_start_up();
    let mut mcu = build_for(board, |a| {
        store(a, MEGA, 0x60);
    });
    let what = "a write of OSCCAL on a chip that was given no calibration byte \
                (Config::calibration)";
    let fault: ComponentFault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.run(100), Err(in_u1(atmega328p::PART, fault)));
}

/// RCFREQ keeps an eighth of the frequency: Atmel-7766J section 6.5.2, "the
/// OSCCAL value has the same effect on both 8MHz and 1MHz output modes".
#[test]
fn osccal_has_the_same_effect_with_rcfreq() {
    const RCCTRL: u16 = 0x67;
    let device = atmega32u4::device();
    let board = undivided(device, 0x7F).fuse("CKSEL", 0b0010);
    let mcu = run(board, |a| {
        store(a, RCCTRL, 1);
        store(a, MEGA, 0x90);
    });
    let expected = 1e6 * factor(device, 0x7F, 0x90);
    assert!((hz(&mcu) as f64 - expected).abs() < 2.0, "{}", hz(&mcu));
}

/// Doc2586Q section 6.1.5: "adjusting the RC oscillator via OSCCAL register
/// will adjust the fast peripheral clock at the same time". The system clock is
/// a quarter of the PLL's output: 16.5 MHz, as software USB has it.
#[test]
fn the_attiny85s_pll_follows_osccal_as_the_system_clock() {
    let device = attiny85::device();
    let board = undivided(device, 0x60).fuse("CKSEL", 0b0001);
    let mcu = run(board, |a| {
        store(a, TINY, 0x62);
        store(a, TINY, 0x64);
        store(a, TINY, 0x65);
    });
    let expected = 16e6 * factor(device, 0x60, 0x65);
    assert!((hz(&mcu) as f64 - expected).abs() < 4.0, "{}", hz(&mcu));
    assert!((16.4e6..16.8e6).contains(&expected), "{expected}");
    assert_eq!(found(&mcu, FindingKind::ClockStep), 0);
}

/// Section 6.1.5: "the fast peripheral clock frequency saturates at 85 MHz
/// (worst case)", and the PLL "is not locked any longer with the RC oscillator
/// clock".
#[test]
fn the_attiny85s_pll_above_85_mhz_is_undefined() {
    let board = undivided(attiny85::device(), 0x60).fuse("CKSEL", 0b0001);
    let mut mcu = build_for(board, |a| store(a, TINY, 0xE0));
    mcu.sim.allow(FindingKind::ClockStep);
    let what = "the PLL above 85 MHz, where it does not follow the RC oscillator (OSCCAL)";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_u1(attiny85::PART, fault)));
}

/// The PLL on the RC oscillator, beside a system clock from a crystal.
#[test]
fn a_change_of_osccal_with_the_attiny85s_pll_beside_a_crystal_is_unmodelled() {
    let board = undivided(attiny85::device(), 0x60).crystal(8_000_000).fuse("CKSEL", 0b1111);
    let mut mcu = build_for(board, |a| {
        store(a, 0x47, 1 << 1);
        store(a, TINY, 0x61);
    });
    let what = "a change of OSCCAL while the PLL runs beside another system clock";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.run(100), Err(in_u1(attiny85::PART, fault)));
}

/// Atmel-7766J section 6.6: PINMUX has the PLL run on the RC oscillator.
#[test]
fn a_change_of_osccal_with_the_atmega32u4s_pll_on_it_is_unmodelled() {
    let mut mcu = build_for(undivided(atmega32u4::device(), 0x7F).fuse("CKSEL", 0b0010), |a| {
        // PLLFRQ with PINMUX and 48 MHz, and PLLCSR with PLLE.
        store(a, 0x52, 1 << 7 | 0b0100);
        store(a, 0x49, 1 << 1);
        store(a, MEGA, 0x80);
    });
    let what = "a change of OSCCAL while the PLL runs on the RC oscillator";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.run(100), Err(in_u1(atmega32u4::PART, fault)));
}

#[test]
fn a_chip_without_the_curve_has_no_trimmed_frequency() {
    let rate = Rate::from(8_000_000);
    let rc = RcOscillator { rate, curve: &[], bits: 0xFF, is_system_clock: true };
    assert_eq!(rc.trimmed(0x60, 0x61), None);
}
