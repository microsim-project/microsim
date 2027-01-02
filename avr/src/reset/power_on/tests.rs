//! The power-on reset, by the chip's supply: DS40002061B section 11.3.

use microsim_asm::avr_asm;
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Sim;
use microsim_core::units::Voltage;
use microsim_loader::Segment;

use super::*;
use crate::atmega328p::{self, Standalone, Stop};
use crate::chip::{Config, Mcu};
use crate::device::Device;
use crate::system::{MCUSR, MCUSR_BORF, MCUSR_EXTRF, MCUSR_PORF};
use crate::testing::{Board, elf_load_for};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560};

/// Counts its runs in SRAM at 0x0200, and spins.
const COUNTS: &[u8] = avr_asm!(
    "
        lds r16, 0x0200
        inc r16
        sts 0x0200, r16
    spin:
        rjmp spin
    "
);

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// `device` with every parameter typical and the brown-out detector off, on
/// its RC oscillator at 8 MHz with a start-up time of 19 CK. A chip with an HWB
/// pin leaves it alone.
fn board(device: &'static Device) -> Board {
    let board = Board::new(device).params(Param::Typical).unprogram("CKDIV8");
    let has_hwb = crate::fuses::find(device, "HWBE").is_some();
    let board = if has_hwb { board.unprogram("HWBE") } else { board };
    board.fuse("CKSEL", 0b0010).fuse("SUT", 0b00).fuse("BODLEVEL", 0b111)
}

/// The chip of `board` with [`COUNTS`], which may run on too low a supply.
fn chip(board: Board) -> Standalone {
    let mut mcu = elf_load_for(board, COUNTS);
    for kind in [
        FindingKind::SupplyRange,
        FindingKind::SpeedGrade,
        FindingKind::UnknownInput,
        FindingKind::Unpowered,
    ] {
        mcu.sim.allow(kind);
    }
    mcu
}

/// Put `mcu` on `volts` and run it for `time`. Whether it is held in reset
/// then.
fn held_at(mcu: &mut Standalone, volts: f64, time: Time) -> bool {
    mcu.volts_set(volts);
    let end = mcu.sim.now() + time;
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    mcu.chip.held_in_reset()
}

/// How often [`COUNTS`] has started, and MCUSR.
fn runs(mcu: &mut Standalone) -> (u8, u8) {
    let mcusr = mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8;
    (mcu.mem.peek(0x0200).unwrap(), mcusr)
}

/// VPOT is 1.4 V as VCC rises and 1.3 V as it falls, typically: DS40002061B
/// table 29-11, DS40002065A table 29-3, DS40002211A table 31-5, Atmel-7766J
/// table 29-3 and Atmel-7799E table 26-3.
#[test]
fn a_chip_is_in_reset_while_vcc_is_below_vpot() {
    for device in [
        atmega328p::device(),
        atmega168p::device(),
        atmega2560::device(),
        atmega32u4::device(),
        atmega16u2::device(),
    ] {
        let mut mcu = chip(board(device));
        let name = &device.name;
        assert!(held_at(&mut mcu, 1.0, us(50)), "{name}");
        assert!(held_at(&mut mcu, 1.39, us(50)), "{name}");
        assert_eq!(runs(&mut mcu), (0, MCUSR_PORF), "{name}");
        assert!(!held_at(&mut mcu, 1.41, us(50)), "{name}");
        assert!(!held_at(&mut mcu, 1.31, us(50)), "{name}");
        assert_eq!(runs(&mut mcu), (1, MCUSR_PORF), "{name}");
        assert!(held_at(&mut mcu, 1.29, us(50)), "{name}");
        assert!(held_at(&mut mcu, 1.39, us(50)), "{name}");
        assert!(!held_at(&mut mcu, 5.0, us(50)), "{name}");
        assert_eq!(runs(&mut mcu), (2, MCUSR_PORF), "{name}");
    }
}

/// The same tables: VPOT is 1.1 to 1.6 V as VCC rises, and 0.6 to 1.6 V as it
/// falls, on the ATmega328P.
#[test]
fn vpot_is_between_the_datasheets_limits() {
    for (param, falling, rising) in [(Param::Minimum, 0.6, 1.1), (Param::Maximum, 1.6, 1.6)] {
        let mut mcu = chip(board(atmega328p::device()).params(param));
        assert!(held_at(&mut mcu, rising - 0.01, us(50)));
        assert!(!held_at(&mut mcu, rising, us(50)));
        assert!(!held_at(&mut mcu, falling, us(50)));
        assert!(held_at(&mut mcu, falling - 0.01, us(50)));
    }
}

/// Each of the two is chosen by itself, and the one for the fall is no higher
/// than the one for the rise.
#[test]
fn vpot_for_the_fall_is_no_higher_than_for_the_rise() {
    let board = board(atmega328p::device());
    let board = board.param("VPOT(falling)", Voltage::from_mv(1600)).unwrap();
    let mut mcu = chip(board.param("VPOT(rising)", Voltage::from_mv(1200)).unwrap());
    assert!(!held_at(&mut mcu, 1.21, us(50)));
    assert_eq!(runs(&mut mcu).0, 1);
}

/// DS40002061B section 11.3: "The RESET signal is activated again, without any
/// delay, when VCC decreases below the detection level." The shortest drop
/// resets the chip, also one between two cycles.
#[test]
fn a_drop_below_vpot_resets_the_chip_without_delay() {
    let mut mcu = chip(board(atmega328p::device()));
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert!(held_at(&mut mcu, 1.0, Time::from_ns(125)));
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert_eq!(runs(&mut mcu), (2, MCUSR_PORF));
    held_at(&mut mcu, 5.0, Time::from_ns(20));
    held_at(&mut mcu, 1.0, Time::from_ns(20));
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert_eq!(runs(&mut mcu), (3, MCUSR_PORF));
}

/// DS40002061B section 11.3: "Reaching the Power-on Reset threshold voltage
/// invokes the delay counter". DS80000855C section 3.1.4: SUT 01 is 19 CK and
/// 512 cycles of the watchdog oscillator at 128 kHz.
#[test]
fn the_start_up_time_counts_from_vpot() {
    let mut mcu = chip(board(atmega328p::device()).fuse("SUT", 0b01));
    let start_up = Time::from_ms(4) + Time::from_ns(19 * 125);
    for _ in 0..2 {
        assert!(held_at(&mut mcu, 1.0, Time::from_ms(20)));
        assert!(held_at(&mut mcu, 5.0, start_up - Time::from_ns(1)));
        assert!(!held_at(&mut mcu, 5.0, Time::from_ns(1)));
    }
}

/// DS40002061B section 11.9.1: a power-on reset sets PORF, and resets the other
/// flags.
#[test]
fn a_drop_below_vpot_clears_the_other_reset_flags() {
    let mut mcu = chip(board(atmega328p::device()));
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    mcu.reset(Reset::External).unwrap();
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert_eq!(runs(&mut mcu).1, MCUSR_PORF | MCUSR_EXTRF);
    assert!(held_at(&mut mcu, 1.0, us(50)));
    assert!(!held_at(&mut mcu, 5.0, us(50)));
    assert_eq!(runs(&mut mcu).1, MCUSR_PORF);
}

/// With the brown-out detector on, a VCC that stays above VPOT gives a
/// brown-out reset, and one that falls below it a power-on reset. BORF is set
/// after that too if VCC is slow to rise above VBOT+: see `brown_out.rs`.
#[test]
fn vcc_falls_through_the_brown_out_reset_into_the_power_on_reset() {
    let on = || {
        let mut mcu = chip(board(atmega328p::device()).fuse("BODLEVEL", 0b101));
        assert!(!held_at(&mut mcu, 5.0, us(50)));
        mcu.write(u32::from(MCUSR), Size::Byte, 0).unwrap();
        mcu
    };
    for (falls, flags) in [
        (&[2.0][..], MCUSR_BORF),
        (&[2.0, 1.0], MCUSR_PORF),
        (&[1.0], MCUSR_PORF),
        (&[1.0, 2.0], MCUSR_PORF | MCUSR_BORF),
        (&[2.0, 0.0, 2.0], MCUSR_PORF | MCUSR_BORF),
    ] {
        let mut mcu = on();
        for &volts in falls {
            assert!(held_at(&mut mcu, volts, us(50)) || volts == 0.0, "{falls:?}");
        }
        assert!(!held_at(&mut mcu, 5.0, us(50)), "{falls:?}");
        assert_eq!(runs(&mut mcu).1, flags, "{falls:?}");
    }
}

/// A supply that is on, at a voltage nobody knows, is taken to be above VPOT.
#[test]
fn a_chip_on_an_unknown_voltage_runs() {
    let config = Config::new(atmega328p::device()).skip_start_up();
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let chip = Mcu::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    sim.get_mut(chip).load(&[Segment { addr: 0, data: vec![0; 64] }]).unwrap();
    sim.allow(FindingKind::UnknownVoltage);
    sim.advance_to(us(10)).unwrap();
    assert!(!sim.get(chip).chip.held_in_reset());
}

/// A chip that skips its start-up time still waits for VPOT.
#[test]
fn a_chip_that_skips_the_start_up_time_runs_at_vpot() {
    let mut mcu = chip(board(atmega328p::device()).skip_start_up());
    assert!(held_at(&mut mcu, 1.0, us(50)));
    assert!(!held_at(&mut mcu, 5.0, Time::from_ns(125)));
}
