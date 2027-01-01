//! Tests of the power-on reset and the brown-out detector, on a chip whose DVDD
//! the test bench supplies. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::{Mcu, Standalone};
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, SourceId};
use microsim_core::sim::{Sim, Time};

use crate::tests::{config, release, rom_with};

const BOD: u32 = 0x4006_4004;
const CHIP_RESET: u32 = 0x4006_4008;
const HAD_POR: u32 = 1 << 8;
const HAD_RUN: u32 = 1 << 16;
/// SCRATCH0 of the watchdog, which a power-on reset clears.
const SCRATCH0: u32 = 0x4005_800C;

/// A chip at the typical values of tables 194 and 195, and its surroundings.
struct Board {
    chip: Standalone,
    dvdd: SourceId,
    run: DriverId,
}

impl Board {
    /// The chip with `volts` on DVDD as it is powered on.
    fn new(volts: f64) -> Board {
        let mut sim = Sim::new();
        let rails = sim.supply_add("3V3", "GND", 3.3);
        let [dvdd, vout, run] = ["1V1", "VOUT", "RUN"].map(|name| sim.net_add(name));
        let source = sim.source_add(dvdd, rails.gnd, volts);
        let bench = sim.component_build("bench", None).on(rails);
        let driver = { bench }.driver_add(run, Electrical::PLACEHOLDER);
        // nop, and a branch back to it.
        let mut config = config(&rom_with(&[0xC0, 0x46, 0xFD, 0xE7]));
        for symbol in [
            "DVDDTH.POR",
            "tPOR.ASSERT",
            "DVDDTH.BOD",
            "tBOD.ACTIVE",
            "tBOD.ASSERT",
            "tBOD.ENABLE",
            "tBOD.PROG",
        ] {
            config = config.param(symbol, Param::Typical).unwrap();
        }
        let builder = Mcu::builder("U1", config).pad("RUN", run);
        let builder = builder.supply("45", vout).supply("23", dvdd).supply("50", dvdd);
        let id = builder.rails(rails).build(&mut sim).unwrap();
        let mut chip = Standalone { sim, id, rails };
        // The sagging supply is what the tests are about.
        chip.sim.allow(microsim_core::FindingKind::SupplyRange);
        chip.sim.allow(microsim_core::FindingKind::Unpowered);
        Board { chip, dvdd: source, run: driver }
    }

    /// A chip that has run for 100 µs, past tBOD.ACTIVE, with SCRATCH0 set.
    fn running() -> Board {
        let mut board = Board::new(1.1);
        board.wait(100.0);
        board.write(SCRATCH0, 5);
        board
    }

    fn volts(&mut self, volts: f64) {
        self.chip.sim.source_set(self.dvdd, volts);
    }

    fn wait(&mut self, us: f64) {
        let until = self.chip.sim.now() + Time::from_ps((us * 1e6) as u64);
        self.chip.advance_to(until).unwrap();
    }

    fn write(&mut self, address: u32, value: u32) {
        self.chip.write(address, Size::Word, value).unwrap();
    }

    fn read(&mut self, address: u32) -> u32 {
        self.chip.read(address, Size::Word).unwrap()
    }

    fn held(&self) -> bool {
        self.chip.chip.held_in_reset()
    }

    /// Assert that a power-on reset begins `after` from now, or about a cycle
    /// earlier or a few later, and holds the chip.
    ///
    /// The chip may have run ahead of the simulation, so this goes by the time
    /// of the reset.
    #[track_caller]
    fn assert_reset_after(&mut self, after: f64) {
        let from = self.chip.sim.now();
        self.wait(after + 0.5);
        assert!(self.held());
        let (cause, cycle) = self.chip.chip.last_reset().unwrap();
        assert_eq!(cause, Reset::PowerOn);
        let took = self.chip.chip.clock().time_of_edge(cycle).as_ps() - from.as_ps();
        let took = took as f64 / 1e6;
        assert!((after - 0.2..after + 0.5).contains(&took), "{took} us, not {after}");
    }
}

/// Table 191: VSEL is bits 7 to 4 and resets to 9, and EN is bit 0 and resets
/// to 1. The others are reserved.
#[test]
fn bod_resets_to_an_enabled_detector_at_0_86_volts() {
    let mut board = Board::running();
    assert_eq!(board.read(BOD), 0x91);
    board.write(BOD, 0xFFFF_FFFF);
    assert_eq!(board.read(BOD), 0xF1);
}

/// Section 2.12.3: the output "is taken low if DVDD drops below the brown-out
/// detection threshold (DVDDTH.BOD) for a period longer than the brown-out
/// detection assertion delay (tBOD.ASSERT). This re-initialises the power-on
/// reset block, which resets the chip", and "holds it in reset until DVDD
/// returns to a safe operating level". Table 195: 0.86 V and 3 µs. Table 194:
/// 0.957 V and 3 µs. Section 2.12.7: HAD_POR "indicates a power supply related
/// reset, i.e. either a power-on or brown-out initiated reset".
#[test]
fn a_brown_out_resets_the_chip_until_dvdd_returns() {
    let mut board = Board::running();
    board.volts(0.85);
    board.assert_reset_after(3.0);
    board.wait(1000.0);
    assert!(board.held());
    // Above DVDDTH.BOD, and below DVDDTH.POR.
    board.volts(0.95);
    board.wait(1000.0);
    assert!(board.held());
    board.volts(0.97);
    board.wait(2.8);
    assert!(board.held());
    board.wait(0.7);
    assert!(!board.held());
    assert_eq!(board.read(CHIP_RESET), HAD_POR);
    assert_eq!(board.read(SCRATCH0), 0);
}

/// Section 2.12.2: por_n stays low "until DVDD has been above the power-on
/// reset threshold (DVDDTH.POR) for a period greater than the power-on reset
/// assertion delay". A DVDD that falls again starts that anew.
#[test]
fn the_power_on_reset_waits_for_a_steady_dvdd() {
    let mut board = Board::new(0.5);
    board.wait(50.0);
    assert!(board.held());
    board.volts(1.1);
    board.wait(2.0);
    board.volts(0.9);
    board.wait(1.0);
    board.volts(1.1);
    board.wait(2.8);
    assert!(board.held());
    board.wait(0.7);
    assert!(!board.held());
    assert_eq!(board.read(CHIP_RESET), HAD_POR);
}

/// Section 2.12.3: "for a period longer than" tBOD.ASSERT. At 0.87 V DVDD is
/// above the threshold.
#[test]
fn a_short_dip_or_a_dvdd_above_the_threshold_does_not_reset_the_chip() {
    let mut board = Board::running();
    for _ in 0..5 {
        board.volts(0.0);
        board.wait(2.8);
        board.volts(0.87);
        board.wait(0.1);
    }
    board.wait(1000.0);
    assert_eq!(board.read(SCRATCH0), 5);
}

/// Section 2.12.3.1: there is "a short delay, the brown-out detection
/// activation delay (tBOD.ACTIVE), between por_n going high and detection
/// becoming active", at "initial power-on or after a brown-out initiated
/// reset". Table 195: 55 µs.
#[test]
fn the_detector_becomes_active_some_time_after_the_power_on_reset() {
    let mut board = Board::new(1.1);
    board.wait(10.0);
    board.volts(0.8);
    board.assert_reset_after(55.0 - 10.0 + 3.0);
    board.volts(1.1);
    board.wait(3.0 + 0.3);
    assert!(!board.held());
    board.volts(0.8);
    board.assert_reset_after(55.0 + 3.0 - 0.3);
}

/// Section 2.12.2: "Once the chip is out of reset, DVDD can be reduced without
/// por_n going low, as long as brown-out detection has been disabled". Section
/// 2.12.3.1: "If detection is subsequently re-enabled, there will be another
/// short delay, the brown-out detection enable delay (tBOD.ENABLE), before it
/// becomes active again". Table 195: 35 µs.
#[test]
fn a_disabled_detector_lets_dvdd_fall_until_it_is_enabled_again() {
    let mut board = Board::running();
    board.write(BOD, 0x90);
    board.volts(0.7);
    board.wait(1000.0);
    assert_eq!(board.read(SCRATCH0), 5);
    board.write(BOD, 0x91);
    board.assert_reset_after(35.0 + 3.0);
    board.volts(1.1);
    board.wait(4.0);
    assert_eq!(board.read(BOD), 0x91);
}

/// Section 2.12.3.1: the delay after a reset of BOD is tBOD.ENABLE "for all
/// other reset sources" than a power-on or brown-out reset. The RUN pin is one.
#[test]
fn a_reset_by_the_run_pin_enables_the_detector_again() {
    let mut board = Board::running();
    board.write(BOD, 0x90);
    board.volts(0.7);
    board.chip.sim.drive(board.run, Drive::Low);
    board.wait(10.0);
    board.chip.sim.drive(board.run, Drive::High);
    board.wait(1.0);
    assert!(!board.held());
    assert_eq!(board.read(CHIP_RESET), HAD_RUN);
    board.assert_reset_after(35.0 + 3.0 - 11.0);
    board.volts(1.1);
    board.wait(4.0);
    assert_eq!(board.read(CHIP_RESET), HAD_POR);
}

/// Section 2.12.3.2: "The new detection threshold will take effect after the
/// brown-out detection programming delay". Table 195: 20 µs. Table 191: VSEL of
/// 7 is 0.774 V, and of 13 1.032 V.
#[test]
fn another_threshold_takes_effect_after_the_programming_delay() {
    let mut board = Board::running();
    board.write(BOD, 0xD1);
    board.volts(1.0);
    board.assert_reset_after(20.0 + 3.0);

    let mut board = Board::running();
    board.write(BOD, 0x71);
    board.wait(20.5);
    board.volts(0.78);
    board.wait(1000.0);
    assert_eq!(board.read(SCRATCH0), 5);
    board.volts(0.77);
    board.assert_reset_after(3.0);
}

/// Table 191 has the thresholds, from 0.473 V to 1.118 V.
#[test]
fn vsel_selects_the_thresholds_of_the_table() {
    let table = [
        0.473, 0.516, 0.559, 0.602, 0.645, 0.688, 0.731, 0.774, 0.817, 0.860, 0.903, 0.946, 0.989,
        1.032, 1.075, 1.118,
    ];
    for (vsel, volts) in (0..).zip(table) {
        for (volts, held) in [(volts + 0.001, false), (volts - 0.001, true)] {
            let mut board = Board::new(1.15);
            board.wait(100.0);
            board.write(BOD, vsel << 4 | 1);
            board.wait(21.0);
            board.volts(volts);
            board.wait(3.5);
            // At the highest the chip has left the reset again.
            let was_reset = board.held() || board.read(BOD) != vsel << 4 | 1;
            assert_eq!(was_reset, held, "{vsel} at {volts}");
        }
    }
}

/// Section 2.12.5: "Taking RUN low will hold the chip in reset irrespective of
/// the state of the core power supply (DVDD) and the power-on reset", and "The
/// chip will come out of reset as soon as RUN is taken high, if all other reset
/// sources have been released".
#[test]
fn the_chip_starts_once_both_run_and_dvdd_let_it() {
    for run_first in [true, false] {
        let mut board = Board::running();
        board.volts(0.5);
        board.wait(5.0);
        board.chip.sim.drive(board.run, Drive::Low);
        board.wait(5.0);
        for run in [run_first, !run_first] {
            assert!(board.held());
            match run {
                true => board.chip.sim.drive(board.run, Drive::High),
                false => board.volts(1.1),
            }
            board.wait(5.0);
        }
        assert!(!board.held());
        assert_eq!(board.read(CHIP_RESET), HAD_POR);
    }
}

/// A power-on reset that the simulation is asked for takes tPOR.ASSERT too.
#[test]
fn a_power_on_reset_lasts_for_the_assertion_delay() {
    let mut board = Board::running();
    board.chip.reset(Reset::PowerOn).unwrap();
    board.wait(2.0);
    assert!(board.held());
    board.wait(1.5);
    assert!(!board.held());
}

/// Section 2.11.3: in the DORMANT state "all clocks (and all oscillators) are
/// disabled". The detector has none, and so resets the chip there too, which
/// runs from the ring oscillator again. A short dip does not wake it.
#[test]
fn a_brown_out_resets_a_dormant_chip() {
    let mut board = Board::running();
    release(&mut board.chip, "IO_BANK0");
    let rosc_dormant = 0x4006_000C;
    board.write(rosc_dormant, 1_668_246_881);
    board.wait(50.0);
    let cycles = board.chip.cycles();
    board.volts(0.5);
    board.wait(2.5);
    board.volts(1.1);
    board.wait(1000.0);
    assert!(board.chip.cycles() <= cycles + 1);
    board.volts(0.5);
    board.assert_reset_after(3.0);
    board.volts(1.1);
    board.wait(10.0);
    assert!(!board.held());
    assert!(board.chip.cycles() > cycles + 20);
    assert_eq!(board.read(CHIP_RESET), HAD_POR);
}

/// The datasheet does not say what the DORMANT state does to tBOD.PROG.
#[test]
fn going_dormant_before_the_new_threshold_is_in_effect_is_not_modelled() {
    let mut board = Board::running();
    board.write(BOD, 0x71);
    let dormant = board.chip.write(0x4006_000C, Size::Word, 1_668_246_881);
    assert!(dormant.unwrap_err().to_string().contains("BOD's new threshold"));
}
