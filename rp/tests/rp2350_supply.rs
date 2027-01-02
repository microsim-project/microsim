//! The RP2350's core voltage regulator and its brown-out detector, on a chip
//! whose DVDD the test bench supplies.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::FindingKind;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Config, Mcu, Param, Standalone, device};

use crate::rp2350::{CLR, SET, unmodelled};

const WATCHDOG: u32 = 0x400D_8000;
const WATCHDOG_TRIGGER: u32 = 1 << 31;
const PSM_WDSEL: u32 = 0x4001_8008;
const POWMAN: u32 = 0x4010_0000;
const VREG_CTRL: u32 = POWMAN + 0x04;
const VREG_STS: u32 = POWMAN + 0x08;
const VREG: u32 = POWMAN + 0x0C;
const VREG_LP_ENTRY: u32 = POWMAN + 0x10;
const VREG_LP_EXIT: u32 = POWMAN + 0x14;
const BOD_CTRL: u32 = POWMAN + 0x18;
const BOD: u32 = POWMAN + 0x1C;
const BOD_LP_ENTRY: u32 = POWMAN + 0x20;
const BOD_LP_EXIT: u32 = POWMAN + 0x24;
const LPOSC: u32 = POWMAN + 0x28;
const CHIP_RESET: u32 = POWMAN + 0x2C;
const SEQ_CFG: u32 = POWMAN + 0x34;
const STATE: u32 = POWMAN + 0x38;
const ALARM_TIME_15TO0: u32 = POWMAN + 0x84;
const TIMER: u32 = POWMAN + 0x88;
const SCRATCH0: u32 = POWMAN + 0xB0;
const INTR: u32 = POWMAN + 0xE0;

const UNLOCK: u32 = 1 << 13;
const HIZ: u32 = 1 << 1;
const HAD_BOR: u32 = 1 << 17;
const HAD_POR: u32 = 1 << 16;
const USE_BOD_LP: u32 = 1 << 6;
const USE_VREG_LP: u32 = 1 << 4;
/// RUN, ALARM_ENAB and PWRUP_ON_ALARM of TIMER.
const ALARM_WAKES: u32 = 0x32;

/// A chip at the typical values of tables 570 and 571, and its surroundings.
struct Board {
    mcu: Standalone,
    dvdd: SourceId,
    /// VREG_LX.
    out: NetId,
}

impl Board {
    /// The chip with `volts` on DVDD as it is powered on. Its cores sleep in
    /// the ROM.
    fn new(volts: f64) -> Board {
        let mut rom = vec![0; 0x8000];
        rom[..4].copy_from_slice(&0x2008_0000_u32.to_le_bytes());
        rom[4..8].copy_from_slice(&0x101_u32.to_le_bytes());
        // wfi, and a branch back to it.
        rom[0x100..0x104].copy_from_slice(&0xE7FD_BF30_u32.to_le_bytes());
        let config = Config::new(device(), &rom).part("RP2350A").params(Param::Typical);
        let mut sim = Sim::new();
        let rails = sim.supply_add("3V3", "GND", 3.3);
        let [core, out] = ["1V1", "VREG_LX"].map(|name| sim.net_add(name));
        let dvdd = sim.source_add(core, rails.gnd, volts);
        let chip = Mcu::builder("U1", config).rails(rails).supply("48", out);
        let chip = chip.supply("6", core).supply("23", core).supply("39", core);
        let id = chip.build(&mut sim).unwrap();
        // The sagging supply is what the tests are about.
        sim.allow(FindingKind::SupplyRange);
        sim.allow(FindingKind::Unpowered);
        Board { mcu: Standalone { sim, id, rails }, dvdd, out }
    }

    /// A chip that has run for 100 us, past tBOD.ACTIVE, with SCRATCH0 set.
    fn running() -> Board {
        let mut board = Board::new(1.1);
        board.wait(100.0);
        board.mcu.write(SCRATCH0, Word, 5).unwrap();
        board
    }

    fn volts(&mut self, volts: f64) {
        self.mcu.sim.source_set(self.dvdd, volts);
    }

    fn wait(&mut self, us: f64) {
        let until = self.mcu.sim.now() + Time::from_ps((us * 1e6) as u64);
        self.mcu.advance_to(until).unwrap();
    }

    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Word).unwrap()
    }

    fn write(&mut self, addr: u32, value: u32) {
        powman(&mut self.mcu, addr, value).unwrap();
    }

    fn held(&self) -> bool {
        self.mcu.chip.held_in_reset()
    }

    fn last_reset(&self) -> Option<Reset> {
        self.mcu.chip.last_reset().map(|(cause, _)| cause)
    }

    /// The chip is held in reset `after` microseconds from now, and not before.
    fn assert_reset_after(&mut self, after: f64) {
        self.wait(after - 0.2);
        assert!(!self.held(), "too early");
        self.wait(0.4);
        assert!(self.held(), "too late");
    }

    /// As [`Board::assert_reset_after`], for the end of the reset.
    fn assert_runs_after(&mut self, after: f64) {
        self.wait(after - 0.2);
        assert!(self.held(), "too early");
        self.wait(0.4);
        assert!(!self.held(), "too late");
    }
}

/// Write `value` to a register of the power manager, with the password.
fn powman(mcu: &mut Standalone, addr: u32, value: u32) -> Result<(), microsim_core::Fault> {
    mcu.write(addr, Word, 0x5AFE << 16 | value)
}

fn refused(mcu: &mut Standalone, addr: u32, value: u32) -> (String, &'static str) {
    unmodelled(powman(mcu, addr, value))
}

// ---- the regulator ----

/// Tables 511 to 515. Section 6.3.4: STARTUP "remains high until the
/// regulator's operating mode or output voltage are changed", and VOUT_OK says
/// that the output is "correctly regulated".
#[test]
fn the_regulator_starts_in_regulation_at_1_1_volts() {
    let mut mcu = crate::rp2350::chip();
    let registers = [VREG_CTRL, VREG_STS, VREG, VREG_LP_ENTRY, VREG_LP_EXIT];
    let read = registers.map(|addr| mcu.read(addr, Word).unwrap());
    assert_eq!(read, [0x8050, 0x11, 0xB0, 0xB4, 0xB0]);
}

/// Section 6.3.2: the regulator "must first be unlocked". Table 511: "It cannot
/// be relocked when it is unlocked."
#[test]
fn the_regulator_has_to_be_unlocked_and_stays_so() {
    let mut board = Board::running();
    board.write(VREG, 0xB0 | HIZ);
    assert_eq!(board.read(VREG), 0xB0);
    board.write(VREG_CTRL + SET, UNLOCK);
    board.write(VREG_CTRL + CLR, UNLOCK);
    assert_eq!(board.read(VREG_CTRL), 0x8050 | UNLOCK);
    board.write(VREG, 0xB0 | HIZ);
    assert_eq!(board.read(VREG), 0xB0 | HIZ);
}

/// Section 6.3.1.3: in the high-impedance mode the outputs "are set to a
/// high-impedance state". Section 6.3.4: "VOUT_OK will also go low". Table 556:
/// VREG_OUTPUT_LOW is cleared by a write of 1. Section 6.3.2: the mode defaults
/// to Normal "after a reset event".
#[test]
fn the_regulator_lets_go_of_its_output() {
    let mut board = Board::running();
    assert_eq!(board.mcu.nets().level(board.out), Level::High);
    board.write(VREG_CTRL + SET, UNLOCK);
    assert_eq!(board.read(INTR), 0);
    board.write(VREG + SET, HIZ);
    assert_eq!(board.mcu.nets().level(board.out), Level::Floating);
    assert_eq!([VREG_STS, INTR].map(|addr| board.read(addr)), [0, 1]);
    board.mcu.write(INTR, Word, 1).unwrap();
    assert_eq!(board.read(INTR), 0);

    board.mcu.reset(Reset::External).unwrap();
    assert_eq!(board.mcu.nets().level(board.out), Level::High);
    assert_eq!([VREG_CTRL, VREG].map(|addr| board.read(addr)), [0x8050, 0xB0]);
}

/// Section 6.3.4: a higher voltage has "VOUT_OK go low until the assertion
/// threshold for the higher voltage is reached", without saying when. Section
/// 6.3.1.3: without the regulator a chip that it supplies is reset.
#[test]
fn what_the_regulator_cannot_do_stops_the_run() {
    let name = |what| ("POWMAN".into(), what);
    let another = name("another output voltage of the regulator");
    let off = name("turning off the regulator that DVDD is on");
    let mut mcu = crate::rp2350::chip();
    powman(&mut mcu, VREG_CTRL + SET, UNLOCK).unwrap();
    assert_eq!(refused(&mut mcu, VREG, 0xC0), another);
    assert_eq!(refused(&mut mcu, VREG, 0xB0 | HIZ), off);
    for addr in [VREG_LP_ENTRY, VREG_LP_EXIT] {
        assert_eq!(refused(&mut mcu, addr, 0xA4), another);
        assert_eq!(refused(&mut mcu, addr, 0xB0 | HIZ), off);
    }
    let what = "a reset of the regulator by RST_N of VREG_CTRL";
    assert_eq!(refused(&mut mcu, VREG_CTRL, 0x50), name(what));
    let what = "the isolation of the regulator by VREG_CTRL";
    assert_eq!(refused(&mut mcu, VREG_CTRL, 0x9050), name(what));
    let what = "the isolation of the brown-out detector by BOD_CTRL";
    assert_eq!(refused(&mut mcu, BOD_CTRL, 1 << 12), name(what));
    let what = "a reserved threshold of the brown-out detector";
    for addr in [BOD, BOD_LP_ENTRY, BOD_LP_EXIT] {
        assert_eq!(refused(&mut mcu, addr, 0x121), name(what));
    }

    let mut mcu = Board::running().mcu;
    powman(&mut mcu, VREG_CTRL + SET, UNLOCK).unwrap();
    powman(&mut mcu, VREG, 0xB0 | HIZ).unwrap();
    let what = "the start of the regulator once turned off";
    assert_eq!(refused(&mut mcu, VREG, 0xB0), name(what));
}

/// Table 520: TRIM resets to 0x20, and its step "is typically 1% of the reset
/// frequency, but can be up to 3%".
#[test]
fn the_low_power_oscillator_cannot_be_trimmed() {
    let mut mcu = crate::rp2350::chip();
    assert_eq!(mcu.read(LPOSC, Word).unwrap(), 0x203);
    powman(&mut mcu, LPOSC, 0x200).unwrap();
    assert_eq!(mcu.read(LPOSC, Word).unwrap(), 0x200);
    let what = "another TRIM of the low-power oscillator";
    assert_eq!(refused(&mut mcu, LPOSC, 0x213), ("POWMAN".into(), what));
}

// ---- the brown-out detector ----

/// Tables 516 to 519. Section 7.6.2.2: "a nominal value of 0.946V at initial
/// power-on or after a reset event". Table 571: tBOD.ASSERT is 3 us, and the
/// detector lets go at 101 % of the threshold, 0.955 V, after the 55 us of
/// tBOD.DEASSERT. Table 560: it resets everything.
#[test]
fn a_brown_out_resets_the_chip_until_dvdd_returns() {
    let mut board = Board::running();
    let registers = [BOD_CTRL, BOD, BOD_LP_ENTRY, BOD_LP_EXIT];
    assert_eq!(registers.map(|addr| board.read(addr)), [0, 0xB1, 0xB0, 0xB1]);
    board.volts(0.95);
    board.wait(50.0);
    assert!(!board.held());
    board.volts(0.94);
    board.assert_reset_after(3.0);
    assert_eq!(board.last_reset(), Some(Reset::BrownOut));

    board.volts(0.95);
    board.wait(200.0);
    assert!(board.held());
    board.volts(0.96);
    board.assert_runs_after(55.0);
    assert_eq!([CHIP_RESET, SCRATCH0].map(|addr| board.read(addr)), [HAD_BOR, 0]);
}

/// Section 7.6.2: DVDD has to be below the threshold "for a period greater than
/// the brownout detection assertion delay", and above the other for one greater
/// than the de-assertion delay.
#[test]
fn a_short_dip_or_a_short_recovery_changes_nothing() {
    let mut board = Board::running();
    board.volts(0.5);
    board.wait(2.5);
    board.volts(1.1);
    board.wait(50.0);
    assert!(!board.held());

    board.volts(0.5);
    board.wait(10.0);
    board.volts(1.1);
    board.wait(50.0);
    board.volts(0.5);
    board.wait(1.0);
    board.volts(1.1);
    board.assert_runs_after(55.0);
}

/// Table 517: the thresholds, which take effect after tBOD.PROG, 20 us by table
/// 571.
#[test]
fn vsel_selects_the_threshold_after_the_programming_delay() {
    let of_table = [
        0.473, 0.516, 0.559, 0.602, 0.645, 0.688, 0.731, 0.774, 0.817, 0.860, 0.903, 0.946, 0.989,
        1.032, 1.075, 1.118, 1.161, 1.204,
    ];
    for (vsel, threshold) in (0..).zip(of_table) {
        let mut board = Board::running();
        board.volts(threshold + 0.005);
        board.write(BOD, vsel << 4);
        board.write(BOD, vsel << 4 | 1);
        board.wait(60.0);
        assert!(!board.held(), "{threshold}");
        board.volts(threshold - 0.005);
        board.wait(5.0);
        assert!(board.held(), "{threshold}");
    }
    let mut board = Board::running();
    board.volts(1.0);
    board.write(BOD, 0xD1);
    board.assert_reset_after(20.0 + 3.0);
}

/// Section 7.6.2.1: "Detection is disabled by writing a 0 to the EN field", and
/// it is active tBOD.ENABLE, 35 us, after EN is set again, which a reset other
/// than the two by the supply does too. After those two it takes tBOD.ACTIVE,
/// 55 us.
#[test]
fn a_disabled_detector_lets_dvdd_fall_until_it_is_active_again() {
    let mut board = Board::running();
    board.write(BOD + CLR, 1);
    board.volts(0.5);
    board.wait(500.0);
    assert!(!board.held());
    board.write(BOD + SET, 1);
    board.assert_reset_after(35.0 + 3.0);

    board.volts(1.1);
    board.assert_runs_after(55.0);
    board.volts(0.5);
    board.assert_reset_after(55.0 - 0.2 + 3.0);

    let mut board = Board::running();
    board.mcu.reset(Reset::External).unwrap();
    board.volts(0.5);
    board.assert_reset_after(35.0 + 3.0);
}

/// Table 570: DVDDTH.POR is 0.957 V, and tPOR.ASSERT 3 us. Section 7.6.1:
/// "por_n remains high even if DVDD subsequently falls".
#[test]
fn the_power_on_reset_waits_for_dvdd() {
    let mut board = Board::new(0.95);
    board.wait(50.0);
    assert!(board.held());
    board.volts(0.96);
    board.assert_runs_after(3.0);
    assert_eq!(board.read(CHIP_RESET), HAD_POR);
    board.write(BOD + CLR, 1);
    board.volts(0.6);
    board.wait(100.0);
    assert!(!board.held());
}

/// Table 560: the reset of the power-on state machine by the watchdog leaves
/// the power manager as it is.
#[test]
fn a_watchdog_reset_leaves_the_detector_disabled() {
    let mut board = Board::running();
    board.write(BOD, 0xA0);
    board.write(VREG_CTRL, 0x8050 | UNLOCK);
    board.mcu.write(PSM_WDSEL, Word, 0x01FF_FFFF).unwrap();
    board.mcu.write(WATCHDOG, Word, WATCHDOG_TRIGGER).unwrap();
    board.wait(10.0);
    assert_eq!(board.last_reset(), Some(Reset::Watchdog));
    assert_eq!([BOD, VREG_CTRL].map(|addr| board.read(addr)), [0xA0, 0x8050 | UNLOCK]);
}

// ---- power states ----

/// Power the switched core down for 20 ms.
fn power_down(board: &mut Board) {
    board.write(ALARM_TIME_15TO0, 20);
    board.write(TIMER, ALARM_WAKES);
    board.write(STATE, 0x80);
    board.wait(5_000.0);
}

/// Table 518: BOD_LP_ENTRY has the detector off in a low-power state. Table
/// 519: BOD_LP_EXIT has it on again, and BOD shows it.
#[test]
fn the_detector_is_off_while_the_switched_core_is() {
    let mut board = Board::running();
    board.write(SEQ_CFG + CLR, USE_VREG_LP);
    board.write(BOD_LP_EXIT, 0xA1);
    power_down(&mut board);
    board.volts(0.5);
    board.wait(5_000.0);
    board.volts(1.1);
    assert_eq!(board.last_reset(), Some(Reset::Standby));
    board.wait(15_000.0);
    assert!(!board.held());
    assert_eq!([BOD, SCRATCH0].map(|addr| board.read(addr)), [0xA1, 5]);
}

/// Table 523: a USE_BOD_LP of 0 leaves the detector as it is, which then finds
/// the brown-out of a chip that is powered down.
#[test]
fn a_brown_out_ends_a_power_down() {
    let mut board = Board::running();
    board.write(SEQ_CFG + CLR, USE_VREG_LP | USE_BOD_LP);
    power_down(&mut board);
    board.volts(0.9);
    board.wait(5.0);
    assert_eq!(board.last_reset(), Some(Reset::BrownOut));
    board.volts(1.1);
    board.assert_runs_after(55.0);
    assert_eq!([CHIP_RESET, SCRATCH0, STATE].map(|addr| board.read(addr)), [HAD_BOR, 0, 0]);
}

/// Section 6.3.3: "Once the chip has returned to a normal state", VREG shows
/// the settings of VREG_LP_EXIT. The high-impedance mode is that of
/// VREG_LP_ENTRY in the meantime.
#[test]
fn the_regulator_takes_the_settings_of_a_power_down() {
    let mut board = Board::running();
    board.write(VREG_LP_ENTRY, 0xB0 | HIZ);
    board.write(VREG_LP_EXIT, 0xB0 | HIZ);
    power_down(&mut board);
    assert!(board.held());
    assert_eq!(board.mcu.nets().level(board.out), Level::Floating);
    board.wait(20_000.0);
    assert!(!board.held());
    assert_eq!([VREG, VREG_STS].map(|addr| board.read(addr)), [0xB0 | HIZ, 0]);
}

/// Section 6.3.1.2: "Don't put the regulator into low-power mode if DVDD is
/// being powered from an external supply."
#[test]
fn the_low_power_mode_of_the_regulator_needs_it_to_supply_dvdd() {
    let mut board = Board::running();
    board.write(STATE, 0x80);
    let until = board.mcu.sim.now() + Time::from_ms(1);
    let what = "the regulator's low-power mode with DVDD on another supply";
    assert_eq!(unmodelled(board.mcu.advance_to(until)), ("POWMAN".into(), what));
}

/// Table 515: MODE of VREG_LP_EXIT selects the low-power mode, in which the
/// cores cannot run (section 6.3.1.1).
#[test]
fn a_power_up_into_the_low_power_mode_is_not_modelled() {
    let mut board = Board::running();
    board.write(SEQ_CFG + CLR, USE_VREG_LP);
    board.write(VREG_LP_EXIT, 0xB4);
    power_down(&mut board);
    let until = board.mcu.sim.now() + Time::from_ms(20);
    let what = "a power-up that leaves the regulator in its low-power mode (VREG_LP_EXIT)";
    assert_eq!(unmodelled(board.mcu.advance_to(until)), ("POWMAN".into(), what));
}

/// Table 512: VREG_STS is read-only.
#[test]
fn a_write_to_the_regulators_status_stops_the_run() {
    let mut mcu = crate::rp2350::chip();
    let what = "a write to a read-only register";
    assert_eq!(refused(&mut mcu, VREG_STS, 1), ("POWMAN".into(), what));
}
