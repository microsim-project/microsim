//! The reset logic at the NRST pin of an STM8S103F3, at the 2 MHz of reset,
//! with programs from 0x8000, where reset goes, without a vector table.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind};
use microsim_desc::Limits;
use microsim_loader::ihex_parse;

use crate::chip::{Config, Standalone};
use crate::halt::tests::of_u1;
use crate::stm8s103;

/// The STM8S103's tTEMP, at most: DS6120 rev 15 table 20.
const MAXIMUM: Time = Time::from_us(1700);

/// The most cycles a test program runs before it loops.
const MAX_CYCLES: u64 = 10_000;

/// PD_DDR, which resets to 0x00. RM0016 rev 14 table 21.
const PD_DDR: u32 = 0x5011;

/// Counts its runs in RAM at 0x0001, which the test clears first, and sets
/// PD_DDR, so that a reset shows in both.
const COUNTS: &str =
    stm8_asm!("ld a, 0x0001\n inc a\n ld 0x0001, a\n mov 0x5011, #0x20\n loop: jra loop");

/// Counts its runs as [`COUNTS`] does, and runs the illegal opcode 0x75 the
/// first time.
const ILLEGAL_ONCE: &str = stm8_asm!(
    "ld a, 0x0001\n inc a\n ld 0x0001, a\n cp a, #1\n jrne loop\n .db 0x75\n loop: jra loop"
);

/// An STM8S103F3 with `hex` loaded, starting at once, with its count of
/// runs cleared.
fn chip(hex: &str) -> Standalone {
    chip_with(Config::new(stm8s103::device()).params(Param::Typical).skip_start_up(), hex)
}

/// An STM8S103F3 whose HSI has its typical frequency, so that a cycle starts
/// at the end of tTEMP.
fn typical_hsi() -> Config {
    Config::new(stm8s103::device()).param("fHSI", Param::Typical).unwrap()
}

/// A chip from `config` with `hex` loaded, with its count of runs cleared.
fn chip_with(config: Config, hex: &str) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu.write(0x0001, Size::Byte, 0).unwrap();
    mcu
}

fn count(mcu: &Standalone) -> Option<u8> {
    mcu.mem.peek(0x0001)
}

fn level(mcu: &Standalone) -> Level {
    mcu.nets().level(mcu.pad("NRST").unwrap())
}

/// The changes of NRST, from `from` on.
fn nrst_changes(mcu: &Standalone, from: Time) -> Vec<(Time, Level)> {
    let history = mcu.nets().history(mcu.pad("NRST").unwrap());
    history.iter().copied().filter(|&(time, _)| time >= from).collect()
}

/// A driver on NRST, as a reset button would be.
fn button(mcu: &mut Standalone) -> DriverId {
    let nrst = mcu.pad("NRST").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(nrst, bench, Electrical::PLACEHOLDER)
}

/// Pull NRST low from `from` for `width`.
fn press(mcu: &mut Standalone, driver: DriverId, from: Time, width: Time) {
    mcu.driver_schedule(driver, Drive::Low, from);
    mcu.driver_schedule(driver, Drive::HighZ, from + width);
}

/// RM0016 rev 14 section 8.2: NRST has an "integrated RPU weak pull-up
/// resistor", which keeps it high when nothing pulls it low.
#[test]
fn nrst_is_pulled_up() {
    let mut mcu = chip(COUNTS);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(level(&mcu), Level::High);
}

/// The chip on 5 V running [`COUNTS`] for 100 µs, with a source holding NRST
/// at `volts` above VSS.
fn nrst_held_at(volts: f64) -> (Standalone, Result<Stop, microsim_core::Fault>) {
    let mut mcu = chip(COUNTS);
    mcu.volts_set(5.0);
    let (nrst, gnd) = (mcu.pad("NRST").unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(nrst, gnd, volts);
    let stop = mcu.advance_to(Time::from_us(100));
    (mcu, stop)
}

/// DS6120 rev 15 table 42: VIL(NRST) is at most 0.3 VDD, so NRST held at
/// 1.5 V of 5 V is low and holds the chip in reset.
#[test]
fn nrst_at_0_3_vdd_holds_the_chip_in_reset() {
    let (mcu, stop) = nrst_held_at(1.5);
    assert_eq!((stop, count(&mcu)), (Ok(Stop::Deadline), Some(0)));
}

/// DS6120 rev 15 table 42: VIH(NRST) is at least 0.7 VDD, so NRST held at
/// 3.5 V of 5 V is high and lets the chip run.
#[test]
fn nrst_at_0_7_vdd_lets_the_chip_run() {
    let (mcu, stop) = nrst_held_at(3.5);
    assert_eq!((stop, count(&mcu)), (Ok(Stop::Deadline), Some(1)));
}

/// DS6120 rev 15 table 42 does not say what NRST reads between VIL(NRST)
/// and VIH(NRST), 1.5 V and 3.5 V on 5 V.
#[test]
fn nrst_between_its_thresholds_is_a_finding() {
    let (_, stop) = nrst_held_at(2.5);
    let fault = of_u1(stop.unwrap_err());
    let ComponentFault::Finding { kind, net, by, .. } = fault else { panic!("{fault}") };
    assert_eq!((kind, net, by), (FindingKind::UnknownInput, Some("NRST".into()), "the NRST pin"));
}

/// RM0016 rev 14 chapter 8: every reset source acts on NRST, "and it is
/// always kept low during the delay phase", which DS6120 rev 15 table 20
/// gives as tTEMP after power-on.
#[test]
fn the_chip_holds_nrst_low_for_t_temp_after_power_on() {
    let mut mcu = chip_with(typical_hsi(), COUNTS);
    assert_eq!(mcu.advance_to(MAXIMUM - Time::from_ns(500)), Ok(Stop::Deadline));
    assert_eq!((level(&mcu), count(&mcu)), (Level::Low, Some(0)));
    assert_eq!(mcu.advance_to(MAXIMUM + Time::from_us(50)), Ok(Stop::Deadline));
    assert_eq!(nrst_changes(&mcu, Time::from_ns(1)), [(MAXIMUM, Level::High)]);
    assert_eq!(count(&mcu), Some(1));
}

/// tTEMP is 1.7 ms whatever the simulation or the part chooses, as it is
/// the only value the datasheet gives, unless it is given one of its own,
/// such as one measured on hardware, which has to be within 1.7 ms unless it
/// is forced.
#[test]
fn t_temp_is_the_datasheets_maximum_unless_given_a_value_of_its_own() {
    let config = typical_hsi;
    for (config, released) in [
        (config().params(Param::Minimum), MAXIMUM),
        (config().params(Param::Typical), MAXIMUM),
        (config().param("tTEMP", "1.2 ms").unwrap(), Time::from_us(1200)),
        (config().param_force("tTEMP", "2 ms").unwrap(), Time::from_ms(2)),
    ] {
        let mut mcu = chip_with(config, COUNTS);
        assert_eq!(mcu.advance_to(released + Time::from_us(50)), Ok(Stop::Deadline));
        assert_eq!(nrst_changes(&mcu, Time::from_ns(1)), [(released, Level::High)]);
    }
    let error = config().param("tTEMP", "2 ms").unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter tTEMP: 2 ms is outside the datasheet's limits, at most 1.7 ms"
    );
}

/// RM0016 rev 14 section 8.2: "The low pulse of duration tINFP(NRST) on the
/// NRST pin generates an external reset." The chip stays in reset while
/// NRST is low, and starts again from its reset vector when it rises.
/// Registers go back to their reset values, and RAM keeps what it holds.
#[test]
fn a_low_pulse_on_nrst_resets_the_chip_until_it_rises() {
    let mut mcu = chip(COUNTS);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!((count(&mcu), mcu.read(PD_DDR, Size::Byte)), (Some(1), Ok(0x20)));
    let driver = button(&mut mcu);
    let pressed = mcu.time_of_cycle(mcu.cycles() + 10);
    press(&mut mcu, driver, pressed, Time::from_us(10));
    assert_eq!(mcu.advance_to(pressed + Time::from_us(9)), Ok(Stop::Deadline));
    let ddr = mcu.read(PD_DDR, Size::Byte);
    assert_eq!((level(&mcu), count(&mcu), ddr), (Level::Low, Some(1), Ok(0x00)));
    // The first instruction, which takes a cycle to fetch and run, starts
    // at the edge where NRST rises.
    assert_eq!(mcu.advance_to(pressed + Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers().pc, 0x8000);
    assert_eq!(mcu.advance_to(pressed + Time::from_us(30)), Ok(Stop::Deadline));
    let ddr = mcu.read(PD_DDR, Size::Byte);
    assert_eq!((count(&mcu), ddr), (Some(2), Ok(0x20)));
}

/// DS6120 rev 15 table 42: pulses of 500 ns, tINFP(NRST), or longer are
/// not filtered, and those of up to 75 ns, tIFP(NRST), are. The model resets
/// the chip for a pulse between, and it is a finding.
#[test]
fn a_pulse_shorter_than_t_infp_is_a_finding() {
    let mut mcu = chip(COUNTS);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let driver = button(&mut mcu);
    let pressed = mcu.time_of_cycle(mcu.cycles() + 10);
    press(&mut mcu, driver, pressed, Time::from_ns(499));
    let Err(ComponentFault::Finding { kind, by, .. }) =
        mcu.advance_to(pressed + Time::from_us(30)).map_err(of_u1)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::PulseDuration, "the NRST pin"));

    let mut mcu = chip(COUNTS);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let driver = button(&mut mcu);
    let pressed = mcu.time_of_cycle(mcu.cycles() + 10);
    press(&mut mcu, driver, pressed, Time::from_ns(500));
    assert_eq!(mcu.advance_to(pressed + Time::from_us(30)), Ok(Stop::Deadline));
    assert_eq!(count(&mcu), Some(2));
}

/// RM0016 rev 14 section 8.2: "An internal temporization maintains a pulse
/// of duration tOP(NRST) whatever the internal reset source", which DS6120
/// rev 15 table 42 gives as 20 µs at least, and section 8.3.5: an illegal
/// opcode resets the chip. The chip stays in reset for the pulse.
#[test]
fn an_illegal_opcode_pulls_nrst_low_for_t_op() {
    let mut mcu = chip(ILLEGAL_ONCE);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(count(&mcu), Some(2));
    let changes = nrst_changes(&mcu, Time::from_ns(1));
    let [(fell, Level::Low), (rose, Level::High)] = changes[..] else {
        panic!("NRST changed as {changes:?}");
    };
    assert_eq!(rose - fell, Time::from_us(20));
}

/// tOP(NRST) has a minimum only: 20 µs by DS6120 rev 15 and DS7147 rev 10 table
/// 42 and DS5855 rev 16 table 41, and 15 µs by DS5839 rev 13 table 41.
/// tINFP(NRST) is 500 ns in all four.
#[test]
fn the_pulses_on_nrst_are_as_long_as_each_chips_datasheet_has_them() {
    let at_least = |time| Limits { minimum: Some(time), typical: None, maximum: None };
    for (device, t_op) in [
        (crate::stm8s003::device(), 20),
        (stm8s103::device(), 20),
        (crate::stm8s105::device(), 20),
        (crate::stm8s207::device(), 15),
    ] {
        assert_eq!(device.t_op, at_least(Time::from_us(t_op)), "{}", device.name);
        assert_eq!(device.t_infp, at_least(Time::from_ns(500)), "{}", device.name);
    }
}

/// RM0016 rev 14 section 8.2: the reset detection is on the pin, so a board
/// that holds NRST low past tTEMP keeps the chip in reset until it lets go.
#[test]
fn a_board_holding_nrst_low_holds_the_chip_past_t_temp() {
    let mut mcu = chip_with(typical_hsi(), COUNTS);
    let driver = button(&mut mcu);
    press(&mut mcu, driver, Time::ZERO, Time::from_ms(3));
    assert_eq!(mcu.advance_to(Time::from_ms(3) - Time::from_ns(500)), Ok(Stop::Deadline));
    assert_eq!(count(&mcu), Some(0));
    assert_eq!(mcu.advance_to(Time::from_ms(3) + Time::from_us(50)), Ok(Stop::Deadline));
    assert_eq!(count(&mcu), Some(1));
}

/// A level of NRST that nobody knows is a finding, as the chip may or may
/// not be in reset.
#[test]
fn an_unknown_level_on_nrst_is_a_finding() {
    let mut mcu = chip(COUNTS);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    let driver = button(&mut mcu);
    let at = mcu.time_of_cycle(mcu.cycles() + 10);
    mcu.driver_schedule(driver, Drive::Unknown, at);
    let Err(ComponentFault::Finding { kind, by, .. }) =
        mcu.advance_to(at + Time::from_us(10)).map_err(of_u1)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::UnknownInput, "the NRST pin"));
}

/// The chip waits for tTEMP again, with NRST low. RAM holds nothing then, and
/// the data EEPROM what it held.
#[test]
fn a_chip_whose_supply_returns_starts_as_at_power_on() {
    const EEPROM: u32 = 0x4000;
    let mut mcu = chip_with(typical_hsi(), COUNTS);
    let before = mcu.mem.peek(EEPROM);
    mcu.volts_set(5.0);
    mcu.sim.allow(FindingKind::Unpowered);
    assert_eq!(mcu.advance_to(Time::from_ms(3)), Ok(Stop::Deadline));
    assert_eq!(count(&mcu), Some(1));
    mcu.volts_set(0.0);
    let back = Time::from_ms(5);
    assert_eq!(mcu.advance_to(back), Ok(Stop::Deadline));
    assert_eq!(level(&mcu), Level::Floating);
    mcu.volts_set(5.0);
    assert_eq!(mcu.advance_to(back + MAXIMUM - Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!((level(&mcu), count(&mcu)), (Level::Low, Some(0)));
    assert_eq!(mcu.mem.peek(EEPROM), before);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(mcu.advance_to(back + MAXIMUM + Time::from_us(50)), Ok(Stop::Deadline));
    let last = mcu.sim.findings().last().unwrap();
    assert_eq!(last.kind, FindingKind::UnwrittenMemory, "the firmware reads its count");
    let changes = nrst_changes(&mcu, back + Time::from_us(1));
    assert_eq!(changes, [(back + MAXIMUM, Level::High)]);
    assert_eq!(count(&mcu), Some(1));
}
