//! The clock switch, Atmel-7766J sections 6.5.2, 6.7, 6.10 and 6.11.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Level};
use microsim_core::units::Frequency;

use super::*;
use crate::atmega32u4;
use crate::chip::{Standalone, Stop};
use crate::fuses::RC_HZ;
use crate::testing::{Board, build_for, crystal_board};

const CRYSTAL_HZ: u64 = 16_000_000;

/// The low power crystal oscillator for 8 to 16 MHz, table 6-3, with the
/// crystal's start-up of table 6-4 for CKSEL0 = 1 and SUT = 01.
const CRYSTAL_CKSEL: u8 = 0b1111;
const CRYSTAL_SUT: u8 = 0b01;

/// Write a register of `switch` at `now`, on that board.
fn write(switch: &mut ClockSwitch, addr: u16, value: u8, now: Time) -> Result<(), PeripheralFault> {
    switch.write(addr, value, now, crystal_board(CRYSTAL_HZ).0.nets())
}

/// What the fuses and the board give the clock switch: a 16 MHz crystal,
/// which the fuses select if `cksel` is [`CRYSTAL_CKSEL`].
fn fused(cksel: u8, sut: u8) -> Fused {
    let rc = Rate::from(RC_HZ);
    let source = if cksel == 0b0010 { rc } else { CRYSTAL_HZ.into() };
    let (_, xtal) = crystal_board(CRYSTAL_HZ);
    let clocks = atmega32u4::device().clocks;
    Fused {
        cksel,
        sut,
        source,
        rc,
        ulp: None,
        watchdog: Rate::from(128_000),
        clocks,
        external: None,
        xtal1: None,
        xtal,
        crystal_start: Time::ZERO,
        timer: [None; 2],
    }
}

/// A board without a chip, with a clock of `hz` on XTAL1, and what reads it.
fn clock_board(hz: u64) -> (Sim, InputId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let net = sim.net_add("XTAL1");
    let driver = sim.component_build("X1", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO)));
    let thresholds = atmega32u4::device().xtal1_thresholds.clone();
    let input = sim.nets_mut().input_add(net, rails, thresholds, Time::ZERO);
    sim.settle(Time::ZERO).unwrap();
    (sim, input)
}

/// The clock switch running from the crystal, as after a reset.
fn on_the_crystal() -> ClockSwitch {
    ClockSwitch::new(fused(CRYSTAL_CKSEL, CRYSTAL_SUT))
}

/// The clock switch running from the RC oscillator, as after a reset, on a
/// board with a 16 MHz crystal.
fn on_the_rc_oscillator() -> ClockSwitch {
    ClockSwitch::new(fused(0b0010, 0b10))
}

fn at_ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn clksta(switch: &ClockSwitch, now: Time) -> u8 {
    switch.read(CLKSTA, now).unwrap()
}

/// An ATmega32U4 on a 16 MHz crystal, with what `program` writes, that
/// selects `cksel`, undivided.
fn chip(cksel: u8, program: impl FnOnce(&mut crate::asm::Asm)) -> Standalone {
    let config = Board::new(atmega32u4::device())
        .crystal(CRYSTAL_HZ)
        .fuse("CKSEL", cksel)
        .fuse("SUT", CRYSTAL_SUT)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .unprogram("HWBE")
        .skip_start_up();
    build_for(config, program)
}

/// Section 6.11.1: with the crystal selected by the fuses, the SUT fuses
/// are copied into EXSUT and CLKS is set. Section 6.11.2: RCCKSEL is 0010,
/// and EXCKSEL takes CKSEL. Section 6.11.3: EXTON says the crystal
/// oscillator runs.
#[test]
fn after_a_reset_from_the_crystal_the_registers_select_it() {
    let switch = on_the_crystal();
    let exsut = CRYSTAL_SUT << 4;
    assert_eq!(switch.read(CLKSEL0, Time::ZERO), Ok(exsut | CLKSEL0_EXTE | CLKSEL0_CLKS));
    assert_eq!(switch.read(CLKSEL1, Time::ZERO), Ok(0b0010_0000 | CRYSTAL_CKSEL));
    assert_eq!(clksta(&switch, Time::ZERO), CLKSTA_EXTON);
    assert_eq!(switch.source(), CRYSTAL_HZ.into());
}

/// Section 6.11.1: with the RC oscillator selected by the fuses, the SUT
/// fuses are copied into RCSUT and CLKS is clear. Section 6.11.2: RCCKSEL
/// is 0010. Section 6.11.3: RCON says the RC oscillator runs.
#[test]
fn after_a_reset_from_the_rc_oscillator_the_registers_select_it() {
    let switch = on_the_rc_oscillator();
    assert_eq!(switch.read(CLKSEL0, Time::ZERO), Ok(0b10 << 6 | CLKSEL0_RCE));
    assert_eq!(switch.read(CLKSEL1, Time::ZERO), Ok(0b0010_0000));
    assert_eq!(clksta(&switch, Time::ZERO), CLKSTA_RCON);
    assert_eq!(switch.source(), RC_HZ.into());
}

/// The RC oscillator runs 6 of its cycles after RCE is set.
///
/// Table 6-8 gives it 6 CK to start from power-down. Section 6.11.1 does
/// not say how long it takes after RCE. The model takes the same.
#[test]
fn the_rc_oscillator_runs_6_ck_after_rce_is_set() {
    let mut switch = on_the_crystal();
    let clksel0 = switch.read(CLKSEL0, Time::ZERO).unwrap();
    assert_eq!(write(&mut switch, CLKSEL0, clksel0 | CLKSEL0_RCE, at_ns(1000)), Ok(()));
    // 6 cycles at 8 MHz are 750 ns.
    assert_eq!(clksta(&switch, at_ns(1749)), CLKSTA_EXTON);
    assert_eq!(clksta(&switch, at_ns(1750)), CLKSTA_EXTON | CLKSTA_RCON);
}

/// Table 6-4, the start-up time from power-down: the crystal oscillator
/// runs 258, 1K or 16K of its cycles after EXTE is set, as EXCKSEL0 and
/// EXSUT select.
#[test]
fn the_crystal_oscillator_runs_as_excksel0_and_exsut_select() {
    let cases = [
        (0b1110, 0b00, 258),
        (0b1110, 0b01, 258),
        (0b1110, 0b10, 1024),
        (0b1110, 0b11, 1024),
        (0b1111, 0b00, 1024),
        (0b1111, 0b01, 16 * 1024),
        (0b1111, 0b10, 16 * 1024),
        (0b1111, 0b11, 16 * 1024),
    ];
    for (excksel, exsut, ck) in cases {
        let mut switch = on_the_rc_oscillator();
        assert_eq!(write(&mut switch, CLKSEL1, 0b0010_0000 | excksel, Time::ZERO), Ok(()));
        let clksel0 = exsut << 4 | CLKSEL0_RCE | CLKSEL0_EXTE;
        assert_eq!(write(&mut switch, CLKSEL0, clksel0, Time::ZERO), Ok(()));
        // A cycle at 16 MHz is 62.5 ns.
        let start = Time::from_ps(ck * 62_500);
        let case = format!("EXCKSEL {excksel:04b}, EXSUT {exsut:02b}");
        assert_eq!(clksta(&switch, start - Time::from_ps(1)), CLKSTA_RCON, "{case}");
        assert_eq!(clksta(&switch, start), CLKSTA_RCON | CLKSTA_EXTON, "{case}");
    }
}

/// An external clock runs 6 of its cycles after EXTE is set. EXSUT = 11 is
/// reserved.
///
/// Table 6-9 gives it 6 CK to start from power-down, and SUT = 11 as
/// reserved.
#[test]
fn an_external_clock_runs_6_ck_after_exte_is_set() {
    let start = |exsut: u8| {
        let (sim, input) = clock_board(8_000_000);
        let mut switch = ClockSwitch::new(Fused { xtal1: Some(input), ..fused(0b0010, 0b10) });
        let mut write = |addr, value| switch.write(addr, value, Time::ZERO, sim.nets());
        write(CLKSEL1, 0b0010_0000).unwrap();
        write(CLKSEL0, exsut << 4 | CLKSEL0_RCE | CLKSEL0_EXTE)?;
        Ok(switch)
    };
    let switch = start(0b00).unwrap();
    assert_eq!(clksta(&switch, at_ns(749)), CLKSTA_RCON);
    assert_eq!(clksta(&switch, at_ns(750)), CLKSTA_RCON | CLKSTA_EXTON);
    let fault = PeripheralFault::Undefined { what: "a reserved EXSUT, 11 (CLKSEL0)" };
    assert_eq!(start(0b11).err(), Some(fault));
}

/// Starting a clock that the board does not have, or a crystal outside
/// the range EXCKSEL selects (table 6-3), is a fault: on the chip, EXTON
/// would never be set, or the clock would run outside its specification.
#[test]
fn starting_a_clock_that_the_board_does_not_give_is_a_fault() {
    let (mut sim, xtal) = crystal_board(CRYSTAL_HZ);
    let rails = sim.supply_add("AVCC", "AGND", 5.0);
    let thresholds = atmega32u4::device().xtal1_thresholds.clone();
    let input = sim.nets_mut().input_add(xtal.input, rails, thresholds, Time::ZERO);
    let start = |excksel: u8| {
        let mut switch =
            ClockSwitch::new(Fused { xtal1: Some(input), xtal, ..fused(0b0010, 0b10) });
        let mut write = |addr, value| switch.write(addr, value, Time::ZERO, sim.nets());
        write(CLKSEL1, 0b0010_0000 | excksel).unwrap();
        write(CLKSEL0, CLKSEL0_RCE | CLKSEL0_EXTE)
    };
    let fault = PeripheralFault::Undefined {
        what: "starting a clock that the board does not have (CLKSEL0 EXTE)",
    };
    assert_eq!(start(0b0000), Err(fault), "an external clock");
    let fault = start(0b1100).unwrap_err();
    let refused = "a crystal outside the range EXCKSEL selects (CLKSEL1)";
    let PeripheralFault::Circuit { what, .. } = fault else { panic!("{fault}") };
    assert_eq!(what, refused, "3 to 8 MHz");
}

/// Section 6.7: the clock switch can only start the RC oscillator, an
/// external clock and the low power crystal oscillator. Section 6.11.2
/// allows the RC oscillator's CKSEL as EXCKSEL, without saying what it does.
#[test]
fn excksel_selects_only_what_the_clock_switch_can_start() {
    let start = |excksel: u8| {
        let mut switch = on_the_rc_oscillator();
        write(&mut switch, CLKSEL1, 0b0010_0000 | excksel, Time::ZERO).unwrap();
        write(&mut switch, CLKSEL0, CLKSEL0_RCE | CLKSEL0_EXTE, Time::ZERO)
    };
    let fault = PeripheralFault::Undefined {
        what: "an EXCKSEL that the clock switch cannot start (CLKSEL1)",
    };
    for excksel in [0b0001, 0b0011, 0b0100, 0b0101, 0b0110, 0b0111] {
        assert_eq!(start(excksel), Err(fault.clone()), "EXCKSEL {excksel:04b}");
    }
    let fault = PeripheralFault::Unmodelled {
        what: "the RC oscillator as the external clock (CLKSEL1 EXCKSEL)",
    };
    assert_eq!(start(0b0010), Err(fault));
}

/// Selecting a clock source that is not running is a fault.
///
/// Section 6.11.1: "The firmware has to check if the clock is correctly
/// started before selected it."
#[test]
fn selecting_a_clock_that_is_not_running_is_a_fault() {
    let mut switch = on_the_crystal();
    let fault = PeripheralFault::Undefined {
        what: "selecting a clock source that is not running (CLKSEL0 CLKS)",
    };
    let clksel0 = CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS;
    assert_eq!(write(&mut switch, CLKSEL0, clksel0, Time::ZERO), Ok(()));
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_RCE | CLKSEL0_EXTE, at_ns(749)), Err(fault));
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_RCE | CLKSEL0_EXTE, at_ns(750)), Ok(()));
    assert_eq!(switch.source(), RC_HZ.into());
}

/// Stopping the clock source the CPU runs on is a fault: section 6.10 stops
/// a source only after selecting the other.
#[test]
fn stopping_the_clock_the_cpu_runs_on_is_a_fault() {
    let fault =
        PeripheralFault::Undefined { what: "stopping the clock source the CPU runs on (CLKSEL0)" };
    let mut switch = on_the_crystal();
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_CLKS, Time::ZERO), Err(fault.clone()));
    let mut switch = on_the_rc_oscillator();
    assert_eq!(write(&mut switch, CLKSEL0, 0, Time::ZERO), Err(fault));
}

/// Selecting the other source and stopping the one before in one write
/// works, once the other runs: the steps of section 6.10.1 in one.
#[test]
fn one_write_can_select_one_source_and_stop_the_other() {
    let mut switch = on_the_crystal();
    let clksel0 = CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS;
    assert_eq!(write(&mut switch, CLKSEL0, clksel0, Time::ZERO), Ok(()));
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_RCE, at_ns(750)), Ok(()));
    assert_eq!(clksta(&switch, at_ns(750)), CLKSTA_RCON);
    assert_eq!(switch.source(), RC_HZ.into());
}

/// Section 6.5.2: "the OSCCAL value has the same effect on both 8MHz and 1MHz"
/// outputs, so an oscillator that is 1 % fast at one is at the other.
#[test]
fn rcfreq_keeps_the_rc_oscillator_off_by_the_same_factor() {
    let rc = Rate { hz: 8_080_000, nominal_hz: RC_HZ };
    let mut switch = ClockSwitch::new(Fused { source: rc, rc, ..fused(0b0010, 0b10) });
    assert_eq!(switch.source(), rc);
    assert_eq!(write(&mut switch, RCCTRL, RCCTRL_RCFREQ, Time::ZERO), Ok(()));
    assert_eq!(switch.source(), Rate { hz: 1_010_000, nominal_hz: RC_1MHZ_HZ });
}

/// Section 6.5.2: with RCFREQ set, "the RC output frequency is 1MHz".
#[test]
fn rcfreq_runs_the_rc_oscillator_at_1_mhz() {
    let mut switch = on_the_rc_oscillator();
    assert_eq!(write(&mut switch, RCCTRL, RCCTRL_RCFREQ, Time::ZERO), Ok(()));
    assert_eq!(switch.read(RCCTRL, Time::ZERO), Ok(RCCTRL_RCFREQ));
    assert_eq!(switch.source(), RC_1MHZ_HZ.into());
    // 6 cycles at 1 MHz.
    let mut switch = on_the_crystal();
    assert_eq!(write(&mut switch, RCCTRL, RCCTRL_RCFREQ, Time::ZERO), Ok(()));
    let clksel0 = CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS;
    assert_eq!(write(&mut switch, CLKSEL0, clksel0, Time::ZERO), Ok(()));
    assert_eq!(clksta(&switch, at_ns(5_999)), CLKSTA_EXTON);
    assert_eq!(clksta(&switch, at_ns(6_000)), CLKSTA_EXTON | CLKSTA_RCON);
}

/// Section 6.5.2: RCCTRL's bits 7 to 1 are reserved, "Do not set these
/// bits".
#[test]
fn setting_a_reserved_bit_of_rcctrl_is_a_fault() {
    let mut switch = on_the_rc_oscillator();
    let fault = PeripheralFault::Undefined { what: "setting a reserved bit of RCCTRL" };
    assert_eq!(write(&mut switch, RCCTRL, 0x02, Time::ZERO), Err(fault));
}

/// Section 6.11.2: changing RCCKSEL from 0010 "is prohibited because the
/// RC clock will not start".
#[test]
fn changing_rccksel_is_a_fault() {
    let mut switch = on_the_crystal();
    let fault = PeripheralFault::Undefined { what: "an RCCKSEL other than 0010 (CLKSEL1)" };
    assert_eq!(write(&mut switch, CLKSEL1, 0b0000_1111, Time::ZERO), Err(fault));
    assert_eq!(write(&mut switch, CLKSEL1, 0b0010_1110, Time::ZERO), Ok(()));
    assert_eq!(switch.read(CLKSEL1, Time::ZERO), Ok(0b0010_1110));
}

/// Section 6.11.1: bit 1 of CLKSEL0 is read-only. Section 6.11.3: every
/// bit of CLKSTA is.
#[test]
fn clksel0_bit_1_and_clksta_are_read_only() {
    let mut switch = on_the_crystal();
    let clksel0 = switch.read(CLKSEL0, Time::ZERO).unwrap();
    assert_eq!(write(&mut switch, CLKSEL0, clksel0 | 0b10, Time::ZERO), Ok(()));
    assert_eq!(switch.read(CLKSEL0, Time::ZERO), Ok(clksel0));
    assert_eq!(write(&mut switch, CLKSTA, 0xFF, Time::ZERO), Ok(()));
    assert_eq!(clksta(&switch, Time::ZERO), CLKSTA_EXTON);
}

/// Section 6.7: "The Low Frequency Crystal Oscillator must not be used with
/// this feature."
#[test]
fn the_clock_switch_with_the_low_frequency_crystal_is_a_fault() {
    let mut fused = fused(0b0100, 0b00);
    fused.source = 32_768.into();
    let mut switch = ClockSwitch::new(fused);
    let fault = PeripheralFault::Undefined {
        what: "the clock switch with the low-frequency crystal oscillator (CLKSEL0)",
    };
    assert_eq!(switch.read(CLKSTA, Time::ZERO), Err(fault.clone()));
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_RCE, Time::ZERO), Err(fault));
    assert_eq!(write(&mut switch, RCCTRL, RCCTRL_RCFREQ, Time::ZERO), Ok(()));
}

/// Atmel-7799E section 8.11 has the clock switch start and select the
/// external clock or low power oscillator, and table 8-1 gives the
/// ATmega16U2 a full swing crystal oscillator too, which the section does
/// not name.
#[test]
fn the_clock_switch_with_the_full_swing_crystal_is_a_fault() {
    let mut fused = fused(0b0111, 0b01);
    fused.source = 8_000_000.into();
    fused.clocks = crate::atmega16u2::device().clocks;
    let mut switch = ClockSwitch::new(fused);
    let fault = PeripheralFault::Undefined {
        what: "the clock switch with the full swing crystal oscillator (CLKSEL0)",
    };
    assert_eq!(switch.read(CLKSEL0, Time::ZERO), Err(fault.clone()));
    assert_eq!(write(&mut switch, CLKSEL0, CLKSEL0_RCE, Time::ZERO), Err(fault));
}

// ---- on the chip ----

/// PB0, high for one cycle of the CPU's clock, from its fourth cycle.
fn pulse(p: &mut crate::asm::Asm) {
    const DDRB: u16 = 0x04;
    const PORTB: u16 = 0x05;
    p.ldi(18, 1).ldi(19, 0).out(DDRB, 18).out(PORTB, 18).out(PORTB, 19);
}

/// When PB0 went high and how long it stayed so.
fn pulses(mcu: &Standalone) -> Vec<(Time, Time)> {
    let history = mcu.nets().history(mcu.pad("PB0").unwrap());
    let rises = history.iter().filter(|(_, level)| *level == Level::High);
    rises
        .map(|&(rise, _)| {
            let fall = history.iter().find(|&&(time, level)| time > rise && level == Level::Low);
            (rise, fall.unwrap().0 - rise)
        })
        .collect()
}

/// Switching from the crystal to the RC oscillator as section 6.10.1 does
/// runs the CPU at 8 MHz from the edge after CLKS is cleared.
///
/// Section 6.7 does not say how long the switch takes. The model switches
/// as the clock prescaler does.
#[test]
fn switching_to_the_rc_oscillator_runs_the_cpu_at_8_mhz() {
    let mut mcu = chip(CRYSTAL_CKSEL, |p| {
        let exsut = CRYSTAL_SUT << 4;
        pulse(p);
        p.ldi(16, exsut | CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS).sts(CLKSEL0, 16);
        let wait = p.here();
        p.lds(17, CLKSTA).cpi(17, CLKSTA_RCON | CLKSTA_EXTON).brne(wait);
        p.ldi(16, exsut | CLKSEL0_RCE | CLKSEL0_EXTE).sts(CLKSEL0, 16);
        p.ldi(16, exsut | CLKSEL0_RCE).sts(CLKSEL0, 16);
        pulse(p);
        p.lds(20, CLKSTA).halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), RC_HZ);
    assert_eq!(mcu.cpu.r[20], CLKSTA_RCON);
    let widths: Vec<_> = pulses(&mcu).into_iter().map(|(_, width)| width).collect();
    assert_eq!(widths, [Time::from_ps(62_500), Time::from_ps(125_000)]);
}

/// Switching from the RC oscillator to the crystal as section 6.10.2 does
/// waits for the crystal's start-up, 16K CK here (table 6-4), and runs the
/// CPU at 16 MHz from the edge after CLKS is set.
#[test]
fn switching_to_the_crystal_waits_for_it_and_runs_the_cpu_at_16_mhz() {
    let mut mcu = chip(0b0010, |p| {
        p.ldi(16, 0b0010_0000 | CRYSTAL_CKSEL).sts(CLKSEL1, 16);
        let exsut = CRYSTAL_SUT << 4;
        p.ldi(16, exsut | CLKSEL0_RCE | CLKSEL0_EXTE).sts(CLKSEL0, 16);
        let wait = p.here();
        p.lds(17, CLKSTA).cpi(17, CLKSTA_RCON | CLKSTA_EXTON).brne(wait);
        p.ldi(16, exsut | CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS).sts(CLKSEL0, 16);
        p.ldi(16, exsut | CLKSEL0_EXTE | CLKSEL0_CLKS).sts(CLKSEL0, 16);
        pulse(p);
        p.halt();
    });
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), CRYSTAL_HZ);
    let [(rise, width)] = pulses(&mcu)[..] else { panic!("one pulse") };
    assert_eq!(width, Time::from_ps(62_500));
    // 16K cycles at 16 MHz are 1.024 ms.
    assert!(rise > Time::from_us(1_024) && rise < Time::from_us(1_030), "{rise}");
}

/// What starting the crystal oscillator, for 8 to 16 MHz, comes to on `board`,
/// which runs from the RC oscillator, after `before`.
/// CLKSEL0 is at `clksel0`, and CLKSEL1 after it.
fn crystal_start(
    board: Board,
    clksel0: u16,
    before: impl FnOnce(&mut crate::asm::Asm),
) -> Result<Stop, String> {
    let mut mcu = build_for(board.fuse("CKSEL", 0b0010).skip_start_up(), |p| {
        before(p);
        p.ldi(16, 0b0010_0000 | CRYSTAL_CKSEL).sts(clksel0 + 1, 16);
        p.ldi(16, CLKSEL0_RCE | CLKSEL0_EXTE).sts(clksel0, 16).halt();
    });
    mcu.run(1000).map_err(|fault| fault.to_string())
}

/// The clock switch looks for the crystal as the firmware starts its
/// oscillator, so a board without one faults only then.
#[test]
fn starting_a_crystal_that_the_board_does_not_have_is_a_fault() {
    let board = || Board::new(atmega32u4::device());
    assert_eq!(crystal_start(board().crystal(CRYSTAL_HZ), CLKSEL0, |_| ()), Ok(Stop::Halted));
    let fault = crystal_start(board(), CLKSEL0, |_| ()).unwrap_err();
    assert!(fault.contains("a clock that the board does not have (CLKSEL0 EXTE)"), "{fault}");
}

/// Atmel-7766J figure 6-2: the low power crystal oscillator has a capacitor
/// from either pin to ground.
#[test]
fn starting_a_crystal_without_load_capacitors_is_a_finding() {
    let crystal = Crystal::new(Frequency::from_hz(CRYSTAL_HZ));
    let board = Board::new(atmega32u4::device()).crystal_alone(crystal);
    let fault = crystal_start(board, CLKSEL0, |_| ()).unwrap_err();
    let what = "the low power crystal oscillator started without a load capacitor on XTAL1";
    assert!(fault.contains(what), "{fault}");
}

/// Atmel-7799E section 2.2.14: XTAL2 is PC0 on the ATmega16U2, which port C
/// drives as an output while the fuses select the RC oscillator.
#[test]
fn starting_the_crystal_with_xtal2_driven_by_its_port_is_a_fault() {
    const DDRC: u16 = 0x07;
    // Section 8.11.1.
    const CLKSEL0: u16 = 0xD0;
    let board = || Board::new(crate::atmega16u2::device()).crystal(CRYSTAL_HZ);
    assert_eq!(crystal_start(board(), CLKSEL0, |_| ()), Ok(Stop::Halted));
    let fault = crystal_start(board(), CLKSEL0, |p| _ = p.ldi(18, 1).out(DDRC, 18)).unwrap_err();
    assert!(fault.contains("U1 (ATmega16U2-AU) on the board, a driver"), "{fault}");
}

/// RCFREQ slows the CPU to 1 MHz from the edge after the write, when it
/// runs on the RC oscillator.
#[test]
fn rcfreq_slows_a_cpu_on_the_rc_oscillator_to_1_mhz() {
    let mut mcu = chip(0b0010, |p| {
        pulse(p);
        p.ldi(16, RCCTRL_RCFREQ).sts(RCCTRL, 16);
        pulse(p);
        p.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), RC_1MHZ_HZ);
    let widths: Vec<_> = pulses(&mcu).into_iter().map(|(_, width)| width).collect();
    assert_eq!(widths, [Time::from_ns(125), Time::from_us(1)]);
}

/// A reset starts the clock switch again as the fuses select, and the CPU
/// on their clock.
#[test]
fn a_reset_returns_to_the_clock_the_fuses_select() {
    let mut mcu = chip(CRYSTAL_CKSEL, |p| {
        p.ldi(16, CLKSEL0_RCE | CLKSEL0_EXTE | CLKSEL0_CLKS).sts(CLKSEL0, 16);
        let wait = p.here();
        p.lds(17, CLKSTA).cpi(17, CLKSTA_RCON | CLKSTA_EXTON).brne(wait);
        p.ldi(16, CLKSEL0_RCE).sts(CLKSEL0, 16).halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.chip.clock().hz(), RC_HZ);
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.chip.clock().hz(), CRYSTAL_HZ);
    assert_eq!(mcu.read(u32::from(CLKSTA), Size::Byte), Ok(u32::from(CLKSTA_EXTON)));
}

/// Sections 7.3 and 7.5: the sleep modes that stop the main clock stop the RC
/// oscillator, which takes 6 CK to start again (table 6-8), also from standby
/// mode, which keeps the crystal's running. The one selected runs as the chip
/// does.
#[test]
fn after_a_sleep_the_source_not_selected_starts_again() {
    let woken = Time::from_ms(1);
    let mut switch = on_the_crystal();
    let both = switch.read(CLKSEL0, Time::ZERO).unwrap() | CLKSEL0_RCE;
    write(&mut switch, CLKSEL0, both, Time::ZERO).unwrap();
    switch.restart(woken, Time::ZERO);
    assert_eq!(clksta(&switch, woken + at_ns(749)), CLKSTA_EXTON);
    assert_eq!(clksta(&switch, woken + at_ns(750)), CLKSTA_EXTON | CLKSTA_RCON);

    // One that is not enabled stays off.
    let mut switch = on_the_crystal();
    switch.restart(woken, Time::ZERO);
    assert_eq!(clksta(&switch, Time::from_ms(2)), CLKSTA_EXTON);

    // The crystal, with 16K CK of 16 MHz (table 6-4), takes 10 us to oscillate.
    let mut switch = on_the_rc_oscillator();
    let clksel1 = CLKSEL1_RCCKSEL | CRYSTAL_CKSEL;
    write(&mut switch, CLKSEL1, clksel1, Time::ZERO).unwrap();
    let both = CRYSTAL_SUT << 4 | CLKSEL0_RCE | CLKSEL0_EXTE;
    write(&mut switch, CLKSEL0, both, Time::ZERO).unwrap();
    switch.restart(woken, Time::from_us(10));
    assert_eq!(clksta(&switch, woken + at_ns(1_033_999)), CLKSTA_RCON);
    assert_eq!(clksta(&switch, woken + at_ns(1_034_000)), CLKSTA_EXTON | CLKSTA_RCON);
}
