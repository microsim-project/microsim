//! The reset logic, at the pins: the start-up time after power-on and the
//! RESET pin, DS40002061B sections 11.1, 11.3, 11.4 and 14.3.2.

use microsim_asm::avr_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_desc::{Limits, Parameter};

use super::*;
use crate::atmega328p::{self, Standalone, Stop};
use crate::chip::Avr;
use crate::device::Device;
use crate::system::{MCUSR, MCUSR_EXTRF, MCUSR_PORF};
use crate::testing::{Board, crystal, elf_load_for, in_atmega328p, part_between};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560};

/// Turns PB5 on and spins.
const PB5_ON: &[u8] = avr_asm!(
    "
        sbi DDRB, 5
        sbi PORTB, 5
    spin:
        rjmp spin
    "
);

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// What PB5 does from the start of [`PB5_ON`]: low, then high.
#[derive(Clone, Copy)]
struct Start([(Time, Level); 2]);

impl Start {
    /// The same, starting at `at`.
    fn at(self, at: Time) -> [(Time, Level); 2] {
        self.0.map(|(time, level)| (at + time, level))
    }
}

/// A chip of `config` running [`PB5_ON`] up to 10 µs, with a button on its
/// RESET pin that lets go. Returns it, PB5's net, the button, and what PB5
/// did after power-on.
fn chip(config: Board) -> (Standalone, NetId, DriverId, Start) {
    let mut mcu = elf_load_for(config, PB5_ON);
    let (pb5, pc6) = (mcu.pad("PB5").unwrap(), mcu.pad("PC6").unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
    assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
    let history = mcu.nets().history(pb5);
    assert_eq!(history.len(), 3);
    let start = Start([history[1], history[2]]);
    assert_eq!(start.0.map(|(_, level)| level), [Level::Low, Level::High]);
    (mcu, pb5, button, start)
}

/// PB5's changes after `from`.
fn since(mcu: &Standalone, pb5: NetId, from: Time) -> Vec<(Time, Level)> {
    mcu.nets().history(pb5).iter().copied().filter(|&(time, _)| time > from).collect()
}

/// Press the button from `from` to `to`.
fn press(mcu: &mut Standalone, button: DriverId, from: Time, to: Time) {
    mcu.driver_schedule(button, Drive::Low, from);
    mcu.driver_schedule(button, Drive::HighZ, to);
}

fn mcusr(mcu: &mut Standalone) -> u8 {
    mcu.read(u32::from(MCUSR), Size::Byte).unwrap() as u8
}

/// A 16 MHz crystal whose start-up time after reset is 19 CK, 1187.5 ns:
/// CKSEL0 = 1 and SUT = 01, DS80000855C section 3.1.2.
fn quick() -> Board {
    crystal(16_000_000).fuse("SUT", 0b01)
}

/// DS40002061B section 14.3.2: "When the RSTDISBL Fuse is unprogrammed,
/// the reset circuitry is connected to the pin, and the pin can not be used
/// as an I/O pin. If PC6 is used as a reset pin, DDC6, PORTC6 and PINC6
/// will all read 0." Figure 11-1: the pin has its pull-up.
#[test]
fn pc6_is_the_reset_pin_with_its_pull_up_and_reads_as_0_in_port_c() {
    let program = avr_asm!(
        "
            ldi r16, 0xFF
            out DDRC, r16
            out PORTC, r16
            nop
            in r20, PINC
            in r21, DDRC
            in r22, PORTC
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal(16_000_000), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!([mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.r[22]], [0x3F; 3]);
    assert_eq!(mcu.nets().level(mcu.pad("PC6").unwrap()), Level::High);
}

/// RESET, driven by a part whose low is `low` volts and high `high` volts
/// above GND, on a chip on 5 V, low from 20 to 40 µs: how the run to
/// 100 µs ends, and MCUSR then.
fn reset_between(low: f64, high: f64) -> (Result<Stop, Fault>, u8) {
    let mut mcu = elf_load_for(quick(), PB5_ON);
    let button = part_between(&mut mcu, 5.0, low, high, "PC6");
    mcu.driver_schedule(button, Drive::Low, us(20));
    mcu.driver_schedule(button, Drive::High, us(40));
    let run = mcu.advance_to(us(100));
    (run, mcusr(&mut mcu))
}

/// The kind of the finding a run ends with, and what noticed it.
fn finding(run: &Result<Stop, Fault>) -> (FindingKind, &'static str) {
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) = *run else {
        panic!("no finding: {run:?}")
    };
    (kind, by)
}

/// RESET reads low up to VIL2 and high from VIH2, and neither between
/// them, which is a finding.
///
/// DS40002061B table 30-1: VIL2 is 0.1 VCC and VIH2 0.9 VCC, 0.5 V and
/// 4.5 V at 5 V. Table 29-11 gives VRST, the threshold at which RESET rises,
/// as 0.2 to 0.9 VCC. The chip file takes the input's own VIL2, which is the
/// safer.
///
/// RESET's pull-up raises a low that a part drives a little, so the part
/// drives it from 0.49 V to read low.
#[test]
fn reset_reads_low_up_to_0v1_of_vcc_and_high_from_0v9_of_vcc() {
    assert_eq!(reset_between(0.49, 4.5), (Ok(Stop::Deadline), MCUSR_PORF | MCUSR_EXTRF));
    let unknown = (FindingKind::UnknownInput, "the RESET pin");
    assert_eq!(finding(&reset_between(0.6, 4.5).0), unknown, "low at 0.6 V");
    assert_eq!(finding(&reset_between(0.49, 4.4).0), unknown, "high at 4.4 V");
}

/// DS40002061B section 14.3.2: "When the RSTDISBL Fuse is programmed, this
/// pin functions as a normal I/O pin". It has no pull-up then, and a low
/// level on it resets nothing.
#[test]
fn with_rstdisbl_programmed_pc6_resets_nothing() {
    let mut mcu = elf_load_for(quick().program("RSTDISBL"), PB5_ON);
    let (pb5, pc6) = (mcu.pad("PB5").unwrap(), mcu.pad("PC6").unwrap());
    assert_eq!(mcu.nets().level(pc6), Level::Floating);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(since(&mcu, pb5, us(10)), []);
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
}

/// DS40002061B section 11.4: "An External Reset is generated by a low level
/// on the RESET pin." Section 11.1: "The I/O ports of the AVR are
/// immediately reset to their initial state when a reset source goes
/// active." The core does not run while the pin is low, and EXTRF is set
/// (section 11.9.1).
#[test]
fn a_low_level_on_reset_resets_the_chip_at_once_and_holds_it() {
    let (mut mcu, pb5, button, _) = chip(quick());
    mcu.driver_schedule(button, Drive::Low, us(20));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(since(&mcu, pb5, us(10)), [(us(20), Level::Floating)]);
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.cpu.pc, 0);
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF);
}

/// DS40002061B section 11.4: "When the applied signal reaches the Reset
/// Threshold Voltage – VRST – on its positive edge, the delay counter starts
/// the MCU after the Time-out period – tTOUT – has expired." DS80000855C
/// section 3.1.2: with CKSEL0 = 1 and SUT = 01 that is 19 CK, 1187.5 ns at 16
/// MHz. Then the program runs from the start, as after power-on.
#[test]
fn the_chip_runs_again_the_start_up_time_after_reset_rises() {
    let (mut mcu, pb5, button, start) = chip(quick());
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    let [low, high] = start.at(us(40) + Time::from_ps(1_187_500));
    assert_eq!(since(&mcu, pb5, us(10)), [(us(20), Level::Floating), low, high]);
}

/// DS80000855C section 3.1.4 and DS40002061B table 9-2: the shipped chip, on
/// the internal RC oscillator with SUT = 10, stays in reset for 19 CK and tTOUT
/// after RESET rises: 2.375 µs at 8 MHz and 8K cycles of the watchdog
/// oscillator, which take 64 ms at 128 kHz. At 1 MHz the core starts at the
/// next cycle, 64.003 ms after the rise.
#[test]
fn a_shipped_chip_stays_in_reset_for_64_ms_after_reset_rises() {
    let (mut mcu, pb5, button, start) = chip(Board::new(atmega328p::device()).skip_start_up());
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(40 + 64_002)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(us(40 + 65_000)), Ok(Stop::Deadline));
    let [low, high] = start.at(us(40 + 64_003));
    assert_eq!(since(&mcu, pb5, us(10)), [(us(20), Level::Floating), low, high]);
}

/// A low level on RESET during the start-up time holds the chip in reset
/// again, and the start-up time starts over when it rises.
///
/// DS40002061B section 11.4: when RESET rises, "the delay counter starts the
/// MCU after the Time-out period – tTOUT – has expired" (figure 11-4).
#[test]
fn reset_low_again_during_the_start_up_time_starts_it_over() {
    // 19 CK and 512 cycles of the watchdog oscillator, 4 ms: DS80000855C
    // section 3.1.4 and DS40002061B table 9-2.
    let config = Board::new(atmega328p::device()).fuse("SUT", 0b01).skip_start_up();
    let (mut mcu, pb5, button, start) = chip(config);
    press(&mut mcu, button, us(20), us(40));
    press(&mut mcu, button, us(1_000), us(1_010));
    assert_eq!(mcu.advance_to(us(10_000)), Ok(Stop::Deadline));
    // 2.375 µs and 4 ms after 1010 µs, at the next cycle.
    let [low, high] = start.at(us(1_010 + 4_003));
    assert_eq!(since(&mcu, pb5, us(10)), [(us(20), Level::Floating), low, high]);
}

/// DS40002061B table 29-11: tRST, the minimum pulse width on RESET, is
/// 2.5 µs. Section 11.4: "Shorter pulses are not ensured to generate a
/// reset."
#[test]
fn a_reset_pulse_shorter_than_trst_is_a_finding() {
    let (mut mcu, _, button, _) = chip(quick());
    press(&mut mcu, button, us(20), us(20) + Time::from_ns(2_437));
    let finding = Finding::pulse_duration(mcu.pad("PC6").unwrap(), Time::from_ns(22_437), BY);
    let fault = ComponentFault::Finding {
        kind: FindingKind::PulseDuration,
        net: Some("PC6".into()),
        time: finding.time,
        by: BY,
    };
    assert_eq!(mcu.advance_to(us(100)), Err(in_atmega328p(fault)));

    let (mut mcu, _, button, _) = chip(quick());
    press(&mut mcu, button, us(20), us(20) + Time::from_ns(2_500));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));

    // A chip that was measured to need no more than 1 µs.
    let (mut mcu, _, button, _) = chip(quick().param("tRST", "1 us").unwrap());
    press(&mut mcu, button, us(20), us(21));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
}

/// tRST is 2.5 µs at most by DS40002061B table 29-11, DS40002065A table 29-3
/// and DS40002211A table 31-3, and typically 400 ns by Atmel-7766J table 29-3
/// and Atmel-7799E table 26-3, at 5 V and 25 °C.
#[test]
fn trst_is_as_each_chips_datasheet_has_it() {
    let trst = |device: &Device| {
        let trst = device.parameters.iter().find(|parameter| parameter.symbol == "tRST");
        trst.and_then(Parameter::time).unwrap()
    };
    let at_most = Limits { maximum: Some(ns(2_500)), minimum: None, typical: None };
    for device in [atmega328p::device(), atmega168p::device(), atmega2560::device()] {
        assert_eq!(trst(device), at_most, "{}", device.name);
    }
    let typically = Limits { typical: Some(ns(400)), minimum: None, maximum: None };
    for device in [atmega32u4::device(), atmega16u2::device()] {
        assert_eq!(trst(device), typically, "{}", device.name);
    }
}

/// A pulse that comes and goes between two cycles of the chip resets it
/// once, and is a finding once.
///
/// DS40002061B section 11.4: pulses longer than tRST "will generate a reset,
/// even if the clock is not running". This one is shorter than tRST, so it
/// is a finding as well.
#[test]
fn a_pulse_shorter_than_a_cycle_resets_the_chip_and_is_a_finding() {
    // 1 MHz, and 19 CK of the 8 MHz oscillator after reset: DS80000855C section
    // 3.1.4.
    let config = Board::new(atmega328p::device()).fuse("SUT", 0b00).skip_start_up();
    let (mut mcu, pb5, button, start) = chip(config);
    mcu.sim.allow(FindingKind::PulseDuration);
    press(&mut mcu, button, Time::from_ns(20_200), Time::from_ns(20_300));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    let pc6 = mcu.pad("PC6").unwrap();
    let component = mcu.sim.component_of(mcu.id.device());
    let finding = Finding::pulse_duration(pc6, Time::from_ns(20_300), BY);
    assert_eq!(mcu.sim.findings(), [finding.of(component)]);
    // Seen at the cycle at 21 µs, and let go 2.375 µs after the rise, at the
    // cycle at 23 µs.
    let [low, high] = start.at(us(23));
    assert_eq!(since(&mcu, pb5, us(10)), [(us(21), Level::Floating), low, high]);
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF);
}

/// A reset from elsewhere, after the RESET pin's is over, is not taken for
/// another one of the pin's.
#[test]
fn a_later_reset_is_not_taken_for_one_of_the_reset_pin() {
    let (mut mcu, _, button, _) = chip(quick());
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.reset(Reset::PowerOn), Ok(()));
    assert_eq!(mcu.advance_to(us(200)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
}

/// The start-up time follows a reset by the watchdog, from the end of its
/// pulse.
///
/// DS40002061B section 11.6: "it will generate a short reset pulse of one CK
/// cycle duration. On the falling edge of this pulse, the delay timer starts
/// counting the Time-out period tTOUT." CK is 62.5 ns at 16 MHz, and then
/// DS80000855C section 3.1.2 has 19 CK.
#[test]
fn the_start_up_time_follows_a_reset_by_the_watchdog() {
    for config in [quick(), quick().program("RSTDISBL")] {
        let mut mcu = elf_load_for(config, PB5_ON);
        let pb5 = mcu.pad("PB5").unwrap();
        assert_eq!(mcu.advance_to(us(20)), Ok(Stop::Deadline));
        assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
        assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
        let changes = since(&mcu, pb5, us(10));
        assert_eq!(changes[0], (us(20), Level::Floating));
        // SBI takes two cycles.
        assert_eq!(changes[1], (us(20) + Time::from_ps(62_500 * (1 + 19 + 2)), Level::Low));
        assert!(!mcu.chip.held_in_reset());
    }
}

/// CK is the clock source, not the divided clock: as shipped, with SUT = 00,
/// 20 of its cycles at 8 MHz end in the third cycle at 1 MHz.
#[test]
fn the_watchdogs_reset_pulse_counts_the_undivided_clock() {
    let config = Board::new(atmega328p::device()).fuse("SUT", 0b00).skip_start_up();
    let mut mcu = elf_load_for(config, PB5_ON);
    assert_eq!(mcu.advance_to(us(20)), Ok(Stop::Deadline));
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert_eq!(mcu.advance_to(us(22)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(us(24)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.running_since(), Some(23));
}

/// RESET low during the start-up time after the watchdog's reset holds the
/// chip, and the start-up time starts over when it rises: section 11.1, "after
/// all reset sources have gone inactive".
#[test]
fn reset_low_after_a_reset_by_the_watchdog_holds_the_chip() {
    let (mut mcu, _, button, _) = chip(quick());
    assert_eq!(mcu.advance_to(us(20)), Ok(Stop::Deadline));
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    press(&mut mcu, button, us(20) + Time::from_ns(500), us(40));
    assert_eq!(mcu.advance_to(us(40)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.running_since(), Some(40 * 16 + 19));
}

/// A reset from outside the chip, while the start-up time after the
/// watchdog's holds it, starts it at once.
#[test]
fn a_reset_from_outside_ends_the_hold_after_the_watchdogs() {
    let (mut mcu, ..) = chip(quick());
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert!(!mcu.chip.held_in_reset());
}

/// A RESET pin at a level nobody knows is a finding.
///
/// It may or may not reset the chip.
#[test]
fn reset_at_a_level_nobody_knows_is_a_finding() {
    let (mut mcu, _, button, _) = chip(quick());
    mcu.driver_schedule(button, Drive::Unknown, us(20));
    let fault = ComponentFault::Finding {
        kind: FindingKind::UnknownInput,
        net: Some("PC6".into()),
        time: us(20),
        by: BY,
    };
    assert_eq!(mcu.advance_to(us(100)), Err(in_atmega328p(fault)));
}

/// A pulse between two slow cycles of the chip still resets it for a cycle.
///
/// DS40002061B section 11.4: pulses longer than tRST "will generate a reset,
/// even if the clock is not running". Here the prescaler divides 16 MHz by
/// 256, so a cycle is 16 µs, and the pulse and the 1187.5 ns after it fit in
/// one.
#[test]
fn a_pulse_between_two_slow_cycles_resets_the_chip() {
    let program = avr_asm!(
        "
            ldi r16, 0x80
            ldi r17, 0x08
            sts CLKPR, r16
            sts CLKPR, r17
        spin:
            rjmp spin
        "
    );
    let mut mcu = elf_load_for(quick(), program);
    let pc6 = mcu.pad("PC6").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.clock().hz(), 62_500);
    press(&mut mcu, button, us(501), us(504));
    assert_eq!(mcu.advance_to(us(1_000)), Ok(Stop::Deadline));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF);
    assert_eq!(mcu.chip.clock().hz(), 62_500, "the program ran again after the reset");
}

/// When PB5 first changes in [`PB5_ON`] on a chip of `config`, which may
/// still be in reset at 100 ms.
fn pb5_starts(config: Board) -> Option<Time> {
    let mut mcu = elf_load_for(config, PB5_ON);
    let pb5 = mcu.pad("PB5").unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(100)), Ok(Stop::Deadline));
    mcu.nets().history(pb5).get(1).map(|&(time, _)| time)
}

/// How much later the first instruction runs on a chip of `config` than
/// at power-on.
fn start_up(config: Board) -> Time {
    let at_once = pb5_starts(config.clone().skip_start_up()).unwrap();
    pb5_starts(config).unwrap() - at_once
}

/// The same, in cycles of a clock of `hz`.
fn start_up_cycles(config: Board, hz: u64) -> u64 {
    let clock = Clock::new(hz);
    let at_once = pb5_starts(config.clone().skip_start_up()).unwrap();
    clock.edge_at_or_after(pb5_starts(config).unwrap()) - clock.edge_at_or_after(at_once)
}

/// An ATmega328P as shipped but with CKDIV8 unprogrammed, so that the
/// system clock is the clock source.
fn undivided() -> Board {
    Board::new(atmega328p::device()).unprogram("CKDIV8")
}

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// DS40002061B section 11.3: "Reaching the Power-on Reset threshold voltage
/// invokes the delay counter, which determines how long the device is kept
/// in RESET after VCC rise." DS80000855C section 3.1.4: as shipped, that
/// is 19 CK of the internal RC oscillator and 8K cycles of the watchdog
/// oscillator (table 9-2), 64 ms at 128 kHz. While it waits, the pins are in
/// their reset state (section 11.1) and MCUSR has PORF set (section 11.9.1).
#[test]
fn a_shipped_chip_runs_64_ms_after_power_on() {
    let mut mcu = elf_load_for(Board::new(atmega328p::device()), PB5_ON);
    let pb5 = mcu.pad("PB5").unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(64)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.nets().history(pb5), [(Time::ZERO, Level::Floating)]);
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
    // 2.375 µs at 8 MHz, and the next cycle of the 1 MHz system clock.
    assert_eq!(start_up(Board::new(atmega328p::device())), us(64_003));
}

/// DS80000855C section 3.1.4: the internal RC oscillator, 8 MHz.
#[test]
fn sut_selects_the_start_up_time_of_the_internal_rc_oscillator_after_power_on() {
    let rc = || undivided().fuse("CKSEL", 0b0010);
    assert_eq!(start_up(rc().fuse("SUT", 0b00)), ns(2_375));
    assert_eq!(start_up(rc().fuse("SUT", 0b01)), ns(4_002_375));
    assert_eq!(start_up(rc().fuse("SUT", 0b10)), ns(64_002_375));
}

/// The same table counts in CK, the oscillator's cycles: 19 of one that runs at
/// 7.2 MHz are 2.639 µs.
#[test]
fn the_start_up_time_follows_the_rc_oscillators_frequency() {
    let slow = undivided().fuse("SUT", 0b00).param("fRC", Param::Minimum).unwrap();
    assert_eq!(start_up_cycles(slow, 7_200_000), 19);
}

/// The description gives fWDT's typical value only, as DS40002061B does, so
/// that is what every choice for all parameters takes.
#[test]
fn the_start_up_time_takes_the_typical_watchdog_oscillator_under_every_choice() {
    for param in [Param::Minimum, Param::Typical, Param::Maximum, Param::Random, Param::Corner] {
        let config = undivided().fuse("SUT", 0b01).params(param);
        assert_eq!(start_up(config), ns(4_002_375), "{param:?}");
    }
    let typical = undivided().fuse("SUT", 0b01).param("fWDT", Param::Typical);
    assert_eq!(start_up(typical.unwrap()), ns(4_002_375));
}

/// DS40002061B section 9.2.2: tTOUT "is timed from the Watchdog Oscillator".
/// A chip whose oscillator was measured at 100 kHz takes 5.12 ms for 512
/// cycles.
#[test]
fn the_start_up_time_follows_a_measured_watchdog_oscillator() {
    let measured = undivided().fuse("SUT", 0b01).param("fWDT", "100 kHz").unwrap();
    assert_eq!(start_up(measured), ns(5_122_375));
}

#[test]
fn a_watchdog_oscillator_of_0_hz_is_refused() {
    let Err(error) = undivided().param("fWDT", "0 Hz").unwrap().build() else {
        panic!("the chip was built");
    };
    assert_eq!(
        error.to_string(),
        "cannot build the ATmega328P-AU: parameter fWDT: an oscillator does not run at 0 Hz"
    );
}

/// DS80000855C section 3.1.5: the 128 kHz internal oscillator, 19 CK and a
/// time-out of 4 ms or 64 ms. It is the watchdog oscillator (figure 9-1), so
/// those are 512 and 8192 cycles of the same clock.
#[test]
fn sut_selects_the_start_up_time_of_the_128_khz_oscillator_after_power_on() {
    let rc = || undivided().fuse("CKSEL", 0b0011);
    assert_eq!(start_up_cycles(rc().fuse("SUT", 0b00), 128_000), 19);
    assert_eq!(start_up_cycles(rc().fuse("SUT", 0b01), 128_000), 19 + 512);
    assert_eq!(start_up_cycles(rc().fuse("SUT", 0b10), 128_000), 19 + 8_192);
}

/// DS80000855C section 3.1.6: an external clock, here of 16 MHz.
#[test]
fn sut_selects_the_start_up_time_of_an_external_clock_after_power_on() {
    let clock = || undivided().external_clock(16_000_000).fuse("CKSEL", 0b0000);
    assert_eq!(start_up(clock().fuse("SUT", 0b00)), Time::from_ps(1_187_500));
    assert_eq!(start_up(clock().fuse("SUT", 0b01)), Time::from_ps(4_001_187_500));
    assert_eq!(start_up(clock().fuse("SUT", 0b10)), Time::from_ps(64_001_187_500));
}

/// DS80000855C section 3.1.3: the low-frequency crystal oscillator, 32.768 kHz.
/// 19 CK and 4 ms are 150.072 cycles, so the core starts at the next, 151. 19
/// CK and 64 ms are 2116.152.
#[test]
fn sut_selects_the_start_up_time_of_the_low_frequency_crystal_after_power_on() {
    let watch = || undivided().crystal(32_768).fuse("CKSEL", 0b0100);
    assert_eq!(start_up_cycles(watch().fuse("SUT", 0b00), 32_768), 19);
    assert_eq!(start_up_cycles(watch().fuse("SUT", 0b01), 32_768), 151);
    assert_eq!(start_up_cycles(watch().fuse("SUT", 0b10), 32_768), 2_117);
}

/// DS80000855C sections 3.1.1 and 3.1.2: a crystal, here of 16 MHz on the full
/// swing oscillator, by CKSEL0 and SUT.
#[test]
fn cksel0_and_sut_select_the_start_up_time_of_a_crystal_after_power_on() {
    let crystal = |cksel| undivided().crystal(16_000_000).fuse("CKSEL", cksel);
    let (ck, short, long) =
        (Time::from_ps(1_187_500), Time::from_ps(4_001_187_500), Time::from_ps(64_001_187_500));
    for (cksel, sut, time) in [
        (0b0110, 0b00, short),
        (0b0110, 0b01, long),
        (0b0110, 0b10, ck),
        (0b0110, 0b11, short),
        (0b0111, 0b00, long),
        (0b0111, 0b01, ck),
        (0b0111, 0b10, short),
        (0b0111, 0b11, long),
    ] {
        assert_eq!(start_up(crystal(cksel).fuse("SUT", sut)), time, "{cksel:04b} {sut:02b}");
    }
}

/// DS40002061B tables 9-12 and 9-14, note 1: "If the RSTDISBL fuse is
/// programmed, this start-up time will be increased to 14CK + 4.1ms to
/// ensure programming mode can be entered." DS80000855C sections 3.1.4 and
/// 3.1.5 make that 19 CK + 4 ms. The note does not say what becomes of 19 CK +
/// 65 ms. This model reads "increased" as a lower bound and keeps it. 4.1 ms is
/// table 9-2's typical time for 512 cycles of the watchdog oscillator, which
/// take 4 ms at 128 kHz. A crystal's start-up time does not change.
#[test]
fn rstdisbl_programmed_makes_the_internal_oscillators_wait_512_cycles_at_least() {
    let rc = |cksel, sut| undivided().fuse("CKSEL", cksel).fuse("SUT", sut).program("RSTDISBL");
    assert_eq!(start_up(rc(0b0010, 0b00)), ns(4_002_375));
    assert_eq!(start_up(rc(0b0010, 0b10)), ns(64_002_375));
    assert_eq!(start_up_cycles(rc(0b0011, 0b00), 128_000), 19 + 512);
    let crystal = undivided().crystal(16_000_000).fuse("CKSEL", 0b0111).fuse("SUT", 0b01);
    assert_eq!(start_up(crystal.program("RSTDISBL")), Time::from_ps(1_187_500));
}

/// DS40002061B section 11.3 and figure 11-3, "MCU Start-up, RESET Extended
/// Externally": with RESET low at power-on, the delay counter starts when it
/// rises. It is the power-on reset that is extended: MCUSR has PORF set, and
/// not EXTRF.
#[test]
fn reset_held_low_at_power_on_delays_the_start_until_it_rises() {
    // 19 CK and 512 cycles of the watchdog oscillator, on a 16 MHz crystal:
    // DS80000855C section 3.1.2.
    let config = || undivided().crystal(16_000_000).fuse("CKSEL", 0b0111).fuse("SUT", 0b10);
    let at_once = pb5_starts(config().skip_start_up()).unwrap();
    let mut mcu = elf_load_for(config(), PB5_ON);
    let (pb5, pc6) = (mcu.pad("PB5").unwrap(), mcu.pad("PC6").unwrap());
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
    mcu.drive(button, Drive::Low);
    mcu.driver_schedule(button, Drive::HighZ, Time::from_ms(10));
    assert_eq!(mcu.advance_to(Time::from_ms(14)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(Time::from_ms(20)), Ok(Stop::Deadline));
    let started = mcu.nets().history(pb5)[1].0;
    assert_eq!(started - at_once, Time::from_ms(10) + Time::from_ps(4_001_187_500));
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
    assert_eq!(mcu.sim.findings(), []);
}

/// With the start-up time skipped, the first instruction runs at power-on.
#[test]
fn a_chip_that_skips_the_start_up_time_runs_at_once() {
    let mut mcu = elf_load_for(undivided().crystal(16_000_000).skip_start_up(), PB5_ON);
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.step(), Ok(()));
    assert_eq!(mcu.cpu.pc, 1);
}

/// Counts its runs in r17 and in SRAM at 0x0100, and turns PB5 on.
const COUNTS: &[u8] = avr_asm!(
    "
        lds r16, 0x0100
        inc r16
        sts 0x0100, r16
        inc r17
        sbi DDRB, 5
        sbi PORTB, 5
    spin:
        rjmp spin
    "
);

/// `mcu` on 5 V, which it loses at 10 ms and has again at 50 ms.
fn power_cycle(mcu: &mut Standalone) {
    mcu.volts_set(5.0);
    mcu.sim.allow(FindingKind::Unpowered);
    assert_eq!(mcu.advance_to(Time::from_ms(10)), Ok(Stop::Deadline));
    mcu.volts_set(0.0);
    assert_eq!(mcu.advance_to(Time::from_ms(50)), Ok(Stop::Deadline));
    mcu.volts_set(5.0);
}

/// DS40002061B section 11.3: "The RESET signal is activated again, without any
/// delay, when VCC decreases below the detection level", and "Reaching the
/// Power-on Reset threshold voltage invokes the delay counter". DS80000855C
/// section 3.1.4: 19 CK and 512 cycles of the watchdog oscillator.
#[test]
fn a_chip_whose_supply_returns_starts_after_the_start_up_time_again() {
    let mut mcu = elf_load_for(undivided().fuse("SUT", 0b01), PB5_ON);
    let pb5 = mcu.pad("PB5").unwrap();
    let first = start_up(undivided().fuse("SUT", 0b01));
    power_cycle(&mut mcu);
    assert_eq!(mcu.nets().level(pb5), Level::Floating);
    assert_eq!(mcu.advance_to(Time::from_ms(53)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(Time::from_ms(60)), Ok(Stop::Deadline));
    let changes = since(&mcu, pb5, Time::from_ms(10));
    let at_once = pb5_starts(undivided().skip_start_up()).unwrap();
    assert_eq!(changes[0], (Time::from_ms(50) + first + at_once, Level::Low));
    assert_eq!(changes[1].1, Level::High);
}

/// SRAM and the registers hold nothing without power. Flash and the EEPROM
/// keep what they hold. DS40002061B section 11.9.1: a power-on reset sets PORF
/// and resets the other flags.
#[test]
fn a_chip_that_loses_its_supply_keeps_only_flash_and_eeprom() {
    let mut mcu = elf_load_for(undivided().crystal(16_000_000).skip_start_up(), COUNTS);
    mcu.eeprom_mut().contents_mut()[7] = 0x42;
    assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.advance_to(us(20)), Ok(Stop::Deadline));
    assert_eq!((mcu.mem.peek(0x0100), mcu.cpu.r[17]), (Some(2), 2), "a reset keeps both");
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF);
    power_cycle(&mut mcu);
    assert_eq!(mcu.advance_to(Time::from_ms(51)), Ok(Stop::Deadline));
    assert_eq!((mcu.mem.peek(0x0100), mcu.cpu.r[17]), (Some(1), 1));
    assert_eq!(mcu.eeprom_mut().contents_mut()[7], 0x42);
    assert_eq!(mcusr(&mut mcu), MCUSR_PORF);
}

/// RESET falls anywhere in a loop with an `sts`, which reaches its register in
/// its second cycle: a reset in its first abandons the access.
#[test]
fn a_reset_may_fall_in_any_part_of_an_instruction() {
    const STORES: &[u8] = avr_asm!(
        "
            ldi r16, 0x20
        again:
            sts 0x25, r16
            rjmp again
        "
    );
    for offset in (0..500).step_by(20) {
        let mut mcu = elf_load_for(quick(), STORES);
        let pc6 = mcu.pad("PC6").unwrap();
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let button = mcu.nets_mut().driver_add(pc6, bench, Electrical::PLACEHOLDER);
        press(&mut mcu, button, us(10) + ns(offset), us(15));
        assert_eq!(mcu.advance_to(us(30)), Ok(Stop::Deadline), "at 10 µs and {offset} ns");
        assert_eq!(mcusr(&mut mcu), MCUSR_PORF | MCUSR_EXTRF);
    }
}
