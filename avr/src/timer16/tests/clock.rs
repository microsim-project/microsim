//! Timer/Counter1 where T1 carries a clock: it counts as it does when each edge
//! of the clock is driven on its own, which is what the other tests test.

use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;

use super::*;
use crate::chip::{Standalone, Stop};
use crate::testing::{build_for, crystal};

const MHZ: u64 = 1_000_000;

/// Where the program has the handler that every vector jumps to.
const HANDLER: u16 = 128;

/// What T1 carries from a time on.
#[derive(Clone, Copy, Debug)]
enum Carries {
    Level(Drive),
    /// A clock of so many hertz over a divider, with a rising edge at a time.
    Clock(u64, u32, Time),
}

impl Carries {
    fn drive(self) -> Drive {
        match self {
            Carries::Level(drive) => drive,
            Carries::Clock(hz, divider, from) => {
                Drive::Clock(Square::new(Frequency::from_hz(hz), from).divided_by(divider))
            }
        }
    }

    /// The same as drives of one level each, from `start` to `end`.
    fn levels(self, start: Time, end: Time) -> Vec<(Time, Drive)> {
        let (hz, divider, from) = match self {
            Carries::Level(drive) => return vec![(start, drive)],
            Carries::Clock(hz, divider, from) => (hz, divider, from),
        };
        let time = |edge: u64| {
            let ps = u128::from(edge) * u128::from(divider) * 1_000_000_000_000;
            from + Time::from_ps((ps / (2 * u128::from(hz))) as u64)
        };
        let level = |edge: u64| if edge.is_multiple_of(2) { Drive::High } else { Drive::Low };
        let edges = (0..).map(|edge| (time(edge), level(edge))).take_while(|&(at, _)| at < end);
        let (before, after): (Vec<_>, Vec<_>) = edges.partition(|&(at, _)| at <= start);
        let first = before.last().map_or(Drive::Low, |&(_, level)| level);
        [(start, first)].into_iter().chain(after).collect()
    }
}

/// How the program sets up the timer.
#[derive(Clone, Copy, Debug)]
struct Setup {
    tccra: u8,
    tccrb: u8,
    ocra: u16,
    ocrb: u16,
    timsk: u8,
    /// CLKPS, for the program to write to CLKPR a while after it starts the
    /// timer.
    clkps: Option<u8>,
}

/// CTC mode counting rising edges, with OC1A and OC1B toggling and an interrupt
/// for OCR1A.
const CTC: Setup =
    Setup { tccra: 0x50, tccrb: WGM12 | 7, ocra: 4, ocrb: 2, timsk: OCFA, clkps: None };

/// An ATmega328P at 16 MHz with a driver on T1, whose program runs the timer as
/// `setup` says. The handler toggles PB5.
fn chip(setup: Setup) -> (Standalone, DriverId) {
    let mut mcu = build_for(crystal(16 * MHZ), |a| {
        a.jmp(HANDLER + 2);
        while a.here() < HANDLER {
            a.jmp(HANDLER);
        }
        a.sbi(0x03, 5).reti();
        // OC1A on PB1 and OC1B on PB2.
        a.sbi(0x04, 1).sbi(0x04, 2).sbi(0x04, 5);
        for (low, value) in [(OCR1AL, setup.ocra), (OCR1BL, setup.ocrb)] {
            a.ldi(16, (value >> 8) as u8).sts(low + 1, 16).ldi(16, value as u8).sts(low, 16);
        }
        for (register, value) in
            [(TIMSK1, setup.timsk), (TCCR1A, setup.tccra), (TCCR1B, setup.tccrb)]
        {
            a.ldi(16, value).sts(register, 16);
        }
        a.sei();
        if let Some(clkps) = setup.clkps {
            a.ldi(24, 0).ldi(25, 4);
            let wait = a.here();
            a.sbiw(24, 1).brne(wait);
            a.ldi(16, 0x80).ldi(17, clkps).sts(0x61, 16).sts(0x61, 17);
        }
        let top = a.here();
        a.nop().rjmp(top);
    });
    let net = mcu.pad("PD5").unwrap();
    let mut part = mcu.sim.component_build("X1", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// All that the timer does in a run to `end`, a line each: its count and flags
/// at a few times, the changes of its outputs and of the handler's pin, and the
/// findings.
fn observe(setup: Setup, drives: &[(Time, Drive)], end: Time) -> Vec<String> {
    let (mut mcu, driver) = chip(setup);
    for kind in [FindingKind::PulseDuration, FindingKind::SetupTime, FindingKind::FloatingInput] {
        mcu.sim.allow(kind);
    }
    for &(time, drive) in drives {
        mcu.driver_schedule(driver, drive, time);
    }
    let mut seen = Vec::new();
    for part in 1..=7 {
        let stop = mcu.advance_to(Time::from_ps(end.as_ps() / 7 * part));
        assert_eq!(stop, Ok(Stop::Deadline));
        for addr in [TCNT1L, TCNT1H, TIFR1] {
            let value = mcu.read(u32::from(addr), Size::Byte).unwrap();
            seen.push(format!("{addr:#x} is {value} in part {part}"));
        }
    }
    for pin in ["PB1", "PB2", "PB5"] {
        let net = mcu.pad(pin).unwrap();
        let changes = mcu.nets().history(net).iter();
        seen.extend(changes.map(|(time, level)| format!("{pin} is {level:?} from {time:?}")));
    }
    seen.extend(mcu.sim.findings().iter().map(|finding| format!("{finding:?}")));
    seen
}

/// Check that the timer does the same with what `carries` puts on T1, each from
/// a time on, and with the edges of it one by one.
#[track_caller]
fn check(setup: Setup, carries: &[(Time, Carries)]) {
    let end = Time::from_us(1_500);
    let whole: Vec<_> = carries.iter().map(|&(time, carries)| (time, carries.drive())).collect();
    // The chip ends an instruction that it has begun.
    let past = end + Time::from_us(10);
    let ends = carries[1..].iter().map(|&(time, _)| time).chain([past]);
    let levels =
        carries.iter().zip(ends).flat_map(|(&(from, carries), to)| carries.levels(from, to));
    let levels: Vec<_> = levels.collect();
    let (whole, single) = (observe(setup, &whole, end), observe(setup, &levels, end));
    let same = whole.iter().zip(&single).take_while(|(whole, single)| whole == single).count();
    assert!(
        whole.len() == single.len() && same == whole.len(),
        "{setup:?} with {carries:?}: {:?} instead of {:?}",
        whole.get(same),
        single.get(same),
    );
}

const FROM: Time = Time::from_ps(12_345);

/// From a clock far slower than the chip's to one whose half period is hardly
/// longer than a cycle, and one with a divider.
const CLOCKS: [(u64, u32); 7] = [
    (32_768, 1),
    (MHZ, 1),
    (3_333_333, 1),
    (4 * MHZ, 1),
    (16 * MHZ, 3),
    (7_900_000, 1),
    (7_999_999, 1),
];

#[test]
fn a_clock_on_t1_counts_as_its_edges_do() {
    for (hz, divider) in CLOCKS {
        for cs in [6, 7] {
            let setup = Setup { tccrb: WGM12 | cs, ..CTC };
            check(setup, &[(Time::ZERO, Carries::Clock(hz, divider, FROM))]);
        }
    }
}

/// Fast PWM, phase correct PWM and normal mode, with other flags.
#[test]
fn a_clock_on_t1_counts_in_every_kind_of_mode() {
    let setups = [
        Setup { tccra: 0xA3, tccrb: WGM12 | WGM13 | 7, ocra: 9, ocrb: 3, timsk: TOV, clkps: None },
        Setup { tccra: 0xB3, tccrb: WGM13 | 6, ocra: 7, ocrb: 5, timsk: OCFB, clkps: None },
        Setup { tccra: 0x40, tccrb: 7, ocra: 50, ocrb: 100, timsk: OCFA | OCFB, clkps: None },
        Setup { tccra: 0, tccrb: 7, ocra: 50, ocrb: 100, timsk: 0, clkps: None },
    ];
    for setup in setups {
        for (hz, divider) in [(MHZ, 1), (16 * MHZ, 3)] {
            check(setup, &[(Time::ZERO, Carries::Clock(hz, divider, FROM))]);
        }
    }
}

/// Clocks that start while T1 is high or low, in the middle of a period or with
/// a pulse too short to count, and that end or become another.
#[test]
fn a_clock_on_t1_that_starts_and_ends_counts_as_its_edges_do() {
    let us = Time::from_us;
    let clock = |hz, from| Carries::Clock(hz, 1, from);
    let (high, low) = (Carries::Level(Drive::High), Carries::Level(Drive::Low));
    for offset in (0..1_000_000).step_by(77_777) {
        let at = |us: u64| Time::from_us(us) + Time::from_ps(offset);
        for level in [high, low] {
            check(
                CTC,
                &[
                    (Time::ZERO, level),
                    (at(100), clock(MHZ, us(100))),
                    (at(300), clock(3_000_000, us(100))),
                    (at(301), clock(MHZ, us(3))),
                    (at(600), level),
                    (at(601), clock(MHZ, us(700))),
                    (at(900), clock(2 * MHZ, us(3))),
                    (at(1_000), Carries::Level(Drive::HighZ)),
                    (at(1_100), clock(500_000, us(1))),
                ],
            );
        }
    }
}

/// The edges come at other cycles once the chip's clock changes. At 1 MHz the
/// faster clock is too fast to count.
#[test]
fn a_clock_on_t1_counts_across_a_change_of_the_chip_s_clock() {
    for clkps in [1, 4] {
        for hz in [32_768, 100_000, MHZ] {
            for timsk in [0, OCFA] {
                let setup = Setup { clkps: Some(clkps), timsk, tccra: 0x10, ..CTC };
                check(setup, &[(Time::ZERO, Carries::Clock(hz, 1, FROM))]);
            }
        }
    }
}

/// A timer that nothing waits for lets a chip sleep that has nothing else to
/// do, as with the prescaler, and still counts the clock.
#[test]
fn a_clock_on_t1_that_raises_no_interrupt_wakes_nothing() {
    let mut bench = bench();
    bench.start(7, 0, 10);
    let clock = Square::new(Frequency::from_hz(4 * MHZ), Time::ZERO);
    bench.t1(Drive::Clock(clock), bench.clock.time_of_edge(20));
    bench.run_to(100);
    assert_eq!(bench.at(100, |timer, cx| timer.next_wake(100, cx)), None);
    let before = bench.read16(TCNT1L, 100);
    let hour = 3_600 * 16 * MHZ;
    let counts = (4 * MHZ * 3_600 - 1_000) as u16;
    assert_eq!(bench.read16(TCNT1L, hour + 100 - 4_000), before.wrapping_add(counts));
}

/// An hour of a clock that started since the timer last ran is no more work
/// than a cycle of it.
#[test]
fn a_timer_catches_up_with_an_hour_of_a_clock_at_once() {
    let mut bench = bench();
    bench.start(7, 0, 10);
    let start = bench.clock.time_of_edge(20);
    bench.t1(Drive::Clock(Square::new(Frequency::from_hz(4 * MHZ), start)), start);
    // A rising edge every 4 cycles, each counted 3 cycles after.
    let edges = 3_600 * 4 * MHZ;
    assert_eq!(bench.read16(TCNT1L, 20 + 4 * edges + 2), edges as u16);
    assert_eq!(bench.read16(TCNT1L, 20 + 4 * edges + 3), (edges + 1) as u16);
}

/// A flag that raises an interrupt is what the timer wakes for next, however
/// long the clock takes to raise it. Section 17.3: the count comes 3 cycles
/// after an edge at a clock edge.
#[test]
fn a_clock_on_t1_wakes_the_timer_for_the_count_that_raises_a_flag() {
    let mut bench = bench();
    bench.write(TIMSK1, TOV, 0).unwrap();
    bench.t1(Drive::Clock(Square::new(Frequency::from_hz(MHZ), Time::ZERO)), Time::ZERO);
    bench.start(7, 0, 100);
    // The first edge that counts is at cycle 112, and the last of 65536 raises
    // TOV1, which is visible a cycle after.
    let raised = 112 + 16 * 65_535 + 3;
    assert_eq!(bench.at(100, |timer, cx| timer.next_wake(100, cx)), Some(raised + 1));
    assert_eq!(bench.read(TIFR1, raised - 1), 0);
    assert_eq!(bench.read(TIFR1, raised), TOV);
}

/// The count every few cycles and the findings of a timer that counts what T1
/// carries, each from a time on, up to `end`.
///
/// This has no CPU, as one sees a change that comes in the middle of an
/// instruction late, but knows the edges of a clock.
fn count(drives: &[(Time, Drive)], end: Time) -> (Vec<u16>, Vec<(FindingKind, Time)>) {
    let mut bench = bench();
    for &(time, drive) in drives {
        bench.t1(drive, time);
    }
    bench.start(7, 0, 10);
    let cycles = (11..bench.clock.edge_at_or_after(end)).step_by(7);
    let counts = cycles.map(|cycle| bench.read16(TCNT1L, cycle)).collect();
    (counts, bench.findings.iter().map(|finding| (finding.kind, finding.time)).collect())
}

/// Section 17.3: a half period not longer than a cycle is a finding, and the
/// synchroniser misses edges, the same ones as of any other pulses.
#[test]
fn a_clock_on_t1_too_fast_to_count_misses_the_edges_that_pulses_do() {
    let end = Time::from_us(50);
    for mhz in [8, 9, 11, 13, 16, 17, 20, 21, 32, 33, 50] {
        for from in [12_345, 31_250, 70_000, 99_999] {
            let clock = Carries::Clock(mhz * MHZ, 1, Time::from_ps(from));
            let whole = count(&[(Time::ZERO, clock.drive())], end);
            assert!(!whole.1.is_empty(), "{mhz} MHz from {from} ps");
            assert_eq!(whole, count(&clock.levels(Time::ZERO, end), end), "{mhz} MHz from {from}");
        }
    }
}

/// The edge detector catches up with all that T1 has carried since it last
/// ran, whichever clocks those were.
#[test]
fn a_timer_that_catches_up_counts_each_clock_that_t1_has_carried() {
    let ns = Time::from_ns;
    let clocks = [(3 * MHZ, 100), (20 * MHZ, 40), (MHZ, 7_000), (7 * MHZ, 5), (100, 0)];
    for length in (1_000..1_100).step_by(3) {
        let start = |index: usize| ns(300 + length * index as u64);
        let end = start(clocks.len());
        let carries = clocks.map(|(hz, from)| Carries::Clock(hz, 1, ns(from)));
        let whole: Vec<_> =
            carries.iter().enumerate().map(|(i, carries)| (start(i), carries.drive())).collect();
        let single: Vec<_> = (carries.iter().enumerate())
            .flat_map(|(i, carries)| carries.levels(start(i), start(i + 1)))
            .collect();
        assert_eq!(count(&whole, end), count(&single, end), "{length} ns each");
        // The same with nothing read until the end.
        let last = |drives: &[(Time, Drive)]| {
            let mut bench = bench();
            drives.iter().for_each(|&(time, drive)| bench.t1(drive, time));
            bench.start(7, 0, 1);
            let cycle = bench.clock.edge_at_or_after(end);
            (bench.read16(TCNT1L, cycle), bench.finding_kinds())
        };
        assert_eq!(last(&whole), last(&single), "{length} ns each");
    }
}

/// DS40002061B section 17.3: "The T1/T0 pin is sampled once every system clock
/// cycle by the pin synchronization logic", whatever ICP1 does. Here ICP1
/// changes in the same cycle as T1, shortly before it.
#[test]
fn an_edge_on_t1_counts_whatever_icp1_does_in_the_same_cycle() {
    let run = |icp: bool| {
        let (mut mcu, t1) = chip(Setup { timsk: ICF, ..CTC });
        mcu.sim.allow(FindingKind::FloatingInput);
        let net = mcu.pad("PB0").unwrap();
        let mut part = mcu.sim.component_build("X2", None).on(mcu.rails);
        let button = part.driver_add(net, Electrical::PLACEHOLDER);
        mcu.driver_schedule(button, Drive::Low, Time::ZERO);
        mcu.driver_schedule(t1, Drive::Low, Time::ZERO);
        mcu.start().unwrap();
        for edge in 0..40 {
            let drive = if edge % 2 == 0 { Drive::High } else { Drive::Low };
            // Tenths of the cycle after edge 200 and every 50 from there.
            let at =
                |tenths: u64| mcu.time_of_cycle(200 + 50 * edge) + Time::from_ps(6_250 * tenths);
            let (first, second) = (at(2), at(4));
            if icp {
                mcu.driver_schedule(button, drive, first);
            }
            mcu.driver_schedule(t1, drive, second);
        }
        assert_eq!(mcu.advance_to(mcu.time_of_cycle(2400)), Ok(Stop::Deadline));
        let count = mcu.read(u32::from(TCNT1L), Size::Byte).unwrap();
        let outputs = ["PB1", "PB2"].map(|pin| {
            let net = mcu.pad(pin).unwrap();
            mcu.nets().history(net).to_vec()
        });
        (count, outputs)
    };
    assert_eq!(run(true), run(false));
}
