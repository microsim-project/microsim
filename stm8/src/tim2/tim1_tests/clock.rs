//! A clock on ETR or TI1 that clocks the counter: it counts as it does when
//! each edge of the clock is driven on its own, which is what the other tests
//! test.

use super::*;

const MHZ: u64 = 1_000_000;
/// CLK_CKDIVR, which reset sets to 0x18, HSI / 8, 2 MHz. With 0, fMASTER is 16
/// MHz. RM0016 rev 14 section 9.9.6.
const CLK_CKDIVR: u32 = 0x50C6;
/// TIM1_CCER1's CC1E. RM0016 rev 14 section 17.7.13.
const CC1E: u32 = 1 << 0;
/// TS = 100, TI1F_ED. Section 17.7.3.
const TI1F_ED: u32 = 0b100;

/// A core that sleeps in WFI again and again, and at 0x8080 the handler of
/// TIM1's interrupts, 11 and 12: `bcpl $5005,#0`, which toggles PB0, `mov
/// $5255,#0`, which clears TIM1_SR1, and `iret`.
const PROGRAM: &str =
    ":038000008F20FDD1\n:08803400820080808200808040\n:09808000901050053500525580A6\n:00000001FF\n";
const PB_DDR: u32 = 0x5007;
const PB_CR1: u32 = 0x5008;

/// What the board drives from a time on.
#[derive(Clone, Copy, Debug)]
enum Carries {
    Level(Drive),
    /// A clock of so many hertz, with a rising edge at a time.
    Clock(u64, Time),
}

impl Carries {
    fn drive(self) -> Drive {
        match self {
            Carries::Level(drive) => drive,
            Carries::Clock(hz, from) => Drive::Clock(Square::new(Frequency::from_hz(hz), from)),
        }
    }

    /// The same as drives of one level each, from `start` to `end`.
    fn levels(self, start: Time, end: Time) -> Vec<(Time, Drive)> {
        let (hz, from) = match self {
            Carries::Level(drive) => return vec![(start, drive)],
            Carries::Clock(hz, from) => (hz, from),
        };
        let time = |edge: u64| {
            let since = u128::from(edge) * 1_000_000_000_000 / (2 * u128::from(hz));
            from + Time::from_ps(since as u64)
        };
        let level = |edge: u64| if edge.is_multiple_of(2) { Drive::High } else { Drive::Low };
        let edges = (0..).map(|edge| (time(edge), level(edge))).take_while(|&(at, _)| at < end);
        let (before, after): (Vec<_>, Vec<_>) = edges.partition(|&(at, _)| at <= start);
        let first = before.last().map_or(Drive::Low, |&(_, level)| level);
        [(start, first)].into_iter().chain(after).collect()
    }
}

/// How TIM1 is set up, and what happens to it during a run.
#[derive(Clone, Copy, Debug)]
struct Setup {
    /// TIM1_ETR and TIM1_SMCR.
    etr: u32,
    smcr: u32,
    /// The pin with the clock: 0 for ETR and 1 for TI1.
    pin: usize,
    /// TIM1_CCER1.
    ccer1: u32,
    /// TIM1_CR1 but CEN, and whether that is set.
    cr1: u32,
    enabled: bool,
    psc: u32,
    ier: u32,
    ckdivr: u32,
    /// What is written during the run, a third into it.
    write: Option<(u32, u32)>,
    /// When the other of the two pins rises and falls.
    other: &'static [(Time, Drive)],
}

/// External clock mode 2.
const MODE_2: Setup = Setup {
    etr: ECE,
    smcr: 0,
    pin: 0,
    ccer1: 0,
    cr1: 0,
    enabled: true,
    psc: 0,
    ier: 0,
    ckdivr: 0x18,
    write: None,
    other: &[],
};

/// External clock mode 1, on TI1FP1 and on ETRF.
const MODE_1: Setup = Setup { etr: 0, smcr: slave(0b111, TI1FP1), pin: 1, ..MODE_2 };
const MODE_1_ETRF: Setup = Setup { etr: 0, smcr: slave(0b111, ETRF), ..MODE_2 };

const START: Time = Time::from_us(1);
const END: Time = Time::from_us(1_000);

/// All that the timer does in a run to `END`, a line each: its registers at a
/// few times, the changes of its channel 4, which has a pulse in each period of
/// 11 counts, and those of PB0, one for each interrupt.
fn observe(setup: Setup, drives: &[(Time, Drive)]) -> Vec<String> {
    let (mut mcu, drivers) = external_trigger(0, 0);
    mcu.load(&parse_ihex(PROGRAM).unwrap()).unwrap();
    write(&mut mcu, PB_DDR, 1);
    write(&mut mcu, PB_CR1, 1);
    mcu.sim.allow(FindingKind::ClockFrequency);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, CR1, setup.cr1);
    write16(&mut mcu, CNTRH, 0);
    write(&mut mcu, CLK_CKDIVR, setup.ckdivr);
    write16(&mut mcu, ARRH, 10);
    write16(&mut mcu, CCR4H, 4);
    write16(&mut mcu, PSCRH, setup.psc);
    write(&mut mcu, CCMR4, PWM1);
    write(&mut mcu, CCER2, 0x10);
    write(&mut mcu, BKR, MOE);
    write(&mut mcu, EGR, UG);
    write(&mut mcu, SR1, 0);
    write(&mut mcu, CCER1, setup.ccer1);
    write(&mut mcu, IER, setup.ier);
    write(&mut mcu, ETR, setup.etr);
    write(&mut mcu, SMCR, setup.smcr);
    write(&mut mcu, CR1, setup.cr1 | if setup.enabled { CEN } else { 0 });
    let begin = mcu.time_of_cycle(mcu.cycles());
    for &(time, drive) in drives {
        let drive = match drive {
            Drive::Clock(clock) => {
                Drive::Clock(Square::new(clock.frequency(), begin + clock.from()))
            }
            drive => drive,
        };
        mcu.schedule_drive(drivers[setup.pin], drive, begin + time);
    }
    for &(time, drive) in setup.other {
        mcu.schedule_drive(drivers[1 - setup.pin], drive, begin + time);
    }
    let mut seen = Vec::new();
    for part in 1..=9 {
        let time = begin + Time::from_ps(END.as_ps() / 9 * part);
        assert_eq!(mcu.run_to(time), Ok(Stop::Deadline));
        let (count, flags) = (read16(&mut mcu, CNTRH), read(&mut mcu, SR1));
        let cr1 = read(&mut mcu, CR1);
        seen.push(format!("CNT {count}, SR1 {flags:#x}, CR1 {cr1:#x} in part {part}"));
        write(&mut mcu, SR1, 0);
        if let Some((address, value)) = setup.write
            && part == 3
        {
            write(&mut mcu, address, value);
        }
    }
    // Not channel 4's pin, which follows it up to a cycle early where an edge
    // of the input between two of the chip's is what has the chip look.
    let nets = mcu.nets();
    let channel = nets.ids().find(|&net| nets.name(net).ends_with("TIM1.CH4")).unwrap();
    for (what, net) in [("CH4", channel), ("PB0", mcu.pin("PB0").unwrap())] {
        let changes = nets.history(net).iter();
        seen.extend(changes.map(|(time, level)| format!("{what} is {level:?} from {time:?}")));
    }
    let findings = mcu.sim.findings().iter();
    seen.extend(findings.map(|finding| format!("{:?} at {:?}", finding.kind, finding.time)));
    seen
}

/// Check that the timer does the same with what `carries` puts on its pin, each
/// from a time on, and with the edges of it one by one. Gives what it does.
#[track_caller]
fn check(setup: Setup, carries: &[(Time, Carries)]) -> Vec<String> {
    let whole: Vec<_> = carries.iter().map(|&(time, carries)| (time, carries.drive())).collect();
    let past = END + Time::from_us(10);
    let ends = carries[1..].iter().map(|&(time, _)| time).chain([past]);
    let levels = carries.iter().zip(ends);
    let levels: Vec<_> =
        levels.flat_map(|(&(from, carries), to)| carries.levels(from, to)).collect();
    let (whole, single) = (observe(setup, &whole), observe(setup, &levels));
    let same = whole.iter().zip(&single).take_while(|(whole, single)| whole == single).count();
    assert!(
        whole.len() == single.len() && same == whole.len(),
        "{setup:?} with {carries:?}: {:?} instead of {:?}",
        whole.get(same),
        single.get(same),
    );
    whole
}

/// A clock of `hz` from [`START`] on, with an edge between two of fMASTER.
fn clock(hz: u64) -> [(Time, Carries); 1] {
    [(START, Carries::Clock(hz, Time::from_ps(1_012_345)))]
}

/// Clocks far slower than fMASTER's 2 MHz, and one whose half period is hardly
/// longer than a cycle, which only ETR's prescaler can take.
const CLOCKS: [u64; 5] = [32_768, 100_000, 333_333, 499_999, 990_000];

/// RM0016 rev 14 section 17.4.4: ETP selects the edge, the prescaler ETPS
/// divides it, and PSCR the count pulses.
#[test]
fn a_clock_on_etr_counts_as_its_edges_do() {
    for hz in CLOCKS {
        for etr in [0, ETP, ETPS_2, 0b11 << 4 | ETP] {
            for psc in [0, 2] {
                check(Setup { etr: ECE | etr, psc, ..MODE_2 }, &clock(hz));
            }
        }
    }
}

/// RM0016 rev 14 section 17.4.3: CC1P selects the edge of TI1FP1, and each
/// active edge sets TIF.
#[test]
fn a_clock_that_is_trgi_counts_as_its_edges_do() {
    for hz in CLOCKS {
        for ccer1 in [0, 0b10] {
            for ier in [0, TIE, UIF] {
                check(Setup { ccer1, ier, ..MODE_1 }, &clock(hz));
            }
        }
        for etr in [0, ETP, ETPS_2] {
            check(Setup { etr, ier: TIE, ..MODE_1_ETRF }, &clock(hz));
        }
    }
}

/// Sections 17.3.5 and 17.3.6: the counter counts down with DIR set, and both
/// ways centre-aligned.
#[test]
fn a_clock_on_a_pin_counts_down_and_centre_aligned_as_its_edges_do() {
    for cr1 in [DIR, CMS1, CMS3] {
        for psc in [0, 1] {
            check(Setup { cr1, psc, ier: UIF, ..MODE_2 }, &clock(333_333));
            check(Setup { cr1, psc, ier: UIF, ..MODE_1 }, &clock(333_333));
        }
    }
}

/// A clock whose edges are looked at one by one: at both edges with TI1F_ED,
/// through a filter, and with a capture of the same pin.
#[test]
fn a_clock_that_does_more_than_count_does_as_its_edges_do() {
    for hz in CLOCKS {
        check(Setup { smcr: slave(0b111, TI1F_ED), ..MODE_1 }, &clock(hz));
        check(Setup { etr: ECE | 0b0001, ..MODE_2 }, &clock(hz));
        let captured = check(Setup { ccer1: CC1E, ier: CC1IF, ..MODE_1 }, &clock(hz));
        assert!(captured.iter().any(|line| line.starts_with("PB0 is High")), "{captured:?}");
    }
}

/// The edges come at other cycles once fMASTER changes.
#[test]
fn a_clock_on_a_pin_counts_across_a_change_of_fmaster() {
    for hz in [32_768, 100_000, 333_333, MHZ] {
        for (ckdivr, then) in [(0x18, 0), (0, 0x18)] {
            for setup in [MODE_1, MODE_2] {
                let write = Some((CLK_CKDIVR, then));
                check(Setup { ckdivr, write, ier: UIF, ..setup }, &clock(hz));
            }
        }
    }
}

/// Clocks that start while the pin is high or low and in the middle of a
/// period, and that end or become another.
#[test]
fn a_clock_on_a_pin_that_starts_and_ends_counts_as_its_edges_do() {
    let us = Time::from_us;
    for offset in (0..1_000_000).step_by(77_777).chain([500_000]) {
        let at = |us: u64| Time::from_us(us) + Time::from_ps(offset);
        for level in [Drive::High, Drive::Low] {
            for setup in [MODE_1, MODE_2, Setup { etr: ECE | ETPS_2, ..MODE_2 }] {
                check(
                    setup,
                    &[
                        (START, Carries::Level(level)),
                        (at(50), Carries::Clock(300_000, us(50))),
                        (at(200), Carries::Clock(400_000, us(50))),
                        (at(400), Carries::Level(level)),
                        (at(401), Carries::Clock(30_000, us(450))),
                        (at(700), Carries::Clock(100_000, us(3))),
                    ],
                );
            }
        }
    }
}

/// RM0016 rev 14 section 17.4.5, combining trigger modes with external clock
/// mode 2: ETR's clock counts once TI1 has risen in trigger mode, and while it
/// is high in gated mode, also if both have an edge at once.
#[test]
fn ti1_starts_and_gates_the_count_of_a_clock_on_etr() {
    const OTHER: &[(Time, Drive)] = &[
        (Time::from_ns(201_750), Drive::High),
        (Time::from_ns(301_750), Drive::Low),
        (Time::from_ns(401_750), Drive::High),
        (Time::from_ns(701_750), Drive::Low),
    ];
    for hz in [100_000, 250_000, 500_000] {
        for (mode, enabled) in [(TRIGGERED, false), (GATED, true), (RESET, true)] {
            for from in [1_012_345, 1_750_000] {
                let smcr = slave(mode, TI1FP1);
                let setup = Setup { smcr, enabled, other: OTHER, ..MODE_2 };
                check(setup, &[(START, Carries::Clock(hz, Time::from_ps(from)))]);
            }
        }
    }
}

/// RM0016 rev 14 section 17.7.4, ETPS: the ETRP of a clock faster than a
/// quarter of fMASTER is a finding, and so is a rise soon after the last.
#[test]
fn a_clock_on_etr_is_a_finding_where_its_edges_are_one() {
    let fast = |seen: &[String]| seen.iter().any(|line| line.starts_with("ClockFrequency"));
    assert!(!fast(&check(MODE_2, &clock(500_000))));
    assert!(fast(&check(MODE_2, &clock(600_000))));
    let us = Time::from_us;
    let soon = [
        (START, Carries::Level(Drive::Low)),
        (us(50), Carries::Level(Drive::High)),
        (Time::from_ns(50_300), Carries::Clock(100_000, us(51))),
    ];
    assert!(fast(&check(MODE_2, &soon)));
}

/// A rise as soon after the last of a clock's is a finding too, and one after
/// a clock starts stops the run when it comes.
#[test]
fn a_rise_too_soon_after_a_clocks_is_a_finding_when_it_comes() {
    let us = Time::from_us;
    let ends = [
        (START, Carries::Clock(100_000, us(1))),
        (Time::from_ns(491_500), Carries::Level(Drive::Low)),
        (Time::from_ns(492_200), Carries::Level(Drive::High)),
    ];
    let seen = check(MODE_2, &ends);
    assert!(seen.iter().any(|line| line.starts_with("ClockFrequency")), "{seen:?}");

    let (mut mcu, drivers) = external_trigger(ECE, 0);
    let begin = mcu.time_of_cycle(mcu.cycles());
    let clock = Square::new(Frequency::from_hz(100_000), begin + us(11));
    mcu.schedule_drive(drivers[0], Drive::High, begin + us(10));
    mcu.schedule_drive(drivers[0], Drive::Clock(clock), begin + Time::from_ns(10_300));
    assert_eq!(mcu.run_to(begin + Time::from_ns(10_900)), Ok(Stop::Deadline));
    assert!(mcu.run_to(begin + us(12)).is_err());
}

/// TI1 is sampled at each cycle of fMASTER, so a clock whose half period is
/// shorter counts only the rises that two samples in a row show.
#[test]
fn a_clock_on_ti1_too_fast_for_fmaster_counts_as_it_is_sampled() {
    for hz in [1_100_000, 1_700_000, 1_999_999, 3_000_000] {
        let (mut mcu, drivers) = external_trigger(0, slave(0b111, TI1FP1));
        let from = mcu.cycles();
        let first = mcu.time_of_cycle(from + 5) + Time::from_ns(123);
        let clock = Square::new(Frequency::from_hz(hz), first);
        mcu.schedule_drive(drivers[1], Drive::Clock(clock), mcu.time_of_cycle(from + 1));
        run_to(&mut mcu, from, 1_000);
        let high = |cycle: u64| {
            let before = mcu.time_of_cycle(cycle) - Time::from_ps(1);
            before >= first && {
                let since = u128::from((before - first).as_ps());
                (since * 2 * u128::from(hz) / 1_000_000_000_000).is_multiple_of(2)
            }
        };
        let rises = (from + 1..=mcu.cycles()).filter(|&cycle| !high(cycle - 1) && high(cycle));
        let rises = rises.count() as u32;
        assert_eq!(read16(&mut mcu, CNTRH), 100 + rises, "{hz} Hz");
    }
}

/// A capture on TI2 at the cycle of a count pulse of TI1's clock comes before
/// the pulse, and takes nothing from the count.
#[test]
fn a_capture_at_a_pulse_of_a_clock_on_ti1_leaves_the_count() {
    const CC2E: u32 = 1 << 4;
    const CCR2H: u32 = CCR1H + 2;
    let (mut mcu, drivers) = encoder(slave(0b111, TI1FP1), 100);
    write(&mut mcu, CCER1, CC2E);
    let begin = mcu.time_of_cycle(mcu.cycles());
    let first = begin + Time::from_ns(1_100);
    // TI2 rises at the same time as every tenth rise of TI1.
    for (driver, hz) in drivers.into_iter().zip([100_000, 10_000]) {
        let clock = Drive::Clock(Square::new(Frequency::from_hz(hz), first));
        mcu.schedule_drive(driver, clock, begin + Time::from_ns(500));
    }
    assert_eq!(mcu.run_to(begin + Time::from_us(1_006)), Ok(Stop::Deadline));
    assert_eq!(read16(&mut mcu, CNTRH), 100 + 101);
    assert_eq!(read16(&mut mcu, CCR2H), 100 + 100);
}

/// A clock is on the pin before the timer uses it: it counts from the first
/// rise after that, even one before the next cycle. That rise is a trigger too
/// where each edge is looked at.
#[test]
fn a_clock_counts_from_when_its_input_is_selected() {
    let select = |etr, smcr, driver: usize| {
        let (mut mcu, drivers) = external_trigger(0, 0);
        write(&mut mcu, CR1, 0);
        write(&mut mcu, SMCR, 0);
        write16(&mut mcu, CNTRH, 0);
        let from = mcu.cycles();
        let first = mcu.time_of_cycle(from + 30) + Time::from_ns(200);
        let clock = Square::new(Frequency::from_hz(100_000), first);
        mcu.schedule_drive(drivers[driver], Drive::Clock(clock), mcu.time_of_cycle(from + 2));
        run_to(&mut mcu, from, 30);
        write(&mut mcu, ETR, etr);
        write(&mut mcu, SMCR, smcr);
        write(&mut mcu, CR1, CEN);
        (mcu, from)
    };
    for (etr, smcr, driver) in [(ECE, 0, 0), (0, slave(0b111, TI1FP1), 1)] {
        let (mut mcu, from) = select(etr, smcr, driver);
        for (cycles, count) in [(30, 0), (32, 1), (49, 1), (52, 2)] {
            run_to(&mut mcu, from, cycles);
            assert_eq!(read16(&mut mcu, CNTRH), count, "{etr:#x} after {cycles} cycles");
        }
    }
    for (smcr, driver) in [(slave(0b111, TI1F_ED), 1), (slave(RESET, ETRF), 0)] {
        let (mut mcu, from) = select(0, smcr, driver);
        run_to(&mut mcu, from, 32);
        assert_eq!(read(&mut mcu, SR1) & TIF, TIF, "{smcr:#x}");
    }
}

/// RM0016 rev 14 section 17.7.4, ECE: setting it has ETRF clock the counter,
/// which the model does not follow while it counts fMASTER.
#[test]
fn setting_ece_while_the_counter_runs_faults() {
    let (mut mcu, _) = external_trigger(0, 0);
    let what = "changing TIM1's ETR while the counter runs";
    let fault = named("TIM1", PeripheralFault::Unmodelled { what });
    assert_eq!(mcu.write(ETR, Size::Byte, ECE), Err(in_chip(stm8s105::PART, fault)));
}
