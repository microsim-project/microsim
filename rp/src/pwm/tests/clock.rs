//! A B input that carries a clock: a slice counts it as it does when each edge
//! of the clock is driven on its own, which is what the other tests test.

use microsim_core::sim::Time;
use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;

use super::*;

const MHZ: u64 = 1_000_000;
/// CLK_SYS_DIV, with INT from bit 8 on (table 217).
const CLK_SYS_DIV: u32 = 0x4000_8040;

/// What the host drives from a time on.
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
            from + Time::from_ps(
                (u128::from(edge) * 1_000_000_000_000 / (2 * u128::from(hz))) as u64,
            )
        };
        let level = |edge: u64| if edge.is_multiple_of(2) { Drive::High } else { Drive::Low };
        let edges = (0..).map(|edge| (time(edge), level(edge))).take_while(|&(at, _)| at < end);
        let (before, after): (Vec<_>, Vec<_>) = edges.partition(|&(at, _)| at <= start);
        let first = before.last().map_or(Drive::Low, |&(_, level)| level);
        [(start, first)].into_iter().chain(after).collect()
    }
}

/// How slice 1 is set up, and what happens to it during a run.
#[derive(Clone, Copy, Debug)]
struct Setup {
    divmode: u32,
    /// The divisor in 16ths.
    divisor: u32,
    top: u32,
    /// What is written during the run, a third into it.
    write: Option<(u32, u32)>,
    /// Whether GPIO19, B of slice 1 too, has PWM as its function, held low.
    second_pin: bool,
}

const RISES: Setup = Setup { divmode: 2, divisor: 16, top: 6, write: None, second_pin: false };

const END: Time = Time::from_us(1_000);

/// All that the slice does in a run to `END`, a line each: its counter and the
/// wraps at a few times, and the changes of its output A.
fn observe(setup: Setup, drives: &[(Time, Drive)]) -> Vec<String> {
    let (mut chip, host) = chip_with_host();
    if setup.second_pin {
        function(&mut chip, 19, FUNCSEL_PWM);
    }
    write(&mut chip, slice(1, DIV), setup.divisor);
    write(&mut chip, slice(1, TOP), setup.top);
    write(&mut chip, slice(1, CC), 2);
    // The B pin is an input before a clock is on it.
    write(&mut chip, slice(1, CSR), setup.divmode << 4);
    for &(time, drive) in drives {
        chip.schedule_drive(host, drive, time);
    }
    chip.run_to(Time::from_us(5)).unwrap();
    write(&mut chip, slice(1, CSR), setup.divmode << 4 | CSR_EN);
    let mut seen = Vec::new();
    for part in 1..=9 {
        chip.run_to(Time::from_ps(END.as_ps() / 9 * part)).unwrap();
        for address in [slice(1, CTR), PWM + INTR] {
            let value = read(&mut chip, address);
            seen.push(format!("{address:#x} is {value} in part {part}"));
        }
        write(&mut chip, PWM + INTR, 0xFF);
        if let Some((address, value)) = setup.write
            && part == 3
        {
            write(&mut chip, address, value);
        }
    }
    // Not that of the pin, which follows it up to a cycle early where an edge
    // of the B input between two of the chip's is what has the chip look.
    let nets = chip.nets();
    let output = nets.ids().find(|&net| nets.name(net).ends_with("PWM1_A")).unwrap();
    let changes = nets.history(output).iter();
    seen.extend(changes.map(|(time, level)| format!("A is {level:?} from {time:?}")));
    seen
}

/// Check that the slice does the same with what `carries` puts on its B pin,
/// each from a time on, and with the edges of it one by one.
#[track_caller]
fn check(setup: Setup, carries: &[(Time, Carries)]) {
    let whole: Vec<_> = carries.iter().map(|&(time, carries)| (time, carries.drive())).collect();
    // The chip ends an instruction that it has begun.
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
}

const START: Time = Time::from_us(1);
const FROM: Time = Time::from_ps(1_012_345);

/// Clocks far slower than the chip's 6.5 MHz, and one whose half period is
/// hardly longer than a cycle.
const CLOCKS: [u64; 5] = [32_768, 333_333, MHZ, 2_600_000, 3_200_000];

#[test]
fn a_clock_on_the_b_pin_counts_as_its_edges_do() {
    for hz in CLOCKS {
        for divmode in [1, 2, 3] {
            for divisor in [16, 16 * 3, 16 * 2 + 5] {
                check(Setup { divmode, divisor, ..RISES }, &[(START, Carries::Clock(hz, FROM))]);
            }
        }
    }
}

/// Section 4.5.2.8: the phase of a slice that counts edges can be adjusted too.
#[test]
fn the_phase_of_a_count_of_a_clock_can_be_adjusted() {
    for divmode in [2, 3] {
        for adjust in [PH_ADV, PH_RET, PH_ADV | PH_RET] {
            let write = Some((slice(1, CSR), divmode << 4 | CSR_EN | adjust));
            for hz in [32_768, MHZ] {
                check(Setup { divmode, write, ..RISES }, &[(START, Carries::Clock(hz, FROM))]);
            }
        }
    }
}

/// The edges come at other cycles once the system clock changes, here to half
/// its frequency, for which the fastest of these clocks is too fast.
#[test]
fn a_clock_on_the_b_pin_counts_across_a_change_of_the_system_clock() {
    for hz in [32_768, 333_333, MHZ, 2_600_000] {
        let write = Some((CLK_SYS_DIV, 2 << 8));
        check(Setup { write, ..RISES }, &[(START, Carries::Clock(hz, FROM))]);
    }
}

/// Clocks that start while B is high or low and in the middle of a period, and
/// that end or become another.
#[test]
fn a_clock_on_the_b_pin_that_starts_and_ends_counts_as_its_edges_do() {
    let us = Time::from_us;
    for offset in (0..1_000_000).step_by(77_777) {
        let at = |us: u64| Time::from_us(us) + Time::from_ps(offset);
        for level in [Drive::High, Drive::Low] {
            for divmode in [2, 3] {
                check(
                    Setup { divmode, ..RISES },
                    &[
                        (START, Carries::Level(level)),
                        (at(50), Carries::Clock(MHZ, us(50))),
                        (at(200), Carries::Clock(2_000_000, us(50))),
                        (at(400), Carries::Level(level)),
                        (at(401), Carries::Clock(300_000, us(450))),
                        (at(700), Carries::Clock(MHZ, us(3))),
                    ],
                );
            }
        }
    }
}

/// Section 4.5.2: a slice "will see the logical OR" of the pins that have its B
/// input, which is the clock where the other pin is low.
#[test]
fn a_clock_on_one_of_two_b_pins_counts_as_its_edges_do() {
    check(Setup { second_pin: true, ..RISES }, &[(START, Carries::Clock(MHZ, FROM))]);
}

/// Drive GPIO3 and GPIO19, both B of slice 1, with `drives`, and give what the
/// slice counts in a millisecond.
fn count_two(drives: [Drive; 2]) -> u32 {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let wires = [sim.add_net("ONE"), sim.add_net("OTHER")];
    let mut bench = sim.build_component("bench", None).on(rails);
    let hosts = wires.map(|wire| bench.add_driver(wire, Electrical::PLACEHOLDER));
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let chip = Mcu::builder("U1", crate::rp2040::Config::new(&rom));
    let chip = chip.connect("GPIO3", wires[0]).connect("GPIO19", wires[1]).rails(rails);
    let id = chip.build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    for name in ["IO_BANK0", "PADS_BANK0", "PWM"] {
        release(&mut chip, name);
    }
    for pin in [3, 19] {
        write(&mut chip, slice(1, CSR), 2 << 4);
        function(&mut chip, pin, FUNCSEL_PWM);
    }
    for (host, drive) in hosts.into_iter().zip(drives) {
        chip.drive(host, drive);
    }
    count_b(&mut chip, 2, 1);
    let end = chip.now() + Time::from_ms(1);
    chip.run_to(end).unwrap();
    read(&mut chip, slice(1, CTR))
}

/// The OR of two clocks is high while either is: that of 100 kHz and 300 kHz,
/// which rise together, rises twice in each period of the slower. A pin that is
/// high hides the other's clock.
#[test]
fn a_slice_counts_the_or_of_two_clocks() {
    let clock = |hz| Drive::Clock(Square::new(Frequency::from_hz(hz), Time::ZERO));
    let near = |count: u32, expected: u32| count.abs_diff(expected) <= 1;
    let both = count_two([clock(100_000), clock(300_000)]);
    assert!(near(both, 200), "{both}");
    let one = count_two([Drive::Low, clock(300_000)]);
    assert!(near(one, 300), "{one}");
    assert_eq!(count_two([Drive::High, clock(300_000)]), 0);
    assert_eq!(count_two([clock(300_000), Drive::High]), 0);
}
