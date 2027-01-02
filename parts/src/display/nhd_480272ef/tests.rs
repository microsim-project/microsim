//! Tests cite Newhaven Display's specification of the NHD-4.3-480272EF-ASXP,
//! revision 10, by page.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Square};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{HEIGHT, Latch, NHD_4_3_480272EF_ASXP, Screen, WIDTH};
use crate::description::testing::Bench;
use crate::display::Rgb;

const NAMES: [[&str; 8]; 3] = [
    ["R0", "R1", "R2", "R3", "R4", "R5", "R6", "R7"],
    ["G0", "G1", "G2", "G3", "G4", "G5", "G6", "G7"],
    ["B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7"],
];

const FLAT: Rgb = [0x12, 0x34, 0x56];

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// Every pixel with a colour of its own among its neighbours.
fn gradient(x: usize, y: usize) -> Rgb {
    [x as u8, y as u8, (x ^ y) as u8]
}

fn flat(_: usize, _: usize) -> Rgb {
    FLAT
}

/// The pulse, the porches and the display period of a line in clocks, or of a
/// frame in lines. The back porch has the pulse in it.
#[derive(Clone, Copy)]
struct Span {
    pulse: u64,
    back: u64,
    shown: u64,
    front: u64,
}

impl Span {
    fn total(self) -> u64 {
        self.back + self.shown + self.front
    }
}

/// The typical values of page 6.
const LINE: Span = Span { pulse: 4, back: 43, shown: 480, front: 8 };
const FRAME: Span = Span { pulse: 4, back: 12, shown: 272, front: 8 };

/// A panel, and the signals of a controller that change as CLKIN rises.
struct Rig {
    bench: Bench,
    screen: Screen,
    clock: Square,
    line: Span,
    frame: Span,
    /// The levels of HSD and VSD outside a pulse, and whether they have any.
    rest: bool,
    pulses: bool,
    /// How much later than CLKIN's rising edge a signal changes.
    late: Box<dyn Fn(&str) -> Time>,
    /// The edge of CLKIN at which the next frame begins.
    next: u64,
    colour: Rgb,
}

impl Rig {
    /// The panel with a supply and a clock, in standby.
    fn standby() -> Rig {
        let mut bench = Bench::new(&NHD_4_3_480272EF_ASXP, None);
        let screen = bench.part.handle::<Screen>().unwrap().clone();
        for pins in NAMES {
            bench.set(&pins, false);
        }
        bench.set(&["STBYB", "HSD", "VSD", "DEN"], false);
        let clock = Square::new(Frequency::from_hz(10_000_000), Time::ZERO);
        bench.drive("CLKIN", Drive::Clock(clock));
        Rig {
            bench,
            screen,
            clock,
            line: LINE,
            frame: FRAME,
            rest: false,
            pulses: false,
            late: Box::new(|_| Time::ZERO),
            next: 0,
            colour: [0; 3],
        }
    }

    /// The panel in DE mode, 10 ms after the supply: page 10.
    fn new() -> Rig {
        let mut rig = Rig::standby();
        rig.bench.run(Time::from_ms(10));
        rig.bench.set(&["STBYB"], true);
        rig.bench.run(Time::from_us(1));
        rig.next = 110_000;
        rig
    }

    /// The panel in SYNC-DE mode, with pulses of the level opposite to `rest`.
    fn synced(rest: bool) -> Rig {
        let mut rig = Rig::new();
        rig.bench.set(&["HSD", "VSD"], rest);
        rig.rest = rest;
        rig.pulses = true;
        rig
    }

    /// This rig, whose run goes on after a finding.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::SetupTime,
            FindingKind::HoldTime,
            FindingKind::PulseDuration,
            FindingKind::ClockFrequency,
            FindingKind::Protocol,
            FindingKind::NoClock,
            FindingKind::FloatingInput,
        ] {
            self.bench.sim.allow(kind);
        }
        self
    }

    fn with_clock(mut self, hz: u64) -> Rig {
        self.clock = Square::new(Frequency::from_hz(hz), Time::ZERO);
        self.bench.drive("CLKIN", Drive::Clock(self.clock));
        self.next = hz / 80;
        self
    }

    /// When CLKIN rises for the `edge`th time.
    fn time_of(&self, edge: u64) -> Time {
        let hz = u128::from(self.clock.hz().unwrap());
        Time::from_ps((u128::from(edge) * 1_000_000_000_000 / hz) as u64)
    }

    /// Put out the first `count` lines of a frame.
    fn lines(&mut self, count: u64, picture: fn(usize, usize) -> Rgb) {
        let mut events = Vec::new();
        for line in 0..count {
            let start = self.next + line * self.line.total();
            if self.pulses {
                let vsd = [(0, !self.rest), (self.frame.pulse, self.rest)];
                let vsd = vsd.into_iter().filter(|&(at, _)| at == line);
                events.extend(vsd.map(|(_, level)| (start, "VSD", level)));
                events.push((start, "HSD", !self.rest));
                events.push((start + self.line.pulse, "HSD", self.rest));
            }
            if !(self.frame.back..self.frame.back + self.frame.shown).contains(&line) {
                continue;
            }
            let (y, first) = ((line - self.frame.back) as usize, start + self.line.back);
            events.push((first, "DEN", true));
            for x in 0..self.line.shown {
                let colour = picture(x as usize, y);
                let before = std::mem::replace(&mut self.colour, colour);
                for bit in 0..24 {
                    let of = |colour: Rgb| colour[bit / 8] >> (bit % 8) & 1 == 1;
                    if of(before) != of(colour) {
                        events.push((first + x, NAMES[bit / 8][bit % 8], of(colour)));
                    }
                }
            }
            events.push((first + self.line.shown, "DEN", false));
        }
        self.next += count * self.line.total();
        let mut events: Vec<_> = events
            .into_iter()
            .map(|(edge, pin, level)| (self.time_of(edge) + (self.late)(pin), pin, level))
            .collect();
        events.sort_by_key(|&(time, ..)| time);
        for (time, pin, level) in events {
            self.bench.sim.run_until(time).unwrap();
            self.bench.set(&[pin], level);
        }
        self.bench.sim.run_until(self.time_of(self.next) - ns(1)).unwrap();
    }

    fn frame(&mut self, picture: fn(usize, usize) -> Rgb) {
        self.lines(self.frame.total(), picture);
    }

    /// What the findings are about, each once.
    fn found(&self) -> Vec<(FindingKind, &'static str)> {
        let mut found = self.bench.findings();
        found.sort_by_key(|&(_, by)| by);
        found.dedup();
        found
    }
}

/// Whether the panel shows `picture`.
fn is_shown(screen: &Screen, picture: fn(usize, usize) -> Rgb) -> bool {
    let image = screen.image().unwrap();
    assert_eq!((image.width(), image.height()), (WIDTH, HEIGHT));
    let mut pixels = (0..HEIGHT).flat_map(|y| (0..WIDTH).map(move |x| (x, y)));
    pixels.all(|(x, y)| image.pixel(x, y) == Some(picture(x, y)))
}

/// Page 9: in DE mode, HSD and VSD are low.
#[test]
fn a_frame_in_de_mode_gives_its_picture() {
    let mut rig = Rig::new();
    rig.lines(FRAME.back + FRAME.shown - 1, gradient);
    assert_eq!((rig.screen.image(), rig.screen.frames()), (None, 0));

    let mut rig = Rig::new();
    rig.frame(gradient);
    assert!(is_shown(&rig.screen, gradient));
    rig.frame(flat);
    assert!(is_shown(&rig.screen, flat));
    assert_eq!(rig.screen.frames(), 2);
}

/// Page 8, and page 6 for the typical timings. The document does not say which
/// polarity the pulses have.
#[test]
fn a_frame_in_sync_de_mode_gives_its_picture() {
    for rest in [false, true] {
        let mut rig = Rig::synced(rest);
        rig.frame(gradient);
        rig.frame(gradient);
        assert!(is_shown(&rig.screen, gradient));
        assert_eq!(rig.screen.frames(), 2);
    }
}

/// The picture of the handle goes by rows, from the top left.
#[test]
fn the_rows_of_a_picture_are_from_the_top() {
    let mut rig = Rig::new();
    rig.frame(gradient);
    let image = rig.screen.image().unwrap();
    assert_eq!(image.rows().count(), HEIGHT);
    let row = image.rows().nth(3).unwrap();
    assert_eq!((row.len(), row[5]), (WIDTH, Some(gradient(5, 3))));
}

/// Nothing in the document has the panel go dark when its signals stop.
#[test]
fn the_picture_stays_when_the_signals_stop() {
    let mut rig = Rig::new();
    rig.frame(flat);
    rig.bench.run(Time::from_ms(100));
    assert!(is_shown(&rig.screen, flat));
}

/// Page 4 has the rising edge, where the figures on pages 6 to 9 have the
/// falling one.
#[test]
fn the_panel_latches_at_the_falling_edge_unless_it_is_told_otherwise() {
    let mut rig = Rig::new().lenient();
    rig.screen.latch_set(Latch::Rising);
    rig.lines(FRAME.back + 2, gradient);
    let setup = ["DEN before CLKIN (Tdest)", "data before CLKIN (Tdsu)"];
    assert_eq!(rig.found(), setup.map(|by| (FindingKind::SetupTime, by)));

    let mut rig = Rig::new();
    rig.screen.latch_set(Latch::Rising);
    rig.late = Box::new(|_| ns(50));
    rig.frame(gradient);
    assert!(is_shown(&rig.screen, gradient));
}

/// Page 6: Fclk.
#[test]
fn a_clock_outside_8_to_12_mhz_is_a_finding() {
    let found = |hz| {
        let mut rig = Rig::new().lenient().with_clock(hz);
        rig.lines(FRAME.back + 2, flat);
        rig.found()
    };
    for hz in [8_000_000, 9_000_000, 12_000_000] {
        assert_eq!(found(hz), [], "{hz} Hz");
    }
    let slow = (FindingKind::ClockFrequency, "CLKIN at 8 MHz at least (Fclk)");
    assert_eq!(found(7_990_000), [slow]);
    let fast = (FindingKind::ClockFrequency, "CLKIN at 12 MHz at most (Fclk)");
    assert_eq!(found(12_010_000), [fast]);
}

/// Page 6: Tcwh.
#[test]
fn a_duty_cycle_outside_40_to_60_percent_is_a_finding() {
    let duty = (FindingKind::PulseDuration, "CLKIN high for 40 % to 60 % of its period (Tcwh)");
    for (high, is_met) in [(39, false), (40, true), (60, true), (61, false)] {
        let mut rig = Rig::new().lenient();
        rig.bench.set(&["CLKIN"], false);
        rig.bench.run(ns(100));
        rig.bench.set(&["DEN"], true);
        for _ in 0..3 {
            rig.bench.run(ns(100 - high));
            rig.bench.set(&["CLKIN"], true);
            rig.bench.run(ns(high));
            rig.bench.set(&["CLKIN"], false);
        }
        rig.bench.run(ns(20));
        rig.bench.set(&["DEN"], false);
        rig.bench.run(ns(1));
        assert_eq!(!rig.found().contains(&duty), is_met, "{high} %");
    }
}

/// Page 6: Tdsu and Tdhd, Tdest and Tdehd, Thst and Thhd, Tvst and Tvhd. CLKIN
/// falls 50 ns after it rose.
#[test]
fn each_input_has_12_ns_of_setup_and_hold_time() {
    type Case = (&'static str, &'static str, &'static str);
    let cases: [Case; 4] = [
        ("R0", "data before CLKIN (Tdsu)", "data after CLKIN (Tdhd)"),
        ("DEN", "DEN before CLKIN (Tdest)", "DEN after CLKIN (Tdehd)"),
        ("HSD", "HSD before CLKIN (Thst)", "HSD after CLKIN (Thhd)"),
        ("VSD", "VSD before CLKIN (Tvst)", "VSD after CLKIN (Tvhd)"),
    ];
    for (pin, setup, hold) in cases {
        let found = |late| {
            let mut rig = Rig::synced(true).lenient();
            // A late DEN makes the back porch longer.
            rig.line.back = 42;
            rig.late = Box::new(move |other| if other == pin { ns(late) } else { Time::ZERO });
            rig.lines(FRAME.back + 3, gradient);
            rig.found()
        };
        assert_eq!(found(38), [], "{pin}");
        assert_eq!(found(39), [(FindingKind::SetupTime, setup)], "{pin}");
        assert_eq!(found(61), [(FindingKind::HoldTime, hold)], "{pin}");
        assert_eq!(found(62), [], "{pin}");
    }
}

/// Check that a line or a frame has its finding just outside of a range. It may
/// have others: the periods are the sums of the porches at their limits.
fn check_range(
    range: (u64, u64),
    by: &'static str,
    found: impl Fn(u64) -> Vec<(FindingKind, &'static str)>,
) {
    let (least, most) = range;
    for value in [least, most] {
        assert_eq!(found(value), [], "{by}: {value}");
    }
    for value in [least - 1, most + 1] {
        assert!(found(value).contains(&(FindingKind::Protocol, by)), "{by}: {value}");
    }
}

/// Page 6, the rows of HSYNC.
#[test]
fn a_line_outside_the_table_is_a_finding() {
    let found = |line| {
        let mut rig = Rig::synced(true).lenient();
        rig.line = line;
        rig.lines(FRAME.back + 3, flat);
        rig.found()
    };
    // The period, with the front porch for the long ones within its range.
    check_range((485, 598), "485 to 598 clocks from line to line (Th)", |total| {
        let back = if total < 500 { 3 } else { 43 };
        found(Span { pulse: 2, back, shown: 480, front: total - 480 - back })
    });
    check_range((3, 43), "a back porch of 3 to 43 clocks (Thb)", |back| {
        found(Span { pulse: 2, back, ..LINE })
    });
    check_range((2, 75), "a front porch of 2 to 75 clocks (Thfp)", |front| {
        found(Span { front, ..LINE })
    });
    // The longest pulse has DEN rise as it ends, and a longer one does not fit
    // in the back porch.
    for (pulse, is_met) in [(1, false), (2, true), (43, true)] {
        let by = (FindingKind::Protocol, "HSD's pulse of 2 to 43 clocks (Thpw)");
        assert_eq!(!found(Span { pulse, ..LINE }).contains(&by), is_met, "{pulse} clocks");
    }
}

/// Page 6, the rows of VSYNC.
#[test]
fn a_frame_outside_the_table_is_a_finding() {
    let found = |frame: Span| {
        let mut rig = Rig::synced(true).lenient();
        rig.frame = frame;
        rig.frame(flat);
        rig.lines(frame.back + 1, flat);
        rig.found()
    };
    check_range((276, 321), "276 to 321 lines from frame to frame (Tv)", |total| {
        let back = if total < 280 { 2 } else { 12 };
        found(Span { pulse: 2, back, shown: 272, front: total - 272 - back })
    });
    check_range((2, 12), "a back porch of 2 to 12 lines (Tvbp)", |back| {
        found(Span { pulse: back.min(2), back, ..FRAME })
    });
    check_range((2, 37), "a front porch of 2 to 37 lines (Tvfp)", |front| {
        found(Span { front, ..FRAME })
    });
    for (pulse, is_met) in [(1, false), (2, true), (12, true)] {
        let by = (FindingKind::Protocol, "VSD's pulse of 2 to 12 lines (Tvpw)");
        assert_eq!(!found(Span { pulse, ..FRAME }).contains(&by), is_met, "{pulse} lines");
    }
}

/// Page 6: Thd and Tvd.
#[test]
fn a_picture_of_another_size_is_a_finding() {
    let found = |line: Span, frame: Span| {
        let mut rig = Rig::new().lenient();
        (rig.line, rig.frame) = (line, frame);
        rig.frame(flat);
        rig.lines(frame.back + 1, flat);
        rig.found()
    };
    let line = [(FindingKind::Protocol, "DEN high for 480 clocks (Thd)")];
    let frame = [(FindingKind::Protocol, "272 lines in a frame (Tvd)")];
    for shown in [479, 481] {
        assert_eq!(found(Span { shown, ..LINE }, FRAME), line, "{shown} clocks");
    }
    for shown in [271, 273] {
        assert_eq!(found(LINE, Span { shown, ..FRAME }), frame, "{shown} lines");
    }
}

/// A pixel whose data nobody knows has no colour.
#[test]
fn a_floating_data_line_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.bench.release(&["G7"]);
    rig.frame(|_, y| [if y == 1 { 0xFF } else { 0 }, 0, 0]);
    assert_eq!(rig.found(), [(FindingKind::FloatingInput, "a data line")]);
    assert_eq!(rig.screen.image().unwrap().pixel(7, 1), None);
}

/// Page 4: HSD and VSD are low in DE mode.
#[test]
fn synchronisation_that_stays_high_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.bench.set(&["HSD"], true);
    rig.lines(FRAME.back + 2, flat);
    assert_eq!(rig.found(), [(FindingKind::Protocol, "HSD low in DE mode")]);

    let mut rig = Rig::new().lenient();
    rig.bench.release(&["HSD"]);
    rig.lines(FRAME.back + 2, flat);
    assert_eq!(rig.found(), [(FindingKind::FloatingInput, "HSD low in DE mode")]);

    let mut rig = Rig::new().lenient();
    rig.bench.set(&["VSD"], true);
    rig.frame(flat);
    rig.lines(FRAME.back + 1, flat);
    assert_eq!(rig.found(), [(FindingKind::Protocol, "VSD low in DE mode")]);
}

#[test]
fn a_line_without_a_clock_is_a_finding() {
    let mut rig = Rig::new().lenient();
    rig.bench.set(&["CLKIN"], false);
    rig.lines(FRAME.back + 1, flat);
    assert_eq!(rig.found(), [(FindingKind::NoClock, "CLKIN while DEN is high")]);
}

/// Page 7: SYNC mode has DEN low, and the lines where the registers of the
/// driver have them.
#[test]
fn sync_mode_is_a_fault() {
    let mut rig = Rig::synced(true);
    rig.bench.sim.allow(FindingKind::Protocol);
    let mut run = || {
        for _ in 0..4 {
            rig.bench.set(&["VSD"], false);
            rig.bench.sim.run_until(rig.bench.sim.now() + Time::from_us(200))?;
            rig.bench.set(&["VSD"], true);
            rig.bench.sim.run_until(rig.bench.sim.now() + Time::from_ms(16))?;
        }
        Ok(())
    };
    let fault = run().unwrap_err();
    let Fault::Component { fault: ComponentFault::Unmodelled { what }, .. } = fault else {
        panic!("{fault}");
    };
    assert_eq!(what, "SYNC mode of the NHD-4.3-480272EF-ASXP, in which DEN is low");
}

/// Page 10: T1 of the power-on sequence.
#[test]
fn stbyb_waits_10_ms_for_the_supply() {
    let found = |wait| {
        let mut rig = Rig::standby().lenient();
        rig.bench.run(wait);
        rig.bench.set(&["STBYB"], true);
        rig.bench.run(Time::from_us(1));
        rig.found()
    };
    assert_eq!(found(Time::from_ms(10)), []);
    let early = (FindingKind::SetupTime, "STBYB high 10 ms after VDD (T1)");
    assert_eq!(found(Time::from_us(9_999)), [early]);
}

/// Page 4: STBYB is low in standby.
#[test]
fn standby_has_no_picture() {
    let mut rig = Rig::new();
    rig.frame(flat);
    rig.bench.set(&["STBYB"], false);
    rig.bench.run(ns(1));
    assert_eq!(rig.screen.image(), None);
    rig.frame(flat);
    assert_eq!(rig.screen.image(), None);

    rig.bench.set(&["STBYB"], true);
    rig.frame(gradient);
    assert!(is_shown(&rig.screen, gradient));
    assert_eq!(rig.screen.frames(), 2);
}

/// The panel begins with the next whole frame.
#[test]
fn a_panel_that_wakes_within_a_frame_waits_for_the_next() {
    let mut rig = Rig::new();
    rig.bench.set(&["STBYB"], false);
    rig.lines(100, gradient);
    rig.bench.set(&["STBYB"], true);
    // The rest of the frame: what is left of its lines.
    rig.frame = Span { pulse: 0, back: 0, shown: 184, front: 8 };
    rig.frame(gradient);
    assert_eq!((rig.screen.image(), rig.screen.frames()), (None, 0));
    rig.frame = FRAME;
    rig.frame(flat);
    assert!(is_shown(&rig.screen, flat));
}

/// It leaves out the rest of a line that it wakes in, too.
#[test]
fn a_panel_that_wakes_within_a_line_waits_for_the_next() {
    let mut rig = Rig::new();
    rig.bench.set(&["STBYB"], false);
    rig.bench.run(ns(20));
    rig.bench.set(&["DEN"], true);
    rig.bench.run(ns(1_000));
    rig.bench.set(&["STBYB"], true);
    rig.bench.run(ns(980));
    rig.bench.set(&["DEN"], false);
    rig.next = 120_000;
    rig.frame(flat);
    assert!(is_shown(&rig.screen, flat));
}

#[test]
fn a_floating_stbyb_is_a_finding_once_there_is_a_line() {
    let mut rig = Rig::standby().lenient();
    rig.bench.release(&["STBYB"]);
    rig.bench.run(Time::from_ms(11));
    assert_eq!(rig.found(), []);
    rig.next = 110_000;
    rig.lines(FRAME.back + 1, flat);
    assert_eq!(rig.found(), [(FindingKind::FloatingInput, "STBYB")]);
}

#[test]
fn a_panel_without_a_supply_has_no_picture() {
    let mut rig = Rig::new();
    rig.frame(flat);
    for pins in NAMES {
        rig.bench.set(&pins, false);
    }
    rig.bench.power(false);
    rig.bench.run(Time::from_us(1));
    assert_eq!(rig.screen.image(), None);
}
