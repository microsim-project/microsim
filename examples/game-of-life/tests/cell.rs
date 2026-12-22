//! One cell: an ATmega328P running `firmware/cell.c`, with the test driving
//! its neighbour inputs and its STEP, INIT and RESET lines, and watching
//! LIVE and BUSY. Each result is checked against the Rust reference.
//!
//! The cell only counts its live neighbours, so the order of its inputs
//! does not matter. That each goes to a different neighbour is the
//! board's wiring, which the grid test checks.

use microsim::ComponentId;
use microsim::avr::atmega328p::{Standalone, Stop};
use microsim::avr::mega::Mega;
use microsim::loader::{EM_AVR, parse_elf};
use microsim::sim::Time;
use microsim::sim::net::Electrical;
use microsim::sim::net::{Drive, DriverId, Level, NetId};
use microsim::sim::task::TaskCx;
use microsim_life::{
    Grid, NEIGHBOURS, POSITION_IN_EEPROM, START_UP, cell_chip, pins, place_crystal, seeded,
};

/// Longer than the firmware takes to deal with any edge, which is a few
/// hundred cycles at most: 62.5 ns each at 16 MHz.
const DEALT_WITH: Time = Time::from_us(100);

/// The lines around one cell, as the test sees them.
#[derive(Clone, Copy)]
struct Lines {
    /// The test bench, which drives the lines.
    bench: ComponentId,
    neighbours: [DriverId; 8],
    step: DriverId,
    init: DriverId,
    reset: DriverId,
    live: NetId,
    busy: NetId,
}

/// A cell at `(x, y)`: the firmware loaded, its position in EEPROM, its
/// inputs driven low, RESET left to the firmware's pull-up, and a pull-up
/// on BUSY.
fn cell(x: u8, y: u8) -> (Standalone, Lines) {
    let elf = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/firmware/cell.elf")).unwrap();
    let mut mcu = Standalone::new(cell_chip()).unwrap();
    let id = mcu.id;
    place_crystal(&mut mcu.sim, id, "Y1");
    mcu.load(&parse_elf(&elf, EM_AVR).unwrap()).unwrap();
    mcu.eeprom_mut().contents_mut()[POSITION_IN_EEPROM..][..2].copy_from_slice(&[x, y]);

    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    let mut driver = |pin: &str, drive: Drive| {
        let net = mcu.pin(pin).unwrap();
        let driver = mcu.sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        mcu.drive(driver, drive);
        driver
    };
    let neighbours = pins::NEIGHBOURS.map(|pin| driver(pin, Drive::Low));
    let step = driver(pins::STEP, Drive::Low);
    let init = driver(pins::INIT, Drive::Low);
    let reset = driver(pins::RESET, Drive::HighZ);
    driver(pins::BUSY, Drive::PullUp);
    let (live, busy) = (mcu.pin(pins::LIVE).unwrap(), mcu.pin(pins::BUSY).unwrap());
    (mcu, Lines { bench, neighbours, step, init, reset, live, busy })
}

impl Lines {
    /// Wait for the cell to pull BUSY low and release it again.
    async fn busy_then_done(&self, cx: &TaskCx, after: &str) {
        let pulse = async {
            cx.changed(self.busy).await;
            assert_eq!(cx.level(self.busy), Level::Low, "BUSY after {after}");
            cx.changed(self.busy).await;
            assert_eq!(cx.level(self.busy), Level::High, "BUSY after {after}");
        };
        let dealt_with = cx.within(DEALT_WITH, pulse).await;
        assert!(
            dealt_with.is_some(),
            "the cell never pulled BUSY low and released it after {after}"
        );
    }

    /// Change a line, and wait until the cell has dealt with it.
    async fn edge(&self, cx: &TaskCx, line: DriverId, drive: Drive, name: &str) {
        cx.drive(line, drive);
        self.busy_then_done(cx, name).await;
    }

    async fn pulse(&self, cx: &TaskCx, line: DriverId, name: &str) {
        self.edge(cx, line, Drive::High, name).await;
        self.edge(cx, line, Drive::Low, name).await;
    }

    fn alive(&self, cx: &TaskCx) -> bool {
        match cx.level(self.live) {
            Level::High => true,
            Level::Low => false,
            level => panic!("LIVE is {level:?}"),
        }
    }

    /// One generation, with the neighbours in `alive` (bit i for
    /// [`NEIGHBOURS`]`[i]`) alive. The cell must keep its state until
    /// STEP falls.
    async fn step(&self, cx: &TaskCx, alive: u8) -> bool {
        for (i, &driver) in self.neighbours.iter().enumerate() {
            cx.drive(driver, if alive & 1 << i != 0 { Drive::High } else { Drive::Low });
        }
        let before = self.alive(cx);
        self.edge(cx, self.step, Drive::High, "STEP rising").await;
        assert_eq!(self.alive(cx), before, "LIVE changed before STEP fell");
        self.edge(cx, self.step, Drive::Low, "STEP falling").await;
        self.alive(cx)
    }
}

/// Run `script` against a cell at `(x, y)`, from power-on.
fn run<F: Future<Output = ()> + Send + 'static>(
    x: u8,
    y: u8,
    script: impl FnOnce(TaskCx, Lines) -> F + Send + 'static,
) {
    let (mut mcu, lines) = cell(x, y);
    let task = mcu.sim.build(lines.bench).spawn(move |cx| async move {
        cx.until(START_UP).await;
        lines.busy_then_done(&cx, "power-on").await;
        script(cx, lines).await;
        cx.stop();
    });
    assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Requested));
    assert!(mcu.sim.take_result(&task).is_some(), "the script finished");
}

#[test]
fn a_cell_starts_dead() {
    run(3, 4, |cx, lines| async move {
        assert!(!lines.alive(&cx));
    });
}

/// The n-th pulse on INIT gives seed n, exactly as the reference's hash
/// says, at positions across the full 64 x 64 grid. A cell shows one bit
/// of the hash for each seed, so many seeds and positions are checked.
#[test]
fn init_gives_the_reference_seeds() {
    for (x, y) in [(0, 0), (1, 0), (0, 1), (7, 3), (12, 40), (33, 21), (50, 9), (63, 63)] {
        run(x, y, move |cx, lines| async move {
            for n in 1..=32 {
                lines.edge(&cx, lines.init, Drive::High, "INIT rising").await;
                assert_eq!(lines.alive(&cx), seeded(n, x, y), "seed {n} at ({x}, {y})");
                lines.edge(&cx, lines.init, Drive::Low, "INIT falling").await;
            }
        });
    }
}

/// Every count of live neighbours, from a live and from a dead cell, with
/// the live neighbours on different inputs each time. The reference
/// decides the outcome: the cell in the middle of a 3 x 3 grid.
#[test]
fn a_step_follows_the_rules() {
    run(1, 1, |cx, lines| async move {
        for alive in [false, true] {
            for count in 0..=8u32 {
                // `count` neighbours, starting at a different input each time.
                let pattern = (((1u16 << count) - 1) as u8).rotate_left(count);
                // Bring the cell to the state to start from: born with three,
                // dead with none.
                lines.step(&cx, if alive { 0b111 } else { 0 }).await;
                assert_eq!(lines.alive(&cx), alive);

                let mut grid = Grid::new(3, 3);
                grid.set(1, 1, alive);
                for (i, &offset) in NEIGHBOURS.iter().enumerate() {
                    let (x, y) = grid.neighbour(1, 1, offset).unwrap();
                    grid.set(x, y, pattern & 1 << i != 0);
                }
                let expected = grid.step().alive(1, 1);
                let state = if alive { "live" } else { "dead" };
                assert_eq!(
                    lines.step(&cx, pattern).await,
                    expected,
                    "a {state} cell with neighbours {pattern:08b}"
                );
            }
        }
    });
}

/// A falling edge on RESET starts over: the cell dies, and the next INIT
/// gives seed 1 again. RESET has the firmware's pull-up, so the test only
/// ever pulls it low or lets go.
#[test]
fn reset_starts_the_seeds_over() {
    let (x, y) = (5, 6);
    // A seed after the first three that differs from seed 1, so that
    // starting over shows.
    let later = (4..).find(|&n| seeded(n, x, y) != seeded(1, x, y)).unwrap();
    run(x, y, move |cx, lines| async move {
        for _ in 1..later {
            lines.pulse(&cx, lines.init, "INIT").await;
        }
        lines.edge(&cx, lines.init, Drive::High, "INIT rising").await;
        assert_eq!(lines.alive(&cx), seeded(later, x, y));
        lines.edge(&cx, lines.init, Drive::Low, "INIT falling").await;

        lines.edge(&cx, lines.reset, Drive::Low, "RESET falling").await;
        assert!(!lines.alive(&cx), "dead after RESET");
        lines.edge(&cx, lines.reset, Drive::HighZ, "RESET released").await;
        assert_eq!(cx.level(lines.live), Level::Low);

        lines.edge(&cx, lines.init, Drive::High, "INIT rising").await;
        assert_eq!(lines.alive(&cx), seeded(1, x, y), "seed 1 again");
    });
}

/// RESET also forgets a state sampled on STEP's rising edge, so a STEP
/// interrupted by RESET does not bring the old state back.
#[test]
fn reset_between_the_edges_of_step_leaves_the_cell_dead() {
    run(2, 2, |cx, lines| async move {
        for (i, &driver) in lines.neighbours.iter().enumerate() {
            cx.drive(driver, if i < 3 { Drive::High } else { Drive::Low });
        }
        lines.edge(&cx, lines.step, Drive::High, "STEP rising").await;
        lines.edge(&cx, lines.reset, Drive::Low, "RESET falling").await;
        lines.edge(&cx, lines.reset, Drive::HighZ, "RESET released").await;
        lines.edge(&cx, lines.step, Drive::Low, "STEP falling").await;
        assert!(!lines.alive(&cx));
    });
}

/// A cell releases BUSY only once it is idle, so it answers an edge that
/// comes the instant BUSY rises as soon as one that comes long after. A
/// cell still finishing the last edge when the next comes would otherwise
/// pull BUSY low late: on a board, after the other cells had released it,
/// so that BUSY would rise for a moment before every cell had dealt with
/// the edge.
#[test]
fn a_cell_answers_an_edge_at_busy_rising_as_soon_as_when_idle() {
    run(1, 1, |cx, lines| async move {
        // Every neighbour alive: the longest count.
        for &driver in &lines.neighbours {
            cx.drive(driver, Drive::High);
        }
        // How long the cell takes to pull BUSY low after STEP falls, then
        // waits for it to be released.
        let answer = async || {
            cx.drive(lines.step, Drive::Low);
            let edge = cx.now();
            cx.changed(lines.busy).await;
            assert_eq!(cx.level(lines.busy), Level::Low, "BUSY after STEP falling");
            let answer = cx.now() - edge;
            cx.changed(lines.busy).await;
            answer
        };
        lines.edge(&cx, lines.step, Drive::High, "STEP rising").await;
        let at_once = answer().await;
        lines.edge(&cx, lines.step, Drive::High, "STEP rising").await;
        cx.delay(DEALT_WITH).await;
        let when_idle = answer().await;
        assert_eq!(at_once, when_idle, "how long the cell takes to pull BUSY low");
    });
}
