//! A board of cells: one simulated ATmega328P per cell, running
//! `firmware/cell.elf`, wired as the game needs.
//!
//! Each cell's LIVE pin is on a net of its own, and each neighbour input is
//! on that neighbour's LIVE net. Inputs whose neighbour would be outside
//! the grid are on one net held low, so that they read as dead and none
//! floats. STEP, INIT, RESET and BUSY are shared by every cell. The board
//! drives the first three and holds a pull-up on BUSY.

use std::fmt;

use microsim::avr::atmega328p::{Config, Mcu, Stop, device};
use microsim::avr::mega::{Image, Mega};
use microsim::chip::oscillator::{Pins, add_crystal};
use microsim::loader::{EM_AVR, parse_elf};
use microsim::sim::net::{Crystal, Drive, DriverId, Electrical, Level, NetId};
use microsim::sim::{Id, Sim, Time};
use microsim::units::{Capacitance, Frequency};
use microsim::{ComponentId, Fault};

use crate::{Grid, NEIGHBOURS, POSITION_IN_EEPROM, pins};

/// The cell firmware, built by `firmware/build.sh`.
const FIRMWARE: &[u8] = include_bytes!("../firmware/cell.elf");

/// The cells' clock.
const CLOCK: Frequency = Frequency::from_mhz(16);

/// A cell's chip: an ATmega328P that runs from a crystal, undivided, with the
/// full swing crystal oscillator (DS40002061B table 9-5).
pub fn cell_chip() -> Config {
    Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8")
}

/// Put a 16 MHz crystal, as the component `reference`, between XTAL1 and XTAL2
/// of the cell's chip `id`, with load capacitors of 22 pF.
pub fn place_crystal(sim: &mut Sim, id: Id<Mcu>, reference: impl Into<String>) {
    let chip = sim.get(id);
    let [input, output] =
        ["PB6", "PB7"].map(|pin| chip.pin(pin).expect("the ATmega328P has the pin"));
    let rails = sim.rails(sim.component_of(id.device())).expect("the chip is on its rails");
    let pins = Pins { input, output, ground: rails.gnd };
    let mut part = sim.build_component(reference, None);
    add_crystal(&mut part, pins, Crystal::new(CLOCK), Capacitance::from_pf(22));
}

/// How long a cell stays in reset after power-on: 14 CK and, with its fuses,
/// 512 cycles of the watchdog oscillator (DS40002061B tables 9-6 and 9-2), 4 ms
/// at the typical 128 kHz.
pub const START_UP: Time = Time::from_ns(4_000_875);

/// Far longer than any cell takes to deal with an edge: a few hundred
/// cycles, at 62.5 ns each.
const DEALT_WITH: Time = Time::from_ms(1);

/// Why the board could not do what it was asked.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The simulation stopped.
    Fault(Fault),
    /// The cells did not pull BUSY low and release it again in time.
    NotDone { after: &'static str },
    /// A cell's LIVE net was neither high nor low.
    Live { x: u8, y: u8, level: Level },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Fault(fault) => write!(f, "the simulation stopped: {fault}"),
            Error::NotDone { after } => {
                write!(f, "the cells did not pull BUSY low and release it after {after}")
            }
            Error::Live { x, y, level } => write!(f, "LIVE of ({x}, {y}) is {level:?}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<Fault> for Error {
    fn from(fault: Fault) -> Self {
        Error::Fault(fault)
    }
}

/// A grid of simulated cells, and the lines the board drives.
pub struct Board {
    pub sim: Sim,
    width: u8,
    height: u8,
    /// The chips, row by row.
    cells: Vec<Id<Mcu>>,
    /// Their LIVE nets, row by row.
    live: Vec<NetId>,
    step: DriverId,
    init: DriverId,
    reset: DriverId,
    busy: NetId,
    /// What drives STEP, INIT and RESET, and waits for BUSY.
    controller: ComponentId,
}

impl Board {
    /// A board of `width` x `height` cells, powered on and ready: every
    /// cell has read its position and released BUSY.
    pub fn new(width: u8, height: u8) -> Result<Board, Error> {
        let segments = parse_elf(FIRMWARE, EM_AVR).expect("the cell firmware is an AVR ELF file");
        // One copy of the program for all the cells.
        let image = Image::new(device(), &segments).expect("the cell firmware fits the ATmega328P");
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 5.0);
        let grid = Grid::new(width, height);
        let controller = sim.add_component("controller", None);
        sim.set_rails(controller, rails);

        let mut line = |name: &str, drive: Drive| {
            let net = sim.nets_mut().add(name);
            let driver = sim.build(controller).add_driver(net, Electrical::PLACEHOLDER);
            sim.drive(driver, drive);
            (net, driver)
        };
        let (step_net, step) = line("STEP", Drive::Low);
        let (init_net, init) = line("INIT", Drive::Low);
        // The cells pull RESET up.
        let (reset_net, reset) = line("RESET", Drive::HighZ);
        let (busy, _) = line("BUSY", Drive::PullUp);
        let (dead, _) = line("DEAD", Drive::Low);
        let live: Vec<NetId> =
            grid.positions().map(|(x, y)| sim.nets_mut().add(format!("LIVE_{x}_{y}"))).collect();

        let mut cells = Vec::with_capacity(live.len());
        for (x, y) in grid.positions() {
            let index = |(x, y): (u8, u8)| usize::from(y) * usize::from(width) + usize::from(x);
            let mut cell = Mcu::builder(format!("U{x}_{y}"), cell_chip())
                .connect(pins::LIVE, live[index((x, y))])
                .connect(pins::STEP, step_net)
                .connect(pins::INIT, init_net)
                .connect(pins::RESET, reset_net)
                .connect(pins::BUSY, busy)
                .rails(rails);
            for (pin, &offset) in pins::NEIGHBOURS.iter().zip(&NEIGHBOURS) {
                let net = grid.neighbour(x, y, offset).map_or(dead, |at| live[index(at)]);
                cell = cell.connect(*pin, net);
            }
            let id = cell.build(&mut sim).expect("a cell's pins are the ATmega328P's");
            place_crystal(&mut sim, id, format!("Y{x}_{y}"));
            let chip = sim.get_mut(id);
            chip.load_image(&image).expect("the cell firmware fits the ATmega328P");
            chip.eeprom_mut().contents_mut()[POSITION_IN_EEPROM..][..2].copy_from_slice(&[x, y]);
            cells.push(id);
        }

        let mut board =
            Board { sim, width, height, cells, live, step, init, reset, busy, controller };
        board.sim.run_until(START_UP)?;
        board.change(&[], "power-on")?;
        Ok(board)
    }

    pub fn width(&self) -> u8 {
        self.width
    }

    pub fn height(&self) -> u8 {
        self.height
    }

    /// The next seed: a pulse on INIT.
    pub fn init(&mut self) -> Result<(), Error> {
        self.change(&[(self.init, Drive::High)], "INIT rising")?;
        self.change(&[(self.init, Drive::Low)], "INIT falling")
    }

    /// One generation: a pulse on STEP.
    pub fn step(&mut self) -> Result<(), Error> {
        self.change(&[(self.step, Drive::High)], "STEP rising")?;
        self.change(&[(self.step, Drive::Low)], "STEP falling")
    }

    /// Back to seed 0, all dead: RESET pulled low, then let go.
    pub fn reset(&mut self) -> Result<(), Error> {
        self.change(&[(self.reset, Drive::Low)], "RESET falling")?;
        self.change(&[(self.reset, Drive::HighZ)], "RESET released")
    }

    /// What the cells show on their LIVE nets.
    pub fn grid(&self) -> Result<Grid, Error> {
        let mut grid = Grid::new(self.width, self.height);
        for ((x, y), &net) in grid.positions().zip(&self.live) {
            match self.sim.nets().level(net) {
                Level::High => grid.set(x, y, true),
                Level::Low => {}
                level => return Err(Error::Live { x, y, level }),
            }
        }
        Ok(grid)
    }

    /// The time the simulation has reached.
    pub fn now(&self) -> Time {
        self.sim.now()
    }

    /// The clock cycles all the cells have run, together.
    pub fn cycles(&self) -> u64 {
        self.cells.iter().map(|&id| self.sim.get(id).cycles()).sum()
    }

    /// Make the changes, then run until the cells have pulled BUSY low and
    /// released it again.
    fn change(&mut self, changes: &[(DriverId, Drive)], after: &'static str) -> Result<(), Error> {
        let changes = changes.to_vec();
        let busy = self.busy;
        let task = self.sim.build(self.controller).spawn(move |cx| async move {
            for (driver, drive) in changes {
                cx.drive(driver, drive);
            }
            let pulse = async {
                cx.changed(busy).await;
                if cx.level(busy) != Level::Low {
                    return false;
                }
                cx.changed(busy).await;
                cx.level(busy) == Level::High
            };
            let done = cx.within(DEALT_WITH, pulse).await == Some(true);
            cx.stop();
            done
        });
        let stop = self.sim.run_until(self.sim.now() + DEALT_WITH * 2)?;
        match (stop, self.sim.take_result(&task)) {
            (Stop::Requested, Some(true)) => Ok(()),
            _ => Err(Error::NotDone { after }),
        }
    }
}
