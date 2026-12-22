//! Conway's Game of Life on a grid of ATmega328Ps, one cell each: the
//! reference the simulated grid is checked against, how a cell's firmware
//! (`firmware/cell.c`) is wired, and a [`Board`] of simulated cells.
//!
//! The grid does not wrap around. A neighbour outside it is dead.
//!
//! Positions are `(x, y)`, x to the east and y to the south, both from 0.

mod board;

pub use board::{Board, Error, START_UP, cell_chip, place_crystal};

/// splitmix32's output function: one step of its state, then a mix. The
/// firmware has the same.
pub fn splitmix32(z: u32) -> u32 {
    let z = z.wrapping_add(0x9E37_79B9);
    let z = (z ^ (z >> 16)).wrapping_mul(0x85EB_CA6B);
    let z = (z ^ (z >> 13)).wrapping_mul(0xC2B2_AE35);
    z ^ (z >> 16)
}

/// Whether the cell at `(x, y)` is alive in seed `n`: after `n` pulses on
/// INIT.
pub fn seeded(n: u32, x: u8, y: u8) -> bool {
    splitmix32(splitmix32(splitmix32(n) ^ u32::from(x)) ^ u32::from(y)) & 1 != 0
}

/// The eight neighbours, as offsets `(dx, dy)`, in the order of the
/// firmware's neighbour inputs: N, NE, E, SE, S, SW, W, NW.
pub const NEIGHBOURS: [(i8, i8); 8] =
    [(0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1)];

/// The pins of a cell, by their names on the ATmega328P.
pub mod pins {
    /// The neighbour inputs, in the order of [`super::NEIGHBOURS`]. Each
    /// goes to that neighbour's [`LIVE`], or to a net held low when the
    /// neighbour is outside the grid.
    pub const NEIGHBOURS: [&str; 8] = ["PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "PB0", "PB1"];
    /// Neighbours sampled on the rising edge, the new state driven on the
    /// falling edge.
    pub const STEP: &str = "PD2";
    /// The next seed on the rising edge.
    pub const INIT: &str = "PD3";
    /// Active low, with the pin's pull-up on: back to seed 0, dead. Only
    /// the firmware's state restarts. This is not the chip's RESET pin.
    pub const RESET: &str = "PD4";
    /// High while the cell is alive.
    pub const LIVE: &str = "PD5";
    /// Open drain: pulled low after power-on and after every edge on STEP,
    /// INIT or RESET, until the cell has dealt with it. The net needs a
    /// pull-up.
    pub const BUSY: &str = "PD6";
}

/// Where the firmware reads its position from EEPROM: x, then y.
pub const POSITION_IN_EEPROM: usize = 0;

/// A grid of cells.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Grid {
    width: u8,
    height: u8,
    /// Row by row.
    cells: Vec<bool>,
}

impl Grid {
    /// All dead.
    pub fn new(width: u8, height: u8) -> Grid {
        Grid { width, height, cells: vec![false; usize::from(width) * usize::from(height)] }
    }

    /// Seed `n`: what the grid shows after `n` pulses on INIT.
    pub fn seeded(width: u8, height: u8, n: u32) -> Grid {
        let mut grid = Grid::new(width, height);
        for (x, y) in grid.positions() {
            grid.set(x, y, seeded(n, x, y));
        }
        grid
    }

    pub fn width(&self) -> u8 {
        self.width
    }

    pub fn height(&self) -> u8 {
        self.height
    }

    /// Every position, row by row.
    pub fn positions(&self) -> impl Iterator<Item = (u8, u8)> + use<> {
        let (width, height) = (self.width, self.height);
        (0..height).flat_map(move |y| (0..width).map(move |x| (x, y)))
    }

    fn index(&self, x: u8, y: u8) -> usize {
        assert!(x < self.width && y < self.height, "({x}, {y}) is outside the grid");
        usize::from(y) * usize::from(self.width) + usize::from(x)
    }

    pub fn alive(&self, x: u8, y: u8) -> bool {
        self.cells[self.index(x, y)]
    }

    pub fn set(&mut self, x: u8, y: u8, alive: bool) {
        let index = self.index(x, y);
        self.cells[index] = alive;
    }

    /// The position `offset` away from `(x, y)`, if it is in the grid.
    pub fn neighbour(&self, x: u8, y: u8, (dx, dy): (i8, i8)) -> Option<(u8, u8)> {
        let x = x.checked_add_signed(dx).filter(|&x| x < self.width)?;
        let y = y.checked_add_signed(dy).filter(|&y| y < self.height)?;
        Some((x, y))
    }

    /// How many neighbours of `(x, y)` are alive.
    pub fn live_neighbours(&self, x: u8, y: u8) -> u8 {
        let alive = |&offset: &(i8, i8)| {
            self.neighbour(x, y, offset).is_some_and(|(x, y)| self.alive(x, y))
        };
        NEIGHBOURS.iter().filter(|offset| alive(offset)).count() as u8
    }

    /// One generation on: a cell with three live neighbours is alive, and
    /// a live cell with two stays alive.
    pub fn step(&self) -> Grid {
        let mut next = Grid::new(self.width, self.height);
        for (x, y) in self.positions() {
            let count = self.live_neighbours(x, y);
            next.set(x, y, count == 3 || (self.alive(x, y) && count == 2));
        }
        next
    }
}

impl std::fmt::Display for Grid {
    /// `#` for a live cell and `.` for a dead one, a row per line.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        for y in 0..self.height {
            for x in 0..self.width {
                f.write_str(if self.alive(x, y) { "#" } else { "." })?;
            }
            writeln!(f)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
