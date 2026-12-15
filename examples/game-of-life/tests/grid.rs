//! A board of 8 x 8 simulated cells against the Rust reference: seeds,
//! generations, and RESET.
//!
//! The cells only count their live neighbours, so the order of the inputs
//! does not matter, but each must go to a different neighbour. An input
//! on the wrong cell's LIVE net shows here, since the boards are not
//! symmetric. Wiring NW to N fails at the first generation.

use microsim_life::{Board, Grid};

const SIZE: u8 = 8;

/// The board after `n` pulses on INIT.
fn seeded(board: &mut Board, n: u32) -> Grid {
    for _ in 0..n {
        board.init().unwrap();
    }
    board.grid().unwrap()
}

#[test]
fn the_board_starts_dead() {
    let board = Board::new(SIZE, SIZE).unwrap();
    assert_eq!(board.grid().unwrap(), Grid::new(SIZE, SIZE));
}

/// Seeds 1 to 3 are the reference's, and differ from each other.
#[test]
fn each_seed_is_the_references() {
    let mut board = Board::new(SIZE, SIZE).unwrap();
    let mut seen = Vec::new();
    for n in 1..=3 {
        let grid = seeded(&mut board, 1);
        assert_eq!(grid, Grid::seeded(SIZE, SIZE, n), "seed {n}:\n{grid}");
        assert!(!seen.contains(&grid), "seed {n} repeats an earlier one");
        seen.push(grid);
    }
}

/// Every generation matches the reference's, for several seeds, until
/// the board dies out or settles.
#[test]
fn every_generation_is_the_references() {
    for n in 1..=3 {
        let mut board = Board::new(SIZE, SIZE).unwrap();
        let mut expected = seeded(&mut board, n);
        for generation in 1..=20 {
            board.step().unwrap();
            expected = expected.step();
            let grid = board.grid().unwrap();
            assert_eq!(
                grid, expected,
                "seed {n}, generation {generation}:\n{grid}\nnot\n{expected}"
            );
        }
    }
}

/// After RESET, one pulse on INIT gives seed 1 again, even after steps.
#[test]
fn reset_brings_back_seed_1() {
    let mut board = Board::new(SIZE, SIZE).unwrap();
    seeded(&mut board, 3);
    board.step().unwrap();
    board.reset().unwrap();
    assert_eq!(board.grid().unwrap(), Grid::new(SIZE, SIZE), "dead after RESET");
    assert_eq!(seeded(&mut board, 1), Grid::seeded(SIZE, SIZE, 1));
}
