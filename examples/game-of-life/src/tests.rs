use super::*;

/// A grid from rows of `#` (alive) and `.` (dead).
fn grid(rows: &str) -> Grid {
    let rows: Vec<&str> = rows.split_whitespace().collect();
    let mut grid = Grid::new(rows[0].len() as u8, rows.len() as u8);
    for (y, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), rows[0].len(), "rows of different lengths");
        for (x, cell) in row.chars().enumerate() {
            grid.set(x as u8, y as u8, cell == '#');
        }
    }
    grid
}

#[test]
fn a_block_stays_as_it_is() {
    let block = grid(".... .##. .##. ....");
    assert_eq!(block.step(), block);
}

#[test]
fn a_blinker_turns_every_step() {
    let vertical = grid("..... ..#.. ..#.. ..#.. .....");
    let horizontal = grid("..... ..... .###. ..... .....");
    assert_eq!(vertical.step(), horizontal);
    assert_eq!(horizontal.step(), vertical);
}

/// A glider moves one cell diagonally every four steps.
#[test]
fn a_glider_moves_one_cell_every_four_steps() {
    let glider = grid(".#.... ..#... ###... ...... ...... ......");
    let moved = grid("...... ..#... ...#.. .###.. ...... ......");
    let mut now = glider;
    for _ in 0..4 {
        now = now.step();
    }
    assert_eq!(now, moved, "\n{now}");
}

/// The grid does not wrap around. A blinker against the west edge: in a
/// plane its horizontal phase would take a cell west of the edge, which
/// here is outside, so it is never born. The two cells left have one live
/// neighbour each and die, and nothing has three.
#[test]
fn cells_outside_the_grid_are_dead() {
    let against_the_edge = grid("... #.. #.. #.. ...");
    let after_one = grid("... ... ##. ... ...");
    assert_eq!(against_the_edge.step(), after_one);
    assert_eq!(after_one.step(), Grid::new(3, 5));
}

#[test]
fn neighbours_outside_the_grid_do_not_exist() {
    let grid = Grid::new(4, 3);
    assert_eq!(grid.neighbour(0, 0, (-1, 0)), None);
    assert_eq!(grid.neighbour(0, 0, (0, -1)), None);
    assert_eq!(grid.neighbour(3, 2, (1, 1)), None);
    assert_eq!(grid.neighbour(3, 2, (-1, -1)), Some((2, 1)));
    assert_eq!(grid.neighbour(1, 1, NEIGHBOURS[0]), Some((1, 0)), "north is up");
}

#[test]
fn every_neighbour_counts_once() {
    let mut centre = grid("### #.# ###");
    assert_eq!(centre.live_neighbours(1, 1), 8);
    centre.set(1, 1, true);
    assert_eq!(centre.live_neighbours(1, 1), 8, "not the cell itself");
    assert_eq!(centre.live_neighbours(0, 0), 3);
}

/// Seeds are deterministic, differ from each other, and are about half
/// alive.
#[test]
fn seeds_are_repeatable_different_and_about_half_alive() {
    let seeds: Vec<Grid> = (1..=4).map(|n| Grid::seeded(64, 64, n)).collect();
    assert_eq!(Grid::seeded(64, 64, 1), seeds[0]);
    for (i, a) in seeds.iter().enumerate() {
        for b in &seeds[i + 1..] {
            assert_ne!(a, b);
        }
        let alive = a.positions().filter(|&(x, y)| a.alive(x, y)).count();
        assert!((1800..2300).contains(&alive), "{alive} of 4096 alive");
    }
}

/// The same position gives the same state in a grid of any size.
#[test]
fn a_cell_seeds_the_same_in_any_grid() {
    let (small, large) = (Grid::seeded(4, 4, 7), Grid::seeded(64, 64, 7));
    for (x, y) in small.positions() {
        assert_eq!(small.alive(x, y), large.alive(x, y));
    }
}
