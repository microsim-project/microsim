//! The bytes of a large memory, of which only the blocks that were written take
//! space.

use std::collections::BTreeMap;
use std::ops::Range;

/// The size of a block.
const BLOCK: usize = 4 * 1024;

/// A memory of `T` by address, which holds the same everywhere at first.
#[derive(Clone, Debug)]
pub(super) struct Sparse<T> {
    blank: T,
    blocks: BTreeMap<usize, Box<[T]>>,
}

impl<T: Copy> Sparse<T> {
    /// A memory that holds `blank` everywhere.
    pub fn new(blank: T) -> Self {
        Sparse { blank, blocks: BTreeMap::new() }
    }

    pub fn get(&self, address: usize) -> T {
        self.blocks.get(&(address / BLOCK)).map_or(self.blank, |block| block[address % BLOCK])
    }

    pub fn set(&mut self, address: usize, value: T) {
        let blank = self.blank;
        let block = self.blocks.entry(address / BLOCK).or_insert_with(|| vec![blank; BLOCK].into());
        block[address % BLOCK] = value;
    }

    /// What `range` holds.
    pub fn read(&self, range: Range<usize>) -> Vec<T> {
        range.map(|address| self.get(address)).collect()
    }

    /// Have the blocks of `range`, which is a number of whole ones, hold what
    /// they did at first.
    pub fn clear(&mut self, range: Range<usize>) {
        debug_assert!(range.start.is_multiple_of(BLOCK) && range.end.is_multiple_of(BLOCK));
        let blocks = range.start / BLOCK..range.end / BLOCK;
        self.blocks.retain(|block, _| !blocks.contains(block));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_memory_is_blank_where_nothing_was_written() {
        let mut memory = Sparse::new(0xFF_u8);
        memory.set(BLOCK, 1);
        assert_eq!(memory.read(BLOCK - 1..BLOCK + 2), [0xFF, 1, 0xFF]);
    }

    #[test]
    fn clearing_a_block_leaves_its_neighbours() {
        let mut memory = Sparse::new(0xFF_u8);
        for block in 0..4 {
            memory.set(block * BLOCK, 1);
        }
        memory.clear(BLOCK..3 * BLOCK);
        let first: Vec<u8> = (0..4).map(|block| memory.get(block * BLOCK)).collect();
        assert_eq!(first, [1, 0xFF, 0xFF, 1]);
    }
}
