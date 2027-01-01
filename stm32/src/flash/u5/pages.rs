//! Sets of the pages of a bank.

use std::ops::{BitOr, RangeInclusive};

/// The words of a set: a bank has up to 256 pages (RM0456 rev 7 table 53).
const WORDS: usize = 8;

/// A set of a bank's pages, with a bit for each, as FLASH_SECBBxR1 to
/// FLASH_SECBBxR8 have them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pages([u32; WORDS]);

impl Pages {
    pub const NONE: Pages = Pages([0; WORDS]);

    /// The pages of `range`, all below 256. An empty range has none.
    pub fn of(range: RangeInclusive<u32>) -> Pages {
        let mut pages = Pages::NONE;
        for page in range {
            pages.0[page as usize / 32] |= 1 << (page % 32);
        }
        pages
    }

    pub fn has(&self, page: u32) -> bool {
        self.0[page as usize / 32] >> (page % 32) & 1 != 0
    }

    pub fn is_empty(&self) -> bool {
        *self == Pages::NONE
    }

    /// Whether the set has pages that a bank of `count` does not have.
    pub fn is_beyond(&self, count: u32) -> bool {
        (count..32 * WORDS as u32).any(|page| self.has(page))
    }

    /// The pages from 32 times `index` on.
    pub fn word(&self, index: usize) -> u32 {
        self.0[index]
    }

    pub fn word_mut(&mut self, index: usize) -> &mut u32 {
        &mut self.0[index]
    }
}

impl BitOr for Pages {
    type Output = Pages;

    fn bitor(self, other: Pages) -> Pages {
        Pages(std::array::from_fn(|index| self.0[index] | other.0[index]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_range_has_its_pages() {
        let pages = Pages::of(31..=200);
        let has: Vec<u32> = (0..256).filter(|&page| pages.has(page)).collect();
        assert_eq!(has, (31..=200).collect::<Vec<_>>());
        assert!(pages.is_beyond(200) && !pages.is_beyond(201));
        let (first, last) = (2, 1);
        let empty = Pages::of(first..=last);
        assert!(empty.is_empty() && !empty.is_beyond(0));
    }

    #[test]
    fn a_union_has_the_pages_of_both() {
        assert_eq!(Pages::of(0..=40) | Pages::of(41..=255), Pages::of(0..=255));
    }
}
