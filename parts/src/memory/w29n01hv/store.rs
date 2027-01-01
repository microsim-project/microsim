//! What the chip keeps without power.

use std::collections::{BTreeMap, BTreeSet};

use super::{PAGE, PAGES, SIZE};

/// An operation that changes the memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Change {
    /// Program a page with these bytes. Those that are FFh change nothing.
    Program(usize, Vec<Option<u8>>),
    /// Erase a block.
    Erase(usize),
}

/// A page that was programmed.
#[derive(Clone, Debug)]
struct Page {
    bytes: Box<[Option<u8>]>,
    /// How often since it was erased.
    programs: u32,
}

/// The memory.
#[derive(Clone, Debug)]
pub struct Store {
    /// What it held at first, up to the last page that was not erased.
    image: Vec<u8>,
    /// The pages that changed since. `None` is an erased one.
    pages: BTreeMap<usize, Option<Page>>,
    /// The blocks whose programs and erases fail.
    pub worn: BTreeSet<usize>,
    /// What goes on.
    pub change: Option<Change>,
}

impl Store {
    pub fn new(image: &[u8]) -> Store {
        let is_erased = |page: &&[u8]| **page == [0xFF; PAGE][..page.len()];
        let erased = image.rchunks_exact(PAGE).take_while(is_erased).count();
        // Only whole pages from the end on, if the image is made of those.
        let erased = if image.len().is_multiple_of(PAGE) { erased } else { 0 };
        let image = image[..image.len() - erased * PAGE].to_vec();
        Store { image, pages: BTreeMap::new(), worn: BTreeSet::new(), change: None }
    }

    /// What the image has of a page, which may be less than all of it.
    fn image(&self, page: usize) -> &[u8] {
        let start = (page * PAGE).min(self.image.len());
        &self.image[start..(start + PAGE).min(self.image.len())]
    }

    fn held(&self, page: usize) -> Page {
        debug_assert!(page < SIZE / PAGE);
        if let Some(page) = self.pages.get(&page) {
            let erased = || Page { bytes: vec![Some(0xFF); PAGE].into(), programs: 0 };
            return page.clone().unwrap_or_else(erased);
        }
        let mut bytes: Vec<Option<u8>> = self.image(page).iter().copied().map(Some).collect();
        bytes.resize(PAGE, Some(0xFF));
        Page { bytes: bytes.into(), programs: self.programs(page) }
    }

    /// How often a page was programmed since it was erased. What the image has
    /// of it counts as once.
    pub fn programs(&self, page: usize) -> u32 {
        match self.pages.get(&page) {
            Some(page) => page.as_ref().map_or(0, |page| page.programs),
            None => u32::from(self.image(page).iter().any(|&byte| byte != 0xFF)),
        }
    }

    pub fn page(&self, page: usize) -> Vec<Option<u8>> {
        self.held(page).bytes.into()
    }

    pub fn byte_set(&mut self, page: usize, column: usize, byte: u8) {
        let mut held = self.held(page);
        held.bytes[column] = Some(byte);
        self.pages.insert(page, Some(held));
    }

    /// Whether a later page of the block than `page` is programmed.
    pub fn is_out_of_order(&self, page: usize) -> bool {
        let end = (page / PAGES + 1) * PAGES;
        (page + 1..end).any(|page| self.programs(page) != 0)
    }

    /// The change that went on is done, or if it `is_cut` short, is not.
    /// Returns whether it failed.
    pub fn finish(&mut self, is_cut: bool) -> bool {
        let Some(change) = self.change.take() else { return false };
        let (Change::Program(page, _) | Change::Erase(page)) = change;
        let block = if matches!(change, Change::Erase(_)) { page } else { page / PAGES };
        let fails = self.worn.contains(&block);
        let is_spoilt = is_cut || fails;
        match change {
            Change::Program(page, data) => {
                let mut held = self.held(page);
                held.programs += 1;
                for (byte, data) in held.bytes.iter_mut().zip(data) {
                    *byte = match (*byte, data) {
                        (byte, Some(0xFF)) => byte,
                        (Some(0), _) => Some(0),
                        (Some(byte), Some(data)) if !is_spoilt => Some(byte & data),
                        _ => None,
                    };
                }
                self.pages.insert(page, Some(held));
            }
            Change::Erase(block) => {
                for page in block * PAGES..(block + 1) * PAGES {
                    let unknown = Page { bytes: vec![None; PAGE].into(), programs: 1 };
                    self.pages.insert(page, is_spoilt.then_some(unknown));
                }
            }
        }
        fails
    }
}
