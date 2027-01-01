//! What a page is about: a chip, or a part around the chips.

use std::ptr;

use microsim_desc::Chip;
use microsim_parts::description::Description;
use microsim_registry::registry::{Family, Listing, Source};

/// A chip or a part, as its description has it, with all of its ordering codes.
#[derive(Clone, Debug)]
pub struct Subject {
    pub family: Family,
    /// The name of a chip, such as `"ATmega328P"`, or the first ordering code
    /// of a part.
    pub name: &'static str,
    /// At least one.
    pub listings: Vec<&'static Listing>,
}

/// What describes a [`Subject`].
pub(crate) enum Described {
    Chip(&'static Chip),
    Part(&'static Description),
}

impl Subject {
    /// Whether a page that names `name` means this.
    pub fn is_called(&self, name: &str) -> bool {
        let is_part = self.family == Family::Parts;
        self.name == name || is_part && self.listings.iter().any(|one| one.name() == name)
    }

    pub(crate) fn described(&self) -> Described {
        match self.listings[0].source {
            Source::Chip(chip) => Described::Chip(chip),
            Source::Part(description) => Described::Part(description),
            _ => unreachable!("a part is described as a chip or as a part"),
        }
    }
}

/// Every chip and part of the registry, in its order.
pub fn subjects() -> Vec<Subject> {
    let of_one = |one: &Listing, next: &Listing| match (one.source, next.source) {
        (Source::Chip(one), Source::Chip(next)) => ptr::eq(one, next),
        (Source::Part(one), Source::Part(next)) => ptr::eq(one, next),
        _ => false,
    };
    let subject = |listings: &'static [Listing]| {
        let first = &listings[0];
        let name = first.chip().map_or(first.name(), |chip| &chip.name);
        Subject { family: first.family, name, listings: listings.iter().collect() }
    };
    microsim_registry::registry::parts().chunk_by(of_one).map(subject).collect()
}
