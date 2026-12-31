//! AVR parts as blueprints: what a builder that knows a part only by its
//! name builds an AVR chip through.

use microsim_core::part::{Blueprint, Item, SetupError};
use microsim_desc::{Chip, Core};

use crate::error::Error;
#[cfg(feature = "xt")]
use crate::xt;

#[cfg(feature = "classic")]
mod classic;

/// The part `part` of `chip`, such as `"ATmega328P-PU"`, as it is shipped.
///
/// It is an error if the feature that has the chip's core is off.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let is_xt = matches!(&chip.core, Core::Avr(core) if core.instruction_set == "AVRxt");
    match is_xt {
        #[cfg(feature = "xt")]
        true => xt::blueprint::blueprint(chip, part),
        #[cfg(feature = "classic")]
        false => classic::blueprint(chip, part),
        #[cfg(not(all(feature = "classic", feature = "xt")))]
        _ => {
            let feature = if is_xt { "xt" } else { "classic" };
            Err(Error::Unsupported(format!("the {part} needs the feature {feature}")))
        }
    }
}

/// Refuse to set the fuse or fuse byte `name` too if it has bits in common with
/// another of those `set`, which `place` finds.
pub(crate) fn fuse_clash(
    set: &[String],
    name: &str,
    place: impl Fn(&str) -> Option<(usize, u32)>,
) -> Result<(), SetupError> {
    let place = |name: &str| place(name).expect("it was set");
    let (index, mask) = place(name);
    let shares = |other: &&String| {
        let (at, bits) = place(other);
        *other != name && at == index && bits & mask != 0
    };
    if let Some(other) = set.iter().find(shares) {
        let why = format!("{name} and {other} have bits in common: only one can be set");
        return Err(SetupError::unsupported(Item::Fuse, why));
    }
    Ok(())
}
