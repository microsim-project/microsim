//! The integration tests of `microsim-py32`, as one binary. A file next to this
//! one runs only if it is a module here.

use microsim_desc::Chip;

mod blink;
mod echo;
mod f002a_description;
mod f002b_c_description;
mod f002b_description;
mod f003_description;
mod f021_description;
mod f030_description;
mod f031_description;
mod f032_description;
mod f040_description;
mod f040_e_description;
mod f07x_description;
mod f07x_e_description;
mod hal;
mod l020_description;
mod l090_description;
mod svd;

/// The description of the chip `name`, such as `"PY32F030"`, as the crate has
/// it.
fn description(name: &str) -> Chip {
    let mut chips = microsim_py32::CHIPS.iter().map(|chip| chip().unwrap());
    chips.find(|chip| chip.name == name).unwrap()
}
mod third_party;
