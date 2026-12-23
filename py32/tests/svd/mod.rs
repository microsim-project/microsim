//! Puya's SVDs as witnesses of the crate's descriptions.

use std::path::Path;

use microsim_desc::{Chip, Reset};

/// Puya's SVD `file` from the pack Puya.PY32F0xx_DFP.1.2.8, which the
/// environment variable `variable` names. It has no licence that lets it be
/// kept here.
pub fn read(variable: &str, file: &str) -> microsim_svd::Device {
    let path = std::env::var_os(variable).unwrap_or_else(|| {
        panic!("{variable} names {file} from Puya's pack Puya.PY32F0xx_DFP.1.2.8")
    });
    let path = Path::new(&path);
    let xml = std::fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    microsim_svd::parse(&xml).unwrap()
}

/// The manual's name for a peripheral, where the SVD's differs.
fn svd_name(name: &str) -> &str {
    match name {
        "DBGMCU" => "DBG",
        "LPTIM1" => "LPTIM",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
pub fn differences(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| ours.name == svd_name(&theirs.name)) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let Some(theirs) = svd.peripherals.iter().find(|p| svd_name(&p.name) == ours.name) else {
            differences.push(format!("{}: not in the SVD", ours.name));
            continue;
        };
        let name = &ours.name;
        if ours.base != Some(theirs.base_address) {
            differences
                .push(format!("{name}: base {:X?}, SVD {:#X}", ours.base, theirs.base_address));
        }
        let size = theirs.address_blocks.iter().map(|b| b.offset + b.size).max();
        if ours.size != size {
            differences.push(format!("{name}: size {:X?}, SVD {size:X?}", ours.size));
        }
        let mut our_interrupts: Vec<_> = ours.interrupts.iter().map(|i| i.number).collect();
        let mut their_interrupts: Vec<_> = theirs.interrupts.iter().map(|i| i.value).collect();
        our_interrupts.sort();
        their_interrupts.sort();
        if our_interrupts != their_interrupts {
            differences
                .push(format!("{name}: interrupts {our_interrupts:?}, SVD {their_interrupts:?}"));
        }
        let their_registers: Vec<_> =
            theirs.registers.iter().filter(|r| r.alternate_register.is_none()).collect();
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = their_registers.iter().find(|r| r.offset == offset) else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let their_reset =
                Reset { value: their.reset_value & their.reset_mask, defined: their.reset_mask };
            let our_reset =
                Reset { value: register.reset.value & register.reset.defined, ..register.reset };
            // Bits outside the SVD's mask are reserved, and it says nothing of
            // them.
            let same = our_reset.value & their_reset.defined == their_reset.value
                && our_reset.defined & their_reset.defined == their_reset.defined;
            if !same {
                differences.push(format!(
                    "{name}.{}: reset {}, SVD {}",
                    register.name,
                    show(our_reset),
                    show(their_reset)
                ));
            }
            if register.size != their.size {
                differences.push(format!(
                    "{name}.{}: {} bits, SVD {}",
                    register.name, register.size, their.size
                ));
            }
        }
        for their in &their_registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}
