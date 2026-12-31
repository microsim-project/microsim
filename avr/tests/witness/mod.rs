//! Comparing a chip's description with Microchip's ATDF of it, the witness.
//! Each test file lists the differences it expects, with the section of the
//! datasheet that decides each.

use microsim_desc::{Chip, Core, Fuse, Reset};

/// The description of the chip `name`, such as `"ATmega328P"`, as the crate has
/// it.
pub fn description(name: &str) -> Chip {
    let chips = microsim_avr::CHIPS.iter().map(|chip| chip().unwrap());
    chips.into_iter().find(|chip| chip.name == name).unwrap()
}

/// Microchip's ATDF of a chip, such as `"ATmega328P"`.
pub fn atdf(chip: &str) -> microsim_atdf::Device {
    let path = format!("{}/atdf/{chip}.atdf", env!("CARGO_MANIFEST_DIR"));
    microsim_atdf::parse(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Every way the description and the ATDF differ, one line each.
pub fn differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    let mut differences = Vec::new();
    registers(chip, atdf, &mut differences);
    interrupts(chip, atdf, &mut differences);
    memories(chip, atdf, &mut differences);
    functions(chip, atdf, &mut differences);
    parts(chip, atdf, &mut differences);
    packages(chip, atdf, &mut differences);
    differences
}

/// Where the registers differ: their names, sizes and reset values, and those
/// only one side has.
fn registers(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    let ours: Vec<(String, &microsim_desc::Register)> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.registers.iter().map(move |r| (format!("{}.{}", p.name, r.name), r)))
        .chain(chip.shared.iter().map(|s| (s.register.name.clone(), &s.register)))
        .collect();
    let theirs = atdf.registers("data");
    for (name, register) in &ours {
        let Some(their) = theirs.iter().find(|t| t.address == register.address) else {
            differences.push(format!("{name}: not in the ATDF"));
            continue;
        };
        if their.register.name != register.name {
            differences.push(format!("{name}: the ATDF's {}", their.register.name));
        }
        if their.register.size * 8 != register.size {
            differences.push(format!(
                "{name}: {} bits, ATDF {}",
                register.size,
                their.register.size * 8
            ));
        }
        if let Some(initial) = their.register.initial {
            let all = Reset { value: initial, defined: (1 << register.size) - 1 };
            if all != register.reset {
                differences.push(format!("{name}: reset {:?}, ATDF {initial:#X}", register.reset));
            }
        }
    }
    for their in &theirs {
        if !ours.iter().any(|(_, r)| r.address == their.address) {
            differences.push(format!(
                "ATDF has {}.{} at {:#X}",
                their.peripheral.name, their.register.name, their.address
            ));
        }
    }
}

/// Where the interrupts differ: each of the ATDF's has to be that of a
/// peripheral, under its name.
fn interrupts(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    for interrupt in &atdf.interrupts {
        let owner = chip.peripherals.iter().find_map(|p| {
            let ours = p.interrupts.iter().find(|i| i.number == interrupt.index)?;
            Some((&p.name, &ours.name))
        });
        match owner {
            None => differences.push(format!("{}: no peripheral's", interrupt.name)),
            Some((_, name))
                if interrupt.name == *name || interrupt.name.ends_with(&format!("_{name}")) => {}
            Some((peripheral, name)) => {
                differences.push(format!("{}: {peripheral}'s {name}", interrupt.name));
            }
        }
    }
}

/// The memories that the ATDF does not have.
fn memories(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    for memory in &chip.memories {
        let segment = atdf.address_space(&memory.space).and_then(|space| {
            space.segments.iter().find(|s| s.start == memory.start && Some(s.size) == memory.size)
        });
        if segment.is_none() {
            differences.push(format!("memory {}: not in the ATDF", memory.name));
        }
    }
}

/// Where the pads' functions differ.
fn functions(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    let mut atdf_functions: Vec<(String, String)> = Vec::new();
    for peripheral in &atdf.peripherals {
        for signal in peripheral.signals.iter().filter(|s| s.group != "P") {
            let index = signal.index.map(|i| i.to_string()).unwrap_or_default();
            let function = format!("{}.{}{index}", peripheral.name, signal.group);
            atdf_functions.push((signal.pad.clone(), function));
        }
    }
    for pad in &chip.pads {
        for function in &pad.functions {
            let function = match &function.peripheral {
                Some(peripheral) => format!("{peripheral}.{}", function.signal),
                None => function.signal.clone(),
            };
            if !atdf_functions.contains(&(pad.name.clone(), function.clone())) {
                differences.push(format!("{}: {function}, not in the ATDF", pad.name));
            }
        }
    }
    for (pad, function) in &atdf_functions {
        let ours = chip.pad(pad).is_some_and(|pad| {
            pad.functions.iter().any(|f| {
                f.peripheral.as_ref().map(|p| format!("{p}.{}", f.signal)).as_ref()
                    == Some(function)
            })
        });
        if !ours {
            differences.push(format!("{pad}: the ATDF's {function}, not ours"));
        }
    }
}

/// Where the parts differ, and their packages.
fn parts(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    for variant in &atdf.variants {
        let package = package_name(chip, &variant.package);
        match chip.parts.iter().find(|part| part.name == variant.ordercode) {
            None => differences.push(format!("ATDF has part {}", variant.ordercode)),
            Some(part) if part.package != package => differences
                .push(format!("part {}: {}, ATDF {}", part.name, part.package, variant.package)),
            Some(_) => {}
        }
    }
    for part in &chip.parts {
        if !atdf.variants.iter().any(|variant| variant.ordercode == part.name) {
            differences.push(format!("part {}: not in the ATDF", part.name));
        }
    }
}

/// Where the packages' pins differ, pads and supplies, and the packages only
/// one side has.
fn packages(chip: &Chip, atdf: &microsim_atdf::Device, differences: &mut Vec<String>) {
    for pinout in &atdf.pinouts {
        for name in packages_of(chip, atdf, pinout) {
            let Some(package) = chip.packages.iter().find(|package| package.name == name) else {
                differences.push(format!("ATDF has package {}", pinout.name));
                continue;
            };
            let pins = |supplies: bool| -> Vec<(String, Vec<String>)> {
                // By number, or for a grid array by row and column.
                let mut pins: Vec<(Option<u32>, String, Vec<String>)> = pinout
                    .pins
                    .iter()
                    .filter(|(_, pad)| SUPPLIES.contains(&&pad[..]) == supplies)
                    .map(|(pin, pad)| (pin.parse().ok(), pin.clone(), vec![pad.clone()]))
                    .collect();
                pins.sort();
                pins.into_iter().map(|(_, pin, pads)| (pin, pads)).collect()
            };
            if package.pins != pins(false) {
                differences.push(format!("package {name}: pins differ from the ATDF's"));
            }
            if package.supplies != pins(true) {
                differences.push(format!("package {name}: supply pins differ from the ATDF's"));
            }
        }
    }
    for package in &chip.packages {
        let named = |pinout| packages_of(chip, atdf, pinout).contains(&&package.name[..]);
        if !atdf.pinouts.iter().any(named) {
            differences.push(format!("package {}: not in the ATDF", package.name));
        }
    }
}

/// The packages, by the datasheets' names, that have the pins of `pinout`:
/// those of the variants that name it, or that of its own name where none
/// does. The ATmega16U2's ATDF gives its two packages one pinout, QUAD.
fn packages_of<'a>(
    chip: &Chip,
    atdf: &'a microsim_atdf::Device,
    pinout: &'a microsim_atdf::Pinout,
) -> Vec<&'a str> {
    let mut names: Vec<_> = atdf
        .variants
        .iter()
        .filter(|variant| variant.pinout.as_ref() == Some(&pinout.name))
        .map(|variant| package_name(chip, &variant.package))
        .collect();
    names.dedup();
    if names.is_empty() {
        names.push(package_name(chip, &pinout.name));
    }
    names
}

/// Where the fuse bytes differ: their addresses, sizes, shipped values and
/// fields.
pub fn fuse_differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    byte_differences(&chip.fuses, "fuse", atdf, "FUSE")
}

/// Where the lock bit bytes differ, as for the fuses.
pub fn lock_differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    byte_differences(&chip.locks, "lock", atdf, "LOCKBIT")
}

/// Where the bytes `ours`, described as fuses are, differ from the registers
/// of the ATDF's module `module`. `what` names them in the differences.
fn byte_differences(
    ours: &[Fuse],
    what: &str,
    atdf: &microsim_atdf::Device,
    module: &str,
) -> Vec<String> {
    let mut differences = Vec::new();
    let module = atdf.module(module).unwrap();
    let theirs: Vec<_> = module.register_groups.iter().flat_map(|group| &group.registers).collect();
    for fuse in ours {
        let name = &fuse.name;
        let Some(their) = theirs.iter().find(|their| their.name == fuse.name) else {
            differences.push(format!("{what} {name}: not in the ATDF"));
            continue;
        };
        if (their.offset, their.size * 8) != (fuse.address, fuse.size) {
            differences
                .push(format!("{what} {name}: at {}, ATDF at {}", fuse.address, their.offset));
        }
        if their.initial != Some(fuse.shipped) {
            differences.push(format!(
                "{what} {name}: shipped {:#X}, ATDF {:?}",
                fuse.shipped, their.initial
            ));
        }
        for field in &fuse.fields {
            if !their.bitfields.iter().any(|b| b.name == field.name && b.mask == field.mask()) {
                differences.push(format!("{what} {name}: {}, not in the ATDF", field.name));
            }
        }
        for bitfield in &their.bitfields {
            if !fuse.fields.iter().any(|f| f.name == bitfield.name && f.mask() == bitfield.mask) {
                differences.push(format!("{what} {name}: the ATDF's {}, not ours", bitfield.name));
            }
        }
    }
    for their in &theirs {
        if !ours.iter().any(|fuse| fuse.name == their.name) {
            differences.push(format!("ATDF has {what} {}", their.name));
        }
    }
    differences
}

/// The supplies in the ATDFs' pinouts, which a package has apart from its
/// pads: supplies, grounds and the ADC's reference. UVCC, UGND and UCAP are
/// the supply, ground and regulator output of the USB pads, Atmel-7766J
/// sections 2.2.10 to 2.2.12 and Atmel-7799E sections 2.2.9 to 2.2.11.
const SUPPLIES: [&str; 8] = ["GND", "VCC", "VDD", "AVCC", "AREF", "UVCC", "UGND", "UCAP"];

/// The datasheets' name for a package, the drawing code of the ordering
/// information, where the ATDF names it by its type. The datasheets of the
/// newer tinyAVR do too, and `chip` has that name then.
fn package_name<'a>(chip: &Chip, atdf: &'a str) -> &'a str {
    match atdf {
        _ if chip.packages.iter().any(|package| package.name == atdf) => atdf,
        "TQFP32" => "32A",
        "QFN32" => "32M1-A",
        "QFN28" => "28M1",
        "PDIP28" => "28P3",
        "TQFP44" => "44ML",
        "QFN44" => "44PW",
        "TQFP100" => "100A",
        "SOIC14" => "14S1",
        "PDIP14" => "14P3",
        "PDIP8" => "8P3",
        "SOIC8" => "8S2",
        "MLF10" => "10M1",
        "TSSOP8" => "8X",
        "UFBGA16" => "15CC1",
        "SOT23-6" => "6ST1",
        "UDFN8" => "8MA4",
        "QFN20" | "MLF20" => "20M1",
        "VQFN20" => "20M2",
        other => other,
    }
}

/// The AVR core of a description.
pub fn avr_core(chip: &Chip) -> &microsim_desc::AvrCore {
    match &chip.core {
        Core::Avr(core) => core,
        _ => panic!("{} is not an AVR", chip.name),
    }
}

/// The signature bytes the ATDF gives.
pub fn atdf_signature(atdf: &microsim_atdf::Device) -> Vec<u8> {
    (0..3)
        .map(|byte| {
            let value = atdf.property("SIGNATURES", &format!("SIGNATURE{byte}")).unwrap();
            u8::from_str_radix(value.trim_start_matches("0x"), 16).unwrap()
        })
        .collect()
}

/// The boot loader section's sizes in words, by BOOTSZ, as the ATDF gives
/// them: as captions of BOOTSZ's values, such as "Boot Flash size=256 words
/// start address=$3F00". Each start has to be the size before the end of the
/// chip's flash.
#[cfg(feature = "classic")]
pub fn atdf_boot_words(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<u32> {
    let fuse = atdf.module("FUSE").unwrap();
    let mut bitfields = fuse.register_groups[0].registers.iter().flat_map(|r| &r.bitfields);
    let bootsz = bitfields.find(|bitfield| bitfield.name == "BOOTSZ").unwrap();
    let group = bootsz.values.as_deref().unwrap();
    let values = &fuse.value_groups.iter().find(|g| g.name == group).unwrap().values;
    let flash = chip.memories.iter().find(|memory| memory.name == "flash").unwrap();
    let flash_words = flash.size.unwrap() / 2;
    let mut theirs = vec![0; values.len()];
    for value in values {
        let caption = value.caption.as_deref().unwrap();
        let size = caption.split("size=").nth(1).unwrap().split(' ').next().unwrap();
        let size: u32 = size.parse().unwrap();
        let start = caption.split('$').nth(1).unwrap();
        assert_eq!(u32::from_str_radix(start, 16).unwrap(), flash_words - size, "{caption}");
        theirs[value.value as usize] = size;
    }
    theirs
}

/// The supply pins of the chip's package `package` in the order of its pins,
/// as `"7 VCC"`, and the number of pins it has.
#[cfg(feature = "classic")]
pub fn supply_pins(chip: &Chip, package: &str) -> (Vec<String>, usize) {
    let package = chip.packages.iter().find(|p| p.name == package).unwrap();
    assert!(package.unconnected.is_empty(), "{}", package.name);
    let pins = package.supplies.iter().map(|(pin, names)| format!("{pin} {}", names.join("/")));
    (pins.collect(), package.count)
}

/// The speed grade of the VCC of `part`, as millivolts and megahertz.
#[cfg(feature = "classic")]
pub fn speed_grade(chip: &Chip, part: &str) -> Vec<(i64, u64)> {
    let supplies = chip.supplies_of(chip.part(part).unwrap());
    let vcc = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
    let points = vcc.speed.as_ref().unwrap().points().iter();
    points.map(|(volts, clock)| (volts.as_uv() / 1000, clock.as_hz() / 1_000_000)).collect()
}
