use microsim_core::peripheral::Size;

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f071().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// Datasheet V0.8 table 1-1: 128 or 64 Kbytes of flash, with 16 or 8 Kbytes of
/// SRAM.
#[test]
fn a_part_has_the_flash_and_the_sram_of_its_size() {
    for (name, flash, ram) in
        [("PY32F071P1BU6", 128, 16), ("PY32F071C18T6", 64, 8), ("PY32F071K18U6", 64, 8)]
    {
        let part = part(name).unwrap();
        let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
        assert_eq!((part.flash, part.ram), expected, "{name}");
    }
}

/// Datasheet V0.8 figure 3-3: the CSP64 has PF9 on ball H1, PA8 on A1 and PA3
/// on H8. Figure 3-4: the QFN56 has PC13 on pin 1, PB12 on 28 and PB9 on 55.
#[test]
fn the_packages_of_no_other_chip_have_their_pads() {
    let chip = f0::py32f071().unwrap();
    let pad = |package: &str, pin: &str| {
        let package = chip.packages.iter().find(|listed| listed.name == package).unwrap();
        package.pins.iter().find(|(number, _)| number == pin).unwrap().1.clone()
    };
    for (package, pin, expected) in [
        ("CSP64_R1", "H1", "PF9"),
        ("CSP64_R1", "A1", "PA8"),
        ("CSP64_R1", "H8", "PA3"),
        ("QFN56_P1", "1", "PC13"),
        ("QFN56_P1", "28", "PB12"),
        ("QFN56_P1", "55", "PB9"),
    ] {
        assert_eq!(pad(package, pin), [expected], "{package} {pin}");
    }
}

/// Datasheet V0.8 table 1-1 has no CAN. Reference manual V0.2 section 3.2: it
/// is at 0x4000_6400 on the chip that has it.
#[test]
fn the_chip_has_no_can() {
    assert!(f0::py32f071().unwrap().peripherals.iter().all(|listed| listed.name != "CAN"));
    let mut mcu = Standalone::new(device()).unwrap();
    assert!(mcu.read(0x4000_6400, Size::Word).is_err());
}
