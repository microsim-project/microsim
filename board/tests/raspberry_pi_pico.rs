//! The Raspberry Pi Pico that Microsim has, against Raspberry Pi's schematic.
//!
//! The RP2040's boot ROM is not part of Microsim, so the tests that run it are
//! ignored by default. They need `RP2040_BOOTROM` to name the 16 kB image of a
//! B2 chip.

use std::collections::BTreeMap;

use microsim_board::file::{Board, File};
use microsim_board::{boards, load};
use microsim_core::FindingKind;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Time};

/// The nets of RPI-PICO Rev 3: see `raspberry-pi/README.md`.
const NETS: &str = include_str!("raspberry-pi/raspberry-pi-pico-r3.nets");

/// The pins of J0 from pin 1, by the schematic and by figure 2 of the Pico
/// datasheet, build d9d02bdfeecd. Those that the board file leaves out are
/// empty.
const J0: [&str; 40] = [
    "GP0", "GP1", "GND", "GP2", "GP3", "GP4", "GP5", "GND", "GP6", "GP7", "GP8", "GP9", "GND",
    "GP10", "GP11", "GP12", "GP13", "GND", "GP14", "GP15", "GP16", "GP17", "GND", "GP18", "GP19",
    "GP20", "GP21", "GND", "GP22", "RUN", "GP26", "GP27", "GND", "GP28", "ADC_VREF", "3V3", "",
    "GND", "", "VBUS",
];

/// What the board file calls the pin `pin` of the schematic, if it has it.
fn ours(pin: &str, file: &File) -> Option<String> {
    let (reference, pin) = pin.split_once('.').unwrap();
    let pin = match (reference, pin) {
        ("J0", number) => {
            let name = J0[number.parse::<usize>().unwrap() - 1];
            return (!name.is_empty()).then(|| name.to_owned());
        }
        // The case of the crystal, which that of the file does not have, and
        // the USB pins and GPIO29, which are open as what is on them is left
        // out.
        ("X1", "2" | "4") | ("U1", "41" | "46" | "47") => return None,
        (_, "a") => "1",
        ("X1", "3") | (_, "b") => "2",
        (_, number) => number,
    };
    file.components.contains_key(reference).then(|| format!("{reference}.{pin}"))
}

/// The board with `rom` as the boot ROM, and `blink.elf` in the flash.
fn pico(rom: Vec<u8>) -> (Sim, Board) {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../rp/tests/firmware/blink.elf");
    let mut sim = Sim::new();
    let board = load(boards::RASPBERRY_PI_PICO)
        .unwrap()
        .memory("U1", "rom", rom)
        .firmware(std::fs::read(path).unwrap())
        .build(&mut sim)
        .unwrap_or_else(|error| panic!("{error}"));
    (sim, board)
}

#[test]
fn the_pico_is_connected_as_in_raspberry_pis_schematic() {
    let (_, board) = pico(vbus_to_led());
    let file = File::parse(boards::RASPBERRY_PI_PICO).unwrap();
    let mut nets: BTreeMap<NetId, &str> = BTreeMap::new();
    let mut compared = Vec::new();
    for line in NETS.lines() {
        let (name, pins) = line.split_once(' ').unwrap();
        // The schematic gives the ground of the analog inputs a symbol of its
        // own, and nothing on it but its pin of J0.
        let name = if name == "AGND" { "GND" } else { name };
        let pins: Vec<_> = pins.split(' ').filter_map(|pin| ours(pin, &file)).collect();
        for pin in &pins {
            let net = board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
            // Pins are on one net exactly if they are on one of the
            // schematic's.
            assert_eq!(*nets.entry(net).or_insert(name), name, "{pin}");
            assert_eq!(board.net(&pins[0]), Some(net), "{pin} and {}", pins[0]);
        }
        compared.extend(pins);
    }

    let count = |reference: &str| compared.iter().filter(|pin| pin.starts_with(reference)).count();
    assert_eq!((count("U1."), count("U3.")), (57 - 3, 8));
    for reference in file.components.keys().filter(|reference| !reference.starts_with('U')) {
        assert_eq!(count(&format!("{reference}.")), 2, "{reference}");
    }
    // J2 is not in the list of nets, and TP6 is on the other end of R11.
    let others = [("SWCLK", "U1.24"), ("SWDIO", "U1.25"), ("TP6", "R11.1"), ("AGND", "U1.57")];
    for (pin, on) in others {
        assert_eq!(board.net(pin), board.net(on), "{pin}");
    }
    for pin in file.pins.keys() {
        let known = J0.contains(&&pin[..]) || others.iter().any(|(other, _)| other == pin);
        assert!(known, "the schematic has no {pin}");
    }
}

#[test]
fn the_pico_needs_its_boot_rom() {
    let error = load(boards::RASPBERRY_PI_PICO)
        .unwrap()
        .firmware(":00000001FF\n")
        .build(&mut Sim::new())
        .unwrap_err();
    assert_eq!(error.key, "component.U1");
    assert!(error.message.contains("its boot ROM's image is not given"), "{error}");
}

/// A boot ROM of 16 kB with a program that keeps GPIO25, the LED, at the level
/// of GPIO24. The vector table has the stack at the top of the SRAM and the
/// reset vector at 0x100, where the program is. Encoded by the ARMv6-M
/// Architecture Reference Manual, DDI0419E section A6.7.
///
/// RP2040 datasheet build 4c5ccacb2c2f: RESETS is at 0x4000C000 (section
/// 2.2.2), with an alias at 0x3000 that clears bits (section 2.1.2), and
/// IO_BANK0 and PADS_BANK0 are its bits 5 and 8 (table 203). GPIO24_CTRL and
/// GPIO25_CTRL are at 0x400140C4 and 0x400140CC (table 284), and function 5 is
/// the SIO (table 280). The SIO's GPIO_IN, GPIO_OUT and GPIO_OE_SET are at
/// 0xD0000004, 0xD0000010 and 0xD0000024 (table 17).
fn vbus_to_led() -> Vec<u8> {
    let code: [u16; 28] = [
        0x4808, // ldr r0, =0x4000F000: RESETS, clearing
        0x4909, // ldr r1, =0x120: IO_BANK0 and PADS_BANK0
        0x6001, // str r1, [r0]
        0x4809, // ldr r0, =0x400140C4: GPIO24_CTRL
        0x2105, // movs r1, #5: the SIO
        0x6001, // str r1, [r0]
        0x6081, // str r1, [r0, #8]: GPIO25_CTRL
        0x4808, // ldr r0, =0xD0000000: the SIO
        0x4908, // ldr r1, =0x02000000: GPIO25
        0x6241, // str r1, [r0, #0x24]: GPIO_OE_SET
        0x2201, // movs r2, #1
        0x0612, // lsls r2, r2, #24: GPIO24
        0x6841, // ldr r1, [r0, #4]: GPIO_IN
        0x4011, // ands r1, r2
        0x0049, // lsls r1, r1, #1: GPIO25
        0x6101, // str r1, [r0, #0x10]: GPIO_OUT
        0xE7FA, // b to the read of GPIO_IN
        0x0000, // padding to the literal pool
        0xF000, 0x4000, 0x0120, 0x0000, 0x40C4, 0x4001, 0x0000, 0xD000, 0x0000, 0x0200,
    ];
    let mut rom = vec![0; 0x4000];
    rom[..4].copy_from_slice(&0x2004_2000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x0000_0101_u32.to_le_bytes());
    for (word, bytes) in code.iter().zip(rom[0x100..].chunks_mut(2)) {
        bytes.copy_from_slice(&word.to_le_bytes());
    }
    rom
}

/// Pico datasheet build d9d02bdfeecd section 2.1: GPIO24 is "VBUS sense - high
/// if VBUS is present, else low".
#[test]
fn gpio24_of_the_pico_is_high_while_vbus_is_present() {
    let (mut sim, board) = pico(vbus_to_led());
    let led = board.net("U1.GPIO25").unwrap();
    for (volts, level) in [(5.0, Level::High), (0.0, Level::Low), (5.0, Level::High)] {
        sim.set_source(board.supply("VBUS").unwrap(), volts);
        let end = sim.now() + Time::from_ms(1);
        sim.run_until(end).unwrap_or_else(|fault| panic!("{fault}"));
        assert_eq!(sim.nets().level(led), level, "at {volts} V");
    }
}

/// Section 4.3 of the Pico datasheet, build d9d02bdfeecd, has the ADC's supply
/// from 3V3 through a filter. Nothing in the simulation draws current from it.
#[test]
fn the_picos_chip_has_its_supplies() {
    let (mut sim, board) = pico(vbus_to_led());
    sim.run_until(Time::from_ms(1)).unwrap_or_else(|fault| panic!("{fault}"));
    let gnd = board.net("GND").unwrap();
    for (pin, volts) in
        [("U1.IOVDD", 3.3), ("U1.ADC_AVDD", 3.3), ("ADC_VREF", 3.3), ("U1.DVDD", 1.1)]
    {
        let is = sim.voltage(board.net(pin).unwrap(), gnd).unwrap();
        assert!((is - volts).abs() < 1e-9, "{pin} is at {is} V");
    }
}

fn boot_rom() -> Vec<u8> {
    let path = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    std::fs::read(&path).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
}

/// The boot ROM finds the firmware in the flash and runs it. `blink.rs` toggles
/// the LED on GPIO25 every 100 ms, and the first time after more than 100 ms.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_pico_blinks_with_firmware_in_its_flash() {
    let (mut sim, board) = pico(boot_rom());
    let led = board.net("U1.GPIO25").unwrap();
    let mut toggles = Vec::new();
    let mut level = Level::Low;
    for ms in 100..700 {
        sim.run_until(Time::from_ms(ms)).unwrap_or_else(|fault| panic!("{fault}"));
        if sim.nets().level(led) != level {
            level = sim.nets().level(led);
            toggles.push(ms);
        }
    }
    assert!(toggles.len() >= 5, "{toggles:?}");
    assert!(toggles.windows(2).all(|pair| pair[1] - pair[0] == 100), "{toggles:?}");
    // Nothing but the reads of floating pins that the board allows.
    assert!(sim.findings().iter().all(|finding| finding.kind == FindingKind::FloatingInput));
}

/// Section 2.1 of the Pico datasheet, build d9d02bdfeecd: "TP6 can be used to
/// drive the system into mass-storage USB programming mode (by shorting it low
/// at power-up)". The firmware does not run then, so the LED stays off.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_pico_does_not_run_its_flash_with_tp6_low() {
    let (mut sim, board) = pico(boot_rom());
    let [tp6, gnd, vcc] = ["TP6", "GND", "3V3"].map(|pin| board.net(pin).unwrap());
    let button = sim.add_component("SW1", None);
    sim.set_rails(button, Rails { vcc, gnd });
    let mut button = sim.build(button);
    let driver = button.add_driver(tp6, Electrical::PLACEHOLDER);
    button.push_pull(driver, "pressed");
    button.drive(driver, Drive::Low);
    // The ROM goes on to its USB boot, which is not modelled.
    let fault = sim.run_until(Time::from_ms(300)).expect_err("USB boot is not modelled");
    assert!(fault.to_string().contains("ROSC"), "{fault}");
    let history = sim.nets().history(board.net("U1.GPIO25").unwrap());
    assert!(history.iter().all(|&(_, level)| level != Level::High));
}
