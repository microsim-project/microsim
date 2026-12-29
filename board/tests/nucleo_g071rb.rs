//! The NUCLEO-G071RB that Microsim has, against ST's user manual UM2324 rev 5.
//!
//! The board file is written from the schematic. Its nets are not in the
//! repository, as it comes under ST's Open Platform License Agreement.

use std::collections::BTreeMap;
use std::ops::Bound;

use microsim_board::file::{Board, File};
use microsim_board::{boards, load};
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Time};

/// UM2324 rev 5 table 12: the signals of the Arduino headers and the pads that
/// they are on. A4 and A5 are on the first of the two that it gives as the
/// solder bridges are by default, by table 10.
const ARDUINO: [(&str, &str); 23] = [
    ("NRST", "PF2"),
    ("A0", "PA0"),
    ("A1", "PA1"),
    ("A2", "PA4"),
    ("A3", "PB1"),
    ("A4", "PB11"),
    ("A5", "PB12"),
    ("D15", "PB8"),
    ("D14", "PB9"),
    ("D13", "PA5"),
    ("D12", "PA6"),
    ("D11", "PA7"),
    ("D10", "PB0"),
    ("D9", "PC7"),
    ("D8", "PA9"),
    ("D7", "PA8"),
    ("D6", "PB14"),
    ("D5", "PB4"),
    ("D4", "PB5"),
    ("D3", "PB3"),
    ("D2", "PA10"),
    ("D1", "PC4"),
    ("D0", "PC5"),
];

/// UM2324 rev 5 table 13: the labels of the chip's pins, from pin 1.
const CHIP: [&str; 64] = [
    "PC11", "PC12", "PC13", "PC14", "PC15", "VBAT", "AVDD", "VDD", "GND", "PF0", "PF1", "PF2",
    "PC0", "PC1", "PC2", "PC3", "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PC4",
    "PC5", "PB0", "PB1", "PB2", "PB10", "PB11", "PB12", "PB13", "PB14", "PB15", "PA8", "PA9",
    "PC6", "PC7", "PD8", "PD9", "PA10", "PA11", "PA12", "PA13", "PA14", "PA15", "PC8", "PC9",
    "PD0", "PD1", "PD2", "PD3", "PD4", "PD5", "PD6", "PB3", "PB4", "PB5", "PB6", "PB7", "PB8",
    "PB9", "PC10",
];

/// What `board` builds, with typical parameters: the chip starts on its RC
/// oscillator.
fn build(board: impl FnOnce(&mut Sim) -> Board) -> (Sim, Board) {
    let mut sim = Sim::new();
    sim.params_set(Param::Typical);
    let board = board(&mut sim);
    (sim, board)
}

/// The board with `hello.elf`, which says hello on PA2 and then toggles PA5
/// every 100 ms.
fn hello() -> (Sim, Board) {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../stm32/tests/firmware/g071/hello.elf");
    build(|sim| {
        let firmware = std::fs::read(path).unwrap();
        let loader = load(boards::NUCLEO_G071RB).unwrap().firmware(firmware);
        loader.build(sim).unwrap_or_else(|error| panic!("{error}"))
    })
}

fn run(sim: &mut Sim, ms: u64) {
    let end = sim.now() + Time::from_ms(ms);
    sim.advance_to(end).unwrap_or_else(|fault| panic!("{fault}"));
}

/// The times at which `net` changed after `start`.
fn changes(sim: &Sim, net: NetId, start: Time) -> Vec<Time> {
    let range = (Bound::Excluded(start), Bound::Included(sim.now()));
    sim.nets().changes_in(net, range).map(|change| change.time).collect()
}

#[test]
fn the_nucleo_is_connected_as_in_the_manual() {
    let (_, board) = hello();
    let net = |pin: &str| board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
    let supplies = ["VBAT", "AVDD", "VDD"];

    let mut on: BTreeMap<NetId, &str> = BTreeMap::new();
    for (index, label) in CHIP.into_iter().enumerate() {
        let chip = net(&format!("U7.{}", index + 1));
        let label = if supplies.contains(&label) { "3V3" } else { label };
        assert_eq!(*on.entry(chip).or_insert(label), label, "pins on one net");
        // The LSE's pins are on no header, by the default of SB23 and SB24 in
        // table 10, and PF2 is there as NRST.
        if !["PC14", "PC15", "PF2"].contains(&label) {
            assert_eq!(net(label), chip, "{label}");
        }
    }
    for (signal, pad) in ARDUINO {
        assert_eq!(net(signal), net(&format!("U7.{pad}")), "{signal}");
    }
    // Section 6.10 has LD4 on PA5, and section 6.11 has B1 on PC13.
    let others =
        [("LD4", "PA5"), ("B1", "PC13"), ("IOREF", "3V3"), ("VDD", "3V3"), ("VBAT", "3V3")];
    for (pin, label) in others.into_iter().chain([("AGND", "GND")]) {
        assert_eq!(net(pin), net(label), "{pin}");
    }
    assert!(!on.contains_key(&net("5V")));

    let file = File::parse(boards::NUCLEO_G071RB).unwrap();
    for pin in file.pins.keys().map(|pin| &pin[..]) {
        let known = CHIP.contains(&pin)
            || ARDUINO.iter().any(|(signal, _)| *signal == pin)
            || others.iter().any(|(other, _)| *other == pin)
            || ["3V3", "5V", "AGND"].contains(&pin);
        assert!(known, "the manual has no {pin}");
    }
}

/// UM2324 rev 5 section 6.10: LD4 is "connected to ARDUINO signal D13
/// corresponding to STM32 I/O PA5", and is lit by a high level.
#[test]
fn the_nucleo_blinks_ld4() {
    let (mut sim, board) = hello();
    let led = board.net("LD4").unwrap();
    run(&mut sim, 550);
    let toggles = changes(&sim, led, Time::from_ms(50));
    assert_eq!(toggles.len(), 5, "{toggles:?}");
    for pair in toggles.windows(2) {
        assert_eq!(pair[1].as_ps() - pair[0].as_ps(), Time::from_ms(100).as_ps());
    }
    assert!(sim.findings().is_empty(), "{:?}", sim.findings());
}

/// UM2324 rev 5 section 6.11: B1 is on PC13, and B2 on NRST, which is "active
/// LOW" by section 6.8. The schematic has the other ends of both on ground.
#[test]
fn the_nucleos_buttons_pull_their_pins_low() {
    let (mut sim, board) = hello();
    let [b1, nrst, led] = ["B1", "NRST", "LD4"].map(|pin| board.net(pin).unwrap());
    let [vcc, gnd] = ["3V3", "GND"].map(|pin| board.net(pin).unwrap());
    let rails = Rails { vcc, gnd };
    let mut finger = sim.component_build("finger", None).on(rails);
    let [on_b1, on_nrst] = [b1, nrst].map(|net| finger.driver_add(net, Electrical::PLACEHOLDER));
    run(&mut sim, 150);
    assert_eq!([b1, nrst].map(|net| sim.nets().level(net)), [Level::High; 2]);

    sim.drive(on_b1, Drive::Low);
    assert_eq!(sim.nets().level(b1), Level::Low);
    sim.drive(on_b1, Drive::HighZ);
    assert_eq!(sim.nets().level(b1), Level::High);

    sim.drive(on_nrst, Drive::Low);
    let pressed = sim.now() + Time::from_ms(1);
    run(&mut sim, 500);
    assert_eq!(changes(&sim, led, pressed), []);
    // Nothing drives it, and R35 pulls it down.
    assert_eq!(sim.nets().level(led), Level::Low);

    sim.drive(on_nrst, Drive::HighZ);
    let released = sim.now();
    run(&mut sim, 350);
    assert!(changes(&sim, led, released).len() >= 3, "it runs again");
}

/// A program that starts the LSE and puts it on PA2, as the clock output LSCO.
/// The vector table has the stack in the SRAM and the reset vector at the
/// program. Encoded by the ARMv6-M Architecture Reference Manual, DDI0419E
/// section A6.7.
///
/// RM0444 rev 6: RCC is at 0x40021000 and PWR at 0x40007000 (section 2.2).
/// RCC_APBENR1 is at 0x3C, with PWREN as bit 28, and RCC_BDCR at 0x5C, with
/// LSEON, LSCOEN and LSCOSEL as bits 0, 24 and 25 (section 5.4). DBP, which
/// opens RCC_BDCR to writes, is bit 8 of PWR_CR1 (section 4.4.1).
fn lse_to_pa2() -> Vec<u8> {
    let code: [u16; 20] = [
        0x4806, // ldr r0, =0x40021000: RCC
        0x2101, // movs r1, #1
        0x0709, // lsls r1, r1, #28: PWREN
        0x63C1, // str r1, [r0, #0x3C]: RCC_APBENR1
        0x4A05, // ldr r2, =0x40007000: PWR
        0x2101, // movs r1, #1
        0x0209, // lsls r1, r1, #8: DBP
        0x6813, // ldr r3, [r2]: PWR_CR1
        0x430B, // orrs r3, r1
        0x6013, // str r3, [r2]
        0x4903, // ldr r1, =0x03000001: LSEON, LSCOEN and LSCOSEL
        0x65C1, // str r1, [r0, #0x5C]: RCC_BDCR
        0xE7FE, // b .
        0x0000, // padding to the literal pool
        0x1000, 0x4002, 0x7000, 0x4000, 0x0001, 0x0300,
    ];
    let vectors = [0x2000_1000_u32, 0x0800_0009].into_iter().flat_map(u32::to_le_bytes);
    vectors.chain(code.into_iter().flat_map(u16::to_le_bytes)).collect()
}

/// UM2324 rev 5 section 6.7.1: X2, of 32.768 kHz, is the LSE's crystal.
/// DS12232 rev 5 table 12 has LSCO on PA2.
#[test]
fn the_nucleos_lse_runs_from_x2() {
    let (mut sim, board) = build(|sim| {
        let loader = load(boards::NUCLEO_G071RB).unwrap().memory("U7", "flash", lse_to_pa2());
        loader.build(sim).unwrap_or_else(|error| panic!("{error}"))
    });
    let pa2 = board.net("PA2").unwrap();
    run(&mut sim, 5000);
    let start = sim.now();
    run(&mut sim, 1000);
    assert_eq!(changes(&sim, pa2, start).len(), 2 * 32_768);
}
