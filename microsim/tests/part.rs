//! Parts built by name, with every family enabled.

#![cfg(feature = "full")]

use microsim::chip::BuildError;
use microsim::loader::{LoadError, Segment};
use microsim::sim::net::{Crystal, Drive, Electrical, Element, Level, NetId, Rails};
use microsim::sim::{Sim, Stop, Time};
use microsim::units::Frequency;
use microsim::{PartBuilder, PartError, part};

/// A simulation with a supply of 3.3 V and a net for a part's pin.
fn board() -> (Sim, Rails, NetId) {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 3.3);
    let led = sim.add_net("LED");
    (sim, rails, led)
}

/// A firmware of a family's tests.
fn firmware(path: &str) -> Vec<u8> {
    let path = format!("{}/../{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

/// The error of a step that must fail.
fn refused(built: Result<PartBuilder, PartError>) -> PartError {
    built.err().expect("the step is refused")
}

/// The levels that `net` took after the start, in order.
fn levels(sim: &Sim, net: NetId) -> Vec<Level> {
    let history = sim.nets().history(net).iter();
    history.filter(|&&(time, _)| time > Time::ZERO).map(|&(_, level)| level).collect()
}

/// `blink.c` makes PB5 an output, low, and toggles it every 15990784
/// cycles: just under 2 s on the internal 8 MHz oscillator, undivided.
#[test]
fn an_avr_built_by_name_runs_its_firmware_on_the_boards_net() {
    let (mut sim, rails, led) = board();
    let u1 = part("atmega328p-pu")
        .and_then(|part| part.pad("PB5", led))
        .and_then(|part| part.fuse("CKDIV8", 1))
        .and_then(|part| part.firmware(&firmware("avr/tests/firmware/blink-sleep.elf")))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "ATmega328P");
    assert_eq!(u1.pin("PB5"), Ok(led));
    let component = sim.component(u1.component());
    assert_eq!((&component.reference[..], component.value.as_deref()), ("U1", Some("ATmega328P")));

    assert_eq!(sim.run_until(Time::from_ms(2100)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low, Level::High]);
    assert!(sim.cpu(u1.cpu().expect("a chip runs code")).cycles() > 16_000_000);
}

/// `blink.elf` makes PA5 an output, low, and toggles it every 100 ms. The
/// board has it by the number of its pin, as a netlist does.
#[test]
fn an_stm32_wired_by_pin_number_runs_its_firmware() {
    let (mut sim, rails, led) = board();
    let builder = part("STM32C031C6T").unwrap_or_else(|error| panic!("{error}"));
    let pa5 = builder.pins().find(|(_, pads)| pads.contains(&"PA5".to_owned()));
    let (pin, _) = pa5.expect("the LQFP48 has PA5");
    let u1 = builder
        .pin(pin, led)
        .and_then(|part| part.firmware(&firmware("stm32/tests/firmware/blink.elf")))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.pin("PA5"), Ok(led));

    assert_eq!(sim.run_until(Time::from_ms(250)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low, Level::High, Level::Low]);
}

/// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1.
#[test]
fn a_builder_tells_its_parts_name_package_and_pins() {
    let builder = part("stm32c031f4p").unwrap();
    assert_eq!((builder.name(), builder.package()), ("STM32C031F4P", "TSSOP20"));
    assert_eq!(builder.pins().next(), Some(("1", &["PB7".to_owned()][..])));
}

#[test]
fn a_part_the_registry_lacks_is_refused() {
    let error = refused(part("ATmega328P"));
    let PartError::NoSuchPart(error) = error else { panic!("{error}") };
    assert_eq!(error.close.len(), 7);
}

/// Flash for an MSP430G2553, from C000h, that stops the watchdog, makes
/// P1.0 an output, low, and toggles it, every 6 cycles, for ever.
/// SLAS735J tables 14 and 15: WDTCTL is at 0120h, P1OUT at 021h and P1DIR
/// at 022h. Its section "Interrupt Vector Addresses": the reset vector is at
/// FFFEh.
fn toggler() -> Vec<u8> {
    msp430_flash(&[
        0x40B2, 0x5A80, 0x0120, // mov.w #WDTPW|WDTHOLD, &WDTCTL
        0x43C2, 0x0021, // mov.b #0, &P1OUT
        0xD3D2, 0x0022, // bis.b #1, &P1DIR
        0xE3D2, 0x0021, // xor.b #1, &P1OUT
        0x3FFD, // jmp to the xor.b
    ])
}

/// The flash of an MSP430G2553 that runs `code` from its start, 0C000h.
fn msp430_flash(code: &[u16]) -> Vec<u8> {
    let mut flash = vec![0xFF; 0x4000];
    for (word, bytes) in code.iter().zip(flash.chunks_mut(2)) {
        bytes.copy_from_slice(&word.to_le_bytes());
    }
    flash[0x3FFE..].copy_from_slice(&0xC000_u16.to_le_bytes());
    flash
}

#[test]
fn an_msp430_built_by_name_runs_from_the_flash_it_was_programmed_with() {
    let (mut sim, rails, led) = board();
    let u1 = part("msp430g2553in20")
        .and_then(|part| part.pad("P1.0", led))
        .and_then(|part| part.memory("flash", &toggler()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "MSP430G2553");
    assert_eq!(u1.pin("P1.0"), Ok(led));

    assert_eq!(sim.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    let levels = levels(&sim, led);
    assert_eq!(levels[..4], [Level::Low, Level::High, Level::Low, Level::High]);
}

/// SLAS735J table 2: XIN and XOUT are on P2.6 and P2.7. The firmware clears
/// OFIFG until it stays clear, as SLAU144K section 5.2.7.1 has it, and then
/// raises P1.0: once the crystal has started, or never without one.
#[test]
fn an_msp430_built_by_name_runs_from_the_crystal_on_its_pins() {
    let flash = msp430_flash(&[
        0x40B2, 0x5A80, 0x0120, // mov.w #WDTPW|WDTHOLD, &WDTCTL
        0x43C2, 0x0021, // mov.b #0, &P1OUT
        0xD3D2, 0x0022, // bis.b #1, &P1DIR
        0xC3E2, 0x0002, // bic.b #OFIFG, &IFG1
        0xB3E2, 0x0002, // bit.b #OFIFG, &IFG1
        0x23FB, // jnz to the bic.b
        0xD3D2, 0x0021, // bis.b #1, &P1OUT
        0x3FFF, // jmp to itself
    ]);
    let run = |crystal: Option<Crystal>| {
        let (mut sim, rails, led) = board();
        let u1 = part("MSP430G2553IN20").unwrap().pad("P1.0", led).unwrap();
        let u1 = u1.memory("flash", &flash).unwrap().rails(rails).build("U1", &mut sim).unwrap();
        if let Some(crystal) = crystal {
            let ends = ["P2.6", "P2.7"].map(|pin| u1.pin(pin).unwrap());
            sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
        }
        sim.run_until(Time::from_ms(20)).map(|_| levels(&sim, led))
    };
    let crystal = Crystal::new(Frequency::from_hz(32_768));
    let started = Crystal { start_up: Some(Time::from_ms(5)), ..crystal };
    assert_eq!(run(Some(started)).unwrap().last(), Some(&Level::High));
    assert_eq!(run(None).unwrap().last(), Some(&Level::Low));
    let fault = run(Some(crystal)).unwrap_err().to_string();
    let what = "BCS: Y1 on the board, a crystal for LFXT1 that does not give its start-up time";
    assert!(fault.contains(what), "{fault}");
}

/// SLAS735J table 2: XIN and XOUT are on P2.6 and P2.7. Its memory map has
/// flash and information memory to program.
#[test]
fn an_msp430_takes_msp430_firmware_and_its_memories_but_no_fuses_or_crystals() {
    let n20 = || part("MSP430G2553IN20").unwrap();
    assert!(n20().memory("info", &[0xFF; 0x100]).is_ok());
    let error = refused(n20().memory("ram", &[0]));
    let PartError::Memory { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "ram is not a memory to program: those are flash, info");

    let error = refused(n20().fuse("BSLSKEY", 0));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "the MSP430G2553 has no fuse BSLSKEY");

    let error = refused(n20().crystal("P2.6", "P2.7", 32_768));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    let what = "a crystal by its frequency alone, which does not give its start-up time";
    assert!(why.starts_with(what), "{why}");

    let elf = firmware("avr/tests/firmware/blink.elf");
    let error = refused(n20().firmware(&elf));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Elf(_), .. }), "{error}");
}

/// An RP2040's boot ROM of 16 kB: a vector table with the stack at the top
/// of the SRAM and the reset vector at 0x100, and there a program that
/// takes the user bank out of reset, gives GPIO25 to the SIO and drives it
/// high. Assembled with arm-none-eabi-as for the Cortex-M0+.
///
/// RP2040 datasheet build 4c5ccacb2c2f: RESETS is at 0x4000C000 (section
/// 2.2.2), with an alias at 0x3000 that clears bits (section 2.1.2), and
/// IO_BANK0 and PADS_BANK0 are its bits 5 and 8 (table 203). GPIO25_CTRL is
/// at 0x400140CC (table 284), and function 5 is the SIO (table 280). The
/// SIO's GPIO_OUT_SET and GPIO_OE_SET are at 0xD0000014 and 0xD0000024
/// (table 17).
fn rp2040_rom() -> Vec<u8> {
    let code: [u16; 22] = [
        0x4805, // ldr r0, =0x4000F000: RESETS, clearing
        0x4906, // ldr r1, =0x120: IO_BANK0 and PADS_BANK0
        0x6001, // str r1, [r0]
        0x4806, // ldr r0, =0x400140CC: GPIO25_CTRL
        0x2105, // movs r1, #5: the SIO
        0x6001, // str r1, [r0]
        0x4805, // ldr r0, =0xD0000000: the SIO
        0x4906, // ldr r1, =0x02000000: GPIO25
        0x6241, // str r1, [r0, #0x24]: GPIO_OE_SET
        0x6141, // str r1, [r0, #0x14]: GPIO_OUT_SET
        0xE7FE, // b to itself
        0x0000, // padding to the literal pool
        0xF000, 0x4000, 0x0120, 0x0000, 0x40CC, 0x4001, 0x0000, 0xD000, 0x0000, 0x0200,
    ];
    let mut rom = vec![0; 0x4000];
    rom[..4].copy_from_slice(&0x2004_2000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x0000_0101_u32.to_le_bytes());
    for (word, bytes) in code.iter().zip(rom[0x100..].chunks_mut(2)) {
        bytes.copy_from_slice(&word.to_le_bytes());
    }
    rom
}

#[test]
fn an_rp2040_built_by_name_runs_its_boot_rom() {
    let (mut sim, rails, led) = board();
    let u1 = part("rp2040")
        .and_then(|part| part.pad("GPIO25", led))
        .and_then(|part| part.memory("rom", &rp2040_rom()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "RP2040");
    assert_eq!(u1.pin("GPIO25"), Ok(led));

    // The program ends in a branch to itself, where nothing can happen any
    // more.
    assert_eq!(sim.run_until(Time::from_us(100)), Ok(Stop::Halted));
    assert_eq!(levels(&sim, led), [Level::High]);
}

/// A board as in the RP2040 datasheet's figure 17: 3.3 V on every supply but
/// DVDD, pins 23 and 50, which has 1.1 V of its own (section 2.9.7.2, with the
/// pins from table 642).
#[test]
fn an_rp2040_runs_with_its_core_supply_on_a_net_of_its_own() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("3V3", "GND", 3.3);
    let core = sim.add_net("1V1");
    let u1 = part("RP2040")
        .and_then(|part| part.pin("23", core))
        .and_then(|part| part.pin("50", core))
        .and_then(|part| part.memory("rom", &rp2040_rom()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap();
    sim.add_source(core, rails.gnd, 1.1);
    sim.run_until(Time::from_ms(1)).unwrap();
    let gpio25 = u1.pin("GPIO25").unwrap();
    assert_eq!(sim.voltage(gpio25, rails.gnd), Some(3.3), "GPIO25 is high at IOVDD's level");
}

/// A board as in the RP2040 datasheet's figure 16, like a Raspberry Pi Pico:
/// one supply of 3.3 V, and the regulator's output VREG_VOUT, pin 45, on DVDD,
/// pins 23 and 50 (section 2.9.7.1, with the pins from table 642).
#[test]
fn an_rp2040_on_a_single_supply_makes_its_core_supply() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("3V3", "GND", 3.3);
    let core = sim.add_net("1V1");
    let mut u1 = part("RP2040").unwrap().memory("rom", &rp2040_rom()).unwrap();
    for pin in ["23", "45", "50"] {
        u1 = u1.pin(pin, core).unwrap();
    }
    u1.rails(rails).build("U1", &mut sim).unwrap();
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    let volts = sim.voltage(core, rails.gnd).unwrap();
    assert!((volts - 1.1).abs() < 1e-9, "{volts} V");
}

/// IOVDD is the supply of the pads, so its pins are all on one net. Pin 1 and
/// pin 10 are two of them (table 642).
#[test]
fn an_rp2040_with_its_io_supply_on_two_nets_is_not_built() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("3V3", "GND", 3.3);
    let other = sim.add_net("1V8");
    let error = part("RP2040")
        .and_then(|part| part.pin("10", other))
        .and_then(|part| part.memory("rom", &rp2040_rom()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .err()
        .unwrap();
    let pins = "its pins 1, IOVDD, and 10, IOVDD, are on different nets, which is not modelled";
    assert!(error.to_string().ends_with(pins), "{error}");
}

/// The RP2040 runs its boot ROM first, which loads the firmware from the
/// flash on the board (RP2040 datasheet section 2.8). Section 2.16.1: the
/// crystal oscillator, on XIN and XOUT (table 638), takes "1 MHz to 15 MHz
/// crystals".
#[test]
fn an_rp2040_takes_its_boot_rom_and_a_crystal_but_no_firmware_fuses_or_parameters() {
    let rp2040 = || part("RP2040").unwrap();
    assert!(rp2040().crystal("XOUT", "XIN", 12_000_000).is_ok());
    let error = refused(rp2040().crystal("XIN", "XOUT", 16_000_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "a crystal of 16000000 Hz: the crystal oscillator takes 1 to 15 MHz");
    let error = refused(rp2040().crystal("GPIO0", "GPIO1", 12_000_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "a crystal between GPIO0 and GPIO1, where no oscillator is");

    let error = refused(rp2040().memory("sram", &[0]));
    let PartError::Memory { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "sram is not a memory to program: that is rom, the boot ROM");
    let error = refused(rp2040().fuse("BOOTSEL", 0));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "the RP2040 has no fuse BOOTSEL");
    let error = refused(rp2040().param("tPOR", microsim::param::Param::Typical));
    let PartError::Param { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "the RP2040 has no parameter tPOR");
    let error = refused(rp2040().firmware(&firmware("stm32/tests/firmware/blink.elf")));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Refused(_), .. }), "{error}");
}

/// RP2040 datasheet section 1.4.2: XIN and XOUT "Connect a crystal to RP2040's
/// crystal oscillator". The builder places it with the part.
#[test]
fn an_rp2040_built_by_name_has_its_crystal_between_xin_and_xout() {
    let (mut sim, rails, _) = board();
    let u1 = part("RP2040").unwrap().memory("rom", &rp2040_rom()).unwrap().rails(rails);
    let u1 = u1.crystal("XOUT", "XIN", 12_000_000).unwrap().build("U1", &mut sim).unwrap();
    let ends = ["XIN", "XOUT"].map(|pin| u1.pin(pin).unwrap());
    let placed = ends.map(|net| sim.nets().elements_on(net).collect::<Vec<_>>());
    assert_eq!(placed[0].len(), 1);
    assert_eq!(placed[0], placed[1]);
    let crystal = Crystal::new(Frequency::from_mhz(12));
    assert_eq!(sim.nets().element(placed[0][0]), Element::Crystal { ends, crystal });
    let component = sim.nets().component_of_element(placed[0][0]);
    assert_eq!(sim.component(component).reference, "U1's crystal");
}

/// The RP2040's memories are its boot ROM and its SRAM. The firmware is in
/// the flash on the board, read through the XIP window at 0x10000000
/// (RP2040 datasheet section 2.6.3).
#[test]
fn an_rp2040_is_built_only_with_its_boot_rom_and_nothing_else() {
    let (mut sim, rails, _) = board();
    let error = part("RP2040").unwrap().rails(rails).build("U1", &mut sim).unwrap_err();
    assert_eq!(
        error.to_string(),
        "cannot build the RP2040: its boot ROM's image is not given: it is the memory rom"
    );
    let flash = Segment { addr: 0x1000_0000, data: vec![0] };
    let builder = part("RP2040").unwrap().memory("rom", &rp2040_rom()).unwrap();
    let error = builder.segments(&[flash]).rails(rails).build("U1", &mut sim).unwrap_err();
    assert_eq!(
        error.to_string(),
        "cannot build the RP2040: it has no memory for firmware at 0x10000000: its firmware is in \
         the flash on the board"
    );
}

/// DS13867 rev 4 table 12: the TSSOP20 has no PB10, and no pin 21.
#[test]
fn a_pad_or_a_pin_the_package_lacks_is_refused() {
    let (_, _, net) = board();
    let error = refused(part("STM32C031F4P").unwrap().pad("PB10", net));
    let PartError::NoSuchPad { pad, pads, .. } = &error else { panic!("{error}") };
    assert_eq!((&pad[..], &pads[0][..]), ("PB10", "PB7"));
    assert!(error.to_string().starts_with("the STM32C031F4P has no pad PB10. Its pads are PB7, "));

    let error = refused(part("STM32C031F4P").unwrap().pin("21", net));
    assert_eq!(error.to_string(), "the STM32C031F4P's package, TSSOP20, has no pin 21");
}

#[test]
fn a_pad_goes_on_one_net_only() {
    let (mut sim, _, net) = board();
    let other = sim.add_net("OTHER");
    let builder = part("ATmega328P-PU").unwrap().pad("PB5", net).unwrap();
    // PB5 is on pin 19 of the 28P3: DS40002061B figure 1-1.
    let builder = builder.pin("19", net).expect("the pin's pad is on the net already");
    let error = refused(builder.pad("PB5", other));
    assert_eq!(error.to_string(), "the ATmega328P-PU's pad PB5 is on another net already");
}

/// DS40002061B table 28-9: SUT has two bits. The low fuse has no CKSEL4.
#[test]
fn a_fuse_the_part_lacks_or_a_value_too_wide_is_refused() {
    let error = refused(part("ATmega328P-PU").unwrap().fuse("CKSEL4", 0));
    assert_eq!(
        error.to_string(),
        "cannot set a fuse of the ATmega328P-PU: the ATmega328P has no fuse CKSEL4"
    );
    let error = refused(part("ATmega328P-PU").unwrap().fuse("SUT", 0b100));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "fuse SUT has 2 bits, too few for 0b100");
    let error = refused(part("ATmega328P-PU").unwrap().fuse("SUT", 0x100));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "fuse SUT is in a byte, too small for 0x100");
}

/// RM0490 rev 6 section 4.7.6: NRST_MODE has two bits.
#[test]
fn an_stm32s_options_are_its_fuses() {
    assert!(part("STM32C031C6T").unwrap().fuse("NRST_MODE", 0b11).is_ok());
    let error = refused(part("STM32C031C6T").unwrap().fuse("NRST_MODE", 0b100));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "option NRST_MODE has 2 bits, too few for 0b100");
}

#[test]
fn firmware_for_another_architecture_is_refused() {
    let arm = firmware("stm32/tests/firmware/blink.elf");
    let error = refused(part("ATmega328P-PU").unwrap().firmware(&arm));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Elf(_), .. }), "{error}");
}

/// DS40002061B figure 1-1: pin 7 of the 28 SPDIP is VCC. Nothing powers a
/// part unless the board does.
#[test]
fn a_part_without_power_is_not_built() {
    let (mut sim, _, _) = board();
    let error = part("ATmega328P-PU").unwrap().build("U1", &mut sim).err();
    let why = "its pin 7, VCC, is not connected".to_owned();
    assert_eq!(error, Some(PartError::Build(BuildError::Power { reference: "U1".into(), why })));
}

/// SLAS735J table 2: the RHB32 has grounds on pins 27 and 28, AVCC on 29
/// and DVCC on 30, and pins 8 and 32 are not connected. The board has each
/// by the number of its pin, as a netlist does.
#[test]
fn a_part_is_powered_through_its_supply_pins() {
    let (mut sim, rails, net) = board();
    let rhb32 = || part("MSP430G2553IRHB32").unwrap();
    let wired = || {
        let grounded = rhb32().pin("27", rails.gnd).and_then(|part| part.pin("28", rails.gnd));
        let wired = grounded.and_then(|part| part.pin("29", rails.vcc)?.pin("8", net));
        wired.unwrap_or_else(|error| panic!("{error}"))
    };

    let error = wired().build("U1", &mut sim).expect_err("DVCC is on no net");
    assert_eq!(error.to_string(), "cannot build U1: its pin 30, DVCC, is not connected");
    let u1 = wired().pin("30", rails.vcc).and_then(|part| part.build("U1", &mut sim));
    let u1 = u1.unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(sim.rails(u1.component()), Some(rails));

    // The rails power the pins that are left.
    assert!(rhb32().pin("30", rails.vcc).unwrap().rails(rails).build("U2", &mut sim).is_ok());
    let error = refused(wired().pin("29", net));
    assert_eq!(error.to_string(), "the MSP430G2553IRHB32's pin 29 is on another net already");
    assert!(matches!(refused(rhb32().pin("33", net)), PartError::NoSuchPin { .. }));
}

/// DS12232 rev 5 figure 10: the UFBGA64 has VDD/VDDA on ball D1, VBAT on
/// D3, VSS/VSSA on E1 and PA5 on G4, and no row J. The board has each by its
/// ball, as a netlist does.
#[test]
fn a_ball_grid_part_is_wired_by_ball() {
    let (mut sim, rails, led) = board();
    let ufbga64 = || part("STM32G071RBI").unwrap();
    let u1 = ufbga64()
        .pin("D1", rails.vcc)
        .and_then(|part| part.pin("D3", rails.vcc))
        .and_then(|part| part.pin("E1", rails.gnd))
        .and_then(|part| part.pin("G4", led))
        .and_then(|part| part.build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.pin("PA5"), Ok(led));
    let error = refused(ufbga64().pin("J1", led));
    assert_eq!(error.to_string(), "the STM32G071RBI's package, UFBGA64, has no pin J1");
}

/// The ATmega328P has 32 KiB of flash: nothing is at 1 MiB.
#[test]
fn firmware_the_memory_does_not_take_fails_the_build() {
    let (mut sim, rails, _) = board();
    let segment = Segment { addr: 0x10_0000, data: vec![0] };
    let builder = part("ATmega328P-PU").unwrap().segments(&[segment]).rails(rails);
    let error = builder.build("U1", &mut sim).expect_err("the firmware does not fit");
    assert!(matches!(error, PartError::Build(BuildError::Load(_))), "{error}");
}

/// An Arduino Uno's clock: a 16 MHz crystal, and a low fuse of 0xFF, which
/// selects the low power crystal oscillator for 8 to 16 MHz, undivided
/// (DS40002061B tables 9-3 and 28-9). `blink.c` then toggles PB5 every
/// 15990784 cycles, 0.999424 s.
#[test]
fn an_avr_runs_from_the_crystal_its_fuses_select() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let led = sim.add_net("LED");
    part("ATmega328P-PU")
        .and_then(|part| part.pad("PB5", led))
        .and_then(|part| part.crystal("PB6", "PB7", 16_000_000))
        .and_then(|part| part.fuse("CKSEL", 0b1111))
        .and_then(|part| part.fuse("SUT", 0b11))
        .and_then(|part| part.fuse("CKDIV8", 1))
        .and_then(|part| part.firmware(&firmware("avr/tests/firmware/blink-sleep.elf")))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(sim.run_until(Time::from_ms(900)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low]);
    assert_eq!(sim.run_until(Time::from_ms(1100)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low, Level::High]);
}

/// The same firmware from a crystal that is a part of the board, placed after
/// the chip. Without one, the chip that needs it stops the run.
#[test]
fn an_avr_runs_from_the_crystal_on_its_pins() {
    let run = |crystal: bool| {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 5.0);
        let led = sim.add_net("LED");
        let u1 = part("ATmega328P-PU").unwrap().pad("PB5", led).unwrap();
        let u1 = u1.fuse("CKSEL", 0b1111).unwrap().fuse("CKDIV8", 1).unwrap();
        let u1 = u1.firmware(&firmware("avr/tests/firmware/blink-sleep.elf")).unwrap();
        let u1 = u1.rails(rails).build("U1", &mut sim).unwrap();
        if crystal {
            let ends = ["PB6", "PB7"].map(|pin| u1.pin(pin).unwrap());
            let crystal = Crystal::new(Frequency::from_mhz(16));
            sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
        }
        sim.run_until(Time::from_ms(1100)).map(|_| levels(&sim, led))
    };
    assert_eq!(run(true).unwrap(), [Level::Low, Level::High]);
    let fault = run(false).unwrap_err().to_string();
    let what = "running from the low power crystal oscillator (CKSEL) without a crystal";
    assert!(fault.contains(what), "{fault}");
}

/// DS40002061B figure 1-1: XTAL1 and XTAL2 are on PB6 and PB7.
#[test]
fn a_crystal_goes_only_where_an_oscillator_is() {
    let error = refused(part("ATmega328P-PU").unwrap().crystal("PB0", "PB1", 16_000_000));
    assert_eq!(
        error.to_string(),
        "the ATmega328P-PU cannot have a crystal between PB0 and PB1: \
         XTAL1 and XTAL2 are on PB6 and PB7"
    );
    let error = refused(part("ATmega328P-PU").unwrap().crystal("PB6", "PB9", 16_000_000));
    assert!(matches!(error, PartError::NoSuchPad { .. }), "{error}");
    assert!(part("ATmega328P-PU").unwrap().crystal("PB7", "PB6", 16_000_000).is_ok());
}

#[test]
fn a_crystal_takes_its_pads_from_the_board() {
    let (_, _, net) = board();
    let builder = part("ATmega328P-PU").unwrap().crystal("PB6", "PB7", 16_000_000).unwrap();
    let error = refused(builder.pad("PB6", net));
    assert_eq!(
        error.to_string(),
        "the ATmega328P-PU cannot have a board net on PB6, which a crystal takes"
    );
    let builder = part("ATmega328P-PU").unwrap().pad("PB7", net).unwrap();
    let error = refused(builder.crystal("PB6", "PB7", 16_000_000));
    assert_eq!(
        error.to_string(),
        "the ATmega328P-PU cannot have a crystal on PB7, which is on a board net"
    );
}

/// DS12232 rev 5 table 12: the STM32G071's HSE is on PF0 and PF1, its LSE
/// on PC14 and PC15. Table 39: fOSC_IN is 4 to 48 MHz. The LSE crystal is
/// a 32.768 kHz one.
#[test]
fn an_stm32s_crystal_is_one_its_oscillator_takes() {
    let lqfp64 = || part("STM32G071RBT").unwrap();
    assert!(lqfp64().crystal("PF0", "PF1", 8_000_000).is_ok());
    let error = refused(lqfp64().crystal("PF0", "PF1", 1_000_000));
    assert_eq!(
        error.to_string(),
        "the STM32G071RBT cannot have an HSE crystal of 1000000 Hz, outside 4 to 48 MHz"
    );
    assert!(lqfp64().crystal("PC14", "PC15", 32_768).is_ok());
    let error = refused(lqfp64().crystal("PC14", "PC15", 32_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "an LSE crystal of 32000 Hz, not 32768 Hz");
    let error = refused(lqfp64().crystal("PA0", "PA1", 8_000_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "a crystal between PA0 and PA1, where no oscillator is");
}

/// DS13867 rev 4 table 12: the STM32C031's HSE and LSE share OSCX_IN and
/// OSCX_OUT, on PC14 and PC15. A crystal of 32.768 kHz there is the LSE's,
/// and any other the HSE's, which table 39 gives 4 to 48 MHz.
#[test]
fn a_crystal_on_pins_two_oscillators_share_is_told_by_its_frequency() {
    let lqfp48 = || part("STM32C031C6T").unwrap();
    assert!(lqfp48().crystal("PC14", "PC15", 32_768).is_ok());
    assert!(lqfp48().crystal("PC14", "PC15", 8_000_000).is_ok());
    let error = refused(lqfp48().crystal("PC14", "PC15", 1_000_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "an HSE crystal of 1000000 Hz, outside 4 to 48 MHz");
}

/// The firmware as a programmer writes it into flash, not as an ELF file.
#[test]
fn a_memory_is_programmed_by_its_name() {
    let elf = firmware("avr/tests/firmware/blink-sleep.elf");
    let segments = microsim::loader::parse_elf(&elf, microsim::loader::EM_AVR).unwrap();
    let mut flash = Vec::new();
    for segment in &segments {
        let end = segment.addr as usize + segment.data.len();
        flash.resize(flash.len().max(end), 0xFF);
        flash[segment.addr as usize..end].copy_from_slice(&segment.data);
    }
    let (mut sim, rails, led) = board();
    part("ATmega328P-PU")
        .and_then(|part| part.pad("PB5", led))
        .and_then(|part| part.memory("flash", &flash))
        .and_then(|part| part.memory("eeprom", &[0x42]))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(sim.run_until(Time::from_ms(100)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low]);
}

/// DS40002061B table 2-1: the ATmega328P has 1 Kbyte of EEPROM.
#[test]
fn a_memory_the_part_lacks_or_data_too_long_is_refused() {
    let error = refused(part("ATmega328P-PU").unwrap().memory("sram", &[0]));
    assert_eq!(
        error.to_string(),
        "cannot program the ATmega328P-PU: \
         sram is not a memory to program: those are flash and eeprom"
    );
    let error = refused(part("STM32C031C6T").unwrap().memory("eeprom", &[0]));
    assert!(matches!(error, PartError::Memory { .. }), "{error}");

    let (mut sim, rails, _) = board();
    let builder = part("ATmega328P-PU").unwrap().memory("eeprom", &[0; 1025]).unwrap();
    let error = builder.rails(rails).build("U1", &mut sim).expect_err("the data does not fit");
    assert!(matches!(error, PartError::Build(BuildError::Load(_))), "{error}");
}

/// `blink.c` lights an LED by pulling PB5 low, and toggles it every 100 ms
/// or so. PB5 is true open drain, DS6120 rev 15 table 6, so the LED's
/// resistor pulls it up when the chip lets go. The firmware is Intel HEX.
#[test]
fn an_stm8_built_by_name_runs_its_firmware() {
    let (mut sim, rails, led) = board();
    let resistor =
        sim.build_component("R1", None).on(rails).add_driver(led, Electrical::PLACEHOLDER);
    sim.drive(resistor, Drive::PullUp);
    let hex = String::from_utf8(firmware("stm8/tests/firmware/blink.ihx")).unwrap();
    let segments = microsim::loader::parse_ihex(&hex).unwrap();
    let u1 = part("stm8s103f3p")
        .and_then(|part| part.pad("PB5", led))
        .and_then(|part| part.segments(&segments).rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "STM8S103F3P");

    assert_eq!(sim.run_until(Time::from_ms(150)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low, Level::High]);
}

/// RM0016 rev 14 section 9.2.2: the firmware sets SWEN and selects the HSE,
/// and then raises PD4 once SWBSY clears. DS6120 rev 15 table 33: the crystal
/// is of 1 to 16 MHz.
#[test]
fn an_stm8_built_by_name_runs_from_the_crystal_on_its_pins() {
    // mov PD_DDR, #0x10; mov PD_CR1, #0x10; mov CLK_SWCR, #0x02;
    // mov CLK_SWR, #0xB4; wait: btjt CLK_SWCR, #0, wait; bset PD_ODR, #4;
    // jra .
    let data = vec![
        0x35, 0x10, 0x50, 0x11, 0x35, 0x10, 0x50, 0x12, 0x35, 0x02, 0x50, 0xC5, 0x35, 0xB4, 0x50,
        0xC4, 0x72, 0x00, 0x50, 0xC5, 0xFB, 0x72, 0x18, 0x50, 0x0F, 0x20, 0xFE,
    ];
    let run = |hz| {
        let (mut sim, rails, led) = board();
        let u1 = part("STM8S103F3P").unwrap().pad("PD4", led).unwrap().rails(rails);
        let u1 = u1.crystal("PA1", "PA2", hz).unwrap();
        let segments = [Segment { addr: 0x8000, data: data.clone() }];
        u1.segments(&segments).build("U1", &mut sim).unwrap();
        sim.run_until(Time::from_ms(10)).map(|_| levels(&sim, led))
    };
    assert_eq!(run(8_000_000).unwrap().last(), Some(&Level::High));
    let fault = run(20_000_000).unwrap_err().to_string();
    let crystal = "CLK: U1's crystal on the board, a crystal outside the 1 to 16 MHz";
    assert!(fault.contains(crystal), "{fault}");
    let error = refused(part("STM8S103F3P").unwrap().crystal("PA1", "PA2", 0));
    assert!(matches!(error, PartError::Crystal { .. }), "{error}");
}

/// DS6120 rev 15 table 6: OSCIN and OSCOUT are on PA1 and PA2. Its memory
/// map has the data EEPROM, the option bytes and flash to program.
#[test]
fn an_stm8_takes_a_crystal_and_its_memories_but_no_fuses_or_elf_files() {
    let tssop20 = || part("STM8S103F3P").unwrap();
    assert!(tssop20().crystal("PA1", "PA2", 16_000_000).is_ok());
    let error = refused(tssop20().crystal("PA2", "PA3", 16_000_000));
    let PartError::Crystal { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "a crystal between PA2 and PA3: OSCIN and OSCOUT are on PA1 and PA2");

    assert!(tssop20().memory("option", &[0x00]).is_ok());
    let error = refused(tssop20().memory("ram", &[0]));
    let PartError::Memory { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "ram is not a memory to program: those are eeprom, flash, option");

    let error = refused(tssop20().fuse("ROP", 0xAA));
    let PartError::Fuse { why, .. } = error else { panic!("{error}") };
    assert_eq!(why, "ROP is not set by name: an STM8's option bytes are its memory option");

    let elf = firmware("avr/tests/firmware/blink.elf");
    let error = refused(tssop20().firmware(&elf));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Refused(_), .. }), "{error}");
}

/// The STM32C031C6T with `blink.elf`, PA5 on `led`, and `setup` applied.
fn blinker(
    sim: &mut Sim,
    rails: Rails,
    led: NetId,
    reference: &str,
    setup: impl FnOnce(PartBuilder) -> Result<PartBuilder, PartError>,
) {
    part("STM32C031C6T")
        .and_then(|part| part.pad("PA5", led))
        .and_then(|part| part.firmware(&firmware("stm32/tests/firmware/blink.elf")))
        .and_then(setup)
        .and_then(|part| part.rails(rails).build(reference, sim))
        .unwrap_or_else(|error| panic!("{error}"));
}

/// What a test does to a part before it is built.
type Setup = fn(PartBuilder) -> Result<PartBuilder, PartError>;

/// When `net` first went low.
fn first_low(sim: &Sim, net: NetId) -> Time {
    let mut history = sim.nets().history(net).iter();
    history.find(|&&(_, level)| level == Level::Low).map(|&(time, _)| time).expect("low")
}

/// The firmware makes PA5 an output, low, within microseconds of the chip
/// being let go after tRSTTEMPO and the four cycles that load the option
/// bytes, RM0490 rev 6 section 6.1.2.
fn let_go_after(sim: &Sim, led: NetId, tempo: Time) {
    let low = first_low(sim, led);
    assert!(low > tempo && low < tempo + Time::from_us(10), "PA5 low at {low}");
}

/// A parameter set by name holds: tRSTTEMPO measured as 400 µs, within
/// DS13867 rev 4 table 26's 500 µs, and one of 600 µs that is forced.
#[test]
fn a_parameter_set_by_name_is_the_parts() {
    for (value, tempo) in [("400 us", Time::from_us(400)), ("0.27 ms", Time::from_us(270))] {
        let (mut sim, rails, led) = board();
        blinker(&mut sim, rails, led, "U1", |part| part.param("tRSTTEMPO", value));
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        let_go_after(&sim, led, tempo);
    }
    let (mut sim, rails, led) = board();
    blinker(&mut sim, rails, led, "U1", |part| part.param_force("tRSTTEMPO", "600 us"));
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    let_go_after(&sim, led, Time::from_us(600));
}

/// The part's choice for all its parameters wins over the simulation's, and
/// a parameter's own setting over the part's. tRSTTEMPO has no minimum, so
/// a choice of the minimum for all takes its typical value.
#[test]
fn a_parameters_setting_wins_over_the_parts_and_the_parts_over_the_simulations() {
    use microsim::param::Param;
    let cases: [(Param, Setup, u64); 3] = [
        (Param::Minimum, Ok, 270),
        (Param::Minimum, |part| Ok(part.params(Param::Maximum)), 500),
        (Param::Typical, |part| part.params(Param::Maximum).param("tRSTTEMPO", "300 us"), 300),
    ];
    for (all, setup, us) in cases {
        let (mut sim, rails, led) = board();
        sim.set_params(all);
        blinker(&mut sim, rails, led, "U1", setup);
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        let_go_after(&sim, led, Time::from_us(us));
    }
}

/// A part's random values follow from the seed and its reference
/// designator, not from the order the parts are built in.
#[test]
fn the_same_seed_gives_a_part_the_same_values_in_whatever_order_parts_are_built() {
    let run = |seed, order: [&str; 2]| {
        let mut sim = Sim::with_seed(seed);
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let leds = order.map(|reference| {
            let led = sim.add_net(format!("{reference}.PA5"));
            blinker(&mut sim, rails, led, reference, Ok);
            (reference, led)
        });
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        let low = |wanted| leds.iter().find(|&&(r, _)| r == wanted).map(|&(_, led)| led).unwrap();
        (first_low(&sim, low("U1")), first_low(&sim, low("U2")))
    };
    let (u1, u2) = run(7, ["U1", "U2"]);
    assert_eq!(run(7, ["U2", "U1"]), (u1, u2));
    assert_ne!(u1, u2, "each part has values of its own");
    assert_ne!(run(8, ["U1", "U2"]).0, u1, "another seed gives other values");
}

/// A parameter the part lacks, a value outside the datasheet's limits or of
/// another quantity, and a value the datasheet does not give are refused.
#[test]
fn a_parameter_that_cannot_be_set_is_refused() {
    use microsim::param::Param;
    let stm32 = || part("STM32C031C6T").unwrap();
    let message = |error: PartError| error.to_string();
    let error = message(refused(stm32().param("tTEMP", Param::Maximum)));
    assert_eq!(
        error,
        "cannot set a parameter of the STM32C031C6T: the STM32C031 has no parameter tTEMP"
    );
    let error = message(refused(stm32().param("tRSTTEMPO", "600 us")));
    assert_eq!(
        error,
        "cannot set a parameter of the STM32C031C6T: parameter tRSTTEMPO: 600 µs is outside the \
         datasheet's limits, at most 500 µs"
    );
    let error = message(refused(stm32().param("tRSTTEMPO", "3.3 V")));
    assert!(error.ends_with("\"V\" is not a unit of time: use ps, ns, us, ms or s"), "{error}");
    let error = message(refused(stm32().param("tRSTTEMPO", Param::Minimum)));
    assert!(error.ends_with("the datasheet gives no minimum, only a typical and a maximum"));
    let error = message(refused(part("STM8S103F3P").unwrap().param("tTEMP", Param::Typical)));
    assert!(error.ends_with("the datasheet gives no typical, only a maximum"), "{error}");
    let error = message(refused(part("ATmega328P-PU").unwrap().param("tTOUT", Param::Typical)));
    assert_eq!(
        error,
        "cannot set a parameter of the ATmega328P-PU: the ATmega328P has no parameter tTOUT"
    );
    assert!(part("ATmega328P-PU").unwrap().param("fWDT", "114 kHz").is_ok());
}

/// SCLS041 rev J section 6.7: SRCLR low clears QH' by tPHL, here as the builder
/// sets it, within the 44 ns of the datasheet.
#[test]
fn a_logic_chip_built_by_name_runs_with_its_parameters() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let [clear, serial] = ["CLEAR", "SERIAL"].map(|name| sim.add_net(name));
    let u1 = part("SN74HC595N")
        .and_then(|part| part.pad("SRCLR", clear))
        .and_then(|part| part.pin("9", serial))
        .and_then(|part| part.param("tPHL", "30 ns"))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!((u1.name(), u1.pin("QH'")), ("SN74HC595N", Ok(serial)));
    assert!(u1.cpu().is_none());
    let mut bench = sim.build_component("bench", None).on(rails);
    for (net, drive) in [(clear, Drive::High), (u1.pin("OE").unwrap(), Drive::High)] {
        let driver = bench.add_driver(net, Electrical::PLACEHOLDER);
        bench.drive(driver, drive);
        if net == clear {
            bench.schedule_drive(driver, Drive::Low, Time::from_ns(100));
        }
    }
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let cleared = sim.nets().history(serial).last();
    assert_eq!(cleared, Some(&(Time::from_ns(130), Level::Low)));
}

#[test]
fn a_logic_chip_is_refused_what_only_a_microcontroller_has() {
    let builder = || part("SN74HC595N").unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(
        refused(builder().fuse("CKSEL", 0)).to_string(),
        "cannot set a fuse of the SN74HC595N: it has no fuses"
    );
    assert_eq!(
        refused(builder().crystal("QA", "QB", 16_000_000)).to_string(),
        "the SN74HC595N cannot have a crystal: it has no oscillator"
    );
    assert_eq!(
        refused(builder().memory("flash", &[0])).to_string(),
        "cannot program the SN74HC595N: it has no memory"
    );
    assert!(matches!(refused(builder().firmware(&[])), PartError::Firmware { .. }));
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let firmware = [Segment { addr: 0, data: vec![0] }];
    let built = builder().segments(&firmware).rails(rails).build("U1", &mut sim);
    assert!(matches!(built, Err(PartError::Build(BuildError::Load(LoadError::Refused(_))))));
    let built = builder().build("U1", &mut sim);
    assert!(matches!(built, Err(PartError::Build(BuildError::Power { .. }))));
}
