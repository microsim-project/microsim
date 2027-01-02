//! Parts built by name, with every family enabled.

use microsim_core::Part;
use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::chip::{BuildError, Die};
use microsim_core::param::Param;
use microsim_core::sim::net::{Crystal, Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_ARM, EM_AVR, EM_RISCV, LoadError, Segment, elf_parse};
use microsim_registry::registry::parts;
use microsim_registry::{PartBuilder, PartError, part};

/// A simulation with a supply of 3.3 V and a net for a part's pin.
fn board() -> (Sim, Rails, NetId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let led = sim.net_add("LED");
    (sim, rails, led)
}

/// A firmware of a family's tests.
fn firmware(path: &str) -> Vec<u8> {
    let path = format!("{}/../{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

/// The error of a step that must fail.
#[track_caller]
fn refused(built: Result<PartBuilder, PartError>) -> PartError {
    built.unwrap_err()
}

/// Put Y1 between the pads `pads` of `part`, with its load capacitors.
fn crystal_place(sim: &mut Sim, part: &Part, pads: [&str; 2], crystal: Crystal) {
    let [input, output] = pads.map(|pad| part.pad(pad).unwrap());
    let ground = sim.rails(part.component()).unwrap().gnd;
    let mut y1 = sim.component_build("Y1", None);
    crystal_add(&mut y1, Pins { input, output, ground }, crystal, Capacitance::from_pf(20));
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
        .and_then(|part| part.param("fRC", Param::Typical))
        .and_then(|part| part.firmware(&firmware("avr/tests/firmware/blink-sleep.elf")))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "ATmega328P-PU");
    assert_eq!(u1.pad("PB5"), Ok(led));
    let component = sim.component(u1.component());
    assert_eq!(
        (&component.reference[..], component.value.as_deref()),
        ("U1", Some("ATmega328P-PU"))
    );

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
    assert_eq!(u1.pad("PA5"), Ok(led));

    assert_eq!(sim.run_until(Time::from_ms(250)), Ok(Stop::Deadline));
    assert_eq!(levels(&sim, led), [Level::Low, Level::High, Level::Low]);
}

/// The firmware toggles PA5 every 100 ms, as the STM32C031's does: see
/// `f411_firmware` and `u545_firmware` of `microsim-stm32`. The STM32F411 boots
/// from its main flash with BOOT0 low (RM0383 rev 4 table 2).
#[test]
fn an_stm32f411_and_an_stm32u545_built_by_name_run_their_firmware() {
    for (name, path) in [("STM32F411RET", "f411"), ("STM32U545RETQ", "u545")] {
        let (mut sim, rails, led) = board();
        let path = format!("stm32/tests/firmware/{path}/blink.elf");
        let has_boot0 = name == "STM32F411RET";
        part(name)
            .and_then(|part| part.pad("PA5", led))
            .and_then(|part| if has_boot0 { part.pad("BOOT0", rails.gnd) } else { Ok(part) })
            .and_then(|part| part.firmware(&firmware(&path)))
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));

        assert_eq!(sim.run_until(Time::from_ms(250)), Ok(Stop::Deadline), "{name}");
        assert_eq!(levels(&sim, led), [Level::Low, Level::High, Level::Low], "{name}");
    }
}

/// `echo.elf` toggles PA5 every 100 ms too, and listens on USART2, whose line
/// is idle when it is high. With BOOT0 low, the chip boots from its main flash
/// (RM0316 rev 10 table 6).
#[test]
fn an_stm32f303_built_by_name_runs_its_firmware() {
    let (mut sim, rails, led) = board();
    part("STM32F303RET")
        .and_then(|part| part.pad("PA5", led))
        .and_then(|part| part.pad("PA3", rails.vcc))
        .and_then(|part| part.pad("BOOT0", rails.gnd))
        .and_then(|part| part.firmware(&firmware("stm32/tests/firmware/f303/echo.elf")))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));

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

/// A part that is built has the name of its builder: the ordering code, in
/// every family. Left out are the parts that cannot be built by name and the
/// memories that need contents.
#[test]
fn every_part_keeps_its_name_when_it_is_built() {
    let mut chips = 0;
    for listing in parts() {
        let name = listing.name();
        let builder = match part(name) {
            Err(PartError::NotBuildable { .. }) => continue,
            Ok(builder) if name == "RP2040" => builder.memory("rom", &rp2040_rom()),
            Ok(builder) if name.starts_with("RP2350") => builder.memory("rom", &vec![0; 0x8000]),
            Ok(builder) if name.starts_with("ESP32-C3") => {
                builder.memory("rom", &vec![0; 0x6_0000])
            }
            builder => builder,
        };
        let (mut sim, rails, _) = board();
        let u1 = match builder.and_then(|part| part.rails(rails).build("U1", &mut sim)) {
            Err(PartError::Build(BuildError::Config { why, .. }))
                if why.starts_with("it needs contents") =>
            {
                continue;
            }
            built => built.unwrap_or_else(|error| panic!("{name}: {error}")),
        };
        assert_eq!(u1.name(), name);
        chips += usize::from(listing.chip().is_some());
    }
    assert!(chips > 0);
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

/// Flash for an MSP430G2553 that converts the temperature sensor for ever, as
/// SLAU144K section 22.2.8 has it, against the 1.5 V reference, and has P1.0
/// high while the result is at least 800. The typical sensor reads 745 at 30 °C
/// and 878 at 85 °C, by its figure 22-13.
fn thermostat() -> Vec<u8> {
    msp430_flash(&[
        0x40B2, 0x5A80, 0x0120, // mov.w #WDTPW|WDTHOLD, &WDTCTL
        0x43C2, 0x0021, // mov.b #0, &P1OUT
        0xD3D2, 0x0022, // bis.b #1, &P1DIR
        0x40B2, 0xA060, 0x01B2, // mov.w #INCH_10|ADC10DIV_3, &ADC10CTL1
        0x40B2, 0x3830, 0x01B0, // mov.w #SREF_1|ADC10SHT_3|REFON|ADC10ON, &ADC10CTL0
        0x4034, 0x0014, // mov.w #20, r4
        0x8314, // dec.w r4
        0x23FE, // jnz to the dec.w, for the 30 us of tREFON
        0xD0B2, 0x0003, 0x01B0, // again: bis.w #ENC|ADC10SC, &ADC10CTL0
        0xB2A2, 0x01B0, // bit.w #ADC10IFG, &ADC10CTL0
        0x27FD, // jz to the bit.w
        0xC2A2, 0x01B0, // bic.w #ADC10IFG, &ADC10CTL0
        0x90B2, 0x0320, 0x01B4, // cmp.w #800, &ADC10MEM
        0x2C03, // jhs to the bis.b
        0xC3D2, 0x0021, // bic.b #1, &P1OUT
        0x3FF1, // jmp again
        0xD3D2, 0x0021, // bis.b #1, &P1OUT
        0x3FEE, // jmp again
    ])
}

/// The part's handle is its die, which has no temperature until the test sets
/// one.
#[test]
fn an_msp430_built_by_name_measures_the_temperature_of_its_die() {
    let build = || {
        let (mut sim, rails, led) = board();
        let u1 = part("MSP430G2553IN20")
            .and_then(|part| part.pad("P1.0", led))
            .and_then(|part| part.pad("RST", rails.vcc))
            .and_then(|part| part.memory("flash", &thermostat()))
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));
        (sim, led, u1.handle::<Die>().unwrap().clone())
    };

    let (mut sim, led, die) = build();
    die.temperature_set(&mut sim, 30.0);
    die.temperature().set(&mut sim, Time::from_ms(5), 85.0);
    assert_eq!(sim.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::Low);
    assert_eq!(sim.run_until(Time::from_ms(6)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::High);

    let (mut sim, ..) = build();
    let error = sim.run_until(Time::from_ms(5)).unwrap_err().to_string();
    assert!(error.contains("without a temperature") && error.contains("Die"), "{error}");
}

/// The FRAM of an MSP430FR2433 that runs `code` from its start, 0C400h,
/// with the reset vector at 0FFFEh. SLASE59F table 6-23.
fn msp430fr_fram(code: &[u16]) -> Vec<u8> {
    let mut fram = vec![0xFF; 0x3C00];
    for (word, bytes) in code.iter().zip(fram.chunks_mut(2)) {
        bytes.copy_from_slice(&word.to_le_bytes());
    }
    fram[0x3BFE..].copy_from_slice(&0xC400_u16.to_le_bytes());
    fram
}

/// FRAM for an MSP430FR2433 that stops the watchdog, makes P1.0 an output,
/// low, unlocks the pins and toggles it, every 6 cycles, for ever. SLASE59F
/// tables 6-31 and 6-41: WDTCTL is at 01CCh, P1OUT at 0202h and P1DIR at
/// 0204h. PM5CTL0, whose LOCKLPM5 holds the pins after a power-on, is at
/// 0130h, SLAU445I section 8.3.1.
fn msp430fr_toggler() -> Vec<u8> {
    msp430fr_fram(&[
        0x40B2, 0x5A80, 0x01CC, // mov.w #WDTPW|WDTHOLD, &WDTCTL
        0x43C2, 0x0202, // mov.b #0, &P1OUT
        0xD3D2, 0x0204, // bis.b #1, &P1DIR
        0xC392, 0x0130, // bic.w #LOCKLPM5, &PM5CTL0
        0xE3D2, 0x0202, // xor.b #1, &P1OUT
        0x3FFD, // jmp to the xor.b
    ])
}

/// FRAM for an MSP430FR2433 that converts the temperature sensor for ever,
/// on channel 12 against AVCC at 3.3 V, and has P1.0 high while the result is
/// at least 340. The typical sensor gives 913 mV and 3.35 mV/°C, SLASE59F
/// table 5-22: 314 at 30 °C and 371 at 85 °C. PMMCTL2 at 0124h turns the
/// sensor and the reference on, behind the password in PMMCTL0's upper byte,
/// and the ADC samples for 192 cycles of MODCLK, more than tSENSOR(sample).
fn msp430fr_thermostat() -> Vec<u8> {
    msp430fr_fram(&[
        0x40B2, 0x5A80, 0x01CC, // mov.w #WDTPW|WDTHOLD, &WDTCTL
        0x40F2, 0x00A5, 0x0121, // mov.b #PMMPW_H, &PMMCTL0_H
        0x40B2, 0x0009, 0x0124, // mov.w #TSENSOREN|INTREFEN, &PMMCTL2
        0x43C2, 0x0202, // mov.b #0, &P1OUT
        0xD3D2, 0x0204, // bis.b #1, &P1DIR
        0xC392, 0x0130, // bic.w #LOCKLPM5, &PM5CTL0
        0x4034, 0x000F, // mov.w #15, r4
        0x8314, // dec.w r4
        0x23FE, // jnz to the dec.w, for the reference to settle
        0x40B2, 0x0710, 0x0700, // mov.w #ADCSHT_7|ADCON, &ADCCTL0
        0x40B2, 0x0200, 0x0702, // mov.w #ADCSHP, &ADCCTL1
        0x40B2, 0x000C, 0x070A, // mov.w #ADCINCH_12, &ADCMCTL0
        0xD0B2, 0x0003, 0x0700, // again: bis.w #ADCENC|ADCSC, &ADCCTL0
        0xB392, 0x071C, // bit.w #ADCIFG0, &ADCIFG
        0x27FD, // jz to the bit.w
        0x90B2, 0x0154, 0x0712, // cmp.w #340, &ADCMEM0, which clears ADCIFG0
        0x2C03, // jhs to the bis.b
        0xC3D2, 0x0202, // bic.b #1, &P1OUT
        0x3FF3, // jmp again
        0xD3D2, 0x0202, // bis.b #1, &P1OUT
        0x3FF0, // jmp again
    ])
}

/// The MSP430FR2433 is built by name too, from the FRAM it was programmed
/// with. RST/NMI is on VCC.
#[test]
fn an_msp430fr2433_built_by_name_runs_from_the_fram_it_was_programmed_with() {
    let (mut sim, rails, led) = board();
    let u1 = part("msp430fr2433irge")
        .and_then(|part| part.pad("P1.0", led))
        .and_then(|part| part.pad("RST", rails.vcc))
        .and_then(|part| part.memory("fram", &msp430fr_toggler()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "MSP430FR2433IRGE");

    assert_eq!(sim.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    let levels = levels(&sim, led);
    assert_eq!(levels[..4], [Level::Low, Level::High, Level::Low, Level::High]);
}

/// The MSP430FR2433's handle is its die too, whose temperature its sensor
/// reads.
#[test]
fn an_msp430fr2433_built_by_name_measures_the_temperature_of_its_die() {
    let build = || {
        let (mut sim, rails, led) = board();
        let u1 = part("MSP430FR2433IRGE")
            .and_then(|part| part.pad("P1.0", led))
            .and_then(|part| part.pad("RST", rails.vcc))
            .and_then(|part| part.memory("fram", &msp430fr_thermostat()))
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));
        (sim, led, u1.handle::<Die>().unwrap().clone())
    };

    let (mut sim, led, die) = build();
    die.temperature_set(&mut sim, 30.0);
    die.temperature().set(&mut sim, Time::from_ms(5), 85.0);
    assert_eq!(sim.run_until(Time::from_ms(5)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::Low);
    assert_eq!(sim.run_until(Time::from_ms(6)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::High);

    let (mut sim, ..) = build();
    let error = sim.run_until(Time::from_ms(5)).unwrap_err().to_string();
    assert!(error.contains("without a temperature") && error.contains("Die"), "{error}");
}

/// Every PY32 model has the temperature sensor, and so have those of the
/// tinyAVR 0-, 1- and 2-series. Of the STM32s, those of the STM32F411 and the
/// STM32U5s have it.
#[test]
fn only_a_chip_whose_temperature_sensor_is_modelled_has_a_die() {
    let py32 =
        ["PY32F002AW15S6", "PY32F002BF15P6", "PY32F002BW15S7-C", "PY32F003W16S6", "PY32F030F18P6"];
    let stm32 =
        ["STM32F411RET", "STM32U535RETQ", "STM32U585AIIQ", "STM32U5A5ZJTQ", "STM32U5A9NJHQ"];
    let avr = ["ATtiny202-SSN", "ATtiny1614-SSN", "ATtiny1624-SSU"];
    let without = ["STM32C031C6T", "STM32G071RBT", "STM32F303RET"];
    let with = [&py32[..], &stm32, &avr].concat();
    for (names, has) in [(&with[..], true), (&without[..], false)] {
        for name in names {
            let (mut sim, rails, _) = board();
            let u1 = part(name).unwrap().rails(rails).build("U1", &mut sim).unwrap();
            assert_eq!(u1.handle::<Die>().is_ok(), has, "{name}");
        }
    }
}

/// The RP2040 and the RP2350 have the sensor too, and are built with the image
/// of their boot ROM.
#[test]
fn an_rp2040_and_an_rp2350_built_by_name_have_a_die() {
    for (name, size) in [("RP2040", 0x4000), ("RP2350A", 0x8000), ("RP2350B", 0x8000)] {
        let (mut sim, rails, _) = board();
        let u1 = part(name)
            .and_then(|part| part.memory("rom", &vec![0; size]))
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));
        assert!(u1.handle::<Die>().is_ok(), "{name}");
    }
}

/// RST/NMI is on VCC, as SLAU144K table 2-3 has a board pull it up.
#[test]
fn an_msp430_built_by_name_runs_from_the_flash_it_was_programmed_with() {
    let (mut sim, rails, led) = board();
    let u1 = part("msp430g2553in20")
        .and_then(|part| part.pad("P1.0", led))
        .and_then(|part| part.pad("RST", rails.vcc))
        .and_then(|part| part.memory("flash", &toggler()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(u1.name(), "MSP430G2553IN20");
    assert_eq!(u1.pad("P1.0"), Ok(led));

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
        let u1 = u1.pad("RST", rails.vcc).unwrap();
        let u1 = u1.memory("flash", &flash).unwrap().rails(rails).build("U1", &mut sim).unwrap();
        if let Some(crystal) = crystal {
            crystal_place(&mut sim, &u1, ["P2.6", "P2.7"], crystal);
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

/// SLAS735J's memory map has flash and information memory to program.
#[test]
fn an_msp430_takes_msp430_firmware_and_its_memories_but_no_fuses() {
    let n20 = || part("MSP430G2553IN20").unwrap();
    assert!(n20().memory("info", &[0xFF; 0x100]).is_ok());
    let error = refused(n20().memory("ram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "ram is not a memory to program: those are flash, info");

    let error = refused(n20().fuse("BSLSKEY", 0));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "the MSP430G2553 has no fuse BSLSKEY");

    let rge = || part("MSP430FR2433IRGE").unwrap();
    assert!(rge().memory("info", &[0xFF; 0x200]).is_ok());
    let error = refused(rge().memory("ram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "ram is not a memory to program: those are fram, info");

    let elf = firmware("avr/tests/firmware/blink.elf");
    let error = refused(n20().firmware(&elf));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Elf(_), .. }), "{error}");
}

/// The nRF52840 takes ELF files and the contents of its flash. What other chips
/// have in fuses is in its UICR (4413_417 v1.11 section 4.5), which has no
/// model.
#[test]
fn an_nrf52840_takes_its_memories_and_parameters_but_no_fuses() {
    let nrf = || part("nRF52840-QIAA-F").unwrap();
    // The stack pointer, the reset vector and "b .".
    let flash = [0, 0, 4, 0x20, 9, 0, 0, 0, 0xFE, 0xE7];
    let (mut sim, rails, _) = board();
    let u1 = nrf()
        .memory("flash", &flash)
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    // The branch to itself is reached, and nothing can end it.
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Halted));
    assert!(sim.cpu(u1.cpu().expect("a chip runs code")).cycles() > 0);

    let error = refused(nrf().fuse("APPROTECT", 0));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "the nRF52840 has no fuse APPROTECT");
    assert!(nrf().param("RPU", Param::Typical).is_ok());
    let error = refused(nrf().param("RUP", Param::Typical));
    let PartError::Param { error: why, .. } = error else { panic!("{error}") };
    assert!(why.to_string().starts_with("the nRF52840 has no parameter RUP"), "{why}");
    assert!(nrf().memory("uicr", &[0]).is_ok());
    let error = refused(nrf().memory("ram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "ram is not a memory to program: those are flash, uicr");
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
    assert_eq!(u1.pad("GPIO25"), Ok(led));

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
    let rails = sim.supply_add("3V3", "GND", 3.3);
    let core = sim.net_add("1V1");
    let u1 = part("RP2040")
        .and_then(|part| part.pin("23", core))
        .and_then(|part| part.pin("50", core))
        .and_then(|part| part.memory("rom", &rp2040_rom()))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap();
    sim.source_add(core, rails.gnd, 1.1);
    sim.run_until(Time::from_ms(1)).unwrap();
    let gpio25 = u1.pad("GPIO25").unwrap();
    assert_eq!(sim.voltage(gpio25, rails.gnd), Some(3.3), "GPIO25 is high at IOVDD's level");
}

/// A board as in the RP2040 datasheet's figure 16, like a Raspberry Pi Pico:
/// one supply of 3.3 V, and the regulator's output VREG_VOUT, pin 45, on DVDD,
/// pins 23 and 50 (section 2.9.7.1, with the pins from table 642).
#[test]
fn an_rp2040_on_a_single_supply_makes_its_core_supply() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("3V3", "GND", 3.3);
    let core = sim.net_add("1V1");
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
    let rails = sim.supply_add("3V3", "GND", 3.3);
    let other = sim.net_add("1V8");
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
/// flash on the board (RP2040 datasheet section 2.8).
#[test]
fn an_rp2040_takes_its_boot_rom_and_parameters_but_no_firmware_or_fuses() {
    let rp2040 = || part("RP2040").unwrap();
    let error = refused(rp2040().memory("sram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "sram is not a memory to program: that is rom");
    let error = refused(rp2040().fuse("BOOTSEL", 0));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "the RP2040 has no fuse BOOTSEL");
    let error = refused(rp2040().param("tPOR", Param::Typical));
    let PartError::Param { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(
        why.to_string(),
        "the RP2040 has no parameter tPOR, only DVDDTH.BOD, DVDDTH.POR, ROH, ROL, RPD, RPU, \
         fROSC, tBOD.ACTIVE, tBOD.ASSERT, tBOD.ENABLE, tBOD.PROG, tPOR.ASSERT"
    );
    // Table 646: RPU is from 50 to 80 kΩ.
    assert!(rp2040().param("RPU", "60 kohm").is_ok());
    assert!(rp2040().param("RPU", "40 kohm").is_err());
    assert!(rp2040().param_force("RPU", "40 kohm").is_ok());
    let error = refused(rp2040().firmware(&firmware("stm32/tests/firmware/blink.elf")));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Refused(_), .. }), "{error}");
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

/// The RP2350 runs its boot ROM first, which loads the firmware from the flash
/// on the board (RP2350 datasheet build f6dffdf503a8 section 5.1). Raspberry
/// Pi's ROM and a program of the Pico SDK that toggles GPIO25 each millisecond,
/// on a board as a Pico 2 has it, are all from the crates' tests.
///
/// Table 1501: BOOT_ARCH is 1 for RISC-V, and 0 as it is sold.
#[test]
fn an_rp2350_built_by_name_starts_a_program_from_its_flash() {
    assert_rp2350_starts(None, "pico2-arm.elf", EM_ARM);
    assert_rp2350_starts(Some(0), "pico2-arm.elf", EM_ARM);
    assert_rp2350_starts(Some(1), "pico2-riscv.elf", EM_RISCV);
    let error = refused(part("RP2350A").unwrap().fuse("BOOT_ARCH", 2));
    assert!(matches!(error, PartError::Fuse { .. }), "{error:?}");
}

/// The LED toggles without a reset for the other architecture, which would take
/// more time.
fn assert_rp2350_starts(boot_arch: Option<u32>, program: &str, machine: u16) {
    const XIP: u32 = 0x1000_0000;
    let program = firmware(&format!("rp/tests/firmware/{program}"));
    let mut image = vec![0xFF; 0x20_0000];
    for Segment { addr, data } in elf_parse(&program, machine).unwrap() {
        let start = (addr - XIP) as usize;
        image[start..start + data.len()].copy_from_slice(&data);
    }
    let (mut sim, rails, led) = board();
    let u1 = part("rp2350a")
        .and_then(|part| match boot_arch {
            Some(value) => part.fuse("BOOT_ARCH", value),
            None => Ok(part),
        })
        .and_then(|part| part.pad("GPIO25", led))
        .and_then(|part| part.memory("rom", &firmware("rp/tests/bootrom/A4.bin")))
        .and_then(|part| part.params(Param::Typical).rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    let mut u2 = part("W25Q16JVSSIQ").and_then(|part| part.contents(&image)).unwrap();
    for (pad, qspi) in [
        ("CLK", "QSPI_SCLK"),
        ("CS", "QSPI_SS"),
        ("DI", "QSPI_SD0"),
        ("DO", "QSPI_SD1"),
        ("WP", "QSPI_SD2"),
        ("HOLD", "QSPI_SD3"),
    ] {
        u2 = u2.pad(pad, u1.pad(qspi).unwrap()).unwrap();
    }
    u2.rails(rails).build("U2", &mut sim).unwrap();
    crystal_place(&mut sim, &u1, ["XIN", "XOUT"], Crystal::new(Frequency::from_mhz(12)));

    sim.run_until(Time::from_ms(28)).unwrap();
    assert!(levels(&sim, led).ends_with(&[Level::High, Level::Low, Level::High]));
}

#[test]
fn an_rp2350_is_built_only_with_its_boot_rom_and_nothing_else() {
    let (mut sim, rails, _) = board();
    let error = part("RP2350B").unwrap().rails(rails).build("U1", &mut sim).unwrap_err();
    assert_eq!(
        error.to_string(),
        "cannot build the RP2350: its boot ROM's image is not given: it is the memory rom"
    );
    let error = refused(part("RP2350A").unwrap().memory("sram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "sram is not a memory to program: that is rom");
    let program = firmware("rp/tests/firmware/pico2-riscv.elf");
    let error = refused(part("RP2350A").unwrap().firmware(&program));
    assert!(matches!(error, PartError::Firmware { error: LoadError::Refused(_), .. }), "{error}");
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
    let other = sim.net_add("OTHER");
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
        "cannot set a fuse of the ATmega328P-PU: the ATmega328P has no fuse CKSEL4, only LOW, HIGH, \
         EXTENDED, CKSEL, SUT, CKOUT, CKDIV8, BOOTRST, BOOTSZ, EESAVE, WDTON, SPIEN, DWEN, \
         RSTDISBL, BODLEVEL"
    );
    let error = refused(part("ATmega328P-PU").unwrap().fuse("SUT", 0b100));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "fuse SUT has 2 bits, too few for 0b100");
    let error = refused(part("ATmega328P-PU").unwrap().fuse("SUT", 0x100));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "fuse SUT has 2 bits, too few for 0b100000000");
}

/// DS40002061B tables 28-9 and 28-8: CKSEL is in the low byte, and BOOTSZ in
/// the high byte.
#[test]
fn a_fuse_byte_and_a_fuse_in_it_are_refused_together() {
    let fuses = |names: [&str; 2]| {
        names.into_iter().try_fold(part("ATmega328P-PU").unwrap(), |part, name| part.fuse(name, 1))
    };
    for (names, why) in [
        (["LOW", "CKSEL"], "CKSEL and LOW have bits in common: only one can be set"),
        (["CKSEL", "LOW"], "LOW and CKSEL have bits in common: only one can be set"),
    ] {
        let PartError::Fuse { error, .. } = refused(fuses(names)) else { panic!("{names:?}") };
        assert_eq!(error.to_string(), why);
    }
    for names in [["LOW", "BOOTSZ"], ["LOW", "HIGH"], ["CKSEL", "SUT"], ["LOW", "LOW"]] {
        assert!(fuses(names).is_ok(), "{names:?}");
    }
    let error = refused(part("ATmega328P-PU").unwrap().fuse("LOW", 0x100));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "fuse LOW has 8 bits, too few for 0b100000000");
}

/// RM0490 rev 6 section 4.7.6: NRST_MODE has two bits.
#[test]
fn an_stm32s_options_are_its_fuses() {
    assert!(part("STM32C031C6T").unwrap().fuse("NRST_MODE", 0b11).is_ok());
    let error = refused(part("STM32C031C6T").unwrap().fuse("NRST_MODE", 0b100));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "option NRST_MODE has 2 bits, too few for 0b100");
}

/// ES0418 rev 6 table 2, and appendix B of the RP2040 datasheet
/// and appendix C of the RP2350's.
#[test]
fn a_part_is_of_a_revision_that_its_description_lists() {
    assert!(part("STM32G071RBT").unwrap().revision("Y").is_ok());
    assert!(part("ATtiny85-20PU").unwrap().revision("B").is_ok());
    assert!(part("RP2040").unwrap().revision("B1").is_ok());
    assert!(part("RP2350A").unwrap().revision("A2").is_ok());
    assert!(part("ATtiny1614-SSN").unwrap().revision("A").is_ok());
    let error = |name: &str| refused(part(name).unwrap().revision("Q")).to_string();
    assert_eq!(
        error("STM32G071RBT"),
        "cannot choose the revision of the STM32G071RBT: the STM32G071 has no revision Q, only B, Y, X"
    );
    assert_eq!(
        error("ATmega168P-20PU"),
        "cannot choose the revision of the ATmega168P-20PU: its description lists no silicon \
         revisions"
    );
}

/// DS40002060A table 16-8 and section 16.3.3: the ATtiny10's configuration byte
/// has RSTDISBL and no CKSEL.
#[test]
fn a_part_with_the_reduced_avr_core_is_built() {
    assert!(part("ATtiny10-TSHR").unwrap().fuse("RSTDISBL", 0).is_ok());
    assert!(part("ATtiny4-MAHR").unwrap().fuse("CKSEL", 0).is_err());
    // Doc8235F table 19-5.
    assert!(part("ATtiny20-XU").unwrap().fuse("BODLEVEL", 0b101).is_ok());
    // Doc8263B table 19-5.
    assert!(part("ATtiny40-MMH").unwrap().fuse("WDTON", 0).is_ok());
    // Doc42505D table 20-5.
    assert!(part("ATtiny102-M7R").unwrap().fuse("SELFPROGEN", 0).is_ok());
    assert!(part("ATtiny104F-SSNR").unwrap().fuse("WDTON", 0).is_ok());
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
    assert_eq!(u1.pad("PA5"), Ok(led));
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

/// An Arduino Uno's clock: a 16 MHz crystal on PB6 and PB7, which carry XTAL1
/// and XTAL2 (DS40002061B figure 1-1), and a low fuse of 0xFF, which selects
/// the low power crystal oscillator for 8 to 16 MHz, undivided (tables 9-3 and
/// 28-9). `blink.c` then toggles PB5 every 15990784 cycles, 0.999424 s. Without
/// a crystal there, the chip that needs it stops the run.
#[test]
fn an_avr_runs_from_the_crystal_on_its_pins() {
    let run = |pads: Option<[&str; 2]>, time| {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 5.0);
        let led = sim.net_add("LED");
        let u1 = part("ATmega328P-PU")
            .and_then(|part| part.pad("PB5", led))
            .and_then(|part| part.fuse("CKSEL", 0b1111))
            .and_then(|part| part.fuse("SUT", 0b11))
            .and_then(|part| part.fuse("CKDIV8", 1))
            .and_then(|part| part.firmware(&firmware("avr/tests/firmware/blink-sleep.elf")))
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));
        if let Some(pads) = pads {
            crystal_place(&mut sim, &u1, pads, Crystal::new(Frequency::from_mhz(16)));
        }
        sim.run_until(Time::from_ms(time)).map(|_| levels(&sim, led))
    };
    let xtal = Some(["PB6", "PB7"]);
    assert_eq!(run(xtal, 900).unwrap(), [Level::Low]);
    assert_eq!(run(xtal, 1100).unwrap(), [Level::Low, Level::High]);
    for pads in [None, Some(["PB0", "PB1"])] {
        let fault = run(pads, 1100).unwrap_err().to_string();
        let what = "running from the low power crystal oscillator (CKSEL) without a crystal";
        assert!(fault.contains(what), "{fault}");
    }
}

/// The firmware as a programmer writes it into flash, not as an ELF file.
#[test]
fn a_memory_is_programmed_by_its_name() {
    let elf = firmware("avr/tests/firmware/blink-sleep.elf");
    let segments = elf_parse(&elf, EM_AVR).unwrap();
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
         sram is not a memory to program: those are flash, eeprom"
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
        sim.component_build("R1", None).on(rails).driver_add(led, Electrical::PLACEHOLDER);
    sim.drive(resistor, Drive::PullUp);
    let hex = String::from_utf8(firmware("stm8/tests/firmware/blink.ihx")).unwrap();
    let segments = microsim_loader::ihex_parse(&hex).unwrap();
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
        let segments = [Segment { addr: 0x8000, data: data.clone() }];
        let u1 = u1.segments(&segments).build("U1", &mut sim).unwrap();
        crystal_place(&mut sim, &u1, ["PA1", "PA2"], Crystal::new(Frequency::from_hz(hz)));
        sim.run_until(Time::from_ms(10)).map(|_| levels(&sim, led))
    };
    assert_eq!(run(8_000_000).unwrap().last(), Some(&Level::High));
    let fault = run(20_000_000).unwrap_err().to_string();
    let crystal = "CLK: Y1 on the board, a crystal outside the 1 to 16 MHz";
    assert!(fault.contains(crystal), "{fault}");
}

/// DS6120 rev 15's memory map has the data EEPROM, the option bytes and flash
/// to program.
#[test]
fn an_stm8_takes_its_memories_but_no_fuses_or_elf_files() {
    let tssop20 = || part("STM8S103F3P").unwrap();
    assert!(tssop20().memory("option", &[0x00]).is_ok());
    let error = refused(tssop20().memory("ram", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "ram is not a memory to program: those are eeprom, flash, option");

    let error = refused(tssop20().fuse("ROP", 0xAA));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(
        why.to_string(),
        "ROP is not set by name: an STM8's option bytes are its memory option"
    );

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
    use microsim_core::param::Param;
    let cases: [(Param, Setup, u64); 3] = [
        (Param::Minimum, Ok, 270),
        (Param::Minimum, |part| Ok(part.params(Param::Maximum)), 500),
        (Param::Typical, |part| part.params(Param::Maximum).param("tRSTTEMPO", "300 us"), 300),
    ];
    for (all, setup, us) in cases {
        let (mut sim, rails, led) = board();
        sim.params_set(all);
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
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let leds = order.map(|reference| {
            let led = sim.net_add(format!("{reference}.PA5"));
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
    use microsim_core::param::Param;
    let stm32 = || part("STM32C031C6T").unwrap();
    let message = |error: PartError| error.to_string();
    let error = message(refused(stm32().param("tTEMP", Param::Maximum)));
    let expected = "cannot set a parameter of the STM32C031C6T: the STM32C031 has no parameter \
                    tTEMP, only ROH, ROL, ";
    assert!(error.starts_with(expected), "{error}");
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
    let expected = "cannot set a parameter of the ATmega328P-PU: the ATmega328P has no parameter \
                    tTOUT, only ROH, ROL, ";
    assert!(error.starts_with(expected), "{error}");
    assert!(part("ATmega328P-PU").unwrap().param("fWDT", "114 kHz").is_ok());
}

/// SCLS041 rev J section 6.7: SRCLR low clears QH' by tPHL, here as the builder
/// sets it, within the 44 ns of the datasheet.
#[test]
fn a_logic_chip_built_by_name_runs_with_its_parameters() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let [clear, serial] = ["CLEAR", "SERIAL"].map(|name| sim.net_add(name));
    let u1 = part("SN74HC595N")
        .and_then(|part| part.pad("SRCLR", clear))
        .and_then(|part| part.pin("9", serial))
        .and_then(|part| part.param("tPHL", "30 ns"))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!((u1.name(), u1.pad("QH'")), ("SN74HC595N", Ok(serial)));
    assert!(u1.cpu().is_none());
    let mut bench = sim.component_build("bench", None).on(rails);
    for (net, drive) in [(clear, Drive::High), (u1.pad("OE").unwrap(), Drive::High)] {
        let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
        bench.drive(driver, drive);
        if net == clear {
            bench.driver_schedule(driver, Drive::Low, Time::from_ns(100));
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
        refused(builder().memory("flash", &[0])).to_string(),
        "cannot program the SN74HC595N: it has no memory"
    );
    assert!(matches!(refused(builder().firmware(&[])), PartError::Firmware { .. }));
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let firmware = [Segment { addr: 0, data: vec![0] }];
    let built = builder().segments(&firmware).rails(rails).build("U1", &mut sim);
    assert!(matches!(built, Err(PartError::Build(BuildError::Load(LoadError::Refused(_))))));
    let built = builder().build("U1", &mut sim);
    assert!(matches!(built, Err(PartError::Build(BuildError::Power { .. }))));
}

/// 0540B page 3: with CE and OE low and WE high, the AT28C16 shows the byte at
/// its address. Its page 1: 2,048 bytes.
#[test]
fn an_eeprom_built_by_name_holds_its_contents_and_gives_its_handle() {
    use microsim_parts::memory::{at28c16, at28c256};

    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let contents: Vec<u8> = (0..2048).map(|address| address as u8 ^ 0x5a).collect();
    let u1 = part("AT28C16-15PC")
        .and_then(|part| part.contents(&contents))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    let mut bench = sim.component_build("bench", None).on(rails);
    for pin in u1.pads().map(|(pin, _)| pin).filter(|pin| !pin.starts_with("I/O")) {
        let driver = bench.driver_add(u1.pad(pin).unwrap(), Electrical::PLACEHOLDER);
        bench.drive(driver, if pin == "WE" { Drive::High } else { Drive::Low });
    }
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let shown = |bit| sim.nets().level(u1.pad(&format!("I/O{bit}")).unwrap());
    let byte = (0..8).map(|bit| u8::from(shown(bit) == Level::High) << bit).sum::<u8>();
    assert_eq!(byte, 0x5a);
    let eeprom = u1.handle::<at28c16::Eeprom>().unwrap().clone();
    assert_eq!(eeprom.memory(&mut sim), contents);
    assert_eq!(
        u1.handle::<at28c256::Eeprom>().unwrap_err().to_string(),
        "the handle of the AT28C16-15PC is a microsim_parts::memory::at28c16::Eeprom, \
         not a microsim_parts::memory::at28c256::Eeprom"
    );
}

#[test]
fn contents_that_a_part_cannot_hold_are_refused() {
    let given = |name, bytes: usize| {
        let part = part(name).unwrap_or_else(|error| panic!("{error}"));
        refused(part.contents(&vec![0; bytes])).to_string()
    };
    assert_eq!(
        given("AT28C16-15PC", 1024),
        "cannot program the AT28C16-15PC: it holds 2048 bytes, not 1024"
    );
    assert_eq!(given("SN74HC595N", 1), "cannot program the SN74HC595N: it has no contents");
    assert_eq!(
        given("ATmega328P-PU", 1),
        "cannot program the ATmega328P-PU: its memories take firmware, or data by the memory's name"
    );
}

/// 0540B does not say what a new AT28C16 holds.
#[test]
fn a_memory_whose_datasheet_does_not_say_what_a_new_one_holds_needs_contents() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let built = part("AT28C16-15PC").and_then(|part| part.rails(rails).build("U1", &mut sim));
    assert_eq!(
        built.unwrap_err().to_string(),
        "cannot build the AT28C16-15PC: it needs contents: \
         its datasheet does not say what a new one holds"
    );
}

/// 19-7487 rev 6: each chip has a serial number of its own, which no document
/// can give (64-Bit Lasered ROM Code). Nor does one give what the EEPROM holds.
#[test]
fn a_thermometer_takes_its_serial_number_and_a_temperature() {
    use microsim_parts::sensor::ds18b20::{Ds18b20, Memory, Setup};

    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 5.0);
    let setup = Setup { eeprom: Memory { th: 0x4B, tl: 0x46, config: 0x7F }, reserved: 0x0C };
    let build = |contents: Option<&[u8]>, sim: &mut Sim| {
        let part = part("DS18B20").unwrap().rails(rails).param("serial", "060504030201")?;
        let part = match contents {
            Some(contents) => part.contents(contents)?,
            None => part,
        };
        part.build("U2", sim)
    };
    let error = build(None, &mut sim).unwrap_err().to_string();
    assert!(error.contains("it needs contents"), "{error}");
    let u2 = build(Some(&setup.contents()), &mut sim).unwrap();
    let chip = u2.handle::<Ds18b20>().unwrap();
    chip.temperature_set(&mut sim, 21.5);
    assert_eq!(chip.rom()[..7], [0x28, 1, 2, 3, 4, 5, 6]);
}

/// FT_000202 version 1.05 table 4.1: VIO, pin 4, supplies the interface, and
/// can be on 3V3, pin 19, which the module makes itself.
#[test]
fn a_part_with_a_second_supply_is_on_the_one_it_is_wired_to() {
    let high = |io_on_3v3: bool| {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 5.0);
        let mut module = part("UM245R").unwrap().rails(rails);
        if io_on_3v3 {
            let io = sim.net_add("VIO");
            module = module.pin("4", io).unwrap().pin("19", io).unwrap();
        }
        let u1 = module.build("U1", &mut sim).unwrap();
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        sim.nets().voltage(u1.pad("RXF").unwrap(), rails.gnd).unwrap()
    };
    assert!((high(false) - 5.0).abs() < 1e-3);
    assert!((high(true) - 3.3).abs() < 1e-3);
}

/// 19-5170 rev 10, table 1: the clock runs on VBAT, pin 14, while VCC is off.
#[test]
fn a_clock_with_a_battery_keeps_the_time_it_is_given() {
    use microsim_parts::rtc::ds3231::{DateTime, Rtc};

    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let vcc = sim.source_add(rails.vcc, rails.gnd, 3.3);
    let battery = sim.net_add("VBAT");
    sim.source_add(battery, rails.gnd, 3.0);
    let clock = part("DS3231SN").unwrap().rails(rails).pin("14", battery).unwrap();
    let u3 = clock.build("U3", &mut sim).unwrap();
    let rtc = u3.handle::<Rtc>().unwrap().clone();
    let noon = DateTime { year: 2026, month: 12, date: 22, day: 2, hour: 12, minute: 0, second: 0 };
    rtc.time_set(&mut sim, noon);
    sim.source_set(vcc, 0.0);
    assert_eq!(sim.run_until(Time::from_secs(30)), Ok(Stop::Deadline));
    assert_eq!(rtc.time(&mut sim), Some(DateTime { second: 30, ..noon }));
}

#[test]
fn an_error_gives_what_it_wraps_as_its_source() {
    use std::error::Error;

    use microsim_core::part::{Item, SetupError};

    let error = refused(part("ATmega328P-PU").unwrap().fuse("SUT", 4));
    let source = error.source().unwrap().downcast_ref();
    let name = "SUT".to_owned();
    assert_eq!(source, Some(&SetupError::Bits { item: Item::Fuse, name, bits: 2, value: 4 }));

    let error = refused(part("ATmega328P-PU").unwrap().firmware(b"no ELF file"));
    assert!(error.source().unwrap().is::<LoadError>());

    let mut sim = Sim::new();
    let error = part("ATmega328P-PU").unwrap().build("U1", &mut sim).unwrap_err();
    assert!(error.source().unwrap().is::<BuildError>());

    let error = refused(part("ATmega328P-PU").unwrap().pad("PX1", sim.net_add("X")));
    assert!(error.source().is_none());
}

#[test]
fn a_builder_shows_its_part_and_its_wiring() {
    let mut sim = Sim::new();
    let builder = part("ATmega328P-PU").unwrap().pad("PB5", sim.net_add("LED")).unwrap();
    let shown = format!("{builder:?}");
    assert!(shown.contains(r#"name: "ATmega328P-PU", package: "28P3""#), "{shown}");
    assert!(shown.contains(r#""PB5""#), "{shown}");
}

/// The LPC55S69 takes ELF files and the contents of its flash. Bit 14 of the
/// word at 0x24 makes an image a TrustZone disabled one (UM11126 rev 2.8 table
/// 188), and the chip is built for it.
#[test]
fn an_lpc55s69_is_built_for_the_type_of_its_image() {
    let lpc = || part("LPC55S69JBD100").unwrap();
    for kind in [0, 0x4000_u32] {
        // The stack pointer, the reset vector and "b .".
        let mut words = [0; 17];
        (words[0], words[1], words[9], words[16]) = (0x2002_0000, 0x41, kind, 0xE7FE_E7FE_u32);
        let flash: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        let (mut sim, rails, _) = board();
        let u1 = lpc()
            .memory("flash", &flash)
            .and_then(|part| part.rails(rails).build("U1", &mut sim))
            .unwrap_or_else(|error| panic!("{error}"));
        // The 32 kHz clock, which runs from reset on, has its first edge
        // before.
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted), "{kind:#x}");
        assert!(sim.cpu(u1.cpu().expect("a chip runs code")).cycles() > 0);
    }
    let error = refused(lpc().fuse("CMPA", 0));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "the LPC55S69 has no fuse CMPA");
    let error = refused(lpc().param("RPU", Param::Typical));
    let PartError::Param { error: why, .. } = error else { panic!("{error}") };
    assert!(why.to_string().starts_with("the LPC55S69 has no parameter RPU"), "{why}");
    let error = refused(lpc().memory("rom", &[0]));
    let PartError::Memory { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "rom is not a memory to program: that is flash");
}

/// ch32fun's blink has PC0 high for 250 ms from soon after the start. CH32V003
/// Reference Manual V1.9 table 16-4: RST_MODE has two bits.
#[test]
fn a_ch32v003_built_by_name_runs_its_firmware() {
    let ch32 = || part("CH32V003F4P6").unwrap();
    let blink = firmware("ch32/tests/third_party/ch32fun-blink.elf");
    let (mut sim, rails, led) = board();
    let u1 = ch32()
        .fuse("RST_MODE", 0b11)
        .and_then(|part| part.firmware(&blink))
        .and_then(|part| part.pad("PC0", led))
        .and_then(|part| part.rails(rails).build("U1", &mut sim))
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(sim.run_until(Time::from_ms(50)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::High);
    assert_eq!(u1.pad("PC0"), Ok(led));
    let error = refused(ch32().fuse("RST_MODE", 0b100));
    let PartError::Fuse { error: why, .. } = error else { panic!("{error}") };
    assert_eq!(why.to_string(), "option RST_MODE has 2 bits, too few for 0b100");
}

/// An ESP32-C3 runs its boot ROM, whose image the builder gives. This one has
/// GPIO3, which is a GPIO after a reset (TRM v1.4 table 5.12-1), drive low.
#[test]
fn an_esp32_c3_built_by_name_runs_the_boot_rom_it_is_given() {
    let program: [u32; 4] = [
        0x6000_4537, // lui a0, 0x60004
        0x0080_0593, // li a1, 1 << 3
        0x02B5_2223, // sw a1, 0x24(a0), to GPIO_ENABLE_REG
        0x0000_006F, // j .
    ];
    let mut rom: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
    rom.resize(0x6_0000, 0);
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let pin = sim.net_add("GPIO3");
    let u1 = part("ESP32-C3FH4").unwrap().rails(rails).pad("GPIO3", pin).unwrap();
    u1.memory("rom", &rom).unwrap().build("U1", &mut sim).unwrap();
    assert_eq!(sim.nets().level(pin), Level::Floating);
    sim.run_until(Time::from_ms(1)).unwrap();
    assert_eq!(sim.nets().level(pin), Level::Low);

    let error = part("ESP32-C3FH4").unwrap().rails(rails).build("U2", &mut sim).unwrap_err();
    assert!(error.to_string().contains("its boot ROM's image is not given"), "{error}");

    let app = Segment { addr: 0x4200_0000, data: vec![0] };
    let u3 = part("ESP32-C3FH4").unwrap().rails(rails).memory("rom", &rom).unwrap();
    let error = u3.segments(&[app]).build("U3", &mut sim).unwrap_err();
    assert!(error.to_string().ends_with("its firmware is in the flash on the board"), "{error}");
}
