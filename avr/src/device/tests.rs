use microsim_asm::avr_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::Level;
use microsim_core::{Fault, FindingKind, PeripheralFault};

use super::*;
use crate::atmega48::{self, ATMEGA328P};
use crate::atmega328p::{self, FLASH_WORDS, PART, RAM_END, RAM_START, Standalone};
use crate::chip::Stop;
use crate::spm::Sections;
use crate::testing::{
    Board, build_for, crystal, crystal_for, elf_load_for, in_atmega328p, in_u1, label, step_to,
    without_self_programming,
};
use crate::{ComponentFault, adc, atmega168p, cpu, timer16};

/// The ATmega328P's chip file with one piece of text replaced.
fn altered(from: &str, to: &str) -> String {
    assert_eq!(ATMEGA328P.matches(from).count(), 1, "{from}");
    ATMEGA328P.replace(from, to)
}

/// The ATmega328P's description from an altered chip file.
fn chip(text: &str) -> Chip {
    atmega48::chip(text).unwrap_or_else(|error| panic!("{error}"))
}

/// Why a part of an altered ATmega328P cannot be built.
fn unsupported(text: &str, part: &str) -> String {
    match Device::new(&chip(text), part) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    }
}

fn peripheral<'a>(chip: &'a Chip, name: &str) -> &'a desc::Peripheral {
    chip.peripherals.iter().find(|p| p.name == name).unwrap()
}

#[test]
#[expect(clippy::too_many_lines, reason = "one match over the models")]
fn the_atmega328p_has_its_memories_and_every_model_where_the_model_has_it() {
    let device = atmega328p::device();
    assert_eq!((&device.name[..], &device.part[..]), ("ATmega328P", "ATmega328P-AU"));
    assert_eq!(device.flash_words as usize, FLASH_WORDS);
    assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    for planned in &device.models {
        match &planned.model {
            Model::Ac { .. } => panic!("the ATmega328P's comparator is the ADC's"),
            Model::Ccp { .. }
            | Model::Remap { .. }
            | Model::Tocpm { .. }
            | Model::TwiSlave { .. } => {
                panic!("the ATmega328P has no CCP")
            }
            Model::Portcr { .. } => panic!("the ATmega328P has no PORTCR"),
            Model::RamInterface { .. } => panic!("the ATmega328P has no RAM interface"),
            Model::Vlm { .. } => panic!("the ATmega328P has no VCC level monitor"),
            Model::Usi { .. } => panic!("the ATmega328P has no USI"),
            Model::Lin { .. } => panic!("the ATmega328P has no LIN controller"),
            Model::FastTimer { .. }
            | Model::Timer8 {
                kind: timer8::Kind::CompareOnly | timer8::Kind::AsynchronousOneUnit,
                ..
            } => {
                panic!("the ATmega328P has no such timer")
            }
            // Table 12-6: ADC is vector 22 and ANALOG COMP 24, counted from 1.
            // Table 14-6: ADC0 to ADC5 are PC0 to PC5. Section 1.1.9: ADC6 and
            // ADC7 have pins of their own. Table 14-9: AIN0 on PD6 and AIN1
            // on PD7.
            Model::Adc { layout, vector, kind, inputs, comparator, second, ain, aref, aco } => {
                assert_eq!(*second, None);
                assert_eq!((*aref, *aco), (None, None));
                assert_eq!((layout, *kind), (&Layout::default(), adc::Kind::Atmega48));
                let mut expected: Vec<_> =
                    (0..6).map(|bit| Some(SignalPin::Port(Pin { port: 'C', bit }))).collect();
                expected.extend([Some(SignalPin::Dedicated); 2]);
                assert_eq!((*vector, inputs), (21, &expected));
                let pd = |bit| Pin { port: 'D', bit };
                assert_eq!((*comparator, ain), (23, &vec![pd(6), pd(7)]));
            }
            // Table 14-9: T0 on PD4, OC0B on PD5 and OC0A on PD6.
            Model::Timer8 {
                layout, vectors, kind: timer8::Kind::Pwm, t, outputs, tosc, ..
            } => {
                assert_eq!(*tosc, None, "only Timer/Counter2 has TOSC1 and TOSC2");
                let expected = timer8::Vectors::as_on_the_atmega328p();
                assert_eq!((layout, vectors), (&Layout::default(), &expected));
                let pd = |bit| Some(Pin { port: 'D', bit });
                assert_eq!((*t, *outputs), (pd(4), [pd(6), pd(5)]));
            }
            // Table 12-6 has the vectors, and tables 14-3 and 14-9 OC2A on
            // PB3 and OC2B on PD3. Timer/Counter2 has no T pin. Table 14-3:
            // TOSC1 on PB6 and TOSC2 on PB7.
            Model::Timer8 {
                vectors, kind: timer8::Kind::Asynchronous, t, outputs, tosc, ..
            } => {
                assert_eq!((vectors.compa, vectors.compb, vectors.ovf), (7, Some(8), 9));
                let pin = |port, bit| Some(Pin { port, bit });
                assert_eq!((*t, *outputs), (None, [pin('B', 3), pin('D', 3)]));
                let pb = |bit| Pin { port: 'B', bit };
                assert_eq!(*tosc, Some([pb(6), pb(7)]));
            }
            // DS40002061B table 12-6 has the vectors, table 14-3 ICP1 on
            // PB0, OC1A on PB1 and OC1B on PB2, and table 14-9 T1 on PD5.
            Model::Timer16 { layout, vectors, channels, icp, t, outputs, .. } => {
                let expected = timer16::Vectors::as_on_the_atmega328p();
                assert_eq!((layout, vectors), (&Layout::default(), &expected));
                assert_eq!((*channels, *icp), (2, Pin { port: 'B', bit: 0 }));
                assert_eq!(*t, Some(Pin { port: 'D', bit: 5 }));
                let pb = |bit| Some(Pin { port: 'B', bit });
                assert_eq!(*outputs, [pb(1), pb(2), None]);
            }
            Model::Timer10 { .. } => panic!("the ATmega328P has no 10-bit timer"),
            Model::Timer8Or16 { .. } => panic!("the ATmega328P has no such timer"),
            Model::Usb { .. } => panic!("the ATmega328P has no USB controller"),
            Model::Xmem { .. } => panic!("the ATmega328P has no external memory interface"),
            // Table 12-6: SPI, STC is vector 18, counted from 1. Table 14-3:
            // SS, MOSI, MISO and SCK are PB2 to PB5.
            Model::Spi { layout, vector, ss, sck, mosi, miso, alternative } => {
                assert_eq!(*alternative, None);
                assert_eq!((layout, *vector), (&Layout::default(), 17));
                let pb = |bit| Pin { port: 'B', bit };
                assert_eq!([*ss, *mosi, *miso, *sck], [pb(2), pb(3), pb(4), pb(5)]);
            }
            // Table 12-6: TWI is vector 25, counted from 1. Table 14-6: SDA
            // and SCL are PC4 and PC5.
            // DS40002061B section 22.5.4 has no abort.
            Model::Twi { layout, vector, scl, sda, wake_aborts, high_speed } => {
                assert_eq!((layout, *vector), (&Layout::default(), 24));
                assert!(!wake_aborts && !high_speed);
                let pc = |bit| Pin { port: 'C', bit };
                assert_eq!([*sda, *scl], [pc(4), pc(5)]);
            }
            // DS40002061B table 12-6: WDT is vector 7, counted from 1.
            Model::Wdt { layout, kind, vector } => {
                assert_eq!(*kind, wdt::Kind::Single);
                assert_eq!((layout, *vector), (&Layout::default(), 6));
            }
            // Table 12-6: SPM_Ready is vector 26, counted from 1. Table 28-11:
            // pages of 64 words. Table 27-14: the RWW section ends at 0x37FF.
            // Section 27.8.7: SPM programs all six lock bits.
            Model::Spm { layout, flash } => {
                assert_eq!(layout, &Layout::default());
                assert_eq!((flash.page_words, flash.words), (64, 0x4000));
                let sections = Sections::Two { rww_words: 0x3800, lock_bits: 0x3F, vector: 25 };
                assert_eq!(flash.sections, sections);
            }
            Model::Usart {
                layout,
                vectors,
                start,
                txd,
                rxd,
                alternative,
                xck,
                flow,
                bit_access,
            } => {
                assert!(*bit_access);
                assert_eq!(*start, None);
                assert_eq!(*alternative, None);
                assert_eq!(*flow, None);
                assert_eq!((layout, vectors), (&Layout::default(), &usart::Vectors::default()));
                assert_eq!((*txd, *rxd), (Pin { port: 'D', bit: 1 }, Pin { port: 'D', bit: 0 }));
                assert_eq!(*xck, Pin { port: 'D', bit: 4 });
            }
            Model::System { layout, .. } | Model::Gpior { layout } => {
                assert_eq!(layout, &Layout::default());
            }
            // Section 17.4.1: TSM, PSRASY and PSRSYNC.
            Model::Gtccr { bits, .. } => assert_eq!(*bits, 0b1000_0011),
            Model::Eeprom { layout, vector, size, eear_bits } => {
                assert_eq!((layout, *vector, *size), (&Layout::default(), 22, 1024));
                assert_eq!(*eear_bits, 0x03FF);
            }
            Model::Exint { layout, vectors, int, pcint, .. } => {
                assert_eq!((layout, vectors), (&Layout::default(), &exint::Vectors::default()));
                let (int0, int1) = (Pin { port: 'D', bit: 2 }, Pin { port: 'D', bit: 3 });
                assert_eq!(int[..2], [Some(int0), Some(int1)]);
                assert!(int[2..].iter().all(Option::is_none));
                // PCINT0 to PCINT23, except PCINT15: port C has no PC7.
                let indices: Vec<u32> = pcint.iter().map(|&(index, _)| index).collect();
                assert_eq!(indices, (0..24).filter(|&index| index != 15).collect::<Vec<_>>());
                for (index, port) in [(0, 'B'), (8, 'C'), (16, 'D')] {
                    for bit in (0..8).filter(|&bit| index + bit != 15) {
                        let pin = pcint.iter().find(|&&(i, _)| i == index + bit).unwrap().1;
                        assert_eq!(pin, Pin { port, bit: bit as u8 }, "PCINT{}", index + bit);
                    }
                }
            }
        }
    }
    let names: Vec<_> = device.models.iter().map(|planned| &planned.name[..]).collect();
    let expected = [
        "EXINT", "EEPROM", "ADC", "TC0", "TC2", "TC1", "USART0", "SPI", "TWI", "WDT", "SYSTEM",
        "GPIOR", "SPM", "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// The names in faults are those of the datasheet's register summary
/// (DS40002061B section 36), which names both bytes of a wide register.
#[test]
fn io_registers_are_named_as_in_the_register_summary() {
    let device = atmega328p::device();
    for (addr, name) in [
        (0x23, Some("PINB")),
        (0x43, Some("GTCCR")),
        (0x5D, Some("SPL")),
        (0x5E, Some("SPH")),
        (0x84, Some("TCNT1L")),
        (0x85, Some("TCNT1H")),
        (0xC4, Some("UBRR0L")),
        (0xC5, Some("UBRR0H")),
        (0x20, None),
        (0xC3, None),
        (0x1F, None),
        (0x100, None),
    ] {
        assert_eq!(device.io_name(addr), name, "{addr:#x}");
    }
}

#[test]
fn the_atmega168p_has_half_the_memory() {
    let device = atmega168p::device();
    assert_eq!(device.name, "ATmega168P");
    assert_eq!((device.flash_words, device.ram_start, device.ram_end), (0x2000, 0x100, 0x4FF));
    let eeprom = device.models.iter().find_map(|planned| match planned.model {
        Model::Eeprom { size, .. } => Some(size),
        _ => None,
    });
    assert_eq!(eeprom, Some(512));
    let names: Vec<_> = device.models.iter().map(|planned| &planned.name[..]).collect();
    let expected = [
        "EXINT", "EEPROM", "ADC", "TC0", "TC2", "TC1", "USART0", "SPI", "TWI", "WDT", "SYSTEM",
        "GPIOR", "SPM", "GTCCR",
    ];
    assert_eq!(names, expected);
}

/// The pins of the three ports that the TQFP has, and ADC6 and ADC7, which are
/// pins of their own (DS40002061B section 1.1.9).
#[test]
fn the_atmega328p_has_the_pins_of_its_package() {
    let mcu = crystal(16_000_000).build().unwrap();
    let pins: Vec<&str> = mcu.pads().map(|(name, _)| name).collect();
    let mut expected = vec!["ADC6".to_owned(), "ADC7".to_owned()];
    for (port, bits) in [('B', 0..8), ('C', 0..7), ('D', 0..8)] {
        expected.extend(bits.map(|bit| format!("P{port}{bit}")));
    }
    let mut pins: Vec<String> = pins.into_iter().map(str::to_owned).collect();
    pins.sort();
    assert_eq!(pins, expected);
}

/// Every part of the ATmega328P in DS40002061B section 38.8 builds, and
/// each of its packages has every port pin.
#[test]
fn every_part_builds_with_every_port_pin() {
    for part in ["-AU", "-MMH", "-MU", "-PU", "-AN", "-MN", "-PN"] {
        let device = atmega328p::part(&format!("ATmega328P{part}")).unwrap();
        let pins: Vec<_> = device.ports.iter().map(|port| (port.letter, port.pins)).collect();
        assert_eq!(pins, [('B', 0xFF), ('C', 0x7F), ('D', 0xFF)], "{part}");
    }
    for part in ["ATmega168PV-10AU", "ATmega168PV-10MU", "ATmega168PV-10PU"] {
        assert_eq!(atmega168p::part(part).unwrap().part, part);
    }
}

#[test]
fn a_chip_is_built_for_one_of_its_parts() {
    assert_eq!(unsupported(ATMEGA328P, "ATmega328P-XX"), "ATmega328P has no part ATmega328P-XX");
}

/// The EEPROM model takes EEAR as a mask of the EEPROM's size, which has
/// to be a power of two, from address 0.
#[test]
fn an_eeprom_whose_size_is_not_a_power_of_two_is_unsupported() {
    let text = altered(
        "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x0400",
        "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x0300",
    );
    assert_eq!(unsupported(&text, PART), "EEPROM of 0x300 bytes from 0x0");
}

/// OSCCAL takes every value of its bits, so its curve covers them.
#[test]
fn a_curve_that_does_not_cover_osccal_is_unsupported() {
    let why = "rc_by_osccal, which has to give a frequency from 0 to 0xff, by rising values";
    let covers = |curve: &[(u8, u64)]| check_rc_by_osccal(curve, 0xFF);
    for curve in [&[(0, 1), (127, 2)][..], &[(1, 1), (255, 2)], &[(0, 1), (0, 1), (255, 2)]] {
        assert_eq!(covers(curve), Err(Error::Unsupported(why.into())), "{curve:?}");
    }
    assert_eq!(covers(&[(0, 0), (255, 2)]), Err(Error::Unsupported(why.into())));
    assert_eq!(covers(&[(0, 1), (255, 2)]), Ok(()));
    assert_eq!(covers(&[]), Ok(()));
}

/// An EEPROM larger than EEAR addresses is unsupported: the ATmega328P's
/// EEAR has ten bits, DS40002061B section 8.6.1, too few for 4 kB.
#[test]
fn an_eeprom_larger_than_eear_addresses_is_unsupported() {
    let text = altered(
        "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x0400",
        "eeprom = { space = \"eeprom\", start = 0x0000, size = 0x1000",
    );
    assert_eq!(unsupported(&text, PART), "EEAR has the bits 0x3ff, too few for 4096 bytes");
}

/// A program runs on the ATmega168P with its own memory bounds, which on
/// the ATmega328P are well inside memory.
#[test]
fn a_program_on_the_atmega168p_ends_where_its_memory_does() {
    let program = avr_asm!(
        "
            ldi r16, 0x5A
            sts 0x04FF, r16
            lds r17, 0x04FF
            sts 0x0500, r16
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal_for(atmega168p::device(), 16_000_000), program);
    assert_eq!(mcu.cpu.sp, 0x04FF, "the stack starts at the end of SRAM");
    let fault = in_u1("ATmega168P-20AU", ComponentFault::BadDataAddress { addr: 0x0500 });
    assert_eq!(mcu.run(100), Err(fault));
    assert_eq!(mcu.cpu.r[17], 0x5A);
    assert_eq!(mcu.mem.flash_load(0x3FFF, &[0]), Ok(()));
    assert!(mcu.mem.flash_load(0x4000, &[0]).is_err(), "16 KiB of flash");

    let mut mcu = elf_load_for(crystal_for(atmega328p::device(), 16_000_000), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
}

/// A device that has a model's registers somewhere else gets the same
/// behaviour there. This one has OCR0A and OCR0B swapped.
#[test]
fn a_model_works_where_the_device_has_its_registers() {
    let text = altered("OCR0A = 0x47\nOCR0B = 0x48", "OCR0A = 0x48\nOCR0B = 0x47");
    let device: &'static Device = Box::leak(Box::new(Device::new(&chip(&text), PART).unwrap()));
    // CTC mode with OCR0A, the top, at 9, and OCR0B out of reach.
    let program = avr_asm!(
        "
            ldi r16, 9
            sts 0x48, r16           ; OCR0A on this device
            ldi r16, 200
            sts 0x47, r16           ; OCR0B on this device
            ldi r16, 0x02
            sts 0x44, r16           ; TCCR0A: CTC
            ldi r16, 0x01
            sts 0x45, r16           ; TCCR0B: clk/1
            .rept 20
            nop
            .endr
            lds r20, 0x35           ; TIFR0
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal_for(device, 16_000_000), program);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20] & 0b110, timer8::OCFA, "OCR0A matched, OCR0B did not");

    // The same program on the ATmega328P sets the top to 200 instead.
    let mut mcu = elf_load_for(crystal_for(atmega328p::device(), 16_000_000), program);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20] & 0b110, timer8::OCFB);
}

#[test]
fn a_model_needs_every_register_it_claims() {
    let chip = chip(ATMEGA328P);
    let mut planner = Planner::new(&chip, PART).unwrap();
    let registers = [ModelledRegister { name: "OCR0C", bytes: &[0x49], reset: Some(0) }];
    let Err(Error::Unsupported(why)) = planner.layout(peripheral(&chip, "TC0"), "TC0", &registers)
    else {
        panic!("claimed a register the description does not have");
    };
    assert_eq!(why, "TC0 has no register OCR0C");
}

#[test]
fn a_model_needs_its_registers_as_wide_as_it_has_them() {
    let chip = chip(ATMEGA328P);
    let mut planner = Planner::new(&chip, PART).unwrap();
    let registers = [ModelledRegister { name: "UBRR0", bytes: &[0xC4], reset: Some(0) }];
    let usart = peripheral(&chip, "USART0");
    let Err(Error::Unsupported(why)) = planner.layout(usart, "USART0", &registers) else {
        panic!("claimed a register of two bytes as one");
    };
    assert_eq!(why, "UBRR0 of USART0: 2 bytes in the description, 1 byte in our model");
}

#[test]
fn a_model_needs_its_vectors() {
    let chip = chip(ATMEGA328P);
    let planner = Planner::new(&chip, PART).unwrap();
    let tc0 = peripheral(&chip, "TC0");
    assert_eq!(planner.vector(tc0, "OVF"), Ok(16));
    assert_eq!(
        planner.vector(tc0, "OVERFLOW"),
        Err(Error::Unsupported("TC0 has no interrupt OVERFLOW".into()))
    );
}

#[test]
fn a_signal_needs_a_port_pin() {
    let text = altered("PD3 = { functions = [\"EXINT.INT1\", ", "PD3 = { functions = [");
    let text = text.replacen("[\"ADC.ADC6\"]", "[\"ADC.ADC6\", \"EXINT.INT1\"]", 1);
    assert_eq!(unsupported(&text, PART), "EXINT's INT1 is on ADC6, not a port pin");
}

#[test]
fn an_external_interrupt_with_a_vector_needs_a_pin() {
    let text = altered("PD3 = { functions = [\"EXINT.INT1\", ", "PD3 = { functions = [");
    assert_eq!(unsupported(&text, PART), "EXINT has a vector for INT1, but no pin");
}

#[test]
fn an_external_interrupt_with_a_pin_needs_a_vector() {
    let text = altered("\"EXINT.INT1\"", "\"EXINT.INT2\"");
    assert_eq!(unsupported(&text, PART), "EXINT has a pin for INT2, but no vector");
}

#[test]
fn a_pin_change_interrupt_needs_the_vector_of_its_group() {
    let text = altered("\"EXINT.PCINT14\"", "\"EXINT.PCINT24\"");
    assert_eq!(unsupported(&text, PART), "EXINT has PCINT24, but no vector PCINT3");
}

/// The clock sources come from the description, which has to give all of
/// them by names the models know, with what each source needs.
#[test]
fn a_chip_needs_its_clock_sources_described() {
    let clocks = &ATMEGA328P[ATMEGA328P.find("[core.avr.clocks]").unwrap()..];
    let clocks = &clocks[..clocks.find("\n\n").unwrap() + 2];
    let text = altered(clocks, "");
    assert_eq!(unsupported(&text, PART), "ATmega328P's core does not describe its clock sources");

    let text = altered("  \"rc_128k\",\n", "");
    assert_eq!(unsupported(&text, PART), "CKSEL selects from 15 clock sources");
    let text = altered("\"rc_128k\"", "\"rc_1m\"");
    assert_eq!(unsupported(&text, PART), "a clock source rc_1m");

    let text = altered("full_swing_crystal_hz = [400_000, 20_000_000]\n", "");
    assert_eq!(
        unsupported(&text, PART),
        "CKSEL selects the full swing crystal oscillator, without full_swing_crystal_hz"
    );
    let text = ATMEGA328P.replace("\"low_frequency_crystal\"", "\"reserved\"");
    assert_eq!(
        unsupported(&text, PART),
        "low_frequency_crystal_ck, where CKSEL selects no low-frequency crystal oscillator"
    );
}

#[test]
fn a_chip_needs_the_instruction_set_the_cpu_core_runs() {
    let text = altered("instruction_set = \"AVRe+\"", "instruction_set = \"AVRxt\"");
    let why = unsupported(&text, PART);
    let expected = "ATmega328P runs AVRxt, where the CPU cores run AVRe, AVRe+";
    assert!(why.starts_with(expected), "{why}");
}

/// DS40002061B section 7.5.1: the stack pointer starts at RAMEND, which the
/// CPU core sets it to.
#[test]
fn the_stack_pointer_has_to_reset_to_the_end_of_sram() {
    let text = altered("reset = { SP = 0x08FF }", "reset = { SP = 0x07FF }");
    let why = unsupported(&text, PART);
    assert!(
        why.starts_with("SP resets to") && why.ends_with("not the end of SRAM, 0x8ff"),
        "{why}"
    );
}

/// A model takes only what the description has checked against the
/// datasheet.
#[test]
fn a_model_takes_only_what_is_checked() {
    let part = "ATmega328P-AU = { package = \"32A\", checked = true }";
    let text = altered(part, &part.replace("true", "false"));
    assert_eq!(unsupported(&text, PART), "part ATmega328P-AU is not checked");

    let memory = "size = 0x0400, checked = true";
    let text = altered(memory, &memory.replace("true", "false"));
    assert_eq!(unsupported(&text, PART), "memory eeprom is not checked");

    let pad = "PD1 = { functions = [\"USART0.TXD\", \"EXINT.PCINT17\"], checked = true }";
    let text = altered(pad, &pad.replace("true", "false"));
    assert_eq!(unsupported(&text, PART), "pad PD1 is not checked");

    let tc0 = "bit = 5, off_when = 1, reset = true }\nchecked = true";
    let text = altered(tc0, &tc0.replace("checked = true", "checked = false"));
    assert_eq!(unsupported(&text, PART), "TC0.TIFR0 is not checked");
}

#[test]
fn two_models_cannot_claim_one_register() {
    let chip = chip(ATMEGA328P);
    let mut planner = Planner::new(&chip, PART).unwrap();
    let tc0 = peripheral(&chip, "TC0");
    planner.layout(tc0, "TC0", timer8::Kind::Pwm.registers()).unwrap();
    let Err(Error::Unsupported(why)) =
        planner.layout(tc0, "another", timer8::Kind::Pwm.registers())
    else {
        panic!("claimed twice");
    };
    assert_eq!(why, "both TC0 and another claim TIFR0 at 0x35");
}

/// Check that each byte of a register a model has reads right after reset
/// as the description says, in the bits it defines, or faults where some
/// of them are undefined. X points at the byte.
/// Check that every modelled register reads through the CPU as the
/// description says it resets, on a chip that `prepare` has had its way
/// with first.
fn reads_as_described_after_reset(
    chip: &Chip,
    device: &'static Device,
    prepare: impl Fn(&mut Standalone),
) {
    let ports = device.ports.iter().flat_map(|port| [port.pinx + 1, port.pinx + 2]);
    let models = device.models.iter().flat_map(|planned| planned.addresses.iter().copied());
    let core = AVRE.registers.iter().flat_map(|register| register.bytes.iter().copied());
    let shared = chip.shared.iter().map(|shared| (&shared.register.name, &shared.register));
    let registers: Vec<(&String, &desc::Register)> = chip
        .peripherals
        .iter()
        .flat_map(|peripheral| peripheral.registers.iter().map(move |r| (&peripheral.name, r)))
        .chain(shared)
        .collect();
    let program = avr_asm!(
        "
            ld r16, X
        done:
            rjmp done
        "
    );
    for address in ports.chain(models).chain(core) {
        let (peripheral, register) = registers
            .iter()
            .find(|(_, r)| (r.address..r.address + r.size / 8).contains(&u32::from(address)))
            .unwrap();
        let shift = 8 * (u32::from(address) - register.address);
        let defined = (register.reset.defined >> shift) as u8;
        let expected = (register.reset.value >> shift) as u8 & defined;
        let mut mcu = elf_load_for(rc(device), program);
        prepare(&mut mcu);
        [mcu.cpu.r[26], mcu.cpu.r[27]] = address.to_le_bytes();
        let name = format!("{peripheral}.{} at {address:#x}", register.name);
        match mcu.run(100) {
            Ok(Stop::Halted) => assert_eq!(mcu.cpu.r[16] & defined, expected, "{name}"),
            // A model may refuse to read a value the datasheet leaves
            // undefined.
            Err(Fault::Component {
                fault:
                    ComponentFault::Peripheral {
                        peripheral: by,
                        fault: PeripheralFault::Undefined { .. },
                    },
                ..
            }) if defined != 0xFF && by == **peripheral => {}
            other => panic!("{name}: {other:?}"),
        }
    }
}

/// A `device` on its internal RC oscillator, undivided, which leaves every pin
/// of port B to the port. It runs its first instruction at power-on, and has
/// a calibration byte, so that OSCCAL reads.
fn rc(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up().calibration(0x80)
}

/// The description gives each register's value after reset from the
/// datasheets, DS40002061B and DS40002065A, in the sections its kinds cite.
#[test]
fn every_modelled_register_reads_as_the_datasheet_resets_it() {
    reads_as_described_after_reset(&atmega48::atmega328p().unwrap(), atmega328p::device(), |_| {});
    reads_as_described_after_reset(&atmega48::atmega168p().unwrap(), atmega168p::device(), |_| {});
}

/// Change every modelled register that takes a write, the first of a few
/// values that it takes, and let the chip run with them. That leaves the
/// SPI a master with no byte sent yet, whose MOSI no document gives a level,
/// and the pin change interrupt reads it. PUD turns the pull-ups off, so other
/// pins float. The power reduction registers would stop the clocks of what it
/// turned on, and GTCCR would halt the timers.
fn every_register_change(mcu: &mut Standalone, device: &Device) {
    mcu.sim.allow(FindingKind::UnknownInput);
    mcu.sim.allow(FindingKind::FloatingInput);
    let ports = device.ports.iter().flat_map(|port| [port.pinx + 1, port.pinx + 2]);
    let models = device.models.iter().flat_map(|planned| planned.addresses.iter().copied());
    let stops = [power::PRR0, power::PRR1, 0x43];
    for address in ports.chain(models).filter(|address| !stops.contains(address)) {
        for value in [0xFF, 0x0F, 0x01] {
            if mcu.write(u32::from(address), Size::Byte, value).is_ok() {
                break;
            }
        }
    }
    mcu.run(1_000).unwrap();
}

/// DS40002061B section 11.1: "During reset, all I/O Registers are set to
/// their initial values". So is the stack pointer, and every port pin is
/// let go, as the ports' registers say. PC6 is the RESET pin, which its
/// pull-up holds high (figure 11-1).
#[test]
fn every_modelled_register_reads_as_the_datasheet_resets_it_after_a_reset() {
    for (chip, device) in [
        (atmega48::atmega328p().unwrap(), atmega328p::device()),
        (atmega48::atmega168p().unwrap(), atmega168p::device()),
    ] {
        reads_as_described_after_reset(&chip, device, |mcu| {
            every_register_change(mcu, device);
            assert_eq!(mcu.reset(Reset::External), Ok(()));
        });
        let mut mcu = elf_load_for(rc(device), avr_asm!("rjmp .-2"));
        every_register_change(&mut mcu, device);
        assert_eq!(mcu.reset(Reset::External), Ok(()));
        let pins: Vec<_> = mcu.pads().map(|(name, net)| (name.to_owned(), net)).collect();
        for (name, net) in pins {
            let level = if name == "PC6" { Level::High } else { Level::Floating };
            assert_eq!(mcu.nets().level(net), level, "{} {name}", device.name);
        }
    }
}

#[test]
fn a_register_has_to_reset_as_its_model_does_in_the_bits_described() {
    let usart = "at = { UCSR0A = 0xC0,";
    let reset = |value: &str| altered(usart, &format!("reset = {{ {value} }}\n{usart}"));
    assert_eq!(
        unsupported(&reset("UCSR0C = 0x00"), PART),
        "USART0.UCSR0C resets to 0x00, but its model to 0x06"
    );
    assert_eq!(
        unsupported(&reset("UBRR0 = 0x0001"), PART),
        "USART0.UBRR0 resets to 0x0001, but its model to 0x0000"
    );
    let undefined = reset("UCSR0C = \"0b0000_0XX0\"");
    assert!(Device::new(&chip(&undefined), PART).is_ok());
}

#[test]
fn a_port_has_to_reset_as_its_model_does() {
    let port = "at = { PINB = 0x23, DDRB = 0x24, PORTB = 0x25 }";
    let text = altered(port, &format!("{port}\nreset = {{ DDRB = 0x01 }}"));
    assert_eq!(unsupported(&text, PART), "PORTB.DDRB resets to 0x01, but its model to 0x00");
}

#[test]
fn the_status_register_has_to_reset_as_the_cpu_core_does() {
    let text = altered("reset = { SP = 0x08FF }", "reset = { SP = 0x08FF, SREG = 0x80 }");
    assert_eq!(unsupported(&text, PART), "CPU.SREG resets to 0x80, but its model to 0x00");
}

/// The boot loader section has a size for each value of BOOTSZ, each in the
/// flash.
#[test]
fn a_chip_needs_a_boot_size_in_flash_for_each_bootsz() {
    let boot = "boot_words = [2048, 1024, 512, 256]";
    let text = altered(boot, "boot_words = [2048, 1024, 512]");
    assert_eq!(unsupported(&text, PART), "ATmega328P has 3 boot sizes, not one for each BOOTSZ");
    let text = altered(boot, "boot_words = [32768, 1024, 512, 256]");
    assert_eq!(unsupported(&text, PART), "a boot section of 32768 words, in flash of 16384");
}

/// The boot sizes and the fuses BOOTRST and BOOTSZ come together or not at all.
#[test]
fn a_boot_section_has_both_its_fuses_and_its_sizes() {
    let text = altered(r#", BOOTSZ = "2:1", BOOTRST = 0"#, "");
    assert_eq!(
        unsupported(&text, PART),
        "ATmega328P has boot sizes, but no fuses BOOTRST and BOOTSZ"
    );
    let text = altered(", BOOTRST = 0", "");
    let one = "ATmega328P has one of BOOTRST and BOOTSZ without the other";
    assert_eq!(unsupported(&text, PART), one);
    let text = altered("boot_words = [2048, 1024, 512, 256]\n", "");
    assert_eq!(unsupported(&text, PART), "ATmega328P has 0 boot sizes, not one for each BOOTSZ");
}

#[test]
fn a_chip_takes_only_checked_lock_bits() {
    let lock = "LB = \"1:0\" }\nchecked = true";
    let text = altered(lock, "LB = \"1:0\" }");
    assert_eq!(unsupported(&text, PART), "lock LOCKBIT is not checked");
}

#[test]
fn a_device_has_the_signature_and_boot_sizes_its_description_gives() {
    let device = atmega328p::device();
    assert_eq!(device.signature, [0x1E, 0x95, 0x0F]);
    assert_eq!(device.boot_words, [2048, 1024, 512, 256]);
    assert_eq!(device.locks.len(), 1);
}

/// A part that is shipped with fuses and lock bits of its own has them, and
/// the chip's other parts keep the chip's.
#[test]
fn a_part_is_shipped_with_its_own_fuses_and_lock_bits() {
    let text = altered(
        "ATmega328P-PU = { package = \"28P3\", checked = true }",
        "ATmega328P-PU = { package = \"28P3\", fuses = { LOW = 0xFF }, locks = { LOCKBIT = 0xEC }, \
         checked = true }",
    );
    let chip = chip(&text);
    let own: &'static Device = Box::leak(Box::new(Device::new(&chip, "ATmega328P-PU").unwrap()));
    let shipped =
        |device: &Device| device.fuses.iter().map(|byte| byte.shipped).collect::<Vec<_>>();
    assert_eq!(shipped(own), [0xFF, 0xD9, 0xFF]);
    assert_eq!(own.locks[0].shipped, 0xEC);
    assert_eq!(crate::chip::Config::new(own).fuse_value("CKSEL"), 0b1111);
    let other = Device::new(&chip, PART).unwrap();
    assert_eq!(shipped(&other), [0x62, 0xD9, 0xFF]);
    assert_eq!(other.locks[0].shipped, 0xFF);
}

/// The ATmega32U4's chip file with one piece of text replaced, and why it
/// is not built.
fn atmega32u4_unsupported(from: &str, to: &str) -> String {
    use crate::atmega16u4::{self, ATMEGA32U4};
    assert_eq!(ATMEGA32U4.matches(from).count(), 1, "{from}");
    let chip = atmega16u4::chip(&ATMEGA32U4.replace(from, to)).unwrap();
    match Device::new(&chip, crate::atmega32u4::PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    }
}

/// The chip passes interrupt requests as one bit a vector, of 64.
#[test]
fn a_modelled_interrupt_has_a_vector_below_64() {
    let why = atmega32u4_unsupported("RX = 26, UDRE = 27, TX = 28", "RX = 66, UDRE = 27, TX = 28");
    assert_eq!(why, "USART1's RX is vector 65, past the chip's 64");
}

/// RSTDISBL gives a port the pin that carries RESET. It means nothing
/// where RESET is a pin of its own.
#[test]
fn rstdisbl_goes_with_a_reset_on_a_port_pin() {
    let text = altered("RSTDISBL = 7, ", "");
    assert_eq!(unsupported(&text, PART), "RESET is on a port pin, but there is no fuse RSTDISBL");
    let why = atmega32u4_unsupported("HWBE = 3, ", "RSTDISBL = 7, HWBE = 3, ");
    assert_eq!(why, "there is a fuse RSTDISBL, but RESET is a pin of its own");
}

/// Atmel-7766J section 27.5.3: HWBE lets the HWB pin choose the boot loader.
/// One goes with the other.
#[test]
fn hwbe_goes_with_a_pin_that_carries_hwb() {
    let why = atmega32u4_unsupported("HWBE = 3, ", "");
    assert_eq!(why, "HWB is on PE2, but there is no fuse HWBE");
    let why = atmega32u4_unsupported(r#"PE2 = { functions = ["HWB"]"#, "PE2 = { functions = []");
    assert_eq!(why, "there is a fuse HWBE, but no pin carries HWB");
}

/// The HWB pin is the one that carries the chip's HWB signal.
#[test]
fn the_atmega32u4s_hwb_is_pe2() {
    assert_eq!(crate::atmega32u4::device().hwb, Some(Pin { port: 'E', bit: 2 }));
}

/// Atmel-7766J section 26.5.1: the JTAGEN fuse enables the JTAG interface.
/// One goes with the other.
#[test]
fn jtagen_goes_with_a_jtag_interface() {
    let why = atmega32u4_unsupported("JTAGEN = 6, ", "");
    assert_eq!(why, "there is a JTAG interface, but no fuse JTAGEN");
    use crate::atmega16u4::{self, ATMEGA32U4};
    let jtag = "[peripheral.JTAG]\nkind = \"jtag\"\nat = { OCDR = 0x51 }\nchecked = true\n";
    assert_eq!(ATMEGA32U4.matches(jtag).count(), 1);
    let mut without = ATMEGA32U4.replace(jtag, "");
    for signal in ["TCK", "TMS", "TDO", "TDI"] {
        without = without.replace(&format!("\"JTAG.{signal}\", "), "");
    }
    let chip = atmega16u4::chip(&without).unwrap();
    let why = match Device::new(&chip, crate::atmega32u4::PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    };
    assert_eq!(why, "there is a fuse JTAGEN, but no JTAG interface");
}

/// Atmel-7766J table 10-13: the JTAG interface's pins are PF4 to PF7.
#[test]
fn the_atmega32u4s_jtag_interface_is_on_pf4_to_pf7() {
    let pin = |bit| Pin { port: 'F', bit };
    let expected = JtagPins { tck: pin(4), tms: pin(5), tdo: pin(6), tdi: pin(7) };
    assert_eq!(crate::atmega32u4::device().jtag, Some(expected));
}

/// The ports read their pins with the thresholds of the chip file, by
/// supply. A chip with ports must give them, and checked.
#[test]
fn the_ports_take_the_input_thresholds_of_the_chip_file() {
    let thresholds: Vec<_> = atmega328p::device()
        .thresholds
        .iter()
        .map(|(vcc, t)| (*vcc, t.low.of_supply, t.high.of_supply))
        .collect();
    assert_eq!(thresholds, [(1.8, 0.2, 0.7), (2.4, 0.3, 0.6)]);
    let start = ATMEGA328P.find("[[thresholds]]").unwrap();
    let text = &ATMEGA328P[..start];
    assert_eq!(unsupported(text, PART), "ATmega328P has ports, but gives no input thresholds");
    let text = altered("of_vcc = 0.6 }\nchecked = true", "of_vcc = 0.6 }");
    assert_eq!(unsupported(&text, PART), "ATmega328P's thresholds from 2.4 V are not checked");
}

/// The RESET pin reads with the thresholds the chip file gives for RESET. A
/// chip with a RESET pin must give them, and checked.
#[test]
fn the_reset_pin_takes_the_thresholds_of_reset_in_the_chip_file() {
    let thresholds: Vec<_> = atmega328p::device()
        .reset_thresholds
        .iter()
        .map(|(vcc, t)| (*vcc, t.low.of_supply, t.high.of_supply))
        .collect();
    assert_eq!(thresholds, [(1.8, 0.1, 0.9)]);
    let start = ATMEGA328P.find("[[signal_thresholds.RESET]]").unwrap();
    let text = &ATMEGA328P[..start];
    let message = "ATmega328P has a RESET pin, but gives no thresholds for it";
    assert_eq!(unsupported(text, PART), message);
    let text = altered("of_vcc = 0.9 }\nchecked = true", "of_vcc = 0.9 }");
    let message = "ATmega328P's thresholds of RESET from 1.8 V are not checked";
    assert_eq!(unsupported(&text, PART), message);
}

// ---- the program counter's width and EIND ----

/// XTAL1 as the input of a clock has thresholds of its own.
///
/// DS40002061B table 30-1: VIL1 is 0.1 VCC, and VIH1 0.8 VCC, and 0.7 VCC from
/// a VCC of 2.4 V. DS40002211A section 31.1 has the same. Atmel-7766J table
/// 29-1 and Atmel-7799E section 26.2 give 0.1 and 0.7 VCC from 2.7 V.
#[test]
fn xtal1_has_the_thresholds_of_a_clock_input() {
    let thresholds = |device: &Device| -> Vec<_> {
        let of_supply = |(vcc, t): &(f64, Thresholds)| (*vcc, t.low.of_supply, t.high.of_supply);
        device.xtal1_thresholds.iter().map(of_supply).collect()
    };
    for device in [atmega328p::device(), crate::atmega2560::device()] {
        assert_eq!(thresholds(device), [(1.8, 0.1, 0.8), (2.4, 0.1, 0.7)], "{}", device.name);
    }
    for device in [crate::atmega32u4::device(), crate::atmega16u2::device()] {
        assert_eq!(thresholds(device), [(2.7, 0.1, 0.7)], "{}", device.name);
    }
}

#[test]
fn a_chip_without_thresholds_for_xtal1_is_refused() {
    let text =
        ATMEGA328P.replace("signal_thresholds.\"CPU.XTAL1\"", "signal_thresholds.\"TC2.TOSC1\"");
    assert_eq!(unsupported(&text, PART), "ATmega328P gives no thresholds for XTAL1");
}

/// The ATmega328P's flash, and the ATmega2560's (DS40002211A section 8.1),
/// as the chip file gives them.
const FLASH_32K: &str = "flash = { space = \"prog\", start = 0x0000, size = 0x8000,";
const FLASH_256K: &str = "flash = { space = \"prog\", start = 0x0000, size = 0x40000,";

/// The ATmega328P's chip file `text` with `registers` added to its CPU,
/// each by its name and address.
fn with_core_registers(text: &str, registers: &[(&str, u16)]) -> Chip {
    let mut kind = include_str!("../../chips/atmega48/cpu.toml").to_owned();
    let mut text = text.to_owned();
    let sreg = "SREG = { reset = 0x00, checked = true }";
    assert_eq!(kind.matches(sreg).count(), 1);
    for (name, address) in registers {
        kind = kind.replace(sreg, &format!("{name} = {{ reset = 0x00, checked = true }}\n{sreg}"));
        text = text.replace("SP = 0x5D\n", &format!("{name} = {address:#X}\nSP = 0x5D\n"));
    }
    atmega48::chip_with_kind("cpu", &kind, &text).unwrap_or_else(|error| panic!("{error}"))
}

/// The ATmega328P's chip file `text` with EIND in its CPU.
fn with_eind(text: &str) -> Chip {
    with_core_registers(text, &[("EIND", 0x5C)])
}

/// The ATmega328P's chip file `text` with RAMPZ in its CPU.
fn with_rampz(text: &str) -> Chip {
    with_core_registers(text, &[("RAMPZ", 0x5B)])
}

/// A chip with more than 128 kB of flash moves its program counter as three
/// bytes. One with 128 kB still has a 16-bit program counter.
///
/// DS40002198B section 6.32: devices with a 16-bit PC have "128 KB program
/// memory maximum". DS40002211A section 7.6: two bytes on the ATmega1280,
/// which has 128 kB, and three on the ATmega2560, which has 256 kB.
#[test]
fn a_chip_with_more_than_128_kb_of_flash_has_a_three_byte_program_counter() {
    assert!(!atmega328p::device().three_byte_pc());
    let flash_128k = FLASH_32K.replace("0x8000", "0x20000");
    let device = Device::new(&chip(&altered(FLASH_32K, &flash_128k)), PART).unwrap();
    assert!(!device.three_byte_pc());
    let device = Device::new(&chip(&altered(FLASH_32K, FLASH_256K)), PART).unwrap();
    assert!((device.three_byte_pc(), device.eind_mask) == (true, 0), "no EIND without one");
}

/// EIND has the bits that reach the flash: EIND0 for 256 kB.
///
/// DS40002211A section 7.6.2: "The actual number of bits is implementation
/// dependent." Chapter 33 gives the ATmega2560 EIND0 only.
#[test]
fn eind_has_the_bits_that_reach_the_flash() {
    let device = Device::new(&with_eind(&altered(FLASH_32K, FLASH_256K)), PART).unwrap();
    assert_eq!(device.eind_mask, 0x01);
}

/// A chip that reaches its flash with a 16-bit program counter has no use
/// for EIND, which the model then refuses.
#[test]
fn eind_needs_a_three_byte_program_counter() {
    let why = match Device::new(&with_eind(ATMEGA328P), PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    };
    assert_eq!(why, "EIND on a chip with a 16-bit program counter");
}

/// EIND has to reset to 0, as the core resets it. DS40002211A section 7.6.2.
#[test]
fn eind_has_to_reset_to_zero() {
    let text = altered(FLASH_32K, FLASH_256K)
        .replace("reset = { SP = 0x08FF }", "reset = { SP = 0x08FF, EIND = 0x01 }");
    let why = match Device::new(&with_eind(&text), PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    };
    assert!(why.contains("EIND resets to 0x01"), "{why}");
}

/// A chip whose description has EIND reads and writes it in its core,
/// in the bits that exist. DS40002211A section 7.6.2.
#[test]
fn a_chip_with_eind_has_it_in_its_core() {
    let chip = with_eind(&altered(FLASH_32K, FLASH_256K));
    let device: &'static Device = Box::leak(Box::new(Device::new(&chip, PART).unwrap()));
    let program = avr_asm!(
        "
            in r17, 0x3C        ; EIND
            ldi r16, 0xFF
            out 0x3C, r16
            in r18, 0x3C
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal_for(device, 16_000_000), program);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18]), (0x00, 0x01));
}

/// An interrupt that wakes a chip with a three-byte program counter takes
/// five cycles to respond, and five more to wake.
///
/// DS40002211A section 7.8.1: "The interrupt execution response for all the
/// enabled AVR interrupts is five clock cycles minimum ... If an interrupt
/// occurs when the MCU is in sleep mode, the interrupt execution response
/// time is increased by five clock cycles."
#[test]
fn an_interrupt_that_wakes_a_chip_with_a_three_byte_pc_takes_five_cycles_more() {
    let chip = with_eind(&altered(FLASH_32K, FLASH_256K));
    let device: &'static Device = Box::leak(Box::new(Device::new(&chip, PART).unwrap()));
    let elf = avr_asm!(
        "
            jmp main
            .org 4 * TIMER0_OVF_vect_num, 0xff
        ovf_vector:
            jmp overflow
            .org _VECTORS_SIZE, 0xff
        overflow:
            reti
        main:
            ldi r16, (1 << CS02) | (1 << CS00)  ; clk/1024
            out TCCR0B, r16
            ldi r16, 1
            sts TIMSK0, r16         ; the overflow interrupt
            out SMCR, r16           ; idle mode, sleep enabled
            sei
            sleep
            inc r21
            cli
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal_for(device, 16_000_000), elf);
    // The timer overflows at 256 * 1024, visible a cycle later. Of the
    // response's five cycles, the CPU sees four after that (`chip::UNSEEN`),
    // and waking takes the five again and a cycle more (`Cpu::perform`).
    step_to(&mut mcu, label(elf, "ovf_vector"));
    assert_eq!(mcu.cycles(), 256 * 1024 + 1 + 4 + 6);
    assert_eq!(mcu.cpu.sp, device.ram_end - 3, "three bytes on the stack");
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!((mcu.cpu.r[21], mcu.cpu.sp), (1, device.ram_end), "RETI popped all three");
}

/// RAMPZ has the bits that reach the flash: RAMPZ0 for 128 kB, and RAMPZ1
/// and RAMPZ0 for 256 kB.
///
/// DS40002211A section 7.6.1: "The actual number of bits is implementation
/// dependent." Chapter 33 gives the family RAMPZ1 and RAMPZ0.
#[test]
fn rampz_has_the_bits_that_reach_the_flash() {
    let device = Device::new(&with_rampz(&altered(FLASH_32K, FLASH_256K)), PART).unwrap();
    assert_eq!(device.rampz_mask, 0x03);
    let flash_128k = FLASH_32K.replace("0x8000", "0x20000");
    let device = Device::new(&with_rampz(&altered(FLASH_32K, &flash_128k)), PART).unwrap();
    assert_eq!(device.rampz_mask, 0x01);
    assert_eq!(atmega328p::device().rampz_mask, 0, "no RAMPZ without one");
}

/// On a chip whose flash Z reaches on its own, RAMPZ is left to no model,
/// and the core has no ELPM.
///
/// Atmel-7766J section 27.6: "the RAMPZ register is only implemented when
/// the program space is larger than 64KB". Section 4.6.1 gives the 32 kB
/// ATmega32U4 RAMPZ all the same (see `rampz_plan`).
#[test]
fn rampz_is_left_unmodelled_where_z_reaches_the_flash() {
    let device = Device::new(&with_rampz(ATMEGA328P), PART).unwrap();
    assert_eq!(device.rampz_mask, 0);
    assert!(device.models.iter().all(|planned| !planned.addresses.contains(&cpu::RAMPZ)));
    assert_eq!(crate::atmega32u4::device().rampz_mask, 0);
}

/// A chip whose description has RAMPZ reads and writes it in its core, in
/// the bits that exist, and reads flash above 64 kB with ELPM.
///
/// DS40002211A section 7.6.1, and DS40002198B section 6.53.
#[test]
fn a_chip_with_rampz_has_it_in_its_core() {
    let chip = with_rampz(&altered(FLASH_32K, FLASH_256K));
    let device: &'static Device = Box::leak(Box::new(Device::new(&chip, PART).unwrap()));
    let program = avr_asm!(
        "
            in r17, 0x3B        ; RAMPZ
            ldi r16, 0xFF
            out 0x3B, r16
            in r18, 0x3B
            ldi r30, 0x00
            ldi r31, 0x00
            elpm r19, Z         ; byte 0x30000
        done:
            rjmp done
        "
    );
    let mut mcu = elf_load_for(crystal_for(device, 16_000_000), program);
    mcu.mem.flash_load(0x3_0000, &[0x5A]).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[17], mcu.cpu.r[18], mcu.cpu.r[19]), (0x00, 0x03, 0x5A));
}

/// A device has the fuses of its description, and no others: the
/// ATmega328P has CKSEL (DS40002061B table 28-9) and no JTAGEN, which its
/// fuse bytes lack (tables 28-6 and 28-8).
#[test]
fn a_device_has_the_fuses_of_its_description() {
    let device = atmega328p::device();
    assert!(device.has_fuse("CKSEL"));
    assert!(!device.has_fuse("JTAGEN"));
}

/// The interrupts that wake `chip` from the sleep mode `mode`, as
/// `PERIPHERAL.INTERRUPT`, in the order of their vectors.
fn waking(chip: &Chip, mode: &str) -> Vec<String> {
    let mut waking: Vec<(u32, String)> = Vec::new();
    for peripheral in &chip.peripherals {
        for interrupt in &peripheral.interrupts {
            if interrupt.wakeup.iter().any(|wakes| wakes == mode) {
                waking.push((interrupt.number, format!("{}.{}", peripheral.name, interrupt.name)));
            }
        }
    }
    waking.sort();
    waking.into_iter().map(|(_, name)| name).collect()
}

/// DS40002061B table 10-1 and DS40002065A table 10-1. The ones of a chip
/// whose peripheral has no model are described too.
#[test]
fn the_atmega328p_and_atmega168p_wake_by_the_interrupts_of_their_sleep_table() {
    let pins =
        ["EXINT.INT0", "EXINT.INT1", "EXINT.PCINT0", "EXINT.PCINT1", "EXINT.PCINT2", "WDT.WDT"];
    let timer2 = ["TC2.COMPA", "TC2.COMPB", "TC2.OVF"];
    let down = [&pins[..], &["TWI.TWI"]].concat();
    let save = [&pins[..], &timer2, &["TWI.TWI"]].concat();
    let adc =
        [&pins[..], &timer2, &["ADC.ADC", "EEPROM.EE_READY", "TWI.TWI", "CPU.SPM_Ready"]].concat();
    for chip in [atmega48::atmega328p(), atmega48::atmega168p()] {
        let chip = chip.unwrap();
        assert_eq!(waking(&chip, "adc"), adc, "{}", chip.name);
        assert_eq!(waking(&chip, "down"), down, "{}", chip.name);
        assert_eq!(waking(&chip, "save"), save, "{}", chip.name);
        assert_eq!(waking(&chip, "standby"), down, "{}", chip.name);
        assert_eq!(waking(&chip, "extended"), save, "{}", chip.name);
    }
}

/// DS40002211A table 11-1.
#[test]
fn the_atmega2560_wakes_by_the_interrupts_of_its_sleep_table() {
    let chip = crate::atmega640::atmega2560().unwrap();
    let ints = (0..8).map(|n| format!("EXINT.INT{n}"));
    let pins: Vec<String> = ints.chain((0..3).map(|n| format!("EXINT.PCINT{n}"))).collect();
    let and = |others: &[&str]| -> Vec<String> {
        pins.iter().cloned().chain(others.iter().map(|&name| name.to_owned())).collect()
    };
    let down = and(&["WDT.WDT", "TWI.TWI"]);
    let save = and(&["WDT.WDT", "TC2.COMPA", "TC2.COMPB", "TC2.OVF", "TWI.TWI"]);
    let adc = and(&[
        "WDT.WDT",
        "TC2.COMPA",
        "TC2.COMPB",
        "TC2.OVF",
        "ADC.ADC",
        "EEPROM.EE_READY",
        "TWI.TWI",
        "CPU.SPM_READY",
    ]);
    assert_eq!(waking(&chip, "adc"), adc);
    assert_eq!(waking(&chip, "down"), down);
    assert_eq!(waking(&chip, "save"), save);
    assert_eq!(waking(&chip, "standby"), down);
    assert_eq!(waking(&chip, "extended"), save);
}

/// Atmel-7766J table 7-1. Its asynchronous USB interrupts, VBUSTI and
/// WAKEUPI, are of the general interrupt, and its synchronous ones, which
/// wake the chip from ADC noise reduction mode only, of both.
#[test]
fn the_atmega32u4_wakes_by_the_interrupts_of_its_sleep_table() {
    let chip = crate::atmega16u4::atmega32u4().unwrap();
    let pins =
        ["EXINT.INT0", "EXINT.INT1", "EXINT.INT2", "EXINT.INT3", "EXINT.INT6", "EXINT.PCINT0"];
    let down = [&pins[..], &["USB_DEVICE.GEN", "WDT.WDT", "TWI.TWI"]].concat();
    let adc = [
        &pins[..],
        &["USB_DEVICE.GEN", "USB_DEVICE.COM", "WDT.WDT"],
        &["ADC.ADC", "EEPROM.EE_READY", "TWI.TWI", "CPU.SPM_READY"],
    ]
    .concat();
    assert_eq!(waking(&chip, "adc"), adc);
    for mode in ["down", "save", "standby", "extended"] {
        assert_eq!(waking(&chip, mode), down, "{mode}");
    }
}

/// The ATmega328P with interrupt vectors of `words` words.
fn with_vector_words(words: u32) -> String {
    let pages = "page_words = 64\n";
    altered(pages, &format!("vector_words = {words}\n{pages}"))
}

/// DS40002269A table 9-1 has the vectors of the ATtiny84A at each word from 0,
/// and the example after it an RJMP in each. EEPROM Ready is vector 22 here,
/// from 0, as DS40002061B table 12-6 has it.
#[test]
fn vectors_of_one_word_are_one_word_apart() {
    let device = Device::new(&chip(&with_vector_words(1)), PART).unwrap();
    let device: &'static Device = Box::leak(Box::new(device));
    let mut mcu = build_for(crystal_for(device, 16_000_000), |asm| {
        let (main, handler) = (24, 32);
        asm.rjmp(main);
        while asm.here() < 22 {
            asm.nop();
        }
        asm.rjmp(handler);
        while asm.here() < main {
            asm.nop();
        }
        asm.ldi(16, 1 << 3); // EERIE
        asm.word(0xBB0F); // out EECR, r16
        asm.word(0x9478); // sei
        while asm.here() < handler {
            asm.nop();
        }
        asm.ldi(21, 1);
        let end = asm.here();
        asm.rjmp(end);
    });
    step_to(&mut mcu, 22);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21], 1);
}

#[test]
fn vectors_take_one_word_or_two() {
    assert_eq!(atmega328p::device().vector_words, 2);
    let why = unsupported(&with_vector_words(3), PART);
    assert_eq!(why, "ATmega328P has interrupt vectors of 3 words");
}

/// Atmel-7799E table 9-1. Its asynchronous USB interrupt is WAKEUPI, of the
/// general interrupt. Table 9-2 has no ADC noise reduction mode.
#[test]
fn the_atmega16u2_wakes_by_the_interrupts_of_its_sleep_table() {
    let chip = crate::atmega8u2::atmega16u2().unwrap();
    let mut pins: Vec<String> = (0..8).map(|n| format!("EXINT.INT{n}")).collect();
    pins.extend(["EXINT.PCINT0", "EXINT.PCINT1", "USB_DEVICE.GEN", "WDT.WDT"].map(String::from));
    for mode in ["down", "save", "standby", "extended"] {
        assert_eq!(waking(&chip, mode), pins, "{mode}");
    }
    assert_eq!(waking(&chip, "adc"), Vec::<String>::new());
}

/// Why the ATmega2560 cannot be built with its pages and NRWW section of
/// `page_words` and `nrww_words`, from DS40002211A table 30-7 and table
/// 29-14 on its own.
fn unsupported_pages(page_words: u32, nrww_words: u32) -> String {
    let core = "page_words = 128\nnrww_words = 4096";
    unsupported_core(core, &format!("page_words = {page_words}\nnrww_words = {nrww_words}"))
}

/// Why the ATmega2560 cannot be built with `with` in place of `core` in its
/// description.
fn unsupported_core(core: &str, with: &str) -> String {
    use crate::atmega640::{ATMEGA2560, chip};
    assert_eq!(ATMEGA2560.matches(core).count(), 1);
    let text = ATMEGA2560.replace(core, with);
    match Device::new(&chip(&text).unwrap(), crate::atmega2560::PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    }
}

/// Pages that are not a power of two, or do not divide the flash, are
/// unsupported.
#[test]
fn pages_that_do_not_divide_the_flash_are_unsupported() {
    assert_eq!(unsupported_pages(96, 4096), "pages of 96 words, in flash of 131072");
}

/// A No Read-While-Write section that is not whole pages, or is larger than
/// the flash, is unsupported.
#[test]
fn an_nrww_section_of_part_of_a_page_is_unsupported() {
    let why = "a No Read-While-Write section of 4032 words";
    assert_eq!(unsupported_pages(128, 4032), why);
    let why = "a No Read-While-Write section of 262144 words";
    assert_eq!(unsupported_pages(128, 262_144), why);
}

/// Which lock bits SPM programs differs between chips, so a chip with
/// self-programming has to say.
#[test]
fn flash_pages_without_the_lock_bits_that_spm_programs_are_unsupported() {
    let why = "flash pages without the lock bits that SPM programs";
    assert_eq!(unsupported_core("spm_lock_bits = 0x3F\n", ""), why);
}

/// Only a chip with a boot loader section has lock bits for it that SPM
/// programs, and an NRWW section.
#[test]
fn an_nrww_section_without_a_boot_section_is_unsupported() {
    use crate::attiny24a_family::{ATTINY84A, chip};
    for with in ["nrww_words = 1024", "spm_lock_bits = 0x3F"] {
        let text = ATTINY84A.replace("page_words = 32", &format!("page_words = 32\n{with}"));
        match Device::new(&chip(&text).unwrap(), crate::attiny84a::PART) {
            Err(Error::Unsupported(why)) => {
                assert_eq!(why, "an NRWW section or boot lock bits without a boot section");
            }
            other => panic!("{other:?}"),
        }
    }
}

/// The pages that SPM erases at once divide the flash, and there is no chip
/// with a boot loader section that erases more than one.
#[test]
fn a_page_erase_that_does_not_divide_the_flash_is_unsupported() {
    use crate::attiny441_family::{ATTINY841, chip};
    let text = ATTINY841.replace("spm_erase_pages = 4", "spm_erase_pages = 3");
    let error = Device::new(&chip(&text).unwrap(), crate::attiny841::PART).unwrap_err();
    assert_eq!(error, Error::Unsupported("a page erase of 3 pages".into()));
    let core = unsupported_core("page_words = 128", "page_words = 128\nspm_erase_pages = 4");
    assert_eq!(core, "a page erase of 4 pages");
}

/// A boot loader section larger than the NRWW section would run from the
/// RWW section, which self-programming closes. That is unsupported.
#[test]
fn a_boot_section_past_the_nrww_section_is_unsupported() {
    let why = "a boot section of 4096 words, past the NRWW section";
    assert_eq!(unsupported_pages(128, 2048), why);
}

/// A chip whose core does not describe its pages has no model of
/// self-programming, and SPM faults there.
#[test]
fn a_chip_without_flash_pages_has_no_self_programming() {
    let device = without_self_programming();
    assert!(device.models.iter().all(|planned| planned.name != "SPM"));
    let mut mcu = Board::new(device).skip_start_up().build().unwrap();
    mcu.mem.flash_load(0, &0x95E8u16.to_le_bytes()).unwrap();
    let fault = ComponentFault::Unsupported { pc: 0, what: "SPM" };
    assert_eq!(mcu.step(), Err(in_atmega328p(fault)));
}

/// The registers have a bit for each gate: DS40002061B section 10.11.3.
#[test]
fn a_clock_that_no_bit_of_prr_stops_is_unsupported() {
    let gate = "gate = { register = \"CPU.PRR\", bit = 5, off_when = 1, reset = true }";
    let elsewhere = altered(gate, &gate.replace("PRR", "SMCR"));
    assert_eq!(unsupported(&elsewhere, PART), "TC0's clock is stopped by SMCR");
    let why = "TC0's clock is not one that a set bit stops";
    let running = altered(gate, &gate.replace("off_when = 1", "off_when = 0"));
    assert_eq!(unsupported(&running, PART), why);
    let stopped = altered(gate, &gate.replace("reset = true", "reset = false"));
    assert_eq!(unsupported(&stopped, PART), why);
}

/// GTCCR's bits are the description's, as not every chip has PSRASY, and the
/// timers it resets the prescalers of have to have a model.
#[test]
fn gtccr_needs_its_bits_and_its_timers() {
    let without = altered("reset = 0x00, bits = 0x83, by", "reset = 0x00, by");
    let message = unsupported(&without, PART);
    assert!(message.contains("which bits GTCCR has"), "{message}");
    let without = altered("bits = 0x83, by", "bits = 0x81, by");
    let message = unsupported(&without, PART);
    assert!(message.contains("GTCCR has no PSRASY"), "{message}");
    let without = altered("  \"TC2\",\n], checked", "  \"WDT\",\n], checked");
    let message = unsupported(&without, PART);
    assert!(message.contains("GTCCR resets the prescaler of WDT"), "{message}");
}
