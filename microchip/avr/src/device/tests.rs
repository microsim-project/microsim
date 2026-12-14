use super::*;
use crate::asm::Asm;
use crate::atmega328p::{self, FLASH_WORDS, RAM_END, RAM_START};
use crate::mega::{Config, Standalone, Stop};
use crate::{Fault, atmega168p};

const ATMEGA328P: &str = include_str!("../../atdf/ATmega328P.atdf");

/// The ATmega328P's ATDF with one piece of text replaced.
fn altered(from: &str, to: &str) -> String {
    assert_eq!(ATMEGA328P.matches(from).count(), 1, "{from}");
    ATMEGA328P.replace(from, to)
}

fn unsupported(xml: &str) -> String {
    match Device::from_atdf(xml) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    }
}

fn build(device: &'static Device, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut asm = Asm::new();
    program(&mut asm);
    let mut mcu = Standalone::new(Config { device, source_hz: 16_000_000 });
    let bytes: Vec<u8> = asm.words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.mem.load_flash(0, &bytes).unwrap();
    mcu
}

#[test]
fn the_atmega328p_has_its_memories_and_every_model_where_the_model_has_it() {
    let device = atmega328p::device();
    assert_eq!(device.name, "ATmega328P");
    assert_eq!(device.flash_words as usize, FLASH_WORDS);
    assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
    for planned in &device.models {
        match &planned.model {
            Model::Timer0 { layout, vectors } => {
                assert_eq!((layout, vectors), (&Layout::default(), &timer0::Vectors::default()));
            }
            Model::Usart { layout, vectors, txd, rxd } => {
                assert_eq!((layout, vectors), (&Layout::default(), &usart::Vectors::default()));
                assert_eq!((*txd, *rxd), (Pin { port: 'D', bit: 1 }, Pin { port: 'D', bit: 0 }));
            }
            Model::System { layout } | Model::Gpior { layout } => {
                assert_eq!(layout, &Layout::default());
            }
            Model::Eeprom { layout, vector, size } => {
                assert_eq!((layout, *vector, *size), (&Layout::default(), 22, 1024));
            }
            Model::Exint { layout, vectors, int, pcint } => {
                assert_eq!((layout, vectors), (&Layout::default(), &exint::Vectors::default()));
                assert_eq!(*int, [Pin { port: 'D', bit: 2 }, Pin { port: 'D', bit: 3 }]);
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
    assert_eq!(names, ["EXINT", "EEPROM", "TC0", "USART0", "SYSTEM", "GPIOR"]);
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
    assert_eq!(names, ["EXINT", "EEPROM", "TC0", "USART0", "SYSTEM", "GPIOR"]);
}

/// The EEPROM model takes EEAR as a mask of the EEPROM's size, which has
/// to be a power of two, from address 0.
#[test]
fn an_eeprom_whose_size_is_not_a_power_of_two_is_unsupported() {
    let xml = altered(
        r#"name="eeprom" id="eeprom" start="0x0000" size="0x0400""#,
        r#"name="eeprom" id="eeprom" start="0x0000" size="0x0300""#,
    );
    assert_eq!(unsupported(&xml), "EEPROM of 0x300 bytes from 0x0");
}

/// A program runs on the ATmega168P with its own memory bounds, which on
/// the ATmega328P are well inside memory.
#[test]
fn a_program_on_the_atmega168p_ends_where_its_memory_does() {
    let program = |p: &mut Asm| {
        p.ldi(16, 0x5A).sts(0x04FF, 16).lds(17, 0x04FF).sts(0x0500, 16).halt();
    };
    let mut mcu = build(atmega168p::device(), program);
    assert_eq!(mcu.cpu.sp, 0x04FF, "the stack starts at the end of SRAM");
    assert_eq!(mcu.run(100), Err(Fault::BadDataAddress { addr: 0x0500 }));
    assert_eq!(mcu.cpu.r[17], 0x5A);
    assert_eq!(mcu.mem.load_flash(0x3FFF, &[0]), Ok(()));
    assert!(mcu.mem.load_flash(0x4000, &[0]).is_err(), "16 KiB of flash");

    let mut mcu = build(atmega328p::device(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
}

/// A device that has a model's registers somewhere else gets the same
/// behaviour there. This one has OCR0A and OCR0B swapped.
#[test]
fn a_model_works_where_the_device_has_its_registers() {
    let xml = altered(r#"name="OCR0B" offset="0x48""#, r#"name="OCR0B" offset="0x47""#);
    let xml = xml.replacen(r#"name="OCR0A" offset="0x47""#, r#"name="OCR0A" offset="0x48""#, 1);
    let device: &'static Device = Box::leak(Box::new(Device::from_atdf(&xml).unwrap()));
    // CTC mode with OCR0A, the top, at 9, and OCR0B out of reach.
    let program = |p: &mut Asm| {
        p.ldi(16, 9).sts(0x48, 16).ldi(16, 200).sts(0x47, 16);
        p.ldi(16, 0x02).sts(0x44, 16).ldi(16, 0x01).sts(0x45, 16);
        for _ in 0..20 {
            p.nop();
        }
        p.lds(20, 0x35).halt(); // TIFR0
    };
    let mut mcu = build(device, program);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20] & 0b110, timer0::OCFA, "OCR0A matched, OCR0B did not");

    // The same program on the ATmega328P sets the top to 200 instead.
    let mut mcu = build(atmega328p::device(), program);
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20] & 0b110, timer0::OCFB);
}

#[test]
fn a_model_needs_every_register_it_claims() {
    let xml = altered(r#"name="OCR0B""#, r#"name="OCR0X""#);
    assert_eq!(unsupported(&xml), "TC0 has no register OCR0B");
}

#[test]
fn a_model_needs_its_registers_as_wide_as_it_has_them() {
    let xml =
        altered(r#"name="UBRR0" offset="0xC4" size="2""#, r#"name="UBRR0" offset="0xC4" size="1""#);
    assert_eq!(unsupported(&xml), "UBRR0 of USART0: 1 byte in the ATDF, 2 bytes in our model");
}

#[test]
fn a_model_needs_its_vectors() {
    let xml = altered(r#"name="TIMER0_OVF""#, r#"name="TIMER0_OVERFLOW""#);
    assert_eq!(unsupported(&xml), "no interrupt named TIMER0_OVF");
}

#[test]
fn a_signal_needs_its_index_and_a_port_pin() {
    let xml = altered(
        r#"<signal group="INT" index="1" function="default" pad="PD3"/>"#,
        r#"<signal group="INT" function="default" pad="PD3"/>"#,
    );
    assert_eq!(unsupported(&xml), "EXINT's INT on PD3 has no index");
    let xml = altered(
        r#"<signal group="PCINT" index="0" function="default" pad="PB0"/>"#,
        r#"<signal group="PCINT" index="0" function="default" pad="PE0"/>"#,
    );
    assert_eq!(unsupported(&xml), "EXINT's PCINT0 is on PE0, not a port pin");
    let xml = altered(
        r#"<signal group="PCINT" index="0" function="default" pad="PB0"/>"#,
        r#"<signal group="PCINT" index="24" function="default" pad="PB0"/>"#,
    );
    assert_eq!(unsupported(&xml), "EXINT has PCINT24, past the three groups of eight");
}

#[test]
fn only_avr8_devices_are_built() {
    let xml = altered(r#"architecture="AVR8""#, r#"architecture="AVR8X""#);
    assert_eq!(unsupported(&xml), "ATmega328P is not an AVR8 but AVR8X");
}

#[test]
fn two_models_cannot_claim_one_register() {
    let atdf = atdf::parse(ATMEGA328P).unwrap();
    let mut planner = Planner::new(&atdf).unwrap();
    let tc0 = atdf.peripheral("TC0").unwrap();
    planner.layout(tc0, "TC0", &timer0::REGISTERS).unwrap();
    let Err(Error::Unsupported(why)) = planner.layout(tc0, "another", &timer0::REGISTERS) else {
        panic!("claimed twice");
    };
    assert_eq!(why, "both TC0 and another claim TIFR0 at 0x35");
}
