//! Drafting, on its parts and on the ATDFs of the ATmega328P and 168P that
//! `microsim-avr` keeps.

use std::path::Path;

use microsim_chipdesc::Chip;

use super::*;

/// The ATDF of `name`, such as `"ATmega328P"`.
fn atdf(name: &str) -> Device {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../microchip/avr/atdf")
        .join(format!("{name}.atdf"));
    microsim_atdf::parse(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The draft of `atdf`, loaded as Microsim would load it.
fn load(atdf: &Device) -> (Draft, Chip) {
    let draft = draft(atdf, "Microchip's ATDF").unwrap();
    let chip = format!("{}.toml", atdf.name.to_lowercase());
    let file = |name: &str| &draft.files.iter().find(|(n, _)| n == name).unwrap().1[..];
    let kinds: Vec<(&str, &str)> = draft
        .files
        .iter()
        .filter(|(name, _)| name != "family.toml" && *name != chip)
        .map(|(name, text)| (name.strip_suffix(".toml").unwrap(), &text[..]))
        .collect();
    let loaded = microsim_chipdesc::load(file("family.toml"), &kinds, file(&chip)).unwrap();
    (draft, loaded)
}

fn m328p() -> (Draft, Chip) {
    load(&atdf("ATmega328P"))
}

fn file<'a>(draft: &'a Draft, name: &str) -> &'a str {
    &draft.files.iter().find(|(n, _)| n == name).unwrap().1
}

#[test]
fn the_drafts_of_the_328p_and_168p_load() {
    let (_, chip) = m328p();
    assert_eq!(chip.name, "ATmega328P");
    let names: Vec<_> = chip.peripherals.iter().map(|p| &p.name[..]).collect();
    assert_eq!(names.len(), 15, "{names:?}");
    let (_, chip) = load(&atdf("ATmega168P"));
    assert_eq!(chip.name, "ATmega168P");
}

#[test]
fn the_328p_and_168p_have_the_same_kinds() {
    let (m328p, _) = m328p();
    let (m168p, _) = load(&atdf("ATmega168P"));
    let kinds = |draft: &Draft| -> Vec<(String, String)> {
        draft
            .files
            .iter()
            .filter(|(name, _)| !name.starts_with("atmega"))
            .map(|(name, text)| (name.clone(), text.replace("ATmega168P", "ATmega328P")))
            .collect()
    };
    assert_eq!(kinds(&m328p), kinds(&m168p));
}

#[test]
fn nothing_in_a_draft_is_checked() {
    let (_, chip) = m328p();
    let unchecked = chip.unchecked();
    assert_eq!(unchecked[0], "core");
    for peripheral in &chip.peripherals {
        assert!(unchecked.contains(&format!("peripheral {}", peripheral.name)));
    }
}

#[test]
fn every_register_is_where_the_atdf_places_it() {
    let device = atdf("ATmega328P");
    let (_, chip) = load(&device);
    let mut placed = 0;
    for register in device.registers(DATA) {
        let name = &register.register.name;
        let found = chip
            .peripheral(&register.peripheral.name)
            .and_then(|p| p.registers.iter().find(|r| &r.name == name))
            .or_else(|| chip.shared.iter().map(|s| &s.register).find(|r| &r.name == name))
            .unwrap_or_else(|| panic!("{}.{name} is not in the draft", register.peripheral.name));
        assert_eq!(found.address, register.address, "{name}");
        assert_eq!(found.size, register.register.size * 8, "{name}");
        placed += 1;
    }
    let own: usize = chip.peripherals.iter().map(|p| p.registers.len()).sum();
    // GTCCR is listed by three timers and drafted once.
    assert_eq!(own + chip.shared.len(), placed - 2);
}

#[test]
fn a_peripherals_number_or_letter_takes_the_place_of_n() {
    let (draft, chip) = m328p();
    assert!(file(&draft, "usart.toml").contains("\"UCSR{n}A\" = { reset = \"0xXX\" }"));
    assert!(file(&draft, "usart.toml").contains("\"UBRR{n}\" = { size = 16, reset = \"0xXXXX\" }"));
    assert!(file(&draft, "port.toml").contains("\"PIN{n}\""));
    let portc = chip.peripheral("PORTC").unwrap();
    assert_eq!(portc.n.as_deref(), Some("C"));
    let names: Vec<_> = portc.registers.iter().map(|r| &r.name[..]).collect();
    assert_eq!(names, ["PINC", "DDRC", "PORTC"]);
    let usart = chip.peripheral("USART0").unwrap();
    assert_eq!(usart.n.as_deref(), Some("0"));
    assert_eq!(chip.peripheral("EXINT").unwrap().n, None);
}

#[test]
fn a_peripherals_number_comes_from_the_end_of_its_name() {
    assert_eq!(number("USART0", "USART").as_deref(), Some("0"));
    assert_eq!(number("TC1", "TC16").as_deref(), Some("1"));
    assert_eq!(number("PORTB", "PORT").as_deref(), Some("B"));
    assert_eq!(number("EXINT", "EXINT"), None);
    assert_eq!(number("SPI", "SPI"), None);
}

#[test]
fn a_register_several_peripherals_list_at_one_address_is_shared() {
    let (_, chip) = m328p();
    let [gtccr] = &chip.shared[..] else { panic!("{:?}", chip.shared) };
    assert_eq!((&gtccr.register.name[..], gtccr.register.address), ("GTCCR", 0x43));
    assert_eq!(gtccr.by, ["TC1", "TC2", "TC0"]);
    for timer in ["TC0", "TC1", "TC2"] {
        let peripheral = chip.peripheral(timer).unwrap();
        assert!(!peripheral.registers.iter().any(|r| r.name == "GTCCR"), "{timer}");
    }
}

#[test]
fn two_registers_at_one_address_are_refused_unless_they_are_one() {
    let mut device = atdf("ATmega328P");
    let module = device.modules.iter_mut().find(|m| m.name == "TC8_ASYNC").unwrap();
    let gtccr = module.register_groups[0].registers.iter_mut().find(|r| r.name == "GTCCR").unwrap();
    gtccr.name = "GTCCR2".into();
    let error = draft(&device, "").unwrap_err();
    assert!(error.0.contains("are both at 0x43"), "{error}");
}

#[test]
fn where_the_atdf_gives_no_reset_value_every_bit_is_undefined() {
    let (_, chip) = m328p();
    let usart = chip.peripheral("USART0").unwrap();
    let ubrr = usart.registers.iter().find(|r| r.name == "UBRR0").unwrap();
    assert_eq!(ubrr.reset.defined, 0);
    assert_eq!(reset(None, 8), "\"0xXX\"");
    assert_eq!(reset(Some(0xD9), 8), "0xD9");
    assert_eq!(reset(Some(0x20), 16), "0x0020");
}

#[test]
fn interrupts_are_numbered_from_1_as_vectors() {
    let (_, chip) = m328p();
    let numbers = |name: &str| -> Vec<(String, u32)> {
        let peripheral = chip.peripheral(name).unwrap();
        peripheral.interrupts.iter().map(|i| (i.name.clone(), i.number)).collect()
    };
    // The ATDF numbers from 0, as the file's interrupt_base takes away 1 from
    // the files' numbers, which are 19 to 21.
    assert_eq!(
        numbers("USART0"),
        [("RX".to_owned(), 18), ("UDRE".to_owned(), 19), ("TX".to_owned(), 20)]
    );
}

#[test]
fn interrupts_go_to_the_peripheral_they_name() {
    let (_, chip) = m328p();
    let names = |name: &str| -> Vec<String> {
        chip.peripheral(name).unwrap().interrupts.iter().map(|i| i.name.clone()).collect()
    };
    assert_eq!(names("WDT"), ["WDT"]);
    assert_eq!(names("SPI"), ["STC"]);
    assert_eq!(names("TC2"), ["COMPA", "COMPB", "OVF"]);
    assert_eq!(names("TC1"), ["CAPT", "COMPA", "COMPB", "OVF"]);
    assert_eq!(names("EXINT"), ["INT0", "INT1", "PCINT0", "PCINT1", "PCINT2"]);
}

#[test]
fn interrupts_the_rules_cannot_place_are_in_the_notes() {
    let (draft, _) = m328p();
    for name in ["RESET (1)", "EE_READY (23)", "ANALOG_COMP (24)", "SPM_Ready (26)"] {
        let note = format!("interrupt {name} is not given to a peripheral");
        assert!(draft.notes.contains(&note), "{:?}", draft.notes);
    }
    assert!(file(&draft, "atmega328p.toml").contains("EE_READY (23)"));
}

#[test]
fn an_interrupt_that_names_its_peripheral_goes_to_it() {
    let mut device = atdf("ATmega328P");
    let ready = device.interrupts.iter_mut().find(|i| i.name == "EE_READY").unwrap();
    ready.module_instance = Some("EEPROM".into());
    let (_, chip) = load(&device);
    let eeprom = chip.peripheral("EEPROM").unwrap();
    assert_eq!(eeprom.interrupts[0].name, "EE_READY");
    assert_eq!(eeprom.interrupts[0].number, 22);
}

#[test]
fn signals_are_on_the_pads_the_atdf_gives() {
    let (_, chip) = m328p();
    let functions = |pad: &str| -> Vec<String> {
        let pad = chip.pad(pad).unwrap();
        pad.functions
            .iter()
            .map(|f| format!("{}.{}", f.peripheral.as_deref().unwrap(), f.signal))
            .collect()
    };
    assert_eq!(functions("PD0"), ["USART0.RXD", "EXINT.PCINT16"]);
    assert_eq!(functions("PC6"), ["EXINT.PCINT14"]);
    assert_eq!(chip.pads.len(), 23);
}

#[test]
fn the_memories_are_the_atdfs_flash_ram_and_eeprom() {
    let memories = |chip: &Chip| -> Vec<(String, String, u32, Option<u32>)> {
        chip.memories.iter().map(|m| (m.name.clone(), m.space.clone(), m.start, m.size)).collect()
    };
    let (_, chip) = m328p();
    assert_eq!(
        memories(&chip),
        [
            ("eeprom".into(), "eeprom".into(), 0, Some(0x400)),
            ("flash".into(), "prog".into(), 0, Some(0x8000)),
            ("sram".into(), "data".into(), 0x100, Some(0x800)),
        ]
    );
    let (_, chip) = load(&atdf("ATmega168P"));
    assert_eq!(
        memories(&chip),
        [
            ("eeprom".into(), "eeprom".into(), 0, Some(0x200)),
            ("flash".into(), "prog".into(), 0, Some(0x4000)),
            ("sram".into(), "data".into(), 0x100, Some(0x400)),
        ]
    );
}

#[test]
fn peripherals_without_registers_in_data_memory_are_left_out() {
    let (draft, chip) = m328p();
    assert!(chip.peripheral("FUSE").is_none());
    let note = "FUSE has no registers in data memory, so the draft leaves it out";
    assert!(draft.notes.iter().any(|n| n == note), "{:?}", draft.notes);
}

#[test]
fn a_module_whose_peripherals_differ_is_split_into_kinds() {
    let mut device = atdf("ATmega328P");
    let module = device.modules.iter_mut().find(|m| m.name == "PORT").unwrap();
    let portc = module.register_groups.iter_mut().find(|g| g.name == "PORTC").unwrap();
    portc.registers.retain(|r| r.name != "PINC");
    let (draft, chip) = load(&device);
    assert_eq!(chip.peripheral("PORTB").unwrap().kind, "portb");
    assert_eq!(chip.peripheral("PORTD").unwrap().kind, "portb");
    assert_eq!(chip.peripheral("PORTC").unwrap().kind, "portc");
    assert!(draft.notes.iter().any(|n| n.starts_with("module PORT has peripherals")));
}
