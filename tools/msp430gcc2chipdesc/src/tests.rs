//! The drafter, on a small family and support files written for the tests.

use microsim_msp430_gcc::{Memory, Register, Vector};

use super::*;

const FAMILY: &str = r#"
spaces = ["main"]
registers_in = "main"
register_size = 8
widths = [8]
interrupt_base = 0
port = "P{port}"

[document.DS1]
revision = "2"
title = "MSP430TEST datasheet"
url = "https://example.com/ds1.pdf"
"#;

const PORT: &str = r#"
widths = [8]
interrupts = ["global"]

[register]
"P{n}IN" = { offset = 0, reset = "0xXX" }
"P{n}OUT" = { offset = 1, reset = "0xXX" }
"P{n}DIR" = { offset = 2, reset = 0x00 }
"P{n}IFG" = { offset = 3, reset = 0x00 }
"P{n}IE" = { offset = 5, reset = 0x00 }
"P{n}SEL2" = { reset = 0x00 }
"#;

const PORT_NO_INTERRUPT: &str = r#"
widths = [8]

[register]
"P{n}IN" = { offset = 0, reset = "0xXX" }
"P{n}OUT" = { offset = 1, reset = "0xXX" }
"P{n}DIR" = { offset = 2, reset = 0x00 }
"#;

const WDT: &str = r#"
widths = [16]
interrupts = ["interval"]

[register]
WDTCTL = { offset = 0, size = 16, reset = 0x6900 }
"#;

const TIMER: &str = r#"
widths = [16]
interrupts = ["ccr0", "taiv"]

[register]
"TA{n}CTL" = { offset = 0x00, size = 16, reset = 0x0000 }
"TA{n}R" = { offset = 0x10, size = 16, reset = 0x0000 }
"TA{n}IV" = { size = 16, reset = 0x0000 }
"#;

const REFERENCE: &str = r#"
name = "MSP430TEST"
documents = ["DS1"]

[core.msp430]

[memory]
ram = { start = 0x0200, size = 0x200 }
flash = { start = 0xC000, size = 0x4000 }

[peripheral.P1]
kind = "port"
n = 1
base = 0x0020
at = { P1SEL2 = 0x0041 }
interrupts = { global = 18 }
reset = { P1DIR = 0x00 }

[peripheral.P3]
kind = "port_no_interrupt"
n = 3
base = 0x0018

[peripheral.WDT]
kind = "wdt"
base = 0x0120
interrupts = { interval = 26 }

[peripheral.TA0]
kind = "timer"
n = 0
base = 0x0160
at = { TA0IV = 0x012E }
interrupts = { ccr0 = 25, taiv = 24 }
"#;

fn family() -> Family<'static> {
    Family {
        family: FAMILY,
        kinds: vec![
            ("port", PORT),
            ("port_no_interrupt", PORT_NO_INTERRUPT),
            ("timer", TIMER),
            ("wdt", WDT),
        ],
        reference: REFERENCE,
    }
}

fn register(name: &str, address: u32, size: u32, section: &str) -> Register {
    Register { name: name.into(), address, size, section: section.into() }
}

fn vector(name: &str, address: u32) -> Vector {
    Vector { name: name.into(), address }
}

fn memory(name: &str, origin: u32, length: u32) -> Memory {
    Memory { name: name.into(), origin, length }
}

/// The registers of a port at `base`, with PxSEL2 at `sel2`, as TI's files
/// give them.
fn port(n: u32, base: u32, sel2: u32) -> Vec<Register> {
    let names = ["IN", "OUT", "DIR", "IFG"];
    let mut registers: Vec<_> = (0..)
        .zip(names)
        .map(|(offset, name)| register(&format!("P{n}{name}"), base + offset, 8, "PORTS"))
        .collect();
    registers.push(register(&format!("P{n}IE"), base + 5, 8, "PORTS"));
    registers.push(register(&format!("P{n}SEL2"), sel2, 8, "PORTS"));
    registers
}

/// A timer `n` at `base`, with TAxIV at `iv`.
fn timer(n: u32, base: u32, iv: u32) -> Vec<Register> {
    vec![
        register(&format!("TA{n}CTL"), base, 16, "TIMER"),
        register(&format!("TA{n}R"), base + 0x10, 16, "TIMER"),
        register(&format!("TA{n}IV"), iv, 16, "TIMER"),
    ]
}

/// The memories of a chip with `flash` bytes of flash.
fn memories(flash: u32) -> Vec<Memory> {
    vec![
        memory("RAM", 0x0200, 0x0200),
        memory("ROM", 0x10000 - flash, flash - 0x22),
        memory("VECT1", 0xFFE0, 2),
        memory("RESETVEC", 0xFFFE, 2),
    ]
}

/// The reference's support files.
fn reference() -> Device {
    let mut registers = port(1, 0x0020, 0x0041);
    for (offset, name) in (0..).zip(["IN", "OUT", "DIR"]) {
        registers.push(register(&format!("P3{name}"), 0x0018 + offset, 8, "PORTS"));
    }
    registers.push(register("WDTCTL", 0x0120, 16, "WATCHDOG"));
    registers.extend(timer(0, 0x0160, 0x012E));
    let vectors = vec![
        vector("PORT1_VECTOR", 0xFFE4),
        vector("TIMER0_A1_VECTOR", 0xFFF0),
        vector("TIMER0_A0_VECTOR", 0xFFF2),
        vector("WDT_VECTOR", 0xFFF4),
        vector("RESET_VECTOR", 0xFFFE),
    ];
    Device { registers, vectors, memories: memories(0x4000), bits: Vec::new() }
}

/// The draft of `target`, and its chip file as a table.
fn drafted(target: &Device) -> (Draft, toml::Table) {
    let draft = draft(&family(), &reference(), target, "MSP430DRAFT", "the tests").unwrap();
    let table = draft.files[0].1.parse().unwrap();
    (draft, table)
}

/// The chip file's entry of the peripheral `name`, as TOML.
fn peripheral<'a>(table: &'a toml::Table, name: &str) -> &'a toml::Value {
    let Some(peripheral) = table["peripheral"].get(name) else {
        panic!("no {name}: {table}");
    };
    peripheral
}

/// The reference drafted from its own files is itself, but for the reset
/// values that its chip file gives, which the notes name.
#[test]
fn the_reference_drafts_as_itself() {
    let (draft, table) = drafted(&reference());
    let theirs: toml::Table = REFERENCE.parse().unwrap();
    for (name, entry) in theirs["peripheral"].as_table().unwrap() {
        let mut entry = entry.as_table().unwrap().clone();
        entry.remove("reset");
        assert_eq!(peripheral(&table, name).as_table().unwrap(), &entry, "{name}");
    }
    assert_eq!(table["memory"], theirs["memory"]);
    assert_eq!(draft.files.len(), 1);
    assert_eq!(draft.notes, ["the reference gives P1 reset values of its own"]);
}

/// Another instance of a kind is where TI's files have its registers with
/// another `n`, and its interrupts at TI's vectors of the reference's names
/// with its own number: TIMER1_A0_VECTOR for TA1's ccr0. A register that
/// the kind leaves the chip to place goes to `at`.
#[test]
fn another_instance_of_a_kind_takes_its_number() {
    let mut target = reference();
    target.registers.extend(timer(1, 0x0180, 0x011E));
    target.vectors.extend([vector("TIMER1_A1_VECTOR", 0xFFF8), vector("TIMER1_A0_VECTOR", 0xFFFA)]);
    let (_, table) = drafted(&target);
    let expected: toml::Table = r#"
        kind = "timer"
        n = 1
        base = 0x0180
        at = { TA1IV = 0x011E }
        interrupts = { ccr0 = 29, taiv = 28 }
    "#
    .parse()
    .unwrap();
    assert_eq!(peripheral(&table, "TA1").as_table().unwrap(), &expected);
}

/// A port with interrupts matches both kinds of port, and keeps its
/// interrupts, as the kind with the most registers claims them first: P1 is
/// a port, and P3, which has the registers of a port without interrupts
/// only, a port_no_interrupt.
#[test]
fn the_kind_with_the_most_registers_claims_them() {
    let (_, table) = drafted(&reference());
    assert_eq!(peripheral(&table, "P3")["kind"].as_str(), Some("port_no_interrupt"));
    assert_eq!(peripheral(&table, "P3")["base"].as_integer(), Some(0x0018));
    assert_eq!(peripheral(&table, "P1")["kind"].as_str(), Some("port"));
}

/// A kind matches with a quarter of its registers missing, which the notes
/// name, as TI's headers leave some out.
#[test]
fn a_kind_matches_without_a_register_that_ti_s_files_leave_out() {
    let mut target = reference();
    target.registers.retain(|register| register.name != "P1IE");
    let (draft, table) = drafted(&target);
    assert_eq!(peripheral(&table, "P1")["kind"].as_str(), Some("port"));
    assert!(draft.notes.contains(&"P1: P1IE is not in TI's files".to_owned()), "{:?}", draft.notes);
}

/// A chip without a kind of the reference's says so, and has no such
/// peripheral.
#[test]
fn a_kind_the_chip_lacks_is_a_note() {
    let mut target = reference();
    target.registers.retain(|register| register.section != "TIMER");
    let (draft, table) = drafted(&target);
    assert!(table["peripheral"].get("TA0").is_none());
    assert!(draft.notes.contains(&"TA0: the chip has no timer".to_owned()), "{:?}", draft.notes);
}

/// A kind that no peripheral of the reference is goes by the kind's name,
/// without interrupts, which the notes say.
#[test]
fn a_kind_of_no_peripheral_of_the_reference_goes_by_its_name() {
    let without_p3 = REFERENCE
        .replace("[peripheral.P3]\nkind = \"port_no_interrupt\"\nn = 3\nbase = 0x0018\n", "");
    let family = Family { reference: &without_p3, ..family() };
    let mut theirs = reference();
    theirs.registers.retain(|register| !register.name.starts_with("P3"));
    let draft = draft(&family, &theirs, &reference(), "MSP430DRAFT", "the tests").unwrap();
    let table: toml::Table = draft.files[0].1.parse().unwrap();
    let entry = peripheral(&table, "PORT_NO_INTERRUPT3");
    assert_eq!((entry["n"].as_integer(), entry["base"].as_integer()), (Some(3), Some(0x18)));
    let note = "PORT_NO_INTERRUPT3: no peripheral of the reference is a port_no_interrupt, so the \
                draft names it by the kind and gives it no interrupts";
    assert!(draft.notes.contains(&note.to_owned()), "{:?}", draft.notes);
}

/// The registers that no kind claims become a kind of their header's
/// section, at offsets from the lowest, with every reset value X.
#[test]
fn registers_of_no_kind_become_a_kind_of_their_section() {
    let mut target = reference();
    target.registers.push(register("CACTL1", 0x0059, 8, "Comparator A"));
    target.registers.push(register("CAPD", 0x005B, 8, "Comparator A"));
    let (draft, table) = drafted(&target);
    let (name, text) = &draft.files[1];
    assert_eq!(name, "comparator_a.toml");
    let kind: toml::Table = text.parse().unwrap();
    let expected: toml::Table = r#"
        CACTL1 = { offset = 0x00, size = 8, reset = "0xXX" }
        CAPD = { offset = 0x02, size = 8, reset = "0xXX" }
    "#
    .parse()
    .unwrap();
    assert_eq!(kind["register"].as_table().unwrap(), &expected);
    let entry = peripheral(&table, "COMPARATOR_A");
    assert_eq!(
        (entry["kind"].as_str(), entry["base"].as_integer()),
        (Some("comparator_a"), Some(0x59))
    );
}

/// The memories are TI's regions where the reference's are: the main memory
/// from ROM's origin up to the vectors' end at 10000h.
#[test]
fn the_memories_are_ti_s_regions_where_the_reference_s_are() {
    let target = Device { memories: memories(0x2000), ..reference() };
    let (_, table) = drafted(&target);
    let expected: toml::Table = r#"
        ram = { start = 0x0200, size = 0x200 }
        flash = { start = 0xE000, size = 0x2000 }
    "#
    .parse()
    .unwrap();
    assert_eq!(table["memory"].as_table().unwrap(), &expected);
}

/// A vector of TI's that no interrupt of the draft takes is a note.
#[test]
fn a_vector_of_no_interrupt_is_a_note() {
    let mut target = reference();
    target.vectors.push(vector("COMPARATORA_VECTOR", 0xFFF6));
    let (draft, _) = drafted(&target);
    let note = "COMPARATORA_VECTOR (27): no peripheral's interrupt".to_owned();
    assert!(draft.notes.contains(&note), "{:?}", draft.notes);
}
