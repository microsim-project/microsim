//! Drafting Microsim's chip descriptions from Microchip's ATDF.
//!
//! [`draft`] turns an ATDF into a family file, a kind file for each kind of
//! peripheral and a chip file, in the format of `microsim-desc`. Nothing
//! in the draft is checked: each entry has to be compared with the datasheet
//! before a model may use it.
//!
//! The draft holds what an ATDF has: memories, peripherals with their
//! registers, signals and interrupts, and the pads the signals use. It has no
//! gates, parts or packages, and the ATDF does not give the instruction set,
//! so those are written by hand. An ATDF that gives no reset values, as for
//! the ATmega328P, gives a draft whose reset values are all undefined, and one
//! that gives no signal directions gives signals that are all `inout`.
//!
//! An ATDF module becomes a kind, named after it, and its instances the
//! peripherals. The ATDF places every register at its address, so the kind's
//! registers have no offsets and each peripheral places them with `at`. Where
//! a peripheral's name ends in a number, or is its module's name and a
//! letter, its registers' names hold `{n}` for it, as `UCSR{n}A` for
//! USART0's `UCSR0A` and `PIN{n}` for PORTB's `PINB`. Instances of a module
//! whose registers differ become one kind each, named after the peripheral,
//! and the draft says so in its notes. A register that several peripherals
//! list at one address, such as the timers' `GTCCR`, is shared.
//!
//! Older ATDFs do not say whose an interrupt is. The draft gives it to the
//! peripheral it names: one called the same, one whose name, or whose
//! module's name where the module has one instance, comes before an
//! underscore, as `SPI` in `SPI_STC`, a timer `TCn` for `TIMERn_`, or one
//! with a signal of the same name, as EXINT's `INT0`. The notes list the
//! interrupts this leaves without a peripheral.

use std::collections::BTreeMap;
use std::fmt::Write;

use microsim_atdf::Device;

/// The files of a draft.
#[derive(Debug)]
pub struct Draft {
    /// Each file's name, such as `"usart.toml"`, and its text.
    pub files: Vec<(String, String)>,
    /// What a reader of the draft should know, such as an interrupt that
    /// belongs to no peripheral. One line each.
    pub notes: Vec<String>,
}

/// Why an ATDF cannot be drafted.
#[derive(Debug, PartialEq, Eq)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// The address space that holds the peripherals' registers.
const DATA: &str = "data";

/// The address spaces of memories, and the name a memory of each kind of
/// segment gets.
const MEMORIES: [(&str, &str); 3] = [("flash", "flash"), ("ram", "sram"), ("eeprom", "eeprom")];

/// One register at its address.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Register {
    /// As the ATDF names it, such as `"UCSR0A"`.
    name: String,
    /// As its kind names it, such as `"UCSR{n}A"`.
    pattern: String,
    address: u32,
    /// In bits.
    size: u32,
    reset: String,
}

/// One peripheral, its registers named as in a kind file.
struct Peripheral<'a> {
    atdf: &'a microsim_atdf::Peripheral,
    /// What takes the place of `{n}`, as `"0"` or `"B"`.
    n: Option<String>,
    /// Its own registers, by address, without the shared ones.
    registers: Vec<Register>,
    /// Each interrupt's name in its kind, such as `"RX"`, and its number as
    /// the datasheet counts it.
    interrupts: Vec<(String, u32)>,
    /// Its signals' patterns in its kind, such as `"PCINT{i}"`, in the order
    /// the ATDF gives them.
    signals: Vec<String>,
}

impl Peripheral<'_> {
    /// What makes two peripherals of a module one kind: their registers'
    /// patterns and sizes.
    fn layout(&self) -> Vec<(&str, u32)> {
        let mut layout: Vec<_> = self.registers.iter().map(|r| (&r.pattern[..], r.size)).collect();
        layout.sort();
        layout
    }
}

/// A register that several peripherals use.
struct Shared {
    register: Register,
    by: Vec<String>,
}

/// Draft the description of the device `atdf` describes. `source` names the
/// ATDF in the files' first comments, such as `"Microchip's
/// ATmega328P.atdf"`.
pub fn draft(atdf: &Device, source: &str) -> Result<Draft, Error> {
    let mut notes = Vec::new();
    let (mut peripherals, shared) = registers(atdf, &mut notes)?;
    let unassigned = interrupts(atdf, &mut peripherals)?;
    for (name, number) in &unassigned {
        notes.push(format!("interrupt {name} ({number}) is not given to a peripheral"));
    }

    // Kinds: by module, then by register layout.
    let mut kinds: BTreeMap<String, Vec<&Peripheral>> = BTreeMap::new();
    let mut modules: BTreeMap<&str, Vec<&Peripheral>> = BTreeMap::new();
    for peripheral in &peripherals {
        modules.entry(&peripheral.atdf.module).or_default().push(peripheral);
    }
    for (module, members) in modules {
        let mut layouts: Vec<Vec<&Peripheral>> = Vec::new();
        for peripheral in members {
            match layouts.iter_mut().find(|same| same[0].layout() == peripheral.layout()) {
                Some(same) => same.push(peripheral),
                None => layouts.push(vec![peripheral]),
            }
        }
        if layouts.len() == 1 {
            kinds.insert(module.to_lowercase(), layouts.pop().unwrap());
            continue;
        }
        let mut names = Vec::new();
        for same in layouts {
            let name = same[0].atdf.name.to_lowercase();
            let members: Vec<_> = same.iter().map(|p| &p.atdf.name[..]).collect();
            names.push(format!("{name} ({})", members.join(", ")));
            kinds.insert(name, same);
        }
        notes.push(format!(
            "module {module} has peripherals with different registers, so it is split into \
             kinds: {}",
            names.join("; ")
        ));
    }

    let mut files = Vec::new();
    let spaces = memories(atdf);
    files.push(("family.toml".to_owned(), family(source, &spaces)));
    let mut kind_of = BTreeMap::new();
    for (name, members) in &kinds {
        files.push((format!("{name}.toml"), kind(source, members, &mut notes)));
        for peripheral in members {
            kind_of.insert(&peripheral.atdf.name[..], (name, members[0]));
        }
    }
    let mut chip = chip_head(atdf, source, &spaces);
    for peripheral in &peripherals {
        let (kind, first) = kind_of[&peripheral.atdf.name[..]];
        chip_peripheral(&mut chip, peripheral, kind, first);
    }
    if !unassigned.is_empty() {
        let list: Vec<_> =
            unassigned.iter().map(|(name, number)| format!("{name} ({number})")).collect();
        writeln!(
            chip,
            "\n# The draft gives no peripheral these interrupts:\n# {}.",
            list.join(", ")
        )
        .unwrap();
    }
    chip_shared(&mut chip, &shared);
    chip_pads(&mut chip, &peripherals, &mut notes);
    files.push((format!("{}.toml", atdf.name.to_lowercase()), chip));
    Ok(Draft { files, notes })
}

/// The peripherals with registers in data memory, each with its own
/// registers, and the registers they share.
fn registers<'a>(
    atdf: &'a Device,
    notes: &mut Vec<String>,
) -> Result<(Vec<Peripheral<'a>>, Vec<Shared>), Error> {
    let placed = atdf.registers(DATA);
    let mut by_address: BTreeMap<u32, Vec<&microsim_atdf::PlacedRegister>> = BTreeMap::new();
    for register in &placed {
        by_address.entry(register.address).or_default().push(register);
    }
    let shared = shared_registers(&by_address)?;

    let mut peripherals = Vec::new();
    for peripheral in &atdf.peripherals {
        let own: Vec<_> = placed
            .iter()
            .filter(|r| std::ptr::eq(r.peripheral, peripheral) && by_address[&r.address].len() == 1)
            .collect();
        let in_data = placed.iter().any(|r| std::ptr::eq(r.peripheral, peripheral));
        if !in_data {
            notes.push(format!(
                "{} has no registers in {DATA} memory, so the draft leaves it out",
                peripheral.name
            ));
            continue;
        }
        let n = number(&peripheral.name, &peripheral.module)
            .filter(|n| own.iter().any(|r| r.register.name.contains(&n[..])));
        let mut registers: Vec<Register> = own
            .iter()
            .map(|placed| {
                let register = placed.register;
                let pattern = match &n {
                    Some(n) => match register.name.rfind(&n[..]) {
                        Some(at) => format!(
                            "{}{{n}}{}",
                            &register.name[..at],
                            &register.name[at + n.len()..]
                        ),
                        None => register.name.clone(),
                    },
                    None => register.name.clone(),
                };
                Register {
                    name: register.name.clone(),
                    pattern,
                    address: placed.address,
                    size: register.size * 8,
                    reset: reset(register.initial, register.size * 8),
                }
            })
            .collect();
        registers.sort_by_key(|register| register.address);
        let mut patterns: Vec<_> = registers.iter().map(|r| &r.pattern).collect();
        patterns.sort();
        if let Some(pair) = patterns.windows(2).find(|pair| pair[0] == pair[1]) {
            return Err(Error(format!("{} has two registers named {}", peripheral.name, pair[0])));
        }
        let mut signals: Vec<String> = Vec::new();
        for signal in peripheral.signals.iter().filter(|s| s.group != "P") {
            let pattern = match signal.index {
                Some(_) => format!("{}{{i}}", signal.group),
                None => signal.group.clone(),
            };
            if !signals.contains(&pattern) {
                signals.push(pattern);
            }
        }
        peripherals.push(Peripheral {
            atdf: peripheral,
            n,
            registers,
            interrupts: Vec::new(),
            signals,
        });
    }
    Ok((peripherals, shared))
}

/// The registers that more than one peripheral lists, from the placed
/// registers by address. Each has to have one name and size.
fn shared_registers(
    by_address: &BTreeMap<u32, Vec<&microsim_atdf::PlacedRegister>>,
) -> Result<Vec<Shared>, Error> {
    let mut shared = Vec::new();
    for (&address, users) in by_address {
        if users.len() < 2 {
            continue;
        }
        let first = users[0];
        if let Some(other) = users.iter().find(|r| {
            r.register.name != first.register.name || r.register.size != first.register.size
        }) {
            return Err(Error(format!(
                "{}'s {} and {}'s {} are both at {address:#x}",
                first.peripheral.name,
                first.register.name,
                other.peripheral.name,
                other.register.name
            )));
        }
        let mut by: Vec<String> = Vec::new();
        for user in users {
            if by.contains(&user.peripheral.name) {
                return Err(Error(format!(
                    "{} lists {} twice",
                    user.peripheral.name, user.register.name
                )));
            }
            by.push(user.peripheral.name.clone());
        }
        let register = first.register;
        shared.push(Shared {
            register: Register {
                name: register.name.clone(),
                pattern: register.name.clone(),
                address,
                size: register.size * 8,
                reset: reset(register.initial, register.size * 8),
            },
            by,
        });
    }
    Ok(shared)
}

/// What a peripheral's name gives for `{n}`: the number it ends in, as `0`
/// in `USART0`, or the letter that follows its module's name, as `B` in
/// `PORTB`.
fn number(name: &str, module: &str) -> Option<String> {
    let digits = name.len() - name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    if digits > 0 && digits < name.len() {
        return Some(name[name.len() - digits..].to_owned());
    }
    match name.strip_prefix(module) {
        Some(letter) if letter.len() == 1 && letter.chars().all(|c| c.is_ascii_uppercase()) => {
            Some(letter.to_owned())
        }
        _ => None,
    }
}

/// Give each interrupt to its peripheral, numbered from 1 as the datasheet's
/// VectorNo, and return those that the rules give to none.
fn interrupts(atdf: &Device, peripherals: &mut [Peripheral]) -> Result<Vec<(String, u32)>, Error> {
    let mut unassigned = Vec::new();
    for interrupt in &atdf.interrupts {
        let number = interrupt.index + 1;
        let mut owners: Vec<(usize, String)> = Vec::new();
        for (index, peripheral) in peripherals.iter().enumerate() {
            if let Some(name) = owns(atdf, peripheral, interrupt) {
                owners.push((index, name));
            }
        }
        match &owners[..] {
            [] => unassigned.push((interrupt.name.clone(), number)),
            [(index, name)] => peripherals[*index].interrupts.push((name.clone(), number)),
            _ => {
                let names: Vec<_> =
                    owners.iter().map(|(index, _)| &peripherals[*index].atdf.name[..]).collect();
                return Err(Error(format!(
                    "interrupt {} could be {}'s",
                    interrupt.name,
                    names.join(" or ")
                )));
            }
        }
    }
    Ok(unassigned)
}

/// The interrupt's name in the peripheral's kind, if it is the peripheral's.
fn owns(
    atdf: &Device,
    peripheral: &Peripheral,
    interrupt: &microsim_atdf::Interrupt,
) -> Option<String> {
    let own = &peripheral.atdf.name;
    let name = &interrupt.name;
    if let Some(instance) = &interrupt.module_instance {
        return (instance == own).then(|| after(name, own).unwrap_or(name).to_owned());
    }
    if name == own {
        return Some(name.clone());
    }
    let module = &peripheral.atdf.module;
    let only_one = atdf.peripherals.iter().filter(|p| &p.module == module).count() == 1;
    let timer = own.strip_prefix("TC").map(|number| format!("TIMER{number}"));
    let prefixes = [Some(own), only_one.then_some(module), timer.as_ref()];
    for prefix in prefixes.into_iter().flatten() {
        if let Some(rest) = after(name, prefix) {
            return Some(rest.to_owned());
        }
    }
    let signal = peripheral.atdf.signals.iter().any(|signal| {
        signal.group != "P"
            && match signal.index {
                Some(index) => *name == format!("{}{index}", signal.group),
                None => *name == signal.group,
            }
    });
    signal.then(|| name.clone())
}

/// What follows `prefix` and an underscore in `name`.
fn after<'a>(name: &'a str, prefix: &str) -> Option<&'a str> {
    name.strip_prefix(prefix)?.strip_prefix('_').filter(|rest| !rest.is_empty())
}

/// A reset value in the format's notation: the ATDF's initial value, or
/// every digit undefined where it gives none.
fn reset(initial: Option<u32>, size: u32) -> String {
    let digits = (size / 4) as usize;
    match initial {
        Some(value) => format!("0x{value:0digits$X}"),
        None => format!("\"0x{}\"", "X".repeat(digits)),
    }
}

/// An address in hexadecimal, with at least two digits.
fn hex(value: u32) -> String {
    format!("0x{value:02X}")
}

/// A name as a TOML key: bare where TOML allows it, quoted otherwise.
fn key(name: &str) -> String {
    let bare = !name.is_empty()
        && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-');
    if bare { name.to_owned() } else { format!("{name:?}") }
}

/// A memory: its name, address space, start and size.
struct Memory {
    name: &'static str,
    space: String,
    start: u32,
    size: u32,
}

/// The device's flash, RAM and EEPROM: each segment of those types that is
/// not part of a larger one, as the boot sections are part of the flash.
fn memories(atdf: &Device) -> Vec<Memory> {
    let mut memories = Vec::new();
    for space in &atdf.address_spaces {
        for segment in &space.segments {
            let Some(&(_, name)) = MEMORIES.iter().find(|(kind, _)| *kind == segment.kind) else {
                continue;
            };
            let inside = space.segments.iter().any(|other| {
                other.kind == segment.kind
                    && other.size > segment.size
                    && other.start <= segment.start
                    && segment.start + segment.size <= other.start + other.size
            });
            if !inside {
                memories.push(Memory {
                    name,
                    space: space.id.clone(),
                    start: segment.start,
                    size: segment.size,
                });
            }
        }
    }
    memories
}

fn family(source: &str, memories: &[Memory]) -> String {
    let mut spaces: Vec<String> = Vec::new();
    for memory in memories {
        if !spaces.contains(&memory.space) {
            spaces.push(memory.space.clone());
        }
    }
    if !spaces.iter().any(|space| space == DATA) {
        spaces.push(DATA.to_owned());
    }
    let spaces: Vec<_> = spaces.iter().map(|space| format!("{space:?}")).collect();
    format!(
        "\
# Drafted by atdf2chipdesc from {source}.
# Every rule has to be checked against the datasheet.

spaces = [{}]
registers_in = \"{DATA}\"
register_size = 8
widths = [8]
# The ATDF numbers vectors from 0 for RESET, the datasheet from 1.
interrupt_base = 1
port = \"PORT{{port}}\"
byte_names = [\"L\", \"H\"]

# TODO: replace by the documents that the description is checked against.
[document.TODO]
revision = \"TODO\"
title = \"TODO\"
url = \"https://TODO\"
",
        spaces.join(", ")
    )
}

fn kind(source: &str, members: &[&Peripheral], notes: &mut Vec<String>) -> String {
    let first = members[0];
    let names: Vec<_> = members.iter().map(|p| &p.atdf.name[..]).collect();
    let mut text = format!(
        "# Drafted by atdf2chipdesc from {source}.\n# From {}. Nothing is checked.\n",
        names.join(", ")
    );
    if first.registers.iter().any(|register| register.reset.contains('X')) {
        text.push_str("# Where the ATDF gives no reset value, every bit is undefined.\n");
    }
    let mut interrupts: Vec<&str> = Vec::new();
    let mut signals: Vec<&str> = Vec::new();
    for peripheral in members {
        for (name, _) in &peripheral.interrupts {
            if !interrupts.contains(&&name[..]) {
                interrupts.push(name);
            }
        }
        for signal in &peripheral.signals {
            if !signals.contains(&&signal[..]) {
                signals.push(signal);
            }
        }
    }
    for peripheral in members {
        for name in &interrupts {
            if !peripheral.interrupts.iter().any(|(own, _)| own == name) {
                notes.push(format!(
                    "{} has no interrupt {name:?}, which others of its kind have: the draft does \
                     not load until it is numbered from the datasheet",
                    peripheral.atdf.name
                ));
            }
        }
    }
    if !signals.is_empty() {
        text.push_str("# The ATDF gives no directions: every signal is inout.\n");
    }
    text.push('\n');
    if !interrupts.is_empty() {
        let quoted: Vec<_> = interrupts.iter().map(|name| format!("{name:?}")).collect();
        writeln!(text, "interrupts = [{}]", quoted.join(", ")).unwrap();
    }
    if !signals.is_empty() {
        let entries: Vec<_> =
            signals.iter().map(|signal| format!("{} = \"inout\"", key(signal))).collect();
        writeln!(text, "signals = {{ {} }}", entries.join(", ")).unwrap();
    }
    if !interrupts.is_empty() || !signals.is_empty() {
        text.push('\n');
    }
    text.push_str("[register]\n");
    for register in &first.registers {
        let size =
            if register.size == 8 { String::new() } else { format!("size = {}, ", register.size) };
        writeln!(text, "{} = {{ {size}reset = {} }}", key(&register.pattern), register.reset)
            .unwrap();
    }
    text
}

fn chip_head(atdf: &Device, source: &str, memories: &[Memory]) -> String {
    let mut text = format!(
        "\
# Drafted by atdf2chipdesc from {source}.
# Nothing is checked.

name = {:?}
documents = [\"TODO\"]

# The ATDF says the architecture is {}. It does not give the instruction set.
[core.avr]
instruction_set = \"unknown\"

[memory]
",
        atdf.name, atdf.architecture
    );
    for memory in memories {
        writeln!(
            text,
            "{} = {{ space = {:?}, start = {}, size = {} }}",
            memory.name,
            memory.space,
            hex(memory.start),
            hex(memory.size)
        )
        .unwrap();
    }
    text
}

fn chip_peripheral(text: &mut String, peripheral: &Peripheral, kind: &str, first: &Peripheral) {
    writeln!(text, "\n[peripheral.{}]", key(&peripheral.atdf.name)).unwrap();
    writeln!(text, "kind = {kind:?}").unwrap();
    match &peripheral.n {
        Some(n) if n.chars().all(|c| c.is_ascii_digit()) => writeln!(text, "n = {n}").unwrap(),
        Some(n) => writeln!(text, "n = {n:?}").unwrap(),
        None => {}
    }
    if !peripheral.interrupts.is_empty() {
        let interrupts: Vec<_> = peripheral
            .interrupts
            .iter()
            .map(|(name, number)| format!("{} = {number}", key(name)))
            .collect();
        writeln!(text, "interrupts = {{ {} }}", interrupts.join(", ")).unwrap();
    }
    let resets: Vec<_> = peripheral
        .registers
        .iter()
        .filter(|own| {
            let kinds = first.registers.iter().find(|r| r.pattern == own.pattern);
            kinds.is_some_and(|kinds| kinds.reset != own.reset)
        })
        .map(|own| format!("{} = {}", key(&own.name), own.reset))
        .collect();
    if !resets.is_empty() {
        writeln!(text, "reset = {{ {} }}", resets.join(", ")).unwrap();
    }
    if !peripheral.registers.is_empty() {
        writeln!(text, "\n[peripheral.{}.at]", key(&peripheral.atdf.name)).unwrap();
        for register in &peripheral.registers {
            writeln!(text, "{} = {}", key(&register.name), hex(register.address)).unwrap();
        }
    }
}

fn chip_shared(text: &mut String, shared: &[Shared]) {
    if shared.is_empty() {
        return;
    }
    text.push_str("\n[shared]\n");
    for shared in shared {
        let register = &shared.register;
        let size =
            if register.size == 8 { String::new() } else { format!("size = {}, ", register.size) };
        let by: Vec<_> = shared.by.iter().map(|name| format!("{name:?}")).collect();
        writeln!(
            text,
            "{} = {{ at = {}, {size}reset = {}, by = [{}] }}",
            key(&register.name),
            hex(register.address),
            register.reset,
            by.join(", ")
        )
        .unwrap();
    }
}

/// Whether `pad` is a port's: P, a capital letter and a number.
fn is_port_pad(pad: &str) -> bool {
    let mut chars = pad.chars();
    chars.next() == Some('P')
        && chars.next().is_some_and(|c| c.is_ascii_uppercase())
        && !chars.as_str().is_empty()
        && chars.as_str().chars().all(|c| c.is_ascii_digit())
}

/// Each pad of a port and the signals the ATDF puts on it, in the ATDF's
/// order.
fn chip_pads(text: &mut String, peripherals: &[Peripheral], notes: &mut Vec<String>) {
    let mut pads: BTreeMap<(char, u32), (String, Vec<String>)> = BTreeMap::new();
    let mut elsewhere: Vec<String> = Vec::new();
    for peripheral in peripherals {
        for signal in &peripheral.atdf.signals {
            if !is_port_pad(&signal.pad) {
                let function = format!("{}.{}", peripheral.atdf.name, signal.group);
                elsewhere.push(format!("{function} on {}", signal.pad));
                continue;
            }
            let letter = signal.pad.chars().nth(1).unwrap();
            let bit = signal.pad[2..].parse().unwrap();
            let (_, functions) =
                pads.entry((letter, bit)).or_insert_with(|| (signal.pad.clone(), Vec::new()));
            if signal.group == "P" {
                continue;
            }
            let name = match signal.index {
                Some(index) => format!("{}{index}", signal.group),
                None => signal.group.clone(),
            };
            functions.push(format!("{}.{name}", peripheral.atdf.name));
        }
    }
    if !elsewhere.is_empty() {
        notes.push(format!(
            "the format has no pads outside ports, so the draft leaves out {}",
            elsewhere.join(", ")
        ));
    }
    if pads.is_empty() {
        return;
    }
    text.push_str("\n[pad]\n");
    for (name, functions) in pads.values() {
        let quoted: Vec<_> = functions.iter().map(|f| format!("{f:?}")).collect();
        writeln!(text, "{} = {{ functions = [{}] }}", key(name), quoted.join(", ")).unwrap();
    }
}

#[cfg(test)]
mod tests;
