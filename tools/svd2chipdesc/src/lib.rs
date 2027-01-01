//! Drafting Microsim's chip descriptions from a vendor's SVD.
//!
//! [`draft`] turns an SVD into a family file, a kind file for each kind of
//! peripheral and a chip file, in the format of `microsim-desc`. Nothing
//! in the draft is checked: each entry has to be compared with the manual
//! before a model may use it.
//!
//! The draft holds what an SVD has: peripherals, their registers and their
//! interrupts. It has no gates, pads, packages or parts, and the SVD gives
//! little of the core, so those are written by hand.
//!
//! Peripherals of one SVD group become one kind if their registers have the
//! same names, offsets and sizes. A group whose peripherals differ, such as
//! ST's `TIM`, becomes one kind for each register layout, named after its
//! first peripheral, and the draft says so in its notes. Where the SVD gives
//! alternate views of one register, the draft keeps one entry under their
//! common name, with the others in a comment. A reset value claims only the
//! bits the SVD's reset mask covers.

use std::collections::BTreeMap;
use std::fmt::Write;

use microsim_svd::Device;

/// The files of a draft.
#[derive(Debug)]
pub struct Draft {
    /// Each file's name, such as `"usart.toml"`, and its text.
    pub files: Vec<(String, String)>,
    /// What a reader of the draft should know, such as a group that was
    /// split into several kinds. One line each.
    pub notes: Vec<String>,
}

/// Why an SVD cannot be drafted.
#[derive(Debug, PartialEq, Eq)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// One register as a kind file gives it.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Register {
    name: String,
    offset: u32,
    size: u32,
    reset: String,
    /// The other views of it, by their SVD names, with their reset values.
    views: Vec<(String, String)>,
}

/// One peripheral, its registers named as in a kind file.
struct Peripheral<'a> {
    svd: &'a microsim_svd::Peripheral,
    group: String,
    registers: Vec<Register>,
    /// Each interrupt's name in its kind, such as `"global"`, and number.
    interrupts: Vec<(String, u32)>,
}

impl Peripheral<'_> {
    /// What makes two peripherals one kind: their registers' names, offsets
    /// and sizes.
    fn layout(&self) -> Vec<(&str, u32, u32)> {
        self.registers.iter().map(|r| (&r.name[..], r.offset, r.size)).collect()
    }
}

/// Draft the description of the device `svd` describes. `source` names the
/// SVD in the files' first comments, such as `"ST's STM32C031.svd, pack
/// 1.2.0"`.
pub fn draft(svd: &Device, source: &str) -> Result<Draft, Error> {
    let mut notes = Vec::new();
    let register_size =
        most_common(svd.peripherals.iter().flat_map(|p| &p.registers).map(|r| r.size))
            .unwrap_or(32);
    let peripherals: Vec<Peripheral> =
        svd.peripherals.iter().map(|p| describe(p, svd)).collect::<Result<_, _>>()?;

    // Kinds: by group, then by register layout.
    let mut kinds: BTreeMap<String, Vec<&Peripheral>> = BTreeMap::new();
    let mut groups: BTreeMap<&str, Vec<&Peripheral>> = BTreeMap::new();
    for peripheral in &peripherals {
        groups.entry(&peripheral.group).or_default().push(peripheral);
    }
    for (group, members) in groups {
        let mut layouts: Vec<Vec<&Peripheral>> = Vec::new();
        for peripheral in members {
            match layouts.iter_mut().find(|same| same[0].layout() == peripheral.layout()) {
                Some(same) => same.push(peripheral),
                None => layouts.push(vec![peripheral]),
            }
        }
        if layouts.len() == 1 {
            kinds.insert(group.to_lowercase(), layouts.pop().unwrap());
            continue;
        }
        let mut names = Vec::new();
        for same in layouts {
            let name = same[0].svd.name.to_lowercase();
            let members: Vec<_> = same.iter().map(|p| &p.svd.name[..]).collect();
            names.push(format!("{name} ({})", members.join(", ")));
            kinds.insert(name, same);
        }
        notes.push(format!(
            "group {group} has peripherals with different registers, so it is split into kinds: {}",
            names.join("; ")
        ));
    }

    let mut files = Vec::new();
    files.push(("family.toml".to_owned(), family(source, register_size)));
    let mut chip = chip_head(svd, source);
    let mut kind_of = BTreeMap::new();
    for (name, members) in &kinds {
        files.push((format!("{name}.toml"), kind(source, register_size, members, &mut notes)?));
        for peripheral in members {
            kind_of.insert(&peripheral.svd.name[..], (name, members[0]));
        }
    }
    for peripheral in &peripherals {
        let (kind, first) = kind_of[&peripheral.svd.name[..]];
        chip_peripheral(&mut chip, peripheral, kind, first);
    }
    files.push((format!("{}.toml", svd.name.to_lowercase()), chip));
    Ok(Draft { files, notes })
}

/// The value that occurs most often, the first to occur on a tie.
fn most_common(values: impl Iterator<Item = u32>) -> Option<u32> {
    let mut counts: Vec<(u32, usize)> = Vec::new();
    for value in values {
        match counts.iter_mut().find(|(seen, _)| *seen == value) {
            Some((_, count)) => *count += 1,
            None => counts.push((value, 1)),
        }
    }
    let mut best: Option<(u32, usize)> = None;
    for (value, count) in counts {
        if best.is_none_or(|(_, most)| count > most) {
            best = Some((value, count));
        }
    }
    best.map(|(value, _)| value)
}

/// A peripheral's registers and interrupts, named as in a kind file.
fn describe<'a>(
    svd: &'a microsim_svd::Peripheral,
    device: &Device,
) -> Result<Peripheral<'a>, Error> {
    let group = svd.group_name.clone().unwrap_or_else(|| svd.name.clone());
    let short = |name: &str| strip_prefix(name, &svd.name, &group).to_owned();

    // Alternate views of a register: each SVD register an alternate points
    // at, with the alternates.
    let mut views: BTreeMap<&str, Vec<&microsim_svd::Register>> = BTreeMap::new();
    for register in &svd.registers {
        if let Some(target) = &register.alternate_register {
            if !svd.registers.iter().any(|r| &r.name == target) {
                return Err(Error(format!(
                    "{}'s {} is an alternate of {target}, which it does not have",
                    svd.name, register.name
                )));
            }
            views.entry(target).or_default().push(register);
        }
    }
    let mut registers = Vec::new();
    for register in svd.registers.iter().filter(|r| r.alternate_register.is_none()) {
        let others = views.get(&register.name[..]).cloned().unwrap_or_default();
        let mut names: Vec<String> = vec![short(&register.name)];
        names.extend(others.iter().map(|other| short(&other.name)));
        if let Some(other) = others.iter().find(|other| other.offset != register.offset) {
            return Err(Error(format!(
                "{}'s {} is an alternate of {} at another offset",
                svd.name, other.name, register.name
            )));
        }
        registers.push(Register {
            name: common_name(&names),
            offset: register.offset,
            size: register.size,
            reset: reset(register.reset_value, register.reset_mask, register.size),
            views: others
                .iter()
                .map(|other| {
                    (other.name.clone(), reset(other.reset_value, other.reset_mask, other.size))
                })
                .collect(),
        });
    }
    registers.sort_by_key(|register| register.offset);
    if let Some(pair) = registers.windows(2).find(|pair| pair[0].name == pair[1].name) {
        return Err(Error(format!("{} has two registers named {}", svd.name, pair[0].name)));
    }
    let interrupts = svd
        .interrupts
        .iter()
        .map(|interrupt| (interrupt_name(&interrupt.name, svd, device), interrupt.value))
        .collect();
    Ok(Peripheral { svd, group, registers, interrupts })
}

/// The name in its kind of the interrupt that the SVD calls `name`.
///
/// `global` is one named after the peripheral, as `USART2`, or its only one
/// if it is named after all the peripherals that share it, as Nordic's
/// `UART0_UARTE0`. Another one loses the peripheral's name in front, as `BRK`
/// of `TIM1_BRK`.
fn interrupt_name(name: &str, peripheral: &microsim_svd::Peripheral, device: &Device) -> String {
    let own = &peripheral.name[..];
    let shared = peripheral.interrupts.len() == 1
        && name.split('_').any(|part| part == own)
        && name.split('_').all(|part| device.peripheral(part).is_some());
    if name == own || shared {
        return "global".to_owned();
    }
    match name.strip_prefix(own).and_then(|rest| rest.strip_prefix('_')) {
        Some(rest) => rest.to_owned(),
        None => name.to_owned(),
    }
}

/// A register's name without the peripheral's or the group's name and an
/// underscore in front, as ST writes `GPIOA_MODER` and `USART_CR1`.
fn strip_prefix<'a>(name: &'a str, peripheral: &str, group: &str) -> &'a str {
    for prefix in [peripheral, group] {
        if let Some(rest) = name.strip_prefix(prefix).and_then(|rest| rest.strip_prefix('_'))
            && !rest.is_empty()
        {
            return rest;
        }
    }
    name
}

/// The name that alternate views of one register share: the longest common
/// start of their names that ends before an underscore or at the end of a
/// name, such as `CR1` for `CR1_enabled` and `CR1_disabled`.
fn common_name(names: &[String]) -> String {
    let first = &names[0];
    let mut length = first.len();
    for name in &names[1..] {
        length = length.min(first.bytes().zip(name.bytes()).take_while(|(a, b)| a == b).count());
    }
    let ends_a_word = |at: usize| {
        names.iter().all(|name| name.len() == at || name.as_bytes().get(at) == Some(&b'_'))
    };
    while length > 0 && !ends_a_word(length) {
        length -= 1;
    }
    if length == 0 { first.clone() } else { first[..length].to_owned() }
}

/// A reset value in the format's notation: an integer if the mask covers
/// every bit, in hexadecimal with X for each digit the mask leaves out if it
/// covers whole digits, and in binary with X for each bit otherwise.
fn reset(value: u32, mask: u32, size: u32) -> String {
    let all = if size == 32 { u32::MAX } else { (1 << size) - 1 };
    let whole_digits = (0..size / 4).all(|digit| matches!((mask >> (digit * 4)) & 0xF, 0 | 0xF));
    let bits = if whole_digits { 4 } else { 1 };
    let digits = size / bits;
    let mut text = String::new();
    for digit in (0..digits).rev() {
        let shift = digit * bits;
        let part = (1 << bits) - 1;
        if (mask >> shift) & part == part {
            write!(text, "{:X}", (value >> shift) & part).unwrap();
        } else {
            text.push('X');
        }
        if digit % 4 == 0 && digit != 0 {
            text.push('_');
        }
    }
    match (mask & all == all, bits) {
        (true, _) => format!("0x{text}"),
        (false, 4) => format!("\"0x{text}\""),
        (false, _) => format!("\"0b{text}\""),
    }
}

/// A number in hexadecimal, its digits grouped by four, padded to `digits`.
fn hex(value: u32, digits: usize) -> String {
    let text = format!("{value:0digits$X}");
    let mut grouped = String::new();
    for (index, digit) in text.chars().enumerate() {
        if index > 0 && (text.len() - index) % 4 == 0 {
            grouped.push('_');
        }
        grouped.push(digit);
    }
    format!("0x{grouped}")
}

/// A name as a TOML key: bare where TOML allows it, quoted otherwise.
fn key(name: &str) -> String {
    let bare = !name.is_empty()
        && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-');
    if bare { name.to_owned() } else { format!("{name:?}") }
}

fn family(source: &str, register_size: u32) -> String {
    format!(
        "\
# Drafted by svd2chipdesc from {source}.
# Every rule has to be checked against the manual.

spaces = [\"main\"]
registers_in = \"main\"
register_size = {register_size}
# The narrowest choice: the SVD does not say which accesses registers take.
widths = [{register_size}]
interrupt_base = 0
port = \"GPIO{{port}}\"

# TODO: replace by the documents that the description is checked against.
[document.TODO]
revision = \"TODO\"
title = \"TODO\"
url = \"https://TODO\"
"
    )
}

fn kind(
    source: &str,
    register_size: u32,
    members: &[&Peripheral],
    notes: &mut Vec<String>,
) -> Result<String, Error> {
    let first = members[0];
    let names: Vec<_> = members.iter().map(|p| &p.svd.name[..]).collect();
    let mut text = format!(
        "# Drafted by svd2chipdesc from {source}.\n# From {}. Nothing is checked.\n\n",
        names.join(", ")
    );
    for register in first.registers.iter().filter(|register| !register.views.is_empty()) {
        let views: Vec<_> = register.views.iter().map(|(name, _)| &name[..]).collect();
        notes.push(format!(
            "{}'s {} stands for the alternate views {}",
            first.svd.name,
            register.name,
            views.join(", ")
        ));
    }
    let mut interrupts: Vec<&str> = Vec::new();
    for peripheral in members {
        for (name, _) in &peripheral.interrupts {
            if !interrupts.contains(&&name[..]) {
                interrupts.push(name);
            }
        }
    }
    for peripheral in members {
        let missing: Vec<_> = interrupts
            .iter()
            .filter(|&&name| !peripheral.interrupts.iter().any(|(own, _)| own == name))
            .collect();
        if !missing.is_empty() {
            for name in missing {
                notes.push(format!(
                    "{} lists no interrupt {name:?}, which others of its kind have: the draft \
                     does not load until it is numbered from the manual",
                    peripheral.svd.name
                ));
            }
        }
    }
    if !interrupts.is_empty() {
        let quoted: Vec<_> = interrupts.iter().map(|name| format!("{name:?}")).collect();
        writeln!(text, "interrupts = [{}]\n", quoted.join(", ")).unwrap();
    }
    text.push_str("[register]\n");
    for register in &first.registers {
        for (name, reset) in &register.views {
            writeln!(text, "# The SVD also gives the view {name},\n# which resets to {reset}.")
                .unwrap();
        }
        let size = if register.size == register_size {
            String::new()
        } else {
            format!(", size = {0}, widths = [{0}]", register.size)
        };
        writeln!(
            text,
            "{} = {{ offset = {}{size}, reset = {} }}",
            key(&register.name),
            hex(register.offset, 2),
            register.reset
        )
        .unwrap();
    }
    Ok(text)
}

fn chip_head(svd: &Device, source: &str) -> String {
    let interrupts =
        svd.peripherals.iter().flat_map(|p| &p.interrupts).map(|i| i.value + 1).max().unwrap_or(0);
    let (cpu, revision, priority_bits) = match &svd.cpu {
        Some(cpu) => (&cpu.name[..], &cpu.revision[..], cpu.nvic_prio_bits),
        None => ("none", "none", 0),
    };
    format!(
        "\
# Drafted by svd2chipdesc from {source}.
# Nothing is checked.

name = {:?}
documents = [\"TODO\"]

# The SVD says the CPU is {cpu}, revision {revision}. It gives no CPUID, VTOR,
# multiplier, SysTick or clock: those are 0 until written from the manual.
# The interrupt count is one past the highest the SVD lists.
[core.arm]
cpuid = 0
priority_bits = {priority_bits}
interrupts = {interrupts}
vtor = false
multiply_cycles = 0
reset_hz = 0

# The SVD gives no memories.
[memory]
",
        svd.name
    )
}

fn chip_peripheral(text: &mut String, peripheral: &Peripheral, kind: &str, first: &Peripheral) {
    let svd = peripheral.svd;
    writeln!(text, "\n[peripheral.{}]", key(&svd.name)).unwrap();
    writeln!(text, "kind = {kind:?}").unwrap();
    writeln!(text, "base = {}", hex(svd.base_address, 8)).unwrap();
    let end = svd.address_blocks.iter().map(|block| block.offset + block.size).max();
    if let Some(end) = end {
        writeln!(text, "size = {}", hex(end, 1)).unwrap();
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
        .zip(&first.registers)
        .filter(|(own, kinds)| own.reset != kinds.reset)
        .map(|(own, _)| format!("{} = {}", key(&own.name), own.reset))
        .collect();
    if !resets.is_empty() {
        writeln!(text, "reset = {{ {} }}", resets.join(", ")).unwrap();
    }
}

#[cfg(test)]
mod tests;
