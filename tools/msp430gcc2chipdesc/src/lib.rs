//! Drafting Microsim's descriptions of MSP430s from TI's msp430-gcc support
//! files.
//!
//! [`draft`] turns one chip's support files into a chip file, with a
//! described chip of the same family as its template: the reference. Nothing
//! in the draft is checked: each entry has to be compared with the data sheet
//! before a model may use it.
//!
//! The family's kind files are checked work, so the draft uses them where it
//! can. A kind matches the chip where TI's files have its registers, with `{n}`
//! replaced: all of them, or all but a quarter, as TI's headers leave some out.
//! Of the matches that claim one register, the one with the most registers
//! wins, so that a port with interrupts is not taken for one without. A
//! peripheral is at the base that most of its registers are at, by their
//! offsets in the kind, counting those the reference places at their offsets:
//! the others go to `at`. Its interrupts are TI's vectors of the names that
//! the reference's have. For an `n` that the reference has no instance of, one
//! occurrence of the reference's number in the name is replaced, where that
//! gives one vector of TI's that the reference does not use: so TIMER0_A0
//! gives TA1's TIMER1_A0, and not TA0's TIMER0_A1.
//!
//! The registers that no kind claims become a kind file each for the section
//! of the header they are in, with offsets from its lowest. TI's files give no
//! reset values, so each reads `X` until the manual's is written in. A
//! peripheral of the reference that has none of its registers in TI's files,
//! such as the MSP430FR2433's TLV, is copied as it is.
//!
//! The memories are TI's regions where the reference's are: one that starts
//! where a region of the reference's starts, and ends where one ends, or at
//! 10000h for the main memory that holds the vectors.
//!
//! The draft has no signals, parts, pads, supplies or parameters, and no
//! reset values that the chip file gives: those are written by hand.

use std::collections::BTreeMap;
use std::fmt::Write;
use std::path::Path;

use microsim_desc::Chip;
use microsim_msp430_gcc::Device;

/// A family's files, with the described chip that is the template.
pub struct Family<'a> {
    /// The family file.
    pub family: &'a str,
    /// Each kind file, with its name, such as `"port"`.
    pub kinds: Vec<(&'a str, &'a str)>,
    /// The reference's chip file.
    pub reference: &'a str,
}

/// A family's files as [`read`] reads them, which [`Files::family`] lends.
pub struct Files {
    /// The family file.
    pub family: String,
    /// Each kind file, with its name.
    pub kinds: Vec<(String, String)>,
    /// The reference's name in lower case, such as `"msp430g2553"`, as TI's
    /// files are named.
    pub reference_name: String,
    /// The reference's chip file.
    pub reference: String,
}

impl Files {
    /// The files, lent.
    pub fn family(&self) -> Family<'_> {
        Family {
            family: &self.family,
            kinds: self.kinds.iter().map(|(name, text)| (&name[..], &text[..])).collect(),
            reference: &self.reference,
        }
    }
}

/// The family in the directory `dir`, such as `msp430/chips/x2xx`: its
/// `family.toml`, its kind files, and the one chip file, which has a `name`.
pub fn read(dir: &Path) -> Result<Files, Error> {
    let read = |path: &Path| {
        std::fs::read_to_string(path).map_err(|e| Error(format!("{}: {e}", path.display())))
    };
    let family = read(&dir.join("family.toml"))?;
    let entries = std::fs::read_dir(dir).map_err(|e| Error(format!("{}: {e}", dir.display())))?;
    let mut paths: Vec<_> = entries.filter_map(|entry| Some(entry.ok()?.path())).collect();
    paths.sort();
    let (mut kinds, mut references) = (Vec::new(), Vec::new());
    for path in paths {
        let Some(stem) = path.file_stem().and_then(|stem| stem.to_str()) else { continue };
        if path.extension().is_none_or(|extension| extension != "toml") || stem == "family" {
            continue;
        }
        let text = read(&path)?;
        let table: toml::Table =
            text.parse().map_err(|e| Error(format!("{}: {e}", path.display())))?;
        match table.get("name").and_then(toml::Value::as_str) {
            Some(name) => references.push((name.to_lowercase(), text)),
            None => kinds.push((stem.to_owned(), text)),
        }
    }
    let count = references.len();
    let (Some((reference_name, reference)), 1) = (references.pop(), count) else {
        return Err(Error(format!("{} has {count} chip files, and needs one", dir.display())));
    };
    Ok(Files { family, kinds, reference_name, reference })
}

/// The files of a draft.
#[derive(Debug)]
pub struct Draft {
    /// Each file's name, such as `"msp430g2453.toml"`, and its text.
    pub files: Vec<(String, String)>,
    /// What a reader of the draft should know, such as a register that TI's
    /// files leave out. One line each.
    pub notes: Vec<String>,
}

/// Why the files cannot be drafted.
#[derive(Debug, PartialEq, Eq)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// The values of `{n}` that a draft tries: the MSP430s number their instances
/// from 0 and their ports from 1, and have a port J.
const NS: [&str; 13] = ["0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "J"];

/// A kind file's registers, by the names with `{n}`, and their offsets, none
/// for those that the chip places.
struct Kind {
    name: String,
    registers: Vec<(String, Option<u32>)>,
}

impl Kind {
    fn numbered(&self) -> bool {
        self.registers.iter().any(|(pattern, _)| pattern.contains("{n}"))
    }
}

/// A peripheral of the draft.
struct Peripheral {
    name: String,
    kind: String,
    n: Option<String>,
    base: u32,
    at: Vec<(String, u32)>,
    interrupts: Vec<(String, u32)>,
}

/// A match of a kind in TI's files, before the matches that claim one
/// register are settled.
struct Match<'a> {
    kind: &'a Kind,
    n: Option<&'static str>,
    /// The kind's registers that TI's files have, with their addresses.
    present: Vec<(String, u32, u32)>,
    missing: Vec<String>,
}

/// Draft the chip file of a chip from TI's files and a family's reference.
///
/// `target` is TI's files of the chip, which `name` names, such as
/// `"MSP430G2453"`. `reference` is TI's files of `family`'s reference. `source`
/// names the support files in the files' first comments, such as `"TI's
/// msp430-gcc-support-files 1.207"`.
pub fn draft(
    family: &Family,
    reference: &Device,
    target: &Device,
    name: &str,
    source: &str,
) -> Result<Draft, Error> {
    let chip = microsim_desc::load(family.family, &family.kinds, family.reference)
        .map_err(|error| Error(format!("the reference: {error}")))?;
    let raw: toml::Table = family
        .reference
        .parse()
        .map_err(|error| Error(format!("the reference's chip file: {error}")))?;
    let mut kinds = Vec::new();
    for &(name, text) in &family.kinds {
        kinds.push(kind(name, text)?);
    }
    let vectors = vector_base(&chip, reference)?;
    let mut notes = Vec::new();

    let mut peripherals = matched(&chip, &kinds, reference, target, &mut notes);
    for peripheral in &mut peripherals {
        peripheral.interrupts =
            interrupts(&chip, reference, target, vectors, peripheral, &mut notes);
    }
    peripherals.extend(copied(&chip, reference, &mut notes));
    let memories = memories(&chip, reference, target, &mut notes);
    let (drafted, files) = drafted_kinds(&kinds, target, &peripherals, &memories);
    for (kind, _) in &files {
        notes.push(format!("{kind}: a kind of TI's registers that no kind file has"));
    }
    peripherals.extend(drafted);
    peripherals.sort_by_key(|peripheral| (peripheral.base, peripheral.name.clone()));

    let used: Vec<u32> = peripherals
        .iter()
        .flat_map(|peripheral| peripheral.interrupts.iter().map(|&(_, number)| number))
        .collect();
    for vector in target.vectors.iter().filter(|vector| vector.name != "RESET_VECTOR") {
        let number = (vector.address - vectors) / 2;
        if !used.contains(&number) {
            notes.push(format!("{} ({number}): no peripheral's interrupt", vector.name));
        }
    }
    for key in ["revisions", "shared", "fuse", "lock"] {
        if raw.contains_key(key) {
            notes.push(format!("the reference has [{key}], which the draft leaves out"));
        }
    }
    if let Some(table) = raw.get("peripheral").and_then(toml::Value::as_table) {
        for (peripheral, entry) in table {
            if entry.get("reset").is_some() {
                notes.push(format!("the reference gives {peripheral} reset values of its own"));
            }
        }
    }

    let mut text = String::new();
    let lower = name.to_lowercase();
    writeln!(
        text,
        "# The {name}, drafted by msp430gcc2chipdesc from {source}, with the\n# {}'s \
         description as its template. Nothing in it is checked: compare each\n# entry with the \
         data sheet, and write the signals, parts, pads, supplies and\n# parameters by hand.\n",
        chip.name
    )
    .unwrap();
    writeln!(text, "name = \"{name}\"").unwrap();
    let documents: Vec<_> = chip.documents.iter().map(|document| &document.id[..]).collect();
    writeln!(text, "# TODO: these are the {}'s.\ndocuments = {documents:?}\n", chip.name).unwrap();
    if let Some(core) = raw.get("core").and_then(toml::Value::as_table) {
        for key in core.keys() {
            writeln!(text, "[core.{key}]\n").unwrap();
        }
    }
    text.push_str("[memory]\n");
    for (memory, start, size) in &memories {
        writeln!(text, "{memory} = {{ start = {start:#06X}, size = {size:#X} }}").unwrap();
    }
    for peripheral in &peripherals {
        text.push_str(&entry(peripheral));
    }
    let mut out = vec![(format!("{lower}.toml"), text)];
    out.extend(files.into_iter().map(|(kind, text)| (format!("{kind}.toml"), text)));
    Ok(Draft { files: out, notes })
}

/// The kind file `text`'s registers.
fn kind(name: &str, text: &str) -> Result<Kind, Error> {
    let table: toml::Table =
        text.parse().map_err(|error| Error(format!("kind file {name}: {error}")))?;
    let mut registers = Vec::new();
    let entries = table.get("register").and_then(toml::Value::as_table);
    for (pattern, entry) in entries.into_iter().flatten() {
        let by_variant = || {
            Error(format!(
                "kind file {name}: {pattern} has an offset by variant, which the draft does not \
                 take"
            ))
        };
        let offset = entry.get("offset").map(|offset| {
            let offset = offset.as_integer().and_then(|offset| u32::try_from(offset).ok());
            offset.ok_or_else(by_variant)
        });
        registers.push((pattern.clone(), offset.transpose()?));
    }
    Ok(Kind { name: name.to_owned(), registers })
}

/// The address of the reference's vector 0. The vector table ends at 0FFFFh
/// with a power of two of vectors: 32 at 0FFC0h, SLAU144K section 2.2.4, or
/// 64 at 0FF80h, SLAU445I section 1.3.6. Of those tables, it is the one at
/// which each of the reference's interrupts is at a vector of TI's.
fn vector_base(chip: &Chip, reference: &Device) -> Result<u32, Error> {
    let numbers: Vec<u32> = chip
        .peripherals
        .iter()
        .flat_map(|peripheral| peripheral.interrupts.iter().map(|interrupt| interrupt.number))
        .collect();
    let at_vector = |address: u32| reference.vectors.iter().any(|v| v.address == address);
    let fits = |&base: &u32| {
        numbers.iter().all(|&number| base + 2 * number < 0x10000 && at_vector(base + 2 * number))
    };
    let mut bases = (1..=10).map(|bits| 0x10000 - (2u32 << bits)).filter(fits);
    match (bases.next(), bases.next()) {
        (Some(base), None) => Ok(base),
        (None, _) => Err(Error("the reference's interrupts are at no vectors of TI's".into())),
        (Some(_), Some(_)) => {
            Err(Error("the reference's interrupts fit TI's vectors in more than one way".into()))
        }
    }
}

/// `pattern` with `n` in place of `{n}`.
fn named(pattern: &str, n: Option<&str>) -> String {
    match n {
        Some(n) => pattern.replace("{n}", n),
        None => pattern.to_owned(),
    }
}

/// The peripherals of the family's kinds that TI's files `target` have, by
/// the reference's names.
fn matched(
    chip: &Chip,
    kinds: &[Kind],
    reference: &Device,
    target: &Device,
    notes: &mut Vec<String>,
) -> Vec<Peripheral> {
    let address = |name: &str| target.registers.iter().find(|register| register.name == name);
    let mut matches = Vec::new();
    for kind in kinds.iter().filter(|kind| !kind.registers.is_empty()) {
        let ns: Vec<Option<&'static str>> = match kind.numbered() {
            true => NS.iter().copied().map(Some).collect(),
            false => vec![None],
        };
        for n in ns {
            let mut found = Match { kind, n, present: Vec::new(), missing: Vec::new() };
            for (pattern, _) in &kind.registers {
                let name = named(pattern, n);
                match address(&name) {
                    Some(register) => found.present.push((name, register.address, register.size)),
                    None => found.missing.push(name),
                }
            }
            let allowed = (kind.registers.len() / 4).max(1);
            if !found.present.is_empty() && found.missing.len() <= allowed {
                matches.push(found);
            }
        }
    }
    matches.sort_by(|a, b| {
        b.present.len().cmp(&a.present.len()).then_with(|| a.kind.name.cmp(&b.kind.name))
    });
    let mut claimed: Vec<String> = Vec::new();
    let mut peripherals = Vec::new();
    let mut seen_kinds: Vec<&str> = Vec::new();
    for found in matches {
        if found.present.iter().any(|(name, ..)| claimed.contains(name)) {
            continue;
        }
        claimed.extend(found.present.iter().map(|(name, ..)| name.clone()));
        let Some(peripheral) = placed(chip, &found) else { continue };
        for missing in &found.missing {
            notes.push(format!("{}: {missing} is not in TI's files", peripheral.name));
        }
        seen_kinds.push(&found.kind.name);
        peripherals.push(peripheral);
    }
    for peripheral in &chip.peripherals {
        let kind = &peripheral.kind;
        let described = kinds.iter().any(|k| &k.name == kind && !k.registers.is_empty());
        if described && !seen_kinds.contains(&&kind[..]) && !copies(peripheral, reference) {
            notes.push(format!("{}: the chip has no {kind}", peripheral.name));
        }
    }
    peripherals
}

/// The peripheral that `found` is, at its base, named and with the place of
/// its registers as the reference's of its kind have them.
fn placed(chip: &Chip, found: &Match) -> Option<Peripheral> {
    let of_kind = chip.peripherals.iter().filter(|p| p.kind == found.kind.name);
    let reference: Vec<_> = of_kind.collect();
    let model = reference.iter().find(|p| p.n.as_deref() == found.n).or(reference.first());
    let offset = |name: &str| {
        let pattern =
            found.kind.registers.iter().find(|(pattern, _)| named(pattern, found.n) == name)?;
        pattern.1
    };
    // The registers that the reference has at their offsets.
    let regular = |name: &str| {
        let (pattern, offset) =
            found.kind.registers.iter().find(|(pattern, _)| named(pattern, found.n) == name)?;
        let Some(offset) = offset else { return Some(false) };
        let model = model?;
        let theirs = named(pattern, model.n.as_deref());
        let register = model.registers.iter().find(|r| r.name == theirs)?;
        Some(register.address == model.base? + offset)
    };
    let mut bases: BTreeMap<u32, usize> = BTreeMap::new();
    for (name, address, _) in &found.present {
        if regular(name) != Some(false)
            && let Some(base) = offset(name).and_then(|offset| address.checked_sub(offset))
        {
            *bases.entry(base).or_default() += 1;
        }
    }
    let base = bases.iter().max_by_key(|&(&base, &count)| (count, std::cmp::Reverse(base)))?.0;
    let at = found
        .present
        .iter()
        .filter(|(name, address, _)| offset(name).is_none_or(|offset| base + offset != *address))
        .map(|(name, address, _)| (name.clone(), *address))
        .collect();
    let name = match (model, found.n) {
        (Some(model), n) => match (&model.n, n) {
            (Some(theirs), Some(n)) => match model.name.rfind(&theirs[..]) {
                Some(i) => format!("{}{n}{}", &model.name[..i], &model.name[i + theirs.len()..]),
                None => format!("{}{n}", model.name),
            },
            _ => model.name.clone(),
        },
        (None, n) => format!("{}{}", found.kind.name.to_uppercase(), n.unwrap_or("")),
    };
    Some(Peripheral {
        name,
        kind: found.kind.name.clone(),
        n: found.n.map(str::to_owned),
        base: *base,
        at,
        interrupts: Vec::new(),
    })
}

/// The interrupts of `peripheral`: TI's vectors of the names that the
/// reference's have.
fn interrupts(
    chip: &Chip,
    reference: &Device,
    target: &Device,
    vectors: u32,
    peripheral: &Peripheral,
    notes: &mut Vec<String>,
) -> Vec<(String, u32)> {
    let vector_at = |address: u32| reference.vectors.iter().find(|v| v.address == address);
    let number_of = |name: &str| {
        let vector = target.vectors.iter().find(|vector| vector.name == name)?;
        Some((vector.address - vectors) / 2)
    };
    let of_kind: Vec<_> = chip.peripherals.iter().filter(|p| p.kind == peripheral.kind).collect();
    let Some(first) = of_kind.first() else {
        notes.push(format!(
            "{}: no peripheral of the reference is a {}, so the draft names it by the kind and \
             gives it no interrupts",
            peripheral.name, peripheral.kind
        ));
        return Vec::new();
    };
    let mut interrupts = Vec::new();
    for interrupt in &first.interrupts {
        // The vectors' names that the reference's peripherals of the kind
        // have, with their n.
        let theirs: Vec<(Option<&str>, &str)> = of_kind
            .iter()
            .filter_map(|p| {
                let i = p.interrupts.iter().find(|i| i.name == interrupt.name)?;
                Some((p.n.as_deref(), &vector_at(vectors + 2 * i.number)?.name[..]))
            })
            .collect();
        let n = peripheral.n.as_deref();
        // Whether the reference's peripherals of the kind have the vector
        // `name`: then it is theirs, and not another instance's.
        let named_by_reference = |name: &str| {
            of_kind.iter().any(|p| {
                p.interrupts
                    .iter()
                    .any(|i| vector_at(vectors + 2 * i.number).is_some_and(|v| v.name == name))
            })
        };
        let mut candidates: Vec<String> = match theirs.iter().find(|(theirs, _)| *theirs == n) {
            Some((_, name)) => vec![(*name).to_owned()],
            None => theirs
                .iter()
                .flat_map(|&(theirs, name)| replacements(name, theirs, n))
                .filter(|name| number_of(name).is_some() && !named_by_reference(name))
                .collect(),
        };
        candidates.sort();
        candidates.dedup();
        match &candidates[..] {
            [name] => match number_of(name) {
                Some(number) => interrupts.push((interrupt.name.clone(), number)),
                None => notes.push(format!(
                    "{}: TI's files have no {name} for its interrupt {}",
                    peripheral.name, interrupt.name
                )),
            },
            [] => notes.push(format!(
                "{}: no vector of TI's for its interrupt {}",
                peripheral.name, interrupt.name
            )),
            _ => notes.push(format!(
                "{}: its interrupt {} may be any of {}",
                peripheral.name,
                interrupt.name,
                candidates.join(", ")
            )),
        }
    }
    interrupts
}

/// `name` with each one occurrence of `theirs` replaced by `n`.
fn replacements(name: &str, theirs: Option<&str>, n: Option<&str>) -> Vec<String> {
    let (Some(theirs), Some(n)) = (theirs, n) else { return Vec::new() };
    name.match_indices(theirs)
        .map(|(i, _)| format!("{}{n}{}", &name[..i], &name[i + theirs.len()..]))
        .collect()
}

/// Whether `peripheral` of the reference has registers, and none of them in
/// its support files `reference`, so that the draft copies it.
fn copies(peripheral: &microsim_desc::Peripheral, reference: &Device) -> bool {
    let in_theirs = |name: &str| reference.registers.iter().any(|r| r.name == name);
    !peripheral.registers.is_empty() && !peripheral.registers.iter().any(|r| in_theirs(&r.name))
}

/// The reference's peripherals that have none of their registers in its
/// support files, as they are.
fn copied(chip: &Chip, reference: &Device, notes: &mut Vec<String>) -> Vec<Peripheral> {
    let mut peripherals = Vec::new();
    for peripheral in chip.peripherals.iter().filter(|p| copies(p, reference)) {
        let Some(base) = peripheral.base else { continue };
        notes.push(format!(
            "{}: copied from the reference, as TI's files have none of its registers",
            peripheral.name
        ));
        peripherals.push(Peripheral {
            name: peripheral.name.clone(),
            kind: peripheral.kind.clone(),
            n: peripheral.n.clone(),
            base,
            at: Vec::new(),
            interrupts: peripheral.interrupts.iter().map(|i| (i.name.clone(), i.number)).collect(),
        });
    }
    peripherals
}

/// The memories, by the reference's names, with their starts and sizes: TI's
/// regions where the reference's are.
fn memories(
    chip: &Chip,
    reference: &Device,
    target: &Device,
    notes: &mut Vec<String>,
) -> Vec<(String, u32, u32)> {
    let end = |region: &microsim_msp430_gcc::Memory| region.origin + region.length;
    let mut memories = Vec::new();
    for memory in &chip.memories {
        let Some(size) = memory.size else { continue };
        let (start, stop) = (memory.start, memory.start + size);
        let starts: Vec<_> = reference.memories.iter().filter(|r| r.origin == start).collect();
        let ends: Vec<_> = reference.memories.iter().filter(|r| end(r) == stop).collect();
        let first = starts.iter().find(|r| end(r) == stop).or_else(|| starts.first());
        let last = ends.iter().find(|r| r.origin == start).or_else(|| ends.first());
        let (Some(first), Some(last)) = (first, last) else {
            notes.push(format!("memory {}: no region of TI's for the reference's", memory.name));
            continue;
        };
        let region = |name: &str| target.memories.iter().find(|region| region.name == name);
        match (region(&first.name), region(&last.name)) {
            (Some(first), Some(last)) if end(last) > first.origin => {
                memories.push((memory.name.clone(), first.origin, end(last) - first.origin));
            }
            _ => notes.push(format!(
                "memory {}: TI's files have no {} to {}",
                memory.name, first.name, last.name
            )),
        }
    }
    memories
}

/// The kinds of the registers that no peripheral has, by the section of the
/// header they are in, with their peripherals.
fn drafted_kinds(
    kinds: &[Kind],
    target: &Device,
    peripherals: &[Peripheral],
    memories: &[(String, u32, u32)],
) -> (Vec<Peripheral>, Vec<(String, String)>) {
    // The addresses that the peripherals take, by their kinds' offsets.
    let mut taken: Vec<u32> = Vec::new();
    for peripheral in peripherals {
        if let Some(kind) = kinds.iter().find(|kind| kind.name == peripheral.kind) {
            for (pattern, offset) in &kind.registers {
                let name = named(pattern, peripheral.n.as_deref());
                let at = peripheral.at.iter().find(|(at, _)| *at == name).map(|&(_, a)| a);
                taken.extend(at.or(offset.map(|offset| peripheral.base + offset)));
            }
        }
    }
    let in_memory = |address: u32| {
        memories.iter().any(|&(_, start, size)| (start..start + size).contains(&address))
    };
    let mut sections: BTreeMap<&str, Vec<&microsim_msp430_gcc::Register>> = BTreeMap::new();
    for register in &target.registers {
        let bytes = register.size.div_ceil(8);
        let covered = (register.address..register.address + bytes).any(|a| taken.contains(&a));
        if !covered && !in_memory(register.address) {
            sections.entry(&register.section).or_default().push(register);
        }
    }
    let mut drafted = Vec::new();
    let mut files = Vec::new();
    for (section, registers) in sections {
        let mut slug: String = section
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_lowercase() } else { '_' })
            .collect();
        slug = slug.split('_').filter(|part| !part.is_empty()).collect::<Vec<_>>().join("_");
        if slug.is_empty() {
            slug = "unsectioned".into();
        }
        while kinds.iter().any(|kind| kind.name == slug) || files.iter().any(|(k, _)| *k == slug) {
            slug.push_str("_ti");
        }
        let base = registers.iter().map(|r| r.address).min().unwrap_or(0);
        let mut text = format!(
            "# The registers of \"{section}\" in TI's header, drafted by msp430gcc2chipdesc. TI's\n# \
             files give no reset values: each is X until the manual's is written in.\n\n[register]\n"
        );
        for register in &registers {
            writeln!(
                text,
                "{} = {{ offset = {:#04X}, size = {}, reset = \"0x{}\" }}",
                register.name,
                register.address - base,
                register.size,
                "X".repeat(register.size.div_ceil(4) as usize)
            )
            .unwrap();
        }
        drafted.push(Peripheral {
            name: slug.to_uppercase(),
            kind: slug.clone(),
            n: None,
            base,
            at: Vec::new(),
            interrupts: Vec::new(),
        });
        files.push((slug, text));
    }
    (drafted, files)
}

/// The chip file's entry of `peripheral`.
fn entry(peripheral: &Peripheral) -> String {
    let mut text = format!("\n[peripheral.{}]\nkind = \"{}\"\n", peripheral.name, peripheral.kind);
    if let Some(n) = &peripheral.n {
        match n.parse::<u32>() {
            Ok(number) => writeln!(text, "n = {number}").unwrap(),
            Err(_) => writeln!(text, "n = \"{n}\"").unwrap(),
        }
    }
    writeln!(text, "base = {:#06X}", peripheral.base).unwrap();
    let table = |entries: Vec<String>| format!("{{ {} }}", entries.join(", "));
    if !peripheral.at.is_empty() {
        let at = peripheral.at.iter().map(|(name, address)| format!("{name} = {address:#06X}"));
        writeln!(text, "at = {}", table(at.collect())).unwrap();
    }
    if !peripheral.interrupts.is_empty() {
        let interrupts =
            peripheral.interrupts.iter().map(|(name, number)| format!("{name} = {number}"));
        writeln!(text, "interrupts = {}", table(interrupts.collect())).unwrap();
    }
    text
}

#[cfg(test)]
mod tests;
