//! The half of a page that comes from the description.

use std::collections::BTreeMap;
use std::fmt::Display;

use microsim_core::param::{Limits, Row, Values};
use microsim_core::part::Document;
use microsim_core::units::Voltage;
use microsim_desc::{Chip, Function, Fuse, Parameter, Role, Supply};
use microsim_parts::description::Description;
use microsim_registry::registry::{Family, Listing};

use crate::subject::{Described, Subject};

/// Everything that the description of `subject` says, under headings of
/// `level`.
pub fn tables(subject: &Subject, level: usize) -> String {
    let listings = &subject.listings[..];
    let mut sections = match subject.described() {
        Described::Chip(chip) => chip_sections(chip, subject.family, listings),
        Described::Part(part) => part_sections(part, listings),
    };
    sections.push(("Documents", documents(listings[0].documents())));
    let marks = "#".repeat(level);
    let sections = sections.into_iter().filter(|(_, body)| !body.is_empty());
    sections.map(|(title, body)| format!("{marks} {title}\n\n{body}\n")).collect()
}

type Sections = Vec<(&'static str, String)>;

fn chip_sections(chip: &Chip, family: Family, listings: &[&Listing]) -> Sections {
    let fuses = match family {
        Family::Avr => "Fuses",
        _ => "Option bytes",
    };
    vec![
        ("Ordering codes", chip_codes(chip, listings)),
        ("Memories", memories(chip)),
        ("Silicon revisions", revisions(chip)),
        ("Supplies", chip_supplies(chip, listings)),
        ("Pins", chip_pins(chip, family, listings)),
        ("Parameters", chip_parameters(chip, listings)),
        (fuses, fuse_table(chip, listings)),
    ]
}

fn part_sections(part: &Description, listings: &[&Listing]) -> Sections {
    let codes = listings.iter().map(|one| vec![code(one.name()), one.package().to_owned()]);
    let contents = part.contents.map_or_else(String::new, |contents| {
        let new = contents.new.map_or_else(
            || "The datasheet does not say what a new one holds, so a test has to.".to_owned(),
            |byte| format!("A new one has every byte at `0x{byte:02X}`."),
        );
        format!("It holds {} bytes. {new}\n", contents.bytes)
    });
    vec![
        ("Ordering codes", table(&["Code", "Package"], codes)),
        ("Supplies", part_supplies(part)),
        ("Pins", part_pins(part)),
        ("Contents", contents),
        ("Parameters", part_parameters(part)),
    ]
}

// Ordering codes.

fn chip_codes(chip: &Chip, listings: &[&Listing]) -> String {
    let parts = || listings.iter().filter_map(|listing| chip.part(listing.name()));
    // The memories whose size is not the same for all.
    let sizes: BTreeMap<&String, ()> =
        parts().flat_map(|part| part.memory.keys()).map(|memory| (memory, ())).collect();
    let mut head = vec!["Code", "Package"];
    head.extend(sizes.keys().map(|memory| memory.as_str()));
    let rows = parts().map(|part| {
        let mut row = vec![code(&part.name), part.package.clone()];
        row.extend(sizes.keys().map(|&memory| part.memory.get(memory).map_or("".into(), size)));
        row
    });
    let mut text = table(&head, rows);

    // What else a part has of its own.
    let own = parts().flat_map(|part| {
        let supplies = part.supplies.iter().map(|(name, range)| (name.clone(), limits(range)));
        let speeds = part.speeds.iter().map(|(name, speed)| {
            let points = speed.points().iter().map(|(volts, hz)| format!("{hz} at {volts}"));
            (name.clone(), format!("up to {}", points.collect::<Vec<_>>().join(", ")))
        });
        let parameters = part.parameters.iter().filter(|own| own.checked);
        let parameters = parameters.map(|own| (own.symbol.clone(), values(&own.values)));
        let bytes = part.fuses.iter().chain(&part.locks);
        let bytes = bytes.map(|(name, value)| (name.clone(), format!("shipped as 0x{value:02X}")));
        let output = part.output.iter().map(|kind| ("outputs".to_owned(), kind.clone()));
        let own = supplies.chain(speeds).chain(parameters).chain(bytes).chain(output);
        own.map(|(what, value)| vec![code(&part.name), code(&what), plain(&value)])
    });
    let own: Vec<_> = own.collect();
    if !own.is_empty() {
        text += "\nWhere a part differs from what follows:\n\n";
        text += &table(&["Code", "What", "Its own"], own);
    }
    text
}

// Memories and revisions.

fn memories(chip: &Chip) -> String {
    let rows = chip.memories.iter().filter(|memory| memory.checked).map(|memory| {
        let bytes = memory.size.as_ref().map_or_else(|| "see above".to_owned(), size);
        vec![code(&memory.name), plain(&memory.space), format!("`0x{:X}`", memory.start), bytes]
    });
    table(&["Memory", "Address space", "First address", "Size"], rows)
}

fn revisions(chip: &Chip) -> String {
    let names: Vec<_> = chip.revisions.iter().map(|revision| code(&revision.name)).collect();
    match &names[..] {
        [] => String::new(),
        names => format!("The chip can be built as {}.\n", names.join(", ")),
    }
}

// Supplies.

fn chip_supplies(chip: &Chip, listings: &[&Listing]) -> String {
    let packages = packages(listings);
    let rows = chip.supplies.iter().map(|supply| {
        let [minimum, typical, maximum] = supply.range.as_ref().map(three).unwrap_or_default();
        let mut row = vec![code(&supply.name), role(supply).to_owned(), minimum, typical, maximum];
        row.extend(packages.iter().map(|package| {
            let pins = package.pinout.supplies.iter();
            numbers(pins.filter(|(_, names)| names.contains(&supply.name)).map(|(pin, _)| pin))
        }));
        row
    });
    let mut head = vec!["Supply", "What it is", "Minimum", "Typical", "Maximum"];
    head.extend(packages.iter().map(|package| package.package()));
    let mut text = table(&head, rows);
    for supply in &chip.supplies {
        let Some(speed) = &supply.speed else { continue };
        let points = speed.points().iter().map(|(volts, hz)| format!("{hz} at {volts}"));
        let points = points.collect::<Vec<_>>().join(", ");
        text += &format!("\nThe clock may be up to {points}, by {}.\n", code(&supply.name));
    }
    text
}

fn role(supply: &Supply) -> &'static str {
    match supply.role {
        Role::Positive => "supply",
        Role::Analog => "analog supply",
        Role::Backup => "backup supply",
        Role::Ground => "ground",
        Role::Reference => "reference voltage",
        Role::Capacitor => "capacitor of a regulator",
    }
}

fn part_supplies(part: &Description) -> String {
    let Some(supply) = part.supply else { return String::new() };
    let row = |name: &str, what: &str, range: Option<&Limits<Voltage>>| {
        let [minimum, typical, maximum] = range.map(three).unwrap_or_default();
        let pins = numbers(part.numbers(name));
        vec![code(name), what.to_owned(), minimum, typical, maximum, pins]
    };
    let mut rows = vec![row(supply.vcc, "supply", Some(&supply.range))];
    let second = [(supply.io, "supply of the I/O pins"), (supply.backup, "backup supply")];
    let second = second.iter().filter_map(|(second, what)| Some((second.as_ref()?, what)));
    rows.extend(second.map(|(second, what)| row(second.name, what, Some(&second.range))));
    rows.push(row(supply.gnd, "ground", None));
    table(&["Supply", "What it is", "Minimum", "Typical", "Maximum", "Pins"], rows)
}

// Pins.

/// A listing for each package, in the order of the ordering codes.
fn packages<'a>(listings: &[&'a Listing]) -> Vec<&'a Listing> {
    let mut packages: Vec<&Listing> = Vec::new();
    for listing in listings {
        if packages.iter().all(|one| one.package() != listing.package()) {
            packages.push(listing);
        }
    }
    packages
}

fn chip_pins(chip: &Chip, family: Family, listings: &[&Listing]) -> String {
    let packages = packages(listings);
    let mut pads: Vec<_> = chip.every_pad().collect();
    pads.sort_by_key(|pad| natural(&pad.name));
    let rows = pads.into_iter().filter_map(|pad| {
        let pins: Vec<String> = packages
            .iter()
            .map(|package| {
                let pins = package.pinout.pins.iter();
                numbers(pins.filter(|(_, pads)| pads.contains(&pad.name)).map(|(pin, _)| pin))
            })
            .collect();
        if pins.iter().all(String::is_empty) {
            return None;
        }
        let functions = pad.functions.iter().map(|one| function(one, family));
        let mut row = vec![code(&pad.name)];
        row.extend(pins);
        row.push(functions.collect::<Vec<_>>().join(", "));
        Some(row)
    });
    let mut head = vec!["Pad"];
    head.extend(packages.iter().map(|package| package.package()));
    head.push("Functions");
    let mut text = table(&head, rows);
    for package in packages.iter().filter(|package| !package.pinout.unconnected.is_empty()) {
        let pins = numbers(&package.pinout.unconnected);
        text += &format!("\nNot connected on the {}: {pins}.\n", plain(package.package()));
    }
    text
}

/// A pad's function, such as `USART2 TX (AF1)`.
fn function(function: &Function, family: Family) -> String {
    let mut text = match &function.peripheral {
        Some(peripheral) => format!("{peripheral} {}", function.signal),
        None => function.signal.clone(),
    };
    // Other families have the number of something else there.
    if let (Family::Stm32 | Family::Py32, Some(af)) = (family, function.af) {
        text += &format!(" (AF{af})");
    }
    plain(&text)
}

fn part_pins(part: &Description) -> String {
    let mut names: Vec<&str> = Vec::new();
    for name in part.signals() {
        if !names.contains(&name) {
            names.push(name);
        }
    }
    let rows = names.into_iter().map(|name| vec![code(name), numbers(part.numbers(name))]);
    table(&["Pad", "Pins"], rows)
}

/// A key that sorts `PA2` before `PA10`.
fn natural(name: &str) -> (String, u32, String) {
    let digits = name.find(|c: char| c.is_ascii_digit()).unwrap_or(name.len());
    let (letters, rest) = name.split_at(digits);
    let end = rest.find(|c: char| !c.is_ascii_digit()).unwrap_or(rest.len());
    (letters.to_owned(), rest[..end].parse().unwrap_or(0), rest[end..].to_owned())
}

// Parameters.

const PARAMETER: [&str; 2] = ["Symbol", "What it is"];
const VALUES: [&str; 3] = ["Minimum", "Typical", "Maximum"];

/// What the tables of parameters start with.
const CHOICE: &str = "A test can set each of these by its symbol. What it does not set is anywhere \
    between the limits, by the seed of the simulation: see \
    [Parameters](../guide/parts.md#parameters).\n\n";

fn chip_parameters(chip: &Chip, listings: &[&Listing]) -> String {
    let parameters: Vec<&Parameter> = chip.parameters.iter().filter(|one| one.checked).collect();
    if parameters.is_empty() || listings.is_empty() {
        return String::new();
    }
    let rows = parameters.into_iter().map(|parameter| {
        let [minimum, typical, maximum] = of_values(&parameter.values);
        let conditions = parameter.conditions.as_deref().unwrap_or_default();
        let what = plain(&parameter.description);
        vec![code(&parameter.symbol), what, minimum, typical, maximum, plain(conditions)]
    });
    let head = [&PARAMETER[..], &VALUES, &["Conditions"]].concat();
    CHOICE.to_owned() + &table(&head, rows)
}

fn part_parameters(part: &Description) -> String {
    let several = part.columns.len() > 1;
    let columns: Vec<_> = part.columns.iter().map(|one| (one.from, part.parameters(one))).collect();
    let mut rows: Vec<Vec<String>> = Vec::new();
    for symbol in symbols(columns.iter().flat_map(|(_, parameters)| parameters)) {
        let given = columns.iter().filter_map(|(from, parameters)| {
            Some((from, parameters.iter().find(|one| one.symbol == symbol)?.values))
        });
        let given: Vec<_> = given.collect();
        let is_one = given.len() == columns.len() && given.iter().all(|one| one.1 == given[0].1);
        let count = if is_one { 1 } else { given.len() };
        for (from, values) in &given[..count] {
            let what = part.meaning(symbol).unwrap_or_default();
            let mut row = vec![code(symbol), plain(what)];
            row.extend(several.then(|| if is_one { "any".into() } else { format!("from {from}") }));
            row.extend(of_values(values));
            rows.push(row);
        }
    }
    if rows.is_empty() {
        return String::new();
    }
    let supply: &[&str] = if several { &["Supply"] } else { &[] };
    let head = [&PARAMETER[..], supply, &VALUES].concat();
    CHOICE.to_owned() + &table(&head, rows)
}

/// The symbols of `parameters`, each once.
fn symbols<'a>(parameters: impl Iterator<Item = &'a Row>) -> Vec<&'static str> {
    let mut symbols = Vec::new();
    for parameter in parameters {
        if !symbols.contains(&parameter.symbol) {
            symbols.push(parameter.symbol);
        }
    }
    symbols
}

/// The minimum, the typical value and the maximum, or what there is instead.
fn of_values(values: &Values) -> [String; 3] {
    match values {
        Values::Time(limits) => three(limits),
        Values::Frequency(limits) => three(limits),
        Values::Voltage(limits) => three(limits),
        Values::Resistance(limits) => three(limits),
        Values::Ratio(limits) => three(limits),
        Values::Identifier(bytes) => {
            [String::new(), format!("{bytes} bytes, by the seed"), String::new()]
        }
    }
}

fn three<T: Display>(limits: &Limits<T>) -> [String; 3] {
    [&limits.minimum, &limits.typical, &limits.maximum]
        .map(|value| value.as_ref().map_or_else(String::new, |value| plain(&value.to_string())))
}

/// In a word, such as `2.7 V to 5.5 V`.
fn limits<T: Display>(limits: &Limits<T>) -> String {
    let names = ["at least", "typically", "at most"];
    let values = [&limits.minimum, &limits.typical, &limits.maximum];
    let given = names.iter().zip(values).filter_map(|(name, value)| Some((name, value.as_ref()?)));
    given.map(|(name, value)| format!("{name} {value}")).collect::<Vec<_>>().join(", ")
}

fn values(values: &Values) -> String {
    match values {
        Values::Time(one) => limits(one),
        Values::Frequency(one) => limits(one),
        Values::Voltage(one) => limits(one),
        Values::Resistance(one) => limits(one),
        Values::Ratio(one) => limits(one),
        Values::Identifier(bytes) => format!("{bytes} bytes"),
    }
}

// Fuses.

fn fuse_table(chip: &Chip, listings: &[&Listing]) -> String {
    let fields = |fuse: &Fuse| {
        let (byte, shipped) = (code(&fuse.name), fuse.shipped);
        let row = |field: &microsim_desc::Field| {
            let value = (shipped & field.mask()) >> field.bit;
            let bits = match field.width {
                1 => field.bit.to_string(),
                width => format!("{}:{}", field.bit + width - 1, field.bit),
            };
            let width = field.width as usize;
            vec![code(&field.name), byte.clone(), bits, format!("`0b{value:0width$b}`")]
        };
        fuse.fields.iter().map(row).collect::<Vec<_>>()
    };
    let fuses = chip.fuses.iter().filter(|fuse| fuse.checked && !listings.is_empty());
    table(&["Fuse", "In", "Bits", "As shipped"], fuses.flat_map(fields))
}

// Documents.

fn documents(documents: &[Document]) -> String {
    let line = |document: &Document| {
        let Document { id, revision, title, url } = document;
        let is_date = revision.len() > 4 && revision.starts_with(|c: char| c.is_ascii_digit());
        let is_date = is_date && revision.contains('-');
        let revision = match is_date {
            true => format!("of {revision}"),
            false => format!("revision {revision}"),
        };
        format!("- [{}](<{url}>), {}, {}\n", plain(title), plain(id), plain(&revision))
    };
    documents.iter().map(line).collect()
}

// Markdown.

/// A table with a line for each of `rows`. Nothing without one.
fn table(head: &[&str], rows: impl IntoIterator<Item = Vec<String>>) -> String {
    let line = |cells: Vec<String>| format!("| {} |\n", cells.join(" | "));
    let body: String = rows.into_iter().map(line).collect();
    if body.is_empty() {
        return body;
    }
    let head_line = line(head.iter().map(|cell| plain(cell)).collect());
    format!("{head_line}|{}\n{body}", "---|".repeat(head.len()))
}

/// `text` as code in a table.
fn code(text: &str) -> String {
    format!("`{}`", text.replace('|', "\\|"))
}

/// `text` with what Markdown would take for its own marks as it is.
fn plain(text: &str) -> String {
    let mut plain = String::new();
    for c in text.chars() {
        if "\\`*_[]<>|#".contains(c) {
            plain.push('\\');
        }
        plain.push(c);
    }
    plain
}

/// Numbers or names of pins, such as `8, 22`.
fn numbers<T: Display>(pins: impl IntoIterator<Item = T>) -> String {
    pins.into_iter().map(|pin| pin.to_string()).collect::<Vec<_>>().join(", ")
}

/// Bytes, such as `32 KiB`.
fn size(bytes: &u32) -> String {
    match bytes {
        bytes if *bytes >= 1024 && bytes.is_multiple_of(1024) => format!("{} KiB", bytes / 1024),
        bytes => format!("{bytes} bytes"),
    }
}
