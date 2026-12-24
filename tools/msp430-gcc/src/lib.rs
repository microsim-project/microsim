//! Reading TI's msp430-gcc support files: the device headers and linker
//! scripts that TI ships for each MSP430, as the witness that the chips'
//! descriptions are checked against.
//!
//! For a chip such as the MSP430G2553 there are three files, which [`load`]
//! reads from one directory, as the `include` directory of TI's
//! `msp430-gcc-support-files` archive has them:
//!
//! - `msp430g2553.h`, the header, declares each register with its size,
//!   `sfr_b(IE1);` for a byte, `sfr_w` for a word, `sfr_a` for a 20-bit address
//!   and `sfr_l` for a long, and numbers the interrupt vectors, `#define
//!   PORT1_VECTOR ( 3)`, the reset vector as `("reset")`.
//! - `msp430g2553_symbols.ld` gives each register its address, `PROVIDE(IE1 =
//!   0x0000);`.
//! - `msp430g2553.ld`, the linker script, has the memories in its `MEMORY`
//!   block, `RAM : ORIGIN = 0x0200, LENGTH = 0x0200`. Vector n is at the origin
//!   of `VECT1` + 2 × (n - 1), and the reset vector at that of `RESETVEC`.
//!
//! [`parse`] turns them into a [`Device`], a plain description with nothing
//! of a simulation in it. A header declares a word register's bytes as
//! registers of their own too, `WDTCTL_L` and `WDTCTL_H`: those are left out.
//! It names some bytes by another name, as `#define P1IN (PAIN_L)` does with
//! the lower byte of the ports' word PAIN: those are registers of 8 bits, at
//! the word's address or, for `_H`, the next. Each register has the title of
//! the header's section it is in, the line after a banner of asterisks, such
//! as `* WATCHDOG TIMER`.
//!
//! Only what Microsim uses is read. The registers' bits are skipped.

use std::fmt;
use std::path::Path;

/// One device, as its support files describe it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Device {
    /// In the order of the header.
    pub registers: Vec<Register>,
    /// In the order of the header.
    pub vectors: Vec<Vector>,
    /// In the order of the linker script.
    pub memories: Vec<Memory>,
}

/// A register.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Register {
    /// Such as `"WDTCTL"`.
    pub name: String,
    pub address: u32,
    /// In bits: 8, 16, 20 or 32.
    pub size: u32,
    /// The title of the header's section, such as `"WATCHDOG TIMER"`. Empty
    /// before the first.
    pub section: String,
}

/// An interrupt vector.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Vector {
    /// Such as `"PORT1_VECTOR"`.
    pub name: String,
    /// The address of the word that holds the handler's.
    pub address: u32,
}

/// A region of the linker script's `MEMORY` block.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Memory {
    /// Such as `"RAM"` or `"VECT1"`.
    pub name: String,
    pub origin: u32,
    pub length: u32,
}

/// What is wrong with the files.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

fn error(message: impl Into<String>) -> Error {
    Error { message: message.into() }
}

/// The device `chip`, such as `"msp430g2553"`, from its three files in
/// `dir`.
pub fn load(dir: &Path, chip: &str) -> Result<Device, Error> {
    let read = |name: String| {
        let path = dir.join(name);
        std::fs::read_to_string(&path)
            .map_err(|why| error(format!("cannot read {}: {why}", path.display())))
    };
    let header = read(format!("{chip}.h"))?;
    let symbols = read(format!("{chip}_symbols.ld"))?;
    let linker = read(format!("{chip}.ld"))?;
    parse(&header, &symbols, &linker)
}

/// The device that `header`, `symbols` and `linker` describe: its header, its
/// `_symbols.ld` and its linker script.
pub fn parse(header: &str, symbols: &str, linker: &str) -> Result<Device, Error> {
    let memories = memories(linker)?;
    let origin = |name: &str| {
        memories
            .iter()
            .find(|memory| memory.name == name)
            .map(|memory| memory.origin)
            .ok_or_else(|| error(format!("the linker script has no {name}")))
    };
    let (vect1, reset) = (origin("VECT1")?, origin("RESETVEC")?);
    let addresses = provided(symbols)?;
    let address = |name: &str| {
        addresses
            .iter()
            .find(|(provided, _)| provided == name)
            .map(|&(_, address)| address)
            .ok_or_else(|| error(format!("{name} has no address in the symbols")))
    };

    let mut declared = Vec::new();
    let mut vectors = Vec::new();
    let mut bytes = Vec::new();
    let (mut section, mut banner) = ("", false);
    for line in header.lines().map(str::trim) {
        if banner && let Some(title) = line.strip_prefix("* ") {
            section = title.trim();
        }
        banner = line.starts_with("/***");
        if let Some((name, size)) = declaration(line) {
            declared.push((name, size, section));
        } else if let Some((name, word, high)) = byte(line) {
            bytes.push((name, word, high, section));
        } else if let Some((name, number)) = vector(line)? {
            let address = match number {
                None => reset,
                Some(0) => return Err(error(format!("{name} is vector 0"))),
                Some(n) => vect1 + 2 * (n - 1),
            };
            vectors.push(Vector { name: name.to_owned(), address });
        }
    }
    let is_word = |name: &str| declared.iter().any(|&(other, size, _)| other == name && size > 8);
    let mut registers = Vec::new();
    for &(name, size, section) in &declared {
        let half = name.strip_suffix("_L").or_else(|| name.strip_suffix("_H"));
        if size == 8 && half.is_some_and(is_word) {
            continue;
        }
        let (name, address, section) = (name.to_owned(), address(name)?, section.to_owned());
        registers.push(Register { name, address, size, section });
    }
    for (name, word, high, section) in bytes {
        if !is_word(word) {
            continue;
        }
        let address = address(word)? + u32::from(high);
        registers.push(Register {
            name: name.to_owned(),
            address,
            size: 8,
            section: section.to_owned(),
        });
    }
    Ok(Device { registers, vectors, memories })
}

/// The register that `line` declares, such as `sfr_w(WDTCTL);`, with its size
/// in bits.
fn declaration(line: &str) -> Option<(&str, u32)> {
    let (size, rest) = [("sfr_b(", 8), ("sfr_w(", 16), ("sfr_a(", 20), ("sfr_l(", 32)]
        .into_iter()
        .find_map(|(prefix, size)| line.strip_prefix(prefix).map(|rest| (size, rest)))?;
    let (name, _) = rest.split_once(')')?;
    Some((name.trim(), size))
}

/// The byte that `line` names, such as `#define P1IN (PAIN_L)`: its name, the
/// word it is a byte of and whether it is the upper byte.
fn byte(line: &str) -> Option<(&str, &str, bool)> {
    let rest = line.strip_prefix("#define ")?;
    let (name, value) = rest.split_once(char::is_whitespace)?;
    let value = value.split("/*").next()?.trim();
    let inner = value.strip_prefix('(')?.strip_suffix(')')?.trim();
    match (inner.strip_suffix("_L"), inner.strip_suffix("_H")) {
        (Some(word), _) => Some((name, word, false)),
        (_, Some(word)) => Some((name, word, true)),
        _ => None,
    }
}

/// The vector that `line` numbers, such as `#define PORT1_VECTOR ( 3)`, and
/// its number, none for the reset vector's `("reset")`. Another name of a
/// vector, such as `#define TIMER0_B1_VECTOR TIMERB1_VECTOR`, is none.
fn vector(line: &str) -> Result<Option<(&str, Option<u32>)>, Error> {
    let Some(rest) = line.strip_prefix("#define ") else { return Ok(None) };
    let Some((name, value)) = rest.split_once(char::is_whitespace) else { return Ok(None) };
    if !name.ends_with("_VECTOR") {
        return Ok(None);
    }
    let value = value.split("/*").next().unwrap_or("").trim();
    if value.trim_matches(['(', ')', ' ']).ends_with("_VECTOR") {
        return Ok(None);
    }
    let inner = value.strip_prefix('(').and_then(|value| value.strip_suffix(')'));
    let Some(inner) = inner.map(str::trim) else {
        return Err(error(format!("{name} is not a vector's number: {value}")));
    };
    if inner == "\"reset\"" {
        return Ok(Some((name, None)));
    }
    let number = inner.parse().map_err(|_| error(format!("{name} has no number: {value}")))?;
    Ok(Some((name, Some(number))))
}

/// The addresses that `symbols` provides, by name.
fn provided(symbols: &str) -> Result<Vec<(String, u32)>, Error> {
    let mut provided = Vec::new();
    for line in symbols.lines().map(str::trim) {
        let Some(rest) = line.strip_prefix("PROVIDE(") else { continue };
        let assignment = rest.strip_suffix(");").unwrap_or(rest);
        let Some((name, value)) = assignment.split_once('=') else {
            return Err(error(format!("not an assignment: {line}")));
        };
        provided.push((name.trim().to_owned(), number(value.trim())?));
    }
    Ok(provided)
}

/// The regions of the `MEMORY` block of `linker`.
fn memories(linker: &str) -> Result<Vec<Memory>, Error> {
    let Some((_, block)) = linker.split_once("MEMORY {") else {
        return Err(error("the linker script has no MEMORY block"));
    };
    let Some((block, _)) = block.split_once('}') else {
        return Err(error("the linker script's MEMORY block does not end"));
    };
    let mut memories = Vec::new();
    for line in block.lines() {
        let line = line.split("/*").next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let region = || error(format!("not a memory region: {line}"));
        let (name, rest) = line.split_once(':').ok_or_else(region)?;
        let name = name.split_whitespace().next().ok_or_else(region)?;
        let (origin, length) = rest.split_once(',').ok_or_else(region)?;
        let value = |part: &str, key: &str| {
            part.trim().strip_prefix(key).map(str::trim).ok_or_else(region).and_then(number)
        };
        let (origin, length) = (value(origin, "ORIGIN =")?, value(length, "LENGTH =")?);
        memories.push(Memory { name: name.to_owned(), origin, length });
    }
    Ok(memories)
}

/// A number in hexadecimal after `0x`, or in decimal.
fn number(text: &str) -> Result<u32, Error> {
    let parsed = match text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
        Some(hex) => u32::from_str_radix(hex, 16),
        None => text.parse(),
    };
    parsed.map_err(|_| error(format!("not a number: {text}")))
}

#[cfg(test)]
mod tests;
