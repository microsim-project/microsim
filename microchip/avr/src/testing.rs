//! What the test modules share: chips with a program in their flash, and
//! runs to a point in the program.

use microsim_loader::{EM_AVR, parse_elf, parse_elf_symbols};

use crate::asm::Asm;
use crate::atmega328p;
use crate::device::Device;
use crate::mega::{Config, Standalone, Stop};

/// A `device` on a crystal of `hz`, with the fuses set to run from it
/// undivided: the full swing crystal oscillator (DS40002061B table 9-5)
/// and CKDIV8 unprogrammed.
pub fn crystal_for(device: &'static Device, hz: u64) -> Config {
    Config::new(device).crystal(hz).fuse("CKSEL", 0b0111).unprogram("CKDIV8")
}

/// An ATmega328P on a crystal of `hz`, as [`crystal_for`] sets it up.
pub fn crystal(hz: u64) -> Config {
    crystal_for(atmega328p::device(), hz)
}

/// The bytes of flash that hold what `program` writes with the builder.
pub fn flash(program: impl FnOnce(&mut Asm)) -> Vec<u8> {
    let mut asm = Asm::new();
    program(&mut asm);
    bytes(&asm.words)
}

fn bytes(words: &[u16]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).collect()
}

/// A chip of `config` with `bytes` at the start of its flash.
fn with_flash(config: Config, bytes: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.mem.load_flash(0, bytes).unwrap();
    mcu
}

/// An ATmega328P at 16 MHz with `words` at the start of its flash.
pub fn mcu_with(words: &[u16]) -> Standalone {
    with_flash(crystal(16_000_000), &bytes(words))
}

/// An ATmega328P at 16 MHz with what `program` writes with the builder.
pub fn build(program: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(crystal(16_000_000), program)
}

/// A chip of `config` with what `program` writes with the builder.
pub fn build_for(config: Config, program: impl FnOnce(&mut Asm)) -> Standalone {
    with_flash(config, &flash(program))
}

/// An ATmega328P at 16 MHz with the program of an ELF file.
pub fn load_elf(elf: &[u8]) -> Standalone {
    load_elf_for(crystal(16_000_000), elf)
}

/// A chip of `config` with the program of an ELF file.
pub fn load_elf_for(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// The bytes at the start of flash that the program of an ELF file holds.
pub fn elf_flash(elf: &[u8]) -> Vec<u8> {
    let segments = parse_elf(elf, EM_AVR).unwrap();
    segments.into_iter().find(|segment| segment.addr == 0).unwrap().data
}

/// The word address of the label `name` in the program of an ELF file.
pub fn label(elf: &[u8], name: &str) -> u16 {
    // Where avr-gcc links data memory. Flash is below it.
    const DATA_IN_ELF: u32 = 0x80_0000;
    let symbols = parse_elf_symbols(elf, EM_AVR).unwrap();
    let mut found = symbols.iter().filter(|symbol| symbol.name == name);
    let symbol = found.next().unwrap_or_else(|| panic!("the program has no label `{name}`"));
    assert!(found.next().is_none(), "the program has more than one `{name}`");
    // Symbols in flash have byte addresses, and the program counter counts
    // words.
    assert!(symbol.value < DATA_IN_ELF && symbol.value % 2 == 0, "`{name}` is not in flash");
    (symbol.value / 2) as u16
}

/// Run to the halt instruction and return the cycles used, including the
/// two cycles of the halting jump itself.
pub fn run_to_halt(mcu: &mut Standalone) -> u64 {
    assert_eq!(mcu.run(100_000_000), Ok(Stop::Halted));
    mcu.cycles()
}

/// Step until the program counter is next at `pc`, a word address, and
/// return the cycles then. At least one instruction runs, so a chip that is
/// at `pc` already runs until it comes back.
pub fn step_to(mcu: &mut Standalone, pc: u16) -> u64 {
    for _ in 0..100_000 {
        mcu.step().unwrap();
        if mcu.cpu.pc == u32::from(pc) {
            return mcu.cycles();
        }
    }
    panic!("never reached {pc:#x}");
}
