//! What the test modules share: chips with a program in their flash, and
//! runs to a point in the program.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Rails, SourceId};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_AVR, elf_symbol, parse_elf};

use crate::asm::Asm;
use crate::atmega328p;
use crate::device::Device;
use crate::mega::{Config, Standalone, Stop};

/// fWDT, the frequency of the watchdog oscillator, typical in every AVR's
/// description.
pub const WATCHDOG_HZ: u64 = 128_000;

/// The fault a run stops with where U1, the chip under test named `chip`,
/// faults with `fault`.
pub fn in_u1(chip: &str, fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(chip.into()) };
    Fault::Component { component, fault }
}

/// The fault a run stops with where U1, the ATmega328P that most tests
/// build, faults with `fault`.
pub fn in_atmega328p(fault: ComponentFault) -> Fault {
    in_u1("ATmega328P", fault)
}

/// The fault a chip stops with where its peripheral `peripheral` raises
/// `fault`.
pub fn in_peripheral(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// A `device` on a crystal of `hz`, with the fuses set to run from it
/// undivided: the full swing crystal oscillator (DS40002061B table 9-5)
/// and CKDIV8 unprogrammed. It runs its first instruction at power-on, so
/// that tests count cycles from there.
pub fn crystal_for(device: &'static Device, hz: u64) -> Config {
    Config::new(device).crystal(hz).fuse("CKSEL", 0b0111).unprogram("CKDIV8").skip_start_up()
}

/// What a chip of `config` on a supply of `supply` volts reads PD2 as in
/// PIND, where a part on a supply of `pin` volts drives it high: the bit,
/// and the findings on the pin. The supplies share their GND, and the chip's
/// may be outside its operating range, or too low for its clock.
pub fn read_pd2(config: Config, supply: f64, pin: f64) -> (bool, Vec<FindingKind>) {
    // PIND is at I/O address 0x09 on every chip here: DS40002061B section
    // 14.4.10, Atmel-7766J section 10.4.12.
    let mut mcu = build_for(config, |a| {
        a.input(20, 0x09).halt();
    });
    let pd2 = mcu.pin("PD2").unwrap();
    let (output, _) = part_on(&mut mcu, supply, pin, "PD2");
    mcu.drive(output, Drive::High);
    mcu.sim.allow(FindingKind::UnknownInput);
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu.sim.allow(FindingKind::SupplyRange);
    mcu.sim.allow(FindingKind::SpeedGrade);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let on_pin = mcu.sim.findings().iter().filter(|finding| finding.net == Some(pd2));
    let findings = on_pin.map(|finding| finding.kind).collect();
    (mcu.cpu.r[20] & 1 << 2 != 0, findings)
}

/// Put `mcu` on a supply of `supply` volts, and a part on a supply of
/// `part` volts, which shares its GND, with a driver on the chip's pin
/// `pin` that drives it low: the driver, and the source of the part's
/// supply.
pub fn part_on(mcu: &mut Standalone, supply: f64, part: f64, pin: &str) -> (DriverId, SourceId) {
    let rails = mcu.rails;
    mcu.set_volts(supply);
    let on = Rails { vcc: mcu.sim.add_net("PART VCC"), gnd: rails.gnd };
    let source = mcu.sim.add_source(on.vcc, on.gnd, part);
    let net = mcu.pin(pin).unwrap();
    let output =
        mcu.sim.build_component("U2", None).on(on).add_driver(net, Electrical::PLACEHOLDER);
    mcu.drive(output, Drive::Low);
    (output, source)
}

/// Put `mcu` on a supply of `supply` volts, and a part on rails `low` and
/// `high` volts above the chip's GND, with a driver on the chip's pin `pin`
/// that drives it high: the driver.
pub fn part_between(mcu: &mut Standalone, supply: f64, low: f64, high: f64, pin: &str) -> DriverId {
    let rails = mcu.rails;
    mcu.set_volts(supply);
    let on = Rails { vcc: mcu.sim.add_net("PART VCC"), gnd: mcu.sim.add_net("PART GND") };
    mcu.sim.add_source(on.gnd, rails.gnd, low);
    mcu.sim.add_source(on.vcc, rails.gnd, high);
    let net = mcu.pin(pin).unwrap();
    let output =
        mcu.sim.build_component("U2", None).on(on).add_driver(net, Electrical::PLACEHOLDER);
    mcu.drive(output, Drive::High);
    output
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
    let address = elf_symbol(elf, EM_AVR, name).unwrap();
    // Symbols in flash have byte addresses, and the program counter counts
    // words.
    assert!(address < DATA_IN_ELF && address.is_multiple_of(2), "`{name}` is not in flash");
    (address / 2) as u16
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
