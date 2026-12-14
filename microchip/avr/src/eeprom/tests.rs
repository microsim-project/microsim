//! The EEPROM, from DS40002061B sections 8.4 and 8.6, and where it says
//! nothing, from Microchip's simulator core for the ATmega168P (see
//! `microchip/mchp`, whose `eeprom_reads` comparison runs the same reads
//! against the core step by step).

use super::*;
use crate::asm::Asm;
use crate::atmega168p;
use crate::mega::{Config, Mega, Standalone, Stop};
use microsim_loader::{LoadError, Segment};

// I/O addresses, for IN, OUT and SBI.
const EECR_IO: u16 = 0x1F;
const EEDR_IO: u16 = 0x20;
const EEARL_IO: u16 = 0x21;
const EEARH_IO: u16 = 0x22;

fn build(program: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(Config::from(16_000_000), program)
}

fn build_for(config: Config, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut p = Asm::new();
    program(&mut p);
    let mut mcu = Standalone::new(config);
    let bytes: Vec<u8> = p.words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.mem.load_flash(0, &bytes).unwrap();
    mcu
}

/// EEAR = `address`, from r16.
fn set_address(p: &mut Asm, address: u16) {
    p.ldi(16, (address >> 8) as u8).out(EEARH_IO, 16);
    p.ldi(16, address as u8).out(EEARL_IO, 16);
}

/// Section 8.6.3: "The EEPROM read access takes one instruction, and the
/// requested data is available immediately. When the EEPROM is read, the
/// CPU is halted for four cycles before the next instruction is executed."
#[test]
fn a_read_fills_eedr_at_once_and_halts_the_cpu_for_four_cycles() {
    let mut mcu = build(|p| {
        set_address(p, 0x305);
        p.sbi(EECR_IO, 0).input(2, EEDR_IO); // two cycles, and four halted
        p.ldi(16, 0x01).out(EECR_IO, 16).input(3, EEDR_IO); // one, and four
        p.halt();
    });
    mcu.eeprom_mut().contents_mut()[0x305] = 0x5A;
    for _ in 0..4 {
        mcu.step().unwrap();
    }
    let before = mcu.cycles();
    mcu.step().unwrap();
    assert_eq!(mcu.cycles() - before, 2 + 4, "SBI");
    for _ in 0..2 {
        mcu.step().unwrap();
    }
    let before = mcu.cycles();
    mcu.step().unwrap();
    assert_eq!(mcu.cycles() - before, 1 + 4, "OUT");
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x5A, 0x5A));
}

/// Erased EEPROM holds 0xFF, as in Microchip's core.
#[test]
fn erased_eeprom_reads_as_all_ones() {
    let mut mcu = build(|p| {
        set_address(p, 0x3FF);
        p.sbi(EECR_IO, 0).input(2, EEDR_IO).halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 0xFF);
}

/// Section 8.6.1: EEAR has the bits that address the EEPROM, 1 KiB on the
/// ATmega328P. On the ATmega168P, with 512 bytes, Microchip's core keeps
/// EEAR8 and drops EEAR9.
#[test]
fn eear_keeps_the_bits_that_address_the_eeprom() {
    let program = |p: &mut Asm| {
        p.ldi(16, 0xFF).out(EEARH_IO, 16).out(EEARL_IO, 16);
        p.input(2, EEARH_IO).input(3, EEARL_IO).halt();
    };
    let mut mcu = build(program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x03, 0xFF));

    let atmega168p = Config { device: atmega168p::device(), source_hz: 16_000_000 };
    let mut mcu = build_for(atmega168p, program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x01, 0xFF));
}

/// Section 8.6.3: EEPM and EERIE read back. EERE is a strobe, and setting
/// EEPE without EEMPE "will have no effect". Microchip's core reads EERE
/// and EEPE as zero after either.
#[test]
fn eecr_keeps_the_mode_and_the_interrupt_enable_only() {
    let mut mcu = build(|p| {
        set_address(p, 0);
        p.ldi(16, 0x31).out(EECR_IO, 16).input(2, EECR_IO); // EEPM, and a read
        p.ldi(16, 0x02).out(EECR_IO, 16).input(3, EECR_IO); // EEPE alone
        p.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x30, 0x00));
}

/// Section 8.6.2: EEDR holds what software writes until a read replaces
/// it.
#[test]
fn a_read_replaces_what_was_written_to_eedr() {
    let mut mcu = build(|p| {
        set_address(p, 1);
        p.ldi(16, 0x07).out(EEDR_IO, 16).input(2, EEDR_IO);
        p.sbi(EECR_IO, 0).input(3, EEDR_IO).halt();
    });
    mcu.eeprom_mut().contents_mut()[1] = 0x42;
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0x07, 0x42));
}

/// Section 8.6.1: "The initial value of EEAR is undefined. A proper value
/// must be written before the EEPROM may be accessed." Microchip's core
/// starts it at 0. Here a read before then stops.
#[test]
fn eear_is_undefined_until_written() {
    let read = Fault::Undefined { what: "an EEPROM read before EEARL and EEARH were written" };
    let mut mcu = build(|p| {
        p.sbi(EECR_IO, 0).halt();
    });
    assert_eq!(mcu.run(100), Err(read.clone()));

    let mut mcu = build(|p| {
        p.ldi(16, 0).out(EEARL_IO, 16).sbi(EECR_IO, 0).halt(); // EEAR9:8 still undefined
    });
    assert_eq!(mcu.run(100), Err(read));

    let mut mcu = build(|p| {
        p.input(2, EEARL_IO).halt();
    });
    assert_eq!(
        mcu.run(100),
        Err(Fault::Undefined { what: "a read of EEARL before it was written" })
    );

    let mut mcu = build(|p| {
        p.ldi(16, 0).out(EEARL_IO, 16).input(2, EEARH_IO).halt();
    });
    assert_eq!(
        mcu.run(100),
        Err(Fault::Undefined { what: "a read of EEARH before it was written" })
    );
}

/// Writes are not modelled yet. Section 8.6.3: a write starts with EEMPE.
#[test]
fn a_write_faults() {
    let mut mcu = build(|p| {
        set_address(p, 0);
        p.ldi(16, 0x09).out(EEDR_IO, 16).sbi(EECR_IO, 2).sbi(EECR_IO, 1).halt();
    });
    assert_eq!(mcu.run(100), Err(Fault::Unmodelled { what: "writing the EEPROM" }));
}

/// Section 8.6.3: "The EEPROM Ready interrupt generates a constant
/// interrupt when EEPE is cleared." With no write in progress, the handler
/// runs again after every instruction outside it, as in Microchip's core.
#[test]
fn the_ready_interrupt_is_requested_while_it_is_enabled() {
    const VECTOR: u16 = 22 * 2;
    const MAIN: u16 = 0x40;
    const HANDLER: u16 = 0x60;
    let mut mcu = build(|p| {
        p.jmp(MAIN);
        while p.here() < VECTOR {
            p.word(0xFFFF);
        }
        p.jmp(HANDLER);
        while p.here() < MAIN {
            p.word(0xFFFF);
        }
        p.ldi(16, EERIE).out(EECR_IO, 16).sei();
        for _ in 0..7 {
            p.nop();
        }
        p.cli().halt();
        while p.here() < HANDLER {
            p.word(0xFFFF);
        }
        p.inc(20).reti();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    // SEI lets one more instruction run before the first.
    assert_eq!(mcu.cpu.r[20], 7);
}

/// avr-gcc links the `.eeprom` section at 0x810000, and the contents go
/// into the EEPROM. The rest of it keeps what it had.
#[test]
fn firmware_brings_its_eeprom_contents_in_its_eeprom_section() {
    let mut mcu = build(|_| {});
    mcu.eeprom_mut().contents_mut()[0x10] = 0x77;
    let code = Segment { addr: 0, data: vec![0x00, 0x00] };
    let eeprom = Segment { addr: 0x81_0002, data: vec![3, 4] };
    mcu.load(&[code, eeprom]).unwrap();
    assert_eq!(mcu.eeprom().contents()[..4], [0xFF, 0xFF, 3, 4]);
    assert_eq!(mcu.eeprom().contents()[0x10], 0x77);

    let past = Segment { addr: 0x81_03FF, data: vec![1, 2] };
    assert_eq!(mcu.load(&[past]), Err(LoadError::OutOfRange { addr: 0x81_03FF, len: 2 }));
}
