//! Microsim's ATmega2560 against Microchip's simulator core for it: both run
//! the same firmware, and after every instruction the CPU state and the
//! cycle count must agree. At the end, so must SRAM.
//!
//! A disagreement is a mistake on one side. The datasheet decides which.
#![cfg(all(target_os = "linux", target_arch = "x86_64"))]

use std::path::Path;

use microsim_avr::atmega2560::{Config, Standalone, device};
use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::sim::net::Crystal;
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, parse_elf};
use microsim_mchp::{Model, Space};

/// `rjmp .`, which ends a program when interrupts are off.
const HALT: u16 = 0xCFFF;

/// DS40002211A figure 8-2: SRAM.
const RAM: std::ops::RangeInclusive<u16> = 0x0200..=0x21FF;

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    r: [u8; 32],
}

fn ours(mcu: &Standalone) -> State {
    State { pc: mcu.cpu.pc, cycle: mcu.cycles(), sp: mcu.cpu.sp, sreg: mcu.cpu.sreg, r: mcu.cpu.r }
}

fn theirs(model: &Model, offset: u64) -> State {
    State {
        pc: model.pc(),
        cycle: model.cycles().wrapping_sub(offset),
        sp: model.sp(),
        sreg: model.sreg(),
        r: model.registers(),
    }
}

/// Run the checked-in firmware `name` on both until it halts, comparing
/// after every step: one instruction or one interrupt entry, once the side
/// that is behind has caught up. Returns the number of instructions compared.
fn compare(name: &str) -> u64 {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("firmware").join(name);
    let segments = parse_elf(&std::fs::read(path).unwrap(), EM_AVR).unwrap();
    // A 16 MHz crystal, undivided. Like Microchip's core, it runs its first
    // instruction at power-on.
    let config = Config::new(device())
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    let [input, output] = ["XTAL1", "XTAL2"].map(|pin| mcu.pin(pin).unwrap());
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
    mcu.load(&segments).unwrap();
    let mut model = Model::atmega2560().unwrap();
    for segment in &segments {
        model.load_flash(segment.addr, &segment.data);
    }
    model.reset();
    let offset = model.cycles();
    let mut steps = 0;
    let mut before = ours(&mcu);
    loop {
        let (ours, theirs) = (ours(&mcu), theirs(&model, offset));
        assert!(
            ours == theirs,
            "{name}: step {steps} disagrees\nbefore:    {before:02x?}\nmicrosim:  {ours:02x?}\nmicrochip: {theirs:02x?}"
        );
        let opcode = mcu.mem.flash_word(ours.pc).unwrap();
        if opcode == HALT && ours.sreg & 0x80 == 0 {
            break;
        }
        before = ours;
        if let Err(fault) = mcu.step() {
            panic!("{name}: step {steps}: Microsim faulted: {fault}");
        }
        // Microchip's core enters an interrupt in the same step as the
        // instruction before it. Whichever side is behind catches up.
        for _ in 0..1_000 {
            let theirs = model.cycles().wrapping_sub(offset);
            if theirs < mcu.cycles() {
                model.step();
            } else if mcu.cycles() < theirs {
                if let Err(fault) = mcu.step() {
                    panic!("{name}: step {steps}: Microsim faulted: {fault}");
                }
            } else {
                break;
            }
        }
        steps += 1;
    }
    for addr in RAM {
        let (ours, theirs) = (mcu.mem.peek(addr).unwrap(), model.peek(Space::Data, addr.into()));
        assert_eq!(ours, theirs, "{name}: SRAM differs at {addr:#06x} after {steps} steps");
    }
    steps
}

/// DS40002211A sections 7.6 to 7.6.2: on the ATmega2560, calls, returns and
/// interrupts move three bytes, EICALL and EIJMP take EIND, and ELPM takes
/// RAMPZ, which ELPM Rd, Z+ carries into. `far.S` runs each, with code at
/// byte 0x30000 and a table across the 64 kB boundary, and takes the EEPROM
/// ready interrupt above 128 kB.
#[test]
fn code_above_128_kb_runs_as_in_microchips_core() {
    assert!(compare("far.elf") > 40);
}
