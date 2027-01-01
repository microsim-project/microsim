//! An ATtiny of Microsim against Microchip's simulator core for it: both run
//! the same program, and after every instruction the CPU state and the cycle
//! count must agree. At the end, so must SRAM.

use microsim_avr::Device;
use microsim_avr::chip::Config;
use microsim_avr::cpu::{AvrCpu, InstructionSet};
use microsim_core::FindingKind;
use microsim_core::chip::Standalone;
use microsim_core::param::Param;
use microsim_loader::{EM_AVR, elf_parse};
use microsim_mchp::{Error, Model, Space};

/// `rjmp .`, which ends a program when interrupts are off.
pub const HALT: u16 = 0xCFFF;

/// A chip on both sides.
pub struct Chip {
    pub device: &'static Device,
    pub model: fn() -> Result<Model, Error>,
    /// The data addresses of its SRAM.
    pub ram: std::ops::RangeInclusive<u16>,
    /// The volts at pins of ours, as Microchip's core has no pins.
    pub volts: &'static [(&'static str, f64)],
    /// The first of its CPU registers.
    pub first_register: usize,
    /// The fuses to unprogram.
    pub unprogram: &'static [&'static str],
}

impl Chip {
    /// A chip with the classic core, whose clock is not divided.
    pub fn new(
        device: &'static Device,
        model: fn() -> Result<Model, Error>,
        ram: std::ops::RangeInclusive<u16>,
        volts: &'static [(&'static str, f64)],
    ) -> Chip {
        Chip { device, model, ram, volts, first_register: 0, unprogram: &["CKDIV8"] }
    }
}

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    /// The registers from the chip's first.
    r: Vec<u8>,
}

fn ours<S: InstructionSet>(chip: &Chip, mcu: &Standalone<AvrCpu<S>>) -> State {
    State {
        pc: mcu.cpu.pc,
        cycle: mcu.cycles(),
        sp: mcu.cpu.sp,
        sreg: mcu.cpu.sreg,
        r: mcu.cpu.r[chip.first_register..].to_vec(),
    }
}

fn theirs(chip: &Chip, model: &Model, offset: u64) -> State {
    State {
        pc: model.pc(),
        cycle: model.cycles().wrapping_sub(offset),
        sp: model.sp(),
        sreg: model.sreg(),
        r: model.registers()[chip.first_register..].to_vec(),
    }
}

/// Both sides with the program `elf`, before its first instruction. `r` sets
/// registers.
fn both<S: InstructionSet>(
    chip: &Chip,
    elf: &[u8],
    r: &[(u8, u8)],
) -> (Standalone<AvrCpu<S>>, Model) {
    let segments = elf_parse(elf, EM_AVR).unwrap();
    let mut config = Config::new(chip.device).skip_start_up().params(Param::Typical);
    for fuse in chip.unprogram {
        config = config.unprogram(fuse);
    }
    let mut mcu = Standalone::<AvrCpu<S>>::new(config).unwrap();
    for &(pin, volts) in chip.volts {
        let (net, gnd) = (mcu.pad(pin).unwrap(), mcu.rails.gnd);
        mcu.sim.source_add(net, gnd, volts);
    }
    // The programs convert faster than a differential channel may, to be short.
    mcu.sim.allow(FindingKind::ClockFrequency);
    mcu.load(&segments).unwrap();
    let mut model = (chip.model)().unwrap();
    for segment in &segments {
        model.flash_load(segment.addr, &segment.data);
    }
    model.reset();
    for &(register, value) in r {
        mcu.cpu.r[usize::from(register)] = value;
        model.register_poke(register, value);
    }
    (mcu, model)
}

/// The cycles that each side, ours first, takes to run the program `elf` until
/// it halts, apart from the other.
pub fn cycles_to_halt<S: InstructionSet>(chip: &Chip, elf: &[u8], r: &[(u8, u8)]) -> [u64; 2] {
    let (mut mcu, mut model) = both::<S>(chip, elf, r);
    while mcu.mem.flash_word(mcu.cpu.pc).unwrap() != HALT {
        mcu.step().unwrap();
        assert!(mcu.cycles() < 1_000_000, "it does not halt on ours");
    }
    let offset = model.cycles();
    while mcu.mem.flash_word(model.pc()).unwrap() != HALT {
        model.step();
        assert!(model.cycles() - offset < 1_000_000, "it does not halt on theirs");
    }
    [mcu.cycles(), model.cycles() - offset]
}

/// Run the program `elf` on both until it halts, comparing after every step:
/// one instruction or one interrupt entry, once the side that is behind has
/// caught up. `r` sets registers before the start on both. Returns what the
/// first disagreement is, if there is one.
pub fn compare<S: InstructionSet>(chip: &Chip, elf: &[u8], r: &[(u8, u8)]) -> Result<(), String> {
    let (mut mcu, mut model) = both::<S>(chip, elf, r);
    let offset = model.cycles();
    let mut steps = 0;
    let mut before = ours(chip, &mcu);
    loop {
        let (ours, theirs) = (ours(chip, &mcu), theirs(chip, &model, offset));
        if ours != theirs {
            return Err(format!(
                "step {steps} disagrees\nbefore:    {before:02x?}\nmicrosim:  {ours:02x?}\nmicrochip: {theirs:02x?}"
            ));
        }
        let opcode = mcu.mem.flash_word(ours.pc).unwrap();
        if opcode == HALT && ours.sreg & 0x80 == 0 {
            break;
        }
        before = ours;
        mcu.step().unwrap_or_else(|fault| panic!("step {steps}: Microsim faulted: {fault}"));
        // Microchip's core enters an interrupt in the same step as the
        // instruction before it. Whichever side is behind catches up.
        for _ in 0..1_000 {
            let theirs = model.cycles().wrapping_sub(offset);
            if theirs < mcu.cycles() {
                model.step();
            } else if mcu.cycles() < theirs {
                mcu.step().unwrap_or_else(|fault| panic!("step {steps}: {fault}"));
            } else {
                break;
            }
        }
        steps += 1;
    }
    for addr in chip.ram.clone() {
        let (ours, theirs) = (mcu.mem.peek(addr).unwrap(), model.peek(Space::Data, addr.into()));
        if ours != theirs {
            return Err(format!("SRAM differs at {addr:#06x}: {ours:#04x}, {theirs:#04x}"));
        }
    }
    Ok(())
}
