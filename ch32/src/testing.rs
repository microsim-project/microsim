//! A bench for the crate's tests: a CH32V003 that runs a loop while the test
//! reads and writes its registers, as a debugger would.

use microsim_core::chip::oscillator::{self, Pins};
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Crystal, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_RISCV, Segment, elf_parse};

use crate::ch32v003::{Config, Standalone, device};

pub const FLASH_ACTLR: u32 = 0x4002_2000;
pub const RCC_CTLR: u32 = 0x4002_1000;
pub const RCC_CFGR0: u32 = 0x4002_1004;
pub const RCC_APB2PCENR: u32 = 0x4002_1018;
pub const AFIO_PCFR1: u32 = 0x4001_0004;
pub const AFIO_EXTICR: u32 = 0x4001_0008;
pub const EXTI: u32 = 0x4001_0400;
pub const GPIOA: u32 = 0x4001_0800;
pub const GPIOC: u32 = 0x4001_1000;
pub const GPIOD: u32 = 0x4001_1400;

pub const MHZ: u64 = 1_000_000;

/// The chip as shipped, with typical parameters and the clocks of the ports and
/// AFIO on.
pub fn chip() -> Standalone {
    chip_of(Config::new(device()))
}

pub fn chip_of(config: Config) -> Standalone {
    let mut mcu = bare(config);
    ports_enable(&mut mcu);
    mcu
}

/// The chip `config`, just after its reset.
pub fn bare(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    // nop, and a jump back to it.
    let data = [0x0000_0013_u32, 0xFFDF_F06F].iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    mcu
}

/// Assemble a program for the chip.
macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32ec_zicsr_zifencei", $text)
    };
}
pub(crate) use asm;

/// The chip as [`bare`] has it, with the program `elf`, which runs until it
/// jumps to itself or sleeps with nothing to wake it.
#[track_caller]
pub fn run(elf: &[u8]) -> Standalone {
    let mut mcu = loaded(elf);
    let until = mcu.now() + Time::from_ms(100);
    assert_eq!(mcu.run_until(until), Ok(Stop::Halted));
    mcu
}

/// The chip as [`bare`] has it, with the program `elf`, which has not started.
#[track_caller]
pub fn loaded(elf: &[u8]) -> Standalone {
    let mut mcu = bare(Config::new(device()));
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    mcu
}

/// Turn on the clocks of AFIO and of ports A, C and D.
#[track_caller]
pub fn ports_enable(mcu: &mut Standalone) {
    set(mcu, RCC_APB2PCENR, 0b11_0101);
}

#[track_caller]
pub fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

#[track_caller]
pub fn set(mcu: &mut Standalone, address: u32, value: u32) {
    mcu.write(address, Size::Word, value).unwrap();
}

/// A write of `value` to `address` is a fault whose text has `text` in it.
#[track_caller]
pub fn refused(mcu: &mut Standalone, address: u32, value: u32, text: &str) {
    match mcu.write(address, Size::Word, value) {
        Err(fault) => assert!(fault.to_string().contains(text), "{fault}"),
        Ok(()) => panic!("{address:#x} takes {value:#x}"),
    }
}

/// Give the pins of the port at `port` in `pins` the four bits `field`, MODE
/// and CNF, in GPIOx_CFGLR.
#[track_caller]
pub fn pins_set_up(mcu: &mut Standalone, port: u32, pins: &[u32], field: u32) {
    let mut cfglr = read(mcu, port);
    for pin in pins {
        cfglr = cfglr & !(0xF << (4 * pin)) | field << (4 * pin);
    }
    set(mcu, port, cfglr);
}

#[track_caller]
pub fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

#[track_caller]
pub fn level(mcu: &Standalone, pad: &str) -> Level {
    mcu.nets().level(mcu.pad(pad).unwrap())
}

/// The board's driver on `pad`.
pub fn bench(mcu: &mut Standalone, pad: &str) -> DriverId {
    let net = mcu.pad(pad).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// Put Y1 between PA1 and PA2: a crystal of `hz` with its load capacitors.
pub fn crystal_add(mcu: &mut Standalone, hz: u64) {
    let [input, output] = ["PA1", "PA2"].map(|pad| mcu.pad(pad).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y1 = mcu.sim.component_build("Y1", None);
    let crystal = Crystal::new(Frequency::from_hz(hz));
    oscillator::crystal_add(&mut y1, pins, crystal, Capacitance::from_pf(10));
}
